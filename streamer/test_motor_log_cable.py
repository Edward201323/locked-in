#!/usr/bin/env python3
import contextlib
import io
import itertools
import json
import os
import pathlib
import random
import sys
import tempfile
import time
import unittest.mock

import scservo_sdk.port_handler

import motor_log
import play_on_arm
import stream_angles
import test_motor_log
import test_play_on_arm
from stream_angles import JOINTS, REFERENCE_CALIBRATION

PING, READ, WRITE, SYNC_READ, SYNC_WRITE = 0x01, 0x02, 0x03, 0x82, 0x83
EVERYONE = 0xFE
STS3215 = 777
SECONDS_A_BYTE = 0.00001


def two_bytes(value, sign_bit=15):
    return list((abs(value) | (1 << sign_bit if value < 0 else 0)).to_bytes(2, "little"))


class PretendMotors:
    def __init__(self):
        self.memory = {joint["id"]: bytearray(256) for joint in REFERENCE_CALIBRATION.values()}
        for name, joint in REFERENCE_CALIBRATION.items():
            memory = self.memory[joint["id"]]
            memory[3:5], memory[5] = two_bytes(STS3215), joint["id"]
            memory[9:11], memory[11:13] = two_bytes(joint["range_min"]), two_bytes(joint["range_max"])
            memory[31:33] = two_bytes(joint["homing_offset"], 11)
            memory[18], memory[33] = 4, 0
        self.silent, self.spoils_next, self.questions = set(), 0, []
        self.breaks = self.breaks_after = self.error = None
        self.is_closed = False
        self.clock, self.delay_of, self.resets_fail = None, lambda number: 0.0, False

    def tell(self, number, **values):
        places = {"position": (56, 15), "speed": (58, 15), "load": (60, 10), "goal_in_motor": (67, 15), "current": (69, 15)}
        for name, value in values.items():
            if name in places:
                address, sign_bit = places[name]
                self.memory[number][address : address + 2] = two_bytes(value, sign_bit)
            else:
                self.memory[number][{"volts": 62, "temperature": 63, "faults": 65, "moving": 66}[name]] = value

    def answer(self, packet):
        number, _, instruction, *said, _ = packet[2:]
        self.questions.append((instruction, *said[:2]))
        return self.answer_to(number, instruction, said)

    def answer_to(self, number, instruction, said):
        if instruction == SYNC_READ:
            first, size, *numbers = said
            return b"".join(self.packet_of(each, self.memory[each][first : first + size]) for each in numbers)
        if instruction == READ:
            return self.packet_of(number, self.memory[number][said[0] : said[0] + said[1]])
        if instruction == SYNC_WRITE:
            first, size, *rest = said
            for at in range(0, len(rest), size + 1):
                self.memory[rest[at]][first : first + size] = bytes(rest[at + 1 : at + 1 + size])
            return b""
        if instruction == WRITE:
            self.memory[number][said[0] : said[0] + len(said) - 1] = bytes(said[1:])
        return b"" if number == EVERYONE else self.packet_of(number, b"")

    def packet_of(self, number, data):
        if number in self.silent:
            return b""
        body = bytes([number, len(data) + 2, 0, *data])
        check = ~sum(body) & 0xFF
        if self.spoils_next:
            self.spoils_next -= 1
            check ^= 0xFF
        return b"\xff\xff" + body + bytes([check])


def cable_to(motors):
    class Serial:
        baudrate, is_open = 1_000_000, True

        def __init__(self, *_, **__):
            self.coming, self.on_the_way = b"", []
            motors.serial = self

        def now(self):
            return motors.clock.perf_counter() if motors.clock else time.perf_counter()

        @property
        def in_waiting(self):
            while self.on_the_way and self.on_the_way[0][0] <= self.now():
                self.coming += self.on_the_way.pop(0)[1]
            return len(self.coming)

        def read(self, size=1):
            size = min(size, motors.breaks_after) if motors.breaks_after else size
            if motors.breaks_after == 0 or (motors.breaks and self.in_waiting and motors.breaks(self.coming)):
                error, motors.breaks, motors.breaks_after = motors.error, None, None
                raise error
            if motors.clock and not self.in_waiting:
                motors.clock.sleep(0.0001)
            now = self.coming[: min(size, self.in_waiting)]
            self.coming = self.coming[len(now) :]
            if motors.breaks_after:
                motors.breaks_after -= len(now)
            return now

        def write(self, packet):
            answer = motors.answer(list(packet))
            delay = motors.delay_of(len(motors.questions))
            if answer and delay is not None:
                ready_at = self.now() + (len(packet) + len(answer)) * SECONDS_A_BYTE + delay
                self.on_the_way.append((max([ready_at, *(at for at, _ in self.on_the_way)]), answer))
            return len(packet)

        def flush(self):
            pass

        def reset_input_buffer(self):
            if motors.resets_fail and motors.questions:
                raise OSError("the input can't be emptied")
            if self.in_waiting:
                self.coming = b""

        def reset_output_buffer(self):
            pass

        def close(self):
            motors.is_closed = True

    return Serial


def check(what, ok, detail=""):
    print(f"{'ok  ' if ok else 'FAIL'}  {what}{'' if ok else f': {detail}'}", file=sys.__stdout__)
    if not ok:
        raise SystemExit(1)


@contextlib.contextmanager
def opened(motors, handshake=True):
    with tempfile.TemporaryDirectory() as folder:
        saved, logs = pathlib.Path(folder) / "my_leader_arm.json", pathlib.Path(folder) / "logs"
        saved.write_text(json.dumps(REFERENCE_CALIBRATION))
        said = io.StringIO()
        with (
            unittest.mock.patch.object(scservo_sdk.port_handler.serial, "Serial", cable_to(motors)),
            unittest.mock.patch.object(stream_angles, "CALIBRATION_FILE", saved),
            unittest.mock.patch.dict(os.environ, SO101_MOTOR_LOGS=str(logs)),
            contextlib.redirect_stdout(said),
        ):
            bus, _ = stream_angles.open_bus("pretend cable", handshake=handshake)
            try:
                yield bus, lambda: motor_log.read_log(next(logs.glob("*/*.jsonl"))), said
            finally:
                bus.log.close()


def next_step(bus):
    bus.sync_write("Goal_Position", dict.fromkeys(JOINTS, 2000), normalize=False)
    bus.pause_until = 0
    bus.rest_of_steps.append(0)
    while max(bus.rest_of_steps):
        bus.rest_of_steps.popleft()


def log_what_lies_in_the_motors():
    motors = PretendMotors()
    truth = {
        joint: {
            "position": 1000 + 300 * k if k else -700, "speed": -40 * k, "load": (-1) ** k * (100 + k), "volts": 48 + k, "temperature": 30 + k,
            "faults": 32 if k == 2 else 0, "moving": k % 2, "goal_in_motor": 1010 + 300 * k, "current": (-1) ** k * 20 * k,
        }
        for k, joint in enumerate(JOINTS)
    }
    for joint, values in truth.items():
        motors.tell(REFERENCE_CALIBRATION[joint]["id"], **values)
    with opened(motors) as (bus, log, said):
        plain = {normalize: bus.bus.sync_read("Present_Position", normalize=normalize) for normalize in (True, False)}
        bus.motors_are_on = True
        motors.questions.clear()
        next_step(bus)
        in_ticks, volts = bus.sync_read("Present_Position", normalize=False, num_retry=3), bus.sync_read("Present_Voltage", normalize=False, num_retry=3)
        questions = list(motors.questions)
        next_step(bus)
        motors.tell(1, current=-77, faults=5)
        in_degrees = bus.sync_read("Present_Position", num_retry=1)
        one = bus.sync_read("Present_Position", motors="elbow_flex", normalize=False, num_retry=3)
        bus.disconnect(disable_torque=False)
        header, rows = log()
    check("the program gets the positions that LeRobot itself reads, in ticks and in degrees", (in_degrees, in_ticks) == (plain[True], plain[False]), (in_degrees, in_ticks, plain))
    check("... the volts, too, and one motor alone", volts == {j: truth[j]["volts"] for j in JOINTS} and one == {"elbow_flex": truth["elbow_flex"]["position"]}, (volts, one))
    check("... with as many questions on the cable as without the log", questions[-2:] == [(SYNC_READ, 56, 15), (SYNC_READ, 62, 1)] and len(questions) == 3, questions)
    reading = {name: values[0] for name, values in motor_log.columns_of(header, rows, "reading").items()}
    wrong = {name: reading[name] for name in truth["gripper"] if reading[name] != [truth[joint][name] for joint in JOINTS]}
    check("the log has every value that lies in the motors", not wrong, wrong)
    moving = {name: values[-1] for name, values in motor_log.columns_of(header, rows, "reading").items()}
    check("... also while the program works", (moving["current"][0], moving["faults"][0], moving["load"]) == (-77, 5, reading["load"]), moving)
    settings = header["settings"]["elbow_flex"]
    low = REFERENCE_CALIBRATION["elbow_flex"]["range_min"]
    check("... and their settings", settings["Phase"] == 4 and settings["Min_Position_Limit"] == low and settings["Model_Number"] == STS3215, settings)
    check("nothing is complained about", "The log" not in said.getvalue(), said.getvalue())


def get_over_spoiled_and_missing_answers():
    motors = PretendMotors()
    with opened(motors) as (bus, log, _):
        bus.motors_are_on = True
        next_step(bus)
        motors.spoils_next = 1
        motors.questions.clear()
        after_a_spoiled_one = bus.sync_read("Present_Position", normalize=False, num_retry=3)
        check("a spoiled answer is asked for once more", after_a_spoiled_one == dict.fromkeys(JOINTS, 0) and len(motors.questions) == 2, (after_a_spoiled_one, motors.questions))
        next_step(bus)
        bus.sync_read("Present_Position", normalize=False, num_retry=3)

        def questions_until_it_gives_up(read, retries):
            next_step(bus)
            motors.questions.clear()
            with contextlib.suppress(ConnectionError):
                read("Present_Position", normalize=False, num_retry=retries)
                raise AssertionError("an arm of which one motor is silent was read")
            return len(motors.questions)

        motors.silent = {3}
        asked = [[questions_until_it_gives_up(read, retries) for retries in (3, 0)] for read in (bus.sync_read, bus.bus.sync_read)]
        check("with a silent motor it gives up after as many questions as without the log", asked == [[4, 1], [4, 1]], asked)
        motors.silent = set()
        next_step(bus)
        motors.tell(3, position=1234)
        check("and goes on when it answers again", bus.sync_read("Present_Position", normalize=False, num_retry=3)["elbow_flex"] == 1234)
        bus.disconnect(disable_torque=False)
        _, rows = log()
    check("the log says what failed", sum(row[0] == "failed" for row in rows) == 4, [row for row in rows if row[0] == "failed"])
    check("... and goes on afterwards", [row[0] for row in rows if row[0] != "code"][-1] == "reading", rows[-2:])


@contextlib.contextmanager
def in_pretend_time(motors):
    clock = motors.clock = test_motor_log.Clock()
    with (
        unittest.mock.patch.object(scservo_sdk.port_handler.PortHandler, "getCurrentTime", lambda _: clock.t * 1000),
        unittest.mock.patch.object(play_on_arm, "time", clock),
        unittest.mock.patch.object(motor_log, "time", clock),
    ):
        yield clock


def start_well_after_late_answers_and_faults():
    luck = random.Random(3)
    truth = {"Operating_Mode": dict.fromkeys(JOINTS, 1), "Torque_Enable": dict.fromkeys(JOINTS, 0), "Present_Voltage": dict.fromkeys(JOINTS, 46)}
    cases = [({question: 0.16, question + 1: 0.13}, False) for question in range(3, 20)]
    cases += [({question: 0.16}, True) for question in range(3, 20)]
    cases += [({question: None}, False) for question in range(3, 20)]
    for _ in range(300):
        cases.append(({luck.randrange(1, 25): luck.choice([None, luck.uniform(0, 0.6)]) for _ in range(luck.randrange(1, 7))}, luck.random() < 0.2))
    must_start = [case for case in cases if len(case[0]) == 1 and not case[1]] + cases[:17]
    started = 0
    for delays, resets_fail in cases:
        motors = PretendMotors()
        for number, memory in motors.memory.items():
            motors.tell(number, volts=46)
            memory[33] = 1
        motors.delay_of, motors.resets_fail = lambda question: delays.get(question, 0.0), resets_fail
        with in_pretend_time(motors):
            try:
                with opened(motors, handshake=False) as (bus, _, _):
                    motors.delay_of = lambda question: 0.0
                    started += 1
                    said = {name: bus.sync_read(name, normalize=False) for name in truth}
            except motor_log.OutOfStep:
                if (delays, resets_fail) in must_start or not motors.is_closed:
                    check(f"with the answers {delays}, {resets_fail}, the arm may be refused, and its port is closed", False, (motors.is_closed, motors.questions[-4:]))
                continue
        if said != truth:
            check(f"answers that come late or never at the start, {delays}, {resets_fail}, spoil no later answer", False, said)
    check(f"answers that come late or never at the start spoil no later answer, {len(cases)} ways, of which {started} start", started > 0.8 * len(cases), started)

    motors = PretendMotors()
    motors.delay_of = lambda question: None if question > 2 else 0.0
    with in_pretend_time(motors):
        try:
            with opened(motors, handshake=False):
                started = True
        except ConnectionError:
            started = False
    check("motors that go silent at the start are not driven", not started)

    for question in range(1, 18):
        motors = PretendMotors()
        motors.error, motors.breaks = OSError("one fault"), lambda _: len(motors.questions) == question
        with in_pretend_time(motors), opened(motors, handshake=False) as (bus, _, _):
            said = bus.sync_read("Present_Voltage", normalize=False)
        check(f"a fault at question {question} at the start spoils no later answer", said == dict.fromkeys(JOINTS, 0), said)


def end_as_without_log(error, address, after_goals, after_bytes):
    def outcome(with_log):
        motors = PretendMotors()
        for number, memory in motors.memory.items():
            motors.tell(number, volts=46, position=test_play_on_arm.REST[number - 1])
        goals = []
        answer_to = motors.answer_to

        def follow(number, instruction, said):
            answer = answer_to(number, instruction, said)
            if instruction == SYNC_WRITE:
                goals.append(bytes(said))
                for memory in motors.memory.values():
                    memory[56:58] = memory[42:44]
            if len(goals) >= after_goals and not motors.error and instruction == SYNC_READ and said[0] == address:
                motors.error = error("one fault")
                motors.breaks_after = after_bytes
            return answer

        motors.answer_to = follow
        clock = test_motor_log.Clock()
        with unittest.mock.patch.object(play_on_arm, "time", clock), unittest.mock.patch.object(motor_log, "time", clock), opened(motors) as (bus, _, said):
            with unittest.mock.patch("builtins.input", lambda _: ""), contextlib.redirect_stderr(said):
                try:
                    code = play_on_arm.play(bus if with_log else bus.bus, REFERENCE_CALIBRATION, test_motor_log.short_recording(1)[::3], 1)
                except BaseException as caught:
                    code = type(caught).__name__
        assert motors.error and motors.breaks_after is None, "the fault did not happen"
        return code, goals, [memory[40] for memory in motors.memory.values()]

    return outcome(False), outcome(True)


def pass_on_every_fault():
    luck = random.Random(1)
    play_on_arm.socket = test_play_on_arm.FakeSocket()
    with unittest.mock.patch.dict(globals(), SECONDS_A_BYTE=0):
        for error in (OSError, ConnectionError, ValueError, RuntimeError, KeyboardInterrupt):
            for address, after_goals, after_bytes in (
                (56, luck.randrange(3, 100), 12), (56, luck.randrange(3, 100), luck.randrange(0, 42)), (40, 90, luck.randrange(0, 42))
            ):
                without, with_log = end_as_without_log(error, address, after_goals, after_bytes)
                what = f"{error.__name__} after {after_bytes} bytes about the {'positions' if address == 56 else 'torque'}"
                # Within the first bytes, such an error makes LeRobot itself refuse to switch the motors off.
                is_better = any(without[2]) and not any(with_log[2])
                check(f"{what}: the program ends as without the log, after {len(without[1])} goals, or better", with_log[:2] == without[:2] and (with_log == without or is_better), (without[0], len(without[1]), without[2], with_log[0], len(with_log[1]), with_log[2]))


def let_go_after_a_fault_while_holding():
    for error, after_bytes in itertools.product((OSError, ConnectionError, RuntimeError), (0, 7, 8, 20, 36, 41)):
        left_on, caught = [], []
        for with_log in (False, True):
            motors = PretendMotors()
            with opened(motors) as (watched, _, said):
                bus = watched if with_log else watched.bus
                bus.enable_torque(num_retry=3)
                watched.motors_are_on = True
                motors.error, motors.breaks_after = error("one fault"), after_bytes
                try:
                    bus.sync_read("Torque_Enable", normalize=False, num_retry=3)
                except error as raised:
                    caught.append(raised)
                with contextlib.redirect_stderr(said), unittest.mock.patch.object(play_on_arm, "time", test_motor_log.Clock()):
                    play_on_arm.release(bus)
            left_on.append([memory[40] for memory in motors.memory.values()])
        check(f"{error.__name__} after {after_bytes} bytes while the arm is held: the program hears of it, and can switch off as many motors as without the log", len(caught) == 2 and left_on[0] == left_on[1], (caught, left_on))


if __name__ == "__main__":
    log_what_lies_in_the_motors()
    get_over_spoiled_and_missing_answers()
    start_well_after_late_answers_and_faults()
    pass_on_every_fault()
    let_go_after_a_fault_while_holding()
    print("\nAll checks of the motor log on a pretend cable passed.")
