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
            memory[3:5] = two_bytes(STS3215)
            memory[9:11], memory[11:13] = two_bytes(joint["range_min"]), two_bytes(joint["range_max"])
            memory[31:33] = two_bytes(joint["homing_offset"], 11)
            memory[18], memory[33] = 4, 0
        self.silent, self.spoils_next, self.questions = set(), 0, []
        self.late_question, self.late_answer = None, b""
        self.breaks = self.error = None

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
        answer, late = self.answer_to(number, instruction, said), self.late_answer
        self.late_answer = b""
        if len(self.questions) == self.late_question:
            self.late_answer = answer
            return late
        return late + answer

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
            self.coming, self.ready_at = b"", 0.0
            motors.serial = self

        @property
        def in_waiting(self):
            return len(self.coming) if time.perf_counter() >= self.ready_at else 0

        def read(self, size=1):
            if motors.breaks and motors.breaks(self.coming):
                error, motors.breaks = motors.error, None
                raise error
            now = self.coming[: min(size, self.in_waiting)]
            self.coming = self.coming[len(now) :]
            return now

        def write(self, packet):
            answer = motors.answer(list(packet))
            self.coming += answer
            self.ready_at = time.perf_counter() + (len(packet) + len(answer)) * SECONDS_A_BYTE
            return len(packet)

        def flush(self):
            pass

        def reset_input_buffer(self):
            self.coming = b""

        def reset_output_buffer(self):
            pass

        def close(self):
            pass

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
        time.sleep(0.02)
        in_ticks, volts = bus.sync_read("Present_Position", normalize=False, num_retry=3), bus.sync_read("Present_Voltage", normalize=False, num_retry=3)
        questions = list(motors.questions)
        time.sleep(0.02)
        in_degrees = bus.sync_read("Present_Position", num_retry=1)
        one = bus.sync_read("Present_Position", motors="elbow_flex", normalize=False, num_retry=3)
        for name in ("shoulder_pan", "wrist_roll"):
            motors.memory[REFERENCE_CALIBRATION[name]["id"]][40] = 1
        bus.looked_at -= 10
        motors.questions.clear()
        held, asked = bus.sync_read("Torque_Enable", normalize=False, num_retry=3), list(motors.questions)
        bus.disconnect(disable_torque=False)
        header, rows = log()
    check("the program gets the positions that LeRobot itself reads, in ticks and in degrees", (in_degrees, in_ticks) == (plain[True], plain[False]), (in_degrees, in_ticks, plain))
    check("... the volts, too, and one motor alone", volts == {j: truth[j]["volts"] for j in JOINTS} and one == {"elbow_flex": truth["elbow_flex"]["position"]}, (volts, one))
    check("... with one question on the cable instead of two", questions == [(SYNC_READ, 56, 15)], questions)
    check("... and which motors hold", held == {joint: int(joint in ("shoulder_pan", "wrist_roll")) for joint in JOINTS} and asked == [(SYNC_READ, 40, 31)], (held, asked))
    reading = {name: values[0] for name, values in motor_log.columns_of(header, rows, "reading").items()}
    wrong = {name: reading[name] for name in truth["gripper"] if reading[name] != [truth[joint][name] for joint in JOINTS]}
    check("the log has every value that lies in the motors", not wrong, wrong)
    settings = header["settings"]["elbow_flex"]
    low = REFERENCE_CALIBRATION["elbow_flex"]["range_min"]
    check("... and their settings", settings["Phase"] == 4 and settings["Min_Position_Limit"] == low and settings["Model_Number"] == STS3215, settings)
    check("nothing is complained about", "The log" not in said.getvalue(), said.getvalue())


def get_over_spoiled_and_missing_answers():
    motors = PretendMotors()
    with opened(motors) as (bus, log, _):
        bus.motors_are_on = True
        time.sleep(0.02)
        motors.spoils_next = 1
        motors.questions.clear()
        after_a_spoiled_one = bus.sync_read("Present_Position", normalize=False, num_retry=3)
        check("a spoiled answer is asked for once more", after_a_spoiled_one == dict.fromkeys(JOINTS, 0) and len(motors.questions) == 2, (after_a_spoiled_one, motors.questions))
        time.sleep(0.02)
        bus.sync_read("Present_Position", normalize=False, num_retry=3)

        def questions_until_it_gives_up(read, retries):
            time.sleep(0.02)
            motors.questions.clear()
            with contextlib.suppress(ConnectionError):
                read("Present_Position", normalize=False, num_retry=retries)
                raise AssertionError("an arm of which one motor is silent was read")
            return len(motors.questions)

        motors.silent = {3}
        asked = [[questions_until_it_gives_up(read, retries) for retries in (3, 0)] for read in (bus.sync_read, bus.bus.sync_read)]
        check("with a silent motor it gives up after as many questions as without the log", asked == [[4, 1], [4, 1]], asked)
        motors.silent = set()
        time.sleep(0.02)
        motors.tell(3, position=1234)
        check("and goes on when it answers again", bus.sync_read("Present_Position", normalize=False, num_retry=3)["elbow_flex"] == 1234)
        bus.disconnect(disable_torque=False)
        _, rows = log()
    check("the log says what failed", sum(row[0] == "failed" for row in rows) == 4, [row for row in rows if row[0] == "failed"])
    check("... and goes on afterwards", rows[-1][0] == "reading", rows[-1])


def start_well_after_late_answers_and_faults():
    motors = PretendMotors()
    with opened(motors, handshake=False) as (bus, _, _):
        asked_while_opening = len(motors.questions)
    for question, is_late in itertools.product(range(1, asked_while_opening + 1), (True, False)):
        motors = PretendMotors()
        motors.late_question = question if is_late else None
        motors.error = None if is_late else OSError("one fault")
        motors.breaks = None if is_late else lambda _: len(motors.questions) == question
        for number, memory in motors.memory.items():
            motors.tell(number, volts=46, position=1000 + number)
            memory[33] = 1
        with opened(motors, handshake=False) as (bus, _, _):
            try:
                said = tuple(bus.sync_read(name, normalize=False) for name in ("Operating_Mode", "Torque_Enable", "Present_Voltage", "Present_Position"))
            except ConnectionError as error:
                said = error
        truth = (dict.fromkeys(JOINTS, 1), dict.fromkeys(JOINTS, 0), dict.fromkeys(JOINTS, 46), {joint: 1000 + REFERENCE_CALIBRATION[joint]["id"] for joint in JOINTS})
        what = "an answer that comes late" if is_late else "a fault"
        check(f"{what}, at question {question} of {asked_while_opening} at the start, spoils no later answer", said == truth, said)


def end_as_without_log(error, address, after_goals, motor):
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
                motors.breaks = lambda coming: coming[:3] == bytes([0xFF, 0xFF, motor])
            return answer

        motors.answer_to = follow
        clock = test_motor_log.Clock()
        with unittest.mock.patch.object(play_on_arm, "time", clock), unittest.mock.patch.object(motor_log, "time", clock), opened(motors) as (bus, _, said):
            with unittest.mock.patch("builtins.input", lambda _: ""), contextlib.redirect_stderr(said):
                try:
                    code = play_on_arm.play(bus if with_log else bus.bus, REFERENCE_CALIBRATION, test_motor_log.short_recording(1)[::3], 1)
                except BaseException as caught:
                    code = type(caught).__name__
        assert motors.error and not motors.breaks, "the fault did not happen"
        return code, goals, [memory[40] for memory in motors.memory.values()]

    return outcome(False), outcome(True)


def pass_on_every_fault():
    luck = random.Random(1)
    play_on_arm.socket = test_play_on_arm.FakeSocket()
    with unittest.mock.patch.dict(globals(), SECONDS_A_BYTE=0):
        for error in (OSError, ConnectionError, ValueError, RuntimeError, KeyboardInterrupt):
            for address, after_goals in ((56, luck.randrange(3, 100)), (40, 90)):
                motor = luck.randrange(1, 7)
                without, with_log = end_as_without_log(error, address, after_goals, motor)
                what = f"{error.__name__} while motor {motor} answers about {'its position' if address == 56 else 'its torque'}"
                check(f"{what}: the program ends as without the log, after {len(without[1])} goals", with_log == without, (without[0], len(without[1]), without[2], with_log[0], len(with_log[1]), with_log[2]))


def let_go_after_a_fault_while_holding():
    for error in (OSError, ConnectionError, RuntimeError):
        left_on = []
        for with_log in (False, True):
            motors = PretendMotors()
            with opened(motors) as (watched, _, said):
                bus = watched if with_log else watched.bus
                bus.enable_torque(num_retry=3)
                watched.motors_are_on, watched.looked_at = True, -10
                motors.error, motors.breaks = error("one fault"), lambda coming: coming[:3] == b"\xff\xff\x02"
                with contextlib.suppress(error):
                    bus.sync_read("Torque_Enable", normalize=False, num_retry=3)
                with contextlib.redirect_stderr(said), unittest.mock.patch.object(play_on_arm, "time", test_motor_log.Clock()):
                    play_on_arm.release(bus)
            left_on.append([memory[40] for memory in motors.memory.values()])
        check(f"{error.__name__} while the arm is held: as many motors are switched off as without the log", left_on[0] == left_on[1], left_on)


if __name__ == "__main__":
    log_what_lies_in_the_motors()
    get_over_spoiled_and_missing_answers()
    start_well_after_late_answers_and_faults()
    pass_on_every_fault()
    let_go_after_a_fault_while_holding()
    print("\nAll checks of the motor log on a pretend cable passed.")
