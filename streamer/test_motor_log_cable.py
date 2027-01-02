#!/usr/bin/env python3
import contextlib
import io
import json
import os
import pathlib
import sys
import tempfile
import time
import unittest.mock

import scservo_sdk.port_handler

import motor_log
import stream_angles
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

        @property
        def in_waiting(self):
            return len(self.coming) if time.perf_counter() >= self.ready_at else 0

        def read(self, size=1):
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
        bus.disconnect(disable_torque=False)
        header, rows = log()
    check("the program gets the positions that LeRobot itself reads, in ticks and in degrees", (in_degrees, in_ticks) == (plain[True], plain[False]), (in_degrees, in_ticks, plain))
    check("... the volts, too, and one motor alone", volts == {j: truth[j]["volts"] for j in JOINTS} and one == {"elbow_flex": truth["elbow_flex"]["position"]}, (volts, one))
    check("... with one question on the cable instead of two", questions == [(SYNC_READ, 56, 15)], questions)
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

        def questions_until_it_gives_up(read):
            time.sleep(0.02)
            motors.questions.clear()
            with contextlib.suppress(ConnectionError):
                read("Present_Position", normalize=False, num_retry=3)
                raise AssertionError("an arm of which one motor is silent was read")
            return len(motors.questions)

        motors.silent = {3}
        with_log, without = questions_until_it_gives_up(bus.sync_read), questions_until_it_gives_up(bus.bus.sync_read)
        check("with a silent motor it gives up after as many questions as without the log", with_log == without == 4, (with_log, without))
        motors.silent = set()
        time.sleep(0.02)
        motors.tell(3, position=1234)
        check("and goes on when it answers again", bus.sync_read("Present_Position", normalize=False, num_retry=3)["elbow_flex"] == 1234)
        bus.disconnect(disable_torque=False)
        _, rows = log()
    check("the log says what failed", sum(row[0] == "failed" for row in rows) == 3, [row for row in rows if row[0] == "failed"])
    check("... and goes on afterwards", rows[-1][0] == "reading", rows[-1])


if __name__ == "__main__":
    log_what_lies_in_the_motors()
    get_over_spoiled_and_missing_answers()
    print("\nAll checks of the motor log on a pretend cable passed.")
