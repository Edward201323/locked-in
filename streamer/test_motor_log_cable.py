#!/usr/bin/env python3
import collections
import contextlib
import io
import itertools
import json
import os
import pathlib
import random
import signal
import sys
import tempfile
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
RUNS = 40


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
        self.silent, self.share_spoiled, self.packets = set(), 0.0, []
        self.breaks_at = self.breaks_after = self.error = None
        self.luck, self.share_late = random.Random(1), 0.0
        self.clock = None

    def answer(self, packet):
        number, _, instruction, *said, _ = packet[2:]
        self.packets.append((self.clock.t, bytes(packet)))
        if len(self.packets) == self.breaks_at:
            self.breaks_after = self.luck.randrange(0, 42)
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
                if first == 42:
                    self.memory[rest[at]][56:58] = self.memory[rest[at]][42:44]
            return b""
        if instruction == WRITE:
            self.memory[number][said[0] : said[0] + len(said) - 1] = bytes(said[1:])
        return b"" if number == EVERYONE else self.packet_of(number, b"")

    def packet_of(self, number, data):
        if number in self.silent:
            return b""
        body = bytes([number, len(data) + 2, 0, *data])
        check = ~sum(body) & 0xFF
        if self.luck.random() < self.share_spoiled:
            check ^= 0xFF
        return b"\xff\xff" + body + bytes([check])


def cable_to(motors):
    class Serial:
        baudrate, is_open = 1_000_000, True

        def __init__(self, *_, **__):
            self.coming, self.on_the_way = b"", []

        @property
        def in_waiting(self):
            while self.on_the_way and self.on_the_way[0][0] <= motors.clock.t:
                self.coming += self.on_the_way.pop(0)[1]
            return len(self.coming)

        def read(self, size=1):
            if motors.breaks_after is not None:
                size = min(size, motors.breaks_after)
            if motors.breaks_after == 0:
                motors.breaks_after = None
                raise motors.error("one fault")
            if not self.in_waiting:
                motors.clock.sleep(0.0001)
            now = self.coming[: min(size, self.in_waiting)]
            self.coming = self.coming[len(now) :]
            if motors.breaks_after is not None:
                motors.breaks_after -= len(now)
            return now

        def write(self, packet):
            answer = motors.answer(list(packet))
            late = motors.luck.choice([0.03, 0.06, 0.16]) if motors.luck.random() < motors.share_late else motors.luck.random() * 0.001
            ready_at = motors.clock.t + (len(packet) + len(answer)) * SECONDS_A_BYTE + late
            self.on_the_way.append((max([ready_at, *(at for at, _ in self.on_the_way)]), answer))
            return len(packet)

        def flush(self):
            pass

        def reset_input_buffer(self):
            if self.in_waiting:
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


def run(seed, with_log):
    luck = random.Random(seed)
    motors = PretendMotors()
    motors.clock, motors.luck = test_motor_log.Clock(), random.Random(seed)
    for number, memory in motors.memory.items():
        memory[33], memory[62], memory[63] = 0, 46, 30 + number
        memory[56:58] = two_bytes(test_play_on_arm.REST[number - 1])
    trouble = luck.choice(["none", "spoiled answers", "late answers", "a silent motor", "an error", "Ctrl-C", "a motor lets go"])
    motors.share_spoiled = 0.01 if trouble == "spoiled answers" else 0.0
    motors.share_late = 0.02 if trouble == "late answers" else 0.0
    motors.error = luck.choice([OSError, ConnectionError, ValueError, RuntimeError, KeyboardInterrupt])
    motors.breaks_at = luck.randrange(1, 1200) if trouble == "an error" else None
    at = luck.uniform(0.5, 5)
    if trouble == "a silent motor":
        motors.clock.events += [(at, lambda: motors.silent.add(3)), (at + luck.choice([0.1, 0.3, 30]), motors.silent.clear)]
    if trouble == "a motor lets go":
        motors.clock.events.append((at, lambda: motors.memory[3].__setitem__(40, 0)))
    for press in (*((at, at + 0.3) if trouble == "Ctrl-C" else ()), 60, 60.3, 70, 70.3):
        motors.clock.events.append((press, lambda: signal.raise_signal(signal.SIGINT)))
    motors.clock.events.sort(key=lambda event: event[0])

    play_on_arm.socket = test_play_on_arm.FakeSocket()
    said, rows = io.StringIO(), None
    with tempfile.TemporaryDirectory() as folder:
        saved, logs = pathlib.Path(folder) / "my_leader_arm.json", pathlib.Path(folder) / "logs"
        saved.write_text(json.dumps(REFERENCE_CALIBRATION))
        with (
            unittest.mock.patch.object(scservo_sdk.port_handler.serial, "Serial", cable_to(motors)),
            unittest.mock.patch.object(scservo_sdk.port_handler.PortHandler, "getCurrentTime", lambda _: motors.clock.t * 1000),
            unittest.mock.patch.multiple(stream_angles, CALIBRATION_FILE=saved, watched=motor_log.watched if with_log else lambda bus, _: bus),
            unittest.mock.patch.object(play_on_arm, "time", motors.clock),
            unittest.mock.patch.multiple(motor_log, time=motors.clock, CLOSING_SECONDS=60),
            unittest.mock.patch.dict(os.environ, SO101_MOTOR_LOGS=str(logs)),
            unittest.mock.patch("builtins.input", lambda _: ""),
            contextlib.redirect_stdout(said),
            contextlib.redirect_stderr(said),
        ):
            try:
                bus, calibration = stream_angles.open_bus("pretend cable")
                outcome = play_on_arm.play(bus, calibration, test_motor_log.short_recording(seed)[::3], 1)
            except (Exception, KeyboardInterrupt) as error:
                outcome = f"{type(error).__name__}: {error}"
            for path in logs.glob("*/*.jsonl") if with_log else ():
                if isinstance(bus, motor_log.WatchedBus):
                    bus.log.close()
                _, rows = motor_log.read_log(path)
    lines = [line for line in said.getvalue().splitlines() if "log of the motors" not in line]
    return trouble, motors, outcome, lines, rows


def send_the_same_bytes_at_the_same_time():
    troubles = collections.Counter()
    for seed in range(RUNS):
        trouble, motors, outcome, lines, rows = run(seed, with_log=True)
        _, before, outcome_before, lines_before, _ = run(seed, with_log=False)
        what = f"seed {seed}, {trouble}"
        for number, (packet, other) in enumerate(itertools.zip_longest(motors.packets, before.packets)):
            if packet != other:
                check(f"{what}: packet {number} is as without the log", False, (packet, other))
        check_quietly = (outcome, lines, motors.memory) == (outcome_before, lines_before, before.memory)
        if not check_quietly:
            check(f"{what}: the program ends as without the log", False, (outcome, outcome_before, lines, lines_before))
        troubles[trouble] += len(motors.packets) > 50
        if trouble == "none":
            goals = [row[3] for row in rows if row[0] == "goals"]
            sent = [[int.from_bytes(packet[at : at + 2], "little") for at in range(8, 26, 3)] for _, packet in motors.packets if packet[4:7] == bytes([SYNC_WRITE, 42, 2])]
            if goals != sent or len(goals) < 200:
                check(f"{what}: the log has the goals that went out", False, (len(goals), len(sent)))
    check(f"{RUNS} plays from opening the port to letting go: each byte on the cable goes out at the same time as without the log", len(troubles) == 7 and min(troubles.values()) >= 2, troubles)


def log_what_lies_in_the_motors():
    motors = PretendMotors()
    motors.clock = test_motor_log.Clock()
    for number, memory in motors.memory.items():
        memory[56:58], memory[62], memory[63] = two_bytes(1000 + 300 * number if number > 1 else -700), 47 + number, 30 + number
    with (
        tempfile.TemporaryDirectory() as folder,
        unittest.mock.patch.object(scservo_sdk.port_handler.serial, "Serial", cable_to(motors)),
        unittest.mock.patch.object(scservo_sdk.port_handler.PortHandler, "getCurrentTime", lambda _: motors.clock.t * 1000),
        unittest.mock.patch.multiple(motor_log, time=motors.clock, CLOSING_SECONDS=60),
        unittest.mock.patch.dict(os.environ, SO101_MOTOR_LOGS=folder),
    ):
        saved = pathlib.Path(folder) / "my_leader_arm.json"
        saved.write_text(json.dumps(REFERENCE_CALIBRATION))
        with unittest.mock.patch.object(stream_angles, "CALIBRATION_FILE", saved):
            bus, _ = stream_angles.open_bus("pretend cable")
        in_degrees = bus.bus.sync_read("Present_Position", num_retry=1)
        bus.motors_are_on = True
        bus.sync_read("Present_Position", num_retry=1)
        bus.sync_read("Present_Position", normalize=False)
        bus.sync_read("Present_Voltage", normalize=False)
        bus.sync_read("Present_Temperature", motors="elbow_flex", normalize=False)
        bus.disconnect(disable_torque=False)
        _, rows = motor_log.read_log(next(pathlib.Path(folder).glob("*/*.jsonl")))
    logged = [(row[0], *row[3:]) for row in rows if row[0].startswith("read")]
    ticks = [-700, *(1000 + 300 * number for number in range(2, 7))]
    expected = [
        ("read", motor_log.IN_DEGREES, [in_degrees[joint] for joint in JOINTS]),
        ("read", "Present_Position", ticks),
        ("read", "Present_Voltage", [47 + number for number in range(1, 7)]),
        ("read_one", "Present_Temperature", "elbow_flex", 33),
    ]
    check("the log has what lies in the motors", logged == expected, logged)


if __name__ == "__main__":
    log_what_lies_in_the_motors()
    send_the_same_bytes_at_the_same_time()
    print("\nAll checks of the motor log on a pretend cable passed.")
