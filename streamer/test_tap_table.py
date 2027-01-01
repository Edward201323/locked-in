#!/usr/bin/env python3
import builtins
import contextlib
import io
import json
import math
import pathlib
import random
import signal
import subprocess
import sys
import tempfile
import unittest.mock

import numpy as np

import play_on_arm
import tap_table
from stream_angles import JOINTS
from table_touches import JOINT_MAP
from tap_table import CHECK_SPOTS, SPOTS
from test_play_on_arm import CAL, REST, Clock, FakeBus, FakeSocket, speed_of, steps_of

WIDE = (3.0, 3.0, 5.0)
MOST_MM_PUSHED = 15
HOME_IS_WITHIN_TICKS = 12
SHAPE = tap_table.ArmShape()
tap_table.ArmShape = lambda: SHAPE
FREE = subprocess.CompletedProcess([], 0, "the arm stays clear", "")


class DatedClock(Clock):
    def strftime(self, format):
        return "pretend.json"


class TableBus(FakeBus):
    def __init__(self, clock, secret=(0, 0, 0), table_mm=0.0, uneven_mm=0.0, things=(), gives_way=0.0, volts=None, seed=1, start=REST, **more):
        super().__init__(clock, start, **more)
        self.zeros = tap_table.Zeros(CAL, JOINT_MAP, WIDE)
        self.secret = np.array([0, *secret, 0, 0], float)
        self.table_mm, self.things, self.gives_way, self.volts = table_mm, things, gives_way, volts
        self.bumps = np.random.default_rng(seed).normal(size=(40, 40)) * uneven_mm
        self.pushed_mm = 0.0
        self.lies_at = self.zeros.shape.lowest_points(self.zeros.pose_of(start) + self.secret)[0]

    def tip_above_table(self, ticks) -> float:
        x, y, z = self.zeros.shape.lowest_points(self.zeros.pose_of(ticks) + self.secret)[0]
        floor = self.table_mm + self.bumps[int(x // 25) % 40, int(y // 25) % 40]
        for middle, height in self.things:
            if abs(x - middle[0]) < 30 and abs(y - middle[1]) < 30:
                floor += height
        if math.dist((x, y), self.lies_at[:2]) < 60:
            floor = min(floor, self.lies_at[2] - 1)
        return z - floor

    def _advance(self):
        if self.clock.t == self.updated:
            return
        before = list(self.position)
        super()._advance()
        if not self.stiff or min(self.tip_above_table(self.position), 50) > 0.05:
            return
        pushed = max(0.0, -self.tip_above_table(self.goal))
        lowest = -self.gives_way * pushed
        self.pushed_mm = max(self.pushed_mm, pushed * (1 - self.gives_way))
        if self.tip_above_table(self.position) >= min(lowest, self.tip_above_table(before)):
            return
        free, blocked = 0.0, 1.0
        for _ in range(12):
            share = (free + blocked) / 2
            there = [a + share * (b - a) for a, b in zip(before, self.position)]
            free, blocked = (share, blocked) if self.tip_above_table(there) >= lowest else (free, share)
        self.position = [a + free * (b - a) for a, b in zip(before, self.position)]

    def sync_read(self, name, normalize=True, num_retry=0):
        answer = super().sync_read(name, normalize, num_retry)
        if name == "Present_Voltage" and self.volts and self.volts[0] <= self.clock.t < self.volts[1]:
            return dict.fromkeys(JOINTS, round(self.volts[2] * 10))
        return answer


@contextlib.contextmanager
def pretending(clock, simulator_says=FREE):
    with tempfile.TemporaryDirectory() as folder, contextlib.ExitStack() as patches:
        taps = pathlib.Path(folder) / "taps"
        for patch in (
            unittest.mock.patch.object(play_on_arm, "time", clock),
            unittest.mock.patch.object(tap_table, "time", clock),
            unittest.mock.patch.object(play_on_arm, "socket", FakeSocket()),
            unittest.mock.patch.object(tap_table, "TAPS", taps),
            unittest.mock.patch.object(builtins, "input", lambda prompt="": ""),
            unittest.mock.patch.object(tap_table.subprocess, "run", side_effect=[simulator_says] * 2),
        ):
            patches.enter_context(patch)
        yield taps


def run(name, only_one=False, ctrl_c_at=(), simulator_says=FREE, unsure=WIDE, stays_stiff=False, **table):
    clock = DatedClock()
    bus = TableBus(clock, **table)
    for t in ctrl_c_at:
        clock.events.append((t, lambda: signal.raise_signal(signal.SIGINT)))
    zeros = tap_table.Zeros(CAL, JOINT_MAP, unsure)
    output = io.StringIO()
    with pretending(clock, simulator_says) as taps:
        with contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
            bus.code = tap_table.run(bus, CAL, zeros, only_one)
        bus.saved = [json.loads(file.read_text()) for file in taps.glob("*.json")] if taps.exists() else []
    bus.said, bus.found = output.getvalue(), zeros.found.off[:3]
    assert signal.getsignal(signal.SIGINT) is signal.default_int_handler, "Ctrl-C handler not restored"
    assert bus.torque == stays_stiff, "torque left on"
    assert bus.pushed_mm <= MOST_MM_PUSHED, f"{name}: a goal lay {bus.pushed_mm:.1f} mm below what the gripper touched"
    print(f"\n{name}: exit {bus.code}, {clock.t:.0f} s, goals at most {bus.pushed_mm:.1f} mm below what it touched")
    print("    | " + bus.said.strip().replace("\n", "\n    | "))
    return bus


def is_home(bus) -> bool:
    return play_on_arm.farthest(bus.released_at, REST) <= HOME_IS_WITHIN_TICKS


def stopped(name, why, **how):
    bus = run(name, **how)
    assert bus.code == 1 and why in bus.said, f"{name}: it must stop and say {why!r}"
    assert "±" not in bus.said, f"{name}: it must report no zeros"
    return bus


def stopped_and_went_home(name, why, **how):
    bus = stopped(name, why, **how)
    assert is_home(bus), f"{name}: let go away from rest"
    return bus


def find_the_zeros():
    joint_map = JOINT_MAP.read_bytes()
    secret = np.array([3.0, -2.5, 4.0])
    bus = run("Zeros that are off", secret=secret)
    assert np.abs(bus.found - secret).max() < 1.2, (bus.found, secret)
    assert "predict the two touches better" in bus.said and bus.code == 0
    assert len(bus.saved[0]["touches"]) == len(SPOTS) + len(CHECK_SPOTS) and is_home(bus)
    assert JOINT_MAP.read_bytes() == joint_map, "it must leave joint_map.txt as it is"
    fastest = max(speed_of(step) for step in steps_of(bus.sent))
    assert fastest <= 31, f"{fastest:.0f} degrees per second"
    assert bus.pushed_mm < 3.5, f"a goal lay {bus.pushed_mm:.1f} mm below the table"


def keep_zeros_that_are_right():
    bus = run("Zeros that were right, on an uneven table", uneven_mm=1.0, unsure=(1.7, 0.6, 0.9), seed=3)
    assert np.abs(bus.found).max() < 1.5 and is_home(bus)


def say_when_the_taps_disagree():
    bus = run("A lift further off than it should be", secret=(6, 0, 0), unsure=(1.7, 0.6, 0.9))
    assert bus.code == 1 and is_home(bus)
    assert "Keep the zeros before: shoulder_lift" in bus.said, "it must say which zero differs"
    zeros = tap_table.Zeros(CAL, JOINT_MAP, WIDE)
    for before, now, better in (((3, 1), (1, 1), True), ((1, 1), (3, 1), False)):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            told = tap_table.report(zeros, tap_table.Result(zeros.found, zeros.found, np.array(before), np.array(now)))
        assert told == better and ("Keep the zeros before" in output.getvalue()) != better, output.getvalue()


def tap_only_once():
    bus = run("One tap", only_one=True)
    assert bus.code == 0 and is_home(bus) and "±" not in bus.said
    assert len(bus.saved[0]["touches"]) == 1 and len(bus.saved[0]["steps"]) > 600


def stop_at_a_wrong_table():
    for name, how in (("No table", {"table_mm": -400}), ("A table 8 cm too low", {"table_mm": -80})):
        bus = stopped_and_went_home(name, "No table down to", **how)
        lowest = min(bus.zeros.heights(*bus.sent))
        assert lowest > -tap_table.MOST_MM_BELOW_TABLE - 1, f"{lowest:.0f} mm"
    stopped_and_went_home("A soft table", "Something gives way", gives_way=0.7)
    stopped_and_went_home("A box under the way down", "Something is in the way", things=[((190, -40), 70)])
    stopped_and_went_home("A book on the table", "don't fit together", things=[((273, -63), 9)], unsure=(1.7, 0.6, 0.9))


def stop_when_a_joint_or_the_supply_fails():
    lift = JOINTS.index("shoulder_lift")
    bus = TableBus(Clock())
    halfway = (REST[lift] + bus.zeros.ticks_of(bus.zeros.way_down(tap_table.READY, np.array([tap_table.READY_MM]))[0])[lift]) / 2
    bus = stopped_and_went_home("A stuck shoulder", "shoulder_lift is", wall=(lift, halfway))
    behind = (max(pose[lift] for pose in bus.sent) - halfway) / play_on_arm.TICKS_PER_DEGREE
    assert behind < tap_table.MOST_DEGREES_BEHIND_ON_THE_WAY + 1, f"{behind:.1f} degrees"
    stopped_and_went_home("A weak supply", "the supply is down to 4.1 V", volts=(9, 9.5, 4.1))
    bus = run("One low reading of the supply", volts=(9, 9.03, 4.1), only_one=True)
    assert bus.code == 0
    bus = stopped("Servos that restart", "servos restarted", silent=(9, 9.3), reboot_at=9.1)
    assert bus.goals_after_reboot <= 1
    stopped_and_went_home("Servos silent for a moment", "answering again", silent=(9, 9.6))
    bus = run("Servos silent for a moment on the way home", silent=(27, 27.6), only_one=True)
    assert bus.code == 0 and is_home(bus)
    stopped("Servos silent for good", "unplug its power supply", silent=(9, 1e9), stays_stiff=True)


def stop_when_told():
    for t in random.Random(4).sample([x / 4 for x in range(8, 120)], 8):
        bus = stopped_and_went_home(f"Ctrl-C after {t} s", "Stopping early", ctrl_c_at=(t,), secret=(2, 1, -3))
        assert bus.clock.t < t + 20
    bus = stopped("Ctrl-C twice", "Letting go of the arm now", ctrl_c_at=(8, 8.2))
    assert bus.clock.t < 9


def move_only_when_all_is_well():
    away = list(REST)
    away[1] += 400
    for name, why, how in (
        ("Not at rest", "not in its rest position", {"start": away}),
        ("The simulator finds something in the way", "in the table", {"simulator_says": subprocess.CompletedProcess([], 1, "in the table in 3", "")}),
        ("No simulator", "Build it first", {"simulator_says": FileNotFoundError("no such file")}),
    ):
        bus = stopped(name, why, **how)
        assert not bus.torque_ever and not bus.saved, f"{name}: the motors came on"


def move_only_when_asked():
    for words, live in (([], False), (["--one"], False), (["--live"], True)):
        opened = []

        def open_bus(*args, **more):
            opened.append(args)
            raise ConnectionError("pretend")

        output = io.StringIO()
        with pretending(Clock()), unittest.mock.patch.object(sys, "argv", ["tap_table.py", "--port", "none", *words]):
            with unittest.mock.patch.object(tap_table, "open_bus", open_bus), contextlib.redirect_stdout(output):
                with contextlib.suppress(SystemExit):
                    tap_table.main()
        assert bool(opened) == live, words
        assert live or "Nothing was moved" in output.getvalue()


def find_many_secret_zeros():
    draw = np.random.default_rng(7)
    for number in range(4):
        unsure = [WIDE, (1.7, 0.6, 0.9)][number % 2]
        secret = draw.normal(size=3) * unsure
        bus = run(f"Secret zeros {secret.round(1)}", secret=secret, unsure=unsure, uneven_mm=1.0, seed=number, table_mm=draw.normal())
        assert is_home(bus)
        if "±" in bus.said:
            assert np.abs(bus.found - secret).max() < 2.5, (secret, bus.found)
        else:
            assert "Stopped: " in bus.said


def main():
    find_the_zeros()
    keep_zeros_that_are_right()
    say_when_the_taps_disagree()
    tap_only_once()
    stop_at_a_wrong_table()
    stop_when_a_joint_or_the_supply_fails()
    stop_when_told()
    move_only_when_all_is_well()
    move_only_when_asked()
    find_many_secret_zeros()
    print("\nAll checks of tapping the table passed.")


if __name__ == "__main__":
    main()
