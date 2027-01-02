#!/usr/bin/env python3
import builtins
import concurrent.futures
import contextlib
import dataclasses
import io
import itertools
import json
import math
import os
import pathlib
import random
import re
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
from test_play_on_arm import CAL, REST, Clock, FakeBus, FakeSocket, speed_of

WIDE = (3.0, 3.0, 5.0)
MOST_MM_PUSHED = 15
MOST_DEGREES_PER_SECOND = 31
HOME_IS_WITHIN_TICKS = 12
SCENARIOS_AT_ONCE = 4
SHAPE = tap_table.ArmShape()
tap_table.ArmShape = lambda: SHAPE
FREE = subprocess.CompletedProcess([], 0, "the arm stays clear", "")


class DatedClock(Clock):
    def strftime(self, format):
        return "pretend.json"


class TableBus(FakeBus):
    def __init__(self, clock, secret=(0, 0, 0), table_mm=0.0, uneven_mm=0.0, things=(), gives_way=0.0, volts=None, mode=0, catches=None, moved_while_checking=False, cable=None, cable_from=None, springs=0, seed=1, start=REST, **more):
        super().__init__(clock, start, **more)
        self.zeros = tap_table.Zeros(CAL, JOINT_MAP, WIDE)
        self.secret = np.array([0, *secret, 0, 0], float)
        self.table_mm, self.things, self.gives_way, self.volts, self.mode = table_mm, things, gives_way, volts, mode
        self.moved_while_checking = moved_while_checking
        self.catches, self.caught = catches, False
        self.bumps = np.random.default_rng(seed).normal(size=(40, 40)) * uneven_mm
        self.cable, self.cable_from, self.is_there_a_cable = cable, cable_from, False
        self.springs, self.sprung_at = springs, None
        self.goes_where_it_is = []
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

    def where(self, spot):
        return self.zeros.shape.lowest_points(self.zeros.way_down(spot, np.array([0])))[0][:2]

    def _advance(self):
        if self.clock.t == self.updated:
            return
        before = list(self.position)
        super()._advance()
        if self.catches and self.stiff:
            joint, lowest_tick, spot_ticks = self.catches
            self.caught = self.caught or abs(self.position[0] - spot_ticks) < 20 and self.position[joint] > lowest_tick + 20
            if self.caught:
                self.position[joint] = max(self.position[joint], lowest_tick)
        if self.cable:
            joint, direction, tick = self.cable
            self.is_there_a_cable = self.is_there_a_cable or play_on_arm.farthest(self.position, self.cable_from) < 30
            if self.is_there_a_cable and direction * (self.position[joint] - tick) > 0:
                self.sprung_at = self.sprung_at or self.clock.t
                self.position[joint] = tick
            if self.sprung_at:
                sprung = min(self.springs, 200 * max(0, self.clock.t - self.sprung_at - 0.05))
                if direction * (self.position[joint] - tick) > -sprung:
                    self.position[joint] = tick - direction * sprung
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

    def sync_write(self, name, values, normalize=True, num_retry=0):
        sent = len(self.sent)
        super().sync_write(name, values, normalize, num_retry)
        self.goes_where_it_is += [self.goal == self.readings[-1][1]] * (len(self.sent) - sent)

    def sync_read(self, name, normalize=True, num_retry=0, motors=None):
        answer = super().sync_read(name, normalize, num_retry, motors)
        if motors:
            return answer
        if name == "Operating_Mode":
            return dict.fromkeys(JOINTS, self.mode)
        if name == "Present_Position" and self.moved_while_checking and len(self.readings) > 1:
            return {**answer, "elbow_flex": answer["elbow_flex"] - 40}
        if name == "Present_Voltage" and self.volts and self.volts[0] <= self.clock.t < self.volts[1]:
            return dict.fromkeys(JOINTS, round(self.volts[2] * 10))
        return answer


def nobody():
    raise AssertionError("it must not wait for someone when nothing was pulled back")


@contextlib.contextmanager
def pretending(clock, simulator_says=FREE, answer="yes", someone=nobody):
    with tempfile.TemporaryDirectory() as folder, contextlib.ExitStack() as patches:
        taps = pathlib.Path(folder) / "taps"
        for patch in (
            unittest.mock.patch.object(play_on_arm, "time", clock),
            unittest.mock.patch.object(tap_table, "time", clock),
            unittest.mock.patch.object(play_on_arm, "socket", FakeSocket()),
            unittest.mock.patch.object(tap_table, "TAPS", taps),
            unittest.mock.patch.object(builtins, "input", side_effect=[answer]),
            unittest.mock.patch.object(tap_table, "enter_pressed", someone),
            unittest.mock.patch.object(tap_table.subprocess, "run", side_effect=simulator_says if isinstance(simulator_says, list) else [simulator_says] * 2),
        ):
            patches.enter_context(patch)
        yield taps


def run(name, only_one=False, ctrl_c_at=(), simulator_says=FREE, answer="yes", unsure=WIDE, stays_stiff=False, someone=nobody, made=lambda bus: None, **table):
    clock = DatedClock()
    bus = TableBus(clock, **table)
    made(bus)
    for t in ctrl_c_at:
        clock.events.append((t, lambda: signal.raise_signal(signal.SIGINT)))
    zeros = tap_table.Zeros(CAL, JOINT_MAP, unsure)
    output = io.StringIO()
    with pretending(clock, simulator_says, answer, someone) as taps:
        with contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
            bus.code = tap_table.run(bus, CAL, zeros, only_one)
        bus.saved = [json.loads(file.read_text()) for file in taps.glob("*.json")] if taps.exists() else []
    bus.said, bus.found = output.getvalue(), zeros.found.off[:3]
    readings = {tuple(ticks) for _, ticks in bus.readings}
    moves = [(before, goal) for before, goal, is_where_it_is in zip(bus.sent, bus.sent[1:], bus.goes_where_it_is[1:]) if not is_where_it_is]
    fastest = max((speed_of(play_on_arm.farthest(*move)) for move in moves), default=0)
    assert fastest <= MOST_DEGREES_PER_SECOND, f"{name}: {fastest:.0f} degrees per second"
    if bus.sent:
        steps = bus.saved[0]["steps"]
        sent = iter(bus.sent)
        assert all(goal in sent for _, goal, _, _ in steps) and len(steps) >= len(bus.sent) - 20, f"{name}: goals not saved"
        assert all(tuple(measured) in readings and 4 < volts < 5 for _, _, measured, volts in steps), f"{name}: readings not saved"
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
    for joint, before, off in zip(("shoulder_lift", "elbow_flex", "wrist_flex"), bus.zeros.offsets[1:4], secret):
        printed = [float(number) for number in re.findall(r"-?\d+\.\d", re.search(rf"^{joint} .*$", bus.said, re.M)[0])]
        assert printed[0] == round(before, 1) and abs(printed[2] - before - off) < 1.3 and abs(printed[4] - before - off) < 1.3, printed
    assert bus.pushed_mm < 3.5, f"a goal lay {bus.pushed_mm:.1f} mm below the table"


def keep_zeros_that_are_right():
    bus = run("Zeros that were right, on an uneven table", uneven_mm=1.0, unsure=(1.7, 0.6, 0.9), seed=3)
    assert len(bus.saved[0]["touches"]) == len(SPOTS) + len(CHECK_SPOTS), "an uneven table of 1 mm must not stop it"
    assert np.abs(bus.found).max() < 1.5 and is_home(bus)


def say_when_the_taps_disagree():
    stopped_and_went_home("A lift far further off than it should be", "further than the way was checked for", secret=(9, 0, 0), unsure=(1.7, 0.6, 0.9))
    bus = run("A lift further off than it should be", secret=(4.6, 0, 0), unsure=(1.7, 0.6, 0.9))
    assert bus.code == 1 and is_home(bus)
    assert "Keep the zeros before: shoulder_lift" in bus.said, "it must say which zero differs"
    bus = run("A book under a touch kept aside", secret=(3, -2.5, 4), things=[(bus.where(CHECK_SPOTS[1]), 9)])
    assert np.abs(bus.found - (3, -2.5, 4)).max() < 1.2, "the touches kept aside must not change the zeros"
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
    for name, unsure, deepest in (("No table", WIDE, 66), ("No table, with zeros that are nearly sure", (1.7, 0.6, 0.9), 25), ("No table, zeros anywhere", (9, 9, 9), 66)):
        bus = stopped_and_went_home(name, "No table down to", table_mm=-400, unsure=unsure)
        lowest = min(bus.zeros.heights(*bus.sent))
        assert lowest > -deepest, f"{lowest:.0f} mm"
    stopped_and_went_home("A soft table", "Something gives way", gives_way=0.7)
    stopped_and_went_home("A box under the way down", "Something is in the way", things=[(TableBus(Clock()).where(SPOTS[0]), 70)])
    stopped_and_went_home("A book on the table", "don't fit together", things=[(TableBus(Clock()).where(SPOTS[5]), 12)], unsure=(1.7, 0.6, 0.9))


def go_home_when_stopped_before_the_first_goal():
    def moved_and_stopped_as_the_motors_go_on(bus):
        switch_on = bus.enable_torque

        def switch_on_and_stop(**more):
            switch_on(**more)
            bus.position[JOINTS.index("shoulder_lift")] += 69
            signal.raise_signal(signal.SIGINT)

        bus.enable_torque = switch_on_and_stop

    bus = run("Stopped before the first goal", made=moved_and_stopped_as_the_motors_go_on)
    assert bus.code and is_home(bus) and len(bus.sent) < 5 * play_on_arm.CONTROL_HZ, f"sent {len(bus.sent)} goals, let go at {bus.released_at}"


def stop_when_a_joint_or_the_supply_fails():
    lift = JOINTS.index("shoulder_lift")
    bus = TableBus(Clock())
    halfway = (REST[lift] + bus.zeros.ticks_of(bus.zeros.way_down(tap_table.READY, np.array([tap_table.READY_MM]))[0])[lift]) / 2
    bus = stopped_and_went_home("A stuck shoulder", "shoulder_lift is", wall=(lift, halfway))
    behind = (max(pose[lift] for pose in bus.sent) - halfway) / play_on_arm.TICKS_PER_DEGREE
    assert behind < 10, f"{behind:.1f} degrees"
    stopped("A stuck shoulder while the gripper shuts", "shoulder_lift is", wall=(lift, halfway), start=[*REST[:-1], 3000])
    above_the_second = bus.zeros.ticks_of(bus.zeros.way_down(SPOTS[1], np.array([tap_table.TRAVEL_MM]))[0])
    stopped_and_went_home("A cable that holds the arm just before it is above a spot", "shoulder_pan is", wall=(0, above_the_second[0] - 69))
    flex = JOINTS.index("wrist_flex")
    half_down = bus.zeros.ticks_of(bus.zeros.way_down(SPOTS[0], np.array([60]))[0])
    bus = stopped_and_went_home("A wrist that gets stuck in a tap", "wrist_flex is", catches=(flex, half_down[flex], half_down[0]))
    behind = (half_down[flex] - min(pose[flex] for pose in bus.sent if pose[0] == half_down[0])) / play_on_arm.TICKS_PER_DEGREE
    assert 5 < behind < 7, f"{behind:.1f} degrees"
    lift_ahead = halfway + 200
    bus = stopped("A shoulder stuck on the way home", "Could not get back to rest", catches=(lift, lift_ahead, half_down[0]), only_one=True)
    behind = (lift_ahead - min(pose[lift] for pose in bus.sent[len(bus.sent) // 2 :])) / play_on_arm.TICKS_PER_DEGREE
    assert behind < 9, f"{behind:.1f} degrees"
    elbow = JOINTS.index("elbow_flex")
    bus = stopped("An elbow stuck after a tap", "Could not get back to rest", catches=(elbow, 2300, half_down[0]), only_one=True)
    sent_when_stuck = [pose[elbow] for pose in bus.sent[len(bus.sent) // 2 :]]
    behind = (2300 - min(sent_when_stuck)) / play_on_arm.TICKS_PER_DEGREE
    assert 9 < behind < 13, f"{behind:.1f} degrees"
    stopped_and_went_home("A weak supply", "the supply is down to 4.1 V", volts=(9, 9.5, 4.1))
    bus = run("One low reading of the supply", volts=(9, 9.03, 4.1), only_one=True)
    assert bus.code == 0
    bus = stopped("Servos that restart", "servos restarted", silent=(9, 9.3), reboot_at=9.1)
    assert bus.goals_after_reboot <= 1
    stopped_and_went_home("Servos silent for a moment", "answering again", silent=(9, 9.6))
    bus = run("Servos silent for a moment on the way home", silent=(27, 27.6), only_one=True)
    assert bus.code == 0 and is_home(bus)
    stopped("Servos silent for good", "unplug its power supply", silent=(9, 1e9), stays_stiff=True)


def get_home_from_any_cable():
    draw = np.random.default_rng(3)
    zeros = tap_table.Zeros(CAL, JOINT_MAP, WIDE)
    ready = zeros.ticks_of(zeros.way_down(tap_table.READY, np.array([tap_table.READY_MM]))[0])
    hung = 0
    for joint, cable, spot in cables(zeros, ready, draw):
        with only(spot):
            bus = run(f"A cable that stops {JOINTS[joint]} at {cable[2]} on the way to {spot}", cable=cable, cable_from=ready, only_one=True)
        hung += bus.code
        assert is_home(bus), "it must get home"
    assert hung >= 4, "some cables must have stopped it"


@contextlib.contextmanager
def only(spot):
    with unittest.mock.patch.object(tap_table, "SPOTS", [spot]), unittest.mock.patch.object(tap_table, "CHECK_SPOTS", []):
        yield


def cables(zeros, ready, draw):
    for joint, leg, spot in itertools.product(range(4), range(3), SPOTS):
        tap = tap_table.plan_tap(zeros, spot)
        way = [play_on_arm.glide_path(ready, tap.hover, 25), tap.approach, tap.down][leg]
        begins, ends = way[0][joint], way[-1][joint]
        cable = (joint, np.sign(ends - begins), round(begins + draw.uniform(0.1, 0.9) * (ends - begins)))
        if abs(ends - cable[2]) < 70 or any(cable[1] * (pose[joint] - cable[2]) > 0 for pose in (REST, ready, way[0])):
            continue
        yield joint, cable, spot


def get_home_from_deep_in_the_table():
    draw = np.random.default_rng(5)
    for spot in SPOTS:
        clock = DatedClock()
        bus = TableBus(clock)
        ready = bus.zeros.ticks_of(bus.zeros.way_down(tap_table.READY, np.array([tap_table.READY_MM]))[0])
        way_down = [bus.zeros.ticks_of(pose) for pose in bus.zeros.way_down(spot, np.arange(tap_table.TRAVEL_MM, -40, -0.25))]
        with pretending(clock):
            driver = tap_table.CarefulDriver(bus, CAL, play_on_arm.StopRequests())
            play_on_arm.switch_motors_on(bus, driver.read(), driver.stop)
            walker = tap_table.Walker(driver, REST, driver.stop)
            for end in (ready, way_down[0]):
                walker.glide(end)
            for pose in way_down:
                walker.go(pose)
                if play_on_arm.farthest(driver.measured, pose) > draw.uniform(2, 6) * play_on_arm.TICKS_PER_DEGREE:
                    break
            bus.pushed_mm = 0
            walker.rest_then_go_back_through_where_it_was()
            walker.back_to_rest(lost_contact=False)
        signal.signal(signal.SIGINT, signal.default_int_handler)
        assert bus.pushed_mm < 1, f"{spot}: on its way home a goal lay {bus.pushed_mm:.1f} mm in the table"
        assert play_on_arm.farthest(driver.measured, REST) <= HOME_IS_WITHIN_TICKS


def rest_a_joint_that_hung_though_it_hangs_less_now():
    zeros = tap_table.Zeros(CAL, JOINT_MAP, WIDE)
    goal = zeros.ticks_of(zeros.way_down(SPOTS[0], np.array([-5]))[0])
    here = [goal[0], goal[1], goal[2], goal[3] - play_on_arm.WAITING_LAG_TICKS - 1, *goal[4:]]
    driver = unittest.mock.Mock(measured=here, trace=[(0, goal, here, 5)], sagged=set())
    driver.read.return_value = [*here[:3], here[3] + 1, *here[4:]]
    walker = tap_table.Walker(driver, REST, play_on_arm.StopRequests())
    walker.go(goal)
    walker.back_to_rest(lost_contact=False)
    assert driver.rest_motors.called


def hold_still_until_someone_frees_what_was_pulled_back():
    draw = np.random.default_rng(11)
    zeros = tap_table.Zeros(CAL, JOINT_MAP, WIDE)
    ready = zeros.ticks_of(zeros.way_down(tap_table.READY, np.array([tap_table.READY_MM]))[0])
    asked = set()
    for (joint, cable, spot), lets_go in zip(cables(zeros, ready, draw), itertools.cycle((False, False, True))):
        bus, waits_at = None, None
        held, lets_go_at = [], []

        def someone_comes():
            nonlocal waits_at
            held.append(len(bus.sent))
            if len(held) <= 2:
                return True
            if len(held) == 4:
                waits_at = list(bus.position)
            if len(held) > 4 and waits_at:
                assert play_on_arm.farthest(bus.position, waits_at) <= 4 and play_on_arm.farthest(bus.goal, waits_at) <= 2
            if len(held) in (60, 75, 90, 105) and goes_silent:
                bus.silent = (bus.clock.t, bus.clock.t + 0.3)
            if len(held) == 130:
                bus.position[1] += 3
            if len(held) < 200:
                return False
            if lets_go and len(held) == 200:
                lets_go_at.append(list(bus.position))
                signal.raise_signal(signal.SIGINT)
                signal.raise_signal(signal.SIGINT)
            if not lets_go:
                bus.cable = waits_at = None
            return not lets_go

        def remember(made):
            nonlocal bus
            bus = made

        springs, goes_silent = int(draw.integers(12, 100)), draw.random() < 0.5
        with only(spot):
            run(f"A cable pulls {JOINTS[joint]} back by {springs} ticks on the way to {spot}", cable=cable, cable_from=ready, springs=springs, only_one=True, someone=someone_comes, made=remember)
        if not held:
            assert is_home(bus) and bus.code == 0, "it must ask for help, not go home by itself"
            continue
        asked.add((joint, lets_go))
        goals = bus.sent[held[3] : held[-1]]
        assert f"pulled {JOINTS[joint]} back" in bus.said
        assert len(goals) >= 190 and len(set(map(tuple, goals))) == 1, f"{JOINTS[joint]}: it must hold still until someone answers"
        assert is_home(bus) if not lets_go else play_on_arm.farthest(bus.released_at, lets_go_at[0]) <= 4
    assert {joint for joint, _ in asked} >= {0, 1, 3} and {lets_go for _, lets_go in asked} == {False, True}, asked


def ask_though_it_was_stopped_before_it_hung():
    for moves_while_silent in (0, 8):
        here, steps = pulled_back_by_a_cable(degrees_behind=4)
        driver = unittest.mock.Mock(measured=here, trace=steps, sagged=set())
        driver.read.return_value = here

        def rest():
            if moves_while_silent and driver.measured == here:
                driver.measured = [here[0] + moves_while_silent, *here[1:]]
                raise ConnectionError

        driver.rest_motors.side_effect = rest
        walker = tap_table.Walker(driver, here, play_on_arm.StopRequests())
        walker.go(steps[-1][1])
        with unittest.mock.patch.object(tap_table, "enter_pressed", side_effect=[False, False, True]) as answer:
            walker.back_to_rest(lost_contact=False)
        assert answer.call_count == 3 and driver.rest_motors.called


def ask_though_it_was_pulled_only_while_the_motors_rested():
    here, steps = pulled_back_by_a_cable(degrees_behind=8)
    driver = unittest.mock.Mock(measured=steps[-1][2], trace=steps, sagged=set())
    driver.rest_motors.side_effect = lambda: setattr(driver, "measured", here)
    walker = tap_table.Walker(driver, here, play_on_arm.StopRequests())
    walker.go(steps[-1][1])
    output = io.StringIO()
    asked = []

    def enters_from_before():
        asked.append("press Enter" in output.getvalue())
        return len(asked) != 3

    with unittest.mock.patch.object(tap_table, "enter_pressed", enters_from_before), contextlib.redirect_stdout(output):
        walker.rest_then_go_back_through_where_it_was()
    assert asked == [True] * 4, "what is pressed before the question is read is no answer"


def ask_though_another_motor_let_go():
    here, steps = pulled_back_by_a_cable(degrees_behind=4)
    pulled, _ = tap_table.pulled_back(steps, here)
    for sagged, asks in (({"wrist_roll", "gripper"} - {pulled}, True), ({pulled}, False)):
        driver = unittest.mock.Mock(measured=here, trace=steps, sagged=sagged)
        driver.read.return_value = here
        walker = tap_table.Walker(driver, here, play_on_arm.StopRequests())
        walker.go(steps[-1][1])
        with unittest.mock.patch.object(tap_table, "enter_pressed", side_effect=[False, False, True]) as answer:
            walker.back_to_rest(lost_contact=False)
        assert (answer.call_count == 3) == asks and driver.rest_motors.called, f"{pulled} was pulled back, {sagged} let go"


def keep_asking_after_a_long_silence():
    for silent_while_it_rests in (False, True):
        here, steps = pulled_back_by_a_cable(degrees_behind=8)
        driver = unittest.mock.Mock(measured=here, trace=steps, sagged=set())

        def go_silent():
            driver.trace.append((0, here, here, 5))
            driver.measured = here
            raise ConnectionError

        if silent_while_it_rests:
            driver.measured, driver.rest_motors.side_effect = steps[-1][2], go_silent
        driver.send_once.side_effect = driver.wait_for_contact.side_effect = ConnectionError
        walker = tap_table.Walker(driver, here, play_on_arm.StopRequests())
        walker.track.append(steps[-1][1])
        walker.was_at.append(here)
        try:
            with unittest.mock.patch.object(tap_table, "enter_pressed", return_value=False):
                walker.rest_then_go_back_through_where_it_was()
        except ConnectionError:
            pass
        else:
            raise AssertionError("it must say that the servos are silent")
        driver.measured = [here[0] + 8 * (not silent_while_it_rests), *here[1:]]
        driver.rest_motors.side_effect = driver.send_once.side_effect = None
        with unittest.mock.patch.object(tap_table, "enter_pressed", side_effect=[False, False, True]) as answer:
            walker.rest_then_go_back_through_where_it_was()
        assert answer.call_count == 3, "someone may have moved the arm meanwhile, but nobody has answered"


def pulled_back_by_a_cable(degrees_behind):
    here = [2384, 2000, 2000, 2000, 2000, 2000]
    goals = range(2384, 2384 + round(degrees_behind * play_on_arm.TICKS_PER_DEGREE), 2)
    return here, [(0, [goal, *here[1:]], [min(goal, 2400), *here[1:]], 5) for goal in goals]


def hear_enter_and_nothing_else():
    for typed, closes, hears in ((b"", False, False), (b"\n", False, True), (b"x", False, False), (b"x", True, False), (b"", True, False)):
        program, person = os.pipe()
        os.write(person, typed)
        if closes:
            os.close(person)
        with open(program) as terminal, unittest.mock.patch.object(sys, "stdin", terminal):
            assert tap_table.enter_pressed() == hears, (typed, closes)
            assert not tap_table.enter_pressed(), "one Enter is one answer"
            terminal.close()
            assert not tap_table.enter_pressed(), "a terminal that is gone is no answer"
        if not closes:
            os.close(person)


def tell_a_pull_from_a_turn():
    for joint, ahead in itertools.product(range(6), (-1, 1)):
        def steps(*places):
            return [(0, *([3000 + ahead * ticks * (each == joint) for each in range(6)] for ticks in place), 5) for place in places]

        def pulled(places, here):
            return tap_table.pulled_back(steps(*places), steps((here, here))[0][1])

        turned_back = [(0, 0), (100, 70), (200, 170), (120, 150), (50, 80), (50, 50)]
        stuck = [(70, 55), (90, 60), (110, 60), (130, 60)]
        assert pulled(turned_back + stuck, 60) is None, "turning back by itself is no pull"
        assert pulled(turned_back + stuck, 40) == (JOINTS[joint], 20), "it was at 60 and is at 40 now"
        assert pulled(turned_back + stuck[:1] + [(90, 60), (80, 50), (130, 50)], 50) is None, "it went back only as far as its goal did"


def notice_servos_that_let_go_while_it_thinks():
    whole = tap_table.fit
    buses = []

    class RememberedBus(TableBus):
        def __init__(self, *args, **more):
            super().__init__(*args, **more)
            buses.append(self)

    for name, how, restarts_after in (
        ("a fit", {}, lambda touches, off: len(touches) == 2),
        ("a fit that says the zeros are far off", {"secret": (9, 0, 0), "unsure": (1.7, 0.6, 0.9)}, lambda touches, off: abs(off[0]) > 2.5 * 1.7),
    ):
        def servos_restart(shape, touches, unsure):
            found = whole(shape, touches, unsure)
            if restarts_after(touches, found.off):
                buses[-1].reboot_at = 0
                buses[-1].clock.sleep(0.2)
            return found

        with unittest.mock.patch.object(tap_table, "fit", servos_restart), unittest.mock.patch.dict(globals(), TableBus=RememberedBus):
            bus = stopped(f"Servos that restart during {name}", "servos restarted", **how)
        assert bus.rebooted and bus.goals_after_reboot == 0


def stay_away_from_the_base_while_unsure():
    whole = tap_table.fit

    def never_surer(shape, touches, unsure):
        return dataclasses.replace(whole(shape, touches, unsure), unsure=np.array(unsure))

    with unittest.mock.patch.object(tap_table, "fit", never_surer):
        bus = stopped_and_went_home("Touches that say little", "don't say well enough")
    assert len(bus.saved[0]["touches"]) == 6


def go_home_after_a_fault_in_the_program():
    for name, after_a_touch in (
        ("fit", lambda shape, touches, unsure: len(touches) > 1),
        ("plan_tap", lambda zeros, spot: len(zeros.found.gaps) > 0),
    ):
        whole = getattr(tap_table, name)

        def breaks(*args):
            if after_a_touch(*args):
                raise np.linalg.LinAlgError("Singular matrix")
            return whole(*args)

        with unittest.mock.patch.object(tap_table, name, breaks):
            bus = stopped_and_went_home(f"A fault in {name}", "LinAlgError")
        assert len(bus.saved[0]["touches"]) >= 1


def stop_when_told():
    for t in random.Random(4).sample([x / 4 for x in range(8, 120)], 8):
        bus = stopped_and_went_home(f"Ctrl-C after {t} s", "Stopping early", ctrl_c_at=(t,), secret=(2, 1, -3))
        assert bus.clock.t < t + 25
        sent_by_then = round(t * play_on_arm.CONTROL_HZ) + 2
        way_out = {tuple(pose) for pose in [REST, *bus.sent[:sent_by_then]]}
        assert all(tuple(pose) in way_out for pose in bus.sent[sent_by_then:]), "it must go back the way it came"
    bus = stopped("Ctrl-C twice", "Letting go of the arm now", ctrl_c_at=(8, 8.2))
    assert bus.clock.t < 9
    bus = stopped("Ctrl-C twice while the servos are silent", "unplug its power supply", silent=(9, 1e9), ctrl_c_at=(9.5, 9.6), stays_stiff=True)
    assert bus.clock.t < 9.6 + play_on_arm.RELEASE_SECONDS + 1


def move_only_when_all_is_well():
    away = list(REST)
    away[1] += 400
    FREE_TABLE_ONLY = [FREE, subprocess.CompletedProcess([], 1, "the arm is in itself", "")]
    for name, why, how in (
        ("Not at rest", "not in its rest position", {"start": away}),
        ("The simulator finds that the arm would touch itself", "in itself", {"simulator_says": FREE_TABLE_ONLY}),
        ("Cancelled at the question", "Cancelled", {"answer": KeyboardInterrupt}),
        ("Told no", "Cancelled", {"answer": "no"}),
        ("Told nothing", "Cancelled", {"answer": ""}),
        ("Moved while the simulator checked", "was moved while", {"moved_while_checking": True}),
        ("Servos in another mode", "not in position mode", {"mode": 3}),
        ("The simulator finds something in the way", "in the table", {"simulator_says": subprocess.CompletedProcess([], 1, "in the table in 3", "")}),
        ("No simulator", "Build it first", {"simulator_says": FileNotFoundError("no such file")}),
    ):
        bus = stopped(name, why, **how)
        assert not bus.torque_ever and not bus.saved, f"{name}: the motors came on"


def move_only_when_asked():
    for words in (["--l"], ["--liv", "--one"]):
        with unittest.mock.patch.object(sys, "argv", ["tap_table.py", "--port", "none", *words]), contextlib.redirect_stderr(io.StringIO()):
            with unittest.mock.patch.object(tap_table, "open_bus") as open_bus, contextlib.suppress(SystemExit):
                tap_table.main()
        assert not open_bus.called, words
    for words, touches in (([], None), (["--one"], None), (["--live", "--one"], 1)):
        clock = DatedClock()
        bus, output = TableBus(clock), io.StringIO()
        with pretending(clock) as taps, unittest.mock.patch.object(sys, "argv", ["tap_table.py", "--port", "none", *words]):
            with unittest.mock.patch.object(tap_table, "open_bus", return_value=(bus, CAL)) as open_bus, contextlib.redirect_stdout(output):
                assert tap_table.main() == 0
            assert tap_table.subprocess.run.call_count == 2, "the simulator must say whether the way is free"
            assert open_bus.called == bus.torque_ever == (touches is not None), words
            if touches is None:
                assert "Nothing was moved" in output.getvalue() and not taps.exists()
            else:
                assert len(json.loads((taps / "pretend.json").read_text())["touches"]) == touches


def find_many_secret_zeros():
    draw = np.random.default_rng(7)
    found = 0
    for number in range(4):
        unsure = [WIDE, (1.7, 0.6, 0.9)][number % 2]
        secret = draw.normal(size=3) * unsure
        bus = run(f"Secret zeros {secret.round(1)}", secret=secret, unsure=unsure, uneven_mm=1.0, seed=number, table_mm=draw.normal())
        assert is_home(bus)
        if "±" in bus.said:
            found += 1
            assert np.abs(bus.found - secret).max() < 2.5, (secret, bus.found)
        else:
            assert "Stopped: " in bus.said
    assert found >= 3, "most tables that are 1 mm uneven must do"


SCENARIOS = (
    find_the_zeros,
    keep_zeros_that_are_right,
    say_when_the_taps_disagree,
    tap_only_once,
    stop_at_a_wrong_table,
    stop_when_a_joint_or_the_supply_fails,
    go_home_when_stopped_before_the_first_goal,
    get_home_from_any_cable,
    get_home_from_deep_in_the_table,
    rest_a_joint_that_hung_though_it_hangs_less_now,
    hold_still_until_someone_frees_what_was_pulled_back,
    ask_though_it_was_stopped_before_it_hung,
    ask_though_it_was_pulled_only_while_the_motors_rested,
    ask_though_another_motor_let_go,
    keep_asking_after_a_long_silence,
    hear_enter_and_nothing_else,
    tell_a_pull_from_a_turn,
    notice_servos_that_let_go_while_it_thinks,
    stay_away_from_the_base_while_unsure,
    go_home_after_a_fault_in_the_program,
    stop_when_told,
    move_only_when_all_is_well,
    move_only_when_asked,
    find_many_secret_zeros,
)


def what_it_says(scenario) -> str:
    said = io.StringIO()
    with contextlib.redirect_stdout(said):
        try:
            scenario()
        except BaseException:
            sys.stderr.write(said.getvalue())
            raise
    return said.getvalue()


def main():
    with concurrent.futures.ProcessPoolExecutor(SCENARIOS_AT_ONCE) as at_once:
        for said in at_once.map(what_it_says, SCENARIOS):
            print(said, end="")
    print("\nAll checks of tapping the table passed.")


if __name__ == "__main__":
    main()
