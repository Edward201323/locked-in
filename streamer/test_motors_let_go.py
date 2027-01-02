#!/usr/bin/env python3
import contextlib
import io
import itertools
import random
import unittest.mock

import play_on_arm
import tap_table
import test_drive_arm
import test_play_on_arm
import test_tap_table
from stream_angles import JOINTS
from test_play_on_arm import CAL, REST, TICKS_PER_DEGREE

PAN, LIFT, ELBOW, FLEX, ROLL, JAW = range(6)
RAISED = [1700, 1650, 2250, 2300, 3500, 2700]
LYING = [2046, 1500, 2500, 2800, 2010, 2045]
SAGS_DEGREES = {LIFT: 40, ELBOW: -40, FLEX: -30}
SAGS_DEGREES_PER_SECOND = 60
MOST_DEGREES_AHEAD = 8
AT_REST_DEGREES = 2
ONE_MORE_STEP_DEGREES = 3
FOREVER = 1e9


def failing(bus_kind, troubles, takes_hold_again):
    class FailingMotors(bus_kind):
        def __init__(self, *args, **more):
            super().__init__(*args, **more)
            self.to_come = sorted(troubles, key=lambda trouble: trouble[0])
            self.silent_until = {}
            self.fell_from = {}
            self.let_go_by_program = None
            self.most_ahead = self.goals_without_torque = self.far_goals_without_torque = self.goals_after_it_was_told = 0
            self.told_that_all_are_off = False
            self.misses = []

        def _advance(self):
            seconds = self.clock.t - self.updated
            while self.to_come and self.torque_ever and self.to_come[0][0] <= self.clock.t:
                self.begin(*self.to_come.pop(0))
            super()._advance()
            for joint, began in self.fell_from.items():
                if joint in self.stiff or joint not in SAGS_DEGREES or self.let_go_by_program:
                    continue
                low, high = (CAL[JOINTS[joint]][end] for end in ("range_min", "range_max"))
                lowest = min(max(began + SAGS_DEGREES[joint] * TICKS_PER_DEGREE, low + 25), high - 25)
                step = SAGS_DEGREES_PER_SECOND * TICKS_PER_DEGREE * seconds
                self.position[joint] += max(-step, min(step, lowest - self.position[joint]))

        def begin(self, at, what, joints=(), seconds=0.0):
            if what == "miss":
                self.misses.append(at)
                return
            for joint in joints:
                self.silent_until[joint] = at + seconds
                if what == "let go" and joint in self.stiff:
                    self.stiff.discard(joint)
                    self.fell_from[joint] = self.position[joint]

        def is_silent(self, joint):
            return self.clock.t < self.silent_until.get(joint, 0)

        def answer_from(self, joints):
            self._advance()
            if any(self.is_silent(joint) for joint in joints):
                self.clock.sleep(0.05)
                raise ConnectionError("There is no status packet!")

        def sync_read(self, name, normalize=True, num_retry=0):
            self.answer_from(range(6))
            if self.misses:
                self.misses.pop()
                self.clock.sleep(0.05)
                raise ConnectionError("There is no status packet!")
            self.told_that_all_are_off |= name == "Torque_Enable" and self.torque_ever and not self.stiff
            return super().sync_read(name, normalize, num_retry)

        def sync_write(self, name, values, normalize=True, num_retry=0):
            self._advance()
            self.goals_after_it_was_told += self.told_that_all_are_off
            if not self.stiff:
                self.goals_without_torque += 1
                farthest = max(abs(values[JOINTS[joint]] - self.position[joint]) for joint in range(6))
                self.far_goals_without_torque += farthest > MOST_DEGREES_AHEAD * TICKS_PER_DEGREE
                return
            if takes_hold_again:
                self.stiff |= {joint for joint in range(6) if not self.is_silent(joint)}
            ahead = [abs(values[JOINTS[joint]] - self.position[joint]) / TICKS_PER_DEGREE for joint in self.stiff]
            self.most_ahead = max(self.most_ahead, *ahead)
            super().sync_write(name, values, normalize, num_retry)

        def disable_torque(self, joint, num_retry=0):
            self.answer_from([JOINTS.index(joint)])
            self.let_go_by_program = self.let_go_by_program or (set(self.stiff), list(self.position))
            super().disable_torque(joint, num_retry)

    return FailingMotors


def let_motors_fail(script, troubles, takes_hold_again=False, start=REST, poses=(RAISED, RAISED), wall_stands=(0, FOREVER), **more):
    buses = []

    class Remembered(failing(test_tap_table.TableBus if script == "tap" else test_play_on_arm.FakeBus, troubles, takes_hold_again)):
        def __init__(self, *args, **kinds):
            super().__init__(*args, **kinds)
            buses.append(self)

        def _has_wall(self, joint):
            return wall_stands[0] <= self.clock.t < wall_stands[1] and super()._has_wall(joint)

    with contextlib.redirect_stdout(io.StringIO()):
        if script == "tap":
            with unittest.mock.patch.object(test_tap_table, "TableBus", Remembered):
                said = test_tap_table.run(script, only_one=True, **more).said
        else:
            with unittest.mock.patch.multiple(test_play_on_arm, FakeBus=Remembered, check_datagrams=lambda bus: None):
                if script == "play":
                    samples = []
                    for before, after in itertools.pairwise([REST, *poses]):
                        samples += [
                            (len(samples) / 120 + k / 120, test_play_on_arm.angles([a + (b - a) * k / 360 for a, b in zip(before, after)]))
                            for k in range(360)
                        ]
                    said = test_play_on_arm.run(script, start, samples, from_anywhere=start != REST, **more)[0].output
                else:
                    steps = [(3.0 * k, pose) for k, pose in enumerate(poses)]
                    said = test_drive_arm.run(script, start, steps, 3.0 * len(poses), **more)[-1]
    buses[-1].said = said
    return buses[-1]


def degrees_from_rest(bus):
    held, position = bus.let_go_by_program
    return max((abs(position[joint] - REST[joint]) / TICKS_PER_DEGREE for joint in held), default=0)


def check_it_came_home(bus, what):
    assert degrees_from_rest(bus) <= AT_REST_DEGREES, f"{what}: let go {degrees_from_rest(bus):.0f} degrees from rest\n{bus.said}"
    assert bus.most_ahead <= MOST_DEGREES_AHEAD, f"{what}: a goal lay {bus.most_ahead:.0f} degrees from where its joint stood"


def keep_the_arm_up_when_one_motor_lets_go():
    for script, joint, takes_hold_again, misses in itertools.product(("play", "slide"), range(6), (False, True), (0, 1)):
        troubles = [(4, "let go", [joint]), *[(4.2, "miss")] * misses]
        bus = let_motors_fail(script, troubles, takes_hold_again)
        check_it_came_home(bus, f"{script}, {JOINTS[joint]}, {misses} missed reads")
    print("One motor that lets go, with or without a missed read: the others bring the arm home.")


def keep_the_arm_up_while_it_taps():
    for joint, takes_hold_again in ((PAN, False), (FLEX, True), (ROLL, False), (JAW, True)):
        bus = let_motors_fail("tap", [(12, "let go", [joint]), (12.02, "miss")], takes_hold_again, someone=presses_enter_at_last())
        check_it_came_home(bus, f"tap, {JOINTS[joint]}")
    print("The same while it taps the table.")


def presses_enter_at_last():
    asked = itertools.count(1)
    return lambda: next(asked) % 100 == 0


def stop_tapping_when_a_motor_let_go():
    bus = let_motors_fail("tap", [(9, "let go", [ROLL])])
    assert "Stopped: wrist_roll has let go by itself" in bus.said, bus.said
    check_it_came_home(bus, "tap, one motor")
    print("It doesn't go on tapping when a motor let go.")


def hold_still_where_a_joint_sagged_to():
    zeros = tap_table.Zeros(CAL, test_tap_table.JOINT_MAP, test_tap_table.WIDE)
    here = list(RAISED)
    sagged = [*here[:FLEX], here[FLEX] - 300, *here[FLEX + 1 :]]
    driver = unittest.mock.Mock(measured=here)
    driver.send_once.side_effect = [ConnectionError, None, None]
    driver.wait_for_contact.return_value = ["wrist_flex"]
    driver.read.return_value = sagged
    enter = iter([False, False, False, False, True])
    with unittest.mock.patch.object(tap_table, "enter_pressed", lambda: next(enter)), contextlib.redirect_stdout(io.StringIO()):
        tap_table.Walker(driver, REST, play_on_arm.StopRequests()).hold_still_until_freed("wrist_flex", 20)
    assert driver.send_once.call_args_list[-1].args == (sagged,), "a motor that takes hold again would jump back"
    print("While it waits for someone, a joint that sagged isn't pulled back.")


def say_who_let_go():
    troubles = [(4, "let go", [PAN, ROLL]), (4.2, "miss")]
    for script in ("play", "slide"):
        said = let_motors_fail(script, troubles).said
        assert "They are answering again, but shoulder_pan and wrist_roll let go of the arm." in said, said
        assert "still holding the arm" not in said, said
        assert said.count("let go and can't be moved") == 1, said
        bus = let_motors_fail(script, [(4.2, "miss")])
        assert "They are answering again and still holding the arm." in bus.said and "let go of" not in bus.said
    print("It says which motors let go.")


def send_no_goals_after_a_whole_restart():
    for script, seconds, later in itertools.product(("play", "slide", "tap"), (0.1, 0.6), (0, 0.05)):
        first, rest = [LIFT, ROLL], [PAN, ELBOW, FLEX, JAW]
        bus = let_motors_fail(script, [(4, "let go", first, seconds), (4 + later, "let go", rest, seconds)])
        assert "servos restarted" in bus.said and bus.goals_without_torque == 0, f"{script}: {bus.goals_without_torque} goals\n{bus.said}"
    print("When all six have restarted, no goal is sent.")


def start_gently_after_some_restarted():
    for script, seconds, start in itertools.product(("play", "slide"), (0.3, 1.0), (REST, LYING)):
        for at in (1.0, 4.0, 7.0):
            bus = let_motors_fail(script, [(at, "let go", [LIFT, FLEX], seconds)], True, start, ctrl_c_at=[5.5])
            check_it_came_home(bus, f"{script}, lift and wrist restart at {at} s for {seconds} s, from {start}")
    print("When some have restarted, they begin where they stand.")


def play_nothing_with_a_motor_that_let_go():
    for script in ("play", "slide"):
        bus = let_motors_fail(script, [(0.5, "let go", [ROLL])], start=LYING)
        assert "wrist_roll let go and can't be moved" in bus.said and "Back at rest" not in bus.said, bus.said
        raised = min(pose[ELBOW] for pose in bus.sent)
        assert raised >= LYING[ELBOW] - 5, f"{script}: it left rest with a motor that had let go"
        beside_rest = [*RAISED[:ROLL], REST[ROLL], RAISED[JAW]]
        for misses, takes_hold_again in ((0, False), (1, False), (1, True)):
            troubles = [(4.5, "let go", [ROLL]), *[(4.5, "miss")] * misses]
            bus = let_motors_fail(script, troubles, takes_hold_again, LYING, poses=(beside_rest, beside_rest))
            assert "wrist_roll let go on the way to rest, so the arm goes no further." in bus.said and "Back at rest" not in bus.said, bus.said
        bus = let_motors_fail(script, [(5, "let go", [LIFT])], start=LYING, poses=(RAISED, REST))
        assert "Stopped: shoulder_lift" in bus.said, f"after folding first: {bus.said}"
        bus = let_motors_fail(script, [(2, "let go", [LIFT])], poses=(RAISED, REST))
        assert "Stopped: shoulder_lift" in bus.said, bus.said
    print("It neither starts nor goes on with a joint that doesn't follow.")


def still_give_up_when_something_is_in_the_way():
    bus = let_motors_fail("play", [(4, "let go", [ROLL])], wall=(ELBOW, 2400), wall_from=5.5)
    assert "Could not get back to rest: elbow_flex" in bus.said, bus.said
    bus = let_motors_fail("play", [(6, "let go", [ELBOW], 0.3)], True, ctrl_c_at=[5.5], wall=(ELBOW, 2400), wall_from=6)
    assert "Could not get back to rest: elbow_flex" in bus.said, bus.said
    print("An elbow that something holds back still stops the arm, when another motor let go and when its own took hold again.")


def push_no_further_after_it_took_hold_again():
    for script, more in (("play", {"wall_from": 0}), ("slide", {})):
        bus = let_motors_fail(script, [(5.145, "let go", [ELBOW]), (5.345, "miss")], True, LYING, wall=(ELBOW, 2650), **more)
        assert "Could not fold the arm to rest: elbow_flex" in bus.said, f"{script}: {bus.said}"
        assert bus.most_ahead <= MOST_DEGREES_AHEAD, f"{script}: a goal lay {bus.most_ahead:.0f} degrees behind what was in the way"
    for script, wall, first in (("play", 2400, 6.9), ("play", 2850, 7.95), ("slide", 2400, 7.85)):
        in_the_way = dict(wall=(ELBOW, wall), wall_stands=(5.5, FOREVER))
        without_a_loss = let_motors_fail(script, [], **in_the_way).most_ahead
        for at, losses in itertools.product((first + k / 100 for k in range(0, 16, 2)), (1, 2, 5, 10)):
            bus = let_motors_fail(script, [(at + k / 60, "let go", [ELBOW]) for k in range(losses)], True, **in_the_way)
            most = without_a_loss + losses * ONE_MORE_STEP_DEGREES
            what = f"{script}, blocked at {wall}, let go {losses} times from {at:.2f} s on"
            assert "Could not get back to rest: elbow_flex" in bus.said and "Back at rest" not in bus.said, f"{what}: {bus.said}"
            assert bus.most_ahead <= most, f"{what}: a goal lay {bus.most_ahead:.0f} degrees behind what was in the way"
    print("A motor that let go and took hold again stops at what is in the way, like before.")


def come_home_when_one_more_lets_go_on_the_way():
    for script, joints, at in itertools.product(("play", "slide"), ([FLEX], [LIFT], [FLEX, LIFT]), (6.5, 7, 8)):
        bus = let_motors_fail(script, [(4, "let go", [ROLL]), (at, "let go", joints)])
        check_it_came_home(bus, f"{script}, {joints} at {at} s")
    print("When one more lets go on the way home, the others still bring the arm home.")


def come_home_when_the_slowest_joint_lets_go():
    class SlowElbow(test_drive_arm.WeakServos):
        weak = (ELBOW, 30)

    with unittest.mock.patch.object(test_play_on_arm, "FakeBus", SlowElbow):
        for at in (7.1 + k / 200 for k in range(15)):
            bus = let_motors_fail("play", [(at, "let go", [ELBOW])])
            assert degrees_from_rest(bus) <= AT_REST_DEGREES, f"{at:.3f} s: let go {degrees_from_rest(bus):.0f} degrees from rest\n{bus.said}"
    for joint, wall in ((ELBOW, 2400), (PAN, 1850)):
        blocked = dict(wall=(joint, wall), wall_stands=(5.5, FOREVER))
        gives_up_at = let_motors_fail("slide", [], **blocked).clock.t
        for at in (gives_up_at - k / 20 for k in range(1, 8)):
            bus = let_motors_fail("slide", [(at, "let go", [joint])], **blocked)
            check_it_came_home(bus, f"slide, {gives_up_at - at:.2f} s before it gives up on a blocked {JOINTS[joint]}")
    print("A joint that already lagged when its motor let go isn't taken for a blocked one.")


def go_on_after_a_missed_read_while_the_motors_rest():
    folds = dict(start=LYING, wall=(ELBOW, 2650), wall_stands=(0, 6))
    returns = dict(wall=(ELBOW, 2400), wall_stands=(5.5, 10))
    for script, more, misses in (("play", folds, (3.7, 4.2, 4.9)), ("slide", folds, (3.7, 4.2, 4.9)), ("slide", returns, (9.6, 10.2, 10.8))):
        for at in misses:
            bus = let_motors_fail(script, [(at, "miss")], **more)
            assert "Resting the motors" in bus.said and "Back at rest" in bus.said, f"{script}, missed read at {at} s: {bus.said}"
            check_it_came_home(bus, f"{script}, missed read at {at} s")
    print("One missed read while the motors rest doesn't let go of the arm.")


def let_go_of_all_when_asked_twice():
    for script, joints in itertools.product(("play", "slide"), ([], [ROLL])):
        bus = let_motors_fail(script, [(3.9, "let go", joints)], silent=(4, 8), ctrl_c_at=[4.1, 4.2])
        assert not bus.stiff and "still holding" not in bus.said, f"{script}: {bus.stiff} are still on\n{bus.said}"
    print("Ctrl-C twice lets go of every motor, also when they don't answer at first.")


def try_random_troubles():
    pick = random.Random(184)
    came_home = restarted = 0
    for number in range(150):
        script, at = pick.choice(("play", "slide")), pick.uniform(0.3, 14)
        joints = pick.sample(range(6), pick.choice((1, 1, 1, 2, 3, 5, 6)))
        troubles = [(at, "let go", joints, pick.choice((0.1, 0.3, 0.8) if len(joints) == 6 else (0, 0, 0.1, 0.3, 0.8)))]
        troubles += [(pick.choice((at + pick.uniform(0, 0.4), pick.uniform(0.3, 16))), "miss") for _ in range(pick.choice((0, 1, 1)))]
        if pick.random() < 0.3:
            troubles.append((at + pick.uniform(0.5, 6), "let go", pick.sample(range(6), pick.choice((1, 1, 2)))))
        poses = [
            [pick.randint(1500, 2600), pick.randint(1300, 1800), pick.randint(1900, 2600), pick.randint(2000, 2700), pick.randint(1800, 3900), pick.randint(2100, 3000)]
            for _ in range(pick.choice((1, 2, 3)))
        ]
        more = {"ctrl_c_at": [pick.uniform(1, 10)]} if pick.random() < 0.3 else {}
        bus = let_motors_fail(script, troubles, pick.random() < 0.5, pick.choice((REST, REST, LYING)), poses, **more)
        what = f"{number}: {script}, {troubles}, {poses}, {more}"
        check_it_came_home(bus, what)
        assert bus.goals_after_it_was_told == 0, f"{what}: {bus.goals_after_it_was_told} goals after it was told that all six are off"
        assert bus.far_goals_without_torque == 0, f"{what}: {bus.far_goals_without_torque} goals far from an arm that had let go"
        came_home += 0 < len(bus.fell_from) < 6
        restarted += "servos restarted" in bus.said
    assert came_home > 60 and restarted > 5, (came_home, restarted)
    print("150 random runs: no motor that still holds the arm is switched off away from rest.")


def main():
    keep_the_arm_up_when_one_motor_lets_go()
    keep_the_arm_up_while_it_taps()
    stop_tapping_when_a_motor_let_go()
    hold_still_where_a_joint_sagged_to()
    say_who_let_go()
    send_no_goals_after_a_whole_restart()
    start_gently_after_some_restarted()
    play_nothing_with_a_motor_that_let_go()
    still_give_up_when_something_is_in_the_way()
    push_no_further_after_it_took_hold_again()
    come_home_when_one_more_lets_go_on_the_way()
    come_home_when_the_slowest_joint_lets_go()
    go_on_after_a_missed_read_while_the_motors_rest()
    let_go_of_all_when_asked_twice()
    try_random_troubles()
    print("All checks passed: a motor that lets go doesn't make the others let go.")


if __name__ == "__main__":
    main()
