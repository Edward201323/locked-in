#!/usr/bin/env python3
import contextlib
import io
import itertools
import random
import signal
import unittest.mock

import play_on_arm
import test_drive_arm
import test_play_on_arm
import test_tap_table
import test_way_home
from stream_angles import JOINTS
from test_play_on_arm import CAL, REST, TICKS_PER_DEGREE

PAN, LIFT, ELBOW, FLEX, ROLL, JAW = range(6)
RAISED = [1700, 1650, 2250, 2300, 3500, 2700]
LYING = [2046, 1500, 2500, 2800, 2010, 2045]
SAGS_DEGREES = {LIFT: 40, ELBOW: -40, FLEX: -30}
SAGS_DEGREES_PER_SECOND = 60
MOST_DEGREES_AHEAD = 8
AT_REST_DEGREES = 2
MOST_DEGREES_BACK = 3.5
ASKS = "Hold the arm with your hand"
FOREVER = 1e9


REFUSE_A_GOAL_WHEN_LIMP = LIFT, FLEX, JAW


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
            self.places = []
            self.presses_to_come = 0
            self.press_to_come_after_it_asked = self.has_asked = False
            self.odd_answers_until = 0
            self.answers_lack_a_motor = False
            self.look_off_once = set()
            self.holds_again_when_seen = None
            self.jaw_goals = []
            self.misses_position_of = None

        def _advance(self):
            seconds = self.clock.t - self.updated
            for joint, began in self.fell_from.items():
                if joint in self.stiff or joint not in SAGS_DEGREES or self.let_go_by_program:
                    continue
                low, high = (CAL[JOINTS[joint]][end] for end in ("range_min", "range_max"))
                lowest = min(max(began + SAGS_DEGREES[joint] * TICKS_PER_DEGREE, low + 25), high - 25)
                step = SAGS_DEGREES_PER_SECOND * TICKS_PER_DEGREE * seconds
                self.position[joint] += max(-step, min(step, lowest - self.position[joint]))
            while self.to_come and self.torque_ever and self.to_come[0][0] <= self.clock.t:
                self.begin(*self.to_come.pop(0))
            super()._advance()
            self.places.append((self.clock.t, list(self.position)))
            self.jaw_goals.append((self.clock.t, self.goal[JAW]))

        def begin(self, at, what, joints=(), seconds=0.0):
            if what == "a press just after it asked":
                self.press_to_come_after_it_asked = True
                return
            if what == "odd answers":
                self.odd_answers_until = at + seconds
                return
            if what == "answers lack a motor":
                self.answers_lack_a_motor = True
                return
            if what == "presses while it asks":
                self.presses_to_come = 2
                return
            if what == "holds again":
                self.stiff |= set(joints)
                self.held_again_at = self.position[joints[0]]
                return
            if what == "is pushed":
                self.position[joints[0]] += seconds
                return
            if what == "miss a position":
                self.misses_position_of = joints[0]
                return
            if what == "miss":
                self.misses.append(at)
                return
            if what == "holds again when seen":
                self.holds_again_when_seen = joints[0]
                return
            if what == "one by one":
                self.misses += [at] * 2
                self.look_off_once = set(range(6))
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

        def sync_read(self, name, normalize=True, num_retry=0, motors=None):
            self.answer_from([JOINTS.index(motors)] if motors else range(6))
            if name == "Torque_Enable" and self.has_asked and self.press_to_come_after_it_asked:
                self.press_to_come_after_it_asked = False
                signal.raise_signal(signal.SIGINT)
            self.has_asked |= name == "Present_Temperature"
            if self.clock.t < self.odd_answers_until:
                raise ValueError("an answer that makes no sense")
            if name == "Present_Temperature" and self.presses_to_come:
                self.presses_to_come -= 1
                signal.raise_signal(signal.SIGINT)
            if name == "Torque_Enable" and motors and JOINTS.index(motors) in self.look_off_once:
                self.look_off_once.remove(JOINTS.index(motors))
                return {motors: 0}
            if name == "Present_Position" and motors and JOINTS.index(motors) == self.misses_position_of:
                self.misses_position_of = None
                raise ConnectionError("There is no status packet!")
            if motors:
                return super().sync_read(name, normalize, num_retry, motors)
            if self.misses:
                self.misses.pop()
                self.clock.sleep(0.05)
                raise ConnectionError("There is no status packet!")
            self.told_that_all_are_off |= name == "Torque_Enable" and self.torque_ever and not self.stiff
            answer = super().sync_read(name, normalize, num_retry)
            if name == "Torque_Enable" and self.holds_again_when_seen is not None:
                self.stiff.add(self.holds_again_when_seen)
                self.held_again_at = self.position[self.holds_again_when_seen]
                self.holds_again_when_seen = None
            return {joint: answer[joint] for joint in JOINTS[1:]} if self.answers_lack_a_motor and name == "Torque_Enable" else answer

        def write(self, name, joint, value, normalize=True, num_retry=0):
            assert name == "Goal_Position"
            number = JOINTS.index(joint)
            self.answer_from([number])
            self.goal[number] = value
            self.goals_after_it_was_told += self.told_that_all_are_off and self.torque_ever
            if takes_hold_again and self.torque_ever and self.let_go_by_program is None:
                self.stiff.add(number)
            if number in self.stiff:
                self.most_ahead = max(self.most_ahead, abs(value - self.position[number]) / TICKS_PER_DEGREE)
            elif self.torque_ever and number in REFUSE_A_GOAL_WHEN_LIMP:
                raise RuntimeError("Overload error!")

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
            self.let_go_by_program = self.let_go_by_program or (set(self.stiff), list(self.position), self.clock.t)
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
                bus = test_tap_table.run(script, only_one=True, **more)
                said, code = bus.said, bus.code
        else:
            with unittest.mock.patch.multiple(test_play_on_arm, FakeBus=Remembered, check_datagrams=lambda bus: None):
                if script == "play":
                    samples = []
                    for before, after in itertools.pairwise([REST, *poses]):
                        samples += [
                            (len(samples) / 120 + k / 120, test_play_on_arm.angles([a + (b - a) * k / 360 for a, b in zip(before, after)]))
                            for k in range(360)
                        ]
                    bus, code, _ = test_play_on_arm.run(script, start, samples, from_anywhere=start != REST, **more)
                    said = bus.output
                else:
                    steps = [(3.0 * k, pose) for k, pose in enumerate(poses)]
                    _, code, _, said = test_drive_arm.run(script, start, steps, 3.0 * len(poses), **more)
    buses[-1].said, buses[-1].code = said, code
    return buses[-1]


def degrees_from_rest(bus):
    held, position, _ = bus.let_go_by_program
    return max((abs(position[joint] - REST[joint]) / TICKS_PER_DEGREE for joint in held), default=0)


def check_it_came_home(bus, what):
    assert degrees_from_rest(bus) <= AT_REST_DEGREES, f"{what}: let go {degrees_from_rest(bus):.0f} degrees from rest\n{bus.said}"
    check_no_goal_was_far(bus, what)


def check_no_goal_was_far(bus, what):
    assert bus.most_ahead <= MOST_DEGREES_AHEAD, f"{what}: a goal lay {bus.most_ahead:.0f} degrees from where its joint stood\n{bus.said}"


def where_it_was(bus, seconds):
    return min(bus.places, key=lambda place: abs(place[0] - seconds))[1]


def check_it_stood_still(bus, since, until, limp, what):
    before = where_it_was(bus, since)
    places = [place for at, place in bus.places if since <= at < until]
    moved = max(abs(before[joint] - place[joint]) / TICKS_PER_DEGREE for place in places for joint in range(6) if joint not in limp)
    assert moved <= 1, f"{what}: the other joints moved {moved:.0f} degrees while it was holding\n{bus.said}"


def check_it_was_held(bus, since, until, limp, what):
    assert bus.let_go_by_program[2] >= until, f"{what}: let go after {bus.let_go_by_program[2]:.1f} s, before anyone asked for it\n{bus.said}"
    check_it_stood_still(bus, since, until, limp, what)
    assert "Back at rest" not in bus.said, f"{what}: {bus.said}"
    check_no_goal_was_far(bus, what)


def hold_the_arm_when_one_motor_lets_go():
    for script, joint, misses, at in itertools.product(("play", "slide"), range(6), (0, 1), (4, 7.2)):
        troubles = [(at, "let go", [joint]), *[(at + 0.02, "miss")] * misses]
        bus = let_motors_fail(script, troubles, ctrl_c_at=[149, 150])
        what = f"{script}, {JOINTS[joint]} at {at} s, {misses} missed reads"
        check_it_was_held(bus, at + 1, 150, [joint], what)
        assert f"Stopped: {JOINTS[joint]} has let go. The other motors hold the arm where it is." in bus.said, f"{what}: {bus.said}"
        assert f"The warmest motor is at {30 + JAW} degrees" in bus.said, bus.said
        assert bus.said.count(ASKS) >= 14, f"{what}: it asked {bus.said.count(ASKS)} times in 145 seconds"
        assert "Letting go of the arm now." in bus.said, f"{what}: {bus.said}"
    print("When one motor lets go, in the move or on the way home, the others hold the arm until someone asks twice.")


def hold_the_arm_while_it_taps():
    for joint, misses in itertools.product((PAN, FLEX, JAW), (0, 1)):
        bus = let_motors_fail("tap", [(12, "let go", [joint]), *[(12.02, "miss")] * misses], ctrl_c_at=[29, 30])
        check_it_was_held(bus, 13, 30, [joint], f"tap, {JOINTS[joint]}")
        assert f"Stopped: {JOINTS[joint]} has let go." in bus.said and ASKS in bus.said, bus.said
    print("The same while it taps the table.")


def hold_the_arm_when_it_folds_first():
    for script, joint in itertools.product(("play", "slide"), (LIFT, ROLL)):
        bus = let_motors_fail(script, [(1, "let go", [joint])], start=LYING, ctrl_c_at=[59, 60])
        check_it_was_held(bus, 2, 60, [joint], f"{script}, {JOINTS[joint]} while it folds first")
    print("The same while it folds to rest at the start.")


def hold_the_arm_when_one_motor_does_not_answer():
    for script, joint in itertools.product(("play", "slide", "tap"), (PAN, ELBOW)):
        asked_at = 30 if script == "tap" else 150
        bus = let_motors_fail(script, [(4, "silent", [joint], FOREVER)], ctrl_c_at=[20, asked_at], stays_stiff=True)
        check_it_was_held(bus, 7, asked_at, [], f"{script}, silent {JOINTS[joint]}")
        assert f"Stopped: {JOINTS[joint]} has stopped answering. The other motors hold the arm where it is." in bus.said, bus.said
    print("When one motor stops answering, the arm is held for as long as it takes.")


def hold_on_when_asked_once():
    for script in ("play", "slide"):
        bus = let_motors_fail(script, [(4, "let go", [ROLL])], ctrl_c_at=[30, 90])
        check_it_was_held(bus, 5, 90, [ROLL], f"{script}, asked once")
        bus = let_motors_fail(script, [(4, "let go", [ROLL])], ctrl_c_at=[12, 13])
        assert bus.said.count(ASKS) == 2, f"it asked {bus.said.count(ASKS)} times: at first, and after the first press"
        bus = let_motors_fail(script, [(0.1, "presses while it asks"), (4, "let go", [ROLL])], ctrl_c_at=[59, 60])
        check_it_was_held(bus, 5, 60, [ROLL], f"{script}, pressed twice before it asked")
        bus = let_motors_fail(script, [(4, "let go", [ROLL])], ctrl_c_at=[3.9, 60, 61])
        check_it_was_held(bus, 5, 61, [ROLL], f"{script}, stopped before the motor let go")
    print("Once isn't enough, and a stop from before the motor let go doesn't count.")


def hold_on_when_a_press_comes_as_it_asks():
    for script in ("play", "slide", "tap"):
        bus = let_motors_fail(script, [(4, "a press just after it asked"), (4, "let go", [ROLL])], ctrl_c_at=[20, 30])
        check_it_was_held(bus, 5, 30, [ROLL], f"{script}, pressed before anyone can have read the request")
        with unittest.mock.patch.object(play_on_arm, "TO_READ_IT_SECONDS", 0.01):
            bus = let_motors_fail(script, [(0.1, "presses while it asks"), (4, "let go", [ROLL])], ctrl_c_at=[20, 30])
        check_it_was_held(bus, 5, 30, [ROLL], f"{script}, pressed as it asked, and then the computer hung")
    print("A press from before anyone can have read the request doesn't count either.")


def hold_on_when_an_answer_makes_no_sense():
    for script, seconds in itertools.product(("play", "slide", "tap"), (0.06, 1, 8)):
        bus = let_motors_fail(script, [(4, "let go", [ROLL]), (6, "odd answers", [], seconds)], ctrl_c_at=[29, 30])
        check_it_was_held(bus, 5, 30, [ROLL], f"{script}, odd answers for {seconds} s")
        bus = let_motors_fail(script, [(4, "let go", [ROLL]), (6, "answers lack a motor")], ctrl_c_at=[29, 30])
        check_it_was_held(bus, 5, 30, [ROLL], f"{script}, answers that lack a motor")
    print("An answer that makes no sense doesn't end the hold.")


def name_a_second_motor():
    for script in ("play", "slide"):
        bus = let_motors_fail(script, [(4, "let go", [ROLL]), (16, "let go", [LIFT])], ctrl_c_at=[16.5, 16.5])
        check_it_was_held(bus, 5, 16.5, [ROLL, LIFT], f"{script}, two motors")
        assert "Stopped: shoulder_lift and wrist_roll have let go." in bus.said, bus.said
    print("A second motor that lets go is named too, and the others go on holding.")


def go_on_holding_when_it_works_again():
    for script, joint, seconds in itertools.product(("play", "slide", "tap"), range(6), (0.5, 12)):
        if script == "tap" and joint not in (PAN, JAW):
            continue
        at = 12 if script == "tap" else 4
        again, asked_at = at + seconds, at + seconds + 12
        what = f"{script}, {JOINTS[joint]} holds again after {seconds} s"
        bus = let_motors_fail(script, [(at, "let go", [joint]), (again, "holds again", [joint])], ctrl_c_at=[at + 1, asked_at])
        check_it_was_held(bus, again + 0.2, asked_at, [], what)
        late = bus.let_go_by_program[2] - asked_at
        assert late < 0.3, f"{what}: let go {late:.1f} s after the second press"
    for script in ("play", "slide", "tap"):
        bus = let_motors_fail(script, [(4, "silent", [ELBOW], 10)], ctrl_c_at=[20, 30])
        check_it_was_held(bus, 7, 30, [], f"{script}, the elbow answers again")
    print("When the motor works again, the arm is still held until someone asks twice.")


def leave_a_joint_where_it_sagged_to():
    for script, joint, k in itertools.product(("play", "slide"), (LIFT, ELBOW), range(6)):
        at = 4 + k / 25
        for again in ((at, "holds again when seen", [joint]), (at + 0.3, "holds again", [joint])):
            bus = let_motors_fail(script, [(at, "let go", [joint]), again], ctrl_c_at=[at + 3, at + 4])
            turned = abs(where_it_was(bus, at + 2.9)[joint] - bus.held_again_at) / TICKS_PER_DEGREE
            assert turned <= MOST_DEGREES_BACK, f"{script}: {JOINTS[joint]} held again and turned {turned:.1f} degrees"
    print("A joint that holds again stays where it had sagged to.")


def hold_the_arm_on_the_way_home():
    for script, moments in (("play", (2, 1.5, 0.5)), ("slide", (2, 1.5, 0.5)), ("tap", (1,))):
        ends_at = let_motors_fail(script, []).clock.t
        for before in moments:
            at = ends_at - before
            bus = let_motors_fail(script, [(at, "let go", [PAN])], ctrl_c_at=[at + 14, at + 15])
            assert "Going back to rest" in bus.said.split(ASKS)[0], f"{script}: it wasn't on its way home"
            check_it_was_held(bus, at + 0.5, at + 15, [PAN], f"{script}, on the way home")
    print("The same on the way home.")


def keep_hold_of_what_it_carries():
    holding = [[*test_way_home.PLACE_A, test_way_home.OPEN], *[[*test_way_home.PLACE_A, test_way_home.SHUT_ON_IT]] * 2]
    for way, (what, joint) in itertools.product((test_way_home.play, test_way_home.slide), (("silent", PAN), ("silent", JAW), ("let go", PAN))):
        bus = way(holding, bus_kind=failing(test_way_home.ThingInReach, [(8, what, [joint], 5)], False), ctrl_c_at=[59, 60])
        most, least = (pick(goal for at, goal in bus.jaw_goals if 20 <= at < 59) for pick in (max, min))
        assert test_way_home.THING_WIDTH - 90 <= least <= most <= test_way_home.THING_WIDTH - 20, f"{way.__name__}, {what}: the jaw is told {least} to {most}"
    for script, at, pushed in itertools.product(("play", "slide"), (4, 6.5), (-300, -40, 300)):
        bus = let_motors_fail(script, [(at, "let go", [JAW]), (at, "is pushed", [JAW], pushed), (15, "holds again", [JAW])], ctrl_c_at=[29, 30])
        opened = (where_it_was(bus, 25)[JAW] - where_it_was(bus, 14)[JAW]) / TICKS_PER_DEGREE
        assert abs(opened) <= 0.5, f"{script}: the jaw turned by {opened:.1f} degrees when it held again"
    print("The jaw keeps pressing lightly on what it holds, and one that let go doesn't turn when it holds again.")


def hold_on_when_each_was_off_for_a_moment():
    for script in ("play", "slide"):
        bus = let_motors_fail(script, [(4, "let go", [ROLL]), (10, "one by one")], ctrl_c_at=[59, 60])
        check_it_was_held(bus, 5, 60, [ROLL], f"{script}, asked one by one each motor was off")
    print("Only a look at all six at once tells that they have all let go.")


def go_on_after_a_missed_read_while_the_motors_rest():
    for script, at in itertools.product(("play", "slide"), (3.7, 4.2, 4.9)):
        bus = let_motors_fail(script, [(at, "miss")], start=LYING, wall=(ELBOW, 2650), wall_stands=(0, 6))
        assert "Resting the motors" in bus.said and "Back at rest" in bus.said, f"{script}, missed read at {at} s: {bus.said}"
        check_it_came_home(bus, f"{script}, missed read at {at} s")
    print("One missed read while the motors rest doesn't let go of the arm.")


def press_lightly_on_what_was_in_the_way():
    bent_back = [*RAISED[:ELBOW], 2900, *RAISED[ELBOW + 1 :]]
    for script, tenth in itertools.product(("play", "slide"), range(12)):
        at = 3.6 + tenth / 10
        more = dict(poses=(RAISED, bent_back), wall=(ELBOW, 2400), wall_from=3.2) if script == "play" else dict(poses=(RAISED, bent_back), wall=(ELBOW, 2400))
        bus = let_motors_fail(script, [(3, "miss a position", [ELBOW]), (at, "let go", [ROLL])], ctrl_c_at=[60, 61], **more)
        ahead = (bus.goal[ELBOW] - bus.position[ELBOW]) / TICKS_PER_DEGREE
        assert ahead <= 7, f"{script}, let go at {at} s: the elbow pushed {ahead:.0f} degrees past what was in the way"
    print("While it holds, no joint pushes on against what was in its way.")


def end_when_all_have_let_go():
    for script, seconds, later in itertools.product(("play", "slide", "tap"), (0.1, 0.6), (0, 0.05, 20)):
        first, rest = [LIFT, ROLL], [PAN, ELBOW, FLEX, JAW]
        bus = let_motors_fail(script, [(4, "let go", first, seconds), (4 + later, "let go", rest, seconds)])
        assert "servos restarted" in bus.said and bus.goals_after_it_was_told == 0, f"{script}: {bus.goals_after_it_was_told} goals\n{bus.said}"
    print("When all six have restarted, no goal is sent and the script ends.")


def still_give_up_when_something_is_in_the_way():
    bus = let_motors_fail("play", [], wall=(ELBOW, 2400), wall_from=5.5)
    assert "Could not get back to rest: elbow_flex" in bus.said and ASKS not in bus.said, bus.said
    print("An elbow that something holds back isn't taken for one that let go.")


def try_random_troubles():
    pick = random.Random(184)
    held = restarted = 0
    for number in range(200):
        script, at = pick.choice(("play", "slide")), pick.uniform(0.3, 14)
        joints = pick.sample(range(6), pick.choice((1, 1, 1, 2, 3, 5, 6)))
        what_happens = pick.choice(("let go", "let go", "silent")) if len(joints) < 6 else "let go"
        seconds = pick.choice((0.1, 0.3, 0.8)) if len(joints) == 6 else pick.choice((0, 0.1, 0.8)) if what_happens == "let go" else pick.choice((0.5, 3, 30))
        troubles = [(at, what_happens, joints, seconds)]
        troubles += [(pick.choice((at + pick.uniform(0, 0.4), pick.uniform(0.3, 30))), "miss") for _ in range(pick.choice((0, 1, 1, 2)))]
        if pick.random() < 0.3 and len(joints) < 6:
            troubles.append((at + pick.uniform(0.5, 20), "let go", pick.sample(range(6), pick.choice((1, 1, 2)))))
        if pick.random() < 0.4 and len(joints) < 6:
            troubles.append((at + pick.uniform(0.1, 20), "holds again", joints))
        poses = [
            [pick.randint(1500, 2600), pick.randint(1300, 1800), pick.randint(1900, 2600), pick.randint(2000, 2700), pick.randint(1800, 3900), pick.randint(2100, 3000)]
            for _ in range(pick.choice((1, 2, 3)))
        ]
        stops = sorted([pick.uniform(1, 60) for _ in range(pick.choice((0, 1)))] + [70, 170, 171, 172])
        bus = let_motors_fail(script, troubles, pick.random() < 0.3, pick.choice((REST, REST, LYING)), poses, ctrl_c_at=stops)
        what = f"{number}: {script}, {troubles}, {poses}, {stops}"
        asked = bus.let_go_by_program[2] >= 70 and "Letting go of the arm now." in bus.said
        if not asked:
            check_it_came_home(bus, what)
        check_no_goal_was_far(bus, what)
        assert bus.goals_after_it_was_told == 0, f"{what}: {bus.goals_after_it_was_told} goals after it was told that all six are off"
        if ASKS in bus.said:
            assert bus.code == 1 and "Back at rest" not in bus.said.split(ASKS)[1], f"{what}: it says that all went well"
        held += ASKS in bus.said
        restarted += "servos restarted" in bus.said
    assert held > 60 and restarted > 5, (held, restarted)
    print("200 random runs: a raised arm is let go of only when someone asks twice.")


def main():
    hold_the_arm_when_one_motor_lets_go()
    hold_the_arm_while_it_taps()
    hold_the_arm_when_it_folds_first()
    hold_the_arm_when_one_motor_does_not_answer()
    hold_on_when_asked_once()
    hold_on_when_a_press_comes_as_it_asks()
    hold_on_when_an_answer_makes_no_sense()
    name_a_second_motor()
    go_on_holding_when_it_works_again()
    leave_a_joint_where_it_sagged_to()
    hold_the_arm_on_the_way_home()
    keep_hold_of_what_it_carries()
    hold_on_when_each_was_off_for_a_moment()
    go_on_after_a_missed_read_while_the_motors_rest()
    press_lightly_on_what_was_in_the_way()
    end_when_all_have_let_go()
    still_give_up_when_something_is_in_the_way()
    try_random_troubles()
    print("All checks passed: a motor that lets go doesn't make the others let go.")


if __name__ == "__main__":
    main()
