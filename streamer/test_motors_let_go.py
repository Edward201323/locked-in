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
CREEPS_DEGREES = 8
ASKS = "Hold the arm with your hand"
HOLDS_AGAIN = "All motors hold the arm again"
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
            self.look_off_once = set()
            self.holds_again_when_seen = None
            self.jaw_goals = []
            self.misses_a_position = False

        def _advance(self):
            seconds = self.clock.t - self.updated
            while self.to_come and self.torque_ever and self.to_come[0][0] <= self.clock.t:
                self.begin(*self.to_come.pop(0))
            super()._advance()
            self.places.append((self.clock.t, list(self.position)))
            self.jaw_goals.append((self.clock.t, self.goal[JAW]))
            for joint, began in self.fell_from.items():
                if joint in self.stiff or joint not in SAGS_DEGREES or self.let_go_by_program:
                    continue
                low, high = (CAL[JOINTS[joint]][end] for end in ("range_min", "range_max"))
                lowest = min(max(began + SAGS_DEGREES[joint] * TICKS_PER_DEGREE, low + 25), high - 25)
                step = SAGS_DEGREES_PER_SECOND * TICKS_PER_DEGREE * seconds
                self.position[joint] += max(-step, min(step, lowest - self.position[joint]))

        def begin(self, at, what, joints=(), seconds=0.0):
            if what == "presses while it asks":
                self.presses_to_come = 2
                return
            if what == "holds again":
                self.stiff |= set(joints)
                return
            if what == "miss":
                self.misses.append(at)
                return
            if what == "holds again when seen":
                self.holds_again_when_seen = joints[0]
                return
            if what == "miss a position":
                self.misses_a_position = True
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
            if name == "Present_Temperature" and self.presses_to_come:
                self.presses_to_come -= 1
                signal.raise_signal(signal.SIGINT)
            if name == "Torque_Enable" and motors and JOINTS.index(motors) in self.look_off_once:
                self.look_off_once.remove(JOINTS.index(motors))
                return {motors: 0}
            if motors:
                return super().sync_read(name, normalize, num_retry, motors)
            if self.misses or (self.misses_a_position and name == "Present_Position"):
                self.misses = self.misses[1:]
                self.misses_a_position = False
                self.clock.sleep(0.05)
                raise ConnectionError("There is no status packet!")
            self.told_that_all_are_off |= name == "Torque_Enable" and self.torque_ever and not self.stiff
            answer = super().sync_read(name, normalize, num_retry)
            if name == "Torque_Enable" and self.holds_again_when_seen is not None:
                self.stiff.add(self.holds_again_when_seen)
                self.held_again_at = self.position[self.holds_again_when_seen]
                self.holds_again_when_seen = None
            return answer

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
        bus = let_motors_fail("tap", [(12, "let go", [joint]), *[(12.02, "miss")] * misses], ctrl_c_at=[149, 150])
        check_it_was_held(bus, 13, 150, [joint], f"tap, {JOINTS[joint]}")
        assert f"Stopped: {JOINTS[joint]} has let go." in bus.said and ASKS in bus.said, bus.said
    at = let_motors_fail("tap", []).clock.t - 1
    bus = let_motors_fail("tap", [(at, "let go", [PAN]), (at + 5, "holds again", [PAN])], ctrl_c_at=[150])
    assert "Going back to rest" in bus.said.split(ASKS)[0] and "Back at rest" in bus.said and bus.code == 1, f"on the way home: {bus.said}"
    print("The same while it taps the table.")


def hold_the_arm_when_it_folds_first():
    for script, joint in itertools.product(("play", "slide"), (LIFT, ROLL)):
        bus = let_motors_fail(script, [(1, "let go", [joint])], start=LYING, ctrl_c_at=[59, 60])
        check_it_was_held(bus, 2, 60, [joint], f"{script}, {JOINTS[joint]} while it folds first")
    print("The same while it folds to rest at the start.")


def hold_the_arm_when_one_motor_does_not_answer():
    for script, joint in itertools.product(("play", "slide", "tap"), (PAN, ELBOW)):
        bus = let_motors_fail(script, [(4, "silent", [joint], FOREVER)], ctrl_c_at=[149, 150], stays_stiff=True)
        check_it_was_held(bus, 5, 150, [], f"{script}, silent {JOINTS[joint]}")
        assert f"Stopped: {JOINTS[joint]} doesn't answer. The other motors hold the arm where it is." in bus.said, bus.said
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


def name_a_second_motor():
    for script in ("play", "slide"):
        bus = let_motors_fail(script, [(4, "let go", [ROLL]), (16, "let go", [LIFT])], ctrl_c_at=[16.5, 16.5])
        check_it_was_held(bus, 5, 16.5, [ROLL, LIFT], f"{script}, two motors")
        assert "Stopped: shoulder_lift and wrist_roll have let go." in bus.said, bus.said
    print("A second motor that lets go is named too, and the others go on holding.")


def stay_when_a_motor_takes_hold_again():
    for script, joint in itertools.product(("play", "slide"), range(6)):
        for seconds in (0.5, 1, 20):
            troubles = [(4, "let go", [joint]), (4 + seconds, "holds again", [joint])]
            what = f"{script}, {JOINTS[joint]} holds again after {seconds} s"
            bus = let_motors_fail(script, troubles, ctrl_c_at=[60, 61])
            assert HOLDS_AGAIN in bus.said, f"{what}: {bus.said}"
            stood, stands = where_it_was(bus, 4 + seconds), where_it_was(bus, 59)
            jumped = max(abs(a - b) / TICKS_PER_DEGREE for a, b in zip(stood, stands))
            assert jumped <= CREEPS_DEGREES, f"{what}: the arm moved {jumped:.0f} degrees then"
            bus = let_motors_fail(script, troubles, ctrl_c_at=[60])
            check_it_came_home(bus, what)
            assert "Back at rest" in bus.said and bus.code == 1, f"{what}: {bus.said}"
    for script in ("play", "slide", "tap"):
        bus = let_motors_fail(script, [(4, "silent", [ELBOW], 20)], ctrl_c_at=[60])
        check_it_came_home(bus, f"{script}, the elbow answers again")
        assert HOLDS_AGAIN in bus.said and "Back at rest" in bus.said and bus.code == 1, bus.said
    print("A motor that takes hold again stays where it is, and the arm goes home only when asked.")


def count_the_presses_from_what_it_said():
    troubles = [(4, "let go", [ROLL]), (20, "holds again", [ROLL])]
    for script in ("play", "slide"):
        bus = let_motors_fail(script, troubles, ctrl_c_at=[10, 30])
        check_it_came_home(bus, f"{script}, asked once before the motor held again and once after")
        check_it_stood_still(bus, 20, 30, [], f"{script}, asked only before the motor held again")
        assert "Back at rest" in bus.said, bus.said
        bus = let_motors_fail(script, troubles, ctrl_c_at=[30, 31])
        assert 31 <= bus.let_go_by_program[2] < 31.3, f"{script}: let go {bus.let_go_by_program[2] - 31:.1f} s after the second press"
        another = [(40, "presses while it asks"), (40, "let go", [PAN])]
        bus = let_motors_fail(script, troubles + another, ctrl_c_at=[80, 90])
        check_it_was_held(bus, 41, 90, [PAN], f"{script}, pressed twice before it asked about another motor")
    print("Once sends it home after all motors hold again, and one more press on the way lets go.")


def go_home_after_a_missed_read():
    for script in ("play", "slide", "tap"):
        bus = let_motors_fail(script, [(4, "let go", [ROLL]), (10, "holds again", [ROLL]), (20, "miss a position")], ctrl_c_at=[30])
        assert "Back at rest" in bus.said, f"{script}: {bus.said}"
        check_it_came_home(bus, script)
    print("One missed read as it sets off for home doesn't let go of the arm.")


def hold_on_when_each_was_off_for_a_moment():
    for script in ("play", "slide"):
        bus = let_motors_fail(script, [(4, "let go", [ROLL]), (10, "one by one")], ctrl_c_at=[59, 60])
        check_it_was_held(bus, 5, 60, [ROLL], f"{script}, asked one by one each motor was off")
    print("Only a look at all six at once tells that they have all let go.")


def check_it_sets_off_slowly(bus, what, asked_at=30):
    check_it_came_home(bus, what)
    turned = max(abs(a - b) for a, b in zip(where_it_was(bus, asked_at), where_it_was(bus, asked_at + 0.15))) / TICKS_PER_DEGREE
    assert turned <= 2.5, f"{what}: a joint jumped {turned:.1f} degrees as it set off"


def start_slowly_from_where_it_sagged_to():
    for script, joint, more in itertools.product(("play", "slide", "tap"), (LIFT, ELBOW, FLEX), (0, 0.05, 0.08)):
        at = 12 if script == "tap" else 4
        troubles = [(at, "let go", [joint]), (at + 0.01, "miss"), (at + 0.07 + more, "holds again", [joint])]
        check_it_sets_off_slowly(let_motors_fail(script, troubles, ctrl_c_at=[30]), f"{script}, {JOINTS[joint]} sagged a little")
    for script, joint, k in itertools.product(("play", "slide", "tap"), (LIFT, ELBOW), range(6)):
        at = (12 if script == "tap" else 4) + k / 25
        bus = let_motors_fail(script, [(at, "let go", [joint]), (at, "holds again when seen", [joint])], ctrl_c_at=[60])
        check_it_sets_off_slowly(bus, f"{script}, {JOINTS[joint]} held again at once", 60)
        turned = abs(where_it_was(bus, 50)[joint] - bus.held_again_at) / TICKS_PER_DEGREE
        assert turned <= 1.5, f"{script}: {JOINTS[joint]} held again at once and turned {turned:.1f} degrees"
    print("The way home begins where a joint sagged to, also when it sagged only a little.")


@test_way_home.reading_the_model_once()
def fold_on_when_asked():
    points = test_way_home.points_of_the_arm()
    heights = lambda bus, since: [test_way_home.height_over_table(points, [round(tick) for tick in place]) for at, place in bus.places[::4] if at >= since]
    for script, start, joint in itertools.product(("play", "slide"), ([2079, 2600, 2700, 2500, 3030, 2221], LYING), (PAN, ROLL, LIFT)):
        more = dict(start=start, poses=(REST, REST))
        undisturbed = min(heights(let_motors_fail(script, [], **more), 0))
        bus = let_motors_fail(script, [(2, "let go", [joint]), (2.4, "holds again", [joint])], ctrl_c_at=[30], **more)
        check_it_came_home(bus, f"{script}, {JOINTS[joint]} let go while it folded")
        sagged = min(height for height in heights(bus, 0)[: round(2.9 * 15)])
        lowest = min(heights(bus, 30))
        assert lowest >= min(undisturbed, sagged) - 0.005, f"{script}, {JOINTS[joint]}: {lowest * 1000:.0f} mm over the table, {undisturbed * 1000:.0f} mm without a fault"
    print("After a fold that was cut short it gets to rest on the way it would have taken.")


def go_on_after_a_missed_read_while_the_motors_rest():
    for script, at in itertools.product(("play", "slide"), (3.7, 4.2, 4.9)):
        bus = let_motors_fail(script, [(at, "miss")], start=LYING, wall=(ELBOW, 2650), wall_stands=(0, 6))
        assert "Resting the motors" in bus.said and "Back at rest" in bus.said, f"{script}, missed read at {at} s: {bus.said}"
        check_it_came_home(bus, f"{script}, missed read at {at} s")
    print("One missed read while the motors rest doesn't let go of the arm.")


def hold_it_again_on_the_way_home():
    for script in ("play", "slide"):
        troubles = [(4, "let go", [ROLL]), (20, "holds again", [ROLL]), (31, "let go", [PAN])]
        bus = let_motors_fail(script, troubles, ctrl_c_at=[30, 89, 90])
        check_it_was_held(bus, 32, 90, [PAN], f"{script}, a second time")
    print("When another motor lets go on the way home, the arm is held again.")


def press_lightly_on_what_was_in_the_way():
    bent_back = [*RAISED[:ELBOW], 2900, *RAISED[ELBOW + 1 :]]
    for script, tenth in itertools.product(("play", "slide"), range(12)):
        at = 3.6 + tenth / 10
        more = dict(poses=(RAISED, bent_back), wall=(ELBOW, 2400), wall_from=3.2) if script == "play" else dict(poses=(RAISED, bent_back), wall=(ELBOW, 2400))
        bus = let_motors_fail(script, [(at, "let go", [ROLL])], ctrl_c_at=[60, 61], **more)
        ahead = (bus.goal[ELBOW] - bus.position[ELBOW]) / TICKS_PER_DEGREE
        assert ahead <= 7, f"{script}, let go at {at} s: the elbow pushed {ahead:.0f} degrees past what was in the way"
    print("While it holds, no joint pushes on against what was in its way.")


def put_back_what_it_carried():
    holding = [[*test_way_home.PLACE_A, test_way_home.OPEN], [*test_way_home.PLACE_A, test_way_home.SHUT_ON_IT], [*test_way_home.ABOVE_B, test_way_home.SHUT_ON_IT]]
    for way in (test_way_home.play, test_way_home.slide):
        bus = way(holding, bus_kind=failing(test_way_home.ThingInReach, [(8, "silent", [PAN], 5)], False), ctrl_c_at=[30])
        assert HOLDS_AGAIN in bus.output and "Back at rest" in bus.output, bus.output
        test_way_home.check_the_thing_stays(bus, f"{way.__name__}, held while it carried something")
        assert play_on_arm.farthest(bus.thing, test_way_home.PLACE_A) <= test_way_home.REACH_TICKS, "it wasn't put back where it was taken"
        for again in (31, 31.5, 32, 33):
            twice = failing(test_way_home.ThingInReach, [(8, "silent", [PAN], 5), (again, "silent", [LIFT], 5)], False)
            bus = way(holding, bus_kind=twice, ctrl_c_at=[30, 60])
            check_no_goal_was_far(bus, f"{way.__name__}, held again at {again} s")
            test_way_home.check_the_thing_stays(bus, f"{way.__name__}, held again at {again} s while it put something back")
        for again in (30.7, 30.9, 31.1):
            twice = failing(test_way_home.ThingInReach, [(8, "silent", [PAN], 5), (again, "let go", [LIFT]), (again + 1, "holds again", [LIFT])], False)
            bus = way(holding, bus_kind=twice, ctrl_c_at=[30, 60])
            how_far = lambda at: abs(where_it_was(bus, at)[PAN] - test_way_home.PLACE_A[PAN]) / TICKS_PER_DEGREE
            assert 5 < how_far(59), "it was already where it had been taken"
            farthest = max(how_far(60 + k / 10) for k in range(20))
            assert farthest <= how_far(59) + 2, f"{way.__name__}: it carried the thing {farthest - how_far(59):.0f} degrees back to where it had come from"
        far_out = [2700, *test_way_home.ABOVE_B[1:]]
        for again in (31, 31.3, 31.6, 31.9):
            twice = failing(test_way_home.ThingInReach, [(11, "silent", [PAN], 5), (again, "let go", [LIFT]), (again + 1, "holds again", [LIFT])], False)
            bus = way([*holding[:2], [*far_out, test_way_home.SHUT_ON_IT], holding[2]], bus_kind=twice, ctrl_c_at=[30, 60])
            on_the_way = itertools.takewhile(lambda pan: pan > test_way_home.PLACE_A[PAN] + 20, (place[PAN] for at, place in bus.places if at >= 59))
            pan = list(on_the_way)
            turned_back = max(after - min(pan[: k + 1]) for k, after in enumerate(pan)) / TICKS_PER_DEGREE
            assert turned_back <= 2, f"{way.__name__}, held again at {again} s: it turned {turned_back:.0f} degrees back to where it had come from"
            test_way_home.check_the_thing_stays(bus, f"{way.__name__}, held again at {again} s after a detour")
        beside_rest = [*(place + 10 for place in REST[:JAW]), test_way_home.SHUT_ON_IT]
        bus = way([*holding[:2], beside_rest], bus_kind=failing(test_way_home.ThingInReach, [(11, "silent", [JAW], 5)], False), ctrl_c_at=[30])
        weakest = max(goal for at, goal in bus.jaw_goals if 20 <= at < 30)
        assert weakest <= test_way_home.THING_WIDTH - 20, f"{way.__name__}: the jaw presses no longer on what it holds"
        assert HOLDS_AGAIN in bus.output and "Putting it back" in bus.output, f"{way.__name__}, something held beside the rest position: {bus.output}"
        test_way_home.check_the_thing_stays(bus, f"{way.__name__}, held beside the rest position")
    print("What it carried goes back to where it was taken.")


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
    held = restarted = again = 0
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
            assert bus.code == 1, f"{what}: it says that all went well"
        held += ASKS in bus.said
        again += HOLDS_AGAIN in bus.said
        restarted += "servos restarted" in bus.said
    assert held > 60 and restarted > 5 and again > 20, (held, restarted, again)
    print("200 random runs: a raised arm is let go of only when someone asks twice.")


def main():
    hold_the_arm_when_one_motor_lets_go()
    hold_the_arm_while_it_taps()
    hold_the_arm_when_it_folds_first()
    hold_the_arm_when_one_motor_does_not_answer()
    hold_on_when_asked_once()
    name_a_second_motor()
    stay_when_a_motor_takes_hold_again()
    count_the_presses_from_what_it_said()
    go_home_after_a_missed_read()
    hold_on_when_each_was_off_for_a_moment()
    start_slowly_from_where_it_sagged_to()
    fold_on_when_asked()
    go_on_after_a_missed_read_while_the_motors_rest()
    hold_it_again_on_the_way_home()
    press_lightly_on_what_was_in_the_way()
    put_back_what_it_carried()
    end_when_all_have_let_go()
    still_give_up_when_something_is_in_the_way()
    try_random_troubles()
    print("All checks passed: a motor that lets go doesn't make the others let go.")


if __name__ == "__main__":
    main()
