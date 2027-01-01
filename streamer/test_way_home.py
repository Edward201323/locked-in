#!/usr/bin/env python3
import contextlib
import io
import itertools
import math
import pathlib
import random
import sys
import unittest.mock

import numpy as np

import play_on_arm
import test_drive_arm
import test_play_on_arm
from test_play_on_arm import CAL, REST, TICKS_PER_DEGREE

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / "simulator"))
import check_fk

JAW = 5
OPEN, THING_WIDTH, SHUT_ON_IT = 3000, 2500, 2440
BESIDE_REST = [2500, 1500, 2500, 2400, 2800]
PLACE_A = [1700, 1650, 2250, 2300, 2400]
PLACE_B = [2450, 1700, 2150, 2250, 2650]
ABOVE_B = [2450, 1300, 2150, 2250, 2650]
REACH_TICKS = 5 * TICKS_PER_DEGREE
SLACK_TICKS = 1 * TICKS_PER_DEGREE
SECONDS_PER_MOVE = 3.0


class SaggingArm(test_play_on_arm.FakeBus):
    hangs_down = (0, 50, 50, 0, 0, 0)

    def _advance(self):
        told = self.goal
        self.goal = [None if goal is None else goal + down for goal, down in zip(told, self.hangs_down)]
        super()._advance()
        self.goal = told


class ThingInReach(test_play_on_arm.FakeBus):
    thing_at = tuple(PLACE_A)
    width = THING_WIDTH

    def __init__(self, *args, **more):
        super().__init__(*args, **more)
        self.thing = list(self.thing_at)
        self.taken_from = None
        self.came_open = True
        self.right_places = []

    def _advance(self):
        super()._advance()
        *arm, jaw = self.position
        if self.taken_from:
            self.thing = arm
            self.position[JAW] = max(jaw, self.width)
            if jaw > self.width + SLACK_TICKS:
                self.taken_from = None
        elif play_on_arm.farthest(arm, self.thing) > REACH_TICKS:
            self.came_open = jaw > self.width
        elif self.came_open and jaw <= self.width:
            self.taken_from = self.thing
            self.position[JAW] = self.width
        if not self.right_places and "Going back to rest..." in sys.stdout.getvalue():
            self.right_places = [self.thing] + ([self.taken_from] if self.taken_from else [])


class SaggingArmWithThing(ThingInReach, SaggingArm):
    thing_at = tuple(tick + down for tick, down in zip(PLACE_A, SaggingArm.hangs_down))


@contextlib.contextmanager
def on_pretend_servos(bus_kind):
    with (
        unittest.mock.patch.multiple(test_play_on_arm, FakeBus=bus_kind, check_datagrams=lambda bus: None),
        contextlib.redirect_stdout(io.StringIO()),
    ):
        yield


def play(moves, seconds_per_move=SECONDS_PER_MOVE, bus_kind=ThingInReach, **more):
    samples = []
    for start, end in zip([REST, *moves], moves):
        for k in range(int(seconds_per_move * 120)):
            share = (1 - math.cos(math.pi * k / (seconds_per_move * 120))) / 2
            samples.append((len(samples) / 120, test_play_on_arm.angles([a + (b - a) * share for a, b in zip(start, end)])))
    with on_pretend_servos(bus_kind):
        return test_play_on_arm.run("play", REST, samples, **more)[0]


def slide(moves, seconds_per_move=SECONDS_PER_MOVE, bus_kind=ThingInReach, quit_at=None, **more):
    steps = [(k * seconds_per_move, move) for k, move in enumerate(moves)]
    quit_at = quit_at or len(moves) * seconds_per_move
    with on_pretend_servos(bus_kind):
        bus, *_, bus.output = test_drive_arm.run("slide", REST, steps, quit_at, **more)
    return bus


def check_the_thing_stays(bus, what):
    hangs_down = max(getattr(bus, "hangs_down", [0]))
    assert test_play_on_arm.off_rest(bus) <= hangs_down + play_on_arm.SETTLE_TICKS, f"{what}: not back at rest"
    assert not bus.taken_from, f"{what}: the arm came home with the thing"
    apart = min(play_on_arm.farthest(bus.thing, place) for place in bus.right_places) / TICKS_PER_DEGREE
    assert apart <= 5, f"{what}: the thing is {apart:.0f} degrees of arm from where it has to be"


def leave_what_was_put_down():
    carried = [[*PLACE_A, OPEN], [*PLACE_A, SHUT_ON_IT], [*ABOVE_B, SHUT_ON_IT], [*PLACE_B, SHUT_ON_IT], [*PLACE_B, OPEN]]
    for name, more in (("open around it", []), ("above it", [[*ABOVE_B, OPEN]]), ("above it and shut", [[*ABOVE_B, OPEN], [*ABOVE_B, 2100]])):
        for way, arm in itertools.product((play, slide), (ThingInReach, SaggingArmWithThing)):
            bus = way(carried + more, bus_kind=arm)
            check_the_thing_stays(bus, f"{way.__name__}, {arm.__name__}, ending {name}")
            assert play_on_arm.farthest(bus.thing, PLACE_B) <= REACH_TICKS, "the thing was never carried to B"
    print("What was carried from A to B stays at B, and the arm goes home without it.")


def put_back_what_it_still_holds():
    holding = [[*PLACE_A, OPEN], [*PLACE_A, SHUT_ON_IT], [*ABOVE_B, SHUT_ON_IT]]
    for way in (play, slide):
        bus = way(holding)
        check_the_thing_stays(bus, f"{way.__name__}, still holding it")
        assert play_on_arm.farthest(bus.thing, PLACE_A) <= REACH_TICKS and "Putting it back" in bus.output
    print("A thing that it still holds goes back to A, where it was taken.")


def runs_into_the_thing(order):
    thing_is_at, arm_is_at, is_open, holds = "A", None, True, False
    for move in order:
        if move in ("open", "shut"):
            is_open = move == "open"
            holds = move == "shut" and (holds or arm_is_at == thing_is_at)
            continue
        arm_is_at = move
        if holds:
            thing_is_at = move
        elif arm_is_at == thing_is_at and not is_open:
            return True
    return False


def try_every_short_order():
    moves = {"A": PLACE_A, "B": PLACE_B, "open": OPEN, "shut": SHUT_ON_IT}
    tried = carried = 0
    for order in itertools.chain.from_iterable(itertools.product(moves, repeat=length) for length in range(1, 6)):
        if any(a == b for a, b in zip(order, order[1:])) or runs_into_the_thing(order):
            continue
        pose, poses = [*BESIDE_REST, OPEN], []
        for move in order:
            pose = [*pose[:JAW], moves[move]] if move in ("open", "shut") else [*moves[move], pose[JAW]]
            poses.append(pose)
        for way in (play, slide):
            bus = way(poses, seconds_per_move=2.0)
            check_the_thing_stays(bus, f"{way.__name__} {' '.join(order)}")
            tried += 1
            carried += play_on_arm.farthest(bus.thing, PLACE_A) > REACH_TICKS
    assert carried > 10, "hardly any order carried the thing anywhere"
    print(f"{tried} orders of going to A or B, opening and shutting: the thing always stays where it was let go.")


def try_random_moves_and_troubles():
    pick = random.Random(26)
    carried = 0
    for number in range(60):
        place = [pick.randint(1500, 2600), pick.randint(1400, 1800), pick.randint(1900, 2500), pick.randint(2000, 2600), pick.randint(1800, 3200)]
        moves = [[*PLACE_A, OPEN], [*PLACE_A, SHUT_ON_IT], [*place, SHUT_ON_IT], [*place, OPEN]]
        if pick.random() < 0.5:
            moves.append([place[0], place[1] - 300, *place[2:], pick.choice([OPEN, 2100])])
        seconds = len(moves) * SECONDS_PER_MOVE
        at = pick.uniform(1, seconds + 6)
        way, trouble = pick.choice([play, slide]), pick.choice(["ctrl_c", "silent", "nothing"])
        more = {"ctrl_c": {"ctrl_c_at": [at]}, "silent": {"silent": (at, at + 0.4)}, "nothing": {}}[trouble]
        bus = way(moves, **more)
        check_the_thing_stays(bus, f"{number}: {way.__name__}, {trouble} at {at:.2f} s, to {place}")
        carried += play_on_arm.farthest(bus.thing, PLACE_A) > REACH_TICKS
    assert carried > 10, "hardly any move carried the thing anywhere"
    print("60 random moves, stopped or cut off at any moment: the thing always stays where it was let go.")


def strays_from(way_there, way_home):
    return max(min(play_on_arm.farthest(pose[:JAW], earlier[:JAW]) for earlier in way_there) for pose in way_home) / TICKS_PER_DEGREE


def come_back_the_way_it_went():
    round_a_corner = [[*REST[:1], 1700, *REST[2:]], [1300, 1700, *REST[2:]], [1300, 1700, 2000, *REST[3:]]]
    for way in (play, slide):
        for name, more in (
            ("an arm that sags 4 degrees", {"bus_kind": SaggingArm}),
            ("servos silent on the way home", {"silent": (11.0, 11.4)}),
            ("servos silent later on the way home", {"silent": (13.0, 13.4)}),
        ):
            bus = way(round_a_corner, **more)
            away = [pose for pose in bus.sent if play_on_arm.farthest(pose, REST) > 2]
            corner = max(range(len(away)), key=lambda k: -away[k][2])
            strayed = strays_from([REST, *away[: corner + 1]], away[corner:])
            print(f"    {way.__name__}, {name}: at most {strayed:.1f} degrees from the way there")
            assert strayed <= 3, f"{way.__name__}, {name}: strayed {strayed:.0f} degrees from the way it went"
            assert test_play_on_arm.off_rest(bus) <= max(SaggingArm.hangs_down) + play_on_arm.SETTLE_TICKS
    print("With a jaw that never closed on anything, the arm comes back the way it went.")


def gripper_at(ticks):
    *arm, jaw = play_on_arm.to_angles(ticks, CAL)
    return check_fk.link_poses([*map(math.degrees, arm), jaw])["gripper_link"]


def back_off_along_the_fingers():
    pick = random.Random(7)
    whole = 0
    for _ in range(200):
        ends = (1200, 2900), (1100, 2300), (1400, 2800), (1500, 2900), (1100, 3000)
        pose = [*(pick.randint(*joint) for joint in ends), OPEN]
        began = gripper_at(pose)
        fingers = -began[:3, 2]
        path = play_on_arm.backed_off(pose, CAL)
        whole += len(path) * play_on_arm.BACK_OFF_METRES_PER_STEP > 0.119
        for place in {*range(4, len(path), 15), len(path) - 1} - {-1}:
            gone = (place + 1) * play_on_arm.BACK_OFF_METRES_PER_STEP
            meant = -min(gone, 0.07) * fingers + [0, 0, max(gone - 0.07, 0)]
            off = np.linalg.norm(gripper_at(path[place])[:3, 3] - began[:3, 3] - meant) * 1000
            assert off <= 12, f"{pose}: after {gone * 1000:.0f} mm it is {off:.0f} mm off its way"
    assert whole > 50, "hardly any pose could back off all the way"
    print(f"{whole} of 200 random poses back off 7 cm from where the fingers point and then rise 5 cm, the others part of it.")


def main():
    leave_what_was_put_down()
    put_back_what_it_still_holds()
    come_back_the_way_it_went()
    back_off_along_the_fingers()
    try_random_moves_and_troubles()
    try_every_short_order()
    print("\nThe arm never undoes its move on the way home.")


if __name__ == "__main__":
    main()
