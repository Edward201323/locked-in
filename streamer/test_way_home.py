#!/usr/bin/env python3
import contextlib
import functools
import io
import itertools
import math
import pathlib
import random
import sys
import tempfile
import unittest.mock
import xml.etree.ElementTree as ET

import numpy as np

import joint_zeros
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
BASE_OVER_TABLE_METRES = 0.0024


class SaggingArm(test_play_on_arm.FakeBus):
    hangs_down = (0, 50, 50, 0, 0, 0)

    def _advance(self):
        told = self.goal
        self.goal = [None if goal is None else goal + down for goal, down in zip(told, self.hangs_down)]
        super()._advance()
        self.goal = told


BESIDE_THE_REST_PLACE = [2099, 870, 3034, 2857, 3030]
NOWHERE_NEAR = (3000, 2000, 2000, 1000, 2000)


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
            self.turned_home_at = self.clock.t
            is_told_to_hold = self.taken_from and self.goal[JAW] <= self.width
            self.right_places = [self.taken_from] if is_told_to_hold else [self.thing] + [self.taken_from] * bool(self.taken_from)


class SaggingArmWithThing(ThingInReach, SaggingArm):
    thing_at = tuple(tick + down for tick, down in zip(PLACE_A, SaggingArm.hangs_down))


@contextlib.contextmanager
def on_pretend_servos(bus_kind):
    with (
        unittest.mock.patch.multiple(test_play_on_arm, FakeBus=bus_kind, check_datagrams=lambda bus: None),
        contextlib.redirect_stdout(io.StringIO()),
    ):
        yield


def play(moves, seconds_per_move=SECONDS_PER_MOVE, bus_kind=ThingInReach, start=REST, **more):
    samples = []
    for before, after in zip([REST, *moves], moves):
        for k in range(int(seconds_per_move * 120)):
            share = (1 - math.cos(math.pi * k / (seconds_per_move * 120))) / 2
            samples.append((len(samples) / 120, test_play_on_arm.angles([a + (b - a) * share for a, b in zip(before, after)])))
    with on_pretend_servos(bus_kind):
        return test_play_on_arm.run("play", start, samples, from_anywhere=start != REST, **more)[0]


def slide(moves, seconds_per_move=SECONDS_PER_MOVE, bus_kind=ThingInReach, quit_at=None, start=REST, **more):
    steps = [(k * seconds_per_move, move) for k, move in enumerate(moves)]
    quit_at = quit_at or len(moves) * seconds_per_move
    with on_pretend_servos(bus_kind):
        bus, *_, bus.output = test_drive_arm.run("slide", start, steps, quit_at, **more)
    return bus


def check_the_thing_stays(bus, what, also_off=0):
    hangs_down = max(getattr(bus, "hangs_down", [0]))
    assert test_play_on_arm.off_rest(bus) <= hangs_down + play_on_arm.SETTLE_TICKS, f"{what}: not back at rest"
    assert not bus.taken_from, f"{what}: the arm came home with the thing"
    apart = min(play_on_arm.farthest(bus.thing, place) for place in bus.right_places) / TICKS_PER_DEGREE
    assert apart <= 5 + also_off, f"{what}: the thing is {apart:.0f} degrees of arm from where it has to be"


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


@contextlib.contextmanager
def reading_the_model_once():
    with (
        unittest.mock.patch.object(check_fk, "joint_map", functools.cache(check_fk.joint_map)),
        unittest.mock.patch.object(check_fk.ET, "parse", functools.cache(ET.parse)),
    ):
        yield


def points_of_the_arm():
    points = {}
    for link in ET.parse(check_fk.URDF).getroot().findall("link"):
        for shape in link.findall("collision"):
            origin = shape.find("origin")
            turn = check_fk.Rotation.from_euler("xyz", check_fk.numbers(origin, "rpy", "0 0 0")).as_matrix()
            data = (check_fk.URDF.parent / shape.find("geometry/mesh").get("filename")).read_bytes()
            corners = np.frombuffer(data[84:], dtype=[("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("rest", "<u2")])["corners"]
            corners = np.unique(corners.reshape(-1, 3), axis=0).astype(float) @ turn.T + check_fk.numbers(origin, "xyz", "0 0 0")
            points.setdefault(link.get("name"), []).append(corners)
    spread = np.random.default_rng(1).normal(size=(150, 3))
    outermost = {link: np.vstack(parts) for link, parts in points.items() if link not in ("base_link", "shoulder_link")}
    return {link: corners[np.unique((corners @ spread.T).argmax(0))] for link, corners in outermost.items()}


def height_over_table(points, ticks):
    *arm, jaw = play_on_arm.to_angles(ticks, CAL)
    links = check_fk.link_poses([*map(math.degrees, arm), jaw])
    return min((corners @ links[link][2, :3]).min() + links[link][2, 3] for link, corners in points.items()) + BASE_OVER_TABLE_METRES


@reading_the_model_once()
def know_the_shape_of_the_gripper():
    points = {link: corners for link, corners in points_of_the_arm().items() if link in ("gripper_link", "moving_jaw_so101_v1_link")}
    pick = random.Random(4)
    off = []
    for _ in range(600):
        pose = [2059, *(pick.randint(900, 3100) for _ in range(3)), pick.randint(150, 3900), pick.randint(2221, 3410)]
        off.append(play_on_arm.heights_of(pose, CAL, joint_zeros.zeros_now())[2] - height_over_table(points, pose))
    assert max(map(abs, off)) < 0.005, f"the lowest point of the gripper is off by {max(map(abs, off)) * 1000:.0f} mm"
    print("It knows within 5 mm how low the gripper reaches, however it is turned and opened.")


@reading_the_model_once()
def have_room_to_open_close_to_the_table():
    points, zeros = points_of_the_arm(), joint_zeros.zeros_now()
    pick = random.Random(5)
    needs_the_wrist_too = [[2059, 2239, 2469, 3108, 1583, 2416], [2059, 2317, 2409, 3072, 2245, 2289]]
    tried = 0
    while tried < 15:
        pose = needs_the_wrist_too.pop() if needs_the_wrist_too else [2059, pick.randint(900, 2900), pick.randint(900, 3000), pick.randint(900, 3200), pick.randint(150, 3900), pick.randint(2221, 2900)]
        before = height_over_table(points, pose)
        opened = play_on_arm.with_jaw(pose, pose[JAW] + 60)
        if not 0 < before < 0.02 or not play_on_arm.too_low(opened, pose, CAL, zeros):
            continue
        tried += 1
        lifted = play_on_arm.lifted(opened, pose, CAL, zeros)
        turned = play_on_arm.farthest(lifted, opened) / TICKS_PER_DEGREE
        assert lifted[JAW] == opened[JAW] and 0 < turned <= 7, f"{pose}: {turned:.1f} degrees of turn to make room"
        assert height_over_table(points, lifted) > before - 0.001, f"{pose}: opening brings the gripper closer to the table"
    print("Where there is no room to open, a small turn of the arm makes some.")


class AnythingGoesWrong(ThingInReach):
    wrong_readings = ()
    pushed_at = math.inf

    def _advance(self):
        super()._advance()
        is_at_it = play_on_arm.farthest(self.position[:JAW], self.thing) <= REACH_TICKS
        if is_at_it and not self.taken_from and not self.came_open:
            self.pushed_at = min(self.pushed_at, self.clock.t)

    def sync_read(self, name, normalize=True, num_retry=0, motors=None):
        reading = super().sync_read(name, normalize, num_retry, motors)
        if name == "Present_Position" and not motors:
            for at, joint, ticks_off in self.wrong_readings:
                if at <= self.clock.t < at + 1 / play_on_arm.CONTROL_HZ:
                    reading[joint] += ticks_off
        return reading


def random_moves(pick, points):
    is_close_to_the_table = pick.random() < 0.5

    def place():
        while True:
            pose = [pick.randint(1400, 2700), pick.randint(900, 2900), pick.randint(900, 3000), pick.randint(900, 3000), pick.randint(1200, 3800)]
            height = height_over_table(points, [*pose, 2600])
            if play_on_arm.farthest(pose, REST[:JAW]) > 290 and (0.004 < height < 0.05 if is_close_to_the_table else height > 0.05):
                return pose

    def above(pose):
        return [pose[0], max(880, pose[1] - pick.randint(0, 400)), *pose[2:]]

    width = pick.randint(2260, 3330)
    wider = [min(3425, width + pick.choice([14, 20, 30, 60, 120, 300, 600])) for _ in range(4)]
    shut = max(2221, width - pick.choice([20, 60, 60, 100, 150, 279]))
    taken, put = place(), place()
    moves = [[*pick.choice([place(), above(taken)]), wider[0]], [*above(taken), wider[1]], [*taken, wider[1]], [*taken, shut]][pick.randint(0, 1) :]
    carried = [[*above(taken), shut], [*above(put), shut], [*put, shut], [*put, wider[2]], [*above(put), pick.choice([wider[2], wider[3], 2221, shut])]]
    return taken, width, moves + carried[: pick.randint(0, 5)]


@reading_the_model_once()
def try_everything_at_once():
    points = points_of_the_arm()
    tried = 0
    for seed in range(90):
        pick = random.Random(seed)
        taken, width, moves = random_moves(pick, points)
        seconds = pick.choice([2.0, 3.0])
        end = len(moves) * seconds

        def any_time():
            return pick.choice([pick.uniform(1, end + 6), pick.randint(1, len(moves)) * seconds + pick.uniform(-0.4, 0.9)])

        stopped_at, silent_from = any_time(), any_time()
        trouble = pick.choice([{}, {"ctrl_c_at": [stopped_at]}])
        trouble |= pick.choice([{}, {"silent": (silent_from, silent_from + pick.choice([0.1, 0.35]))}])
        wrong_readings = [(any_time(), pick.choice(play_on_arm.JOINTS), pick.choice([-30, -8, 8, 30])) for _ in range(pick.choice([0, 0, 1, 3]))]
        arm = type("Arm", (AnythingGoesWrong,), {"thing_at": tuple(taken), "width": width, "wrong_readings": wrong_readings})
        way = pick.choice([play, slide])
        bus = way(moves, seconds, bus_kind=arm, **trouble)
        turned_home = bus.turned_home_at
        way_there = [pose for at, pose in bus.readings if at <= turned_home]
        home = [pose for at, pose in bus.readings if at > turned_home]
        lowest_before = min(height_over_table(points, pose) for pose in way_there[::-12])
        if bus.pushed_at <= turned_home or lowest_before < 0 or not home:
            continue
        what = f"{seed}: {way.__name__} {moves}, a thing {width} wide, {trouble}, {wrong_readings}"
        lowest = min(height_over_table(points, pose) for pose in home[::12])
        assert lowest > -0.0015, f"{what}: {-lowest * 1000:.0f} mm into the table"
        check_the_thing_stays(bus, what, also_off=3)
        assert bus.pushed_at == math.inf, f"{what}: the shut gripper bumps into the thing on the way home"
        tried += 1
    assert tried > 45, f"only {tried} of the random moves could be judged"
    print(f"{tried} random moves with things of any width, close to the table, with wrong readings, silences and stops: all well.")


def moves_just_over_the_table(pick, points):
    def just_over_the_table():
        while True:
            arm = [pick.randint(1900, 2200), pick.randint(900, 2900), pick.randint(900, 3000), pick.randint(900, 3113), pick.randint(150, 3950)]
            jaw = pick.choice([2221, pick.randint(2235, 2600), pick.randint(2235, 3410)])
            if play_on_arm.farthest(arm, REST[:JAW]) > 290 and 0.0005 < height_over_table(points, [*arm, jaw]) < 0.012:
                return arm, jaw

    arm, jaw = just_over_the_table()
    width = min(3385, jaw - pick.choice([2, 6, 14, 14, 40]))
    shut = max(2221, width - pick.choice([20, 60]))
    if pick.random() < 0.3:
        back = [2079, pick.randint(880, 1100), pick.randint(2700, 3000), pick.randint(2000, 2950), pick.randint(150, 3900)]
        return None, None, [[*arm, pick.choice([2221, jaw])], *[[*back, pick.choice([2800, 3150, 3410])]] * 2], 11
    moves = [[*REST[:JAW], pick.choice([jaw, 3410, 2900])], [*arm, jaw], [*arm, shut]]
    if pick.random() < 0.4:
        there, opened = just_over_the_table()
        moves += [[*there, shut], [*there, opened]]
    return arm, width, moves, pick.choice([None, pick.uniform(8.1, 10)])


@reading_the_model_once()
def open_only_where_there_is_room():
    points = points_of_the_arm()
    away = [2079, 948, 2952, 2709, 604]
    farther_away = [2079, 956, 2986, 2899, 162]
    at_rest = REST[:JAW]
    on_the_way_back = [
        ([2059, 2679, 2130, 1159, 3862, 2221], [*away, 3150]),
        ([2059, 2694, 1795, 1852, 184, 2221], [*away, 3410]),
        ([2133, 2547, 2142, 1586, 3822, 2221], [*farther_away, 3410]),
        ([2059, 2316, 2282, 1903, 3933, 2221], [*farther_away, 3410]),
    ]
    around_a_thing = [
        ([2059, 2704, 2130, 1158, 3862], THING_WIDTH, 2502, 2502, SHUT_ON_IT, None),
        ([2059, 2381, 2176, 3113, 1867], 2219, 2233, 2233, 2159, None),
        ([2059, 2155, 2511, 1803, 4028], 2300, 3410, 2314, 2240, None),
        ([2059, 1929, 2634, 3113, 1929], 2475, 2489, 2489, 2415, None),
        ([2059, 2280, 2176, 3113, 1700], 2300, 2314, 2314, 2240, 9.29),
    ]
    tries = [(None, None, [low, back, back], 11) for low, back in on_the_way_back]
    tries += [(arm, width, [[*at_rest, first], [*arm, jaw], [*arm, shut]], at) for arm, width, first, jaw, shut, at in around_a_thing]
    shut_on_the_way = [[2197, 2126, 2550, 2959, 2520, 2221]] * 2 + [[1915, 1500, 2931, 3075, 2546, 2221], [1915, 1500, 2931, 3075, 2546, 2494]]
    tries.append((None, None, [[*at_rest, 2221], *shut_on_the_way], None))
    hardly_above = [2059, 2505, 2544, 904, 362]
    tries.append((None, None, [[*at_rest, 3148], [*hardly_above, 3148], [*hardly_above, 3147]], None))
    tries += [moves_just_over_the_table(random.Random(seed), points) for seed in range(70)]
    judged = 0
    for arm, width, moves, stopped_at in tries:
        thing = {"thing_at": tuple(arm or NOWHERE_NEAR), "width": width or THING_WIDTH}
        for way in (play, slide):
            bus = way(moves, 4.0, bus_kind=type("Arm", (AnythingGoesWrong,), thing), ctrl_c_at=[stopped_at] if stopped_at else [])
            what = f"{way.__name__} {moves}, a thing {width} wide, stopped at {stopped_at}"
            there = min(height_over_table(points, pose) for at, pose in bus.readings[::12] if at <= bus.turned_home_at)
            if there < 0 or bus.pushed_at <= bus.turned_home_at:
                continue
            home = min(height_over_table(points, pose) for at, pose in bus.readings[::6] if at > bus.turned_home_at)
            assert home > -0.001, f"{what}: {-home * 1000:.1f} mm into the table"
            check_the_thing_stays(bus, what, also_off=3)
            for k, joint in enumerate(play_on_arm.JOINTS[:JAW]):
                known = [REST[k], *(pose[k] for pose in moves)]
                lowest, highest = CAL[joint]["range_min"] + joint_zeros.MARGIN_TICKS, CAL[joint]["range_max"] - joint_zeros.MARGIN_TICKS
                assert min(lowest, *known) - 1 <= min(pose[k] for pose in bus.sent), f"{what}: {joint} gets too close to its end"
                assert max(highest, *known) + 1 >= max(pose[k] for pose in bus.sent), f"{what}: {joint} gets too close to its end"
            judged += 1
    assert judged > 60, f"only {judged} of the tries could be judged"
    print(f"In {judged} tries just over the table the gripper opens only as far as there is room.")


def try_loosening_and_tightening():
    places = {"A": PLACE_A, "above B": ABOVE_B, "B": PLACE_B, "beside rest": BESIDE_THE_REST_PLACE}
    known = [("above B", 2510), ("A", 2510), ("A", SHUT_ON_IT), ("above B", SHUT_ON_IT)]
    orders = [
        (way, moves, stopped_at)
        for way in (play, slide)
        for moves, stopped_at in (
            ([*known, ("above B", 2505), ("above B", SHUT_ON_IT)], None),
            ([("A", 2501), ("A", 2490), ("above B", 2490), ("above B", SHUT_ON_IT)], None),
            ([*known, ("beside rest", SHUT_ON_IT)], None),
            ([("A", 2501), ("A", 2490), ("above B", 2490)], None),
            ([("A", 2501), ("A", 2495), ("above B", 2495), ("above B", SHUT_ON_IT)], None),
            ([("A", 2505), ("above B", SHUT_ON_IT)], None),
            ([("above B", 2510), ("A", 2510), ("A", SHUT_ON_IT)], 6.04),
            ([("above B", 2503), ("A", 2503), ("A", SHUT_ON_IT)], 6.025),
            ([("above B", 2501), ("A", 2501), ("A", SHUT_ON_IT)], 6.4),
        )
    ]
    for seed in range(300):
        pick = random.Random(seed)
        place, jaw, moves = pick.choice(["A", "above B"]), pick.choice([3000, 2530, 2514, 2510, 2505]), []
        for _ in range(pick.randint(2, 7)):
            if pick.random() < 0.5:
                place = pick.choice(["A", "A", "above B", "B"])
            else:
                jaw = pick.choice([3000, 2530, 2514, 2510, 2505, 2501, 2490, 2482, SHUT_ON_IT, SHUT_ON_IT, 2300])
            moves.append((place, jaw))
        stopped_at = pick.choice([None, pick.randint(1, len(moves)) * SECONDS_PER_MOVE + pick.uniform(-0.3, 0.9)])
        orders.append((pick.choice([play, slide]), moves, stopped_at))
    judged = held = 0
    for way, moves, stopped_at in orders:
        poses = [[*places[place], jaw] for place, jaw in moves]
        bus = way(poses, bus_kind=AnythingGoesWrong, ctrl_c_at=[stopped_at] if stopped_at else [])
        if not bus.right_places or bus.pushed_at <= bus.turned_home_at:
            continue
        check_the_thing_stays(bus, f"{way.__name__} {moves}, stopped at {stopped_at}")
        judged += 1
        held += "still holds" in bus.output
    assert judged > 180 and held > 40, f"only {judged} of the orders could be judged, and only {held} held the thing at the end"
    print(f"{judged} orders of moving, loosening, tightening and stopping: the thing always stays where it has to be.")


def come_home_with_a_wall_beside_the_gripper():
    opened_wide = [[*ABOVE_B, 2221], [*PLACE_A, 3410]]
    tries = [(slide, [[*ABOVE_B, 2221], [*PLACE_A, 3000]], 2450, None), (play, opened_wide, 2450, None), (play, [[*ABOVE_B, 3410]], 2582, None)]
    for seed in range(60):
        pick = random.Random(seed)
        place, jaw, moves = ABOVE_B, 2221, []
        for _ in range(pick.randint(1, 5)):
            if pick.random() < 0.5:
                place = pick.choice([PLACE_A, ABOVE_B, PLACE_B])
            else:
                jaw = pick.choice([2221, 2440, 3000, 3410])
            moves.append([*place, jaw])
        stopped_at = pick.choice([None, pick.uniform(1, len(moves) * SECONDS_PER_MOVE)])
        tries.append((pick.choice([play, slide]), moves, pick.randint(2240, 3300), stopped_at))
    was_in_the_way = 0
    for way, moves, wall, stopped_at in tries:
        bus = way(moves, bus_kind=test_play_on_arm.FakeBus, wall=(JAW, wall), ctrl_c_at=[stopped_at] if stopped_at else [])
        off = test_play_on_arm.off_rest(bus)
        assert off <= play_on_arm.SETTLE_TICKS, f"{way.__name__} {moves}, the gripper can't open beyond {wall}, stopped at {stopped_at}: {off} ticks off rest"
        was_in_the_way += max(pose[JAW] for pose in bus.sent) > wall + 70
    assert was_in_the_way > 15, f"the wall was in the way only {was_in_the_way} times"
    print(f"With a wall beside the gripper it still comes home, {was_in_the_way} times after it ran into it.")


def blocked_between(begins_at, ends_at):
    class Blocked(test_play_on_arm.FakeBus):
        on_the_way_home_from = None

        def _has_wall(self, joint):
            return begins_at <= self.clock.t < ends_at and super()._has_wall(joint)

        def _advance(self):
            super()._advance()
            if self.on_the_way_home_from is None and any(said in sys.stdout.getvalue() for said in ("Going back to rest...", "Putting it back")):
                self.on_the_way_home_from = len(self.sent)

    return Blocked


def come_home_when_the_gripper_is_blocked_for_a_while():
    folded_rest = play_on_arm.rest_pose(CAL)
    unfolded = [2079, 1500, 3034, 2857, 3030, 2045]
    tries = [(way, unfolded, [REST], 15.0, 2100, 0, math.inf, stop) for way in (play, slide) for stop in (None, 5.0)]
    tries += [(way, REST, [[*ABOVE_B, OPEN]], 3.0, 2450, 0, freed, stop) for way, freed in ((play, 3.0), (slide, 5.0)) for stop in (None, 2.5)]
    tries.append((play, REST, [[*ABOVE_B, 2443], [*ABOVE_B, 2221], [*ABOVE_B, 3410]], 2.0, 2252, 10.74, 21.98, None))
    for seed in range(120):
        pick = random.Random(seed)
        place, jaw, moves = ABOVE_B, 2221, []
        for _ in range(pick.randint(1, 4)):
            if pick.random() < 0.5:
                place = pick.choice([PLACE_A, ABOVE_B, PLACE_B, BESIDE_THE_REST_PLACE])
            else:
                jaw = pick.choice([2221, 2440, 3000, 3410])
            moves.append([*place, jaw])
        start = pick.choice([REST, unfolded, [2046, 1500, 2500, 2800, 2010, 2045]])
        begins_at = pick.choice([0, pick.uniform(0, 2.0 * len(moves) + 8)])
        stopped_at = pick.choice([None, pick.uniform(1, 2.0 * len(moves) + 8)])
        narrowest = 2240 if start == REST else 2060
        ends_at = pick.choice([math.inf, begins_at + pick.uniform(0.5, 12)])
        tries.append((pick.choice([play, slide]), start, moves, 2.0, pick.randint(narrowest, 3300), begins_at, ends_at, stopped_at))
    was_stuck = 0
    for way, start, moves, seconds, wall, begins_at, ends_at, stopped_at in tries:
        stops = [stopped_at] if stopped_at else []
        bus = way(moves, seconds, bus_kind=blocked_between(begins_at, ends_at), start=start, wall=(JAW, wall), ctrl_c_at=stops)
        what = f"{way.__name__} {moves} from {start}, the gripper can't open beyond {wall} from {begins_at:.1f} to {ends_at:.1f} s, stopped at {stopped_at}"
        off = min(play_on_arm.farthest(bus.position[:JAW], place[:JAW]) for place in (REST, folded_rest, start))
        assert off <= play_on_arm.SETTLE_TICKS, f"{what}: lets go of the arm {off:.0f} ticks from rest"
        told = [pose[JAW] for pose in bus.sent[bus.on_the_way_home_from or len(bus.sent) :]]
        jump = max((after - before for before, after in zip(told, told[1:])), default=0)
        assert jump <= play_on_arm.WAITING_LAG_TICKS, f"{what}: the gripper is told to open {jump} ticks at once"
        was_stuck += "Slow" in bus.output or "Could not" in bus.output or "Stopped" in bus.output
    assert was_stuck > 20, f"the gripper was stuck only {was_stuck} times"
    print(f"Blocked for a while, the gripper never jumps open, and the arm is never let go halfway, {was_stuck} times after it was stuck.")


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


def check_backing_off(zeros):
    pick = random.Random(7)
    whole = 0
    for _ in range(60):
        ends = (1200, 2900), (1100, 2300), (1400, 2800), (1500, 2900), (1100, 3000)
        pose = [*(pick.randint(*joint) for joint in ends), OPEN]
        began = gripper_at(pose)
        away, up = began[:3, 2], np.array([0, 0, 1])
        path = play_on_arm.backed_off(pose, CAL, joint_zeros.zeros_now())
        moves = [gripper_at(ticks)[:3, 3] - began[:3, 3] for ticks in [*path[::4], *path[-1:]]] or [np.zeros(3)]
        straight_back = next((k for k, moved in enumerate(moves) if np.linalg.norm(moved - moved @ away * away) > 0.002), len(moves))
        corner = moves[max(straight_back - 1, 0)]
        backwards = [moved @ away for moved in moves[:straight_back]]
        rises = [(moved - corner) @ up for moved in moves[straight_back:]]
        beside = [np.linalg.norm(moved - corner - rise * up) for moved, rise in zip(moves[straight_back:], rises)]
        what = f"{zeros}, {pose}"
        assert all(np.diff([0, *backwards]) > -0.002) and max(backwards, default=0) < 0.124, f"{what}: backs off {backwards}"
        assert all(np.diff([0, *rises]) > -0.001) and max(rises, default=0) < 0.054, f"{what}: rises {rises}"
        assert max(beside, default=0) < 0.004, f"{what}: {max(beside) * 1000:.0f} mm beside its way up"
        backed_all_the_way = abs(corner @ away - 0.07) < 0.004
        assert not backed_all_the_way or moves[-1] @ away > 0.04, f"{what}: comes back to the thing"
        whole += backed_all_the_way and abs(max(rises, default=0) - 0.05) < 0.004
    assert whole > 15, f"only {whole} poses could back off all the way"
    print(f"{zeros}: {whole} of 60 random poses back off 7 cm from where the fingers point and then rise 5 cm, the others part of it.")


def back_off_along_the_fingers():
    check_backing_off("the zeros in use")
    others = {"shoulder_lift": -8.5, "elbow_flex": 1, "wrist_flex": 6}
    with tempfile.TemporaryDirectory() as folder:
        joint_map = pathlib.Path(folder) / "joint_map.txt"
        joint_map.write_text("".join(f"{joint} {scale} {others.get(joint, zero)}\n" for joint, (scale, zero) in check_fk.joint_map().items()))
        with (
            unittest.mock.patch.object(check_fk, "JOINT_MAP", joint_map),
            unittest.mock.patch.object(joint_zeros, "JOINT_MAP", joint_map),
        ):
            check_backing_off("other zeros")


@reading_the_model_once()
def keep_clear_of_the_table():
    points = points_of_the_arm()
    pick = random.Random(13)
    fingers_up, elbow_below = [2080, 2900, 1650, 1100, 2000], [2080, 2500, 900, 2050, 2000]
    poses = [fingers_up, elbow_below]
    while len(poses) < 30:
        pose = [REST[0], pick.randint(900, 2900), pick.randint(900, 3000), pick.randint(900, 3000), pick.choice([2030, 3030, pick.randint(1200, 3000)])]
        if 0.01 < height_over_table(points, [*pose, OPEN]) < 0.10:
            poses.append(pose)
    moves = [[[*pose, OPEN], [*pose, 2400], [*pose, OPEN]] for pose in poses]
    opens_into_the_table = [2059, 2679, 2130, 1159, 3862]
    moves.append([[*REST[:JAW], 3150], [*opens_into_the_table, 2525], [*opens_into_the_table, SHUT_ON_IT]])
    sinks_on_the_way = [2124, 1724, 2822, 2884, 2541, 2973]
    sinking = [[2079, 1000, 2400, 2350, 3030, 2221], sinks_on_the_way, sinks_on_the_way]
    came_back = 0
    for move, stopped_at in [*((move, None) for move in moves), (sinking, 8)]:
        holds_it = play_on_arm.farthest(move[0], move[-1]) and move[-1][JAW] == SHUT_ON_IT
        arm = type("Arm", (ThingInReach,), {"thing_at": tuple(move[-1][:JAW])}) if holds_it else test_play_on_arm.FakeBus
        bus = play(move, bus_kind=arm, ctrl_c_at=[stopped_at] if stopped_at else [])
        began = round((stopped_at or len(move) * SECONDS_PER_MOVE) * play_on_arm.CONTROL_HZ)
        way_there, home = bus.sent[:began:12], bus.sent[began:]
        lowest_before = min(height_over_table(points, ticks) for ticks in way_there)
        arms = [home[k] for k in range(0, len(home), 12)]
        height = min(height_over_table(points, ticks) for ticks in arms)
        assert height > min(0, lowest_before) - 0.001, f"{move}: the arm goes {-height * 1000:.0f} mm into the table on the way home"
        came_back += "the way it came" not in bus.output
        if move[0][:JAW] == elbow_below:
            tips = [gripper_at(ticks) @ [0, 0, -0.1, 1] for ticks in arms[: play_on_arm.CONTROL_HZ // 12]]
            swung = max(np.linalg.norm(tip - tips[0]) for tip in tips)
            assert swung < 0.09, f"{move}: the elbow flips over and swings the fingers {swung * 1000:.0f} mm away"
    assert came_back > len(moves) * 0.8, f"only {came_back} of {len(moves)} went home without going back the way they came"
    print(f"From {len(moves)} poses close to the table no part of the arm goes into it on the way home.")


def really_back_off_first():
    bus = play([[*PLACE_A, OPEN], [*PLACE_A, SHUT_ON_IT], [*ABOVE_B, SHUT_ON_IT], [*PLACE_B, SHUT_ON_IT], [*PLACE_B, OPEN]])
    began = gripper_at([*PLACE_B, OPEN])
    home = bus.sent[round(5 * SECONDS_PER_MOVE * play_on_arm.CONTROL_HZ) :]
    backs = []
    for ticks in home[::6]:
        moved = gripper_at(ticks)[:3, 3] - began[:3, 3]
        back = moved @ began[:3, 2]
        beside = np.linalg.norm(moved - back * began[:3, 2])
        if beside > 0.01:
            break
        backs.append(back)
    assert max(backs) > 0.06, f"only backed off {max(backs) * 1000:.0f} mm before it went elsewhere"
    closing = next(ticks for ticks in home if ticks[JAW] < OPEN - play_on_arm.SETTLE_TICKS)
    away = np.linalg.norm(gripper_at(closing)[:3, 3] - began[:3, 3])
    assert away > 0.11, f"the gripper closes only {away * 1000:.0f} mm away from what it let go of"
    print("The goals it sends really go straight back from B first, and the gripper closes far from there.")


CARRIED_UP = [[*PLACE_A, OPEN], [*PLACE_A, SHUT_ON_IT], [*ABOVE_B, SHUT_ON_IT]]
PUT_DOWN = [*CARRIED_UP, [*PLACE_B, SHUT_ON_IT], [*PLACE_B, OPEN]]


def put_back_when_stopped_while_opening():
    began_to_open = ((play, 9.60), (slide, 9.09), (play, 9.67), (slide, 9.11))
    hardly_wider_than_the_thing = ((play, 9.74), (slide, 9.14))
    silences = [(way, {"silent": (at, at + 0.35)}) for way, at in began_to_open]
    for way, trouble in [*silences, *((way, {"ctrl_c_at": [at]}) for way, at in began_to_open + hardly_wider_than_the_thing)]:
        bus = way([*CARRIED_UP, [*ABOVE_B, OPEN]], **trouble)
        check_the_thing_stays(bus, f"{way.__name__}, stopped while opening")
        assert play_on_arm.farthest(bus.thing, PLACE_A) <= REACH_TICKS, f"{way.__name__}: dropped the thing in the air"
    print("Stopped while the gripper only begins to open, it still puts the thing back instead of dropping it.")


def notice_a_gripper_that_hardly_opened():
    for opening, shut in ((2530, 2490), (2525, 2488)):
        bus = slide([[*PLACE_A, 2505], [*PLACE_A, opening], [*PLACE_A, shut], [*ABOVE_B, shut], [*PLACE_B, shut], [*PLACE_B, OPEN]])
        check_the_thing_stays(bus, f"opened only to {opening}")
        assert play_on_arm.farthest(bus.thing, PLACE_B) <= REACH_TICKS, "it did not stay at B"
    print("A gripper that only opened 2 or 3 degrees wider than the thing counts as well.")


def let_go_only_where_it_was_taken():
    lift = 1
    bus = play(CARRIED_UP, wall=(lift, 1450), wall_from=9.1, wall_until_it_says="Resting the motors")
    check_the_thing_stays(bus, "held up for a while on the way back to A")
    for height in (1450, 1582):
        bus = play(CARRIED_UP, wall=(lift, height), wall_from=9.1)
        assert "Could not put it back" in bus.output and "Back at rest." in bus.output and not bus.taken_from
    print("It opens only once it is back at A. If it can't get there, it says so and lets go where it is.")


class CutOffOnTheWayHome(ThingInReach):
    def sync_read(self, name, normalize=True, num_retry=0):
        if name == "Present_Position" and not self.silent and "Going back to rest..." in sys.stdout.getvalue():
            self.silent = self.clock.t, self.clock.t + 0.1
        return super().sync_read(name, normalize, num_retry)


def open_wide_enough_to_let_go():
    for way in (play, slide):
        bus = way([[*BESIDE_REST, 2510], [*PLACE_A, 2510], [*PLACE_A, SHUT_ON_IT], [*ABOVE_B, SHUT_ON_IT]])
        check_the_thing_stays(bus, f"{way.__name__}, taken with a gripper that was hardly wider")
        assert play_on_arm.farthest(bus.thing, PLACE_A) <= REACH_TICKS and not bus.taken_from
    print("It lets go at A even if the gripper was hardly wider than the thing when it took it.")


def put_back_where_it_was_taken_not_where_the_jaw_began_to_shut():
    for way, width_there in itertools.product((play, slide), (2550, 2505)):
        bus = way([[*ABOVE_B, OPEN], [*ABOVE_B, width_there], [*PLACE_A, width_there], [*PLACE_A, SHUT_ON_IT], [*ABOVE_B, SHUT_ON_IT]])
        check_the_thing_stays(bus, f"{way.__name__}, the gripper half shut on the way to the thing")
        assert play_on_arm.farthest(bus.thing, PLACE_A) <= REACH_TICKS, f"{way.__name__}: let go far from where it was taken"
    print("It goes back to where the gripper took hold, not to where it began to shut.")


def leave_what_came_free_during_an_outage():
    for way, silent in ((play, (12.76, 13.11)), (slide, (12.14, 12.49))):
        bus = way(PUT_DOWN, silent=silent)
        check_the_thing_stays(bus, f"{way.__name__}, silent while the gripper opens")
        assert play_on_arm.farthest(bus.thing, PLACE_B) <= REACH_TICKS, f"{way.__name__}: took the thing along again"
    print("What came free while the servos were silent stays where it is.")


def believe_no_single_reading():
    for off in (-14, 14):
        arm = type("Arm", (AnythingGoesWrong,), {"wrong_readings": [(6.517, "gripper", off)]})
        for way in (play, slide):
            bus = way(CARRIED_UP, bus_kind=arm)
            check_the_thing_stays(bus, f"{way.__name__}, one reading of the gripper {off} ticks off")
            assert play_on_arm.farthest(bus.thing, PLACE_A) <= REACH_TICKS, f"{way.__name__}: dropped the thing in the air"
        for way, at in ((play, 9.67), (slide, 9.13)):
            bus = way([*CARRIED_UP, [*ABOVE_B, OPEN]], bus_kind=arm, ctrl_c_at=[at])
            check_the_thing_stays(bus, f"{way.__name__}, a reading {off} ticks off, then stopped while opening")
            assert play_on_arm.farthest(bus.thing, PLACE_A) <= REACH_TICKS, f"{way.__name__}: dropped the thing in the air"
        arm = type("Arm", (AnythingGoesWrong,), {"wrong_readings": [(11.5, "gripper", off)]})
        for way in (play, slide):
            bus = way([*CARRIED_UP, [*ABOVE_B, 2505], [*ABOVE_B, SHUT_ON_IT]], bus_kind=arm)
            check_the_thing_stays(bus, f"{way.__name__}, a reading {off} ticks off while it holds loosely")
    low = [2059, 2155, 2511, 1803, 4028]
    for fiftieths, off in itertools.product(range(20), (-30, 30)):
        at = 20.1 + fiftieths / 50
        arm = type("Arm", (AnythingGoesWrong,), {"thing_at": tuple(low), "width": 2300, "wrong_readings": [(at, "gripper", off)]})
        bus = play([[*REST[:JAW], 2314], [*low, 2314], [*low, 2240], [*ABOVE_B, 2240]], 4.0, bus_kind=arm)
        check_the_thing_stays(bus, f"a reading {off} ticks off at {at:.2f} s, as it lets go")
    print("One wrong reading of the gripper doesn't make it drop the thing, or take it again.")


def open_again_after_a_blocked_first_fold():
    class BlockedAtFirst(AnythingGoesWrong):
        def _has_wall(self, joint):
            return self.clock.t < 8.5 and super()._has_wall(joint)

    unfolded, over_a = [2046, 1500, 2500, 2800, 2010, 2045], [*PLACE_A, OPEN]
    steps = [(0, [*ABOVE_B, OPEN]), (15, over_a)]
    with on_pretend_servos(BlockedAtFirst):
        bus, *_ = test_drive_arm.run("slide", unfolded, steps, 19, wall=(JAW, 2100))
    widest = max(pose[JAW] for at, pose in bus.readings if at > 9)
    assert abs(widest - OPEN) <= play_on_arm.SETTLE_TICKS, f"the gripper opens only to {widest} instead of {OPEN}"
    assert bus.pushed_at == math.inf, "the gripper stayed shut and pushed the thing"
    print("A gripper that was blocked in the first fold opens again as far as the sliders ask.")


def stay_at_rest_with_an_empty_gripper():
    for way, shut in itertools.product((play, slide), (2100, 2221, SHUT_ON_IT)):
        moves = [[*PLACE_A, OPEN], [*PLACE_A, shut], [*REST[:JAW], shut]]
        bus = way(moves, bus_kind=test_play_on_arm.FakeBus)
        arrived = next(at for at, pose in bus.readings if at > 8 and play_on_arm.farthest(pose[:JAW], REST[:JAW]) < 20)
        strayed = max(play_on_arm.farthest(pose[:JAW], REST[:JAW]) for at, pose in bus.readings if at > arrived)
        assert strayed <= 20, f"{way.__name__}, shut to {shut}: the arm leaves rest again by {strayed} ticks"
        assert test_play_on_arm.off_rest(bus) <= play_on_arm.SETTLE_TICKS
    print("An empty gripper that comes back to rest stays there.")


def let_go_when_stopped_as_it_begins_to_shut():
    was_held = 0
    for way, tenths in itertools.product((play, slide), range(0, 14)):
        at = 2 * SECONDS_PER_MOVE + tenths / 10
        bus = way([[*ABOVE_B, 2510], [*PLACE_A, 2510], [*PLACE_A, SHUT_ON_IT]], ctrl_c_at=[at])
        check_the_thing_stays(bus, f"{way.__name__}, stopped at {at:.2f} s as it begins to shut")
        was_held += "still holds" in bus.output
    assert 0 < was_held < 28, "never stopped both before and after the gripper held the thing"
    print("Stopped at any moment while the gripper begins to shut, it comes home without the thing.")


def open_no_wider_than_the_gripper_can():
    for way in (play, slide):
        bus = way([[*PLACE_A, 3410], [*PLACE_A, 3380]], bus_kind=test_play_on_arm.FakeBus)
        assert "Back at rest." in bus.output
    print("It never opens wider than the gripper can.")


def put_back_a_thick_thing_it_squeezes_hard():
    for way in (play, slide):
        for moves, tight in ((CARRIED_UP[:2], 2221), (CARRIED_UP, 2221), (CARRIED_UP, 2350)):
            squeezing = [[*pose[:JAW], tight if pose[JAW] == SHUT_ON_IT else pose[JAW]] for pose in moves]
            bus = way(squeezing)
            check_the_thing_stays(bus, f"{way.__name__}, shut too tight, to {tight}")
            assert "Letting go of it here" not in bus.output
    print("A gripper that can't shut as far as it is told still puts the thing back and goes home.")


def keep_hold_while_the_motors_rest():
    held_up = {"wall": (1, 1450), "wall_from": 9.1, "wall_until_it_says": "Resting the motors"}
    for trouble in ({}, {"silent": (12.2, 12.3)}):
        bus = play(CARRIED_UP, **held_up, **trouble)
        check_the_thing_stays(bus, f"motors rest on the way back to A, {trouble}")
        carrying = itertools.takewhile(lambda pose: play_on_arm.farthest(pose[:JAW], PLACE_A) > REACH_TICKS, bus.sent[540:])
        loosest = max(pose[JAW] for pose in carrying)
        assert loosest < THING_WIDTH - play_on_arm.SETTLE_TICKS, f"the grip loosens to {loosest} while it still carries the thing"
    print("It keeps its grip while the motors rest, also when the servos fall silent meanwhile.")


def wait_for_a_joint_that_creeps():
    elbow = play_on_arm.JOINTS.index("elbow_flex")
    lower = [tick - 100 * (k == elbow) for k, tick in enumerate(REST)]
    with contextlib.redirect_stdout(io.StringIO()):
        bus, *_, output = test_drive_arm.run("slide", REST, [(1, lower)], 40, weak=(elbow, 0.15))
    assert "Back at rest." in output and "stopped" not in output, "gave up on an elbow that still moved"
    print("It waits for a joint as long as that still moves, however slowly.")


def survive_a_cut_at_the_very_start():
    for way in (play, slide):
        check_the_thing_stays(way(CARRIED_UP, bus_kind=CutOffOnTheWayHome), f"{way.__name__}, cut off as it turns home")
    print("Servos that don't answer as it turns home don't make it let go of the arm.")


class TremblingWrist(ThingInReach):
    def sync_read(self, name, normalize=True, num_retry=0):
        reading = super().sync_read(name, normalize, num_retry)
        if name == "Present_Position" and self.clock.t > 20:
            reading["wrist_roll"] += 2 * (-1) ** len(self.readings)
        return reading


def go_on_gently_and_stop_at_once():
    elbow_stuck = {"wall": (2, 2450), "wall_from": 15.1}
    bus = play(PUT_DOWN, **elbow_stuck, wall_until_it_says="Resting the motors")
    home = [(at, pose) for at, pose in bus.readings if at > 15.1]
    speeds = [play_on_arm.farthest(a, b) / TICKS_PER_DEGREE / (later - at) for (at, a), (later, b) in zip(home, home[1:]) if later - at > 0.01]
    assert max(speeds) <= play_on_arm.RETURN_DEGREES_PER_SECOND + 6, f"jerked at {max(speeds):.0f} degrees a second after resting the motors"
    for arm in (ThingInReach, TremblingWrist):
        bus = play(PUT_DOWN, **elbow_stuck, bus_kind=arm, ctrl_c_at=[21, 21.1])
        assert bus.clock.t < 21.3, f"{arm.__name__}: let go {bus.clock.t - 21.1:.1f} s after the second Ctrl-C"
        bus = play(PUT_DOWN, **elbow_stuck, bus_kind=arm)
        assert bus.clock.t < 60, f"{arm.__name__}: pushed against something that is stuck for {bus.clock.t:.0f} s"
    print("After a rest it goes on gently, gives up where it is stuck, and lets go at once after a second Ctrl-C.")


def main():
    leave_what_was_put_down()
    put_back_what_it_still_holds()
    come_back_the_way_it_went()
    back_off_along_the_fingers()
    know_the_shape_of_the_gripper()
    have_room_to_open_close_to_the_table()
    keep_clear_of_the_table()
    really_back_off_first()
    put_back_when_stopped_while_opening()
    notice_a_gripper_that_hardly_opened()
    let_go_only_where_it_was_taken()
    survive_a_cut_at_the_very_start()
    open_wide_enough_to_let_go()
    keep_hold_while_the_motors_rest()
    put_back_a_thick_thing_it_squeezes_hard()
    put_back_where_it_was_taken_not_where_the_jaw_began_to_shut()
    leave_what_came_free_during_an_outage()
    believe_no_single_reading()
    let_go_when_stopped_as_it_begins_to_shut()
    open_no_wider_than_the_gripper_can()
    wait_for_a_joint_that_creeps()
    go_on_gently_and_stop_at_once()
    try_random_moves_and_troubles()
    try_everything_at_once()
    open_only_where_there_is_room()
    try_loosening_and_tightening()
    come_home_with_a_wall_beside_the_gripper()
    come_home_when_the_gripper_is_blocked_for_a_while()
    stay_at_rest_with_an_empty_gripper()
    open_again_after_a_blocked_first_fold()
    try_every_short_order()
    print("\nAll checks of the way home passed.")


if __name__ == "__main__":
    main()
