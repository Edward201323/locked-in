#!/usr/bin/env python3

import contextlib
import itertools
import math
import pathlib
import re
import sys
import types

from menu_state import controls
from menu_steps import PICK_ARM, WAIT_FOR_ARM_SCRIPT, WAIT_FOR_FILES, WAIT_UNTIL_ARM_ARRIVES, open_world
from scene_files import TABLE_TOP_METRES, open_and_wait, part_xml, physics_seconds, places, write_scene
from simulator_run import STUDIO_STYLE, chosen_scenarios, make_folder, move_recordings_to_world, run_in_turns, simulate, streaming
from test_arms import FOLDED_JOINTS, LARGE_TABLE_XML, ONE, REST_POSE, TWO, add_job, arms_xml, robot_xml
from test_grab import LET_GO_HERE, PLAY, WAIT_UNTIL_HELD, WAIT_UNTIL_LET_GO, begin_world, block_xml, state_after
from test_play_arm import ON_SCREEN_ONLY
from test_recordings import RECORD_WORLD, STOP_AND_SAVE, recording_file, recording_page, sample_lines
from test_traced import ViewPicture

import play_on_arm

TABLE_TOP_CM = TABLE_TOP_METRES * 100
WAIT_UNTIL_CHECKED = ["wait 0.1", "wait-for place_is_checked 1 5"]
LOOK_FROM_HOME = ["key 1", "wait 0.1", "wait-for gliding 0 5"]
LOOK_FROM_ABOVE = ["key 4", "wait 0.1", "wait-for gliding 0 5"]
CLICK = ["press-there", "wait 1.4"]
POINT_AT_THE_SKY = ["point-at 20 20 100"]


class ChosenPlace:
    def __init__(self, state: dict):
        words = state["letting_go"].split(":", 3)
        self.looks = words[0] or "none"
        self.place = [float(word) for word in words[1].split()] if len(words) > 1 else None
        self.turn = float(words[2]) if len(words) > 1 else None
        self.why = words[3] if len(words) > 1 else ""

    def __repr__(self): return str(vars(self))


def grab(name: str) -> list:
    return [f"click-on {name}", "wait 0.1", "click-on Grab", WAIT_UNTIL_HELD, "wait 0.3"]


def point_at(place: tuple, state: str) -> list:
    return ["point-at {} {} {}".format(*place), *WAIT_UNTIL_CHECKED, f"state {state}"]


def put_at(place: tuple, state: str) -> list:
    return [
        "click-on Let go", *point_at(place, f"{state} pointed"), f"shot {state} pointed",
        "press-there", "wait-for grab carrying 5", f"state {state} carried", f"shot {state} carried",
        WAIT_UNTIL_LET_GO, "wait 0.5", f"state {state}", f"shot {state}",
    ]


def places_at(place: list): return types.SimpleNamespace(x=place[0] / 100, y=place[1] / 100)


def away_from(goal: tuple, place) -> float:
    return math.dist(goal[:2], (place.x * 100, place.y * 100)) * 10


def brings_it_there(check, root, port):
    bin_ = part_xml("bin", "bin", (0.13, 0.11, 0.035), (0.21, 0.13, TABLE_TOP_METRES), material="Wood")
    cup = part_xml("cup", "cup", (0.05, 0.05, 0.06), (0.20, 0.05, TABLE_TOP_METRES))
    ball = part_xml("ball", "ball", (0.03,) * 3, (0.20, -0.07, TABLE_TOP_METRES))
    folder, opened = begin_world(
        root, "there", [block_xml("a", 0.14, -0.11), block_xml("b", 0.24, -0.02, 0.04), ball, cup, bin_],
    )
    goals = {
        "a": ("across the table", (6, 16, TABLE_TOP_CM), "a carried"),
        "ball": ("into the bin", (18.5, 16, TABLE_TOP_CM + 0.3), "ball carried"),
        "cup": ("to another place", (17, -13, TABLE_TOP_CM), "cup carried"),
    }
    run = simulate(folder, port, [
        *opened, *PLAY, "state start",
        *(step for name, (_, goal, _) in goals.items() for step in (*grab(name), *put_at(goal, name))),
        *grab("a"), *put_at((24, -2, TABLE_TOP_CM + 4), "a on b"),
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name, (where, goal, _) in goals.items():
        seen, carried, now = ChosenPlace(run[f"{name} pointed"]), run[f"{name} carried"], places(run[name])[name]
        rose = (now.z - places(run["start"])[name].z) * 100
        check(f"{name}: the place is free", seen.looks == "free" and math.dist(seen.place[:2], goal[:2]) < 0.8, seen)
        check(
            f"{name}: the place stays marked while the arm carries it there",
            carried["marked_place"] and math.dist([float(word) for word in carried["marked_place"].split()], seen.place) < 0.05
            and carried["letting_go"] == "" and carried["status"] == f"SO-101 carries {name} there.",
            (carried["marked_place"], carried["status"]),
        )
        check(
            f"{name}: it stands {where}, upright and within 10 mm of the place that was shown",
            away_from(seen.place, now) < 10 and abs(rose - (seen.place[2] - TABLE_TOP_CM)) < 0.2 and (name == "ball" or now.lean_degrees() < 3),
            (away_from(seen.place, now), rose, seen.place, now.lean_degrees()),
        )
        check(
            f"{name}: at the end nothing is marked, and it says so",
            (run[name]["marked_place"], run[name]["grab"], run[name]["status"]) == ("", "nothing", f"{name} is put down."),
            (run[name]["marked_place"], run[name]["grab"], run[name]["status"]),
        )
    on, below = places(run["a on b"])["a"], places(run["a on b"])["b"]
    check(
        "a block stands on another",
        away_from((below.x * 100, below.y * 100), on) < 12 and abs(on.z - below.z - 0.035) < 0.002 and on.lean_degrees() < 3,
        (on, below),
    )
    in_order = ["start", *(f"{name}{when}" for name in (*goals, "a on b") for when in (" pointed", " carried", ""))]
    seconds = [physics_seconds(run[state]) for state in in_order]
    check(
        "physics never starts again",
        all(a < b for a, b in itertools.pairwise(seconds)), seconds,
    )
    state_after(check, run)


def says_why_not(check, root, port):
    wall = part_xml("wall", "box", (0.02, 0.10, 0.26), (0.24, 0.10, TABLE_TOP_METRES), anchored=True)
    post = part_xml("post", "box", (0.04, 0.04, 0.06), (0.2, -0.1, TABLE_TOP_METRES), anchored=True)
    left = part_xml("left", "box", (0.08, 0.04, 0.06), (0.17, 0.089, TABLE_TOP_METRES), anchored=True)
    right = part_xml("right", "box", (0.08, 0.04, 0.06), (0.17, 0.151, TABLE_TOP_METRES), anchored=True)
    folder, opened = begin_world(root, "red", [block_xml("a", 0.18, 0.0), wall, post, left, right])
    red = {
        "too far": ((34, -18, TABLE_TOP_CM), "That is out of reach for SO-101."),
        "on the arm": ((2, 0, TABLE_TOP_CM), "a does not fit there: SO-101 is in the way."),
        "between two things": ((17, 12, TABLE_TOP_CM), "a does not fit there: right is in the way."),
        "behind the wall": ((29, 10, TABLE_TOP_CM), "SO-101 has no room there: wall is in the way."),
    }
    run = simulate(folder, port, [
        *opened, *PLAY, *grab("a"), "click-on Let go",
        *(
            step for name, (place, _) in red.items()
            for step in (*(LOOK_FROM_ABOVE if name == "between two things" else LOOK_FROM_HOME), *point_at(place, name), f"shot {name}", *CLICK, f"state {name} clicked")
        ),
        *POINT_AT_THE_SKY, *WAIT_UNTIL_CHECKED, "state nowhere",
        *point_at((23, -10, TABLE_TOP_CM), "touching the post"),
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name, (_, words) in red.items():
        seen, clicked = ChosenPlace(run[name]), run[f"{name} clicked"]
        check.equal(f"{name}: it is red", seen.looks, "red")
        check.equal(f"{name}: ... and it says why", (seen.why, run[name]["status"]), (words, words))
        check(
            f"{name}: ... and a click changes nothing",
            clicked["grab"] == "holding" and clicked["letting_go"].startswith("red") and clicked["grab_at_work"] == "0"
            and places(clicked)["a"].distance_to(places(run[name])["a"]) < 0.001,
            (clicked["grab"], clicked["letting_go"]),
        )
    check.equal("with the mouse on nothing no place is shown", run["nowhere"]["letting_go"], "hidden")
    beside = ChosenPlace(run["touching the post"])
    post_side_cm, half_block_cm = 22, 1.5
    turn = math.radians(beside.turn)
    free_cm = beside.place[0] - post_side_cm - half_block_cm * (abs(math.cos(turn)) + abs(math.sin(turn)))
    check("pointed at right beside a post, it stands free of it, but near it", beside.looks == "free" and 0.2 < free_cm < 0.8, (free_cm, beside))
    state_after(check, run)


def turns_and_ends_by_itself(check, root, port):
    long_block = part_xml("a", "box", (0.03, 0.08, 0.03), (0.18, 0.0, TABLE_TOP_METRES))
    folder, opened = begin_world(root, "turns", [long_block])
    place = (14, -13, TABLE_TOP_CM)
    run = simulate(folder, port, [
        *opened, *PLAY, *grab("a"), "click-on Let go", *LOOK_FROM_ABOVE, *point_at((14, 9, TABLE_TOP_CM), "not turned"), *point_at((2, 27, TABLE_TOP_CM), "as shown"),
        "key r", *WAIT_UNTIL_CHECKED, "state turned there", *POINT_AT_THE_SKY, "wait 0.2", "key r", "wait 0.2",
        *point_at((2, 27, TABLE_TOP_CM), "turned unseen"), "key r", *WAIT_UNTIL_CHECKED, *LOOK_FROM_HOME,
        *point_at((6, 16, TABLE_TOP_CM), "impossible"), "key r", *WAIT_UNTIL_CHECKED, "state possible", "key esc", "wait 0.1", "click-on a", "wait 0.1",
        "click-on Let go", *point_at(place, "as it is"), "shot as it is",
        "key r", *WAIT_UNTIL_CHECKED, "state turned", "shot turned", "key r", *WAIT_UNTIL_CHECKED, "state turned twice",
        *["key r", *WAIT_UNTIL_CHECKED] * 3, "press-there", "wait-for grab carrying 5", WAIT_UNTIL_LET_GO, "wait 0.5", "state down",
        *grab("a"), "click-on Let go", *point_at(GREEN, "before moving"), "click-on SO-101", "wait 0.1",
        "slide Shoulder pan 0.62", *WAIT_UNTIL_ARM_ARRIVES, "state moved",
        "click-on a", "wait 0.1", "click-on Let go", *point_at(GREEN, "before opening"), "click-on SO-101", "wait 0.1",
        "slide Gripper 0.98", *WAIT_UNTIL_ARM_ARRIVES, "state opened",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    before, after = ChosenPlace(run["as it is"]), ChosenPlace(run["turned"])
    apart = lambda a, b: abs((a - b + 90) % 180 - 90)
    check("R turns it by 90 degrees", (before.looks, after.looks) == ("free", "free") and abs(apart(before.turn, after.turn) - 90) < 1, (before, after))
    twice = ChosenPlace(run["turned twice"])
    check("... and once more turns it on", abs(math.remainder(twice.turn - before.turn, 360)) > 179, (before, twice))
    down = places(run["down"])["a"]
    stands_at = math.degrees(math.atan2(down.rows[1][0], down.rows[0][0]))
    check(
        "... and that is how it is put down",
        apart(stands_at, after.turn) < 5 and away_from(after.place, down) < 10 and down.lean_degrees() < 3, (stands_at, after, down),
    )
    straight, shown, turned, unseen = (ChosenPlace(run[name]) for name in ("not turned", "as shown", "turned there", "turned unseen"))
    check("the arm turns it by itself where only that is free", shown.looks == "free" and apart(shown.turn, straight.turn) > 20, (straight, shown))
    check("... R turns on from what is shown", abs(math.remainder(turned.turn - shown.turn - 90, 360)) < 1, (shown, turned))
    check("... also while the mouse is on nothing", abs(math.remainder(unseen.turn - turned.turn - 90, 360)) < 1, (turned, unseen))
    possible, impossible = ChosenPlace(run["possible"]), ChosenPlace(run["impossible"])
    check(
        "a place that is only free with another turn says so",
        (possible.looks, impossible.looks, impossible.why) == ("free", "red", "SO-101 can't put a down there turned like this."), (possible, impossible),
    )
    for name, words in (("moved", "a was moved. Press \"Let go\" again to choose a place."), ("opened", "a fell out of the gripper.")):
        state, chose = run[name], ChosenPlace(run[f"before {name.replace('moved', 'moving').replace('opened', 'opening')}"])
        check.equal(f"{name}: a place was shown before", chose.looks, "free")
        check(
            f"{name}: choosing ends, nothing of it stays, and it says so",
            (state["letting_go"], state["marked_place"], state["grab_at_work"], state["status"]) == ("", "", "0", words),
            (state["letting_go"], state["marked_place"], state["grab_at_work"], state["status"]),
        )
    state_after(check, run)


def turns_on_from_the_checked_turn(check, root, port):
    long_block = part_xml("a", "box", (0.03, 0.08, 0.03), (0.18, 0.0, TABLE_TOP_METRES))
    folder, opened = begin_world(root, "checked", [long_block], usual=(robot_xml(ONE, 0.0, 0.0, anchored=True), LARGE_TABLE_XML))
    run = simulate(folder, port, [
        *opened, *LOOK_FROM_ABOVE, *PLAY, *grab("a"), "click-on Let go", *point_at((12.4, 25.6, TABLE_TOP_CM), "checked"), "key r", *WAIT_UNTIL_CHECKED, "state turned", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    checked, turned = ChosenPlace(run["checked"]), ChosenPlace(run["turned"])
    check("R turns on from the turn that the full check has found", checked.looks == "free" and abs(checked.turn - 30) < 1 and abs(math.remainder(turned.turn - checked.turn - 90, 360)) < 1, (checked, turned))


def put_down_beside(check, name: str, run, asked: tuple, least_cm: float, may_stand_at=(0,)):
    began, down = places(run["start"])["a"], places(run["down"])["a"]
    words = re.fullmatch(r"a is put down ([\d.]+) cm beside\.", run["down"]["status"])
    check(f"{name}: it says how far beside it puts a down", words and least_cm <= float(words[1]) <= 6.5, run["down"]["status"])
    really_cm = away_from(asked, down) / 10
    check(f"{name}: a really stands that far beside", words and abs(float(words[1]) - really_cm) < 0.6, (run["down"]["status"], really_cm))
    stands = any(abs(down.z - began.z - height) < 0.002 for height in may_stand_at)
    check(f"{name}: a stands upright", stands and down.lean_degrees() < 2, (down.z - began.z, down.lean_degrees()))


def goes_beside_what_would_not_carry_it(check, root, port):
    ball = part_xml("ball", "ball", (0.03,) * 3, (0.18, 0.11, TABLE_TOP_METRES))
    folder, opened = begin_world(root, "beside", [block_xml("a", 0.18, 0.0), ball])
    run = simulate(folder, port, [
        *opened, *PLAY, "state start", *grab("a"), "click-on Let go", *point_at((18, 11, TABLE_TOP_CM + 3), "pointed"),
        "press-there", "wait-for grab carrying 5", "state carried", WAIT_UNTIL_LET_GO, "wait 0.5", "state down", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    seen, down = ChosenPlace(run["pointed"]), places(run["down"])["a"]
    beside = re.fullmatch(r"Click to put a down ([\d.]+) cm beside\.  Esc keeps it\.", run["pointed"]["status"])
    check("pointing at a ball shows a free place beside it", seen.looks == "free" and 20 < away_from(seen.place, places(run["pointed"])["ball"]) < 65, seen)
    check("... and says how far beside", beside and abs(float(beside[1]) - away_from((18, 11), places_at(seen.place)) / 10) < 0.6, run["pointed"]["status"])
    check("a lands where the place was shown", away_from(seen.place, down) < 10, away_from(seen.place, down))
    put_down_beside(check, "over a ball", run, (18, 11), 2)
    state_after(check, run)


def lets_go_right_here(check, root, port):
    hangs_at = [
        "click-on SO-101", "wait 0.1", "slide Shoulder pan 0.3", *WAIT_UNTIL_ARM_ARRIVES, "wait 1", "click-on a", "wait 0.1", "state hangs",
    ]

    def let_go(name: str, more: list) -> dict:
        folder, opened = begin_world(root, name, [block_xml("a", 0.18, 0.0), *more])
        run = simulate(folder, port, [
            *opened, *PLAY, "state start", *grab("a"), *hangs_at, *LET_GO_HERE, "state asked", WAIT_UNTIL_LET_GO, "wait 0.5", "state down", "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        return run

    def where_it_hung(run) -> tuple:
        at = places(run["hangs"])["a"]
        return at.x * 100, at.y * 100

    free = let_go("free", [])
    hung, stands = places(free["hangs"])["a"], places(free["down"])["a"]
    check.equal("over a free spot it says that a is put down", (free["asked"]["status"], free["down"]["status"]), ("SO-101 puts a down.", "a is put down."))
    check("... and a stands right below", away_from((hung.x * 100, hung.y * 100), stands) < 10 and stands.lean_degrees() < 2, away_from((hung.x * 100, hung.y * 100), stands))

    wall = part_xml("wall", "box", (0.01, 0.12, 0.03), (hung.x + 0.012, hung.y, TABLE_TOP_METRES), anchored=True)
    edge = let_go("edge", [wall])
    put_down_beside(check, "over a wall's edge", edge, where_it_hung(edge), 0.9, may_stand_at=(0, 0.03))
    ball = part_xml("ball", "ball", (0.03,) * 3, (hung.x, hung.y, TABLE_TOP_METRES))
    over_ball = let_go("over-ball", [ball])
    put_down_beside(check, "over a ball", over_ball, where_it_hung(over_ball), 2)


def slips(check, root, port):
    ball = part_xml("ball", "ball", (0.03,) * 3, (0.20, 0.10, TABLE_TOP_METRES))
    folder, opened = begin_world(root, "slips", [block_xml("a", 0.18, 0.0), ball])
    onto_the_ball = (20, 10, TABLE_TOP_CM + 3)
    run = simulate(folder, port, [
        *opened, *PLAY, *grab("a"), "click-on SO-101", "wait 0.1", "slide Wrist roll 0.747", *WAIT_UNTIL_ARM_ARRIVES, "slide Shoulder lift 0.535", *WAIT_UNTIL_ARM_ARRIVES, "wait 1",
        "click-on a", "wait 0.1", "click-on Let go", *point_at(onto_the_ball, "before"),
        "click-on SO-101", "wait 0.1", "slide Shoulder lift 0.605", *WAIT_UNTIL_ARM_ARRIVES, "wait 1", "state pressed down",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    pressed = run["pressed down"]
    check.equal("a place is shown", ChosenPlace(run["before"]).looks, "free")
    check(
        "pressed onto the table, the thing slips in the gripper: choosing ends and it says so",
        (pressed["letting_go"], pressed["grab"], pressed["status"])
        == ("", "holding", "a slipped in the gripper. Press \"Let go\" again to choose a place."),
        (pressed["letting_go"], pressed["grab"], pressed["status"]),
    )
    state_after(check, run)


def stays_off_the_real_arm(check, root, port):
    folder, opened = begin_world(root, "off", [block_xml("a", 0.18, 0.0)])
    record = [*RECORD_WORLD, "wait 0.8", *STOP_AND_SAVE]
    run = simulate(folder, port, [
        *opened, *PLAY, *grab("a"), "click-on Let go", *point_at(GREEN, "first"), "press-there", "wait-for grab carrying 5", "wait 1",
        "click-on Stop grabbing", "wait 0.5", "state stopped", *record, *PLAY,
        "click-on a", "wait 0.1", "click-on Let go", *point_at((17, -13, TABLE_TOP_CM), "again"), "press-there", "wait-for grab carrying 5", WAIT_UNTIL_LET_GO, "wait 0.5", "state delivered",
        *record, *PLAY, "click-on SO-101", "wait 0.1", "slide Shoulder pan 0.4", *WAIT_UNTIL_ARM_ARRIVES, *record, "state end",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("the arm holds after Stop, and has let go after the delivery", (run["stopped"]["grab"], run["delivered"]["grab"]), ("holding", "nothing"))
    seen = for_the_real_arm(folder, "take-01", "take-02", "take-03")
    check(
        "after Stop and after the delivery a recording of the arm that Grab has moved has nothing for the real arm, and one has again once the sliders move it",
        seen == [(False, False), (False, False), (True, True)], seen,
    )
    state_after(check, run)


def for_the_real_arm(folder, *names) -> list:
    files = [recording_file(folder, name) for name in names]
    return [(len(sample_lines(file.read_text())) > 0, play_on_arm.may_move_arm(file)) for file in files]


def makers_in(folder, name: str) -> list:
    return [line.split()[-1] for line in recording_file(folder, name).read_text().splitlines() if line.startswith("#w made_by")]


def deliver(place: tuple, state: str) -> list:
    return ["click-on Let go", *point_at(place, state), "press-there", "wait-for grab carrying 5", WAIT_UNTIL_LET_GO, "wait 0.5"]


def keeps_off_it_after_keep(check, root, port):
    folder, opened = begin_world(root, "kept", [block_xml("a", 0.18, 0.0)], usual=(*arms_xml({ONE: ("sliders",)}), LARGE_TABLE_XML))
    run = simulate(folder, port, [
        *opened, *PLAY, *grab("a"), *deliver((17, -13, TABLE_TOP_CM), "place"), "click-on Pause physics", "wait 0.1", "click-on Keep", "wait 0.4", "state kept",
        *RECORD_WORLD, "wait 0.7", *STOP_AND_SAVE, "click-on Reset", "wait 0.2",
        *PLAY, "click-on SO-101", "wait 0.1", "slide Shoulder pan 0.4", *WAIT_UNTIL_ARM_ARRIVES, *RECORD_WORLD, "wait 0.7", *STOP_AND_SAVE, "state end", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("the world is kept as it is after the delivery", run["kept"]["status"], "Kept. All starts from here now. Undo takes it back.")
    seen = for_the_real_arm(folder, "take-01", "take-02")
    check("the kept pose counts as made by Grab", "grab" in makers_in(folder, "take-01"), makers_in(folder, "take-01"))
    check("what Grab led it to has nothing for the real arm after Keep either, and has again once the sliders move it", seen == [(False, False), (True, True)], seen)


def keeps_off_it_after_a_recording(check, root, port):
    moves = [(1000 + i / 60, [0.3 * min(1, i / 60) + REST_POSE[0], *REST_POSE[1:]]) for i in range(90)]
    folder = make_folder(root, "ended", {"moves": moves})
    write_scene(folder, "world", [block_xml("a", 0.18, 0.2)], usual=(add_job(robot_xml(ONE, 0.0, 0.0, anchored=True), "recording", "moves"), LARGE_TABLE_XML))
    move_recordings_to_world(folder, "world")
    run = simulate(folder, port, [
        *open_and_wait("world"), *ON_SCREEN_ONLY, *PLAY, "wait 3", *RECORD_WORLD, "wait 0.7", *STOP_AND_SAVE, "state end", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    seen = for_the_real_arm(folder, "take-01")
    made_by = makers_in(folder, "take-01")
    check("where a recording has left the arm, there is nothing for the real arm", (seen, "recording" in made_by) == ([(False, False)], True), (seen, made_by))


SLIDE_WITHOUT_PHYSICS = lambda pan: ["click-on SO-101", "wait 0.1", f"slide Shoulder pan {pan}", *WAIT_UNTIL_ARM_ARRIVES]
SHORT_RECORDING = [*RECORD_WORLD, "wait 0.7", *STOP_AND_SAVE, "click-on Reset", "wait 0.2"]
SAVE_THE_WORLD = ["click-on Save", "wait 0.1", WAIT_FOR_FILES]


def keeps_off_it_when_the_pose_comes_back(check, root, port):
    folder, opened = begin_world(root, "back", [block_xml("a", 0.18, 0.0)], usual=(*arms_xml({ONE: ("sliders",)}), LARGE_TABLE_XML))
    write_scene(folder, "other", [])
    run = simulate(folder, port, [
        *opened, *PLAY, *grab("a"), *deliver((17, -13, TABLE_TOP_CM), "place"), "click-on Pause physics", "wait 0.1", "click-on Keep", "wait 0.4", "state kept",
        *SLIDE_WITHOUT_PHYSICS(0.4), "state slid", "click-on Undo", "wait 0.3", "state undone", *SHORT_RECORDING,
        *PLAY, *SLIDE_WITHOUT_PHYSICS(0.6), "click-on Reset", "wait 0.3", "state reset", *SHORT_RECORDING,
        *SAVE_THE_WORLD, *open_world("other"), *open_world("world"), "wait 0.3", "state reopened", *SHORT_RECORDING,
        *SLIDE_WITHOUT_PHYSICS(0.45), *SHORT_RECORDING, *SAVE_THE_WORLD, *open_world("other"), *open_world("world"), "wait 0.3", *SHORT_RECORDING,
        "state end", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    pans = {name: float(run[name]["arm_poses"].split("|")[0].split(":")[-1].split()[0]) for name in ("kept", "slid", "undone", "reset", "reopened")}
    check("undo, Reset and opening the world again bring the kept pose back, and the slider had moved it", abs(pans["slid"] - pans["kept"]) > 0.05 and all(abs(pans[name] - pans["kept"]) < 0.002 for name in ("undone", "reset", "reopened")), pans)
    for take, what in ((1, "undo"), (2, "Reset"), (3, "saving the world and opening it again")):
        seen = for_the_real_arm(folder, f"take-0{take}")
        check(f"what Grab led the arm to has nothing for the real arm after {what}", seen == [(False, False)] and makers_in(folder, f"take-0{take}") == ["grab"], (seen, makers_in(folder, f"take-0{take}")))
    seen = for_the_real_arm(folder, "take-04", "take-05")
    check("once the sliders have moved it there is something again, also after saving and opening", seen == [(True, True)] * 2, seen)


def keeps_off_it_where_a_recording_was_kept(check, root, port):
    moves = [(1000 + i / 60, [0.3 * min(1, i / 60) + REST_POSE[0], *REST_POSE[1:]]) for i in range(90)]
    folder = make_folder(root, "kept-recording", {"moves": moves})
    write_scene(folder, "world", [], usual=(add_job(robot_xml(ONE, 0.0, 0.0, anchored=True), "recording", "moves"), LARGE_TABLE_XML))
    move_recordings_to_world(folder, "world")
    run = simulate(folder, port, [
        *open_and_wait("world"), *ON_SCREEN_ONLY, *PLAY, "wait 3", "click-on Pause physics", "wait 0.1", "click-on Keep", "wait 0.4", "state kept",
        "click-on SO-101", "wait 0.1", "click-on Sliders", "wait 0.1", *SHORT_RECORDING, *SLIDE_WITHOUT_PHYSICS(0.4), *SHORT_RECORDING, "state end", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("the world is kept as the recording left it", run["kept"]["status"], "Kept. All starts from here now. Undo takes it back.")
    seen = for_the_real_arm(folder, "take-01", "take-02")
    check("where a recording has left the arm, there is nothing for the real arm after Keep either, and something again once the sliders move it", seen == [(False, False), (True, True)], seen)


POSE_BY_GRAB = "0.4 -1.2 1.0 1.2 1.7692993877991494 0 0.3"
MOTORS_AIM_AT = "0.4 -1.215 0.985 1.19 1.7692993877991494 0 0.3"


def posed_arm(note: str) -> str:
    return add_job(robot_xml(ONE, 0.0, 0.0, anchored=True), "sliders").replace("/>", f' joints="{POSE_BY_GRAB}" motor_goals="{MOTORS_AIM_AT}"{note}/>')


def asks_for_a_slider_in_older_worlds(check, root, port):
    folder = make_folder(root, "older", {})
    notes = {"older": "", "by-grab": ' joints_by="grab"', "by-sliders": ' joints_by="sliders"', "by-something-new": ' joints_by="dance"'}
    for name, note in notes.items(): write_scene(folder, name, [], usual=(posed_arm(note), LARGE_TABLE_XML))
    run = simulate(folder, port, [
        "wait 0.2", *(step for name in notes for step in (*open_world(name), *ON_SCREEN_ONLY, *SHORT_RECORDING, *SLIDE_WITHOUT_PHYSICS(0.4), *SHORT_RECORDING, *SAVE_THE_WORLD)),
        "state end", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name in notes:
        files = [recording_file(folder, take, name) for take in ("take-01", "take-02")]
        seen = [file.exists() and play_on_arm.may_move_arm(file) for file in files]
        check.equal(f"{name}: both recordings are there", [file.exists() for file in files], [True, True])
        check.equal(f"{name}: a recording is for the real arm where it is certain that the sliders made the pose, and once they have moved it", seen, [name == "by-sliders", True])


def knows_the_pose_it_begins_at(check, root, port):
    folder = make_folder(root, "begins", {})
    at_rest = add_job(robot_xml(ONE, 0.0, 0.0, anchored=True), "sliders").replace("/>", f' joints="{FOLDED_JOINTS}"/>')
    arms = {"by-grab": posed_arm(' joints_by="grab"'), "by-nothing": posed_arm(' joints_by="nothing"'), "by-sliders": posed_arm(' joints_by="sliders"'), "older-at-rest": at_rest}
    for name, arm in arms.items(): write_scene(folder, name, [], usual=(arm, LARGE_TABLE_XML))
    run = simulate(folder, port, [
        "wait 0.2", *(step for name in arms for step in (
            *open_world(name), *ON_SCREEN_ONLY, *RECORD_WORLD, "wait 0.5", "click-on SO-101", "wait 0.1", "slide Shoulder pan 0.4", *WAIT_UNTIL_ARM_ARRIVES, *STOP_AND_SAVE, "click-on Reset", "wait 0.2",
        )), "state end", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name in arms:
        file = recording_file(folder, "take-01", name)
        check(f"{name}: the recording is there", file.exists())
        check.equal(f"{name}: a slider moved only after the recording began, so it is for the real arm only if the first pose is too", file.exists() and play_on_arm.may_move_arm(file), name in ("by-sliders", "older-at-rest"))


def keeps_off_it_if_a_slider_waits_for_the_recording(check, root, port):
    folder = make_folder(root, "waits", {})
    arms = {maker: posed_arm(f' joints_by="{maker}"') for maker in ("recording", "grab", "sliders")}
    for name, arm in arms.items(): write_scene(folder, name, [], usual=(arm, LARGE_TABLE_XML))
    slide = ["click-on SO-101", "wait 0.1", "slide Shoulder pan 0.6"]
    run = simulate(folder, port, [
        "wait 0.2", *(step for name in arms for step in (
            *open_world(name), *ON_SCREEN_ONLY, *PLAY, *SLOWLY, "click-on Pause physics", "wait 0.1", *slide, "wait 0.1",
            *RECORD_WORLD, *WAIT_UNTIL_ARM_ARRIVES, *STOP_AND_SAVE, *RECORD_WORLD, "wait 0.5", *STOP_AND_SAVE, "click-on Reset", "wait 0.2",
        )), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name in arms:
        files = [recording_file(folder, take, name) for take in ("take-01", "take-02")]
        check.equal(f"{name}: both recordings are there", [file.exists() for file in files], [True, True])
        check.equal(
            f"{name}: the slider moves the arm only once it is recorded, so the first take is for the real arm only if the first pose is too, and the second one is",
            [file.exists() and play_on_arm.may_move_arm(file) for file in files], [name == "sliders", True],
        )


def keeps_off_it_after_a_slider_came_back(check, root, port):
    folder = make_folder(root, "came-back", {})
    arm = add_job(robot_xml(ONE, 0.0, 0.0, anchored=True), "sliders").replace("/>", ' joints="0 -1.2 1.05 1.2 1.7692993877991494 0 0.25" motor_goals="0 -1.215 1.035 1.19 1.7692993877991494 0 0.25" joints_by="grab"/>')
    write_scene(folder, "world", [], usual=(arm, LARGE_TABLE_XML))
    run = simulate(folder, port, [
        *open_and_wait("world"), *ON_SCREEN_ONLY, "state begin", "click-on SO-101", "wait 0.1", "slide Shoulder pan 0.45", "wait 0.05", "slide Shoulder pan 0.5", *WAIT_UNTIL_ARM_ARRIVES, "state back",
        "click-on Undo", "wait 0.3", "state undone", *SHORT_RECORDING, "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check("the slider went away and back, and Undo undid it", run["back"]["undo_steps"] != run["begin"]["undo_steps"] and run["undone"]["undo_steps"] == run["begin"]["undo_steps"], [run[name]["undo_steps"] for name in ("begin", "back", "undone")])
    seen = for_the_real_arm(folder, "take-01")
    check("the pose of Grab has nothing for the real arm after a slider went away and back and that is undone", seen == [(False, False)], seen)


def keeps_off_it_after_following_the_arm(check, root, port):
    moves = [(1000 + i / 60, [0.6 * min(1, i / 60) + REST_POSE[0], *REST_POSE[1:]]) for i in range(90)]
    folder = make_folder(root, "followed", {"moves": moves})
    write_scene(folder, "world", [], usual=(add_job(robot_xml(ONE, 0.0, 0.0, anchored=True), "recording", "moves"), LARGE_TABLE_XML))
    move_recordings_to_world(folder, "world")
    run = simulate(folder, port, [
        *open_and_wait("world"), *ON_SCREEN_ONLY, *PLAY, "wait 3", "click-on Pause physics", "wait 0.1", "state moved",
        *PICK_ARM, "click-on Real arm", "click-on Follow live arm", WAIT_FOR_ARM_SCRIPT, "wait 0.5", "click-on Stop following", "wait-for source None 5", "wait 0.2",
        "click-on Keep", "wait 0.4", "state kept", "click-on SO-101", "wait 0.1", "click-on Sliders", "wait 0.1", "untick Physics", *SHORT_RECORDING, "state end", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("the world is kept as the recording left it", run["kept"]["status"], "Kept. All starts from here now. Undo takes it back.")
    seen = for_the_real_arm(folder, "take-01")
    check("where a recording has left the arm, there is nothing for the real arm, though the screen followed the real one in between", seen == [(False, False)], seen)


FOLLOW_THE_ARM = [*PICK_ARM, "click-on Real arm", "click-on Follow live arm", WAIT_FOR_ARM_SCRIPT, "wait-for last_sample_made_by hand 10", "wait 0.3"]
STOP_FOLLOWING = ["click-on Stop following", "wait-for source None 5", "wait 0.1"]
RECORD_WHERE_IT_STANDS = ["click-on SO-101", "wait 0.1", "click-on Sliders", "wait 0.1", *SHORT_RECORDING]


def keeps_off_it_after_keep_while_following(check, root, port):
    folder = make_folder(root, "kept-following", {})
    write_scene(folder, "world", [], usual=(posed_arm(' joints_by="grab"'), LARGE_TABLE_XML))
    run = simulate(folder, port, [
        *open_and_wait("world"), *ON_SCREEN_ONLY, "state begin", *PLAY, "wait 0.3", "click-on Pause physics", "wait 0.1", *FOLLOW_THE_ARM,
        "click-on Keep", "wait 0.4", "state kept", *STOP_FOLLOWING, *PLAY, "wait 0.5", "click-on Keep", "wait 0.4", "state kept_again", "click-on Undo", "wait 0.3", "state undone",
        "click-on SO-101", "wait 0.1", "click-on Sliders", "wait 0.1", *SHORT_RECORDING, "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name in ("kept", "kept_again"): check.equal(f"{name}: all is kept", run[name]["status"], "Kept. All starts from here now. Undo takes it back.")
    pose = lambda name: [float(angle) for angle in run[name]["arm_pose"].split()]
    far = {name: max(abs(one - other) for one, other in zip(pose(name), pose("begin"))) for name in ("kept_again", "undone")}
    check("Undo brings back the pose of Grab", far["undone"] < 0.05 and far["kept_again"] > 0.3, far)
    seen = for_the_real_arm(folder, "take-01")
    check("the pose of Grab has nothing for the real arm after Keep while the screen followed the real one", seen == [(False, False)], seen)


def knows_whose_samples_come(check, root, port):
    for who in ("the arm", "another program too"):
        folder = make_folder(root, who.replace(" ", "-"), {})
        write_scene(folder, "world", [], usual=(add_job(robot_xml(ONE, 0.0, 0.0, anchored=True), "sliders"), LARGE_TABLE_XML))
        steps = [*open_and_wait("world"), *ON_SCREEN_ONLY, *FOLLOW_THE_ARM, *STOP_FOLLOWING, "state stopped", "wait 1", "state after", *RECORD_WHERE_IT_STANDS, "quit"]
        with streaming(port, [0.5, *REST_POSE[1:]], until=folder / "states" / "stopped.txt") if who != "the arm" else contextlib.nullcontext():
            run = simulate(folder, port, steps, STUDIO_STYLE)
        check.ran_clean(run)
        check(f"samples of {who} came", run["after"]["samples_received"] != "0", run["after"]["samples_received"])
        seen = for_the_real_arm(folder, "take-01")
        check(f"samples of {who}: where they left the arm, a recording is for the real arm only if they came from leading it", seen == [(who == "the arm",) * 2], seen)


def keeps_off_it_after_a_typed_pose(check, root, port):
    folder = make_folder(root, "typed", {})
    write_scene(folder, "world", [], usual=(add_job(robot_xml(ONE, 0.0, 0.0, anchored=True), "sliders"), LARGE_TABLE_XML))
    run = simulate(folder, port, [*open_and_wait("world"), *ON_SCREEN_ONLY, "pose 20 -60 50 60 90 0.5", "wait 0.3", *RECORD_WHERE_IT_STANDS, "quit"], STUDIO_STYLE)
    check.ran_clean(run)
    seen = for_the_real_arm(folder, "take-01")
    check("a pose that a script typed in has nothing for the real arm", seen == [(False, False)], seen)


def keeps_off_it_where_screen_playback_stopped(check, root, port):
    moves = [(1000 + i / 60, [0.6 * min(1, i / 60) + REST_POSE[0], *REST_POSE[1:]]) for i in range(600)]
    folder = make_folder(root, "played", {"moves": moves})
    run = simulate(folder, port, [
        "wait-for last_sample_made_by recording 20", "click-on Reset", "wait-for source None 5", *ON_SCREEN_ONLY,
        *PICK_ARM, "click-on Sliders", "wait 0.1", "state stopped", *SHORT_RECORDING, "quit",
    ], [*STUDIO_STYLE, "--play", "moves"])
    check.ran_clean(run)
    takes = [file for file in (folder / "streamer").rglob("take-*.txt")]
    check("where playing on the screen has stopped, there is nothing for the real arm", [play_on_arm.may_move_arm(file) for file in takes] == [False], [file.name for file in takes])


class Posed:
    def __init__(self, by="grab", before=()): self.by, self.before = by, before

    def ways_on(self) -> dict:
        slid = Posed("sliders", (*self.before, self.by))
        return {
            "slide": slid, "slide and Keep": slid, "slide and Reset": self, "save and open": Posed(self.by),
            **({"undo": Posed(self.before[-1], self.before[:-1])} if self.before else {}),
        }


def steps_of(action: str, pan: float) -> list:
    in_physics = [*PLAY, *SLIDE_WITHOUT_PHYSICS(pan)]
    return {
        "slide": SLIDE_WITHOUT_PHYSICS(pan), "slide and Reset": [*in_physics, "click-on Reset", "wait 0.3"],
        "slide and Keep": [*in_physics, "click-on Pause physics", "wait 0.1", "click-on Keep", "wait 0.4"],
        "save and open": [*SAVE_THE_WORLD, *open_world("other"), *open_world("world"), "wait 0.3"], "undo": ["click-on Undo", "wait 0.3"],
    }[action]


def walk_of_every_two_actions(first: str) -> list:
    def walk_to_the_next(begin, done):
        ahead = [(begin, [])]
        while ahead:
            now, walk = ahead.pop(0)
            if len(walk) > 1 and walk[-2][1] == first and (walk[-2][0].by, walk[-1][1]) not in done: return walk
            if len(walk) < 5: ahead += [(after, [*walk, (now, action, after)]) for action, after in now.ways_on().items()]
        return []

    walk, done = [], set()
    while more := walk_to_the_next(walk[-1][2] if walk else Posed(), done):
        walk += more
        done |= {(before.by, then) for (before, action, _), (_, then, _) in zip(walk, walk[1:]) if action == first}
    return walk


def every_two_actions_from(first: str):
    def scenario(check, root, port):
        folder = make_folder(root, scenario.__name__, {})
        for name in ("world", "other"): write_scene(folder, name, [], usual=(posed_arm(' joints_by="grab"'), LARGE_TABLE_XML))
        walk = walk_of_every_two_actions(first)
        pans = itertools.cycle((0.35, 0.62, 0.42, 0.68, 0.38, 0.58, 0.45))
        run = simulate(folder, port, [
            *open_and_wait("world"), *ON_SCREEN_ONLY, *(step for _, action, _ in walk for step in (*steps_of(action, next(pans)), *SHORT_RECORDING)),
            "state end", "quit",
        ], STUDIO_STYLE, timeout=300)
        check.ran_clean(run)
        files = [recording_file(folder, f"take-{n:02}") for n in range(1, len(walk) + 1)]
        check.equal(f"{first}: there is a recording after each action", sum(file.exists() for file in files), len(walk))
        wrong = [[each for _, each, _ in walk[max(0, n - 3):n + 1]] for n, file in enumerate(files) if file.exists() and play_on_arm.may_move_arm(file) != (walk[n][2].by == "sliders")]
        check(f"{first}: after each of {len(walk)} actions a recording is for the real arm only if the sliders made the pose", not wrong, wrong[:4])

    scenario.__name__ = "every_two_actions_from_" + first.replace(" ", "_").lower()
    return scenario


def ends_with_what_else_is_done(check, root, port):
    folder, opened = begin_world(root, "else", [block_xml("a", 0.18, 0.0), block_xml("b", 0.1, 0.17)])
    choose = lambda state: ["click-on a", "wait 0.1", "click-on Let go", *point_at((17, -13, TABLE_TOP_CM), state)]
    run = simulate(folder, port, [
        *opened, *RECORD_WORLD, "wait 0.5", *STOP_AND_SAVE, "click-on Reset", "wait 0.2", *PLAY, *grab("a"),
        *choose("before the question"), *recording_page("take-01"), "click-on Delete recording", "wait 0.2", "state question",
        "key enter", "wait 0.5", "state deleted",
        "click-on View", "click-on Home", "wait 0.2", *choose("before the wrist"), "click-on SO-101", "wait 0.1", "slide Wrist roll 0.64", *WAIT_UNTIL_ARM_ARRIVES, "state wrist",
        *choose("before the other"), "click-on b", "wait 0.1", "click-on Grab", "wait 0.1", "state refused", *point_at(RED, "red"),
        "key esc", "wait 0.1", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name in ("question", "wrist", "other"): check.equal(f"a place is shown before the {name}", ChosenPlace(run[f"before the {name}"]).looks, "free")
    check("Enter in a question answers only that", (run["question"]["letting_go"], run["deleted"]["grab"], run["deleted"]["recordings"]) == ("", "holding", ""), (run["question"]["letting_go"], run["deleted"]["grab"], run["deleted"]["recordings"]))
    check.equal("turned by the wrist, the thing was moved", (run["wrist"]["letting_go"], run["wrist"]["status"]), ("", "a was moved. Press \"Let go\" again to choose a place."))
    check.equal("b can't be grabbed while a is held", (run["refused"]["grab"], run["refused"]["status"]), ("holding", "SO-101 holds a. Let go of it first."))
    check.equal("the reason for a red place is said, whatever was said before", run["red"]["status"], "That is out of reach for SO-101.")


def another_arm_is_chosen(check, root, port):
    folder, opened = begin_world(root, "arms", [], usual=(block_xml("a", 0.18, 0.0), *arms_xml({ONE: (), TWO: ("sliders",)}), LARGE_TABLE_XML))
    run = simulate(folder, port, [
        *opened, *PLAY, *grab("a"), "click-on Let go", *point_at(GREEN, "choosing"), f"click-on {TWO}", "wait 0.2", "point-at {} {} {}".format(*GREEN), "wait 0.3", "state other",
        *CLICK, "state clicked", "click-on a", "wait 0.1", f"click-on {ONE}", "wait 0.1", "click-on a", "wait 0.1", "click-on Let go", *point_at(GREEN, "again"),
        "press-there", "wait-for grab carrying 5", f"click-on {TWO}", "wait 0.2", "state carried", "wait 0.2",
        "click-on Toolbox", "wait 0.1", "click-on Box", "wait 0.2", "point-at 15 -15 3.03", "wait 0.2", "state both", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("a place is shown", ChosenPlace(run["choosing"]).looks, "free")
    check.equal("with another arm chosen, choosing ends", run["other"]["letting_go"], "")
    check("... and a click carries nothing", run["clicked"]["marked_place"] == "" and places(run["clicked"])["a"].distance_to(places(run["other"])["a"]) < 0.002, run["clicked"]["marked_place"])
    marks = [[float(word) for word in run[name]["marked_place"].split()] for name in ("carried", "both")]
    check("the place stays marked where it is with another arm chosen, and with a new thing in the hand", all(mark and math.dist(mark, ChosenPlace(run["again"]).place) < 0.05 for mark in marks), marks)


OVER_THE_PLACE = [0.89599758, 0.178373892, 0.0378363501, 1.46245218, 0.690905568, 0.0]


def with_a_moving_arm(root, name: str, begins: list, ends: list, moves_at: float, moving: str) -> pathlib.Path:
    moves = [(1000 + i / 60, [a + (b - a) * min(1, max(0, (i / 60 - moves_at) / 4)) for a, b in zip(begins, ends)]) for i in range(20 * 60 + 1)]
    folder = make_folder(root, name, {"moves": moves})
    arm = lambda name: robot_xml(name, 0.0, 0.32 if name == moving else 0.0, joints=None if name == ONE else FOLDED_JOINTS, anchored=True)
    arms = [add_job(arm(name), "recording", "moves") if name == moving else arm(name) for name in (ONE, TWO)]
    write_scene(folder, "world", [block_xml("a", 0.18, 0.0)], usual=(*arms, LARGE_TABLE_XML))
    move_recordings_to_world(folder, "world")
    return folder


def sees_what_moves(check, root, port, name="leaves", moving=TWO, comes=False, place=(14, 16, TABLE_TOP_CM)):
    ways = [REST_POSE, OVER_THE_PLACE] if comes else [OVER_THE_PLACE, REST_POSE]
    folder = with_a_moving_arm(root, name, *ways, 13, moving)
    run = simulate(folder, port, [
        *open_and_wait("world"), *ON_SCREEN_ONLY, *LOOK_FROM_ABOVE, *PLAY, f"click-on {TWO if moving == ONE else ONE}", "wait 0.1", *grab("a"),
        "click-on Let go", *point_at(place, "before"), "wait 11", *WAIT_UNTIL_CHECKED, "state after",
        *(CLICK if comes else ()), "state end", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    covered, free = ("after", "before") if comes else ("before", "after")
    check.equal("a place that another arm covers is red", ChosenPlace(run[covered]).looks, "red")
    check.equal("... and green while that arm is away, with the mouse at rest all the time", ChosenPlace(run[free]).looks, "free")
    end = run["end"]
    check.equal("the thing is still held, and a click on red changes nothing", (end["grab"], end["grab_at_work"], ChosenPlace(end).looks.removeprefix("looks_")), ("holding", "0", "red" if comes else "free"))


def sees_the_tied_arm_leave(check, root, port): sees_what_moves(check, root, port, "tied-leaves", moving=ONE)
def sees_the_tied_arm_come(check, root, port): sees_what_moves(check, root, port, "tied-comes", moving=ONE, comes=True, place=(14, 13, TABLE_TOP_CM))


def tinted_spots(picture: ViewPicture, color: int) -> set:
    return {
        (i // 3, y) for y, row in enumerate(picture.rows) for i in range(0, 3 * picture.width, 3)
        if row[i + color] > 30 + max(row[i + (color + 1) % 3], row[i + (color + 2) % 3])
    }


def is_seen(check, root, port):
    folder, opened = begin_world(root, "seen", [block_xml("a", 0.15, -0.14)])
    run = simulate(folder, port, [
        *opened, *LOOK_FROM_HOME, *PLAY, *grab("a"), *SLOWLY, "click-on a", "wait 0.1", "click-on Let go",
        *POINT_AT_THE_SKY, *WAIT_UNTIL_CHECKED, "shot nowhere", *point_at(RED, "red"), "shot red", *point_at(GREEN, "green"), "shot green",
        "press-there", "wait-for grab carrying 5", "wait 0.3", "shot carried",
        "click-on Toolbox", "wait 0.1", "click-on Box", "wait 0.2", "point-at 20 -16 3.03", "wait 0.2", "shot both", "key esc", "wait 0.1",
        "click-on Speed", "click-on 1×", WAIT_UNTIL_LET_GO, "wait 0.5", "shot down", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    least = 200
    red, green = (
        {
            name: tinted_spots(ViewPicture(folder / f"{name}.png", run["green"]), color)
            for name in ("nowhere", "red", "green", "carried", "both", "down")
        } for color in (0, 1)
    )
    new = lambda spots, name: spots[name] - spots["nowhere"]
    place = new(green, "green")
    sizes = {name: (len(new(red, name)), len(new(green, name)), len(new(green, name) & place)) for name in green}
    check("a place it can't go to is drawn in red", len(new(red, "red")) > least and len(new(green, "red")) < least, sizes)
    check("a place it can go to is drawn in green", len(place) > least and len(new(red, "green")) < least, sizes)
    check("... and stays so while the arm carries it there", len(green["carried"] & place) > least, sizes)
    check(
        "... also beside a new thing in the hand, and both are seen",
        len(green["both"] & place) > least and len(new(green, "both") - place) > least, sizes,
    )
    check("... until it stands there", len(new(green, "down")) < least, sizes)


GREEN, RED = (20, 16, TABLE_TOP_CM), (34, -18, TABLE_TOP_CM)
PRESS_PLAY_FIRST = "Press Play first."
SLOWLY = ["click-on Speed", "click-on ¼×", "wait 0.1"]


class Moment:
    def __init__(self, doing="nothing", is_paused=False, points="nowhere", is_marked=False, is_off=True, says=""):
        self.doing, self.is_paused, self.points, self.is_marked = doing, is_paused, points, is_marked
        self.is_off, self.says = is_off and doing == "nothing", says

    def but(self, **changes): return Moment(**{**vars(self), "says": "", **changes})

    def key(self): return (self.doing, self.is_paused, self.points if self.doing == "choosing" else "", self.is_marked, self.is_off)

    def ways_on(self) -> dict:
        if self.doing == "nothing": return {"grab": self.but(doing="holding", is_paused=False)} if self.is_off else {"reset": self.but(is_off=True)}
        pauses = {"play": self.but(is_paused=False)} if self.is_paused else {"pause": self.but(is_paused=True)}
        always = {
            **pauses, "r": self.but(), "look from the wrist and back": self.but(),
            "reset": self.but(doing="nothing", is_marked=False, is_off=True),
        }
        says_play = self.but(says=PRESS_PLAY_FIRST)
        if self.doing == "holding":
            return {**always, "esc": self.but(), "enter": self.but(), "let go": says_play if self.is_paused else self.but(doing="choosing")}
        if self.doing == "carrying":
            ways = {**always, "esc": self.but(), "enter": self.but(), "stop": self.but(doing="holding", is_marked=False)}
            return ways if self.is_paused else {**ways, "arrive": self.but(doing="nothing", is_marked=False)}
        right_here = says_play if self.is_paused else self.but(doing="carrying")
        ways = {
            **always, "esc": self.but(doing="holding"), "let go": self.but(doing="holding"), "enter": right_here,
            "point at green": self.but(points="green"), "point at red": self.but(points="red"),
            "point nowhere": self.but(points="nowhere"),
        }
        there = says_play if self.is_paused else self.but(doing="carrying", is_marked=True)
        return {**ways, **({"click": there} if self.points == "green" else {"click": self.but()} if self.points == "red" else {})}


STEPS = {
    "grab": [
        "click-on Speed", "click-on 1×", *PLAY, "click-on a", "wait 0.1", "click-on Grab", WAIT_UNTIL_HELD,
        "click-on SO-101", "wait 0.1", "slide Shoulder lift 0.25", *WAIT_UNTIL_ARM_ARRIVES, "wait 0.5", "click-on a", "wait 0.1", *SLOWLY,
    ],
    "play": ["click-on Play physics"], "pause": ["click-on Pause physics"], "reset": ["click-on Reset", "wait 0.1"],
    "r": ["key r"], "esc": ["key esc", "wait 0.1", "click-on a"], "enter": ["key enter"], "stop": [
        "click-on Stop grabbing", "wait 0.1", "click-on Speed", "click-on 1×", "wait 1", *SLOWLY,
    ],
    "let go": ["click-on Let go"], "arrive": ["click-on Speed", "click-on 1×", WAIT_UNTIL_LET_GO], "click": CLICK,
    "look from the wrist and back": [
        "key 5", "wait 0.1", "wait-for gliding 0 5", *LOOK_FROM_HOME,
    ],
    "point nowhere": POINT_AT_THE_SKY,
    "point at green": ["point-at {} {} {}".format(*GREEN)], "point at red": ["point-at {} {} {}".format(*RED)],
}


def orders(length: int, may_begin=lambda _: True) -> list:
    reached, ahead, all_orders = {}, [Moment()], {}
    while ahead:
        now = ahead.pop()
        if now.key() in reached: continue
        reached[now.key()] = now
        ahead += now.ways_on().values()

    def go_on(begin, now, actions):
        if len(actions) == length:
            all_orders[(begin.key(), *actions)] = None
            return
        for action, after in now.ways_on().items(): go_on(begin, after, (*actions, action))

    for begin in reached.values():
        if may_begin(begin): go_on(begin, begin, ())
    return list(all_orders)


def shortest_way(begin: Moment, is_there) -> list:
    ahead, seen = [(begin, [])], set()
    while ahead:
        now, actions = ahead.pop(0)
        if is_there(now): return actions
        if now.key() in seen: continue
        seen.add(now.key())
        ahead += [(after, [*actions, action]) for action, after in now.ways_on().items()]
    raise LookupError("no way there")


def walk_through(wanted: list) -> list:
    now, left, walk = Moment(), dict.fromkeys(wanted), []

    def do(action):
        nonlocal now
        now = now.ways_on()[action]
        walk.append((action, now))

    while left:
        begins = {order[0] for order in left}
        for action in shortest_way(now, lambda moment: moment.key() in begins): do(action)
        order = next(order for order in left if order[0] == now.key())
        for action in order[1:]: do(action)
        done = [(before.key(), *(action for action, _ in walk[i:i + len(order) - 1]))
                for i, before in enumerate([Moment(), *(after for _, after in walk)])]
        for each in done: left.pop(each, None)
    return walk


WHILE_IT_CARRIES = {"lifting", "carrying", "turning down", "putting down", "opening", "leaving"}


def is_at(place: tuple, words: str) -> bool:
    return bool(words) and math.dist([float(word) for word in words.split()], place) < 0.2


def follows(check, root, port, name: str, wanted: list, timeout=120):
    folder, opened = begin_world(root, name, [block_xml("a", 0.15, -0.14)])
    walk = walk_through(wanted)
    run = simulate(folder, port, [
        *opened, *LOOK_FROM_HOME,
        *(step for n, (action, _) in enumerate(walk) for step in (*STEPS[action], "wait 0.12", f"state {n}")),
        "quit",
    ], STUDIO_STYLE, timeout=timeout)
    check.ran_clean(run)
    check.equal(f"{name}: there is a state after each action", sum(str(n) in run.states for n in range(len(walk))), len(walk))
    wrong, before = [], None
    for n, (action, should) in enumerate(walk):
        if str(n) not in run.states: break
        state = run[str(n)]
        chosen, is_playing = ChosenPlace(state), not should.is_paused
        looks = {"green": "free", "red": "red", "nowhere": "hidden"}[should.points] if should.doing == "choosing" else "none"
        saw = {
            "doing": ("carrying" if state["grab"] in WHILE_IT_CARRIES else state["grab"]) if state["grab_at_work"] == "1" else "choosing" if state["letting_go"] else state["grab"],
            "looks": chosen.looks.removeprefix("looks_"), "is_marked": is_at(GREEN, state["marked_place"]),
            "physics": state["physics"], "says": state["status"] if should.says else "",
            "goes back": action != "reset" and before is not None and physics_seconds(state) < physics_seconds(before),
        }
        expected = {
            "doing": {"holding": "holding", "nothing": "nothing"}.get(should.doing, should.doing), "looks": looks, "is_marked": should.is_marked,
            "physics": "off" if should.is_off else "playing" if is_playing else "paused", "says": should.says, "goes back": False,
        }
        if saw != expected:
            wrong.append(([each for each, _ in walk[max(0, n - 3):n + 1]], {key: (saw[key], expected[key]) for key in saw if saw[key] != expected[key]}))
        before = state
    check(f"{name}: after each of {len(walk)} actions it does what it should", not wrong, wrong[:4])
    state_after(check, run)


def every_action_while(doing: str, is_paused: bool):
    def scenario(check, root, port):
        follows(check, root, port, scenario.__name__, orders(1, lambda moment: (moment.doing, moment.is_paused) == (doing, is_paused)))

    scenario.__name__ = f"every_action_while_{doing}{'_paused' if is_paused else ''}"
    return scenario


SCENARIOS = [
    brings_it_there, says_why_not, turns_and_ends_by_itself, turns_on_from_the_checked_turn, goes_beside_what_would_not_carry_it, lets_go_right_here, slips, stays_off_the_real_arm, ends_with_what_else_is_done,
    keeps_off_it_after_keep, keeps_off_it_after_a_recording, keeps_off_it_when_the_pose_comes_back, keeps_off_it_where_a_recording_was_kept,
    asks_for_a_slider_in_older_worlds, knows_the_pose_it_begins_at, keeps_off_it_if_a_slider_waits_for_the_recording, keeps_off_it_after_a_slider_came_back,
    keeps_off_it_after_following_the_arm, keeps_off_it_where_screen_playback_stopped,
    keeps_off_it_after_keep_while_following, knows_whose_samples_come, keeps_off_it_after_a_typed_pose, *(every_two_actions_from(first) for first in (*Posed().ways_on(), "undo")),
    another_arm_is_chosen, sees_what_moves, sees_the_tied_arm_leave, sees_the_tied_arm_come, is_seen,
    *(every_action_while(doing, is_paused) for doing in ("holding", "choosing", "carrying") for is_paused in (False, True)),
]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "letting-go"))
