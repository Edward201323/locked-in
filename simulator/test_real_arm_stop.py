#!/usr/bin/env python3

import collections
import itertools
import math
import os
import pathlib
import re
import sys
import threading
import time

from menu_state import RAIL_WIDTH_POINTS, ShownText, menu_says, menu_texts, numbers
from menu_steps import (
    JOINT_NAMES, OPEN_REAL_ARM_SECTION, PICK_ARM, TICK_REAL_ARM, WAIT_FOR_ARM_SCRIPT, WAIT_FOR_FILES,
    WAIT_UNTIL_ARM_ARRIVES, play_recording,
)
from scene_files import ARM_XML, open_and_wait, part_xml, places, write_scene
from simulator_run import (
    STREAMER, STUDIO_STYLE, Run, chosen_scenarios, make_folder, move_recordings_to_world, run_in_turns, simulate,
)
from test_openables import WIDE_TABLE_XML
from test_play_arm import (
    ARM_BASE_METRES, OPEN_GRIPPER, REST_DEGREES, SHUT_GRIPPER, box_xml, pose_in_degrees, samples_through_poses,
    set_sliders, with_gripper,
)

ANCHORED_ARM_XML = ARM_XML.replace("/>", ' anchored="true"/>')
USUAL = (ANCHORED_ARM_XML, WIDE_TABLE_XML)
POST_XML = part_xml("post", "box", (0.04, 0.04, 0.3), (0.2, 0.12, ARM_BASE_METRES), anchored=True)
BLOCK_XML = box_xml("block", (0.03,) * 3, (0.24, 0))
AHEAD, BEHIND_THE_POST, AWAY_FROM_THE_POST = ([pan, 0, 20, 75, 0, SHUT_GRIPPER] for pan in (0, -70, 70))
ABOVE_THE_BLOCK = [-0.0893, -3.0054, 23.3584, 79.2474, -13, OPEN_GRIPPER]
AROUND_THE_BLOCK = [-0.0893, 16.8679, 27.8563, 64.8762, -13, OPEN_GRIPPER]
INTO_IT = samples_through_poses((2.0, AHEAD), (2.0, BEHIND_THE_POST), (1.0, BEHIND_THE_POST))
PAST_IT = samples_through_poses((2.0, AHEAD), (2.0, AWAY_FROM_THE_POST), (1.0, AWAY_FROM_THE_POST))
TO_ITS_LEFT, FARTHER_LEFT = ([pan, 0, 20, 75, 0, SHUT_GRIPPER] for pan in (-60, -90))
FROM_AFAR = samples_through_poses((0.5, TO_ITS_LEFT), (0.5, TO_ITS_LEFT), (2.0, FARTHER_LEFT), (0.5, FARTHER_LEFT))[50:]
CAN_SIZE = (0.03, 0.03, 0.12)
CANS = {"first can": (0.153, 0.129), "second can": (0.068, 0.188), "third can": (0.096, 0.115)}
HIT_WHEN = {"first can": "On the way to the start, after ", "second can": "After ", "third can": "On the way home, after "}
MOVES_THE_REAL_ARM = ("play_on_arm.py", "drive_arm.py")
NEVER_ANSWERS_FOR_PAST_IT = """#!{python}
import runpy, sys
if "past it" in sys.argv[1]: sys.stdin.read()
sys.path[0] = {streamer!r}
runpy.run_path({streamer!r} + "/would_stop.py", run_name="__main__")
"""
TELLS_WHEN_IT_BEGINS = """#!{python}
import os, pathlib, runpy, sys
(pathlib.Path(__file__).parent / f"tried {{os.getpid()}}").touch()
sys.path[0] = {streamer!r}
runpy.run_path({streamer!r} + "/would_stop.py", run_name="__main__")
"""
GET_THE_ANSWER = ["wait 0.1", "wait-for looks_for_stop 0 60", "wait 0.1"]
SHOW_IT = ["click-on Show where it stops", "wait-for recorded_world real_arm_trial 10", "wait 0.1"]
PARTS_OF_THE_WALK = 6
CLOSE_IT = ["click-on Reset", "wait 0.1"]
NONE_FOUND = "No stop found in the simulator."
STOPS_AT = re.compile(r"The real arm would stop here after (\d+\.\d) s: (.+) is (\d+) degrees behind its goal\.")


def make_world(root: pathlib.Path, name: str, parts: list, recordings: dict) -> pathlib.Path:
    folder = make_folder(root, name, recordings)
    write_scene(folder, name, parts, usual=USUAL)
    move_recordings_to_world(folder, name)
    for script in MOVES_THE_REAL_ARM:
        file = folder / "streamer" / script
        interpreter, program = file.read_text().split("\n", 1)
        file.write_text(f"{interpreter}\nopen(__file__ + '.begun', 'w').close()\n{program}")
    return folder


def said_in_menu(state: dict) -> str:
    rail = numbers(state, "window")[0] - RAIL_WIDTH_POINTS
    return " ".join(text.words for text in sorted(menu_texts(state), key=lambda text: (text.top, text.left)) if text.left < rail)


def collisions_in(state: dict) -> list[str]:
    return [words for words in state["collisions"].split("|") if words]


def cans_xml(names=tuple(CANS)) -> list[str]:
    return [part_xml(name, "box", CAN_SIZE, (*CANS[name], ARM_BASE_METRES)) for name in names]


def show_collision(words: str) -> list[str]:
    return [f"click-on {words}", "wait-for recorded_world collision 10", "wait 0.1"]


def everything_written(state: dict) -> list: return [ShownText(words) for words in state["texts"].split("|") if words]


def beside(state: dict, words: str) -> str:
    rows = [text.top for text in menu_texts(state) if text.words == words]
    return " ".join(text.words for text in menu_texts(state) if text.words != words and any(abs(text.top - top) < 5 for top in rows))


def check_no_motor_starts(check, run) -> None:
    begun = [file.name for file in (run.folder / "streamer").glob("*.begun")]
    check("no motor is switched on, and no program for the real arm starts", not begun and all(state["motors_on"] == "0" for state in run.states.values()), begun)


def check_the_real_arm_is_left_alone(check, run) -> None:
    check_no_motor_starts(check, run)
    told = " ".join(said_in_menu(state) + state["status"] for state in run.states.values()).lower()
    check("nowhere it says that anything is safe", not re.search(r"\bsafe", told))


def warns_and_shows_the_moment(check, root, port):
    folder = make_world(root, "post", [POST_XML], {"into it": INTO_IT, "past it": PAST_IT})
    files = lambda: {file: file.read_bytes() for place in ("scenes/post", "streamer") for file in (folder / place).rglob("*.*")}
    before = files()
    run = simulate(folder, port, [
        *open_and_wait("post"), *PICK_ARM, "state untouched", *play_recording("into it"), *GET_THE_ANSWER, "state warns",
        *SHOW_IT, "state shown", "wait 0.5", "state shown_later", *CLOSE_IT, "state closed",
        "click-on past it", *GET_THE_ANSWER, "state past_it",
        "click-on into it", *GET_THE_ANSWER, "click-on post", "click-on Delete", *PICK_ARM, *GET_THE_ANSWER, "state without_post",
        "click-on Undo", *PICK_ARM, *GET_THE_ANSWER, "state post_is_back",
        "click-on Workspace", "click-on into it", "click-on Replay", "wait-for recorded_world replay 10",
        "click-on SO-101", "wait 0.1", *SHOW_IT, *CLOSE_IT, *PICK_ARM, *GET_THE_ANSWER, "click-on Delete", "wait 0.1", "state without_arm",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    warns, shown = run["warns"], run["shown"]
    words = STOPS_AT.fullmatch(warns["stop_words"])
    check("it says when the real arm would stop, and why", words and words[2] == "shoulder pan" and 2.5 < float(words[1]) < 4.5, warns["stop_words"])
    check("... beside the recording", warns["stop_words"] in said_in_menu(warns), said_in_menu(warns))
    check("... and that no real grip was measured", "The real grip was never measured." in said_in_menu(warns), said_in_menu(warns))
    asked_for = min(INTO_IT, key=lambda sample: abs(sample[0] - 1000 - float(words[1])))[1][0] * 57.29578
    lag = abs(pose_in_degrees(shown)[0] - asked_for)
    check("the click shows the arm as far behind as it says", abs(lag - float(words[3])) < 3, (lag, words[3]))
    check("... and nothing moves on", shown["physics"] == "paused" and pose_in_degrees(shown) == pose_in_degrees(run["shown_later"]), shown["physics"])
    check.equal("closing it brings the world back", places(run["closed"]), places(run["untouched"]))
    check.equal(
        "only the recording that goes into the post stops, and only while the post is there",
        [run[name]["stop_check"] for name in ("warns", "past_it", "without_post", "post_is_back")],
        ["stops", "plays", "plays", "stops"],
    )
    check.equal("without an arm nothing is tried", (run["without_arm"]["stop_check"], run["without_arm"]["looks_for_stop"]), ("none", "0"))
    nothing_found = said_in_menu(run["past_it"])
    check("without a stop it says no more than that none was found", NONE_FOUND in nothing_found, nothing_found)
    check.equal("the files of the world are as before", files() == before, True)
    check_the_real_arm_is_left_alone(check, run)


def each_collision_on_the_way_is_told_and_shown(check, root, port):
    folder = make_world(root, "cans", cans_xml(), {"from afar": FROM_AFAR})
    begin = [*open_and_wait("cans"), *PICK_ARM, "state untouched", *play_recording("from afar"), *GET_THE_ANSWER, "state told"]
    first_run = simulate(folder, port, [*begin, "quit"], STUDIO_STYLE)
    check.ran_clean(first_run)
    each = collisions_in(first_run["told"])
    can_in = lambda words: next(can for can in CANS if can in words)
    cans = [can_in(words) for words in each]
    check.equal("the three cans are told in the order the arm hits them", list(dict.fromkeys(cans)), list(CANS))
    check("... each once for a part of the arm", len(set(words.split(", ")[-1] for words in each)) == len(each), each)
    told = [each[cans.index(can)] for can in dict.fromkeys(cans)]
    check("... each on its part of the way", all(words.startswith(when) for words, when in zip(told, HIT_WHEN.values())), told)
    check("... and that is beside the recording", told and told[0] in said_in_menu(first_run["told"]) and f"{len(each)} collisions found" in said_in_menu(first_run["told"]), said_in_menu(first_run["told"]))
    check.equal("... without a stop", first_run["told"]["stop_check"], "plays")
    if len(told) != len(CANS): return
    looks = range(4)
    run = simulate(folder, port, [
        *begin,
        *(step for n, words in enumerate(told) for step in (*show_collision(words), f"state shown_{n}", "wait 0.3", f"state later_{n}", *CLOSE_IT, f"state closed_{n}", *PICK_ARM)),
        *(step for n, words in enumerate(told) for step in (*show_collision(words), f"state next_{n}")), *CLOSE_IT, "state closed_after_all", *PICK_ARM,
        *show_collision(told[1]), "key space", "wait 0.1", "wait-for physics paused 30", "state plays_on", *CLOSE_IT, *PICK_ARM,
        "click-on second can", "click-on Delete", *PICK_ARM, *(step for n in looks for step in (f"state look_{n}", "wait 0.05")), *GET_THE_ANSWER, "state without_second",
        "click-on first can", "click-on Delete", "click-on third can", "click-on Delete", *PICK_ARM, *GET_THE_ANSWER, "state without_any", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for n, (can, words) in enumerate(zip(CANS, told)):
        shown, later = run[f"shown_{n}"], run[f"later_{n}"]
        stood, stands = (places(run[name])[can] for name in ("untouched", f"shown_{n}"))
        check(f"the click shows the {can} where the arm meets it", math.dist((stood.x, stood.y, stood.z), (stands.x, stands.y, stands.z)) < 0.003, (stood.words, stands.words))
        check("... with the arm there", pose_in_degrees(shown) != pose_in_degrees(run["untouched"]), pose_in_degrees(shown))
        check("... and nothing moves on", shown["physics"] == "paused" and shown["physics_seconds"] == later["physics_seconds"], (shown["physics"], shown["physics_seconds"], later["physics_seconds"]))
        check("... and says what it is", words in said_in_menu(shown) + shown["status"], said_in_menu(shown))
        check.equal("... and marks what gets hit in the Explorer", beside(shown, "gets hit"), can)
        clock = "{}:{:02}".format(*divmod(int(float(shown["physics_seconds"])), 60))
        check("... and says what the time bar says", f"That is {clock} on the time bar." in said_in_menu(shown) and clock in [text.words for text in everything_written(shown)], (clock, said_in_menu(shown)))
        check.equal("closing it brings the world back", places(run[f"closed_{n}"]), places(run["untouched"]))
        check.equal("from one moment a click leads to the next", (beside(run[f"next_{n}"], "gets hit"), run[f"next_{n}"]["physics_seconds"]), (can, shown["physics_seconds"]))
    check.equal("... and closing the last one brings the world back", places(run["closed_after_all"]), places(run["untouched"]))
    said = [float(re.search(r"after (\d+\.\d) s", words, re.IGNORECASE)[1]) for words in told]
    at = [float(run[f"shown_{n}"]["physics_seconds"]) for n in looks[:3]]
    begins, ends = ((FROM_AFAR[n][0] - 1000) for n in (0, -1))
    pan_then = math.degrees(min(FROM_AFAR, key=lambda sample: abs(sample[0] - 1000 - begins - said[1]))[1][0])
    check("the seconds count from rest", abs(at[0] - said[0]) < 0.06, (at[0], said[0]))
    check("... in the recording they are its own", abs(pose_in_degrees(run["shown_1"])[0] - pan_then) < 2, (pose_in_degrees(run["shown_1"])[0], pan_then))
    check("... and on the way home they count from the end of the recording", abs(at[2] - at[1] - (ends - begins - said[1] + said[2])) < 0.2, (at, said, ends - begins))
    fell = places(run["plays_on"])["second can"]
    check("Play goes on from there, and the can falls", fell.z < places(run["untouched"])["second can"].z - 0.02, fell.words)
    wrong = [run[f"look_{n}"]["collisions"] for n in looks if "second can" in run[f"look_{n}"]["collisions"]]
    check("with a can taken away its collision is never told again", not wrong, wrong)
    check("... and the other two still are", {can_in(words) for words in collisions_in(run["without_second"])} == {"first can", "third can"}, run["without_second"]["collisions"])
    check("with nothing in the way none is told", run["without_any"]["stop_check"] == "plays" and not collisions_in(run["without_any"]) and "No collision found" in said_in_menu(run["without_any"]), said_in_menu(run["without_any"]))
    check_the_real_arm_is_left_alone(check, run)


def the_question_before_the_motors_tells_the_collisions(check, root, port):
    folder = make_world(root, "asked cans", cans_xml(), {"from afar": FROM_AFAR})
    run = simulate(folder, port, [
        *open_and_wait("asked cans"), *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM,
        *play_recording("from afar"), *GET_THE_ANSWER, "click-on Play physics", "wait 0.1", "state asked", "click-on Cancel", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    asked, told = run["asked"], collisions_in(run["asked"])
    check("the question says how many collisions there are, and the first", told and asked["status"].startswith(f"{len(told)} collisions found. The first: {told[0]} The real arm goes stiff, "), asked["status"])
    check_the_real_arm_is_left_alone(check, run)


def the_question_fits_a_small_window(check, root, port):
    things = [POST_XML, *cans_xml()]
    folder = make_world(root, "small", things, {"into it": INTO_IT, "from afar": FROM_AFAR})
    button = "Switch the motors on and play"
    for name, width in itertools.product(("into it", "from afar"), (400, 700)):
        run = simulate(folder, port, [
            *open_and_wait("small"), *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM,
            *play_recording(name), *GET_THE_ANSWER, "click-on Play physics", "wait 0.1", "state asked", "key tab", "wait 0.3", "state menu_hidden",
            "key tab", "wait 0.3", "click-on Cancel", "quit",
        ], [*STUDIO_STYLE, "--size", width, 300])
        check.ran_clean(run)
        check(f"{name}: the arm would hit something, or this checks nothing", collisions_in(run["asked"]), run["asked"]["status"])
        for state in ("asked", "menu_hidden"):
            where = [(text.top, text.bottom) for text in everything_written(run[state]) if text.words == button]
            check(f"... and the button is in the window {width} wide, {state}", len(where) == 1 and where[0][0] >= 0 and where[0][1] <= 300, (where, run[state]["status"]))
        check_the_real_arm_is_left_alone(check, run)


def a_press_counts_only_where_the_button_was(check, root, port):
    button, name = "Switch the motors on and play", "Moving between shelves"
    folder = make_world(root, "long", [POST_XML, *cans_xml()], {name: INTO_IT})
    run = simulate(folder, port, [
        *open_and_wait("long"), *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, *play_recording(name), *GET_THE_ANSWER,
        "click-on Play physics", "wait 0.1", "key tab", "wait 0.3", "state cut_off",
        "click 164 294", "wait 0.3", "state pressed_cut_off",
        "click 164 268 tab", "wait 0.3", "state pressed_as_it_came",
        "click 164 268", "wait 0.3", "state pressed", "quit",
    ], [*STUDIO_STYLE, "--size", 400, 300])
    check.ran_clean(run)
    where = {state: [(text.top, text.bottom) for text in everything_written(run[state]) if text.words == button] for state in run.states}
    check("the button is cut off below, or this checks nothing", where["cut_off"] and where["cut_off"][0][0] < 300 < where["cut_off"][0][1], where)
    came = where["pressed_as_it_came"]
    check("... and whole again in the open menu, under the press", came and came[0][0] < 268 < came[0][1] <= 300, where)
    motors = {state: run[state]["motors_on"] for state in run.states}
    check.equal("only a press on a button that was there before starts the arm",
                motors, {"cut_off": "0", "pressed_cut_off": "0", "pressed_as_it_came": "0", "pressed": "1"})


def a_press_waits_until_another_question_is_gone(check, root, port):
    button = "Switch the motors on"
    folder = make_world(root, "leaving", [POST_XML], {})
    run = simulate(folder, port, [
        *open_and_wait("leaving"), *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, "click-on + Box", "key enter", "click-on SO-101", "wait 0.1",
        "slide Elbow 0.45", "wait 0.3", "state asked", "close", "wait 0.5", "state leaves",
        "click 700 261 esc", "wait 0.3", "state pressed_as_it_came", "click 700 261", "wait 0.3", "state pressed", "quit",
    ], [*STUDIO_STYLE, "--size", 960, 600])
    check.ran_clean(run)
    where = {state: [(text.top, text.bottom) for text in everything_written(run[state]) if text.words == button] for state in run.states}
    for state in ("asked", "pressed_as_it_came"):
        check(f"{state}: the button is under the press, or this checks nothing", where[state] and where[state][0][0] < 261 < where[state][0][1], where)
    check("... and another question hid it in between", not where["leaves"] and "quit" in run["leaves"]["status"], run["leaves"]["status"])
    motors = {state: run[state]["motors_on"] for state in run.states}
    check.equal("only the second press starts the arm", motors, {"asked": "0", "leaves": "0", "pressed_as_it_came": "0", "pressed": "1"})


def the_question_before_the_motors_tells_it(check, root, port):
    folder = make_world(root, "asked", [POST_XML], {"into it": INTO_IT, "past it": PAST_IT})
    run = simulate(folder, port, [
        *open_and_wait("asked"), *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM,
        *play_recording("into it"), *GET_THE_ANSWER, "click-on Play physics", "wait 0.1", "state asked_into_it", "click-on Cancel",
        *play_recording("past it"), *GET_THE_ANSWER, "click-on Play physics", "wait 0.1", "state asked_past_it", "click-on Cancel",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    into_it, past_it = run["asked_into_it"], run["asked_past_it"]
    check.equal("Play asks as ever", (into_it["page"], past_it["page"]), ("ConfirmArmPlayback",) * 2)
    check("the question begins with the stop", STOPS_AT.fullmatch(into_it["stop_words"]) and into_it["status"].startswith(into_it["stop_words"] + " ") and "The real arm goes stiff, " in into_it["status"] and "unknown" not in into_it["status"] + past_it["status"], into_it["status"])
    check("... and is as ever without one", past_it["status"].startswith("The real arm goes stiff, "), past_it["status"])
    check_the_real_arm_is_left_alone(check, run)


def recorded_with_sliders(check, root, port, name: str, thing: str, part: str, *poses) -> Run:
    folder = make_world(root, name, [part], {"past it": PAST_IT})
    begin = [*open_and_wait(name), *PICK_ARM, "click-on Sliders", "wait 0.1"]
    ready = simulate(folder, port, [*begin, "state ready", "quit"], STUDIO_STYLE)["ready"]
    unfolded = [poses[0][0], REST_DEGREES[1], *poses[0][2:]]
    moves = [step for before, pose in zip((REST_DEGREES, unfolded, *poses), (unfolded, *poses)) for step in set_sliders(ready, before, pose)]
    run = simulate(folder, port, [
        *begin, "click-on Record the world", "wait-for physics playing 20", "wait 0.3", *moves, "wait 1", "key space", "wait 0.6", "state saved",
        "click-on Reset", "wait 0.1", f"click-on {thing}", "click-on Delete", *PICK_ARM,
        *play_recording("take-01"), *GET_THE_ANSWER, "state answered", "quit",
    ], STUDIO_STYLE, timeout=150)
    check.ran_clean(run)
    check_the_real_arm_is_left_alone(check, run)
    return run


def the_question_does_not_wait_for_the_answer(check, root, port):
    folder = make_world(root, "asked early", [POST_XML], {"past it": PAST_IT})
    (folder / "streamer" / "would_stop.py").write_text(NEVER_ANSWERS_FOR_PAST_IT.format(python=sys.executable, streamer=str(STREAMER)))
    run = simulate(folder, port, [
        *open_and_wait("asked early"), *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, *play_recording("past it"),
        "click-on Play physics", "wait 0.1", "state asked", "click-on Cancel", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    asked = run["asked"]
    check("the question comes at once, and says that a stop is not ruled out yet", asked["page"] == "ConfirmArmPlayback" and "Stops and collisions are unknown." in asked["status"], asked["status"])
    check_the_real_arm_is_left_alone(check, run)


def sliders_drag_the_arm_into_a_post(check, root, port):
    recorded = recorded_with_sliders(check, root, port, "by sliders", "post", POST_XML, AHEAD, BEHIND_THE_POST)
    answered = recorded["answered"]
    check("a recording made with the sliders warns too", answered["stop_check"] == "stops" and "shoulder pan" in answered["stop_words"], answered["stop_words"])
    nowhere = dict.fromkeys(("TMPDIR", "TMP", "TEMP"), str(recorded.folder / "no such folder"))
    run = simulate(recorded.folder, port, [*open_and_wait("by sliders"), *PICK_ARM, *play_recording("take-01"), *GET_THE_ANSWER, "state tried", "quit"], STUDIO_STYLE, environment=nowhere)
    check.ran_clean(run)
    check("without a place for its world it does not look for ever", re.search("Not checked for|would stop here", said_in_menu(run["tried"])), said_in_menu(run["tried"]))


def sliders_drag_the_jaw_shut_on_a_block(check, root, port):
    recorded = recorded_with_sliders(check, root, port, "by jaw", "block", BLOCK_XML, ABOVE_THE_BLOCK, AROUND_THE_BLOCK, with_gripper(AROUND_THE_BLOCK, SHUT_GRIPPER))
    held_open = pose_in_degrees(recorded["saved"])[-1] - SHUT_GRIPPER
    check("the block held the jaw open", held_open > 0.1, held_open)
    check("a jaw that holds something is no stop", recorded["answered"]["stop_check"] == "plays", recorded["answered"]["stop_words"])


def nobody_waits_for_an_old_trial(check, root, port):
    folder = make_world(root, "hurry", [POST_XML], {"into it": INTO_IT, "past it": PAST_IT})
    (folder / "streamer" / "would_stop.py").write_text(NEVER_ANSWERS_FOR_PAST_IT.format(python=sys.executable, streamer=str(STREAMER)))
    held = [*play_recording("past it"), "wait-for tries_recording 1 20", "wait 1"]
    looks = range(6)
    run = simulate(folder, port, [
        *open_and_wait("hurry"), *PICK_ARM, *held, "state waits",
        "click-on into it", *(step for n in looks for step in (f"state look_{n}", "wait 0.05")), "wait-for stop_check stops 20", "state answered",
        *held, "state last", "quit",
    ], STUDIO_STYLE)
    ended_after = time.time() - (folder / "states" / "last.txt").stat().st_mtime
    check.ran_clean(run)
    check.equal("the trial of the recording picked before had not ended", (run["waits"]["tries_recording"], run["last"]["tries_recording"]), ("1", "1"))
    wrong = [run[f"look_{n}"]["stop_check"] for n in looks if run[f"look_{n}"]["stop_check"] not in ("none", "stops")]
    check("the recording picked next never gets its answer", not wrong, wrong)
    check.equal("... and gets its own", run["answered"]["stop_check"], "stops")
    check("quitting does not wait for a trial", ended_after < 15, f"{ended_after:.1f} s")


def a_replayed_world_does_not_borrow_the_answer(check, root, port):
    folder = make_world(root, "borrowed", [POST_XML], {"into it": INTO_IT, "past it": PAST_IT})
    recordings = folder / "scenes" / "borrowed" / "recordings"
    once_there_is(folder / "states" / "plays.txt", lambda: os.replace(recordings / "into it.txt", recordings / "past it.txt"))
    replay = [
        "click-on Workspace", "click-on take-01", "click-on Replay", "wait-for recorded_world replay 10", "click-on SO-101", "wait 0.1",
    ]
    run = simulate(folder, port, [
        *open_and_wait("borrowed"), *PICK_ARM, *play_recording("past it"), "click-on Record the world",
        "wait-for physics playing 20", "wait 1", "key space", "wait 0.6", "click-on Reset", "wait 0.1",
        *PICK_ARM, *play_recording("into it"), *GET_THE_ANSWER, "state warns", *replay, "state replayed", *CLOSE_IT,
        "click-on post", "click-on Delete", *PICK_ARM, *play_recording("into it"), "click-on Record the world", "wait-for physics playing 20", "wait 1", "key space", "wait 0.6",
        "click-on Reset", "wait 0.1", "click-on Undo", "wait 0.1", *PICK_ARM, *GET_THE_ANSWER, "state warns_again",
        *(step.replace("take-01", "take-02") for step in replay), "state replayed_without_post", *CLOSE_IT,
        *PICK_ARM, *GET_THE_ANSWER, "click-on Workspace", "click-on into it", "click-on Replay", "wait-for recorded_world replay 10", "click-on SO-101", "wait 0.1", "state post_still_there", *CLOSE_IT,
        "click-on post", "click-on Delete", "click-on Workspace", "click-on into it", "click-on Replay", "wait-for recorded_world replay 10", "click-on SO-101", "wait 0.1", "state post_just_deleted", *CLOSE_IT,
        "click-on Undo", "wait 0.1",
        *PICK_ARM, *play_recording("past it"), *GET_THE_ANSWER, *replay, "state plays", "wait-for stop_check none 20", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    shows_past_it = "past it" in said_in_menu(run["replayed"])
    check("the warning is there for the picked recording", "would stop here" in said_in_menu(run["warns"]), said_in_menu(run["warns"]))
    check("... and not in a replay where the arm plays another one", shows_past_it and "would stop here" not in said_in_menu(run["replayed"]), said_in_menu(run["replayed"]))
    its_words = [said_in_menu(run[state]) for state in ("warns_again", "replayed_without_post")]
    check("nor in a replay of a world where the same recording meets nothing", "into it" in its_words[1] and ["would stop here" in words or "collision" in words for words in its_words] == [True, False], its_words)
    its_words = [said_in_menu(run[state]) for state in ("post_still_there", "post_just_deleted")]
    check("nor in a replay right after the post was deleted", all("As the real arm" in words for words in its_words) and ["would stop here" in words or "collision" in words for words in its_words] == [True, False], its_words)
    check.equal("... until the file is another one", run["plays"]["stop_check"], "plays")


def once_there_is(state: pathlib.Path, do) -> None:
    def watch():
        while not state.exists(): time.sleep(0.05)
        do()

    threading.Thread(target=watch, daemon=True).start()


def a_changed_file_is_tried_again(check, root, port):
    folder = make_world(root, "changed", [POST_XML], {"into it": INTO_IT, "past it": PAST_IT})
    recordings = folder / "scenes" / "changed" / "recordings"

    def overwrite_it_unseen():
        old, other = recordings / "into it.txt", recordings / "past it.txt"
        before = old.stat()
        old.write_bytes(other.read_bytes().ljust(before.st_size, b"\n")[:before.st_size])
        os.utime(old, ns=(before.st_atime_ns, before.st_mtime_ns))

    once_there_is(folder / "states" / "before.txt", overwrite_it_unseen)
    run = simulate(folder, port, [
        *open_and_wait("changed"), *PICK_ARM, *play_recording("into it"), *GET_THE_ANSWER, "state before",
        "wait-for stop_check plays 60", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("it stopped before the file was another one", run["before"]["stop_check"], "stops")


def nothing_is_tried_while_the_motors_are_on(check, root, port):
    folder = make_world(root, "motors on", [POST_XML], {"into it": INTO_IT, "past it": PAST_IT})
    (folder / "streamer" / "would_stop.py").write_text(TELLS_WHEN_IT_BEGINS.format(python=sys.executable, streamer=str(STREAMER)))
    recordings = folder / "scenes" / "motors on" / "recordings"
    once_there_is(folder / "states" / "on.txt", lambda: os.replace(recordings / "into it.txt", recordings / "past it.txt"))
    run = simulate(folder, port, [
        *open_and_wait("motors on"), *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, *play_recording("past it"), *GET_THE_ANSWER,
        "click-on Play physics", "click-on Switch the motors on and play", "wait-for motors_on 1 20", "state on",
        WAIT_FOR_ARM_SCRIPT, "wait 2", "click-on Stop: back to rest", *(step for n in range(20) for step in (f"state back_{n}", "wait 0.1")), "wait-for motors_on 0 60", "wait-for stop_check stops 60", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    begun = sorted(file.stat().st_mtime for file in (folder / "streamer").glob("tried *"))
    still_on = [(folder / "states" / f"back_{n}.txt").stat().st_mtime for n in range(20) if run[f"back_{n}"]["motors_on"] == "1"]
    check("the motors were on for a while", run["on"]["motors_on"] == "1" and len(still_on) > 1, len(still_on))
    check("the changed recording is tried only once they are off", len(begun) == 2 and begun[1] > max(still_on, default=0), (begun, still_on))


def what_could_not_be_tried_is_no_good_news(check, root, port):
    folder = make_world(root, "broken", [POST_XML], {"into it": INTO_IT})
    (folder / "streamer" / "would_stop.py").write_text(f"#!{sys.executable}\nimport sys\nsys.exit('Broken on purpose.')\n")
    run = simulate(folder, port, [
        *open_and_wait("broken"), *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, *play_recording("into it"), *GET_THE_ANSWER, "state tried",
        "click-on Play physics", "wait 0.1", "state asked", "click-on Cancel", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    said = said_in_menu(run["tried"])
    check("it says that it was not checked, and why", "Not checked for the real arm" in said and "Broken on purpose." in said and NONE_FOUND not in said, said)
    check("... and so does the question before the motors", "Stops and collisions are unknown." in run["asked"]["status"], run["asked"]["status"])


def one_step(moment: tuple, action: str):
    picked, is_shown, is_on = moment
    if action in ("into it", "past it"): return None if is_shown or is_on else (action, False, False)
    if action == "play": return (picked, is_shown, True)
    if action == "back": return (picked, False, False) if is_shown or is_on else None
    assert action in ("show", "look")
    return None if picked == "past it" else (picked, True, False)


def walk_through_every_order(first: tuple) -> list[tuple]:
    actions = ("into it", "past it", "play", "show", "look", "back")
    seen, walk, moment = set(), [], first
    while True:
        ways = collections.deque([([], moment)])
        reached = set()
        while ways:
            way, at = ways.popleft()
            if way and tuple((walk + way)[-3:]) not in seen and len(walk + way) > 2: break
            for action in actions:
                after = one_step(at, action)
                key = (tuple((walk + way + [action])[-3:]), after)
                if after and key not in reached:
                    reached.add(key)
                    ways.append((way + [action], after))
        else:
            return walk
        for action in way:
            walk.append(action)
            moment = one_step(moment, action)
            if len(walk) > 2: seen.add(tuple(walk[-3:]))


def in_every_order(check, root, port, part: int):
    name = f"orders {part}"
    folder = make_world(root, name, [POST_XML], {"into it": INTO_IT, "past it": PAST_IT})
    moment = ("into it", False, False)
    walk = walk_through_every_order(moment)
    each = math.ceil(len(walk) / PARTS_OF_THE_WALK)
    for action in walk[:part * each]: moment = one_step(moment, action)
    picked, is_shown, is_on = moment
    asked = simulate(folder, port, [*open_and_wait(name), *PICK_ARM, *play_recording("into it"), *GET_THE_ANSWER, "state asked", "quit"], STUDIO_STYLE)["asked"]
    look = show_collision(collisions_in(asked)[0])
    steps, wanted, how = [*open_and_wait(name), *PICK_ARM, *play_recording(picked)], {}, "real_arm_trial"
    if is_shown: steps += [*GET_THE_ANSWER, *SHOW_IT]
    elif is_on: steps += ["key space", "wait 0.1"]
    for number, action in enumerate(walk[part * each:(part + 1) * each + 2]):
        was_shown, moment = moment[1], one_step(moment, action)
        picked, is_shown, _ = moment
        if action == "play": steps += ["key space", "wait 0.1"]
        elif action == "back": steps += CLOSE_IT if was_shown else ["click-on Reset", "wait 0.1"]
        elif action == "show": steps += [*GET_THE_ANSWER, *SHOW_IT]
        elif action == "look": steps += [*GET_THE_ANSWER, *look]
        else: steps += [f"click-on {action}", "wait 0.1"]
        how = {"show": "real_arm_trial", "look": "collision"}.get(action, how)
        state = f"{number:03} {action}"
        steps += [f"state {state}", *GET_THE_ANSWER, f"state {state} answered"]
        wanted[state] = ("stops" if picked == "into it" else "plays", how if is_shown else "none")
    run = simulate(folder, port, [*steps, "quit"], STUDIO_STYLE, timeout=150)
    check.ran_clean(run)
    for name, (answer, _) in wanted.items():
        its = asked["collisions"] if answer == "stops" else ""
        at_once, answered = (run[state]["collisions"] for state in (name, f"{name} answered"))
        if at_once not in (its, "") or answered != its: check("the collisions are those of the picked recording", False, (name, at_once, answered))
    wrong = [
        (name, answer, run[f"{name} answered"]["stop_check"], run[name]["recorded_world"])
        for name, (answer, shown) in wanted.items()
        if run[f"{name} answered"]["stop_check"] != answer or run[name]["recorded_world"] != shown or run[name]["stop_check"] not in (answer, "none")
    ]
    check("in every order the answer is that of the picked recording, and never an older one", not wrong, wrong)
    check_the_real_arm_is_left_alone(check, run)


def in_every_order_1(check, root, port): in_every_order(check, root, port, 0)
def in_every_order_2(check, root, port): in_every_order(check, root, port, 1)
def in_every_order_3(check, root, port): in_every_order(check, root, port, 2)
def in_every_order_4(check, root, port): in_every_order(check, root, port, 3)
def in_every_order_5(check, root, port): in_every_order(check, root, port, 4)
def in_every_order_6(check, root, port): in_every_order(check, root, port, 5)


SCENARIOS = [
    warns_and_shows_the_moment,
    each_collision_on_the_way_is_told_and_shown,
    the_question_before_the_motors_tells_the_collisions,
    the_question_fits_a_small_window, a_press_counts_only_where_the_button_was, a_press_waits_until_another_question_is_gone,
    the_question_before_the_motors_tells_it,
    the_question_does_not_wait_for_the_answer,
    sliders_drag_the_arm_into_a_post,
    sliders_drag_the_jaw_shut_on_a_block,
    nobody_waits_for_an_old_trial,
    a_replayed_world_does_not_borrow_the_answer,
    a_changed_file_is_tried_again,
    nothing_is_tried_while_the_motors_are_on,
    what_could_not_be_tried_is_no_good_news,
    in_every_order_1, in_every_order_2, in_every_order_3, in_every_order_4, in_every_order_5, in_every_order_6,
]

if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "real arm stop"))
