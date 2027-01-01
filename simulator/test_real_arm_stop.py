#!/usr/bin/env python3

import itertools
import math
import pathlib
import re
import sys

from menu_state import menu_says, menu_texts
from menu_steps import (
    JOINT_NAMES, OPEN_REAL_ARM_SECTION, PICK_ARM, WAIT_FOR_FILES, WAIT_UNTIL_ARM_ARRIVES, play_recording,
)
from scene_files import ARM_XML, open_and_wait, part_xml, places, write_scene
from simulator_run import (
    STUDIO_STYLE, chosen_scenarios, make_folder, move_recordings_to_world, run_in_turns, simulate,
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
GET_THE_ANSWER = ["wait 0.1", "wait-for looks_for_stop 0 60", "wait 0.1"]
SHOW_IT = ["click-on Show where it stops", "wait-for recorded_world real_arm_trial 10", "wait 0.1"]
PARTS_OF_THE_WALK = 4
CLOSE_IT = ["click-on Reset", "wait 0.1"]
NONE_FOUND = "No stop found in the simulator."
STOPS_AT = re.compile(r"The real arm would stop here after (\d+\.\d) s: (.+) is (\d+) degrees behind its goal\.")


def make_world(root: pathlib.Path, name: str, parts: list, recordings: dict) -> pathlib.Path:
    folder = make_folder(root, name, recordings)
    write_scene(folder, name, parts, usual=USUAL)
    move_recordings_to_world(folder, name)
    return folder


def said_in_menu(state: dict) -> str:
    return " ".join(text.words for text in sorted(menu_texts(state), key=lambda text: (text.top, text.left)))


def check_the_real_arm_is_left_alone(check, run) -> None:
    check(
        "no motor is switched on, and no program for the real arm starts",
        all(state["motors_on"] == "0" for state in run.states.values()) and "[arm]" not in run.out,
        run.out[-400:],
    )


def warns_and_shows_the_moment(check, root, port):
    folder = make_world(root, "post", [POST_XML], {"into it": INTO_IT, "past it": PAST_IT})
    files = [*(folder / "scenes" / "post").rglob("*.*")]
    before = {file: file.read_bytes() for file in files}
    run = simulate(folder, port, [
        *open_and_wait("post"), *PICK_ARM, "state untouched", *play_recording("into it"), *GET_THE_ANSWER, "state warns",
        *SHOW_IT, "state shown", "wait 0.5", "state shown_later", *CLOSE_IT, "state closed",
        "click-on past it", *GET_THE_ANSWER, "state past_it",
        "click-on into it", *GET_THE_ANSWER, "click-on post", "click-on Delete", *PICK_ARM, *GET_THE_ANSWER, "state without_post",
        "click-on Undo", *PICK_ARM, *GET_THE_ANSWER, "state post_is_back",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    warns, shown = run["warns"], run["shown"]
    words = STOPS_AT.fullmatch(warns["stop_words"])
    check("it says when the real arm would stop, and why", words and words[2] == "shoulder pan" and 2.5 < float(words[1]) < 4.5, warns["stop_words"])
    check("... beside the recording", warns["stop_words"] in said_in_menu(warns), said_in_menu(warns))
    check("... and that no real grip was measured", "real gripper" in said_in_menu(warns), said_in_menu(warns))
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
    nothing_found = said_in_menu(run["past_it"])
    check("without a stop it says no more than that none was found", NONE_FOUND in nothing_found and "safe" not in nothing_found, nothing_found)
    check.equal("the files of the world are as before", {file: file.read_bytes() for file in files}, before)
    check_the_real_arm_is_left_alone(check, run)


def the_question_before_the_motors_tells_it(check, root, port):
    folder = make_world(root, "asked", [POST_XML], {"into it": INTO_IT, "past it": PAST_IT})
    run = simulate(folder, port, [
        *open_and_wait("asked"), *OPEN_REAL_ARM_SECTION, "tick Move the real arm",
        *play_recording("into it"), *GET_THE_ANSWER, "click-on Play physics", "wait 0.1", "state asked_into_it", "click-on Cancel",
        *play_recording("past it"), *GET_THE_ANSWER, "click-on Play physics", "wait 0.1", "state asked_past_it", "click-on Cancel",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    into_it, past_it = run["asked_into_it"], run["asked_past_it"]
    check.equal("Play asks as ever", (into_it["page"], past_it["page"]), ("ConfirmArmPlayback",) * 2)
    check("the question begins with the stop", STOPS_AT.match(into_it["status"]) and "switches the real arm's motors on" in into_it["status"], into_it["status"])
    check("... and is as ever without one", past_it["status"].startswith("This switches the real arm's motors on"), past_it["status"])
    check_the_real_arm_is_left_alone(check, run)


def recorded_with_sliders(check, root, port, name: str, thing: str, part: str, *poses) -> dict:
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
    return run["answered"]


def sliders_drag_the_arm_into_a_post(check, root, port):
    answered = recorded_with_sliders(check, root, port, "by sliders", "post", POST_XML, AHEAD, BEHIND_THE_POST)
    check("a recording made with the sliders warns too", "shoulder pan" in answered["stop_words"], answered["stop_words"])


def sliders_drag_the_jaw_shut_on_a_block(check, root, port):
    answered = recorded_with_sliders(check, root, port, "by jaw", "block", BLOCK_XML, ABOVE_THE_BLOCK, AROUND_THE_BLOCK, with_gripper(AROUND_THE_BLOCK, SHUT_GRIPPER))
    check("the gripper is named", "gripper" in answered["stop_words"], answered["stop_words"])


def picked_before_the_answer(check, root, port):
    folder = make_world(root, "hurry", [POST_XML], {"into it": INTO_IT, "past it": PAST_IT})
    steps, wanted = [*open_and_wait("hurry"), *PICK_ARM, *play_recording("past it")], {}
    for number in range(16):
        picked = ("into it", "past it")[number % 2]
        steps += [f"click-on {picked}"]
        for look in range(4):
            steps += ["wait 0.05", f"state {number}_{look}"]
            wanted[f"{number}_{look}"] = "stops" if picked == "into it" else "plays"
        steps += [f"wait {0.1 * (number // 2):.1f}"]
    run = simulate(folder, port, [*steps, *GET_THE_ANSWER, "state at_last", "quit"], STUDIO_STYLE)
    check.ran_clean(run)
    wrong = [(name, run[name]["stop_check"], answer) for name, answer in wanted.items() if run[name]["stop_check"] not in ("none", answer)]
    check("a recording picked in a hurry never gets the answer of the one before", not wrong, wrong)
    check.equal("... and its own one at last", run["at_last"]["stop_check"], "plays")


def walk_through_every_order(actions: list[str]) -> list[str]:
    missing, walk = set(itertools.product(actions, repeat=3)), []
    while missing:
        known, _, best = max((next((n for n in (2, 1) if walk[-n:] == list(order[:n])), 0), order[::-1], order) for order in missing)
        walk += best[known:]
        missing.discard(tuple(walk[-3:]))
    return walk


def in_every_order(check, root, port, part: int):
    name = f"orders {part}"
    folder = make_world(root, name, [POST_XML], {"into it": INTO_IT, "past it": PAST_IT})
    steps, wanted = [*open_and_wait(name), *PICK_ARM, *play_recording("into it")], {}
    picked, is_shown, is_on = "into it", False, False
    walk = walk_through_every_order(["into it", "past it", "play", "show", "back"])
    each = math.ceil(len(walk) / PARTS_OF_THE_WALK)
    for number, action in enumerate(walk[part * each:(part + 1) * each + 2]):
        if action == "play":
            steps += ["key space", "wait 0.1"]
            is_on = True
        elif action == "back":
            if is_shown: steps += CLOSE_IT
            elif is_on: steps += ["click-on Reset", "wait 0.1"]
            is_shown = is_on = False
        elif action == "show":
            if picked == "past it" or is_shown: continue
            steps += [*GET_THE_ANSWER, *SHOW_IT]
            is_shown, is_on = True, False
        else:
            if is_shown or is_on: continue
            steps += [f"click-on {action}", "wait 0.1"]
            picked = action
        name = f"{number:03} {action}"
        steps += [f"state {name}", *GET_THE_ANSWER, f"state {name} answered"]
        wanted[name] = ("stops" if picked == "into it" else "plays", "real_arm_trial" if is_shown else "none")
    run = simulate(folder, port, [*steps, "quit"], STUDIO_STYLE, timeout=150)
    check.ran_clean(run)
    wrong = [
        (name, answer, run[f"{name} answered"]["stop_check"], run[name]["recorded_world"])
        for name, (answer, shown) in wanted.items()
        if run[f"{name} answered"]["stop_check"] != answer or run[name]["recorded_world"] != shown or run[name]["stop_check"] not in (answer, "none")
    ]
    check("in every order the answer is that of the picked recording, and never an older one", not wrong, wrong)
    check("... and there were many orders", len(wanted) > 15, len(wanted))
    check_the_real_arm_is_left_alone(check, run)


def in_every_order_1(check, root, port): in_every_order(check, root, port, 0)
def in_every_order_2(check, root, port): in_every_order(check, root, port, 1)
def in_every_order_3(check, root, port): in_every_order(check, root, port, 2)
def in_every_order_4(check, root, port): in_every_order(check, root, port, 3)


SCENARIOS = [
    warns_and_shows_the_moment,
    the_question_before_the_motors_tells_it,
    sliders_drag_the_arm_into_a_post,
    sliders_drag_the_jaw_shut_on_a_block,
    picked_before_the_answer,
    in_every_order_1, in_every_order_2, in_every_order_3, in_every_order_4,
]

if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "real arm stop"))
