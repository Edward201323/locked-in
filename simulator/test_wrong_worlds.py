#!/usr/bin/env python3

import collections
import itertools
import math
import pathlib
import re
import sys
import time

from menu_steps import OPEN_REAL_ARM_SECTION, PICK_ARM, play_recording
from scene_files import open_and_wait, places
from simulator_run import STUDIO_STYLE, chosen_scenarios, run_in_turns, simulate
from test_grab import PLAY, WAIT_UNTIL_HELD
from test_letting_go import WAIT_UNTIL_CHECKED, grab
from test_play_arm import SHUT_GRIPPER, pose_in_degrees, samples_through_poses
from test_real_arm_stop import (
    AHEAD, AROUND_THE_BLOCK, BLOCK_XML, check_no_motor_starts, make_world, said_in_menu,
)

LOW = [[pan, *AROUND_THE_BLOCK[1:5], SHUT_GRIPPER] for pan in (30, -8)]
PUSH = samples_through_poses((2.0, AHEAD), (1.0, [30, *AHEAD[1:]]), (1.5, LOW[0]), (2.0, LOW[1]), (1.0, LOW[1]))
WAVE = samples_through_poses((2.0, AHEAD), (1.0, [30, *AHEAD[1:]]), (1.0, AHEAD))
RECORDINGS = {"push": PUSH, "wave": WAVE}
PICK_BLOCK = ["click-on Workspace", "click-on block", "wait 0.1"]
TRY_TO_GRAB = [*PICK_BLOCK, "click-on Try to grab it", "wait 0.1"]
TRY_RECORDING = ["click-on Try it in 100 slightly wrong worlds", "wait 0.1"]
GET_THE_ANSWER = ["wait-for tries_going 0 60", "wait 0.1"]
SHOW_ONE = ["click-on Show one that failed", "wait-for recorded_world slightly_wrong 20", "wait 0.1"]
CLOSE_IT = ["click-on Reset", "wait-for recorded_world none 5", "wait 0.1"]
RANGE = re.compile(r"(\d+) to (\d+) of 100 slightly wrong worlds\.")
NEVER_SAID = re.compile(r"\bchance|\bprobab|\bworks\b|(?<!less )\bsafe\b", re.I)
PARTS_OF_THE_WALK = 6


def range_in(state: dict) -> tuple:
    found = RANGE.search(state["tries_words"])
    return (int(found[1]), int(found[2])) if found else (None, None)


def files_of(folder: pathlib.Path, world: str) -> dict:
    return {file: file.read_bytes() for place in (f"scenes/{world}", "streamer") for file in (folder / place).rglob("*.*")}


def check_the_answer(check, what: str, state: dict, begins: str) -> None:
    good, (least, most) = int(state["tries_good"]), range_in(state)
    check(f"{what}: it says a range around what it counted", state["tries"] == "answered" and least is not None and least < good < most, state["tries_words"])
    check(f"{what}: ... in the menu too", begins in said_in_menu(state) and state["tries_words"].startswith(begins), said_in_menu(state))


def check_it_promises_nothing(check, run) -> None:
    said = [said_in_menu(state) + state["status"] + state["tries_words"] for state in run.states.values()]
    wrong = [match[0] for words in said for match in NEVER_SAID.finditer(words)]
    check("nowhere it speaks of chances, or says that something works or is safe", not wrong, wrong)
    check_no_motor_starts(check, run)


def tries_a_grab(check, root, port):
    folder = make_world(root, "grab", [BLOCK_XML], {})
    before = files_of(folder, "grab")
    run = simulate(folder, port, [
        *open_and_wait("grab"), *PICK_BLOCK, "state untouched", *TRY_TO_GRAB, "state trying", *GET_THE_ANSWER, "state answered",
        *SHOW_ONE, "state shown", "wait 4", "key space", "wait 0.1", "state shown_later", *CLOSE_IT, "state closed",
        "click-on Try to grab it", *GET_THE_ANSWER, "state again", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    untouched, answered = run["untouched"], run["answered"]
    check_the_answer(check, "a grab", answered, "Held in")
    same = ("places", "arm_pose", "physics", "undo_steps", "scene_unsaved")
    for name in ("trying", "answered", "closed", "again"):
        changed = [line for line in same if run[name][line] != untouched[line]]
        check(f"{name}: world, arm and undo are as before", not changed, changed)
    check.equal("the same question gets the same answer", run["again"]["tries_words"], answered["tries_words"])
    shown = run["shown"]["status"] + said_in_menu(run["shown"])
    check("the one shown is called what it is", "one of the 100 slightly wrong worlds" in shown and "block" in shown, shown)
    rose = places(run["shown_later"])["block"].z - places(run["shown"])["block"].z
    check("... and in it the block is not lifted", rose < 0.02, rose)
    check.equal("the files of the world are as before", files_of(folder, "grab") == before, True)
    check_it_promises_nothing(check, run)


def tries_a_recording(check, root, port):
    folder = make_world(root, "recording", [BLOCK_XML], RECORDINGS)
    run = simulate(folder, port, [
        *open_and_wait("recording"), *PICK_ARM, *play_recording("push"), "state untouched", *TRY_RECORDING, *GET_THE_ANSWER, "state as_job",
        "click-on Workspace", "click-on push", "wait 0.1", "state other_place", *TRY_RECORDING, *GET_THE_ANSWER, "state in_list",
        "click-on wave", "wait 0.1", "state other_recording", *TRY_RECORDING, *GET_THE_ANSWER, "state wave", "quit",
    ], STUDIO_STYLE, timeout=120)
    check.ran_clean(run)
    check_the_answer(check, "as the job of the arm", run["as_job"], "Ended as it should in")
    check_the_answer(check, "among the recordings", run["in_list"], "Ended as it should in")
    check.equal("both ask the same", run["in_list"]["tries_words"], run["as_job"]["tries_words"])
    check("it says what as it should means", "what it moves ends within 10 mm" in said_in_menu(run["in_list"]), said_in_menu(run["in_list"]))
    for name in ("other_place", "other_recording"):
        check(f"{name}: no answer stands beside what it is not about", not RANGE.search(said_in_menu(run[name])), said_in_menu(run[name]))
    check("a recording that moves nothing is not tried", run["wave"]["tries"] == "not_tried" and "moves nothing" in said_in_menu(run["wave"]), run["wave"]["tries_words"])
    check.equal("the world is as before", places(run["in_list"]), places(run["untouched"]))
    check_it_promises_nothing(check, run)


def tries_to_put_it_down(check, root, port):
    folder = make_world(root, "down", [BLOCK_XML], {})
    run = simulate(folder, port, [
        *open_and_wait("down"), *PLAY, *grab("block"), "key t", "wait 0.1", "state no_place", "click-on Let go",
        "point-at 20 12 3", *WAIT_UNTIL_CHECKED, "state pointed", "key t", "wait 0.1", *GET_THE_ANSWER, "state answered",
        "point-at 38 -18 3", *WAIT_UNTIL_CHECKED, "key t", "wait 0.1", "state too_far", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    answered = run["answered"]
    counts = [int(number) for number in re.findall(r"(?:elsewhere|dropped|lifted) in (\d+)", answered["tries_words"])]
    check.equal("T asks nothing before a place is chosen", run["no_place"]["tries"], "none")
    check("it keeps apart what stood there, landed elsewhere, was dropped and never lifted", answered["tries_words"].startswith("Stood where you want it in") and len(counts) == 3 and sum(counts) + int(answered["tries_good"]) == 100, answered["tries_words"])
    check("the arm holds it all the while, and the place stays open", answered["grab"] == "holding" and answered["letting_go"].startswith("free"), (answered["grab"], answered["letting_go"]))
    check.equal("a place that is not free is not tried", run["too_far"]["tries_words"], answered["tries_words"])
    check_it_promises_nothing(check, run)


def says_why_not(check, root, port):
    folder = make_world(root, "why not", [BLOCK_XML.replace('x="0.24"', 'x="0.4"')], RECORDINGS)
    run = simulate(folder, port, [
        *open_and_wait("why not"), *TRY_TO_GRAB, *GET_THE_ANSWER, "state out_of_reach",
        "click-on Workspace", "click-on push", "click-on Replay", "wait-for recorded_world replay 10", "wait 0.1", "click-on Workspace",
        "click-on push", "click-on Try it in 100 slightly wrong worlds", "wait 0.1", "state while_shown", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    out = run["out_of_reach"]
    check("a thing out of reach is not tried, and it says so", out["tries"] == "not_tried" and out["tries_good"] == "0" and "It was not tried." in said_in_menu(out), out["tries_words"])
    check("nothing is tried while a recording is shown, and it says why", run["while_shown"]["tries_going"] == "0" and run["while_shown"]["status"] == "Close the recording first.", run["while_shown"]["status"])
    check_it_promises_nothing(check, run)


def stops_with_the_real_arm(check, root, port):
    folder = make_world(root, "motors", [BLOCK_XML], RECORDINGS)
    run = simulate(folder, port, [
        *open_and_wait("motors"), *OPEN_REAL_ARM_SECTION, "tick Move the real arm", *play_recording("wave"), "wait-for looks_for_stop 0 60", *PICK_BLOCK, "state before",
        "click-on Play physics", "wait 0.1", "state asked", "click-on Cancel", "wait 0.1",
        *TRY_TO_GRAB, *GET_THE_ANSWER, "state answered", "click-on Play physics", "wait 0.1", "state asked_after", "click-on Cancel", "wait 0.1",
        *PICK_ARM, "click-on push", "wait 0.1", *TRY_RECORDING, "state trying",
        "click-on Play physics", "click-on Switch the motors on and play", "wait-for motors_on 1 20", "wait 0.2", "state on",
        "click-on Stop: back to rest", "wait-for motors_on 0 60", "state off", "quit",
    ], STUDIO_STYLE, timeout=120)
    check.ran_clean(run)
    check.equal("the real arm asks the same with an answer as without one", run["asked_after"]["status"], run["asked"]["status"])
    check("an answer ticks and starts nothing", run["answered"]["with_real_arm"] == run["before"]["with_real_arm"] and run["answered"]["motors_on"] == "0", run["answered"]["with_real_arm"])
    check.equal("it was still trying when the motors went on", run["trying"]["tries_going"], "1")
    check.equal("... and then it ends, with no answer", (run["on"]["tries"], run["off"]["tries"]), ("none", "none"))


def quits_while_it_tries(check, root, port):
    folder = make_world(root, "quit", [BLOCK_XML], RECORDINGS)
    run = simulate(folder, port, [
        *open_and_wait("quit"), *PICK_ARM, *play_recording("push"), *TRY_RECORDING, "wait 1", "state last", "quit",
    ], STUDIO_STYLE)
    ended_after = time.time() - (folder / "states" / "last.txt").stat().st_mtime
    check.ran_clean(run)
    check.equal("it was still trying", run["last"]["tries_going"], "1")
    check("quitting does not wait for the 100 worlds", ended_after < 8, f"{ended_after:.1f} s")
    check_it_promises_nothing(check, run)


Moment = collections.namedtuple("Moment", "moved asked shown playing")
ACTIONS = ("try", "stop", "show", "close", "move", "undo", "play", "back")


def after_action(at: Moment, action: str):
    if action == "close": return at._replace(shown=False) if at.shown else None
    if at.shown: return None
    if action == "play": return None if at.playing else at._replace(playing=True)
    if action == "back": return at._replace(playing=False) if at.playing else None
    if action == "try": return at._replace(asked=True)
    if action == "stop": return at._replace(asked=False) if at.asked else None
    if action == "show": return at._replace(shown=True) if at.asked and not at.playing else None
    if at.playing: return None
    if action == "move": return None if at.moved else at._replace(moved=True, asked=False)
    return at._replace(moved=False, asked=False) if at.moved else None


def walk_through_every_order(first: Moment) -> list[str]:
    seen, walk, moment = set(), [], first
    while True:
        ways, reached = collections.deque([([], moment)]), set()
        while ways:
            way, at = ways.popleft()
            whole = walk + way
            if way and len(whole) > 2 and tuple(whole[-3:]) not in seen: break
            for action in ACTIONS:
                after = after_action(at, action)
                key = (tuple((whole + [action])[-3:]), after)
                if after and key not in reached:
                    reached.add(key)
                    ways.append((way + [action], after))
        else:
            return walk
        for action in way:
            walk.append(action)
            moment = after_action(moment, action)
            if len(walk) > 2: seen.add(tuple(walk[-3:]))


STEPS = {
    "try": ["click-on Try to grab it", "wait 0.1"],
    "show": [*GET_THE_ANSWER, *SHOW_ONE],
    "close": [*CLOSE_IT, *PICK_BLOCK],
    "move": ["click-on Part X", "type ^22", "key enter", "wait 0.1"],
    "undo": ["click-on Undo", "wait 0.1", *PICK_BLOCK],
    "play": ["click-on Play physics", "wait-for physics playing 20", "wait 0.1"],
    "back": ["click-on Reset", "wait-for physics off 5", "wait 0.1"],
}


def in_every_order(check, root, port, part: int):
    name = f"orders {part}"
    folder = make_world(root, name, [BLOCK_XML], {})
    moment = Moment(False, False, False, False)
    walk = walk_through_every_order(moment)
    each = math.ceil(len(walk) / PARTS_OF_THE_WALK)
    for action in walk[:part * each]: moment = after_action(moment, action)
    steps = [*open_and_wait(name), *PICK_BLOCK]
    if moment.moved: steps += STEPS["move"]
    if moment.asked: steps += [*STEPS["try"], *GET_THE_ANSWER]
    if moment.shown: steps += STEPS["show"]
    if moment.playing: steps += STEPS["play"]
    wanted, actions = {}, walk[part * each:(part + 1) * each + 2]
    for number, (action, following) in enumerate(itertools.zip_longest(actions, actions[1:])):
        if action == "stop": steps += ["click-on Try to grab it", "wait 0.05", "click-on Stop trying", "wait 0.1"]
        else: steps += STEPS[action]
        moment = after_action(moment, action)
        state = f"{number:03} {action}"
        comes_while_it_tries = action == "try" and number % 2 and following not in (None, "try", "stop")
        if comes_while_it_tries: continue
        steps += [*GET_THE_ANSWER, f"state {state}"]
        wanted[state] = moment
    run = simulate(folder, port, [*steps, "quit"], STUDIO_STYLE, timeout=240)
    check.ran_clean(run)
    answers, wrong = collections.defaultdict(set), []
    for state, at in wanted.items():
        now = run[state]
        if now["tries"] != ("answered" if at.asked else "none"): wrong.append((state, "tries", now["tries"]))
        if now["recorded_world"] != ("slightly_wrong" if at.shown else "none"): wrong.append((state, "shown", now["recorded_world"]))
        if not at.shown and now["physics"] != ("playing" if at.playing else "off"): wrong.append((state, "physics", now["physics"]))
        if not at.shown and not at.playing and abs(places(now)["block"].x - (0.22 if at.moved else 0.24)) > 1e-6: wrong.append((state, "block", places(now)["block"]))
        if at.asked: answers[at.moved].add(now["tries_words"])
    check("in every order an answer is there only for what was asked, and the world is its own", not wrong, wrong[:6])
    check("... and it is always the same one for the block in the same place", all(len(words) <= 2 for words in answers.values()), dict(answers))
    check_it_promises_nothing(check, run)


def in_every_order_1(check, root, port): in_every_order(check, root, port, 0)
def in_every_order_2(check, root, port): in_every_order(check, root, port, 1)
def in_every_order_3(check, root, port): in_every_order(check, root, port, 2)
def in_every_order_4(check, root, port): in_every_order(check, root, port, 3)
def in_every_order_5(check, root, port): in_every_order(check, root, port, 4)
def in_every_order_6(check, root, port): in_every_order(check, root, port, 5)


SCENARIOS = [
    tries_a_grab,
    tries_a_recording,
    tries_to_put_it_down,
    says_why_not,
    stops_with_the_real_arm,
    quits_while_it_tries,
    in_every_order_1, in_every_order_2, in_every_order_3, in_every_order_4, in_every_order_5, in_every_order_6,
]

if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "wrong worlds"))
