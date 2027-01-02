#!/usr/bin/env python3

import itertools
import pathlib
import sys

from menu_state import controls, numbers
from menu_steps import NEW_WORLD, WAIT_FOR_CAMERA, save_as
from pictures import png_pixels
from scene_files import ARM_XML, open_and_wait, part_xml, write_scene
from simulator_run import STUDIO_STYLE, chosen_scenarios, make_folder, run_in_turns, simulate
from test_arms import LARGE_TABLE_XML, ONE, TWO
from test_placing import WAIT_UNTIL_DROPPED
from test_play_loose import FOLDED_JOINTS, robot_xml
from test_traced import WAIT_UNTIL_TRACED

SWITCH = "Cables"
MODEL = pathlib.Path(__file__).resolve().parent / "model"
BESIDE_THE_ARM = part_xml("block", "box", (0.05, 0.05, 0.05), (0.30, -0.15, 0.03))
STYLE_STEPS = {"studio": [], "traced": ["click-on Settings", "click-on Traced", "click-on Home", WAIT_UNTIL_TRACED]}


def arms_with_cables(state: dict) -> set:
    return set(state["cables"].split("|")) - {""}


def pick(arm: str) -> list: return [f"click-on {arm}", "wait 0.1"]


def switch(arm: str) -> list: return [*pick(arm), f"click-on {SWITCH}", "wait 0.1"]


def begin(root, name: str, usual=(ARM_XML, LARGE_TABLE_XML)) -> tuple:
    folder = make_folder(root, name, {})
    write_scene(folder, "bench", [BESIDE_THE_ARM], usual=usual)
    return folder, open_and_wait("bench")


def each_arm_has_its_own(check, root, port):
    folder, opened = begin(root, "own", (ARM_XML, robot_xml(TWO, 0.0, 0.45, joints=FOLDED_JOINTS), LARGE_TABLE_XML))
    run = simulate(folder, port, [
        *opened, "state start",
        *switch(TWO), "state second",
        "click-on Copy", "wait 0.1", "state copied", "key cmd-z", "wait 0.1",
        *switch(ONE), "state both",
        "key cmd-z", "wait 0.1", "state undone",
        *save_as("kept"), "state saved",
        *NEW_WORLD, "state new",
        *open_and_wait("kept"), "state opened",
        *pick("block"), "state block",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("none has cables at first", arms_with_cables(run["start"]), set())
    check.equal("the switch is for the picked arm", arms_with_cables(run["second"]), {TWO})
    check("a copy has them as well", len(arms_with_cables(run["copied"])) == 2, run["copied"]["cables"])
    check.equal("both can have them", arms_with_cables(run["both"]), {ONE, TWO})
    check.equal("a switch is one step to undo", arms_with_cables(run["undone"]), {TWO})
    check.equal("a new world has none", arms_with_cables(run["new"]), set())
    check.equal("opened again they are as they were saved", arms_with_cables(run["opened"]), {TWO})
    check.equal("... and the world counts as saved", run["opened"]["scene_unsaved"], "0")
    check("a block has no such switch", SWITCH not in controls(run["block"]), controls(run["block"]))


def changed_spots(folder, state: dict, without: str, with_: str) -> list:
    wide, high, before = png_pixels(folder / f"{without}.png")
    after = png_pixels(folder / f"{with_}.png")[2]
    points = numbers(state, "window")[1] / high
    right, below_labels = int(numbers(state, "view_width")[0] / points), int(40 / points)
    return [
        ((x + 0.5) * points, (y + 0.5) * points)
        for y in range(below_labels, high) for x in range(right)
        if sum(abs(before[y][3 * x + rgb] - after[y][3 * x + rgb]) for rgb in range(3)) > 90
    ]


def seen_but_not_picked(check, root, port):
    folder, opened = begin(root, "seen")
    pose = ["pose 0 -51 43 -57 0 0.1", "wait 0.1"]
    for style, style_steps in STYLE_STEPS.items():
        done = [WAIT_UNTIL_TRACED] if style == "traced" else ["wait 0.4"]
        unpicked = ["click-on Select", "click-on Workspace", *done]
        run = simulate(folder, port, [
            *opened, *style_steps, *pose, *unpicked, "shot without", "wait 0.2",
            *switch(ONE), *unpicked, "state with", "shot with", "wait 0.2",
            *switch(ONE), *unpicked, "shot again", "wait 0.2",
            "quit",
        ], ["--style", "studio", "--size", 1100, 700], timeout=300)
        check.ran_clean(run)
        spots = changed_spots(folder, run["with"], "without", "with")
        check(f"{style}: the cables are seen", len(spots) > 100, len(spots))
        back = changed_spots(folder, run["with"], "without", "again")
        check(f"{style}: ... and gone when they are switched off", not back, len(back))
    clicked = spots[:: max(1, len(spots) // 14)]
    picked = {}
    for has_cables in (False, True):
        run = simulate(folder, port, [
            *opened, *pose, *(switch(ONE) if has_cables else []),
            *(
                step for n, (x, y) in enumerate(clicked)
                for step in ("click-on Workspace", f"drag {x} {y} {x} {y}", WAIT_UNTIL_DROPPED, f"state spot{n}")
            ),
            "quit",
        ], ["--style", "studio", "--size", 1100, 700], timeout=300)
        check.ran_clean(run)
        picked[has_cables] = [run[f"spot{n}"]["picked"] for n in range(len(clicked))]
    check("some cables hang in front of the arm and some in front of other things", len(set(picked[False])) > 1, set(picked[False]))
    check.equal("a click on a cable picks what is behind it", picked[True], picked[False])


def in_every_short_order(check, root, port):
    folder, opened = begin(root, "orders")
    acts = {"switch": switch(ONE), "undo": ["key cmd-z", "wait 0.1"], "play": ["key space", "wait 0.2"], "wrist": ["key 5", WAIT_FOR_CAMERA]}
    orders = [order for length in (2, 3) for order in itertools.product(acts, repeat=length) if "switch" in order]
    steps, wanted = [], {}
    has, before = False, []
    for order in orders:
        for n, act in enumerate(order):
            if act == "switch": before, has = [*before, has], not has
            if act == "undo" and before: before, has = before[:-1], before[-1]
            name = "-".join(order[: n + 1]) + f"-of-{len(wanted)}"
            steps += [*acts[act], f"state {name}"]
            wanted[name] = {ONE} if has else set()
    run = simulate(folder, port, [*opened, *steps, "quit"], STUDIO_STYLE, timeout=400)
    check.ran_clean(run)
    wrong = [name for name, arms in wanted.items() if arms_with_cables(run[name]) != arms]
    check(f"after each of {len(wanted)} actions the arm has cables only as it was last switched", not wrong, wrong[:4])
    played = {run[name]["physics"] for name in wanted}
    check("... also while physics plays", "playing" in played, played)


def another_robot_file(check, root, port):
    folder, opened = begin(root, "other")
    model = folder / "model"
    model.mkdir()
    (model / "assets").symlink_to(MODEL / "assets")
    (model / "arm.urdf").write_text((MODEL / "so101_new_calib.urdf").read_text())
    run = simulate(folder, port, [*opened, *switch(ONE), "state on", "quit"], [*STUDIO_STYLE, "--urdf", str(model / "arm.urdf")])
    check.ran_clean(run)
    check("without shapes of cables beside it the program starts", "on" in run.states, run.err[-300:])


SCENARIOS = [another_robot_file, each_arm_has_its_own, seen_but_not_picked, in_every_short_order]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "cables"))
