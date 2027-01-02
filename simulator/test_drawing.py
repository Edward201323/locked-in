#!/usr/bin/env python3

import math
import sys

from menu_state import numbers, things
from menu_steps import FOCUS_TOOLBOX_SEARCH, WAIT_UNTIL_ARM_ARRIVES, WAIT_UNTIL_BALL_LET_GO, WAIT_FOR_CAMERA
from pictures import png_pixels
from scene_files import ARM_XML, TABLE_TOP_METRES, open_and_wait, part_xml, write_scene
from simulator_run import STUDIO_STYLE, chosen_scenarios, make_folder, run_in_turns, simulate
from test_grab import PLAY, WAIT_UNTIL_HELD
from test_play_arm import ON_SCREEN_ONLY

LARGE_TABLE_XML = part_xml("table", "table", (0.9, 0.9, TABLE_TOP_METRES), (0.2, 0.0, 0.0), material="Wood", anchored=True)
WAIT_UNTIL_TRACED = "wait-for traced done 60"
ADD_BOTH = [
    "click-on Toolbox", "wait 0.1", "click-on Pad", "key enter", "wait 0.1", "state pad",
    "click-on Pencil", "key enter", "wait 0.1", "state both", "click-on Home",
]
GRAB_PENCIL = ["click-on pencil-1", "wait 0.1", *PLAY, "click-on Grab", WAIT_UNTIL_HELD, "wait 0.5"]
FROM_ABOVE, FROM_THE_SIDE = (["key " + key, WAIT_FOR_CAMERA] for key in ("4", "3"))


def begin(root, name: str) -> tuple:
    folder = make_folder(root, "drawing-" + name, {})
    write_scene(folder, "world", [], usual=(ARM_XML, LARGE_TABLE_XML))
    return folder, [*open_and_wait("world"), *ON_SCREEN_ONLY, "state start"]


def holds(state: dict) -> bool: return state["grab"] == "holding"


def drag_ball(x: float, y: float) -> list[str]:
    return [f"dragball {x} {y}", "wait 0.3", WAIT_UNTIL_BALL_LET_GO, *WAIT_UNTIL_ARM_ARRIVES]


class Marks:
    def __init__(self, state: dict):
        self.strokes, self.touches, self.last = 0, 0, None
        for text in filter(None, state["drawings"].split("|")):
            _, strokes, touches, last = text.split(":")
            self.strokes, self.touches, self.last = int(strokes), int(touches), [float(mm) for mm in last.split()]

    def __repr__(self): return str(vars(self))


def from_the_toolbox(check, root, port):
    folder, opened = begin(root, "toolbox")
    run = simulate(folder, port, [
        *opened, *ADD_BOTH, "click-on Undo", "wait 0.1", "state undone_once", "click-on Undo", "wait 0.1", "state undone_twice", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    names = lambda state: set(things(run[state])) - set(things(run["start"]))
    check.equal("a pad comes from the Toolbox", names("pad"), {"pad-1"})
    check.equal("a pencil comes with a stand", names("both"), {"pad-1", "pencil-stand-1", "pencil-1"})
    check.equal("one Undo takes the pencil and its stand away", names("undone_once"), {"pad-1"})
    check.equal("the next one the pad", names("undone_twice"), set())
    both = things(run["both"])
    for name in ("pad-1", "pencil-stand-1"):
        reach = math.hypot(both[name].place[0], both[name].place[1])
        check(f"{name} stands where the arm can use it", 12 < reach < 30, both[name].place)
    check.equal("nothing is inside something else", run["both"]["inside_each_other"], "")


def draws_with_the_ball(check, root, port):
    folder, opened = begin(root, "ball")
    run = simulate(folder, port, [
        *opened, *ADD_BOTH, *GRAB_PENCIL, "state held",
        *FROM_ABOVE, *drag_ball(-55, 150), "state above",
        *FROM_THE_SIDE, *drag_ball(0, 71), "state pressed",
        *FROM_ABOVE, *drag_ball(-20, 25), "state drawn",
        "click-on Pause physics", "wait 0.1", "state paused", *FROM_THE_SIDE, "wait 0.5", "key 1", WAIT_FOR_CAMERA, "state still_paused",
        "click-on Play physics", "wait-for physics playing 20", *FROM_THE_SIDE, *drag_ball(0, -40), "state lifted",
        *FROM_ABOVE, *drag_ball(0, -30), "state moved_above",
        "click-on Reset", "wait 0.1", "state reset",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    marks = {name: Marks(run[name]) for name in run.states}
    check("Grab takes the pencil", holds(run["held"]), run["held"]["status"])
    for name in ("held", "above"):
        check.equal(f"{name}: the pad is empty", marks[name].touches, 0)
    check("lowered with the ball, the pencil touches the pad", marks["pressed"].touches > 0, marks)
    check("moved with the ball, it draws a line", marks["drawn"].touches > marks["pressed"].touches + 50, marks)
    check("the line goes on in one stroke", marks["drawn"].strokes == marks["pressed"].strokes, marks)
    check("it still holds the pencil", holds(run["drawn"]), run["drawn"]["status"])
    went = math.dist(marks["pressed"].last, marks["drawn"].last)
    ball_went = 1000 * math.dist(numbers(run["pressed"], "ik_target")[:2], numbers(run["drawn"], "ik_target")[:2])
    check("the line is as long as the way of the ball", 20 < ball_went and abs(went - ball_went) < 0.25 * ball_went, (went, ball_went))
    check("while physics pauses, nothing is drawn, from wherever it is looked at", vars(marks["paused"]) == vars(marks["still_paused"]), marks)
    check("lifted, it draws nothing more", vars(marks["lifted"]) == vars(marks["moved_above"]), marks)
    check.equal("Reset gives an empty pad", marks["reset"].strokes, 0)


def lines_on_paper(picture) -> set:
    SIDE, DARKER, PAPER, MOST_COLOR = 5, 10, 150, 24
    width, height, rows = png_pixels(picture)
    is_paper = lambda x, y: (pixel := rows[y][3 * x:3 * x + 3]) and min(pixel) > PAPER and max(pixel) - min(pixel) < MOST_COLOR
    found = set()
    for y in range(SIDE, height - SIDE):
        for x in range(SIDE, width - SIDE):
            green = rows[y][3 * x + 1]
            for one, other in (((x - SIDE, y), (x + SIDE, y)), ((x, y - SIDE), (x, y + SIDE))):
                beside = min(rows[one[1]][3 * one[0] + 1], rows[other[1]][3 * other[0] + 1])
                if green + DARKER < beside and is_paper(*one) and is_paper(*other): found.add((x, y))
    return found


def near(pixels: set, others: set, within: int) -> float:
    steps = [(x, y) for x in range(-within, within + 1) for y in range(-within, within + 1)]
    return sum(any((x + a, y + b) in others for a, b in steps) for x, y in pixels) / max(1, len(pixels))


def seen_in_both_views(check, root, port):
    folder, opened = begin(root, "views")
    out_of_the_way = ["click-on SO-101", "wait 0.1", "slide Shoulder pan 0.85", *WAIT_UNTIL_ARM_ARRIVES, *FROM_ABOVE]
    run = simulate(folder, port, [
        *opened, *ADD_BOTH, *GRAB_PENCIL, *FROM_ABOVE, *drag_ball(-55, 150), *FROM_THE_SIDE, *drag_ball(0, 74),
        *FROM_ABOVE, *drag_ball(-20, 25), *drag_ball(25, 0), *FROM_THE_SIDE, *drag_ball(0, -40), *out_of_the_way,
        "state drawn", "shot studio", "wait 0.3", "click-on View", "click-on Traced", WAIT_UNTIL_TRACED, "shot traced", "wait 0.3", "state traced",
        "click-on Reset", "wait 0.3", WAIT_UNTIL_TRACED, "shot empty", "wait 0.3",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    studio, traced, empty = (lines_on_paper(folder / f"{name}.png") for name in ("studio", "traced", "empty"))
    sizes = {"studio": len(studio), "traced": len(traced), "empty": len(empty)}
    check("Studio shows the line", len(studio) > 60, sizes)
    check("the traced view shows it", len(traced) > 60, sizes)
    check("and in the same place", near(studio, traced, 2) > 0.9 and near(traced, studio, 2) > 0.9, (near(studio, traced, 2), near(traced, studio, 2)))
    check("after Reset the traced view shows an empty pad", len(empty) < 0.1 * len(traced), sizes)


SCENARIOS = [from_the_toolbox, draws_with_the_ball, seen_in_both_views]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "drawing"))
