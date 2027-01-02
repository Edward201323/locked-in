#!/usr/bin/env python3

import math
import sys

from camera import Eye, dot
from menu_state import menu_width_points, numbers, things
from menu_steps import FOCUS_TOOLBOX_SEARCH, WAIT_UNTIL_ARM_ARRIVES, WAIT_UNTIL_BALL_LET_GO, WAIT_FOR_CAMERA
from pictures import png_pixels
from scene_files import ARM_XML, TABLE_TOP_METRES, open_and_wait, part_xml, write_scene
from simulator_run import STUDIO_STYLE, chosen_scenarios, make_folder, run_in_turns, simulate
from test_grab import PLAY, WAIT_UNTIL_HELD, state_after
from test_play_arm import ON_SCREEN_ONLY

LARGE_TABLE_XML = part_xml("table", "table", (0.9, 0.9, TABLE_TOP_METRES), (0.2, 0.0, 0.0), material="Wood", anchored=True)
WINDOW_POINTS = 1280
PAD_HEIGHT_CM = 1.0
PAD_WIDTH_MM, PAD_DEPTH_MM = 148, 210
POINT_IN_PENCIL_CM = (0, -2.195, -8.287)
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


def on_table_mm(mark, pad) -> tuple[float, float]:
    right, up, turn = mark[0] - PAD_WIDTH_MM / 2, PAD_DEPTH_MM / 2 - mark[1], math.radians(pad.turns[2])
    return 10 * pad.middle[0] + right * math.cos(turn) - up * math.sin(turn), 10 * pad.middle[1] + right * math.sin(turn) + up * math.cos(turn)


def point_cm(state) -> list[float]:
    place, turn = next(text.split(":")[1:] for text in state["places"].split("|") if text.startswith("pencil-1:"))
    rows = [float(v) for v in turn.split()]
    return [float(at) + dot(rows[3 * i:3 * i + 3], POINT_IN_PENCIL_CM) for i, at in enumerate(place.split())]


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
    state_after(check, run)
    marks = {name: Marks(run[name]) for name in run.states}
    check("Grab takes the pencil", holds(run["held"]), run["held"]["status"])
    for name in ("held", "above"):
        check.equal(f"{name}: the pad is empty", marks[name].touches, 0)
    check("lowered with the ball, the pencil touches the pad", marks["pressed"].touches > 0, marks)
    check("moved with the ball, it draws a line", marks["drawn"].touches > marks["pressed"].touches + 50, marks)
    check("the line goes on in one stroke", marks["drawn"].strokes == marks["pressed"].strokes, marks)
    check("it still holds the pencil", holds(run["drawn"]), run["drawn"]["status"])
    pad = things(run["both"])["pad-1"]
    for name in ("pressed", "drawn"):
        mark, point = on_table_mm(marks[name].last, pad), [10 * v for v in point_cm(run[name])[:2]]
        check(f"{name}: the mark is where the point is", math.dist(mark, point) < 0.5, (mark, point))
    went, ball_went = ([b - a for a, b in zip(where(run["pressed"]), where(run["drawn"]))] for where in (
        lambda state: on_table_mm(Marks(state).last, pad), lambda state: [1000 * v for v in numbers(state, "ik_target")[:2]],
    ))
    apart = math.degrees(math.acos(dot(went, ball_went) / math.hypot(*went) / math.hypot(*ball_went)))
    check("the line goes the way the ball went", math.hypot(*went) > 20 and apart < 25 and math.dist(went, ball_went) < 12, (went, ball_went))
    check("while physics pauses, nothing is drawn, from wherever it is looked at", vars(marks["paused"]) == vars(marks["still_paused"]), marks)
    check("lifted, it draws nothing more", vars(marks["lifted"]) == vars(marks["moved_above"]), marks)
    check.equal("Reset gives an empty pad", marks["reset"].strokes, 0)


def lines_on_paper(picture) -> tuple[int, set]:
    SIDE, DARKER, PAPER, MOST_COLOR = 5, 10, 150, 24
    width, height, rows = png_pixels(picture)
    menu_from = (WINDOW_POINTS - menu_width_points()) * width // WINDOW_POINTS
    is_paper = lambda x, y: (pixel := rows[y][3 * x:3 * x + 3]) and min(pixel) > PAPER and max(pixel) - min(pixel) < MOST_COLOR
    found = set()
    for y in range(SIDE, height - SIDE):
        for x in range(SIDE, menu_from - SIDE):
            green = rows[y][3 * x + 1]
            for one, other in (((x - SIDE, y), (x + SIDE, y)), ((x, y - SIDE), (x, y + SIDE))):
                beside = min(rows[one[1]][3 * one[0] + 1], rows[other[1]][3 * other[0] + 1])
                if green + DARKER < beside and is_paper(*one) and is_paper(*other): found.add((x, y))
    return width, found


def is_inside(spot, corners) -> bool:
    sides = [
        (b[0] - a[0]) * (spot[1] - a[1]) - (b[1] - a[1]) * (spot[0] - a[0]) for a, b in zip(corners, corners[1:] + corners[:1])
    ]
    return all(side > 0 for side in sides) or all(side < 0 for side in sides)


def near(pixels: set, others: set, within: int) -> float:
    steps = [(x, y) for x in range(-within, within + 1) for y in range(-within, within + 1)]
    return sum(any((x + a, y + b) in others for a, b in steps) for x, y in pixels) / max(1, len(pixels))


def seen_in_both_views(check, root, port):
    folder, opened = begin(root, "views")
    out_of_the_way = ["click-on SO-101", "wait 0.1", "slide Shoulder pan 0.25", *WAIT_UNTIL_ARM_ARRIVES, *FROM_ABOVE]
    in_traced = ["click-on Settings", "click-on Traced", WAIT_UNTIL_TRACED]
    run = simulate(folder, port, [
        *opened, *ADD_BOTH, *GRAB_PENCIL, *FROM_ABOVE, *drag_ball(-55, 150), *FROM_THE_SIDE, *drag_ball(0, 74), "state pressed",
        *FROM_ABOVE, *drag_ball(-20, 25), "state drawn", *FROM_THE_SIDE, *drag_ball(0, -40), *out_of_the_way, "state seen",
        "shot studio", "wait 0.3", *in_traced, "state traced", "shot traced", "wait 0.3",
        "click-on Reset", "wait 0.3", WAIT_UNTIL_TRACED, "state traced_empty", "shot traced_empty", "wait 0.3",
        "click-on Studio", "wait 0.5", "shot studio_empty", "wait 0.3",
        "quit",
    ], STUDIO_STYLE, timeout=240)
    check.ran_clean(run)
    state_after(check, run)
    pad = things(run["both"])["pad-1"]
    eye = Eye(run["seen"])
    begin_, end = (eye.on_screen(point_cm(run[name])[:2] + [pad.middle[2] + PAD_HEIGHT_CM / 2]) for name in ("pressed", "drawn"))
    found = {name: lines_on_paper(folder / f"{name}.png") for name in ("studio", "traced", "studio_empty", "traced_empty")}
    middle, inner = [pad.middle[0], pad.middle[1]], (PAD_WIDTH_MM / 20 - 1, PAD_DEPTH_MM / 20 - 1)
    turn = math.radians(pad.turns[2])
    corners = [
        eye.on_screen([
            middle[0] + a * inner[0] * math.cos(turn) - b * inner[1] * math.sin(turn),
            middle[1] + a * inner[0] * math.sin(turn) + b * inner[1] * math.cos(turn),
            pad.middle[2] + PAD_HEIGHT_CM / 2,
        ])
        for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))
    ]
    untraced = {name: run[name]["traced_trouble"] for name in ("traced", "traced_empty") if run[name]["traced"] != "done"}
    check("the traced pictures are traced, and not Studio with an error over it", not untraced, untraced)
    on_pad = {
        name: set() if name in untraced else {(x, y) for x, y in lines if is_inside((x * WINDOW_POINTS / width, y * WINDOW_POINTS / width), corners)}
        for name, (width, lines) in found.items()
    }
    for name in ("studio", "traced"):
        width, _ = found[name]
        scale = width / WINDOW_POINTS
        along = [[scale * (a + (b - a) * share / 20) for a, b in zip(begin_, end)] for share in range(21)]
        marked = sum(near({(round(x), round(y))}, on_pad[name], round(3 * scale)) for x, y in along)
        check(f"{name}: the line is where the point went", math.dist(begin_, end) > 15 and marked >= 19, (marked, begin_, end))
        astray = [at for at in on_pad[name] if min(math.dist(at, other) for other in along) > 8 * scale]
        check(f"{name}: beside it the paper is bare", len(astray) < 0.1 * len(on_pad[name]), (len(astray), len(on_pad[name])))
        left = len(on_pad[f"{name}_empty"])
        check(f"{name}: after Reset the pad is empty", left < 0.02 * len(on_pad[name]) and f"{name}_empty" not in untraced, (left, len(on_pad[name])))
    within = round(1.5 * found["studio"][0] / WINDOW_POINTS)
    both = near(on_pad["studio"], on_pad["traced"], within), near(on_pad["traced"], on_pad["studio"], within)
    check("both views show the line in the same place", min(both) > 0.9, both)


SCENARIOS = [from_the_toolbox, draws_with_the_ball, seen_in_both_views]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "drawing"))
