#!/usr/bin/env python3

import math
import pathlib
import re
import sys

from camera import Eye
from menu_state import check_tidy, largest_difference, menu_says, menu_texts, number, numbers
from pictures import png_pixels
from scene_files import EARTH_GRAVITY, MATERIALS, TABLE_TOP_METRES, TABLE_XML, open_and_wait, part_xml, write_scene
from simulator_run import STUDIO_STYLE, chosen_scenarios, make_folder, run_in_turns, simulate
from test_play_arm import ON_SCREEN_ONLY
from test_play_loose import JOINTS_TOO_FAR_AHEAD, lean_degrees_of, robot_xml

HERE = pathlib.Path(__file__).resolve().parent

BLUE_RGB, GREEN_RGB, AMBER_RGB, RED_RGB = (0x2F, 0x9B, 0xFF), (0x3C, 0xCB, 0x6E), (0xFF, 0xB2, 0x1E), (0xFF, 0x2A, 0x2A)
SHOW_TOUCHES = ["click-on View", "wait 0.1", "click-on Show touches", "wait 0.1", "click-on Home", "wait 0.1"]
SIDE_METRES = 0.05


class Touch:
    def __init__(self, text: str):
        both, at, newtons, push, near, self.said, self.behind = text.split(":")
        self.parts = both.split("+")
        self.at, self.push = [float(word) for word in at.split()], [float(word) for word in push.split()]
        self.newtons, self.near = float(newtons), float(near)

    def __repr__(self):
        return f"{'+'.join(self.parts)} {self.newtons:.3f} N at {self.at}, {self.said} ({self.near:.2f}) {self.behind}"


def touches_in(state: dict) -> list[Touch]: return [Touch(text) for text in state["touches"].split("|") if text]


def touches_of(state: dict, name: str) -> list[Touch]:
    return [touch for touch in touches_in(state) if name in touch.parts]


def touch_summary(state: dict, *words: str) -> bool: return all(menu_says(state, each) for each in words)


def weight_newtons(size, material: str) -> float:
    return size[0] * size[1] * size[2] * MATERIALS[material][0] * EARTH_GRAVITY


def color_at(state: dict, picture: pathlib.Path, touch: Touch) -> tuple:
    wide, high, rows = png_pixels(picture)
    x, y = Eye(state).on_screen(touch.at)
    each = wide / numbers(state, "window")[0]
    at = 3 * int(x * each)
    return tuple(rows[int(y * each)][at:at + 3])


def is_close_color(color, wanted, by=12) -> bool: return largest_difference(color, wanted) <= by


def off_until_asked(check, root, port):
    folder = make_folder(root, "off", {})
    write_scene(folder, "block", [
        part_xml("block", "box", (SIDE_METRES,) * 3, (0.25, -0.08, TABLE_TOP_METRES), material="Metal")
    ])
    shown = ["wait 3.2", "state {0}", "shot {0}", "key p", "wait 0.4"]
    run = simulate(folder, port, [
        *open_and_wait("block"), *ON_SCREEN_ONLY, "click-on Play physics", "wait 1", "click-on Pause physics",
        *(step.format("off") for step in shown), *SHOW_TOUCHES, *(step.format("on") for step in shown), *SHOW_TOUCHES,
        *(step.format("off_again") for step in shown), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    off, on, again = (run[name] for name in ("off", "on", "off_again"))
    check(
        "nothing is shown until one asks",
        off["shows_touches"] == "0" and not touches_in(off) and off["physics"] == "paused",
        off["touches"],
    )
    check(
        "the tick box shows them, also while paused",
        on["shows_touches"] == "1" and len(touches_of(on, "block")) == 1,
        on["touches"],
    )
    check("off again there are none", again["shows_touches"] == "0" and not touches_in(again), again["touches"])
    def but_the_frame_rate(name):
        wide, _, rows = png_pixels(folder / f"{name}.png")
        each, view = wide / numbers(run[name], "window")[0], number(run[name], "view_width")
        left, right = 3 * round((view - 90) * each), 3 * round(view * each)
        return [row[:left] + row[right:] if y < 30 * each else row for y, row in enumerate(rows)]
    windows = {name: but_the_frame_rate(name) for name in ("off", "on", "off_again")}
    check(
        "the window is the same as before to the last bit when it is off again",
        windows["off"] == windows["off_again"],
    )
    check("... and not while it is on", windows["on"] != windows["off"])
    dot = color_at(on, folder / "on.png", touches_of(on, "block")[0])
    check("the dot is where they touch, in the color of what holds", is_close_color(dot, BLUE_RGB), dot)
    saved = [file.read_bytes() for file in sorted((folder / "shots").glob("*.png"))]
    check(
        "a picture that is saved is the same with it on and off",
        len(saved) == 3 and saved[0] == saved[1] == saved[2],
        [len(each) for each in saved],
    )


def said_of_what_is_picked(check, root, port):
    folder = make_folder(root, "picked", {})
    plate, block = (0.08, 0.08, 0.02), (SIDE_METRES,) * 3
    write_scene(folder, "two", [
        part_xml("plate", "box", plate, (0.28, -0.08, TABLE_TOP_METRES), material="Metal"),
        part_xml("block", "box", block, (0.28, -0.08, TABLE_TOP_METRES + 0.02), material="Metal"),
        part_xml("shelf", "box", (0.06, 0.06, 0.02), (0.22, 0.12, 0.2), anchored=True),
    ])
    pick = lambda name: ["click-on World", "wait 0.1", "click-on Home", f"click-on {name}", "wait 0.1"]
    run = simulate(folder, port, [
        *open_and_wait("two"), *ON_SCREEN_ONLY, *SHOW_TOUCHES, "click-on plate", "wait 0.1", "state before",
        "click-on Play physics", "click-on shelf", "wait 0.1", "state shelf",
        "wait 4", "click-on plate", "wait 0.1", "state plate",
        "click-on block", "wait 0.1", "state block",
        "click-on Pause physics", "wait 0.1", "state paused",
        "wait 0.5", "state paused_later",
        "click-on Step", "wait 0.1", "state stepped",
        "click-on Reset", "wait 0.1", "state reset",
        "click-on block", "click-on Delete", "wait 0.1", "click-on Play physics", "wait 1.5", "click-on plate",
        "wait 0.1", "state without_block",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    of_plate, of_block = weight_newtons(plate, "Metal"), weight_newtons(block, "Metal")
    words = lambda newtons: f"{newtons:.2g} N" if newtons < 9.95 else f"{newtons:.0f} N"
    check(
        "before Play nothing is said of touches",
        not touch_summary(run["before"], "Pressed in all") and not touches_in(run["before"]),
        run["before"]["touches"],
    )
    check(
        "what hangs in the air touches nothing, and that is said",
        touch_summary(run["shelf"], "Nothing touches it.") and not touches_of(run["shelf"], "shelf"),
        run["shelf"]["touches"],
    )
    for name in ("plate", "block"): check_tidy(check, name, run[name])
    check(
        "the plate is pressed by its own weight and twice that of the block",
        touch_summary(
            run["plate"],
            "Pressed in all",
            words(of_plate + 2 * of_block),
            "by table",
            words(of_plate + of_block) + ", holds",
            "by block",
            words(of_block) + ", holds",
        ),
        menu_texts(run["plate"]),
    )
    check(
        "the block by just its weight",
        touch_summary(run["block"], "Pressed in all", words(of_block), "by plate", words(of_block) + ", holds"),
        menu_texts(run["block"]),
    )
    check(
        "while paused nothing of that changes",
        (
            run["paused"]["touches"] == run["paused_later"]["touches"] != ""
            and touch_summary(run["paused_later"], "Pressed in all", words(of_block))
        ),
        run["paused_later"]["touches"],
    )
    check(
        "nor after a step, as all rests",
        (
            touch_summary(run["stepped"], "Pressed in all", words(of_block))
            and run["stepped"]["physics_seconds"] != run["paused"]["physics_seconds"]
        ),
        run["stepped"]["touches"],
    )
    check(
        "Reset ends it",
        not touches_in(run["reset"]) and not touch_summary(run["reset"], "Pressed in all"),
        run["reset"]["touches"],
    )
    left = run["without_block"]
    check(
        "with the block deleted the plate is pressed by its own weight alone",
        (
            touch_summary(left, "Pressed in all", words(of_plate), "by table")
            and not touches_of(left, "block")
            and len(touches_of(left, "plate")) == 1
        ),
        left["touches"],
    )


def colors_on_a_slope(check, root, port):
    folder = make_folder(root, "slope", {})
    leans, long, thick, side = 22, 0.5, 0.02, 0.04
    cos, sin = math.cos(math.radians(leans)), math.sin(math.radians(leans))
    middle = (0.3, 0.2)
    slab = part_xml(
        "slope",
        "box",
        (0.3, long, thick),
        (*middle, 0.2),
        turn=(leans, 0, 0),
        material="Wood",
        anchored=True,
    )
    slab_middle = 0.2 + (long * sin + thick * cos) / 2
    along, off = 0.18, (thick + side) / 2 + 0.0003
    y, up = middle[1] + along * cos - off * sin, slab_middle + along * sin + off * cos - side * (cos + sin) / 2
    blocks = [
        part_xml(name, "box", (side,) * 3, (middle[0] + dx, y, up), turn=(leans, 0, 0), material=name.capitalize())
        for name, dx in (("rubber", -0.08), ("wood", 0.0), ("ice", 0.08))
    ]
    write_scene(folder, "slope", [slab, *blocks])
    run = simulate(folder, port, [
        *open_and_wait("slope"), *ON_SCREEN_ONLY, *SHOW_TOUCHES, "key 3", "wait 0.8",
        *(step for _ in range(12) for step in ("step", "wait 0.05")), "state all",
        "shot all",
        *(step for name in ("rubber", "wood", "ice") for step in (f"click-on {name}", "wait 0.1", f"state {name}")),
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name, said, color in (
        ("rubber", "holds", GREEN_RGB),
        ("wood", "nearly slides", AMBER_RGB),
        ("ice", "slides", RED_RGB),
    ):
        near = min(math.tan(math.radians(leans)) / math.sqrt(MATERIALS["Wood"][1] * MATERIALS[name.capitalize()][1]), 1)
        found = touches_of(run["all"], name)
        if not check(f"{name} touches the slope alone", len(found) == 1, run["all"]["touches"]): continue
        check.near(f"{name} is as near to sliding as the slope makes it", found[0].near, near, 0.03)
        check(
            f"{name}: the menu says that it {said}",
            found[0].said == said and any(text.words.endswith(f"N, {said}") for text in menu_texts(run[name])),
            menu_texts(run[name]),
        )
        seen = color_at(run["all"], folder / "all.png", found[0])
        check(
            f"{name}: the color says so as well",
            min((BLUE_RGB, GREEN_RGB, AMBER_RGB, RED_RGB), key=lambda each: math.dist(each, seen)) == color,
            seen,
        )


def an_arm_that_tips(check, root, port):
    folder = make_folder(root, "tips", {})
    write_scene(
        folder,
        "stretched",
        [],
        usual=(
            robot_xml(up=TABLE_TOP_METRES, anchored=False),
            TABLE_XML,
            robot_xml("stretched", 0.0, 0.5, 0.0, joints=JOINTS_TOO_FAR_AHEAD, anchored=False),
        ),
    )
    run = simulate(folder, port, [
        *open_and_wait("stretched"), *ON_SCREEN_ONLY, *SHOW_TOUCHES, "click-on Play physics", "wait 0.2",
        "state begins",
        "wait 5", "state lies",
        "shot lies", "click-on Reset", "wait 0.1", "state reset",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    stands, lies = touches_of(run["lies"], "SO-101"), touches_of(run["lies"], "stretched")
    check(
        "the stretched one stands on its own at first",
        any(set(touch.parts) == {"floor", "stretched"} for touch in touches_in(run["begins"])),
        run["begins"]["touches"],
    )
    weighs = EARTH_GRAVITY * sum(
        float(kilograms)
        for kilograms in re.findall(r'<mass value="([^"]+)"', (HERE / "model" / "so101_new_calib.urdf").read_text())
    )
    check.near(
        "the folded one presses the table with its weight",
        -sum(touch.push[2] for touch in stands if "table" in touch.parts),
        weighs,
        0.01 * weighs,
    )
    on_floor = [touch for touch in lies if "floor" in touch.parts]
    check(
        "the stretched one fell over and touches the floor where it lies",
        lean_degrees_of(run["lies"], "stretched") > 30 and len(on_floor) > 1,
        (lean_degrees_of(run["lies"], "stretched"), lies),
    )
    check.near("... with its weight", -sum(touch.push[2] for touch in on_floor), weighs, 0.01 * weighs)
    check("after Reset there are none", not touches_in(run["reset"]), run["reset"]["touches"])


def tidy_in_every_window(check, root, port):
    for size in ((1280, 800), (900, 600)):
        folder = make_folder(root, f"tidy-{size[0]}", {})
        run = simulate(folder, port, [
            "wait 0.3", *ON_SCREEN_ONLY, "click-on View", "wait 0.1", "click-on Show touches", "wait 0.1", "state on",
            "click-on Show touches", "wait 0.1", "state off",
            "quit",
        ], STUDIO_STYLE + ["--size", *size])
        check.ran_clean(run)
        what = f"{size[0]} x {size[1]}"
        check_tidy(check, what, run["on"])
        check(
            f"{what}: the page says what the colors mean",
            touch_summary(run["on"], "Holds", "Nearly slides", "Slides"),
            menu_texts(run["on"]),
        )
        check(f"{what}: ... only while it is on", not touch_summary(run["off"], "Holds"), menu_texts(run["off"]))


SCENARIOS = [off_until_asked, said_of_what_is_picked, colors_on_a_slope, an_arm_that_tips, tidy_in_every_window]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "touches"))
