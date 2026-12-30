#!/usr/bin/env python3
"""Where things touch and how hard they press, as the program shows it on its View page's wish. Needs no arm; about half a minute.

    python simulator/test_touches.py            # everything
    python simulator/test_touches.py slope      # only the scenarios whose name contains this
    python simulator/test_touches.py -v         # list every check

Works like test_play.py. `touches` in a state has each touch that is shown: both parts, where, how hard they press, the whole push on the second, how
near it is to sliding, what the menu says of it, and if something is in front of it. The first of the two parts is the one that presses. That these numbers are right is for simulator_tests.
"""
import math
import pathlib
import re
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_menu as M  # noqa: E402
import test_play as Y  # noqa: E402
import test_play_arm as R  # noqa: E402
import test_play_loose as L  # noqa: E402

BLUE, GREEN, AMBER, RED = (0x2F, 0x9B, 0xFF), (0x3C, 0xCB, 0x6E), (0xFF, 0xB2, 0x1E), (0xFF, 0x2A, 0x2A)
SHOW = ["click-on View", "wait 0.1", "click-on Show touches", "wait 0.1", "click-on Home", "wait 0.1"]
SIDE = 0.05


class Touch:
    def __init__(self, text: str):
        both, at, newtons, push, near, self.said, self.behind = text.split(":")
        self.parts = both.split("+")
        self.at, self.push = [float(word) for word in at.split()], [float(word) for word in push.split()]
        self.newtons, self.near = float(newtons), float(near)

    def __repr__(self): return f"{'+'.join(self.parts)} {self.newtons:.3f} N at {self.at}, {self.said} ({self.near:.2f}) {self.behind}"


def touches(state: dict) -> list[Touch]: return [Touch(text) for text in state["touches"].split("|") if text]


def of(state: dict, name: str) -> list[Touch]: return [touch for touch in touches(state) if name in touch.parts]


def is_said(state: dict, *words: str) -> bool: return all(M.says(state, each) for each in words)


def weight(size, material: str) -> float:
    return size[0] * size[1] * size[2] * Y.MATERIALS[material][0] * Y.EARTH


def color_at(state: dict, picture: pathlib.Path, touch: Touch) -> tuple:
    """Of the pixel where a touch's dot has its middle, by where the camera stands."""
    wide, high, rows = M.png_pixels(picture)
    x, y = M.Eye(state).on_screen(touch.at)
    each = wide / M.numbers(state, "window")[0]
    at = 3 * int(x * each)
    return tuple(rows[int(y * each)][at:at + 3])


def is_like(color, wanted, by=12) -> bool: return max(abs(a - b) for a, b in zip(color, wanted)) <= by


def off_until_asked(c, root, port):
    """Off at the start. The tick box changes what is drawn over the picture, not the picture that is saved, and off again all is as before."""
    folder = M.make_folder(root, "off", {})
    Y.write_scene(folder, "block", [Y.part("block", "box", (SIDE,) * 3, (0.25, -0.08, Y.TABLE_TOP), material="Metal")])
    shown = ["wait 3.2", "state {0}", "shot {0}", "key p", "wait 0.4"]  # When what was said has gone.
    run = M.simulate(folder, port, [
        *Y.open_scene("block"), *R.ON_SCREEN_ONLY, "click-on Play physics", "wait 1", "click-on Pause physics", *(step.format("off") for step in shown),
        *SHOW, *(step.format("on") for step in shown), *SHOW, *(step.format("off_again") for step in shown), "quit"], M.STUDIO)
    c.ran_clean(run)
    off, on, again = (run[name] for name in ("off", "on", "off_again"))
    c("nothing is shown until one asks", off["shows_touches"] == "0" and not touches(off) and off["physics"] == "paused", off["touches"])
    c("the tick box shows them, also while paused", on["shows_touches"] == "1" and len(of(on, "block")) == 1, on["touches"])
    c("off again there are none", again["shows_touches"] == "0" and not touches(again), again["touches"])
    # All of the window but the number of pictures a second, in the corner of the view.
    def but_the_frame_rate(name):
        wide, _, rows = M.png_pixels(folder / f"{name}.png")
        each, view = wide / M.numbers(run[name], "window")[0], M.number(run[name], "view_width")
        left, right = 3 * round((view - 90) * each), 3 * round(view * each)
        return [row[:left] + row[right:] if y < 30 * each else row for y, row in enumerate(rows)]
    windows = {name: but_the_frame_rate(name) for name in ("off", "on", "off_again")}
    c("the window is the same as before to the last bit when it is off again", windows["off"] == windows["off_again"])
    c("... and not while it is on", windows["on"] != windows["off"])
    dot = color_at(on, folder / "on.png", of(on, "block")[0])
    c("the dot is where they touch, in the color of what holds", is_like(dot, BLUE), dot)
    saved = [file.read_bytes() for file in sorted((folder / "shots").glob("*.png"))]
    c("a picture that is saved is the same with it on and off", len(saved) == 3 and saved[0] == saved[1] == saved[2], [len(each) for each in saved])


def said_of_what_is_picked(c, root, port):
    """The menu says how hard the picked part is pressed in all, by what, and if it slides. After Pause that stays, and after Reset it is gone."""
    folder = M.make_folder(root, "picked", {})
    plate, block = (0.08, 0.08, 0.02), (SIDE,) * 3
    Y.write_scene(folder, "two", [Y.part("plate", "box", plate, (0.28, -0.08, Y.TABLE_TOP), material="Metal"), Y.part("block", "box", block, (0.28, -0.08, Y.TABLE_TOP + 0.02), material="Metal"),
                                  Y.part("shelf", "box", (0.06, 0.06, 0.02), (0.22, 0.12, 0.2), anchored=True)])
    pick = lambda name: ["click-on World", "wait 0.1", "click-on Home", f"click-on {name}", "wait 0.1"]
    run = M.simulate(folder, port, [
        *Y.open_scene("two"), *R.ON_SCREEN_ONLY, *SHOW, "click-on plate", "wait 0.1", "state before", "click-on Play physics", "click-on shelf", "wait 0.1", "state shelf", "wait 4", "click-on plate", "wait 0.1", "state plate", "click-on block", "wait 0.1", "state block", "click-on Pause physics", "wait 0.1", "state paused", "wait 0.5", "state paused_later",
        "click-on Step", "wait 0.1", "state stepped", "click-on Reset", "wait 0.1", "state reset",
        "click-on block", "click-on Delete", "wait 0.1", "click-on Play physics", "wait 1.5", "click-on plate", "wait 0.1", "state without_block", "quit"], M.STUDIO)
    c.ran_clean(run)
    of_plate, of_block = weight(plate, "Metal"), weight(block, "Metal")
    words = lambda newtons: f"{newtons:.2g} N" if newtons < 9.95 else f"{newtons:.0f} N"
    c("before Play nothing is said of touches", not is_said(run["before"], "Pressed in all") and not touches(run["before"]), run["before"]["touches"])
    c("what hangs in the air touches nothing, and that is said", is_said(run["shelf"], "Nothing touches it.") and not of(run["shelf"], "shelf"), run["shelf"]["touches"])
    for name in ("plate", "block"): M.is_tidy(c, name, run[name])
    c("the plate is pressed by its own weight and twice that of the block", is_said(run["plate"], "Pressed in all", words(of_plate + 2 * of_block), "by table", words(of_plate + of_block) + ", holds", "by block", words(of_block) + ", holds"),
      M.texts(run["plate"]))
    c("the block by just its weight", is_said(run["block"], "Pressed in all", words(of_block), "by plate", words(of_block) + ", holds"), M.texts(run["block"]))
    c("while paused nothing of that changes", run["paused"]["touches"] == run["paused_later"]["touches"] != "" and is_said(run["paused_later"], "Pressed in all", words(of_block)), run["paused_later"]["touches"])
    c("nor after a step, as all rests", is_said(run["stepped"], "Pressed in all", words(of_block)) and run["stepped"]["physics_seconds"] != run["paused"]["physics_seconds"], run["stepped"]["touches"])
    c("Reset ends it", not touches(run["reset"]) and not is_said(run["reset"], "Pressed in all"), run["reset"]["touches"])
    left = run["without_block"]
    c("with the block deleted the plate is pressed by its own weight alone", is_said(left, "Pressed in all", words(of_plate), "by table") and not of(left, "block") and len(of(left, "plate")) == 1, left["touches"])


def colors_on_a_slope(c, root, port):
    """Four blocks on a slope of 22 degrees: rubber holds, wood nearly slides, and ice slides, as is said and seen."""
    folder = M.make_folder(root, "slope", {})
    leans, long, thick, side = 22, 0.5, 0.02, 0.04
    cos, sin = math.cos(math.radians(leans)), math.sin(math.radians(leans))
    middle = (0.3, 0.2)
    slab = Y.part("slope", "box", (0.3, long, thick), (*middle, 0.2), turn=(leans, 0, 0), material="Wood", anchored=True)
    slab_middle = 0.2 + (long * sin + thick * cos) / 2
    along, off = 0.18, (thick + side) / 2 + 0.0003
    y, up = middle[1] + along * cos - off * sin, slab_middle + along * sin + off * cos - side * (cos + sin) / 2
    blocks = [Y.part(name, "box", (side,) * 3, (middle[0] + dx, y, up), turn=(leans, 0, 0), material=name.capitalize()) for name, dx in (("rubber", -0.08), ("wood", 0.0), ("ice", 0.08))]
    Y.write_scene(folder, "slope", [slab, *blocks])
    run = M.simulate(folder, port, [*Y.open_scene("slope"), *R.ON_SCREEN_ONLY, *SHOW, "key 3", "wait 0.8", *(step for _ in range(12) for step in ("step", "wait 0.05")), "state all", "shot all",
                                    *(step for name in ("rubber", "wood", "ice") for step in (f"click-on {name}", "wait 0.1", f"state {name}")), "quit"], M.STUDIO)
    c.ran_clean(run)
    for name, said, color in (("rubber", "holds", GREEN), ("wood", "nearly slides", AMBER), ("ice", "slides", RED)):
        near = min(math.tan(math.radians(leans)) / math.sqrt(Y.MATERIALS["Wood"][1] * Y.MATERIALS[name.capitalize()][1]), 1)
        found = of(run["all"], name)
        if not c(f"{name} touches the slope alone", len(found) == 1, run["all"]["touches"]): continue
        c.near(f"{name} is as near to sliding as the slope makes it", found[0].near, near, 0.03)
        c(f"{name}: the menu says that it {said}", found[0].said == said and any(text.words.endswith(f"N, {said}") for text in M.texts(run[name])), M.texts(run[name]))
        seen = color_at(run["all"], folder / "all.png", found[0])  # It goes over from the first to the second bit by bit.
        c(f"{name}: the color says so as well", min((BLUE, GREEN, AMBER, RED), key=lambda each: math.dist(each, seen)) == color, seen)


def an_arm_that_tips(c, root, port):
    """A loose arm stretched far out. Its touches go to the edge of its base, and then to where it lies."""
    folder = M.make_folder(root, "tips", {})
    Y.write_scene(folder, "stretched", [], usual=(L.robot(up=Y.TABLE_TOP, anchored=False), Y.TABLE, L.robot("stretched", 0.0, 0.5, 0.0, joints=L.STRETCHED, anchored=False)))
    run = M.simulate(folder, port, [*Y.open_scene("stretched"), *R.ON_SCREEN_ONLY, *SHOW, "click-on Play physics", "wait 0.2", "state begins", "wait 5", "state lies", "shot lies",
                                    "click-on Reset", "wait 0.1", "state reset", "quit"], M.STUDIO)
    c.ran_clean(run)
    stands, lies = of(run["lies"], "SO-101"), of(run["lies"], "stretched")
    c("the stretched one stands on its own at first", any(set(touch.parts) == {"floor", "stretched"} for touch in touches(run["begins"])), run["begins"]["touches"])
    weighs = Y.EARTH * sum(float(kilograms) for kilograms in re.findall(r'<mass value="([^"]+)"', (HERE / "model" / "so101_new_calib.urdf").read_text()))
    c.near("the folded one presses the table with its weight", -sum(touch.push[2] for touch in stands), weighs, 0.01 * weighs)
    on_floor = [touch for touch in lies if "floor" in touch.parts]
    c("the stretched one fell over and touches the floor where it lies", L.leaning(run["lies"], "stretched") > 30 and len(on_floor) > 1, (L.leaning(run["lies"], "stretched"), lies))
    c.near("... with its weight", -sum(touch.push[2] for touch in on_floor), weighs, 0.01 * weighs)
    c("after Reset there are none", not touches(run["reset"]), run["reset"]["touches"])


def tidy_in_every_window(c, root, port):
    """The View page with the key to the colors has room in small windows and in both looks."""
    for size in ((1280, 800), (900, 600)):
        folder = M.make_folder(root, f"tidy-{size[0]}", {})
        run = M.simulate(folder, port, ["wait 0.3", *R.ON_SCREEN_ONLY, "click-on View", "wait 0.1", "click-on Show touches", "wait 0.1", "state on", "click-on Show touches", "wait 0.1", "state off", "quit"], M.STUDIO + ["--size", *size])
        c.ran_clean(run)
        what = f"{size[0]} x {size[1]}"
        M.is_tidy(c, what, run["on"])
        c(f"{what}: the page says what the colors mean", is_said(run["on"], "Holds", "Nearly slides", "Slides"), M.texts(run["on"]))
        c(f"{what}: ... only while it is on", not is_said(run["off"], "Holds"), M.texts(run["off"]))


SCENARIOS = [off_until_asked, said_of_what_is_picked, colors_on_a_slope, an_arm_that_tips, tidy_in_every_window]


if __name__ == "__main__":
    sys.exit(M.run_in_turns([M.named_in_the_command(SCENARIOS)], "touches"))
