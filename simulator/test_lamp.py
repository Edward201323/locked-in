#!/usr/bin/env python3
"""The desk lamp that can be moved, in the real program: picked, dragged, typed, undone and saved, and that shadows and highlights follow it to where they
belong in both looks. Needs no arm; about a minute and a half.

    python simulator/test_lamp.py             # everything
    python simulator/test_lamp.py shadow      # only the scenarios whose name contains this
    python simulator/test_lamp.py -v          # list every check

Works like test_play.py. `lamp` in a state is where the lamp is, in centimetres of the room, whose height begins at the top of the table that the program
starts with. The test works out by itself where the edge of a shadow has to be, and looks for it in the picture.
"""
import math
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_menu as M  # noqa: E402
import test_play as Y  # noqa: E402
import test_traced as T  # noqa: E402

BESIDE = ["hold d 0.7", "hold s 0.7", "wait 0.4"]
TOP = 3.0  # cm: how high the table is above the floor.
FLOOR = 100 * Y.FLOOR  # cm: how high the floor is in the room.
LAMP = "Desk lamp"
LIT = ["click-on View", f"click-on Light: {LAMP}", "wait 0.1", "click-on Home"]
PICKED = [f"click-on {LAMP}", "wait 0.1"]
HIGH_TABLE = 45.0  # cm: one that stands on legs. Its top is where the low one has it, so the floor of its world is lower.
LOW_FLOOR = FLOOR + TOP - HIGH_TABLE
PALE = Y.part("table", "table", (1.4, 1.2, HIGH_TABLE / 100), (0.25, 0.0, 0.0), material="Plastic", anchored=True).replace('strength="0.65"', 'strength="0"').replace('brightness="0.8"', 'brightness="0.55"')
FAR_ARM = Y.ARM.replace('x="0" y="0" up="0.03"', f'x="-0.2" y="0.35" up="{HIGH_TABLE / 100}"')


def write_with_high_table(folder, name, things) -> None:
    file = Y.write_scene(folder, name, things, usual=(FAR_ARM, PALE))
    text = file.read_text()
    assert text.count(str(Y.FLOOR)) == 1, text
    file.write_text(text.replace(str(Y.FLOOR), str(LOW_FLOOR / 100)))


def place(state: dict) -> list: return M.numbers(state, "lamp")
def put(x, y, up, floor=FLOOR) -> list: return [*M.typed("Lamp X", str(x)), *M.typed("Lamp Y", str(y)), *M.typed("Lamp up", str(round(up - floor, 2))), "wait 0.1"]
def near(a, b, cm: float) -> bool: return math.dist(a, b) <= cm


def moved_and_saved(c, root, port):
    """Picking, dragging, arrows, typing, undo, Esc, saving, opening, and when there is none or it is locked."""
    folder = M.make_folder(root, "moved", {})
    Y.write_scene(folder, "bench", [Y.part("block", "box", (0.05,) * 3, (0.25, -0.12, TOP / 100))])
    run = M.simulate(folder, port, [
        *Y.open_scene("bench"), "state other_light", *LIT, "state lit", *PICKED, "state picked", "draghandle lamp -120 60", "wait 1.6", "state dragged", "key cmd-z", "wait 0.1", "state undone",
        *PICKED, "draghandle +x 70 0", "wait 1.6", "state slid", *put(20, -30, 60), "state typed", "click-on Lamp up", "type ^1", "wait 0.1", "state too_low", "key esc", "wait 0.1",
        "key esc", "wait 0.1", "state let_go", *M.save_as("lit"), "state saved", "click-on View", "click-on Light: Studio", "wait 0.1", "click-on Home", "state studio", *M.NEW, "state new",
        *Y.open_scene("lit"), "state opened", *PICKED, "click-on Play physics", "wait 0.2", "draghandle lamp 60 0", "wait 1.6", "state playing", "click-on Reset", "wait 0.1", "state reset",
        *PICKED, "click-on Put it back", "wait 0.1", "state back", "key cmd-z", "wait 0.1", "state back_undone", "key 5", M.THERE, "wait 0.1", "state wrist", "quit"], M.STUDIO)
    c.ran_clean(run)
    listed = lambda name: LAMP in M.controls(run[name])
    usual = place(run["lit"])
    c("the lamp is in the Explorer only in its own light", not listed("other_light") and listed("lit") and not listed("studio"), "")
    c("at first it is where it always was", near(usual, (55.74, 6.71, 69.45), 0.01) and run["lit"]["lamp_was_moved"] == "0", usual)
    c("it can be picked there", run["picked"]["picked"] == LAMP and "Lamp X" in M.controls(run["picked"]), run["picked"]["picked"])
    c("... and then has a handle and arrows in the picture, also when it is out of it itself", {"lamp", "+x", "-x", "+z"} <= set(M.handles(run["picked"])), M.handles(run["picked"]))
    eye = M.Eye(run["picked"])
    way = M.plus(place(run["dragged"]), usual, -1)
    depth = M.along(M.plus(usual, eye.at, -1), eye.forward)
    expected = [-120 / eye.points_per_slope * depth, -60 / eye.points_per_slope * depth, 0]
    got = [M.along(way, axis) for axis in (eye.right, eye.up, eye.forward)]
    c("dragged by its handle it goes as far as the mouse, neither nearer nor farther away", near(got, expected, 0.6), (got, expected))
    c("... which one undo takes back", near(place(run["undone"]), usual, 1e-3) and run["undone"]["lamp_was_moved"] == "0", place(run["undone"]))
    slid = M.plus(place(run["slid"]), usual, -1)
    c("an arrow slides it along that axis alone", abs(slid[0]) > 3 and abs(slid[1]) + abs(slid[2]) < 1e-3, slid)
    c("typed numbers put it there", near(place(run["typed"]), (20, -30, 60), 0.02), place(run["typed"]))
    c("... but not into the table", near(place(run["too_low"]), (20, -30, 60), 0.02), place(run["too_low"]))
    c("Esc lets go of it", run["let_go"]["picked"] == "", run["let_go"]["picked"])
    c("moving it is something to save", run["typed"]["scene_unsaved"] == "1" and run["saved"]["scene_unsaved"] == "0", (run["typed"]["scene_unsaved"], run["saved"]["scene_unsaved"]))
    c("a new world has it in its usual place", near(place(run["new"]), usual, 1e-3), place(run["new"]))
    c("the saved one has it where it was put, and its light on", near(place(run["opened"]), place(run["saved"]), 1e-3) and listed("opened") and run["opened"]["scene_unsaved"] == "0", place(run["opened"]))
    c("while physics is on it stays, like the rest of the world", near(place(run["playing"]), place(run["opened"]), 1e-3) and near(place(run["reset"]), place(run["opened"]), 1e-3), place(run["playing"]))
    c("it can be put back, and that undone", near(place(run["back"]), usual, 1e-3) and near(place(run["back_undone"]), place(run["opened"]), 1e-3), (place(run["back"]), place(run["back_undone"])))
    c("from the wrist nothing of it is in the picture", not M.handles(run["wrist"]), M.handles(run["wrist"]))


BLOCK, HIGH = (25.0, 14.0), 12.0
LAMPS = {"front": (62.0, -38.0, 62.0), "left": (20.0, 62.0, 58.0), "high": (-18.0, -30.0, 88.0)}


def light_along(folder, state: dict, name: str, begin, way, lengths) -> list:
    """How bright the table is at these distances from a place on it, each an average across the way."""
    wide, high, rows = M.png_pixels(folder / f"{name}.png")
    eye, per_point = M.Eye(state), high / M.numbers(state, "window")[1]
    beside = [-way[1], way[0], 0]
    out = []
    for far in lengths:
        total = 0
        for aside in range(-6, 7):
            x, y = eye.on_screen(M.plus(M.plus(begin, way, far), beside, aside * 0.1))
            i, k = int(x * per_point), int(y * per_point)
            total += sum(rows[k][3 * i:3 * i + 3]) / 3
        out.append(total / 13)
    return out


def edge_in(lengths, light) -> float:
    """Where the light is halfway between the darkest and the brightest."""
    half = (min(light) + max(light)) / 2
    for (a, dark), (b, bright) in zip(zip(lengths, light), zip(lengths[1:], light[1:])):
        if dark < half <= bright: return a + (b - a) * (half - dark) / (bright - dark)
    return float("nan")


def shadow_falls_where_it_should(c, root, port):
    """The far edge of a block's shadow, for three places of the lamp, in both looks and worked out."""
    folder = M.make_folder(root, "shadow", {})
    write_with_high_table(folder, "bench", [Y.part("block", "box", (0.05, 0.05, HIGH / 100), (BLOCK[0] / 100, BLOCK[1] / 100, HIGH_TABLE / 100))])
    top = FLOOR + TOP
    edges = {}
    for style in ("studio", "traced"):
        done = [T.DONE] if style == "traced" else ["wait 0.5"]
        steps = [step for name, at in LAMPS.items() for step in (*PICKED, *put(*at, LOW_FLOOR), "click-on Workspace", *done, f"state {name}", f"shot {style}_{name}", "wait 0.2")]
        looks = ["click-on View", "click-on Traced", "click-on Home"] if style == "traced" else []
        run = M.simulate(folder, port, [*Y.open_scene("bench"), *LIT, "key 4", M.THERE, *BESIDE, *looks, *steps, "quit"], ["--style", "studio", "--size", 1200, 760], timeout=200)
        c.ran_clean(run)
        for name, lamp in LAMPS.items():
            c.near(f"{style}, {name}: the lamp is there", math.dist(place(run[name]), lamp), 0, 0.02)
            across = [BLOCK[0] - lamp[0], BLOCK[1] - lamp[1]]
            along = max(range(2), key=lambda k: abs(across[k]))
            side = [0, 0]
            side[along] = math.copysign(2.5, across[along])
            corner = [BLOCK[0] + side[0], BLOCK[1] + side[1], top + HIGH]
            share = HIGH / (lamp[2] - corner[2])
            lands = [corner[0] + share * (corner[0] - lamp[0]), corner[1] + share * (corner[1] - lamp[1]), top]
            way = [side[0] / 2.5, side[1] / 2.5, 0]
            lengths = [n / 20 for n in range(-50, 51)]
            edges[style, name] = edge_in(lengths, light_along(folder, run[name], f"{style}_{name}", lands, way, lengths))
            c.near(f"{style}, {name}: the edge of the shadow is where it belongs, in cm", edges[style, name], 0, 0.5)
    for name in LAMPS:
        c(f"{name}: in both looks the edge is on the same spot, to 5 mm", abs(edges["studio", name] - edges["traced", name]) < 0.5, (edges["studio", name], edges["traced", name]))


def highlight_follows(c, root, port):
    """The bright spot of the lamp on a ball, in both looks."""
    folder = M.make_folder(root, "shine", {})
    middle, radius = [25.0, 0.0, FLOOR + TOP + 6], 6.0
    write_with_high_table(folder, "bench", [Y.part("ball", "ball", (0.12,) * 3, (0.25, 0.0, HIGH_TABLE / 100)).replace('brightness="0.8"', 'brightness="0.25"')])
    seen = {}
    for style in ("studio", "traced"):
        done = [T.DONE] if style == "traced" else ["wait 0.5"]
        looks = ["click-on View", "click-on Traced", "click-on Home"] if style == "traced" else []
        steps = [step for name, at in LAMPS.items() for step in (*PICKED, *put(*at, LOW_FLOOR), "click-on Workspace", *done, f"state {name}", f"shot {style}_{name}", "wait 0.2")]
        run = M.simulate(folder, port, [*Y.open_scene("bench"), *LIT, "key 4", M.THERE, *BESIDE, *looks, *steps, "quit"], ["--style", "studio", "--size", 1200, 760], timeout=200)
        c.ran_clean(run)
        for name, lamp in LAMPS.items():
            eye = M.Eye(run[name])
            unit = lambda v: [x / math.hypot(*v) for x in v]
            normal = [0, 0, 1]
            for _ in range(30):
                at = M.plus(middle, normal, radius)
                normal = unit(M.plus(unit(M.plus(lamp, at, -1)), unit(M.plus(eye.at, at, -1))))
            wide, high, rows = M.png_pixels(folder / f"{style}_{name}.png")
            per_point = high / M.numbers(run[name], "window")[1]
            x, y = eye.on_screen(middle)
            points = radius * eye.points_per_slope / M.along(M.plus(middle, eye.at, -1), eye.forward)
            spots = [(sum(rows[k][3 * i:3 * i + 3]), i, k) for k in range(int((y - points) * per_point), int((y + points) * per_point), 2) for i in range(int((x - points) * per_point), int((x + points) * per_point), 2)
                     if math.hypot(i / per_point - x, k / per_point - y) < 0.85 * points]
            brightest = max(spots)[0]
            bright = [(i / per_point, k / per_point) for light, i, k in spots if light > 0.97 * brightest]
            seen[style, name] = (sum(i for i, _ in bright) / len(bright), sum(k for _, k in bright) / len(bright))
            off = math.dist(seen[style, name], eye.on_screen(M.plus(middle, normal, radius))) / points
            c(f"{style}, {name}: the lamp mirrors where it should on the ball", off < 0.12, f"{off:.3f} of its radius away")
        spots_apart = min(math.dist(seen[style, a], seen[style, b]) for a in LAMPS for b in LAMPS if a != b) / points
        c(f"{style}: the spot moves with the lamp", spots_apart > 0.25, f"{spots_apart:.2f} of its radius")


def rests_in_full(c, root, port):
    """While the lamp moves its light is worked out more coarsely. Once it rests the picture is the one of a world that was opened with it there."""
    folder = M.make_folder(root, "rests", {})
    write_with_high_table(folder, "bench", [Y.part("block", "box", (0.05, 0.05, 0.05), (0.25, 0.14, HIGH_TABLE / 100))])
    looked_at = ["click-on View", "wait 0.6"]
    run = M.simulate(folder, port, [*Y.open_scene("bench"), *LIT, *PICKED, "draghandle lamp -120 60", "wait 2", *M.save_as("lit"), *looked_at, "shot rests", "wait 0.2", "state rests", "click-on Light: Studio", "wait 0.1", "click-on Home", *M.NEW, *Y.open_scene("lit"), *looked_at, "shot opened", "wait 0.2",
                                    "state opened", "quit"], M.STUDIO)
    c.ran_clean(run)
    rests, opened = (M.png_pixels(folder / f"{name}.png") for name in ("rests", "opened"))
    across = int(M.number(run["rests"], "view_width") * rests[1] / M.numbers(run["rests"], "window")[1])
    rows = range(rests[1] // 6, rests[1] * 5 // 6)
    differing = sum(a != b for k in rows for a, b in zip(rests[2][k][:3 * across], opened[2][k][:3 * across]))
    c("at rest it is as if the world had been opened with the lamp there", near(place(run["rests"]), place(run["opened"]), 1e-3) and differing == 0, f"{differing} values differ")


SCENARIOS = [moved_and_saved, shadow_falls_where_it_should, highlight_follows, rests_in_full]


if __name__ == "__main__":
    sys.exit(M.run_in_turns([M.named_in_the_command(SCENARIOS)], "lamp"))
