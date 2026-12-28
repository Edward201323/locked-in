#!/usr/bin/env python3
"""The 10 cm grid of each thing, in the real program: its box in Properties and the key G, saved, copied and undone, and that its lines lie where they
should, in both looks and from the wrist. Needs no arm; about two minutes.

    python simulator/test_grid.py             # everything
    python simulator/test_grid.py lines       # only the scenarios whose name contains this
    python simulator/test_grid.py -v          # list every check

Works like test_play.py. `grids` in a state are the things whose box is ticked. The camera of each picture is in the state too, so the test works out by
itself where the lines have to be, and looks there and between them.
"""
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_menu as M  # noqa: E402
import test_play as Y  # noqa: E402
import test_traced as T  # noqa: E402

TOP = 3.0  # cm: how high the table is.
TABLE = Y.part("table", "table", (0.9, 0.7, TOP / 100), (0.2, 0.0, 0.0), material="Wood", anchored=True)
CELL = 10.0


def thing(name: str, shape: str, size, at, turn=(0, 0, 0), more="") -> str:
    """Sizes and places in centimetres."""
    line = Y.part(name, shape, tuple(v / 100 for v in size), tuple(v / 100 for v in at), turn)
    return line.replace("/>", f" {more}/>")


def begin(root, name: str, things: list, usual=(Y.ARM, TABLE)) -> tuple:
    folder = M.make_folder(root, name, {})
    Y.write_scene(folder, "bench", things, usual=usual)
    return folder, [*Y.open_scene("bench"), "state start"]


def grids(run, state: str) -> set:
    return set(run[state]["grids"].split("|")) - {""}


def each_thing_has_its_own(c, root, port):
    """The box of each kind of thing, G, undo, copy, save and open, and what has none."""
    kinds = {"block": ("box", (5, 5, 5)), "ball": ("ball", (5, 5, 5)), "can": ("cylinder", (5, 5, 6)), "tray": ("bin", (12, 10, 5))}
    places = {name: (12 + 13 * i, -25, TOP) for i, name in enumerate(kinds)}
    folder, opened = begin(root, "own", [thing(name, shape, size, places[name]) for name, (shape, size) in kinds.items()])
    tiles = ("Box with lid", "Table")
    names = (*kinds, "table")
    run = M.simulate(folder, port, [
        *opened, *(step for name in names for step in (f"click-on {name}", "wait 0.1", f"click-on {M.GRID}", "wait 0.1", f"state {name}_on", "key g", "wait 0.1", f"state {name}_off", "key cmd-z", "wait 0.1", f"state {name}_undone", "key g")),
        *(step for tile in tiles for step in ("click-on Toolbox", f"click-on {tile}", "key enter", "click-on Home", "wait 0.1", f"click-on {M.GRID}", "wait 0.1", f"state {tile}")), "key cmd-z", "wait 0.1", "state undone",
        "quit"], M.STUDIO)
    c.ran_clean(run)
    folder, opened = begin(root, "kept", [thing("block", "box", (5, 5, 5), (25, -20, TOP))])
    again = M.simulate(folder, port, [
        *opened, "click-on block", "wait 0.1", "key g", "click-on Copy", "wait 0.1", "state copied", "click-on SO-101", "wait 0.1", "state arm", "key g", "wait 0.1", "state arm_g", "click-on Workspace", "wait 0.1", "key g", "wait 0.1", "state no_pick",
        "click-on View", "wait 0.1", "state view_page", "click-on Home", "click-on Workspace", M.SCENE_NAME, "wait 0.1", "type ^kept", "click-on Save", "wait 0.1", M.READ, "state saved",
        "click-on block", "click-on Play physics", "wait 0.2", "key g", "wait 0.1", "state playing", "click-on Reset", "wait 0.1", *M.NEW, "state new", *Y.open_scene("kept"), "state opened", "quit"], M.STUDIO)
    c.ran_clean(again)
    c("none is on at first", not grids(run, "start"), run["start"]["grids"])
    for name in names:
        c(f"{name}: its box switches its own grid, and G switches it off", grids(run, f"{name}_on") == {name} and not grids(run, f"{name}_off"), (grids(run, f"{name}_on"), grids(run, f"{name}_off")))
        c(f"{name}: ... each in one step to undo", grids(run, f"{name}_undone") == {name}, grids(run, f"{name}_undone"))
    c("a thing that opens and a second table have it too", grids(run, "Table") == {"box-with-lid-1", "table-2"}, grids(run, "Table"))
    c("... and one undo takes the last one off", grids(run, "undone") == {"box-with-lid-1"}, grids(run, "undone"))
    c("a copy has it as well", len(grids(again, "copied")) == 2 and "block" in grids(again, "copied"), grids(again, "copied"))
    c("an SO-101 has no box for it, and G says so", M.GRID not in M.controls(again["arm"]) and M.says(again["arm_g"], "An SO-101 has no grid.") and grids(again, "arm_g") == grids(again, "copied"), again["arm_g"]["status"])
    c("with nothing picked G switches that of the first table", grids(again, "no_pick") == grids(again, "copied") | {"table"}, grids(again, "no_pick"))
    c("the View page has none any more", not any("grid" in words for words in M.controls(again["view_page"])), M.controls(again["view_page"]))
    c("while physics is on it is locked, like the rest of the world", grids(again, "playing") == grids(again, "saved") and M.says(again["playing"], "While physics is on, the world cannot be changed. Reset physics first."), again["playing"]["status"])
    c("a new world has none", not grids(again, "new"), grids(again, "new"))
    c("saved and opened again they are as they were", grids(again, "opened") == grids(again, "saved") == grids(again, "no_pick") and again["opened"]["scene_unsaved"] == "0", (grids(again, "saved"), grids(again, "opened")))


class Spots:
    """Places on a box or a table top where a line has to be, and places between the lines, as spots on screen that this eye sees."""

    def __init__(self, state: dict, name: str, only_top=False, crossing=(0, 0), margin=1.0, where=lambda u, v: True):
        part, eye = M.things(state)[name], M.Eye(state)
        axes, half = M.turned_axes(part.turns), [side / 2 for side in part.size]
        self.on, self.off = [], []
        for axis in ((2,) if only_top else range(3)):
            for end in ((1,) if only_top else (1, -1)):
                out = [end * v for v in axes[axis]]
                middle = M.plus(part.middle, out, half[axis])
                if M.along(out, M.plus(eye.at, middle, -1)) <= 0.25 * M.along(M.plus(eye.at, middle, -1), M.plus(eye.at, middle, -1)) ** 0.5: continue
                a, b = (k for k in range(3) if k != axis)
                shift = {a: crossing[0], b: crossing[1]}
                reach = {k: half[k] - margin for k in (a, b)}
                room = lambda u, v: eye.on_screen(M.plus(M.plus(middle, axes[a], u), axes[b], v))
                steps = lambda k: [n * 0.5 for n in range(int(-reach[k] * 2), int(reach[k] * 2) + 1)]
                away = lambda k, at: abs((at - shift[k] + CELL / 2) % CELL - CELL / 2)
                for u in steps(a):
                    for v in steps(b):
                        if not where(u, v): continue
                        to_lines = sorted((away(a, u), away(b, v)))
                        if to_lines[0] < 1e-6 and to_lines[1] > 0.6: self.on.append(room(u, v))
                        if to_lines[0] > 0.9: self.off.append(room(u, v))
        self.scale = eye
        self.view = lambda spot: 12 < spot[0] < eye.width - 12 and 60 < spot[1] < eye.height - 60


def shares_changed(folder, state: dict, without: str, with_: str, spots: Spots, area=None) -> tuple:
    """Of the places on the lines and of those between them, the share where the two pictures differ, and how many there are."""
    wide, high, before = M.png_pixels(folder / f"{without}.png")
    after = M.png_pixels(folder / f"{with_}.png")[2]
    per_point = high / M.numbers(state, "window")[1]

    def differs(spot, around: int) -> bool:
        x, y = int(spot[0] * per_point), int(spot[1] * per_point)
        near = [(i, k) for i in range(x - around, x + around + 1) for k in range(y - around, y + around + 1)]
        return any(sum(abs(before[k][3 * i + rgb] - after[k][3 * i + rgb]) for rgb in range(3)) > 40 for i, k in near)
    seen = lambda all_spots: [spot for spot in all_spots if spots.view(spot) and (area is None or area(spot))]
    on, off = seen(spots.on), seen(spots.off)
    share = lambda which, around: sum(differs(spot, around) for spot in which) / max(len(which), 1)
    return share(on, 1), share(off, 0), len(on), len(off)


LOOKS = {"studio": [], "traced": ["click-on Traced", T.DONE]}


def pictures(style: str, state: str, name: str) -> list:
    """One without the grid of a thing and one with it, and the state of that moment."""
    done = [T.DONE] if style == "traced" else ["wait 0.4"]
    return [f"click-on {name}", "click-on Select", "click-on Workspace", *done, f"shot {state}_without", "wait 0.2", f"click-on {name}", "key g", "click-on Workspace", *done, f"state {state}", f"shot {state}_with", "wait 0.2", "key cmd-z"]


def lines_on_a_turned_block(c, root, port):
    """In the same places in both looks, on every face that is seen."""
    folder, opened = begin(root, "block", [thing("block", "box", (28, 16, 24), (40, -8, 6), (12, -18, 35))])
    for style in LOOKS:
        run = M.simulate(folder, port, [*opened, "click-on View", *LOOKS[style], "click-on Home", *pictures(style, style, "block"), "quit"], ["--style", "studio", "--size", 1100, 700], timeout=200)
        c.ran_clean(run)
        spots = Spots(run[style], "block")
        on, off, count, between = shares_changed(folder, run[style], f"{style}_without", f"{style}_with", spots)
        c(f"{style}: many places of three faces are looked at", count > 60 and between > 300, (count, between))
        c(f"{style}: where a line belongs there is one", on > 0.97, f"{on:.3f} of {count}")
        c(f"{style}: ... and none between them", off < 0.01, f"{off:.3f} of {between}")


def lines_from_the_wrist(c, root, port):
    """The same block as the camera at the gripper sees it."""
    pose = "pose 0 -20 40 60 0 0.5"
    folder, opened = begin(root, "wrist", [thing("block", "box", (28, 26, 4), (34, 0, TOP), (0, 0, 25))])
    for style in LOOKS:
        run = M.simulate(folder, port, [*opened, pose, "key 5", M.THERE, "click-on View", *LOOKS[style], "click-on Home", *pictures(style, style, "block"), "quit"], ["--style", "studio", "--size", 1100, 700], timeout=200)
        c.ran_clean(run)
        c(f"{style}: it is seen from the wrist", run[style]["from_wrist"] == "1", run[style]["from_wrist"])
        spots = Spots(run[style], "block", only_top=True)
        on, off, count, between = shares_changed(folder, run[style], f"{style}_without", f"{style}_with", spots, area=lambda spot: spot[1] < 0.55 * run_height(run[style]))
        c(f"{style}: some of its top is seen past the gripper", count > 15 and between > 60, (count, between))
        c(f"{style}: where a line belongs there is one, but for where the gripper hides it", on > 0.8, f"{on:.3f} of {count}")
        c(f"{style}: ... and none between them", off < 0.01, f"{off:.3f} of {between}")


def run_height(state: dict) -> float: return M.numbers(state, "window")[1]


def an_old_world(c, root, port):
    """Worlds from before each thing had its own: the grid is on all tables, where it was, and on nothing else."""
    folder = M.make_folder(root, "old", {})
    slab = Y.TABLE.replace('painted="true"', 'painted="false"').replace('look="Wood"', 'look="Table top"')
    for name, table, crossing in (("plain slab", slab, -9.0), ("wood", TABLE, 0.0)):
        Y.write_scene(folder, name, [thing("block", "box", (5, 5, 5), (25, -12, TOP)), thing("side", "table", (30, 30, 3), (75, 60, 0))], usual=(Y.ARM, table))
        file = folder / "scenes" / name / "scene.xml"
        old = file.read_text()
        for value in ("false", "true"):
            file.write_text(old.replace('table_grid="false"', f'table_grid="{value}"'))
            run = M.simulate(folder, port, [*Y.open_scene(name), "click-on Workspace", "wait 0.4", f"state {value}", f"shot {value}", "wait 0.2", *(["key cmd-z", "wait 0.1", "state undone"] if value == "true" else []), "quit"], M.STUDIO)
            c.ran_clean(run)
            if value == "true": grid_on = run
            c(f"{name}: an old world with it {'on' if value == 'true' else 'off'} has it on {'its tables' if value == 'true' else 'nothing'}", grids(run, value) == ({"table", "side"} if value == "true" else set()), grids(run, value))
        c(f"{name}: ... and counts as saved", grid_on["true"]["scene_unsaved"] == "0", grid_on["true"]["scene_unsaved"])
        spots = Spots(grid_on["true"], "table", only_top=True, crossing=(crossing, 0), margin=2.0, where=lambda u, v: u > 8 or v < -10)
        on, off, count, between = shares_changed(folder, grid_on["true"], "false", "true", spots)
        c(f"{name}: where the arm hides nothing, the lines are where they were", on > 0.97 and count > 60, f"{on:.3f} of {count}")
        c(f"{name}: ... and none between them", off < 0.01, f"{off:.3f} of {between}")


SCENARIOS = [each_thing_has_its_own, lines_on_a_turned_block, lines_from_the_wrist, an_old_world]


if __name__ == "__main__":
    sys.exit(M.run_in_turns([M.named_in_the_command(SCENARIOS)], "grid"))
