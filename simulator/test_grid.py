#!/usr/bin/env python3

import sys

import scene_files
from camera import Eye, add, dot, turned_axes
from menu_state import controls, numbers, things
from menu_steps import GRID_LABEL, NEW_WORLD, WAIT_FOR_CAMERA, save_as
from pictures import png_pixels
from scene_files import ARM_XML, open_and_wait, part_xml, write_scene
from simulator_run import STUDIO_STYLE, chosen_scenarios, make_folder, run_in_turns, simulate
from test_traced import WAIT_UNTIL_TRACED

TABLE_TOP_CM = 3.0
GRID_TABLE_XML = part_xml(
    "table",
    "table",
    (0.9, 0.7, TABLE_TOP_CM / 100),
    (0.2, 0.0, 0.0),
    material="Wood",
    anchored=True,
)
CELL_CM = 10.0


def thing_cm_xml(name: str, shape: str, size, at, turn=(0, 0, 0), more="") -> str:
    line = part_xml(name, shape, tuple(v / 100 for v in size), tuple(v / 100 for v in at), turn)
    return line.replace("/>", f" {more}/>")


def begin_grid_world(root, name: str, things: list, usual=(ARM_XML, GRID_TABLE_XML)) -> tuple:
    folder = make_folder(root, name, {})
    write_scene(folder, "bench", things, usual=usual)
    return folder, [*open_and_wait("bench"), "state start"]


def things_with_grid(run, state: str) -> set:
    return set(run[state]["grids"].split("|")) - {""}


def each_thing_has_its_own(check, root, port):
    kinds = {
        "block": ("box", (5, 5, 5)),
        "ball": ("ball", (5, 5, 5)),
        "can": ("cylinder", (5, 5, 6)),
        "tray": ("bin", (12, 10, 5)),
    }
    places = {name: (12 + 13 * i, -25, TABLE_TOP_CM) for i, name in enumerate(kinds)}
    folder, opened = begin_grid_world(root, "own", [
        thing_cm_xml(name, shape, size, places[name])
        for name, (shape, size) in kinds.items()
    ])
    tiles = ("Box with lid", "Table")
    names = (*kinds, "table")
    run = simulate(folder, port, [
        *opened,
        *(
            step
            for name in names
            for step in (
                f"click-on {name}", "wait 0.1", f"click-on {GRID_LABEL}", "wait 0.1", f"state {name}_on",
                "key g", "wait 0.1", f"state {name}_off",
                "key cmd-z", "wait 0.1", f"state {name}_undone",
                "key g",
            )
        ),
        *(
            step
            for tile in tiles
            for step in (
                "click-on Toolbox", f"click-on {tile}", "key enter", "click-on Home", "wait 0.1",
                f"click-on {GRID_LABEL}", "wait 0.1", f"state {tile}",
            )
        ),
        "key cmd-z", "wait 0.1", "state undone",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    folder, opened = begin_grid_world(root, "kept", [thing_cm_xml("block", "box", (5, 5, 5), (25, -20, TABLE_TOP_CM))])
    again = simulate(folder, port, [
        *opened, "click-on block", "wait 0.1", "key g", "click-on Copy", "wait 0.1", "state copied",
        "click-on SO-101", "wait 0.1", "state arm",
        "key g", "wait 0.1", "state arm_g",
        "click-on Workspace", "wait 0.1", "key g", "wait 0.1", "state no_pick",
        "click-on View", "wait 0.1", "state view_page",
        "click-on Home", "click-on Workspace", *save_as("kept"), "state saved",
        "click-on Play physics", "wait 0.2", "state playing",
        "key g", "wait 0.1", "state changed",
        "click-on Undo", "wait 0.1", *NEW_WORLD, "state new",
        *open_and_wait("kept"), "state opened",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(again)
    check("none is on at first", not things_with_grid(run, "start"), run["start"]["grids"])
    for name in names:
        check(
            f"{name}: its box switches its own grid, and G switches it off",
            things_with_grid(run, f"{name}_on") == {name} and not things_with_grid(run, f"{name}_off"),
            (things_with_grid(run, f"{name}_on"), things_with_grid(run, f"{name}_off")),
        )
        check.equal(f"{name}: ... each in one step to undo", things_with_grid(run, f"{name}_undone"), {name})
    check.equal(
        "a thing that opens and a second table have it too",
        things_with_grid(run, "Table"),
        {"box-with-lid-1", "table-2"},
    )
    check.equal("... and one undo takes the last one off", things_with_grid(run, "undone"), {"box-with-lid-1"})
    check(
        "a copy has it as well",
        len(things_with_grid(again, "copied")) == 2 and "block" in things_with_grid(again, "copied"),
        things_with_grid(again, "copied"),
    )
    check(
        "an SO-101 has no box for it, and G says so",
        (
            GRID_LABEL not in controls(again["arm"])
            and again["arm_g"]["status"] == "An SO-101 has no grid."
            and things_with_grid(again, "arm_g") == things_with_grid(again, "copied")
        ),
        again["arm_g"]["status"],
    )
    check.equal(
        "with nothing picked G switches that of the first table",
        things_with_grid(again, "no_pick"),
        things_with_grid(again, "copied") | {"table"},
    )
    check(
        "the View page has none any more",
        not any("grid" in words for words in controls(again["view_page"])),
        controls(again["view_page"]),
    )
    check(
        "while physics is on G resets it and then switches, like every change of the world",
        (
            again["playing"]["physics"] == "playing"
            and again["changed"]["physics"] == "off"
            and things_with_grid(again, "changed") == things_with_grid(again, "saved") - {"table"}
        ),
        (again["changed"]["physics"], things_with_grid(again, "changed")),
    )
    check("a new world has none", not things_with_grid(again, "new"), things_with_grid(again, "new"))
    check(
        "saved and opened again they are as they were",
        (
            things_with_grid(again, "opened") == things_with_grid(again, "saved") == things_with_grid(again, "no_pick")
            and again["opened"]["scene_unsaved"] == "0"
        ),
        (things_with_grid(again, "saved"), things_with_grid(again, "opened")),
    )


class GridSpots:
    def __init__(self, state: dict, name: str, only_top=False, crossing=(0, 0), margin=1.0, where=lambda u, v: True):
        part, eye = things(state)[name], Eye(state)
        axes, half = turned_axes(part.turns), [side / 2 for side in part.size]
        self.on, self.off = [], []
        for axis in ((2,) if only_top else range(3)):
            for end in ((1,) if only_top else (1, -1)):
                out = [end * v for v in axes[axis]]
                middle = add(part.middle, out, half[axis])
                if dot(out, add(eye.at, middle, -1)) <= 0.25 * dot(
                    add(eye.at, middle, -1),
                    add(eye.at, middle, -1),
                ) ** 0.5:
                    continue
                a, b = (k for k in range(3) if k != axis)
                shift = {a: crossing[0], b: crossing[1]}
                reach = {k: half[k] - margin for k in (a, b)}
                room = lambda u, v: eye.on_screen(add(add(middle, axes[a], u), axes[b], v))
                steps = lambda k: [n * 0.5 for n in range(int(-reach[k] * 2), int(reach[k] * 2) + 1)]
                away = lambda k, at: abs((at - shift[k] + CELL_CM / 2) % CELL_CM - CELL_CM / 2)
                for u in steps(a):
                    for v in steps(b):
                        if not where(u, v): continue
                        to_lines = sorted((away(a, u), away(b, v)))
                        if to_lines[0] < 1e-6 and to_lines[1] > 0.6: self.on.append(room(u, v))
                        if to_lines[0] > 0.9: self.off.append(room(u, v))
        self.scale = eye
        self.view = lambda spot: 12 < spot[0] < eye.width - 12 and 60 < spot[1] < eye.height - 60


def shares_changed(folder, state: dict, without: str, with_: str, spots: GridSpots, area=None) -> tuple:
    wide, high, before = png_pixels(folder / f"{without}.png")
    after = png_pixels(folder / f"{with_}.png")[2]
    per_point = high / numbers(state, "window")[1]

    def differs(spot, around: int) -> bool:
        x, y = int(spot[0] * per_point), int(spot[1] * per_point)
        near = [(i, k) for i in range(x - around, x + around + 1) for k in range(y - around, y + around + 1)]
        return any(sum(abs(before[k][3 * i + rgb] - after[k][3 * i + rgb]) for rgb in range(3)) > 24 for i, k in near)
    seen = lambda all_spots: [spot for spot in all_spots if spots.view(spot) and (area is None or area(spot))]
    on, off = seen(spots.on), seen(spots.off)
    share = lambda which, around: sum(differs(spot, around) for spot in which) / max(len(which), 1)
    return share(on, 1), share(off, 0), len(on), len(off)


STYLE_STEPS = {"studio": [], "traced": ["click-on Settings", "click-on Traced", WAIT_UNTIL_TRACED]}


def pictures(style: str, state: str, name: str) -> list:
    done = [WAIT_UNTIL_TRACED] if style == "traced" else ["wait 0.4"]
    return [
        f"click-on {name}", "click-on Select", "click-on Workspace", *done, f"shot {state}_without", "wait 0.2",
        f"click-on {name}", "key g", "click-on Workspace", *done, f"state {state}",
        f"shot {state}_with", "wait 0.2", "key cmd-z",
    ]


def lines_on_a_turned_block(check, root, port):
    folder, opened = begin_grid_world(root, "block", [
        thing_cm_xml("block", "box", (28, 16, 24), (40, -8, 6), (12, -18, 35))
    ])
    for style in STYLE_STEPS:
        run = simulate(folder, port, [
            *opened, "click-on View", *STYLE_STEPS[style], "click-on Home", *pictures(style, style, "block"), "quit",
        ], ["--style", "studio", "--size", 1100, 700], timeout=200)
        check.ran_clean(run)
        spots = GridSpots(run[style], "block")
        on, off, count, between = shares_changed(folder, run[style], f"{style}_without", f"{style}_with", spots)
        check(f"{style}: many places of three faces are looked at", count > 60 and between > 300, (count, between))
        check(f"{style}: where a line belongs there is one", on > 0.97, f"{on:.3f} of {count}")
        check(f"{style}: ... and none between them", off < 0.01, f"{off:.3f} of {between}")


def lines_from_the_wrist(check, root, port):
    pose = "pose 0 -20 40 60 0 0.5"
    folder, opened = begin_grid_world(root, "wrist", [
        thing_cm_xml("block", "box", (28, 26, 4), (34, 0, TABLE_TOP_CM), (0, 0, 25))
    ])
    for style in STYLE_STEPS:
        run = simulate(folder, port, [
            *opened, pose, "key 5", WAIT_FOR_CAMERA, "click-on View", *STYLE_STEPS[style], "click-on Home",
            *pictures(style, style, "block"), "quit",
        ], ["--style", "studio", "--size", 1100, 700], timeout=200)
        check.ran_clean(run)
        check.equal(f"{style}: it is seen from the wrist", run[style]["from_wrist"], "1")
        spots = GridSpots(run[style], "block", only_top=True)
        on, off, count, between = shares_changed(
            folder,
            run[style],
            f"{style}_without",
            f"{style}_with",
            spots,
            area=lambda spot: spot[1] < 0.55 * run_height(run[style]),
        )
        check(f"{style}: some of its top is seen past the gripper", count > 15 and between > 60, (count, between))
        check(
            f"{style}: where a line belongs there is one, but for where the gripper hides it",
            on > 0.8,
            f"{on:.3f} of {count}",
        )
        check(f"{style}: ... and none between them", off < 0.01, f"{off:.3f} of {between}")


def run_height(state: dict) -> float: return numbers(state, "window")[1]


def an_old_world(check, root, port):
    folder = make_folder(root, "old", {})
    slab = scene_files.TABLE_XML.replace('painted="true"', 'painted="false"').replace('look="Wood"', 'look="Table top"')
    for name, table, crossing in (("plain slab", slab, -9.0), ("wood", GRID_TABLE_XML, 0.0)):
        write_scene(folder, name, [
            thing_cm_xml("block", "box", (5, 5, 5), (75, 60, TABLE_TOP_CM)),
            thing_cm_xml("side", "table", (30, 30, 3), (75, 60, 0)),
        ], usual=(ARM_XML, table))
        file = folder / "scenes" / name / "scene.xml"
        old = file.read_text()
        for value in ("false", "true"):
            file.write_text(old.replace('table_grid="false"', f'table_grid="{value}"'))
            run = simulate(folder, port, [
                *open_and_wait(name), "click-on Workspace", "wait 0.4", f"state {value}",
                f"shot {value}", "wait 0.2", *(["key cmd-z", "wait 0.1", "state undone"] if value == "true" else []),
                "quit",
            ], STUDIO_STYLE)
            check.ran_clean(run)
            if value == "true": grid_on = run
            check.equal(
                f"{name}: an old world with it {'on' if value == 'true' else 'off'} has it on "
                f"{'its tables' if value == 'true' else 'nothing'}",
                things_with_grid(run, value),
                {"table", "side"} if value == "true" else set(),
            )
        check.equal(f"{name}: ... and counts as saved", grid_on["true"]["scene_unsaved"], "0")
        spots = GridSpots(
            grid_on["true"],
            "table",
            only_top=True,
            crossing=(crossing, 0),
            margin=2.0,
            where=lambda u, v: u > 8 or v < -10,
        )
        on, off, count, between = shares_changed(folder, grid_on["true"], "false", "true", spots)
        check(
            f"{name}: where the arm hides nothing, the lines are where they were",
            on > 0.97 and count > 60,
            f"{on:.3f} of {count}",
        )
        check(f"{name}: ... and none between them", off < 0.01, f"{off:.3f} of {between}")


SCENARIOS = [each_thing_has_its_own, lines_on_a_turned_block, lines_from_the_wrist, an_old_world]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "grid"))
