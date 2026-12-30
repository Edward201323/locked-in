#!/usr/bin/env python3

import math
import pathlib
import sys

import menu_state
from camera import Eye, add, dot, turned_axes
from menu_state import handles_on_screen, number, numbers
from menu_steps import ADD_BOX
from pictures import png_pixels
from scene_files import ARM_XML, open_and_wait, part_xml, places, write_scene
from simulator_run import STUDIO_STYLE, chosen_scenarios, make_folder, run_in_turns, simulate, write_stl
from test_menu import wedge_triangles

TABLE_TOP_CM = 3.0
PLACING_TABLE_XML = part_xml(
    "table",
    "table",
    (0.9, 0.7, TABLE_TOP_CM / 100),
    (0.2, 0.0, 0.0),
    material="Wood",
    anchored=True,
)
WAIT_UNTIL_DROPPED = "wait 1.6"


def block_xml(name: str, x: float, y: float, up=TABLE_TOP_CM, size=(4, 4, 4), anchored=False) -> str:
    return part_xml(name, "box", tuple(side / 100 for side in size), (x / 100, y / 100, up / 100), anchored=anchored)


def begin_placing(root, name: str, things: list, usual=(ARM_XML, PLACING_TABLE_XML)) -> tuple:
    folder = make_folder(root, name, {})
    write_scene(folder, "bench", things, usual=usual)
    return folder, [*open_and_wait("bench"), "state start"]


def place_of(run, state: str, name: str) -> list:
    return menu_state.things(run[state])[name].place


def is_at_place(run, state: str, name: str, place, within=0.06) -> bool:
    return all(abs(a - b) <= within for a, b in zip(place_of(run, state, name), place))


def undo_steps(run, state: str) -> int:
    return int(run[state]["undo_steps"])


class HeldThing:
    def __init__(self, state: dict):
        words = state["placing"].split(":", 4)
        self.is_there = len(words) == 5
        self.name, self.looks, place, turn, self.why = words if self.is_there else ("", "none", "0 0 0", "0", "")
        self.place, self.turn = [float(word) for word in place.split()], float(turn)

    def __repr__(self): return str(vars(self))


def drag_part(name: str, x: float, y: float, state: str) -> list:
    return [f"movepart {name} {x} {y}", WAIT_UNTIL_DROPPED, f"state {state}"]


def a_dragged_thing_climbs(check, root, port):
    bin_ = part_xml("bin", "bin", (0.14, 0.12, 0.05), (0.42, 0.12, TABLE_TOP_CM / 100))
    folder, opened = begin_placing(root, "climb", [block_xml("a", 14, -20), block_xml("b", 24, -20), bin_])
    run = simulate(folder, port, [
        *opened, *drag_part("a", 21, -20, "beside"), "shot beside", *drag_part("a", 24, -20, "on_top"), "shot on_top",
        "key cmd-z", "wait 0.1", "state undone",
        *drag_part("a", 24, -20, "on_top_again"), *drag_part("a", 32, -20, "down_again"), "key cmd-z", "wait 0.1",
        "state undone_down",
        *drag_part("a", 14, -20, "back"), *drag_part("a", 33, -20, "over_it"), *drag_part("a", 42, 12, "in_the_bin"),
        "shot in_the_bin", "key cmd-z", "wait 0.1", "state out_of_the_bin",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "dragged a little into the other, it stops beside it with no gap",
        is_at_place(run, "beside", "a", (20, -20, TABLE_TOP_CM), 0.02),
        place_of(run, "beside", "a"),
    )
    check(
        "dragged on, it stands on it",
        is_at_place(run, "on_top", "a", (24, -20, TABLE_TOP_CM + 4)),
        place_of(run, "on_top", "a"),
    )
    check(
        "... and the other stayed",
        all(place_of(run, name, "b") == place_of(run, "start", "b") for name in run.states),
        None,
    )
    check(
        "... by one undo step, which takes it back beside it",
        (
            undo_steps(run, "on_top") == undo_steps(run, "beside") + 1
            and place_of(run, "undone", "a") == place_of(run, "beside", "a")
        ),
        (undo_steps(run, "beside"), undo_steps(run, "on_top"), place_of(run, "undone", "a")),
    )
    check(
        "over the edge it comes down again",
        is_at_place(run, "down_again", "a", (32, -20, TABLE_TOP_CM)),
        place_of(run, "down_again", "a"),
    )
    check.equal(
        "... and one undo puts it back on top",
        place_of(run, "undone_down", "a"),
        place_of(run, "on_top_again", "a"),
    )
    check(
        "one drag goes up and down over it",
        (
            is_at_place(run, "over_it", "a", (33, -20, TABLE_TOP_CM))
            and undo_steps(run, "over_it") == undo_steps(run, "back") + 1
        ),
        (place_of(run, "back", "a"), place_of(run, "over_it", "a")),
    )
    inside = place_of(run, "in_the_bin", "a")
    check(
        "it goes over the wall of a bin and lies in it",
        TABLE_TOP_CM + 0.1 < inside[2] < TABLE_TOP_CM + 1 and abs(inside[0] - 42) < 1 and abs(inside[1] - 12) < 1,
        inside,
    )
    check(
        "nothing is inside another, and nothing hangs",
        all(run[name]["inside_each_other"] == "" and run[name]["picked_hangs"] == "0" for name in run.states),
        None,
    )
    check.equal(
        "Undo takes it out of the bin again",
        place_of(run, "out_of_the_bin", "a"),
        place_of(run, "over_it", "a"),
    )


def what_a_dragged_thing_does_not_climb(check, root, port):
    roof = [
        block_xml("low", 24, 10, size=(6, 6, 2)),
        block_xml("roof", 24, 10, up=TABLE_TOP_CM + 4, size=(8, 8, 1), anchored=True),
    ]
    folder, opened = begin_placing(root, "no-climb", [
        block_xml("a", 14, -20),
        block_xml("high", 24, -20, size=(4, 4, 6)),
        block_xml("c", 14, 10),
        *roof,
        block_xml("d", 40, -20),
        block_xml("e", 48, -20),
        block_xml("f", 0, -20),
    ])
    run = simulate(folder, port, [
        *opened, *drag_part("a", 24, -20, "at_high"), *drag_part("c", 24, 10, "at_roof"),
        *drag_part("f", 0, 0, "at_arm"), "click-on d", "liftpart 40", WAIT_UNTIL_DROPPED, "state lifted",
        *drag_part("d", 48, -20, "lifted_beside"), *drag_part("d", 40, 0, "lifted_away"), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "6 cm are a hard stop",
        is_at_place(run, "at_high", "a", (20, -20, TABLE_TOP_CM), 0.02),
        place_of(run, "at_high", "a"),
    )
    check(
        "a top without room for it is a hard stop",
        is_at_place(run, "at_roof", "c", (19, 10, TABLE_TOP_CM), 0.02),
        place_of(run, "at_roof", "c"),
    )
    check(
        "it does not climb onto the arm",
        place_of(run, "at_arm", "f")[2] == TABLE_TOP_CM and place_of(run, "at_arm", "f")[1] < -4,
        place_of(run, "at_arm", "f"),
    )
    up = place_of(run, "lifted", "d")[2]
    check("lifted by hand it hangs", up > TABLE_TOP_CM + 1 and run["lifted"]["picked_hangs"] == "1", up)
    check(
        "... and stays at that height",
        place_of(run, "lifted_beside", "d")[2] == up == place_of(run, "lifted_away", "d")[2],
        (up, place_of(run, "lifted_beside", "d"), place_of(run, "lifted_away", "d")),
    )
    check(
        "... also beside another, that it does not climb",
        up > TABLE_TOP_CM + 4 or is_at_place(run, "lifted_beside", "d", (44, -20, up), 0.02),
        place_of(run, "lifted_beside", "d"),
    )
    check("nothing is inside another", all(run[name]["inside_each_other"] == "" for name in run.states), None)


def over_the_edge_of_the_table(check, root, port):
    folder, opened = begin_placing(root, "edge", [block_xml("a", 20, -30)])
    high = part_xml("table", "table", (0.9, 0.7, 0.3), (0.2, 0.0, 0.0), material="Wood", anchored=True)
    write_scene(
        folder,
        "high",
        [block_xml("a", 20, -30, up=30)],
        usual=(ARM_XML.replace('up="0.03"', 'up="0.3"'), high),
    )
    run = simulate(folder, port, [
        *opened, *drag_part("a", 20, -42, "down"), *drag_part("a", 20, -30, "up"), "quit"], STUDIO_STYLE)
    check.ran_clean(run)
    high_run = simulate(folder, port, [
        *open_and_wait("high"),
        *drag_part("a", 20, -42, "from_high"),
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(high_run)
    check(
        "off a table of 3 cm it stands on the floor",
        is_at_place(run, "down", "a", (20, -42, 0)),
        place_of(run, "down", "a"),
    )
    check(
        "... and goes up onto the table again",
        is_at_place(run, "up", "a", (20, -30, TABLE_TOP_CM)),
        place_of(run, "up", "a"),
    )
    check(
        "off a table of 30 cm it stays at its height",
        is_at_place(high_run, "from_high", "a", (20, -42, 30), 0.02),
        place_of(high_run, "from_high", "a"),
    )


def pointed_spot(x: float, y: float, up: float, state: str) -> list:
    return [f"point-at {x} {y} {up}", "wait 0.1", f"state {state}"]


def click_spot(state: str) -> list:
    return ["press-there", WAIT_UNTIL_DROPPED, f"state {state}"]


def a_new_thing_follows_the_mouse(check, root, port):
    bin_ = part_xml("bin", "bin", (0.14, 0.12, 0.05), (0.42, 0.12, TABLE_TOP_CM / 100))
    folder, opened = begin_placing(root, "preview", [bin_])
    run = simulate(folder, port, [
        *opened, "click-on Toolbox", "click-on Box", "wait 0.1", "state picked_tile",
        *pointed_spot(20, -15, TABLE_TOP_CM, "free"), "shot free", *click_spot("put_free"), "shot put_free",
        "click-on Box", *pointed_spot(20, -15, TABLE_TOP_CM + 4, "on_block"), "shot on_block",
        *click_spot("put_on_block"), "click-on Box", *pointed_spot(42, 6, TABLE_TOP_CM + 2, "on_wall"),
        *pointed_spot(38.5, 15, TABLE_TOP_CM + 0.3, "in_bin"), "shot in_bin", *click_spot("put_in_bin"),
        "click-on Ball", *pointed_spot(20, -45, 0, "on_floor"), *click_spot("put_on_floor"), "click-on Box",
        *pointed_spot(0, 0, TABLE_TOP_CM + 5, "over_arm"), "shot over_arm", *click_spot("put_over_arm"), "key esc",
        "wait 0.1", "state let_go",
        "key cmd-z", "wait 0.1", "state undone_ball",
        "key cmd-z", "wait 0.1", "state undone_box",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    held = {name: HeldThing(run[name]) for name in run.states}
    check(
        "a click on the tile adds nothing yet",
        (
            held["picked_tile"].name == "box-1"
            and not set(menu_state.things(run["picked_tile"])) - set(menu_state.things(run["start"]))
        ),
        held["picked_tile"],
    )
    check.equal(
        "... and says what to do",
        run["picked_tile"]["status"],
        "Click to put it down.  R turns it.  Esc lets go.",
    )
    for name, thing, place in (
        ("free", "box-1", (20, -15, TABLE_TOP_CM)),
        ("on_block", "box-2", (20, -15, TABLE_TOP_CM + 4)),
        ("on_floor", "ball-1", (20, -45, 0)),
    ):
        check(
            f"{name}: it shows green where it would stand",
            held[name].looks == "fits" and all(abs(a - b) < 0.3 for a, b in zip(held[name].place, place)),
            held[name],
        )
        check(
            f"{name}: a click puts it there",
            place_of(run, f"put_{name}", thing) == held[name].place and not held[f"put_{name}"].is_there,
            (place_of(run, f"put_{name}", thing), held[name]),
        )
        check(
            f"{name}: ... picks it, and is one undo step",
            run[f"put_{name}"]["picked"] == thing and undo_steps(run, f"put_{name}") == undo_steps(run, name) + 1,
            (run[f"put_{name}"]["picked"], undo_steps(run, name), undo_steps(run, f"put_{name}")),
        )
        check.equal(f"{name}: ... and the Toolbox stays open", run[f"put_{name}"]["shown"], "Toolbox")
    check(
        "in the bin it lies on its bottom",
        (
            held["in_bin"].looks == "fits"
            and TABLE_TOP_CM + 0.1 < held["in_bin"].place[2] < TABLE_TOP_CM + 1
            and place_of(run, "put_in_bin", "box-3") == held["in_bin"].place
        ),
        held["in_bin"],
    )
    check(
        "... also with the mouse on its wall",
        held["on_wall"].looks == "fits" and TABLE_TOP_CM + 0.1 < held["on_wall"].place[2] < TABLE_TOP_CM + 1,
        held["on_wall"],
    )
    check(
        "over the arm it is red, and it is said why",
        held["over_arm"].looks == "red" and held["over_arm"].why == "box-4 does not fit there: SO-101 is in the way.",
        held["over_arm"],
    )
    check(
        "... and a click puts nothing down",
        (
            "box-4" not in menu_state.things(run["put_over_arm"])
            and held["put_over_arm"].is_there
            and undo_steps(run, "put_over_arm") == undo_steps(run, "over_arm")
        ),
        held["put_over_arm"],
    )
    check.equal(
        "... but says that too",
        run["put_over_arm"]["status"],
        "box-4 does not fit there: SO-101 is in the way.",
    )
    check(
        "Esc lets go of it",
        not held["let_go"].is_there and run["let_go"]["parts"] == run["put_on_floor"]["parts"],
        held["let_go"],
    )
    check(
        "one undo takes the ball away, the next one the block",
        (
            "ball-1" not in menu_state.things(run["undone_ball"])
            and "box-3" in menu_state.things(run["undone_ball"])
            and "box-3" not in menu_state.things(run["undone_box"])
        ),
        sorted(menu_state.things(run["undone_box"])),
    )


def it_can_be_turned_and_let_go(check, root, port):
    folder, opened = begin_placing(root, "turned", [])
    write_stl(folder / "wedge.stl", wedge_triangles())
    pages = {"home": ["click-on Home"], "hidden": ["key tab"], "undo": ["key cmd-z"], "play": ["click-on Play physics"]}
    run = simulate(folder, port, [
        *opened, "click-on Toolbox", "click-on Bin", *pointed_spot(30, -15, TABLE_TOP_CM, "bin"), "key r", "wait 0.1",
        "state bin_turned",
        "shot bin_turned", *click_spot("put_bin"), "click-on Cabinet with door",
        *pointed_spot(30, 15, TABLE_TOP_CM, "cabinet"), "shot cabinet", "key r", "wait 0.1", "state cabinet_turned",
        *pointed_spot(5, 25, TABLE_TOP_CM, "cabinet_elsewhere"), "key esc", "click-on Table",
        *pointed_spot(20, 115, 0, "table"), *pointed_spot(29, 68, 0, "table_on_arm"), "shot table_on_arm", "key esc",
        "click-on SO-101", *pointed_spot(20, 25, TABLE_TOP_CM, "second_arm"), "shot second_arm", *click_spot("put_arm"),
        "click-on Box", "key r", "point-at", "click-on Ball", *pointed_spot(45, -25, TABLE_TOP_CM, "ball_instead"),
        "key enter", "wait 0.1", "state entered",
        f"choose-file {folder / 'wedge.stl'}", "wait-for scene_busy 0 5", "wait 0.2",
        *pointed_spot(45, 25, TABLE_TOP_CM, "file"), "shot file", *click_spot("put_file"),
        *(
            step
            for name, steps in pages.items()
            for step in (
                "click-on Cup",
                *pointed_spot(45, 0, TABLE_TOP_CM, f"before_{name}"),
                *steps,
                "wait 0.2",
                f"state {name}",
                *(["key tab", "wait 0.1"] if name == "hidden" else []),
                *(["click-on Reset"] if name == "play" else []),
                *(["click-on Toolbox"] if name == "home" else []),
            )
        ),
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    held = {name: HeldThing(run[name]) for name in run.states}
    check(
        "R turns it by 90°",
        (
            held["bin"].turn == 0
            and held["bin_turned"].turn == 90
            and menu_state.things(run["put_bin"])["bin-1"].turns == [0, 0, 90]
        ),
        (held["bin"], held["bin_turned"]),
    )
    check(
        "a cabinet looks at the arm by itself, wherever it is",
        abs(held["cabinet"].turn - 27) <= 1 and abs(held["cabinet_elsewhere"].turn - 79 - 90) <= 1,
        (held["cabinet"], held["cabinet_elsewhere"]),
    )
    check(
        "... and R turns it on from there",
        held["cabinet_turned"].turn - held["cabinet"].turn == 90,
        held["cabinet_turned"],
    )
    check(
        "a second SO-101 is put down like all else",
        held["second_arm"].looks == "fits" and place_of(run, "put_arm", "SO-101-2") == held["second_arm"].place,
        held["second_arm"],
    )
    check(
        "a table fits on the floor, but not with a leg in an arm",
        (
            held["table"].looks == "fits"
            and held["table"].place[2] == 0
            and held["table_on_arm"].looks == "red"
            and "SO-101" in held["table_on_arm"].why
        ),
        (held["table"], held["table_on_arm"]),
    )
    check(
        "a click on another tile takes that one instead",
        held["ball_instead"].name == "ball-1" and "box-1" not in menu_state.things(run["entered"]),
        held["ball_instead"],
    )
    check(
        "Enter puts it on a free place",
        (
            "ball-1" in menu_state.things(run["entered"])
            and not held["entered"].is_there
            and run["entered"]["inside_each_other"] == ""
        ),
        held["entered"],
    )
    check(
        "the part of a file is put down like all else",
        (
            held["file"].name == "wedge"
            and held["file"].looks == "fits"
            and place_of(run, "put_file", "wedge") == held["file"].place
        ),
        held["file"],
    )
    for name in pages:
        check(
            f"{name}: lets go of it",
            (
                held[f"before_{name}"].is_there
                and not held[name].is_there
                and not any(part.startswith("cup") for part in menu_state.things(run[name]))
            ),
            (held[f"before_{name}"], held[name]),
        )


def taken_in_hand_while_physics_is_on(check, root, port):
    folder, opened = begin_placing(root, "in-play", [block_xml("falls", 20, -15, up=30)])
    play, pause = ["click-on Play physics", "wait 1.5"], ["click-on Pause physics", "wait 0.1"]
    take = {
        "home": ["click-on View", "click-on Home", *ADD_BOX[:1]],
        "toolbox": ["click-on View", "click-on Toolbox", "click-on Box"],
    }
    steps = [
        step
        for name, way in take.items()
        for mode in ("playing", "paused")
        for step in (
            *play,
            *(pause if mode == "paused" else []),
            f"state {name}_{mode}_before",
            *way,
            *pointed_spot(45, -25, TABLE_TOP_CM, f"{name}_{mode}_held"),
            "key esc",
            "wait 0.1",
            f"state {name}_{mode}_let_go",
            "click-on Reset",
            "wait 0.1",
        )
    ]
    run = simulate(folder, port, [
        *opened, *steps, *play, *take["toolbox"], *pointed_spot(45, -25, TABLE_TOP_CM, "last_held"),
        *click_spot("put_down"), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    height = lambda state: places(run[state])["falls"].z
    for name in take:
        for mode in ("playing", "paused"):
            before, held, let_go = (f"{name}_{mode}_{when}" for when in ("before", "held", "let_go"))
            check(
                f"{name}, {mode}: the block has fallen, and a new thing is in hand",
                height(before) < height("start") - 0.1 and HeldThing(run[held]).is_there,
                (height("start"), height(before), HeldThing(run[held])),
            )
            check(
                f"{name}, {mode}: Esc lets go of it, and the world goes on as it was",
                (
                    not HeldThing(run[let_go]).is_there
                    and run[held]["physics"] == run[let_go]["physics"] == mode
                    and abs(height(let_go) - height(before)) < 0.002
                ),
                (run[let_go]["physics"], height(before), height(let_go)),
            )
            check(
                f"{name}, {mode}: nothing was added",
                run[let_go]["parts"] == run["start"]["parts"] and undo_steps(run, let_go) == undo_steps(run, "start"),
                run[let_go]["parts"],
            )
    check(
        "put down it resets physics, and stands where it was shown",
        (
            run["last_held"]["physics"] == "playing"
            and run["put_down"]["physics"] == "off"
            and place_of(run, "put_down", "box-1") == HeldThing(run["last_held"]).place
        ),
        (run["put_down"]["physics"], HeldThing(run["last_held"])),
    )
    check(
        "... and what had fallen is back",
        height("put_down") == height("start"),
        (height("start"), height("put_down")),
    )


def the_arrows(check, root, port):
    folder, opened = begin_placing(root, "arrows", [
        block_xml("a", 20, -10),
        block_xml("wall", 32, -10, size=(2, 10, 8)),
        block_xml("lid", 45, 15, size=(4, 4, 4)),
    ])
    pulls = {"+x": (60, 25), "-x": (-60, -25), "+y": (40, -40), "-y": (-40, 40), "+z": (0, -50)}
    axis = lambda name: "xyz".index(name[1])
    run = simulate(folder, port, [
        *opened, "click-on a", "wait 0.1", "state picked",
        "shot picked",
        *(
            step
            for name, (right, down) in pulls.items()
            for step in (
                f"draghandle {name} {right} {down}",
                "wait 0.6",
                f"state {name}_held",
                *(["shot held"] if name == "+z" else []),
                WAIT_UNTIL_DROPPED,
                f"state {name}",
                "key cmd-z",
                "wait 0.1",
                f"state {name}_undone",
            )
        ),
        "draghandle +x 300 120", WAIT_UNTIL_DROPPED, "state stopped",
        "click-on Select", "wait 0.1", "state select",
        "click-on Move", "click-on Play physics", "wait 0.2", "state playing",
        "click-on Reset", "wait 0.1", "click-on table", "wait 0.1", "state table",
        "shot table", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "there are five: both ways along x and y, and up",
        set(handles_on_screen(run["picked"])) == set(pulls),
        run["picked"]["handles"],
    )
    lengths = {}
    for name in pulls:
        before, after = place_of(run, "picked", "a"), place_of(run, name, "a")
        change = [b - a for a, b in zip(before, after)]
        lengths[name] = change[axis(name)]
        check(
            f"{name} moves it along its line only, to the last digit",
            all(moved == 0 for k, moved in enumerate(change) if k != axis(name)),
            change,
        )
        check(f"{name}: ... that way", change[axis(name)] * (1 if name[0] == "+" else -1) > 1, change)
        check.equal(f"{name}: one undo", place_of(run, f"{name}_undone", "a"), before)
    check(
        "it stops at what is in the way",
        is_at_place(run, "stopped", "a", (29, -10, TABLE_TOP_CM), 0.02),
        place_of(run, "stopped", "a"),
    )
    check(
        "Select has none, and neither has anything while physics is on",
        not handles_on_screen(run["select"]) and not handles_on_screen(run["playing"]),
        (run["select"]["handles"], run["playing"]["handles"]),
    )
    check(
        "a big table has some that are in sight",
        (
            len(handles_on_screen(run["table"])) >= 3
            and all(
                0 < x < number(run["table"], "view_width") and y > 0
                for x, y in handles_on_screen(run["table"]).values()
            )
        ),
        run["table"]["handles"],
    )


class PartSides:
    def __init__(self, state: dict):
        part, frame = menu_state.things(state)[state["picked"]], numbers(state, "picked_frame")
        self.axes, self.middle, self.low, self.high = turned_axes(part.turns), part.middle, frame[:3], frame[3:]

    def out(self, name: str) -> list:
        return [v * (1 if name[0] == "+" else -1) for v in self.axes["xyz".index(name[1])]]

    def middle_of(self, name: str) -> list:
        spot = [(a + b) / 2 for a, b in zip(self.low, self.high)]
        axis = "xyz".index(name[1])
        spot[axis] = (self.high if name[0] == "+" else self.low)[axis]
        place = self.middle
        for along, how_far in zip(self.axes, spot):
            place = add(place, along, how_far)
        return place

    def names(self) -> list:
        return [end + axis for axis in "xyz" for end in "+-"]

    def facing_down(self) -> str:
        return min(self.names(), key=lambda name: self.out(name)[2])


def arrow_tip_offset(state: dict, sides: PartSides, name: str) -> tuple:
    eye, tip = Eye(state), handles_on_screen(state)[name]
    foot, on = eye.on_screen(sides.middle_of(name)), eye.on_screen(add(sides.middle_of(name), sides.out(name)))
    way, to_tip = [b - a for a, b in zip(foot, on)], [b - a for a, b in zip(foot, tip)]
    long = math.hypot(*way)
    return abs(way[0] * to_tip[1] - way[1] * to_tip[0]) / long, (way[0] * to_tip[0] + way[1] * to_tip[1]) / long


def the_arrows_of_turned_things(check, root, port):
    pulled = 45
    things = {
        "turned": (20, -12, TABLE_TOP_CM, (0, 0, 30)),
        "tilted": (42, -8, TABLE_TOP_CM + 12, (25, 35, 20)),
        "on_its_side": (36, 18, TABLE_TOP_CM, (90, 0, 40)),
    }
    parts = [
        part_xml(name, "box", (0.06, 0.04, 0.03), (x / 100, y / 100, up / 100), turn, anchored=name == "tilted")
        for name, (x, y, up, turn) in things.items()
    ]
    wall = part_xml(
        "wall",
        "box",
        (0.02, 0.08, 0.06),
        (0.20 + 0.12 * math.cos(math.radians(30)), -0.12 + 0.12 * math.sin(math.radians(30)), TABLE_TOP_CM / 100),
        (0, 0, 30),
        anchored=True,
    )
    arm = ARM_XML.replace('turn_z="0"', 'turn_z="-35"')
    folder, opened = begin_placing(root, "arrows-turned", [*parts, wall], usual=(arm, PLACING_TABLE_XML))
    looks = simulate(folder, port, [
        *opened,
        *(
            step
            for name in (*things, "SO-101")
            for step in (f"click-on {name}", "wait 0.1", f"state {name}", f"shot {name}")
        ),
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(looks)
    for name in (*things, "SO-101"):
        state, sides = looks[name], PartSides(looks[name])
        arrows = handles_on_screen(state)
        check(
            f"{name}: there are five, on all sides but the one that faces down",
            set(arrows) == set(sides.names()) - {sides.facing_down()},
            (sorted(arrows), sides.facing_down()),
        )
        beside = {arrow: arrow_tip_offset(state, sides, arrow) for arrow in arrows}
        check(
            f"{name}: each is at a right angle to its side, on the middle of it",
            all(off < 0.5 and out > 5 for off, out in beside.values()),
            {arrow: (round(off, 1), round(out, 1)) for arrow, (off, out) in beside.items()},
        )
    for name in things:
        sides, arrows, eye = PartSides(looks[name]), handles_on_screen(looks[name]), Eye(looks[name])
        ways = {}
        for arrow, tip in arrows.items():
            foot = eye.on_screen(sides.middle_of(arrow))
            long = math.dist(foot, tip)
            ways[arrow] = [(b - a) / long * pulled for a, b in zip(foot, tip)]
        run = simulate(folder, port, [
            *opened, f"click-on {name}", "wait 0.1",
            *(
                step
                for arrow, (right, down) in ways.items()
                for step in (
                    f"draghandle {arrow} {right:.1f} {down:.1f}",
                    WAIT_UNTIL_DROPPED,
                    f"state {arrow}",
                    "key cmd-z",
                    "wait 0.1",
                    f"state {arrow}_undone",
                )
            ),
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        for arrow in ways:
            change = add(place_of(run, arrow, name), place_of(looks, name, name), -1)
            far = dot(change, sides.out(arrow))
            beside = math.dist(change, [far * v for v in sides.out(arrow)])
            check(f"{name} {arrow}: it goes along that line only", beside < 1e-6, (beside, change))
            check(f"{name} {arrow}: ... outwards", far > 0.5 or (sides.out(arrow)[2] < 0 and far > -1e-9), far)
            check.equal(
                f"{name} {arrow}: ... and is not turned by it",
                menu_state.things(run[arrow])[name].turns,
                menu_state.things(looks[name])[name].turns,
            )
            check.equal(
                f"{name} {arrow}: one undo",
                place_of(run, f"{arrow}_undone", name),
                place_of(looks, name, name),
            )
    sides, eye = PartSides(looks["turned"]), Eye(looks["turned"])
    foot, on = eye.on_screen(sides.middle_of("+x")), eye.on_screen(add(sides.middle_of("+x"), sides.out("+x"), 25))
    run = simulate(folder, port, [
        *opened, "click-on turned", "wait 0.1", f"draghandle +x {on[0] - foot[0]:.1f} {on[1] - foot[1]:.1f}",
        WAIT_UNTIL_DROPPED, "state stopped",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    change = add(place_of(run, "stopped", "turned"), place_of(looks, "turned", "turned"), -1)
    check.near("pulled into the wall it stops there, with no gap", dot(change, sides.out("+x")), 8, 0.02)
    check(
        "... and has not slid along it",
        abs(dot(change, sides.out("+y"))) < 1e-6 and run["stopped"]["inside_each_other"] == "",
        change,
    )


def count_green_pixels(path: pathlib.Path) -> int:
    _, _, rows = png_pixels(path)
    return sum(
        row[i + 1] > 1.2 * max(row[i], row[i + 2])
        for row in rows
        for i in range(0, len(row) * 6 // 10 // 3 * 3, 3)
    )


def in_the_other_look(check, root, port):
    folder, opened = begin_placing(root, "traced", [])
    for style in ("studio", "traced"):
        run = simulate(folder, port, [
            *opened, "click-on Toolbox", "click-on Cup", "wait 0.5", "shot without",
            *pointed_spot(25, -10, TABLE_TOP_CM, "with"), "wait 0.5", "shot with", "quit",
        ], ["--style", style], timeout=180)
        check.ran_clean(run)
        check(f"{style}: it fits", HeldThing(run["with"]).looks == "fits", HeldThing(run["with"]))
        check(
            f"{style}: much of the picture turned green",
            count_green_pixels(folder / "with.png") > count_green_pixels(folder / "without.png") + 300,
            (count_green_pixels(folder / "with.png"), count_green_pixels(folder / "without.png")),
        )


SCENARIOS = [
    a_dragged_thing_climbs,
    what_a_dragged_thing_does_not_climb,
    over_the_edge_of_the_table,
    a_new_thing_follows_the_mouse,
    it_can_be_turned_and_let_go,
    taken_in_hand_while_physics_is_on,
    the_arrows,
    the_arrows_of_turned_things,
    in_the_other_look,
]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "placing"))
