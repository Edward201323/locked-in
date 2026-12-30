#!/usr/bin/env python3
"""A box with a lid, a cabinet with a door and one with a drawer in the real program: from the Toolbox, changed, saved, opened again, and opened by the arm.
Needs no arm; about a minute and a half.

    python simulator/test_openables.py             # everything
    python simulator/test_openables.py arm limits  # only the scenarios whose name contains one of these
    python simulator/test_openables.py -v          # list every check

Works like test_play_arm.py. The arm on screen is led by a recording that arm_opens.py works out, with "Move the real arm" unticked.
"""

import math
import pathlib
import sys

import numpy as np

import arm_opens
import menu_state
import scene_files
import simulator_run
from camera import Eye, turned_axes
from menu_state import PartNow, controls, is_tidy, materials, number, numbers, texts
from menu_steps import OPEN, READ, from_toolbox, made_of, save_as, table_with, typed
from scene_files import ARM, TABLE_TOP, open_scene, places, write_scene
from simulator_run import STUDIO, make_folder, named_in_the_command, run_in_turns, simulate
from test_play_arm import REST, lasts, on_screen_only, pose

LID, DOOR, DRAWER = "box-with-lid-1", "door-cabinet-1", "drawer-cabinet-1"
TILES = {"Box with lid": LID, "Cabinet with door": DOOR, "Cabinet with drawer": DRAWER}
SHAPES = {LID: "box_with_lid", DOOR: "cabinet_with_door", DRAWER: "cabinet_with_drawer"}
WHAT_OPENS = {LID: "Lid", DOOR: "Door", DRAWER: "Drawer"}
WHITE = [0.10, 0.03, 0.95]
MENU_TOP = ["wheel 1000 300 400", "wait 0.1"]  # Back up to the tree.
WALL = 0.4  # Centimetres, as all lengths in a state.
WIDE_TABLE = scene_files.part("table", "table", (1.2, 1.2, TABLE_TOP), (0.2, 0.0, 0.0), material="Wood", anchored=True)


class OpeningNow:
    """How one of them opens as the state file has it: how far it is set, and how far it is open now."""

    def __init__(self, text: str):
        self.name, share_set, self.moves, self.hinge, color, share, middle, turn = text.split(":")
        self.set, self.now = float(share_set), float(share)
        self.color, self.middle = ([float(word) for word in words.split()] for words in (color, middle))
        self.rows = np.array([float(word) for word in turn.split()]).reshape(3, 3)

    def __repr__(self): return str(vars(self))

    def of(self, point) -> np.ndarray:
        """Where a point of what opens is in the room, in centimetres, by where it is while it is shut."""
        return np.array(self.middle) + self.rows @ np.array(point)


def openings(state: dict) -> dict:
    return {opening.name: opening for opening in (OpeningNow(text) for text in state["openings"].split("|") if text)}


def opens(name: str, size, at, turn: float = 0, share: float = 0, moves: str = "normal", hinge: str = "right", **more) -> str:
    """One of them in a scene file, standing on the table."""
    shape = SHAPES[name]
    says = f' opening="{share!r}" opening_hue="0.01" opening_strength="0.75" opening_brightness="0.85" moves="{moves}"' + (f' hinge="{hinge}"' if name == DOOR else "")
    return scene_files.part(name, shape, size, (*at, TABLE_TOP), (0, 0, turn), **more).replace("/>", says + "/>")


def everything(state: dict) -> tuple:
    """All that is known of the parts of the scene, and nothing of where physics has them."""
    set_only = [(name, opening.set, opening.moves, opening.hinge, opening.color) for name, opening in openings(state).items()]
    return state["parts"], state["materials"], set_only


def handle_of(name: str, size) -> list[float]:
    """The middle of its bar while it is shut, in its own axes."""
    wide, deep, high = size
    if name == LID: return [-wide / 2 + 1, 0, high / 2 + 3]
    return [-wide / 2 - 3, deep / 2 - 1 if name == DOOR else 0, 0]


ARM_OPENS_NEW_ONES = "the_arm_opens_new_ones"


def come_from_the_toolbox(check, root, port):
    """A new one is as it was decided: small, plastic, shut and loose. It stands with its front to the arm, where that reaches it, and with room to open."""
    for size in ((1280, 800), (900, 600)):
        what = f"{size[0]} x {size[1]}"
        folder = make_folder(root, f"toolbox-{size[0]}", {})
        run = simulate(folder, port, ["wait 0.3", "state start", "click-on Toolbox", *(step for tile, name in TILES.items() for step in (f"click-on {tile}", "key enter", "wait 0.1", f"state {name}")), "click-on Home",
                                        *(step for name in TILES.values() for step in (f"click-on {name}", "wait 0.1", f"state {name}-picked", "slide Open 1", "wait 0.1", f"state {name}-open", "click-on Undo")), "state undone", "quit"], STUDIO + ["--size", *size])
        check.ran_clean(run)
        for before, name in zip(["start", *TILES.values()], TILES.values()):
            now = run[name]
            part, opening, material = menu_state.things(now)[name], openings(now)[name], materials(now)[name]
            check(f"{what}, {name}: it is 12 cm wide and deep and stands on its table or on the floor", part.size == [12, 12, 8 if name == LID else 10] and part.shape == SHAPES[name] and now["picked_hangs"] == "0", part)
            check(f"{what}, {name}: ... of plastic, and loose", material.material == "Plastic" and not material.is_anchored, material)
            check(f"{what}, {name}: ... shut, neither light nor stiff, a door with its hinge on the right", (opening.set, opening.now, opening.moves, opening.hinge) == (0, 0, "normal", "right"), opening)
            check(f"{what}, {name}: ... white, and what opens has a color of its own", part.color == WHITE and opening.color != WHITE and part.name in menu_state.things(now), (part.color, opening.color))
            towards = math.degrees(math.atan2(part.place[1], part.place[0]))
            check(f"{what}, {name}: its front looks at the arm", part.turns[:2] == [0, 0] and abs(part.turns[2] - towards) <= 0.51, (part.turns, towards))
            low, high = (33, 37) if name == LID else (42, 47)
            check(f"{what}, {name}: ... which reaches it, as {ARM_OPENS_NEW_ONES} shows", low <= math.hypot(*part.place[:2]) <= high and abs(towards) <= 95.5, part.place)
            check(f"{what}, {name}: ... and it is inside of nothing", now["inside_each_other"] == "", now["inside_each_other"])
            check(f"{what}, {name}: it came with one step to undo", number(now, "undo_steps") == number(run[before], "undo_steps") + 1, now["undo_steps"])
            wide_open = run[f"{name}-open"]
            check(f"{what}, {name}: it has room to open all the way", openings(wide_open)[name].now == 1 and wide_open["status_is_warning"] == "0" and wide_open["inside_each_other"] == "", (openings(wide_open)[name], wide_open["status"]))
            said = controls(run[f"{name}-picked"])
            check(f"{what}, {name}: Properties say how it opens, and where the hinge of a door is", {"Frame", WHAT_OPENS[name], "Open", "Light", "Normal", "Stiff"} <= set(said) and ({"Left", "Right"} <= set(said)) == (name == DOOR), said)
        ways = sorted(math.degrees(math.atan2(part.place[1], part.place[0])) for name, part in menu_state.things(run[DRAWER]).items() if name in SHAPES)
        check(f"{what}: from the arm they are 45 degrees apart, so that it reaches over none to get at the next", len(ways) == 3 and min(b - a for a, b in zip(ways, ways[1:])) >= 44, ways)
        check(f"{what}: three have three colors", len({tuple(opening.color) for opening in openings(run[DRAWER]).values()}) == 3, run[DRAWER]["openings"])
        check(f"{what}: each opening was undone in one step", everything(run["undone"]) == everything(run[DRAWER]), run["undone"]["openings"])
        for name, state in run.states.items(): is_tidy(check, f"{what}, {name}", state)


def all_of_it_is_changed(check, root, port):
    """Every property of each can be changed, each change is one step to undo, and all of them are saved."""
    changes = {
        "size": [*typed("Part width", "14"), *typed("Part depth", "13"), *typed("Part height", "11")],
        "material": made_of("Wood"),
        "frame": ["click-on Frame", "click-on Green"],
        "moving": ["click-on {what}", "click-on Purple"],
        "own_color": ["click-on More colors", "slide Hue 0.5"],
        "open": ["slide Open 0.4"],
        "moves": ["click-on Stiff"],
        "light": ["click-on Light"],
        "hinge": ["click-on Left"],
        "anchored": ["click-on Anchored"],
    }
    for name in TILES.values():
        folder = make_folder(root, f"changed-{name}", {})
        own = {what: [step.format(what=WHAT_OPENS[name]) for step in steps] for what, steps in changes.items() if what != "hinge" or name == DOOR}
        count = len(own) + 2  # Each of the three sizes is a step.
        write_scene(folder, "one", [opens(name, (0.12, 0.12, 0.10), (0.42, 0.0))], usual=(ARM, WIDE_TABLE))
        file = folder / "scenes" / "changed" / "scene.xml"
        run = simulate(folder, port, [
            *open_scene("one"), f"click-on {name}", "state start", *(step for what, steps in own.items() for step in (*steps, "wait 0.1", f"state {what}")), *MENU_TOP, *save_as("changed"), "state saved",
            *["key cmd-z"] * count, "wait 0.1", "state undone", *MENU_TOP, *OPEN, "click-on changed", "click-on Open", "click-on Do not save", "wait 0.1", READ, "state opened", "click-on Home",
            *MENU_TOP, f"click-on {name}", "click-on Copy", "wait 0.1", "state copied", "key delete", "wait 0.1", "state deleted", f"click-on {name}", "key delete", "wait 0.1", "state both_deleted", "key cmd-z", "wait 0.1", "state brought_back", "quit"], STUDIO)
        check.ran_clean(run)
        part, opening, material = (lambda state: menu_state.things(run[state])[name]), (lambda state: openings(run[state])[name]), (lambda state: materials(run[state])[name])
        check(f"{name}: its size is typed in", part("size").size == [14, 13, 11], part("size").size)
        check(f"{name}: ... and it stays where it stands", part("size").place == part("start").place, part("size").place)
        check(f"{name}: it can be of another material", material("material").material == "Wood" and abs(material("material").mass / material("size").mass - 700 / 620) < 1e-3, material("material"))
        check(f"{name}: its frame gets a color, and what opens keeps its own", part("frame").color == [0.38, 0.55, 0.65] and opening("frame").color == opening("start").color, (part("frame").color, opening("frame").color))
        check(f"{name}: ... and the other way round", opening("moving").color == [0.76, 0.40, 0.70] and part("moving").color == part("frame").color, (part("moving").color, opening("moving").color))
        check(f"{name}: ... one of one's own too", abs(opening("own_color").color[0] - 0.5) < 0.02 and part("own_color").color == part("frame").color, opening("own_color").color)
        check(f"{name}: it can be set open", opening("open").set == opening("open").now == 0.4 and part("open").place == part("size").place, opening("open"))
        check(f"{name}: it can be stiff and light", (opening("moves").moves, opening("light").moves) == ("stiff", "light"), (opening("moves").moves, opening("light").moves))
        if name == DOOR:
            check("the hinge of the door goes to the other side", opening("hinge").hinge == "left" and opening("light").hinge == "right", opening("hinge"))
            right, left = opening("light"), opening("hinge")
            check("... and it opens as in a mirror", np.allclose(left.rows, right.rows.T) and np.allclose(np.multiply(left.middle, [1, -1, 1]), right.middle) and right.rows[1][0] > 0.5, (right, left))
        check(f"{name}: it can be anchored", material("anchored").is_anchored and not material("light").is_anchored, material("anchored"))
        steps = [number(run[state], "undo_steps") for state in ("start", *own)]
        check(f"{name}: each change is one step to undo", [b - a for a, b in zip(steps, steps[1:])] == [3] + [1] * (len(own) - 1), steps)
        check(f"{name}: ... and all are undone", everything(run["undone"]) == everything(run["start"]), run["undone"]["openings"])
        check(f"{name}: saved and opened again, all is as it was", everything(run["opened"]) == everything(run["anchored"]) != everything(run["undone"]), (run["opened"]["openings"], run["anchored"]["openings"]))
        check(f"{name}: ... and nothing is left to save", run["opened"]["scene_unsaved"] == "0" and run["saved"]["scene_unsaved"] == "0", run["opened"]["scene_unsaved"])
        copies = [opening for opening in openings(run["copied"]).values() if opening.name != name]
        one, other = openings(run["copied"])[name], copies[0]
        check(f"{name}: a copy opens as the first does", len(copies) == 1 and (one.set, one.moves, one.hinge, one.color) == (other.set, other.moves, other.hinge, other.color), copies)
        check(f"{name}: ... and stands beside it", run["copied"]["inside_each_other"] == "" and menu_state.things(run["copied"])[other.name].size == part("opened").size, run["copied"]["inside_each_other"])
        check(f"{name}: it is deleted and brought back", list(openings(run["deleted"])) == [name] and openings(run["both_deleted"]) == {} and everything(run["brought_back"]) == everything(run["deleted"]), run["brought_back"]["openings"])

        again = simulate(folder, port, [*open_scene("changed"), "state opened", f"click-on {name}", "slide Open 1", "click-on Undo", *MENU_TOP, *save_as("again"), "quit"], STUDIO)
        check.ran_clean(again)
        check(f"{name}: another day it is still as it was", everything(again["opened"]) == everything(run["anchored"]), again["opened"]["openings"])
        check(f"{name}: ... and is saved to the same bytes", (folder / "scenes" / "again" / "scene.xml").read_bytes() == file.read_bytes(), file.read_text())


def limits(check, root, port):
    """The smallest each may be leaves the fingers room at the handle, and the largest is as for every part."""
    smallest = {LID: (3, 6, 2.8), DOOR: (2.8, 3, 6), DRAWER: (3.7, 6, 4)}
    folder = make_folder(root, "limits", {})
    write_scene(folder, "three", [opens(name, (0.12, 0.12, 0.10), (0.45, 0.3 * n - 0.3)) for n, name in enumerate(smallest)], usual=(ARM, WIDE_TABLE))
    fields = ("Part width", "Part depth", "Part height")
    run = simulate(folder, port, [
        *open_scene("three"), *(step for name, sizes in smallest.items() for step in (
            f"click-on {name}", "state start", *(step for field, size in zip(fields, sizes) for step in (f"click-on {field}", f"type ^{size - 0.01:.2f}", f"state {name}-{field}", "key esc", *typed(field, f"{size}"))), f"state {name}-smallest",
            *(step for field in fields for step in (f"click-on {field}", "type ^100.1", f"state {name}-{field}-most", "key esc")))), "quit"], STUDIO)
    check.ran_clean(run)
    for name, sizes in smallest.items():
        for field, size in zip(fields, sizes):
            refused = run[f"{name}-{field}"]
            check(f"{name}: {field} is refused under {size} cm, and the limits are said", (refused["status"], refused["status_is_warning"]) == (f"{field} can be {size} to 100.", "1"), refused["status"])
            check(f"{name}: ... and over a metre", run[f"{name}-{field}-most"]["status"] == f"{field} can be {size} to 100.", run[f"{name}-{field}-most"]["status"])
        check(f"{name}: just so small it can be", menu_state.things(run[f"{name}-smallest"])[name].size == list(sizes), menu_state.things(run[f"{name}-smallest"])[name].size)


def stands_as_it_is_open(check, root, port):
    """What is open counts as it stands: for the frame around it, for the mouse, and for what is in its way. So does the handle."""
    size, cm = (0.12, 0.12, 0.10), (12, 12, 10)
    for name in TILES.values():
        folder = make_folder(root, f"stands-{name}", {})
        # It looks to the camera. A block stands where the door or the drawer goes, and a shelf hangs over the lid.
        in_the_way = {DOOR: scene_files.part("block", "box", (0.03, 0.03, 0.08), (0.07, -0.43, TABLE_TOP)), DRAWER: scene_files.part("block", "box", (0.03, 0.03, 0.08), (0.02, -0.33, TABLE_TOP)),
                      LID: scene_files.part("shelf", "box", (0.3, 0.3, 0.01), (0.2, -0.33, TABLE_TOP + 0.18), anchored=True)}
        write_scene(folder, "one", [opens(name, size, (0.2, -0.45), 40 if name == LID else 0), scene_files.part("far", "box", (0.03,) * 3, (0.5, 0.4, TABLE_TOP))], usual=(ARM, WIDE_TABLE))
        write_scene(folder, "blocked", [opens(name, size, (0.2, -0.33)), in_the_way[name]], usual=(ARM, WIDE_TABLE))
        half = 0.5
        first = simulate(folder, port, [*open_scene("one"), f"click-on {name}", "wait 0.1", "state shut", f"slide Open {half}", "wait 0.1", "state open", "quit"], STUDIO)
        shut, open_ = first["shut"], first["open"]
        check.ran_clean(first)
        bar_in_room = openings(open_)[name].of(handle_of(name, cm))
        bar = Eye(open_).on_screen(list(bar_in_room))
        low, high = (numbers(open_, "picked_frame")[k:k + 3] for k in (0, 3))
        check(f"{name}: the frame around it takes in the handle while it is shut", numbers(shut, "picked_frame") == ([-6, -6, -5, 6, 6, 8.5] if name == LID else [-9.5, -6, -5, 6, 6, 5]), shut["picked_frame"])
        part = menu_state.things(open_)[name]
        own = np.array(turned_axes(part.turns)) @ (bar_in_room - np.array(part.middle))
        check(f"{name}: ... and where it is while it is open", all(low[k] - 1e-6 <= own[k] <= high[k] + 1e-6 for k in range(3)) and numbers(open_, "picked_frame") != numbers(shut, "picked_frame"), (own, open_["picked_frame"]))

        spot = f"{bar[0]:.1f} {bar[1]:.1f}"
        second = simulate(folder, port, [
            *open_scene("one"), f"click-on {name}", f"slide Open {half}", "click-on far", "wait 0.1", "state other", f"drag {spot} {spot}", "wait 1.6", "state clicked",
            f"drag {spot} {bar[0] + 60:.1f} {bar[1]:.1f}", "wait 1.6", "state dragged", "key cmd-z", "wait 0.1", "state dragged_back", "quit"], STUDIO)
        check.ran_clean(second)
        check(f"{name}: a click on the handle where it is now picks it", second["other"]["picked"] == "far" and second["clicked"]["picked"] == name and everything(second["clicked"]) == everything(second["other"]), second["clicked"]["picked"])
        check(f"{name}: ... and it is dragged by it, as open as it is", menu_state.things(second["dragged"])[name].place != part.place and openings(second["dragged"])[name].now == half, second["dragged"]["openings"])
        check(f"{name}: ... in one step to undo", everything(second["dragged_back"]) == everything(second["clicked"]), second["dragged_back"]["openings"])

        third = simulate(folder, port, [*open_scene("blocked"), "state start", f"click-on {name}", "slide Open 1", "wait 0.1", "state blocked", "slide Open 0", "wait 0.1", "state shut", "quit"], STUDIO)
        check.ran_clean(third)
        other = "shelf" if name == LID else "block"
        check(f"{name}: it opens until something is in its way", 0.05 < openings(third["blocked"])[name].now < 0.95 and third["blocked"]["inside_each_other"] == "", openings(third["blocked"])[name])
        check(f"{name}: ... and says what", third["blocked"]["status"] == f"{name} goes no further: {other} is in the way.", third["blocked"]["status"])
        check(f"{name}: ... and it shuts again", everything(third["shut"]) == everything(third["start"]), third["shut"]["openings"])


def things_lie_in_it(check, root, port):
    """Things are dragged into an open box and an open drawer without a warning. They lie in it when Play begins, also when it was shut over them."""
    size = (0.12, 0.12, 0.10)
    for name in (LID, DRAWER):
        folder = make_folder(root, f"inside-{name}", {})
        at, over = (0.2, -0.45), 0.13
        into = (at[0] - 0.02, at[1]) if name == LID else (at[0] - 0.06 - 0.05, at[1])  # The open drawer's middle.
        write_scene(folder, "one", [opens(name, size, at, share=1.0), scene_files.part("ball", "ball", (0.03,) * 3, (at[0] - 0.02, at[1] - 0.3, TABLE_TOP + over))], usual=(ARM, WIDE_TABLE))
        first = simulate(folder, port, [*open_scene("one"), "click-on ball", "state start", "quit"], STUDIO)
        check.ran_clean(first)
        eye, ball = Eye(first["start"]), menu_state.things(first["start"])["ball"]
        begin, to = eye.on_screen(ball.middle), eye.on_screen([100 * into[0], 100 * into[1], ball.middle[2]])
        run = simulate(folder, port, [
            *open_scene("one"), "click-on ball", f"drag {begin[0]:.1f} {begin[1]:.1f} {to[0]:.1f} {to[1]:.1f}", "wait 1.6", "state over", "click-on Put down", "wait 0.1", "state inside", f"click-on {name}", "slide Open 0", "wait 0.1", "state shut",
            "click-on Play physics", "wait 1", "state playing_shut", "click-on Reset", "wait 0.1", "click-on Undo", "wait 0.1", "state open_again", "click-on Play physics", "wait 1.5", "state playing", "click-on Reset", "wait 0.1", "state reset", "quit"], STUDIO)
        check.ran_clean(run)
        for state in ("over", "inside", "shut", "open_again", "reset"):
            check(f"{name}, {state}: nothing is said to be inside anything", run[state]["inside_each_other"] == "" and run[state]["status_is_warning"] == "0", (run[state]["inside_each_other"], run[state]["status"]))

        def lies(state: dict, share: float) -> bool:
            """Whether the ball is between the walls and on the floor of what it is in: of the frame, or of the drawer where that is now."""
            now, ball = openings(state)[name], places(state)["ball"]
            middle, floor = (now.middle, -5 + 0.5 + WALL) if name == DRAWER else (menu_state.things(state)[name].middle, -5 + WALL)
            x, y, z = 100 * np.array([ball.x, ball.y, ball.z]) - np.array(middle)
            return abs(now.now - share) < 1e-6 and max(abs(x), abs(y)) <= 6 - WALL - 1.5 + 0.1 and abs(z - floor - 1.5) < 0.05
        for state, share, words in (("inside", 1, "put down it lies in it"), ("shut", 0, "shut, it is still in it"), ("playing_shut", 0, "... and while physics is on"), ("playing", 1, "open, it lies in it while physics is on")):
            check(f"{name}: {words}", lies(run[state], share), (places(run[state])["ball"], openings(run[state])[name]))
        check(f"{name}: Reset puts all of it back", everything(run["reset"]) == everything(run["inside"]) and run["reset"]["places"] == run["open_again"]["places"], run["reset"]["places"])


def changes_while_playing(check, root, port):
    """While physics is on, a change of it resets that first and is then made, as without physics. What is open begins as far as it was set, and Reset puts it back there."""
    folder = make_folder(root, "changes", {})
    write_scene(folder, "one", [opens(DOOR, (0.12, 0.12, 0.10), (0.45, 0.0), share=0.6), opens(LID, (0.12, 0.12, 0.08), (0.45, 0.3), share=0.2, moves="light")], usual=(ARM, WIDE_TABLE))
    first = simulate(folder, port, [*open_scene("one"), f"click-on {DOOR}", "wait 0.1", "state start", "quit"], STUDIO)
    check.ran_clean(first)
    label = next(text for text in texts(first["start"]) if text.words == "Open")
    row = (label.top + label.bottom) / 2
    pull = f"drag {label.left + 220:.0f} {row:.0f} {label.left + 130:.0f} {row:.0f}"  # With the mouse, on the slider beside its name.
    tries = {"how far": [pull, "wait 1.6"], "how hard": ["click-on Stiff"], "the hinge": ["click-on Left"], "the door's color": ["click-on Door", "click-on Green"], "Anchored": ["click-on Anchored"], "delete": ["key delete"]}
    steps = [*open_scene("one"), f"click-on {DOOR}", "wait 0.1", "state start", "click-on Play physics", "wait 0.1", "state playing", "wait 1.6", "state later", "click-on Reset", "wait 0.1", "state reset"]
    for name, tried in tries.items():
        for mode in ("off", "on"):
            steps += [*([] if mode == "off" else ["click-on Play physics", "wait 0.3"]), *tried, "wait 0.1", f"state {name} {mode}", "click-on Undo", "wait 0.1", f"state {name} {mode} undone", f"click-on {DOOR}", "wait 0.1"]
    run = simulate(folder, port, [*steps, "quit"], STUDIO, timeout=150)
    check.ran_clean(run)
    for name in tries:
        plain, state, undone = run[f"{name} off"], run[f"{name} on"], run[f"{name} on undone"]
        check(f"{name}: it can be changed", everything(plain) != everything(run["start"]), plain["openings"])
        check(f"{name}: ... while physics is on too, which that resets", state["physics"] == "off" and everything(state) == everything(plain), (state["physics"], state["openings"], plain["openings"]))
        check(f"{name}: ... in one step to undo", everything(undone) == everything(run["start"]), undone["openings"])
    check("the door begins as far open as it was set, and stays", abs(openings(run["playing"])[DOOR].now - 0.6) < 1e-3 and abs(openings(run["later"])[DOOR].now - 0.6) < 1e-3, openings(run["later"])[DOOR])
    check("the light lid falls shut meanwhile", openings(run["later"])[LID].now < 0.001 and openings(run["later"])[LID].set == 0.2, openings(run["later"])[LID])
    check("Reset puts all back to the last digit", run["reset"]["openings"] == run["start"]["openings"] and run["reset"]["places"] == run["start"]["places"], (run["reset"]["openings"], run["start"]["openings"]))
    check("the slider had shut it by some", openings(run["how far on"])[DOOR].set < 0.55, openings(run["how far on"])[DOOR])


def on_line(degrees: float, away: float, aside: float) -> tuple:
    """A place on the table: so far along a line from the arm's shoulder that is turned to the left, and so far to the left of it."""
    turn = math.radians(degrees)
    return arm_opens.SHOULDER + away * math.cos(turn) - aside * math.sin(turn), away * math.sin(turn) + aside * math.cos(turn)


def for_the_arm(name: str, size, handle_at, turn: float, **more) -> arm_opens.Thing:
    """Its place is rounded to what is typed."""
    at = arm_opens.where_handle_is(SHAPES[name], size, handle_at, turn, more.get("hinge", "right"))
    return arm_opens.Thing(SHAPES[name], size, [round(x, 3) for x in at], turn, **more)


# The fingers end up nearly along a door or a lid that turns under them, so these stand where that leaves them room. The roll is about where the search for a pose begins.
OPENED_BY_ARM = {
    DRAWER: for_the_arm(DRAWER, (0.13, 0.13, 0.11), on_line(0, 0.31, 0), 0, opens=0.08, tilts=(-25, -40), roll=-12, pull=3.5),
    DOOR: for_the_arm(DOOR, (0.12, 0.14, 0.11), on_line(-40, 0.32, -0.15), -40, opens=70, tilts=(-25, -40), roll=-102, pull=1.5, hinge="left"),
    LID: for_the_arm(LID, (0.13, 0.12, 0.09), on_line(30, 0.18, 0.18), -60, opens=55, tilts=(-50, -40), roll=19, pull=2.5),
}


def as_typed(thing: arm_opens.Thing) -> list[str]:
    """It goes there through the air, over all that stands around."""
    x, y, _ = thing.middle
    turn = thing.turn.as_euler("zyx", degrees=True)[0]
    return [*typed("Part up", "50"), *typed("Turn about Z", f"{turn:.0f}"), *typed("Part X", f"{100 * x:.1f}"), *typed("Part Y", f"{100 * y:.1f}"), "click-on Put down",
            *(step for field, size in zip(("width", "depth", "height"), thing.size) for step in typed(f"Part {field}", f"{100 * size:.4g}"))]


def as_placed(part: PartNow, **how) -> arm_opens.Thing:
    """The same thing where the program has put it."""
    thing = arm_opens.Thing(part.shape, [size / 100 for size in part.size], (0, 0), part.turns[2], **how)
    thing.middle = np.array(part.middle) / 100
    return thing


def share_of(name: str, thing: arm_opens.Thing) -> float:
    """How far the slider is when it is so far open."""
    return thing.opens / (0.75 * (thing.size[0] - 2 * arm_opens.WALL - 0.001)) if name == DRAWER else thing.opens / 110


def write_recording(folder: pathlib.Path, world: str, recording: list) -> None:
    recordings = folder / "scenes" / world / "recordings"
    recordings.mkdir(exist_ok=True)
    simulator_run.write_recording(recordings / "opens.txt", recording)


def played(check, folder: pathlib.Path, port: int, world: str, recording: list) -> tuple:
    """The world is opened, and its recording is played on screen while physics is on. The states while it plays come one after the other."""
    looks = round(lasts(recording) / 0.6) + 2
    run = simulate(folder, port, [*open_scene(world), *on_screen_only("opens"), "state start", "click-on Play physics", "wait-for physics playing 30", *(step for n in range(looks) for step in ("wait 0.4", f"state at_{n}")), "click-on Reset", "wait 0.1", "state reset", "quit"], STUDIO)
    check.ran_clean(run)
    check("nothing is sent to the real arm", run["start"]["edit_real_arm"] == "0" and all(state["motors_on"] == "0" for state in run.states.values()), run["start"]["edit_real_arm"])
    return run, [run[f"at_{n}"] for n in range(looks)]


def is_opened(check, name: str, thing: arm_opens.Thing, states: list, at_least: float) -> None:
    whole, shares = share_of(name, thing), [openings(state)[name].now for state in states]
    check(f"{name}: the arm opens it", shares[0] < 0.001 and at_least * whole < max(shares) < whole * 1.25, (whole, [round(share, 3) for share in shares]))
    check(f"{name}: ... and it stays open", shares[-1] > at_least * whole and shares[-1] == shares[-2], shares[-3:])
    # The middle of the bar, by where its lid, door or drawer is, against where the fingers are, by the angles of the arm's joints.
    bar = np.array(handle_of(name, [100 * size for size in thing.size])) * [1, -1 if thing.hinge == "left" else 1, 1]
    until = shares.index(max(shares))
    while_it_opens = [state for state, share in zip(states[:until], shares) if 0.1 * whole < share and pose(state)[5] < 0.06]
    away = [math.dist(openings(state)[name].of(bar), 100 * arm_opens.fingers(pose(state)[:5])[0]) for state in while_it_opens]
    check(f"{name}: ... by its handle", len(away) > 0 and max(away) < 2.5, away)  # Half the bar.


def the_arm_opens_them(check, root, port):
    """All of it: the three come from the Toolbox, everything about them is changed, the world is saved and opened again another day, the anchored arm opens each by
    its handle, and Reset puts all back as it was placed."""
    recording, _ = arm_opens.opening(list(OPENED_BY_ARM.values()), REST)
    folder = make_folder(root, "arm", {})
    others = {DRAWER: ["Wood", "Blue", "Yellow", "Stiff", "Anchored"], DOOR: ["Wood", "Green", "Orange", "Light", "Left"], LID: ["Rubber", "Black", "Purple", "Normal", "Anchored"]}
    tiles = {name: tile for tile, name in TILES.items()}
    change = lambda name, thing: [*from_toolbox(tiles[name]), *as_typed(thing), *made_of(others[name][0]), "click-on Frame", f"click-on {others[name][1]}", f"click-on {WHAT_OPENS[name]}", f"click-on {others[name][2]}",
                                  *(f"click-on {words}" for words in others[name][3:]), "wait 0.1", f"state {name}"]
    made = simulate(folder, port, ["wait 0.3", *table_with(width=120, depth=120, height=3, x=20), *MENU_TOP, "click-on SO-101", "click-on Anchor", *(step for name, thing in OPENED_BY_ARM.items() for step in change(name, thing)), *MENU_TOP, *save_as("three"), "state saved", "quit"], STUDIO)
    check.ran_clean(made)
    saved = made["saved"]
    for name, thing in OPENED_BY_ARM.items():
        part, opening, material = menu_state.things(saved)[name], openings(saved)[name], materials(saved)[name]
        wanted = others[name]
        check(f"{name}: it has the size and the place that were typed", np.allclose(part.size, [100 * size for size in thing.size]) and np.allclose(part.middle, 100 * thing.middle, atol=0.03), (part, thing.middle))
        check(f"{name}: ... and all else that was picked", material.material == wanted[0] and opening.moves == wanted[3].lower() and (opening.hinge == "left") == (name == DOOR) and material.is_anchored == ("Anchored" in wanted), (material, opening))
    check("the three stand free, and nothing is said against it", saved["inside_each_other"] == "" and saved["status_is_warning"] == "0", (saved["inside_each_other"], saved["status"]))

    write_recording(folder, "three", recording)
    run, states = played(check, folder, port, "three", recording)
    before, after = run["start"], run["reset"]
    check("another day all is as it was", everything(before) == everything(saved), (everything(before), everything(saved)))
    for name, thing in OPENED_BY_ARM.items(): is_opened(check, name, thing, states, 0.88)
    check("Reset puts all back as it was placed, to the last digit", after["physics"] == "off" and everything(after) == everything(before) and after["openings"] == before["openings"] and after["places"] == before["places"], (after["openings"], before["openings"]))


def the_arm_opens_new_ones(check, root, port):
    """In the world that the program begins with, each is opened just where the Toolbox puts it, loose as it comes. Only the arm is anchored."""
    folder = make_folder(root, "new", {})
    made = simulate(folder, port, ["wait 0.3", "click-on SO-101", "click-on Anchor", *from_toolbox(*TILES), "wait 0.1", "state placed", *MENU_TOP, *save_as("new"), "quit"], STUDIO)
    check.ran_clean(made)
    how = {LID: dict(opens=52, tilts=(-15, -30), roll=-12, pull=1.5), DOOR: dict(opens=55, tilts=(-30, -42), roll=78, pull=1.5), DRAWER: dict(opens=0.08, tilts=(-25, -40), roll=-12, pull=1.0)}
    things = {name: as_placed(menu_state.things(made["placed"])[name], **how[name]) for name in how}
    recording, _ = arm_opens.opening(list(things.values()), REST)
    write_recording(folder, "new", recording)
    run, states = played(check, folder, port, "new", recording)
    # Let go, a lid springs back a little: the box was pulled up and to the side while the fingers held it.
    for name, thing in things.items(): is_opened(check, name, thing, states, 0.75)
    moved = {name: places(states[-1])[name].from_(places(run["start"])[name]) for name in things}
    check("they hardly move, though nothing holds them", max(moved.values()) < 0.02, moved)
    check("Reset puts all back as it was placed", run["reset"]["places"] == run["start"]["places"] and run["reset"]["openings"] == run["start"]["openings"], run["reset"]["openings"])


SCENARIOS = [come_from_the_toolbox, all_of_it_is_changed, limits, stands_as_it_is_open, things_lie_in_it, changes_while_playing, the_arm_opens_them, the_arm_opens_new_ones]


if __name__ == "__main__":
    sys.exit(run_in_turns([named_in_the_command(SCENARIOS)], "things that open"))
