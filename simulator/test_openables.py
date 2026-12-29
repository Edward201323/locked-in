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

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arm_opens as A  # noqa: E402
import test_menu as M  # noqa: E402
import test_play as Y  # noqa: E402
import test_play_arm as R  # noqa: E402

LID, DOOR, DRAWER = "box-with-lid-1", "door-cabinet-1", "drawer-cabinet-1"
TILES = {"Box with lid": LID, "Cabinet with door": DOOR, "Cabinet with drawer": DRAWER}
SHAPES = {LID: "box_with_lid", DOOR: "cabinet_with_door", DRAWER: "cabinet_with_drawer"}
WHAT_OPENS = {LID: "Lid", DOOR: "Door", DRAWER: "Drawer"}
WHITE = [0.10, 0.03, 0.95]
MENU_TOP = ["wheel 1000 300 400", "wait 0.1"]  # Back up to the tree.
WALL = 0.4  # Centimetres, as all lengths in a state.
WIDE_TABLE = Y.part("table", "table", (1.2, 1.2, Y.TABLE_TOP), (0.2, 0.0, 0.0), material="Wood", anchored=True)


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
    return Y.part(name, shape, size, (*at, Y.TABLE_TOP), (0, 0, turn), **more).replace("/>", says + "/>")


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


def come_from_the_toolbox(c, root, port):
    """A new one is as it was decided: small, plastic, shut and loose. It stands with its front to the arm, where that reaches it, and with room to open."""
    for size in ((1280, 800), (900, 600)):
        what = f"{size[0]} x {size[1]}"
        folder = M.make_folder(root, f"toolbox-{size[0]}", {})
        run = M.simulate(folder, port, ["wait 0.3", "state start", "click-on Toolbox", *(step for tile, name in TILES.items() for step in (f"click-on {tile}", "key enter", "wait 0.1", f"state {name}")), "click-on Home",
                                        *(step for name in TILES.values() for step in (f"click-on {name}", "wait 0.1", f"state {name}-picked", "slide Open 1", "wait 0.1", f"state {name}-open", "click-on Undo")), "state undone", "quit"], M.STUDIO + ["--size", *size])
        c.ran_clean(run)
        for before, name in zip(["start", *TILES.values()], TILES.values()):
            now = run[name]
            part, opening, material = M.things(now)[name], openings(now)[name], M.materials(now)[name]
            c(f"{what}, {name}: it is 12 cm wide and deep and stands on its table or on the floor", part.size == [12, 12, 8 if name == LID else 10] and part.shape == SHAPES[name] and now["picked_hangs"] == "0", part)
            c(f"{what}, {name}: ... of plastic, and loose", material.material == "Plastic" and not material.is_anchored, material)
            c(f"{what}, {name}: ... shut, neither light nor stiff, a door with its hinge on the right", (opening.set, opening.now, opening.moves, opening.hinge) == (0, 0, "normal", "right"), opening)
            c(f"{what}, {name}: ... white, and what opens has a color of its own", part.color == WHITE and opening.color != WHITE and part.name in M.things(now), (part.color, opening.color))
            towards = math.degrees(math.atan2(part.place[1], part.place[0]))
            c(f"{what}, {name}: its front looks at the arm", part.turns[:2] == [0, 0] and abs(part.turns[2] - towards) <= 0.51, (part.turns, towards))
            low, high = (33, 37) if name == LID else (42, 47)
            c(f"{what}, {name}: ... which reaches it, as {ARM_OPENS_NEW_ONES} shows", low <= math.hypot(*part.place[:2]) <= high and abs(towards) <= 95.5, part.place)
            c(f"{what}, {name}: ... and it is inside of nothing", now["inside_each_other"] == "", now["inside_each_other"])
            c(f"{what}, {name}: it came with one step to undo", M.number(now, "undo_steps") == M.number(run[before], "undo_steps") + 1, now["undo_steps"])
            wide_open = run[f"{name}-open"]
            c(f"{what}, {name}: it has room to open all the way", openings(wide_open)[name].now == 1 and wide_open["status_is_warning"] == "0" and wide_open["inside_each_other"] == "", (openings(wide_open)[name], wide_open["status"]))
            said = M.controls(run[f"{name}-picked"])
            c(f"{what}, {name}: Properties say how it opens, and where the hinge of a door is", {"Frame", WHAT_OPENS[name], "Open", "Light", "Normal", "Stiff"} <= set(said) and ({"Left", "Right"} <= set(said)) == (name == DOOR), said)
        ways = sorted(math.degrees(math.atan2(part.place[1], part.place[0])) for name, part in M.things(run[DRAWER]).items() if name in SHAPES)
        c(f"{what}: from the arm they are 45 degrees apart, so that it reaches over none to get at the next", len(ways) == 3 and min(b - a for a, b in zip(ways, ways[1:])) >= 44, ways)
        c(f"{what}: three have three colors", len({tuple(opening.color) for opening in openings(run[DRAWER]).values()}) == 3, run[DRAWER]["openings"])
        c(f"{what}: each opening was undone in one step", everything(run["undone"]) == everything(run[DRAWER]), run["undone"]["openings"])
        for name, state in run.states.items(): M.is_tidy(c, f"{what}, {name}", state)


def all_of_it_is_changed(c, root, port):
    """Every property of each can be changed, each change is one step to undo, and all of them are saved."""
    changes = {
        "size": [*M.typed("Part width", "14"), *M.typed("Part depth", "13"), *M.typed("Part height", "11")],
        "material": M.made_of("Wood"),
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
        folder = M.make_folder(root, f"changed-{name}", {})
        own = {what: [step.format(what=WHAT_OPENS[name]) for step in steps] for what, steps in changes.items() if what != "hinge" or name == DOOR}
        count = len(own) + 2  # Each of the three sizes is a step.
        Y.write_scene(folder, "one", [opens(name, (0.12, 0.12, 0.10), (0.42, 0.0))], usual=(Y.ARM, WIDE_TABLE))
        file = folder / "scenes" / "changed" / "scene.xml"
        run = M.simulate(folder, port, [
            *Y.open_scene("one"), f"click-on {name}", "state start", *(step for what, steps in own.items() for step in (*steps, "wait 0.1", f"state {what}")), *MENU_TOP, *M.save_as("changed"), "state saved",
            *["key cmd-z"] * count, "wait 0.1", "state undone", *MENU_TOP, *M.OPEN, "click-on changed", "click-on Open", "click-on Do not save", "wait 0.1", M.READ, "state opened", "click-on Home",
            *MENU_TOP, f"click-on {name}", "click-on Copy", "wait 0.1", "state copied", "key delete", "wait 0.1", "state deleted", f"click-on {name}", "key delete", "wait 0.1", "state both_deleted", "key cmd-z", "wait 0.1", "state brought_back", "quit"], M.STUDIO)
        c.ran_clean(run)
        part, opening, material = (lambda state: M.things(run[state])[name]), (lambda state: openings(run[state])[name]), (lambda state: M.materials(run[state])[name])
        c(f"{name}: its size is typed in", part("size").size == [14, 13, 11], part("size").size)
        c(f"{name}: ... and it stays where it stands", part("size").place == part("start").place, part("size").place)
        c(f"{name}: it can be of another material", material("material").material == "Wood" and abs(material("material").mass / material("size").mass - 700 / 620) < 1e-3, material("material"))
        c(f"{name}: its frame gets a color, and what opens keeps its own", part("frame").color == [0.38, 0.55, 0.65] and opening("frame").color == opening("start").color, (part("frame").color, opening("frame").color))
        c(f"{name}: ... and the other way round", opening("moving").color == [0.76, 0.40, 0.70] and part("moving").color == part("frame").color, (part("moving").color, opening("moving").color))
        c(f"{name}: ... one of one's own too", abs(opening("own_color").color[0] - 0.5) < 0.02 and part("own_color").color == part("frame").color, opening("own_color").color)
        c(f"{name}: it can be set open", opening("open").set == opening("open").now == 0.4 and part("open").place == part("size").place, opening("open"))
        c(f"{name}: it can be stiff and light", (opening("moves").moves, opening("light").moves) == ("stiff", "light"), (opening("moves").moves, opening("light").moves))
        if name == DOOR:
            c("the hinge of the door goes to the other side", opening("hinge").hinge == "left" and opening("light").hinge == "right", opening("hinge"))
            right, left = opening("light"), opening("hinge")
            c("... and it opens as in a mirror", np.allclose(left.rows, right.rows.T) and np.allclose(np.multiply(left.middle, [1, -1, 1]), right.middle) and right.rows[1][0] > 0.5, (right, left))
        c(f"{name}: it can be anchored", material("anchored").is_anchored and not material("light").is_anchored, material("anchored"))
        steps = [M.number(run[state], "undo_steps") for state in ("start", *own)]
        c(f"{name}: each change is one step to undo", [b - a for a, b in zip(steps, steps[1:])] == [3] + [1] * (len(own) - 1), steps)
        c(f"{name}: ... and all are undone", everything(run["undone"]) == everything(run["start"]), run["undone"]["openings"])
        c(f"{name}: saved and opened again, all is as it was", everything(run["opened"]) == everything(run["anchored"]) != everything(run["undone"]), (run["opened"]["openings"], run["anchored"]["openings"]))
        c(f"{name}: ... and nothing is left to save", run["opened"]["scene_unsaved"] == "0" and run["saved"]["scene_unsaved"] == "0", run["opened"]["scene_unsaved"])
        copies = [opening for opening in openings(run["copied"]).values() if opening.name != name]
        one, other = openings(run["copied"])[name], copies[0]
        c(f"{name}: a copy opens as the first does", len(copies) == 1 and (one.set, one.moves, one.hinge, one.color) == (other.set, other.moves, other.hinge, other.color), copies)
        c(f"{name}: ... and stands beside it", run["copied"]["inside_each_other"] == "" and M.things(run["copied"])[other.name].size == part("opened").size, run["copied"]["inside_each_other"])
        c(f"{name}: it is deleted and brought back", list(openings(run["deleted"])) == [name] and openings(run["both_deleted"]) == {} and everything(run["brought_back"]) == everything(run["deleted"]), run["brought_back"]["openings"])

        again = M.simulate(folder, port, [*Y.open_scene("changed"), "state opened", f"click-on {name}", "slide Open 1", "click-on Undo", *MENU_TOP, *M.save_as("again"), "quit"], M.STUDIO)
        c.ran_clean(again)
        c(f"{name}: another day it is still as it was", everything(again["opened"]) == everything(run["anchored"]), again["opened"]["openings"])
        c(f"{name}: ... and is saved to the same bytes", (folder / "scenes" / "again" / "scene.xml").read_bytes() == file.read_bytes(), file.read_text())


def limits(c, root, port):
    """The smallest each may be leaves the fingers room at the handle, and the largest is as for every part."""
    smallest = {LID: (3, 6, 2.8), DOOR: (2.8, 3, 6), DRAWER: (3.7, 6, 4)}
    folder = M.make_folder(root, "limits", {})
    Y.write_scene(folder, "three", [opens(name, (0.12, 0.12, 0.10), (0.45, 0.3 * n - 0.3)) for n, name in enumerate(smallest)], usual=(Y.ARM, WIDE_TABLE))
    fields = ("Part width", "Part depth", "Part height")
    run = M.simulate(folder, port, [
        *Y.open_scene("three"), *(step for name, sizes in smallest.items() for step in (
            f"click-on {name}", "state start", *(step for field, size in zip(fields, sizes) for step in (f"click-on {field}", f"type ^{size - 0.01:.2f}", f"state {name}-{field}", "key esc", *M.typed(field, f"{size}"))), f"state {name}-smallest",
            *(step for field in fields for step in (f"click-on {field}", "type ^100.1", f"state {name}-{field}-most", "key esc")))), "quit"], M.STUDIO)
    c.ran_clean(run)
    for name, sizes in smallest.items():
        for field, size in zip(fields, sizes):
            refused = run[f"{name}-{field}"]
            c(f"{name}: {field} is refused under {size} cm, and the limits are said", (refused["status"], refused["status_is_warning"]) == (f"{field} can be {size} to 100.", "1"), refused["status"])
            c(f"{name}: ... and over a metre", run[f"{name}-{field}-most"]["status"] == f"{field} can be {size} to 100.", run[f"{name}-{field}-most"]["status"])
        c(f"{name}: just so small it can be", M.things(run[f"{name}-smallest"])[name].size == list(sizes), M.things(run[f"{name}-smallest"])[name].size)


def stands_as_it_is_open(c, root, port):
    """What is open counts as it stands: for the frame around it, for the mouse, and for what is in its way. So does the handle."""
    size, cm = (0.12, 0.12, 0.10), (12, 12, 10)
    for name in TILES.values():
        folder = M.make_folder(root, f"stands-{name}", {})
        # It looks to the camera. A block stands where the door or the drawer goes, and a shelf hangs over the lid.
        in_the_way = {DOOR: Y.part("block", "box", (0.03, 0.03, 0.08), (0.07, -0.43, Y.TABLE_TOP)), DRAWER: Y.part("block", "box", (0.03, 0.03, 0.08), (0.02, -0.33, Y.TABLE_TOP)),
                      LID: Y.part("shelf", "box", (0.3, 0.3, 0.01), (0.2, -0.33, Y.TABLE_TOP + 0.18), anchored=True)}
        Y.write_scene(folder, "one", [opens(name, size, (0.2, -0.45), 40 if name == LID else 0), Y.part("far", "box", (0.03,) * 3, (0.5, 0.4, Y.TABLE_TOP))], usual=(Y.ARM, WIDE_TABLE))
        Y.write_scene(folder, "blocked", [opens(name, size, (0.2, -0.33)), in_the_way[name]], usual=(Y.ARM, WIDE_TABLE))
        half = 0.5
        first = M.simulate(folder, port, [*Y.open_scene("one"), f"click-on {name}", "wait 0.1", "state shut", f"slide Open {half}", "wait 0.1", "state open", "quit"], M.STUDIO)
        shut, open_ = first["shut"], first["open"]
        c.ran_clean(first)
        bar_in_room = openings(open_)[name].of(handle_of(name, cm))
        bar = M.Eye(open_).on_screen(list(bar_in_room))
        low, high = (M.numbers(open_, "picked_frame")[k:k + 3] for k in (0, 3))
        c(f"{name}: the frame around it takes in the handle while it is shut", M.numbers(shut, "picked_frame") == ([-6, -6, -5, 6, 6, 8.5] if name == LID else [-9.5, -6, -5, 6, 6, 5]), shut["picked_frame"])
        part = M.things(open_)[name]
        own = np.array(M.turned_axes(part.turns)) @ (bar_in_room - np.array(part.middle))
        c(f"{name}: ... and where it is while it is open", all(low[k] - 1e-6 <= own[k] <= high[k] + 1e-6 for k in range(3)) and M.numbers(open_, "picked_frame") != M.numbers(shut, "picked_frame"), (own, open_["picked_frame"]))

        spot = f"{bar[0]:.1f} {bar[1]:.1f}"
        second = M.simulate(folder, port, [
            *Y.open_scene("one"), f"click-on {name}", f"slide Open {half}", "click-on far", "wait 0.1", "state other", f"drag {spot} {spot}", "wait 1.6", "state clicked",
            f"drag {spot} {bar[0] + 60:.1f} {bar[1]:.1f}", "wait 1.6", "state dragged", "key cmd-z", "wait 0.1", "state dragged_back", "quit"], M.STUDIO)
        c.ran_clean(second)
        c(f"{name}: a click on the handle where it is now picks it", second["other"]["picked"] == "far" and second["clicked"]["picked"] == name and everything(second["clicked"]) == everything(second["other"]), second["clicked"]["picked"])
        c(f"{name}: ... and it is dragged by it, as open as it is", M.things(second["dragged"])[name].place != part.place and openings(second["dragged"])[name].now == half, second["dragged"]["openings"])
        c(f"{name}: ... in one step to undo", everything(second["dragged_back"]) == everything(second["clicked"]), second["dragged_back"]["openings"])

        third = M.simulate(folder, port, [*Y.open_scene("blocked"), "state start", f"click-on {name}", "slide Open 1", "wait 0.1", "state blocked", "slide Open 0", "wait 0.1", "state shut", "quit"], M.STUDIO)
        c.ran_clean(third)
        other = "shelf" if name == LID else "block"
        c(f"{name}: it opens until something is in its way", 0.05 < openings(third["blocked"])[name].now < 0.95 and third["blocked"]["inside_each_other"] == "", openings(third["blocked"])[name])
        c(f"{name}: ... and says what", third["blocked"]["status"] == f"{name} goes no further: {other} is in the way.", third["blocked"]["status"])
        c(f"{name}: ... and it shuts again", everything(third["shut"]) == everything(third["start"]), third["shut"]["openings"])


def things_lie_in_it(c, root, port):
    """Things are dragged into an open box and an open drawer without a warning. They lie in it when Play begins, also when it was shut over them."""
    size = (0.12, 0.12, 0.10)
    for name in (LID, DRAWER):
        folder = M.make_folder(root, f"inside-{name}", {})
        at, over = (0.2, -0.45), 0.13
        into = (at[0] - 0.02, at[1]) if name == LID else (at[0] - 0.06 - 0.05, at[1])  # The open drawer's middle.
        Y.write_scene(folder, "one", [opens(name, size, at, share=1.0), Y.part("ball", "ball", (0.03,) * 3, (at[0] - 0.02, at[1] - 0.3, Y.TABLE_TOP + over))], usual=(Y.ARM, WIDE_TABLE))
        first = M.simulate(folder, port, [*Y.open_scene("one"), "click-on ball", "state start", "quit"], M.STUDIO)
        c.ran_clean(first)
        eye, ball = M.Eye(first["start"]), M.things(first["start"])["ball"]
        begin, to = eye.on_screen(ball.middle), eye.on_screen([100 * into[0], 100 * into[1], ball.middle[2]])
        run = M.simulate(folder, port, [
            *Y.open_scene("one"), "click-on ball", f"drag {begin[0]:.1f} {begin[1]:.1f} {to[0]:.1f} {to[1]:.1f}", "wait 1.6", "state over", "click-on Put down", "wait 0.1", "state inside", f"click-on {name}", "slide Open 0", "wait 0.1", "state shut",
            "click-on Play physics", "wait 1", "state playing_shut", "click-on Reset", "wait 0.1", "click-on Undo", "wait 0.1", "state open_again", "click-on Play physics", "wait 1.5", "state playing", "click-on Reset", "wait 0.1", "state reset", "quit"], M.STUDIO)
        c.ran_clean(run)
        for state in ("over", "inside", "shut", "open_again", "reset"):
            c(f"{name}, {state}: nothing is said to be inside anything", run[state]["inside_each_other"] == "" and run[state]["status_is_warning"] == "0", (run[state]["inside_each_other"], run[state]["status"]))

        def lies(state: dict, share: float) -> bool:
            """Whether the ball is between the walls and on the floor of what it is in: of the frame, or of the drawer where that is now."""
            now, ball = openings(state)[name], Y.places(state)["ball"]
            middle, floor = (now.middle, -5 + 0.5 + WALL) if name == DRAWER else (M.things(state)[name].middle, -5 + WALL)
            x, y, z = 100 * np.array([ball.x, ball.y, ball.z]) - np.array(middle)
            return abs(now.now - share) < 1e-6 and max(abs(x), abs(y)) <= 6 - WALL - 1.5 + 0.1 and abs(z - floor - 1.5) < 0.05
        for state, share, words in (("inside", 1, "put down it lies in it"), ("shut", 0, "shut, it is still in it"), ("playing_shut", 0, "... and while physics is on"), ("playing", 1, "open, it lies in it while physics is on")):
            c(f"{name}: {words}", lies(run[state], share), (Y.places(run[state])["ball"], openings(run[state])[name]))
        c(f"{name}: Reset puts all of it back", everything(run["reset"]) == everything(run["inside"]) and run["reset"]["places"] == run["open_again"]["places"], run["reset"]["places"])


def changes_while_playing(c, root, port):
    """While physics is on, a change of it resets that first and is then made, as without physics. What is open begins as far as it was set, and Reset puts it back there."""
    folder = M.make_folder(root, "changes", {})
    Y.write_scene(folder, "one", [opens(DOOR, (0.12, 0.12, 0.10), (0.45, 0.0), share=0.6), opens(LID, (0.12, 0.12, 0.08), (0.45, 0.3), share=0.2, moves="light")], usual=(Y.ARM, WIDE_TABLE))
    first = M.simulate(folder, port, [*Y.open_scene("one"), f"click-on {DOOR}", "wait 0.1", "state start", "quit"], M.STUDIO)
    c.ran_clean(first)
    label = next(text for text in M.texts(first["start"]) if text.words == "Open")
    row = (label.top + label.bottom) / 2
    pull = f"drag {label.left + 220:.0f} {row:.0f} {label.left + 130:.0f} {row:.0f}"  # With the mouse, on the slider beside its name.
    tries = {"how far": [pull, "wait 1.6"], "how hard": ["click-on Stiff"], "the hinge": ["click-on Left"], "the door's color": ["click-on Door", "click-on Green"], "Anchored": ["click-on Anchored"], "delete": ["key delete"]}
    steps = [*Y.open_scene("one"), f"click-on {DOOR}", "wait 0.1", "state start", "click-on Play physics", "wait 0.1", "state playing", "wait 1.6", "state later", "click-on Reset", "wait 0.1", "state reset"]
    for name, tried in tries.items():
        for mode in ("off", "on"):
            steps += [*([] if mode == "off" else ["click-on Play physics", "wait 0.3"]), *tried, "wait 0.1", f"state {name} {mode}", "click-on Undo", "wait 0.1", f"state {name} {mode} undone", f"click-on {DOOR}", "wait 0.1"]
    run = M.simulate(folder, port, [*steps, "quit"], M.STUDIO, timeout=150)
    c.ran_clean(run)
    for name in tries:
        plain, state, undone = run[f"{name} off"], run[f"{name} on"], run[f"{name} on undone"]
        c(f"{name}: it can be changed", everything(plain) != everything(run["start"]), plain["openings"])
        c(f"{name}: ... while physics is on too, which that resets", state["physics"] == "off" and everything(state) == everything(plain), (state["physics"], state["openings"], plain["openings"]))
        c(f"{name}: ... in one step to undo", everything(undone) == everything(run["start"]), undone["openings"])
    c("the door begins as far open as it was set, and stays", abs(openings(run["playing"])[DOOR].now - 0.6) < 1e-3 and abs(openings(run["later"])[DOOR].now - 0.6) < 1e-3, openings(run["later"])[DOOR])
    c("the light lid falls shut meanwhile", openings(run["later"])[LID].now < 0.001 and openings(run["later"])[LID].set == 0.2, openings(run["later"])[LID])
    c("Reset puts all back to the last digit", run["reset"]["openings"] == run["start"]["openings"] and run["reset"]["places"] == run["start"]["places"], (run["reset"]["openings"], run["start"]["openings"]))
    c("the slider had shut it by some", openings(run["how far on"])[DOOR].set < 0.55, openings(run["how far on"])[DOOR])


def on_line(degrees: float, away: float, aside: float) -> tuple:
    """A place on the table: so far along a line from the arm's shoulder that is turned to the left, and so far to the left of it."""
    turn = math.radians(degrees)
    return A.SHOULDER + away * math.cos(turn) - aside * math.sin(turn), away * math.sin(turn) + aside * math.cos(turn)


def for_the_arm(name: str, size, handle_at, turn: float, **more) -> A.Thing:
    """Its place is rounded to what is typed."""
    at = A.where_handle_is(SHAPES[name], size, handle_at, turn, more.get("hinge", "right"))
    return A.Thing(SHAPES[name], size, [round(x, 3) for x in at], turn, **more)


# The fingers end up nearly along a door or a lid that turns under them, so these stand where that leaves them room. The roll is about where the search for a pose begins.
OPENED_BY_ARM = {
    DRAWER: for_the_arm(DRAWER, (0.13, 0.13, 0.11), on_line(0, 0.31, 0), 0, opens=0.08, tilts=(-25, -40), roll=-12, pull=3.5),
    DOOR: for_the_arm(DOOR, (0.12, 0.14, 0.11), on_line(-40, 0.32, -0.15), -40, opens=70, tilts=(-25, -40), roll=-102, pull=1.5, hinge="left"),
    LID: for_the_arm(LID, (0.13, 0.12, 0.09), on_line(30, 0.18, 0.18), -60, opens=55, tilts=(-50, -40), roll=19, pull=2.5),
}


def as_typed(thing: A.Thing) -> list[str]:
    """It goes there through the air, over all that stands around."""
    x, y, _ = thing.middle
    turn = thing.turn.as_euler("zyx", degrees=True)[0]
    return [*M.typed("Part up", "50"), *M.typed("Turn about Z", f"{turn:.0f}"), *M.typed("Part X", f"{100 * x:.1f}"), *M.typed("Part Y", f"{100 * y:.1f}"), "click-on Put down",
            *(step for field, size in zip(("width", "depth", "height"), thing.size) for step in M.typed(f"Part {field}", f"{100 * size:.4g}"))]


def as_placed(part: M.PartNow, **how) -> A.Thing:
    """The same thing where the program has put it."""
    thing = A.Thing(part.shape, [size / 100 for size in part.size], (0, 0), part.turns[2], **how)
    thing.middle = np.array(part.middle) / 100
    return thing


def share_of(name: str, thing: A.Thing) -> float:
    """How far the slider is when it is so far open."""
    return thing.opens / (0.75 * (thing.size[0] - 2 * A.WALL - 0.001)) if name == DRAWER else thing.opens / 110


def write_recording(folder: pathlib.Path, world: str, recording: list) -> None:
    recordings = folder / "scenes" / world / "recordings"
    recordings.mkdir(exist_ok=True)
    M.write_recording(recordings / "opens.txt", recording)


def played(c, folder: pathlib.Path, port: int, world: str, recording: list) -> tuple:
    """The world is opened, and its recording is played on screen while physics is on. The states while it plays come one after the other."""
    looks = round(R.lasts(recording) / 0.6) + 2
    run = M.simulate(folder, port, [*Y.open_scene(world), *R.on_screen_only("opens"), "state start", "click-on Play physics", "wait-for physics playing 30", *(step for n in range(looks) for step in ("wait 0.4", f"state at_{n}")), "click-on Reset", "wait 0.1", "state reset", "quit"], M.STUDIO)
    c.ran_clean(run)
    c("nothing is sent to the real arm", run["start"]["edit_real_arm"] == "0" and all(state["motors_on"] == "0" for state in run.states.values()), run["start"]["edit_real_arm"])
    return run, [run[f"at_{n}"] for n in range(looks)]


def is_opened(c, name: str, thing: A.Thing, states: list, at_least: float) -> None:
    whole, shares = share_of(name, thing), [openings(state)[name].now for state in states]
    c(f"{name}: the arm opens it", shares[0] < 0.001 and at_least * whole < max(shares) < whole * 1.25, (whole, [round(share, 3) for share in shares]))
    c(f"{name}: ... and it stays open", shares[-1] > at_least * whole and shares[-1] == shares[-2], shares[-3:])
    # The middle of the bar, by where its lid, door or drawer is, against where the fingers are, by the angles of the arm's joints.
    bar = np.array(handle_of(name, [100 * size for size in thing.size])) * [1, -1 if thing.hinge == "left" else 1, 1]
    until = shares.index(max(shares))
    while_it_opens = [state for state, share in zip(states[:until], shares) if 0.1 * whole < share and R.pose(state)[5] < 0.06]
    away = [math.dist(openings(state)[name].of(bar), 100 * A.fingers(R.pose(state)[:5])[0]) for state in while_it_opens]
    c(f"{name}: ... by its handle", len(away) > 0 and max(away) < 2.5, away)  # Half the bar.


def the_arm_opens_them(c, root, port):
    """All of it: the three come from the Toolbox, everything about them is changed, the world is saved and opened again another day, the anchored arm opens each by
    its handle, and Reset puts all back as it was placed."""
    recording, _ = A.opening(list(OPENED_BY_ARM.values()), R.REST)
    folder = M.make_folder(root, "arm", {})
    others = {DRAWER: ["Wood", "Blue", "Yellow", "Stiff", "Anchored"], DOOR: ["Wood", "Green", "Orange", "Light", "Left"], LID: ["Rubber", "Black", "Purple", "Normal", "Anchored"]}
    tiles = {name: tile for tile, name in TILES.items()}
    change = lambda name, thing: [*M.from_toolbox(tiles[name]), *as_typed(thing), *M.made_of(others[name][0]), "click-on Frame", f"click-on {others[name][1]}", f"click-on {WHAT_OPENS[name]}", f"click-on {others[name][2]}",
                                  *(f"click-on {words}" for words in others[name][3:]), "wait 0.1", f"state {name}"]
    made = M.simulate(folder, port, ["wait 0.3", *M.table_with(width=120, depth=120, height=3, x=20), *MENU_TOP, "click-on SO-101", "click-on Anchor", *(step for name, thing in OPENED_BY_ARM.items() for step in change(name, thing)), *MENU_TOP, *M.save_as("three"), "state saved", "quit"], M.STUDIO)
    c.ran_clean(made)
    saved = made["saved"]
    for name, thing in OPENED_BY_ARM.items():
        part, opening, material = M.things(saved)[name], openings(saved)[name], M.materials(saved)[name]
        wanted = others[name]
        c(f"{name}: it has the size and the place that were typed", np.allclose(part.size, [100 * size for size in thing.size]) and np.allclose(part.middle, 100 * thing.middle, atol=0.03), (part, thing.middle))
        c(f"{name}: ... and all else that was picked", material.material == wanted[0] and opening.moves == wanted[3].lower() and (opening.hinge == "left") == (name == DOOR) and material.is_anchored == ("Anchored" in wanted), (material, opening))
    c("the three stand free, and nothing is said against it", saved["inside_each_other"] == "" and saved["status_is_warning"] == "0", (saved["inside_each_other"], saved["status"]))

    write_recording(folder, "three", recording)
    run, states = played(c, folder, port, "three", recording)
    before, after = run["start"], run["reset"]
    c("another day all is as it was", everything(before) == everything(saved), (everything(before), everything(saved)))
    for name, thing in OPENED_BY_ARM.items(): is_opened(c, name, thing, states, 0.88)
    c("Reset puts all back as it was placed, to the last digit", after["physics"] == "off" and everything(after) == everything(before) and after["openings"] == before["openings"] and after["places"] == before["places"], (after["openings"], before["openings"]))


def the_arm_opens_new_ones(c, root, port):
    """In the world that the program begins with, each is opened just where the Toolbox puts it, loose as it comes. Only the arm is anchored."""
    folder = M.make_folder(root, "new", {})
    made = M.simulate(folder, port, ["wait 0.3", "click-on SO-101", "click-on Anchor", *M.from_toolbox(*TILES), "wait 0.1", "state placed", *MENU_TOP, *M.save_as("new"), "quit"], M.STUDIO)
    c.ran_clean(made)
    how = {LID: dict(opens=52, tilts=(-15, -30), roll=-12, pull=1.5), DOOR: dict(opens=55, tilts=(-30, -42), roll=78, pull=1.5), DRAWER: dict(opens=0.08, tilts=(-25, -40), roll=-12, pull=1.0)}
    things = {name: as_placed(M.things(made["placed"])[name], **how[name]) for name in how}
    recording, _ = A.opening(list(things.values()), R.REST)
    write_recording(folder, "new", recording)
    run, states = played(c, folder, port, "new", recording)
    # Let go, a lid springs back a little: the box was pulled up and to the side while the fingers held it.
    for name, thing in things.items(): is_opened(c, name, thing, states, 0.75)
    moved = {name: Y.places(states[-1])[name].from_(Y.places(run["start"])[name]) for name in things}
    c("they hardly move, though nothing holds them", max(moved.values()) < 0.02, moved)
    c("Reset puts all back as it was placed", run["reset"]["places"] == run["start"]["places"] and run["reset"]["openings"] == run["start"]["openings"], run["reset"]["openings"])


SCENARIOS = [come_from_the_toolbox, all_of_it_is_changed, limits, stands_as_it_is_open, things_lie_in_it, changes_while_playing, the_arm_opens_them, the_arm_opens_new_ones]


if __name__ == "__main__":
    sys.exit(M.run_in_turns([M.named_in_the_command(SCENARIOS)], "things that open"))
