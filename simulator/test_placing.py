#!/usr/bin/env python3
"""Putting things where they should stand, in the real program: a new one shows green or red where it would land, one that is dragged climbs onto low
things, and the arrows of Move slide the picked one along one line. Needs no arm; about two minutes.

    python simulator/test_placing.py             # everything
    python simulator/test_placing.py climb       # only the scenarios whose name contains this
    python simulator/test_placing.py -v          # list every check

Works like test_play.py. `placing` in a state is the new thing that follows the mouse: its name, whether it fits, where it would stand and why not.
"""
import math
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_menu as M  # noqa: E402
import test_play as Y  # noqa: E402

TOP = 3.0
TABLE = Y.part("table", "table", (0.9, 0.7, TOP / 100), (0.2, 0.0, 0.0), material="Wood", anchored=True)
DROPPED = "wait 1.6"


def block(name: str, x: float, y: float, up=TOP, size=(4, 4, 4), anchored=False) -> str:
    return Y.part(name, "box", tuple(side / 100 for side in size), (x / 100, y / 100, up / 100), anchored=anchored)


def begin(root, name: str, things: list, usual=(Y.ARM, TABLE)) -> tuple:
    folder = M.make_folder(root, name, {})
    Y.write_scene(folder, "bench", things, usual=usual)
    return folder, [*Y.open_scene("bench"), "state start"]


def at(run, state: str, name: str) -> list:
    return M.things(run[state])[name].place


def is_at(run, state: str, name: str, place, within=0.06) -> bool:
    return all(abs(a - b) <= within for a, b in zip(at(run, state, name), place))


def undos(run, state: str) -> int:
    return int(run[state]["undo_steps"])


class Held:
    """The new thing in hand."""

    def __init__(self, state: dict):
        words = state["placing"].split(":", 4)
        self.is_there = len(words) == 5
        self.name, self.looks, place, turn, self.why = words if self.is_there else ("", "none", "0 0 0", "0", "")
        self.place, self.turn = [float(word) for word in place.split()], float(turn)

    def __repr__(self): return str(vars(self))


def moved(name: str, x: float, y: float, state: str) -> list:
    return [f"movepart {name} {x} {y}", DROPPED, f"state {state}"]


def a_dragged_thing_climbs(c, root, port):
    """Onto a block, down again, into a bin, and one undo for each drag."""
    bin_ = Y.part("bin", "bin", (0.14, 0.12, 0.05), (0.42, 0.12, TOP / 100))
    folder, opened = begin(root, "climb", [block("a", 14, -20), block("b", 24, -20), bin_])
    run = M.simulate(folder, port, [
        *opened, *moved("a", 21, -20, "beside"), "shot beside", *moved("a", 24, -20, "on_top"), "shot on_top", "key cmd-z", "wait 0.1", "state undone",
        *moved("a", 24, -20, "on_top_again"), *moved("a", 32, -20, "down_again"), "key cmd-z", "wait 0.1", "state undone_down",
        *moved("a", 14, -20, "back"), *moved("a", 33, -20, "over_it"), *moved("a", 42, 12, "in_the_bin"), "shot in_the_bin", "key cmd-z", "wait 0.1", "state out_of_the_bin", "quit"], M.STUDIO)
    c.ran_clean(run)
    c("dragged a little into the other, it stops beside it with no gap", is_at(run, "beside", "a", (20, -20, TOP), 0.02), at(run, "beside", "a"))
    c("dragged on, it stands on it", is_at(run, "on_top", "a", (24, -20, TOP + 4)), at(run, "on_top", "a"))
    c("... and the other stayed", all(at(run, name, "b") == at(run, "start", "b") for name in run.states), None)
    c("... by one undo step, which takes it back beside it", undos(run, "on_top") == undos(run, "beside") + 1 and at(run, "undone", "a") == at(run, "beside", "a"), (undos(run, "beside"), undos(run, "on_top"), at(run, "undone", "a")))
    c("over the edge it comes down again", is_at(run, "down_again", "a", (32, -20, TOP)), at(run, "down_again", "a"))
    c("... and one undo puts it back on top", at(run, "undone_down", "a") == at(run, "on_top_again", "a"), at(run, "undone_down", "a"))
    c("one drag goes up and down over it", is_at(run, "over_it", "a", (33, -20, TOP)) and undos(run, "over_it") == undos(run, "back") + 1, (at(run, "back", "a"), at(run, "over_it", "a")))
    inside = at(run, "in_the_bin", "a")
    c("it goes over the wall of a bin and lies in it", TOP + 0.1 < inside[2] < TOP + 1 and abs(inside[0] - 42) < 1 and abs(inside[1] - 12) < 1, inside)
    c("nothing is inside another, and nothing hangs", all(run[name]["inside_each_other"] == "" and run[name]["picked_hangs"] == "0" for name in run.states), None)
    c("Undo takes it out of the bin again", at(run, "out_of_the_bin", "a") == at(run, "over_it", "a"), at(run, "out_of_the_bin", "a"))


def what_a_dragged_thing_does_not_climb(c, root, port):
    """High things, an arm, a top without room, and what was lifted by hand."""
    roof = [block("low", 24, 10, size=(6, 6, 2)), block("roof", 24, 10, up=TOP + 4, size=(8, 8, 1), anchored=True)]
    folder, opened = begin(root, "no-climb", [block("a", 14, -20), block("high", 24, -20, size=(4, 4, 6)), block("c", 14, 10), *roof, block("d", 40, -20), block("e", 48, -20), block("f", 0, -20)])
    run = M.simulate(folder, port, [
        *opened, *moved("a", 24, -20, "at_high"), *moved("c", 24, 10, "at_roof"), *moved("f", 0, 0, "at_arm"),
        "click-on d", "liftpart 40", DROPPED, "state lifted", *moved("d", 48, -20, "lifted_beside"), *moved("d", 40, 0, "lifted_away"), "quit"], M.STUDIO)
    c.ran_clean(run)
    c("6 cm are a hard stop", is_at(run, "at_high", "a", (20, -20, TOP), 0.02), at(run, "at_high", "a"))
    c("a top without room for it is a hard stop", is_at(run, "at_roof", "c", (19, 10, TOP), 0.02), at(run, "at_roof", "c"))
    c("it does not climb onto the arm", at(run, "at_arm", "f")[2] == TOP and at(run, "at_arm", "f")[1] < -4, at(run, "at_arm", "f"))
    up = at(run, "lifted", "d")[2]
    c("lifted by hand it hangs", up > TOP + 1 and run["lifted"]["picked_hangs"] == "1", up)
    c("... and stays at that height", at(run, "lifted_beside", "d")[2] == up == at(run, "lifted_away", "d")[2], (up, at(run, "lifted_beside", "d"), at(run, "lifted_away", "d")))
    c("... also beside another, that it does not climb", up > TOP + 4 or is_at(run, "lifted_beside", "d", (44, -20, up), 0.02), at(run, "lifted_beside", "d"))
    c("nothing is inside another", all(run[name]["inside_each_other"] == "" for name in run.states), None)


def over_the_edge_of_the_table(c, root, port):
    """A low table is a low thing, too: down from it and up again. From a high one it stays at its height, as before."""
    folder, opened = begin(root, "edge", [block("a", 20, -30)])
    high = Y.part("table", "table", (0.9, 0.7, 0.3), (0.2, 0.0, 0.0), material="Wood", anchored=True)
    Y.write_scene(folder, "high", [block("a", 20, -30, up=30)], usual=(Y.ARM.replace('up="0.03"', 'up="0.3"'), high))
    run = M.simulate(folder, port, [
        *opened, *moved("a", 20, -42, "down"), *moved("a", 20, -30, "up"), "quit"], M.STUDIO)
    c.ran_clean(run)
    high_run = M.simulate(folder, port, [*Y.open_scene("high"), *moved("a", 20, -42, "from_high"), "quit"], M.STUDIO)
    c.ran_clean(high_run)
    c("off a table of 3 cm it stands on the floor", is_at(run, "down", "a", (20, -42, 0)), at(run, "down", "a"))
    c("... and goes up onto the table again", is_at(run, "up", "a", (20, -30, TOP)), at(run, "up", "a"))
    c("off a table of 30 cm it stays at its height", is_at(high_run, "from_high", "a", (20, -42, 30), 0.02), at(high_run, "from_high", "a"))


def shown(x: float, y: float, up: float, state: str) -> list:
    return [f"point-at {x} {y} {up}", "wait 0.1", f"state {state}"]


def put(state: str) -> list:
    return ["press-there", DROPPED, f"state {state}"]


def a_new_thing_follows_the_mouse(c, root, port):
    """One click on the tile, one on the spot: on the table, on another block, in a bin, on the floor. Not over the arm."""
    bin_ = Y.part("bin", "bin", (0.14, 0.12, 0.05), (0.42, 0.12, TOP / 100))
    folder, opened = begin(root, "preview", [bin_])
    run = M.simulate(folder, port, [
        *opened, "click-on Toolbox", "click-on Box", "wait 0.1", "state picked_tile", *shown(20, -15, TOP, "free"), "shot free", *put("put_free"), "shot put_free",
        "click-on Box", *shown(20, -15, TOP + 4, "on_block"), "shot on_block", *put("put_on_block"), "click-on Box", *shown(42, 6, TOP + 2, "on_wall"), *shown(38.5, 15, TOP + 0.3, "in_bin"), "shot in_bin", *put("put_in_bin"),
        "click-on Ball", *shown(20, -45, 0, "on_floor"), *put("put_on_floor"),
        "click-on Box", *shown(0, 0, TOP + 5, "over_arm"), "shot over_arm", *put("put_over_arm"), "key esc", "wait 0.1", "state let_go",
        "key cmd-z", "wait 0.1", "state undone_ball", "key cmd-z", "wait 0.1", "state undone_box", "quit"], M.STUDIO)
    c.ran_clean(run)
    held = {name: Held(run[name]) for name in run.states}
    c("a click on the tile adds nothing yet", held["picked_tile"].name == "box-1" and not set(M.things(run["picked_tile"])) - set(M.things(run["start"])), held["picked_tile"])
    c("... and says what to do", run["picked_tile"]["status"] == "Click to put it down.  R turns it.  Esc lets go.", run["picked_tile"]["status"])
    for name, thing, place in (("free", "box-1", (20, -15, TOP)), ("on_block", "box-2", (20, -15, TOP + 4)), ("on_floor", "ball-1", (20, -45, 0))):
        c(f"{name}: it shows green where it would stand", held[name].looks == "fits" and all(abs(a - b) < 0.3 for a, b in zip(held[name].place, place)), held[name])
        c(f"{name}: a click puts it there", at(run, f"put_{name}", thing) == held[name].place and not held[f"put_{name}"].is_there, (at(run, f"put_{name}", thing), held[name]))
        c(f"{name}: ... picks it, and is one undo step", run[f"put_{name}"]["picked"] == thing and undos(run, f"put_{name}") == undos(run, name) + 1, (run[f"put_{name}"]["picked"], undos(run, name), undos(run, f"put_{name}")))
        c(f"{name}: ... and the Toolbox stays open", run[f"put_{name}"]["shown"] == "Toolbox", run[f"put_{name}"]["shown"])
    c("in the bin it lies on its bottom", held["in_bin"].looks == "fits" and TOP + 0.1 < held["in_bin"].place[2] < TOP + 1 and at(run, "put_in_bin", "box-3") == held["in_bin"].place, held["in_bin"])
    c("... also with the mouse on its wall", held["on_wall"].looks == "fits" and TOP + 0.1 < held["on_wall"].place[2] < TOP + 1, held["on_wall"])
    c("over the arm it is red, and it is said why", held["over_arm"].looks == "red" and held["over_arm"].why == "box-4 does not fit there: SO-101 is in the way.", held["over_arm"])
    c("... and a click puts nothing down", "box-4" not in M.things(run["put_over_arm"]) and held["put_over_arm"].is_there and undos(run, "put_over_arm") == undos(run, "over_arm"), held["put_over_arm"])
    c("... but says that too", run["put_over_arm"]["status"] == "box-4 does not fit there: SO-101 is in the way.", run["put_over_arm"]["status"])
    c("Esc lets go of it", not held["let_go"].is_there and run["let_go"]["parts"] == run["put_on_floor"]["parts"], held["let_go"])
    c("one undo takes the ball away, the next one the block", "ball-1" not in M.things(run["undone_ball"]) and "box-3" in M.things(run["undone_ball"]) and "box-3" not in M.things(run["undone_box"]), sorted(M.things(run["undone_box"])))


def it_can_be_turned_and_let_go(c, root, port):
    """R, Esc, other pages and keys while a new thing is in hand."""
    folder, opened = begin(root, "turned", [])
    M.write_stl(folder / "wedge.stl", M.wedge())
    pages = {"home": ["click-on Home"], "hidden": ["key tab"], "undo": ["key cmd-z"], "play": ["click-on Play physics"]}
    run = M.simulate(folder, port, [
        *opened, "click-on Toolbox", "click-on Bin", *shown(30, -15, TOP, "bin"), "key r", "wait 0.1", "state bin_turned", "shot bin_turned", *put("put_bin"),
        "click-on Cabinet with door", *shown(30, 15, TOP, "cabinet"), "shot cabinet", "key r", "wait 0.1", "state cabinet_turned", *shown(5, 25, TOP, "cabinet_elsewhere"), "key esc",
        "click-on Table", *shown(20, 115, 0, "table"), *shown(29, 68, 0, "table_on_arm"), "shot table_on_arm", "key esc", "click-on SO-101", *shown(20, 25, TOP, "second_arm"), "shot second_arm", *put("put_arm"),
        "click-on Box", "key r", "point-at", "click-on Ball", *shown(45, -25, TOP, "ball_instead"), "key enter", "wait 0.1", "state entered",
        f"choose-file {folder / 'wedge.stl'}", "wait-for scene_busy 0 5", "wait 0.2", *shown(45, 25, TOP, "file"), "shot file", *put("put_file"),
        *(step for name, steps in pages.items() for step in ("click-on Cup", *shown(45, 0, TOP, f"before_{name}"), *steps, "wait 0.2", f"state {name}", *(["key tab", "wait 0.1"] if name == "hidden" else []), *(["click-on Reset"] if name == "play" else []), *(["click-on Toolbox"] if name == "home" else []))),
        "quit"], M.STUDIO)
    c.ran_clean(run)
    held = {name: Held(run[name]) for name in run.states}
    c("R turns it by 90°", held["bin"].turn == 0 and held["bin_turned"].turn == 90 and M.things(run["put_bin"])["bin-1"].turns == [0, 0, 90], (held["bin"], held["bin_turned"]))
    c("a cabinet looks at the arm by itself, wherever it is", abs(held["cabinet"].turn - 27) <= 1 and abs(held["cabinet_elsewhere"].turn - 79 - 90) <= 1, (held["cabinet"], held["cabinet_elsewhere"]))
    c("... and R turns it on from there", held["cabinet_turned"].turn - held["cabinet"].turn == 90, held["cabinet_turned"])
    c("a second SO-101 is put down like all else", held["second_arm"].looks == "fits" and at(run, "put_arm", "SO-101-2") == held["second_arm"].place, held["second_arm"])
    c("a table fits on the floor, but not with a leg in an arm", held["table"].looks == "fits" and held["table"].place[2] == 0 and held["table_on_arm"].looks == "red" and "SO-101" in held["table_on_arm"].why, (held["table"], held["table_on_arm"]))
    c("a click on another tile takes that one instead", held["ball_instead"].name == "ball-1" and "box-1" not in M.things(run["entered"]), held["ball_instead"])
    c("Enter puts it on a free place", "ball-1" in M.things(run["entered"]) and not held["entered"].is_there and run["entered"]["inside_each_other"] == "", held["entered"])
    c("the part of a file is put down like all else", held["file"].name == "wedge" and held["file"].looks == "fits" and at(run, "put_file", "wedge") == held["file"].place, held["file"])
    for name in pages:
        c(f"{name}: lets go of it", held[f"before_{name}"].is_there and not held[name].is_there and not any(part.startswith("cup") for part in M.things(run[name])), (held[f"before_{name}"], held[name]))


def taken_in_hand_while_physics_is_on(c, root, port):
    folder, opened = begin(root, "in-play", [block("falls", 20, -15, up=30)])
    play, pause = ["click-on Play physics", "wait 1.5"], ["click-on Pause physics", "wait 0.1"]
    take = {"home": ["click-on View", "click-on Home", *M.BOX[:1]], "toolbox": ["click-on View", "click-on Toolbox", "click-on Box"]}
    steps = [step for name, way in take.items() for mode in ("playing", "paused") for step in (
        *play, *(pause if mode == "paused" else []), f"state {name}_{mode}_before", *way, *shown(45, -25, TOP, f"{name}_{mode}_held"), "key esc", "wait 0.1", f"state {name}_{mode}_let_go", "click-on Reset", "wait 0.1")]
    run = M.simulate(folder, port, [*opened, *steps, *play, *take["toolbox"], *shown(45, -25, TOP, "last_held"), *put("put_down"), "quit"], M.STUDIO)
    c.ran_clean(run)
    height = lambda state: Y.places(run[state])["falls"].z
    for name in take:
        for mode in ("playing", "paused"):
            before, held, let_go = (f"{name}_{mode}_{when}" for when in ("before", "held", "let_go"))
            c(f"{name}, {mode}: the block has fallen, and a new thing is in hand", height(before) < height("start") - 0.1 and Held(run[held]).is_there, (height("start"), height(before), Held(run[held])))
            c(f"{name}, {mode}: Esc lets go of it, and the world goes on as it was", not Held(run[let_go]).is_there and run[held]["physics"] == run[let_go]["physics"] == mode and abs(height(let_go) - height(before)) < 0.002, (run[let_go]["physics"], height(before), height(let_go)))
            c(f"{name}, {mode}: nothing was added", run[let_go]["parts"] == run["start"]["parts"] and undos(run, let_go) == undos(run, "start"), run[let_go]["parts"])
    c("put down it resets physics, and stands where it was shown", run["last_held"]["physics"] == "playing" and run["put_down"]["physics"] == "off" and at(run, "put_down", "box-1") == Held(run["last_held"]).place, (run["put_down"]["physics"], Held(run["last_held"])))
    c("... and what had fallen is back", height("put_down") == height("start"), (height("start"), height("put_down")))


def the_arrows(c, root, port):
    """Each slides the picked thing along its own line, and stops at what is in the way."""
    folder, opened = begin(root, "arrows", [block("a", 20, -10), block("wall", 32, -10, size=(2, 10, 8)), block("lid", 45, 15, size=(4, 4, 4))])
    pulls = {"+x": (60, 25), "-x": (-60, -25), "+y": (40, -40), "-y": (-40, 40), "+z": (0, -50)}
    axis = lambda name: "xyz".index(name[1])
    run = M.simulate(folder, port, [
        *opened, "click-on a", "wait 0.1", "state picked", "shot picked",
        *(step for name, (right, down) in pulls.items() for step in (f"draghandle {name} {right} {down}", "wait 0.6", f"state {name}_held", *(["shot held"] if name == "+z" else []), DROPPED, f"state {name}", "key cmd-z", "wait 0.1", f"state {name}_undone")),
        "draghandle +x 300 120", DROPPED, "state stopped", "click-on Select", "wait 0.1", "state select", "click-on Move", "click-on Play physics", "wait 0.2", "state playing", "click-on Reset", "wait 0.1",
        "click-on table", "wait 0.1", "state table", "shot table", "quit"], M.STUDIO)
    c.ran_clean(run)
    c("there are five: both ways along x and y, and up", set(M.handles(run["picked"])) == set(pulls), run["picked"]["handles"])
    lengths = {}
    for name in pulls:
        before, after = at(run, "picked", "a"), at(run, name, "a")
        change = [b - a for a, b in zip(before, after)]
        lengths[name] = change[axis(name)]
        c(f"{name} moves it along its line only, to the last digit", all(moved == 0 for k, moved in enumerate(change) if k != axis(name)), change)
        c(f"{name}: ... that way", change[axis(name)] * (1 if name[0] == "+" else -1) > 1, change)
        c(f"{name}: one undo", at(run, f"{name}_undone", "a") == before, at(run, f"{name}_undone", "a"))
    c("it stops at what is in the way", is_at(run, "stopped", "a", (29, -10, TOP), 0.02), at(run, "stopped", "a"))
    c("Select has none, and neither has anything while physics is on", not M.handles(run["select"]) and not M.handles(run["playing"]), (run["select"]["handles"], run["playing"]["handles"]))
    c("a big table has some that are in sight", len(M.handles(run["table"])) >= 3 and all(0 < x < M.number(run["table"], "view_width") and y > 0 for x, y in M.handles(run["table"]).values()), run["table"]["handles"])


class Sides:
    """The sides of the picked thing in the room, worked out here from its place, its turns and the frame around it. Lengths are in centimetres."""

    def __init__(self, state: dict):
        part, frame = M.things(state)[state["picked"]], M.numbers(state, "picked_frame")
        self.axes, self.middle, self.low, self.high = M.turned_axes(part.turns), part.middle, frame[:3], frame[3:]

    def out(self, name: str) -> list:
        return [v * (1 if name[0] == "+" else -1) for v in self.axes["xyz".index(name[1])]]

    def middle_of(self, name: str) -> list:
        spot = [(a + b) / 2 for a, b in zip(self.low, self.high)]
        axis = "xyz".index(name[1])
        spot[axis] = (self.high if name[0] == "+" else self.low)[axis]
        place = self.middle
        for along, how_far in zip(self.axes, spot):
            place = M.plus(place, along, how_far)
        return place

    def names(self) -> list:
        return [end + axis for axis in "xyz" for end in "+-"]

    def facing_down(self) -> str:
        return min(self.names(), key=lambda name: self.out(name)[2])


def points_beside(state: dict, sides: Sides, name: str) -> tuple:
    """How far the tip of an arrow is on screen from the line that goes out of the middle of its side at a right angle, and whether it is on the way out."""
    eye, tip = M.Eye(state), M.handles(state)[name]
    foot, on = eye.on_screen(sides.middle_of(name)), eye.on_screen(M.plus(sides.middle_of(name), sides.out(name)))
    way, to_tip = [b - a for a, b in zip(foot, on)], [b - a for a, b in zip(foot, tip)]
    long = math.hypot(*way)
    return abs(way[0] * to_tip[1] - way[1] * to_tip[0]) / long, (way[0] * to_tip[0] + way[1] * to_tip[1]) / long


def the_arrows_of_turned_things(c, root, port):
    """At a right angle on the sides of the thing itself, each on the middle of its side, and what one pulls goes along that line only."""
    pulled = 45
    things = {"turned": (20, -12, TOP, (0, 0, 30)), "tilted": (42, -8, TOP + 12, (25, 35, 20)), "on_its_side": (36, 18, TOP, (90, 0, 40))}
    parts = [Y.part(name, "box", (0.06, 0.04, 0.03), (x / 100, y / 100, up / 100), turn, anchored=name == "tilted") for name, (x, y, up, turn) in things.items()]
    wall = Y.part("wall", "box", (0.02, 0.08, 0.06), (0.20 + 0.12 * math.cos(math.radians(30)), -0.12 + 0.12 * math.sin(math.radians(30)), TOP / 100), (0, 0, 30), anchored=True)
    arm = Y.ARM.replace('turn_z="0"', 'turn_z="-35"')
    folder, opened = begin(root, "arrows-turned", [*parts, wall], usual=(arm, TABLE))
    looks = M.simulate(folder, port, [*opened, *(step for name in (*things, "SO-101") for step in (f"click-on {name}", "wait 0.1", f"state {name}", f"shot {name}")), "quit"], M.STUDIO)
    c.ran_clean(looks)
    for name in (*things, "SO-101"):
        state, sides = looks[name], Sides(looks[name])
        arrows = M.handles(state)
        c(f"{name}: there are five, on all sides but the one that faces down", set(arrows) == set(sides.names()) - {sides.facing_down()}, (sorted(arrows), sides.facing_down()))
        beside = {arrow: points_beside(state, sides, arrow) for arrow in arrows}
        c(f"{name}: each is at a right angle to its side, on the middle of it", all(off < 0.5 and out > 5 for off, out in beside.values()), {arrow: (round(off, 1), round(out, 1)) for arrow, (off, out) in beside.items()})
    for name in things:
        sides, arrows, eye = Sides(looks[name]), M.handles(looks[name]), M.Eye(looks[name])
        ways = {}
        for arrow, tip in arrows.items():
            foot = eye.on_screen(sides.middle_of(arrow))
            long = math.dist(foot, tip)
            ways[arrow] = [(b - a) / long * pulled for a, b in zip(foot, tip)]
        run = M.simulate(folder, port, [*opened, f"click-on {name}", "wait 0.1", *(step for arrow, (right, down) in ways.items() for step in (
            f"draghandle {arrow} {right:.1f} {down:.1f}", DROPPED, f"state {arrow}", "key cmd-z", "wait 0.1", f"state {arrow}_undone")), "quit"], M.STUDIO)
        c.ran_clean(run)
        for arrow in ways:
            change = M.plus(at(run, arrow, name), at(looks, name, name), -1)
            far = M.along(change, sides.out(arrow))
            beside = math.dist(change, [far * v for v in sides.out(arrow)])
            c(f"{name} {arrow}: it goes along that line only", beside < 1e-6, (beside, change))
            c(f"{name} {arrow}: ... outwards", far > 0.5 or (sides.out(arrow)[2] < 0 and far > -1e-9), far)
            c(f"{name} {arrow}: ... and is not turned by it", M.things(run[arrow])[name].turns == M.things(looks[name])[name].turns, M.things(run[arrow])[name].turns)
            c(f"{name} {arrow}: one undo", at(run, f"{arrow}_undone", name) == at(looks, name, name), at(run, f"{arrow}_undone", name))
    sides, eye = Sides(looks["turned"]), M.Eye(looks["turned"])
    foot, on = eye.on_screen(sides.middle_of("+x")), eye.on_screen(M.plus(sides.middle_of("+x"), sides.out("+x"), 25))
    run = M.simulate(folder, port, [*opened, "click-on turned", "wait 0.1", f"draghandle +x {on[0] - foot[0]:.1f} {on[1] - foot[1]:.1f}", DROPPED, "state stopped", "quit"], M.STUDIO)
    c.ran_clean(run)
    change = M.plus(at(run, "stopped", "turned"), at(looks, "turned", "turned"), -1)
    c.near("pulled into the wall it stops there, with no gap", M.along(change, sides.out("+x")), 8, 0.02)
    c("... and has not slid along it", abs(M.along(change, sides.out("+y"))) < 1e-6 and run["stopped"]["inside_each_other"] == "", change)


def green_pixels(path: pathlib.Path) -> int:
    """Beside the menu, whose tiles have some green too."""
    _, _, rows = M.png_pixels(path)
    return sum(row[i + 1] > 1.2 * max(row[i], row[i + 2]) for row in rows for i in range(0, len(row) * 6 // 10 // 3 * 3, 3))


def in_the_other_look(c, root, port):
    """The copy that shows where it would stand is there in the traced look too."""
    folder, opened = begin(root, "traced", [])
    for style in ("studio", "traced"):
        run = M.simulate(folder, port, [*opened, "click-on Toolbox", "click-on Cup", "wait 0.5", "shot without", *shown(25, -10, TOP, "with"), "wait 0.5", "shot with", "quit"], ["--style", style], timeout=180)
        c.ran_clean(run)
        c(f"{style}: it fits", Held(run["with"]).looks == "fits", Held(run["with"]))
        c(f"{style}: much of the picture turned green", green_pixels(folder / "with.png") > green_pixels(folder / "without.png") + 300, (green_pixels(folder / "with.png"), green_pixels(folder / "without.png")))


SCENARIOS = [a_dragged_thing_climbs, what_a_dragged_thing_does_not_climb, over_the_edge_of_the_table, a_new_thing_follows_the_mouse, it_can_be_turned_and_let_go, taken_in_hand_while_physics_is_on, the_arrows, the_arrows_of_turned_things, in_the_other_look]


if __name__ == "__main__":
    sys.exit(M.run_in_turns([M.named_in_the_command(SCENARIOS)], "placing"))
