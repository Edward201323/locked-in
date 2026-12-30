#!/usr/bin/env python3
"""The color of each SO-101 and the mass of each thing, set in Properties of the real program. Needs no arm; about a minute.

    python simulator/test_color_and_mass.py          # everything
    python simulator/test_color_and_mass.py mass     # only the scenarios whose name contains this
    python simulator/test_color_and_mass.py -v       # list every check

Works like test_play.py. What a thing weighs in physics is read from how hard it presses on what it stands on.
"""

import pathlib
import sys

import menu_steps
from menu_state import controls, is_tidy, materials, number, numbers, says, texts, things
from menu_steps import NEW, THERE, open_world, plays_on_arm, save_as
from pictures import png_pixels
from scene_files import EARTH, TABLE_TOP, open_scene, part, write_scene
from simulator_run import STUDIO, give_recordings_to, make_folder, named_in_the_command, run_in_turns, simulate, wave
from test_openables import DOOR, DRAWER, LID, MENU_TOP, WIDE_TABLE, opens
from test_play import L_BOXES, L_SIZE, write_stl
from test_play_loose import FOLDED, is_noted, robot
from test_touches import SHOW, of

RED, BLUE = [0.01, 0.75, 0.85], [0.58, 0.65, 0.80]
ONE, OTHER = "SO-101", "SO-101-2"
MASS = "Mass in grams"
BARE_TABLE = WIDE_TABLE.replace('painted="true"', 'painted="false"')
TWO_ARMS = (robot(anchored=True), robot(OTHER, 0.50, 0.0, turn=(0, 0, 180.0), joints=FOLDED, anchored=True), BARE_TABLE)
REACHES = "pose 0 0 0 70 0 0.35"
LOOKS = {"home": ["key 1", THERE], "wrist": ["key 5", "wait 0.6"]}


def colors(state: dict) -> dict:
    return {name: None if part.is_plain else part.color for name, part in things(state).items() if part.shape == "so101"}


def counted(state: dict, picture: pathlib.Path) -> dict:
    """How many points of the 3D view are red, blue and as dark as a motor. The axes in its corner are left out."""
    wide, _, rows = png_pixels(picture)
    window, view = numbers(state, "window"), int(number(state, "view_width"))
    each = wide / window[0]
    seen = [rows[int(y * each)][3 * int(x * each):3 * int(x * each) + 3] for y in range(60, int(window[1]) - 60) for x in range(view) if x > 110 or y < window[1] - 120]
    return {"red": sum(r > 60 and r > 2.2 * max(g, b) for r, g, b in seen), "blue": sum(b > 60 and b > 1.6 * r and b > 1.15 * g for r, g, b in seen), "dark": sum(max(p) < 50 for p in seen)}


def arms_keep_their_colors(check, root, port):
    """Two arms get a color each. They keep it when the world is saved and opened, copied and undone, and an arm that got none looks as before."""
    folder = make_folder(root, "arms", {})
    write_scene(folder, "two", [], usual=TWO_ARMS)
    run = simulate(folder, port, [
        *open_scene("two"), "state opened_old", f"click-on {ONE}", "click-on Red", "wait 0.1", "state red", f"click-on {OTHER}", "click-on Blue", "wait 0.1", "state both", "shot menu", "wait 0.2",
        "click-on Undo", "wait 0.1", "state undone", "click-on Blue", "click-on Copy", "wait 0.1", "state copied", "click-on Plain", "wait 0.1", "state copy_plain", "click-on Undo", "click-on Undo",
        "click-on More colors", "slide Hue 0.4", "wait 0.1", "state own_hue", "click-on Undo", "wait 0.1", "state before_saving", *MENU_TOP, *save_as("colored"), "state saved", *NEW, "wait 0.1", "state new", *open_world("colored"), "state opened",
        f"click-on {ONE}", "wait 0.1", "click-on Copy", "wait 0.1", "state copied_first", "click-on Undo", *save_as("again"), "quit"], STUDIO)
    check.ran_clean(run)
    is_painted = lambda name, one, other: colors(run[name])[ONE] == one and colors(run[name])[OTHER] == other
    check("in a world from before arms had a color they have none", is_painted("opened_old", None, None), colors(run["opened_old"]))
    check("a color goes to the arm that is picked", is_painted("red", RED, None), colors(run["red"]))
    check("... and the other gets its own", is_painted("both", RED, BLUE), colors(run["both"]))
    check("each is one step to undo", [number(run[name], "undo_steps") - number(run["opened_old"], "undo_steps") for name in ("red", "both", "undone")] == [1, 2, 1] and is_painted("undone", RED, None), colors(run["undone"]))
    third = [name for name in colors(run["copied"]) if name not in (ONE, OTHER)]
    check("a copy has the color of its original", len(third) == 1 and colors(run["copied"])[third[0]] == BLUE, colors(run["copied"]))
    check("... and can be plain again by itself", colors(run["copy_plain"])[third[0]] is None and is_painted("copy_plain", RED, BLUE), colors(run["copy_plain"]))
    check("a copy of the one that follows the arm has its color too", any(color == RED for name, color in colors(run["copied_first"]).items() if name != ONE), colors(run["copied_first"]))
    check("one can mix a color of one's own", abs(colors(run["own_hue"])[OTHER][0] - 0.4) < 0.02 and is_painted("before_saving", RED, BLUE), colors(run["own_hue"]))
    check("a new world has its arm plain", list(colors(run["new"]).values()) == [None], colors(run["new"]))
    check("saved and opened again both have their color", is_painted("opened", RED, BLUE) and run["opened"]["scene_unsaved"] == "0", colors(run["opened"]))
    check("... and nothing else has changed", run["opened"]["parts"] == run["both"]["parts"], run["opened"]["parts"])
    files = [(folder / "scenes" / name / "scene.xml").read_text() for name in ("colored", "again")]
    check("... and are saved alike again", [text[text.index("<part"):] for text in files][0] == files[1][files[1].index("<part"):], files[1])
    is_tidy(check, "Properties of an arm", run["both"])

    size = ["--size", 900, 560]
    for style in ("studio", "traced"):
        finished = ["wait 0.3", "wait-for traced done 60"] if style == "traced" else ["wait 0.4"]
        steps = lambda world: [*open_scene(world), REACHES, *(step for look, go in LOOKS.items() for step in (*go, *finished, f"state {world}-{look}", f"shot {style}-{world}-{look}", "wait 0.2"))]
        seen = simulate(folder, port, [*steps("two"), *steps("colored"), "quit"], ["--style", style, *size])
        check.ran_clean(seen)
        for look in LOOKS:
            plain, painted = (counted(seen[f"{world}-{look}"], folder / f"{style}-{world}-{look}.png") for world in ("two", "colored"))
            what = f"{style}, {look}"
            check(f"{what}: without a color neither red nor blue is seen", max(plain["red"], plain["blue"]) < 60, plain)
            check(f"{what}: both arms are seen in their colors", min(painted["red"], painted["blue"]) > 500, painted)
            check(f"{what}: the motors stay dark", plain["dark"] > 950 and 0.75 < painted["dark"] / plain["dark"] < 1.6, (plain, painted))


def up_from_below(state: dict, name: str) -> float:
    """With how many newtons all that a thing stands on holds it up."""
    return sum(touch.push[2] * (1 if touch.parts[1] == name else -1) for touch in of(state, name))


def weighs_what_is_typed(check, folder: pathlib.Path, port: int, world: str, things: dict) -> None:
    write_scene(folder, world, list(things.values()), usual=(robot(anchored=True), BARE_TABLE))
    if "file" in things: write_stl(folder / "scenes" / world / "l.stl", L_BOXES)
    names, first = list(things), next(iter(things))
    pressing = lambda name: ["click-on Play physics", "wait 2", "click-on Pause physics", "wait 0.1", f"state {name}", "click-on Reset", "wait 0.1"]
    run = simulate(folder, port, [
        *open_scene(world), *SHOW, "state start", *(step for name in names for step in (*MENU_TOP, f"click-on {name}", *menu_steps.typed(MASS, "100"))), "wait 0.1", "state typed", *pressing("pressing"),
        *MENU_TOP, *save_as("heavier"), "wait 0.1", *NEW, *open_world("heavier"), "state opened", *MENU_TOP, f"click-on {first}", "click-on Copy", "wait 0.1", "state copied", *pressing("copy_presses"), "key cmd-z", "wait 0.1", "state copy_undone", "quit"], STUDIO)
    check.ran_clean(run)
    before, typed = materials(run["start"]), materials(run["typed"])
    for name in names:
        check(f"{name}: it weighs something else at first", abs(before[name].mass - 0.1) > 0.005, before[name].mass)
        check.near(f"{name}: its mass is what was typed", typed[name].mass, 0.1, 1e-9)
        check.near(f"{name}: ... and it presses with that weight", up_from_below(run["pressing"], name), 0.1 * EARTH, 0.01)
    check("each is one step to undo", number(run["typed"], "undo_steps") - number(run["start"], "undo_steps") == len(names), run["typed"]["undo_steps"])
    check("only the masses have changed", run["typed"]["parts"] == run["start"]["parts"] and run["typed"]["openings"] == run["start"]["openings"], run["typed"]["parts"])
    check("saved and opened again they weigh the same", run["opened"]["materials"] == run["typed"]["materials"], run["opened"]["materials"])
    copy = next(name for name in materials(run["copied"]) if name not in materials(run["opened"]))
    check.near(f"a copy of {first} weighs as much", materials(run["copied"])[copy].mass, 0.1, 1e-9)
    check.near("... and presses as hard", up_from_below(run["copy_presses"], copy), 0.1 * EARTH, 0.01)
    check("... and undo takes it back", copy not in materials(run["copy_undone"]), run["copy_undone"]["materials"])


def mass_of_each_shape(check, root, port):
    """Each shape is set to 100 g, and then presses with the weight of 100 g. Saved, opened and copied it still does."""
    side, top = (0.05,) * 3, TABLE_TOP
    weighs_what_is_typed(check, make_folder(root, "shapes", {}), port, "shapes", {
        "block": part("block", "box", side, (0.35, -0.30, top)), "ball": part("ball", "ball", side, (0.45, -0.30, top)), "cylinder": part("cylinder", "cylinder", side, (0.55, -0.30, top)),
        "cup": part("cup", "cup", (0.07,) * 3, (0.35, -0.15, top)), "bin": part("bin", "bin", (0.12, 0.09, 0.05), (0.50, -0.15, top))})


def mass_of_what_opens(check, root, port):
    """The same for the things that open and for one from an STL file."""
    weighs_what_is_typed(check, make_folder(root, "openables", {}), port, "openables", {
        LID: opens(LID, (0.12, 0.12, 0.08), (0.40, 0.05)), DOOR: opens(DOOR, (0.12, 0.12, 0.10), (0.62, 0.05)), DRAWER: opens(DRAWER, (0.12, 0.12, 0.10), (0.40, 0.30)),
        "file": part("file", "stl", L_SIZE, (0.62, 0.30, TABLE_TOP), file="l.stl")})


def mass_that_cannot_be(check, root, port):
    """A mass that the size does not allow is not taken, and the row says which ones are. Esc, undo, a new size and the slider."""
    folder = make_folder(root, "refused", {})
    write_scene(folder, "one", [part("block", "box", (0.04,) * 3, (0.30, -0.10, TABLE_TOP)), part("round", "ball", (0.0333,) * 3, (0.40, -0.10, TABLE_TOP)), part("speck", "ball", (0.001,) * 3, (0.50, -0.10, TABLE_TOP))],
                  usual=(robot(anchored=True), BARE_TABLE))
    run = simulate(folder, port, [
        *open_scene("one"), "click-on block", "wheel 1000 600 -400", "wait 0.2", "state start", f"click-on {MASS}", "type ^5000", "wait 0.1", "state typing", "key enter", "wait 0.3", "state too_heavy", "shot too-heavy", "wait 0.2",
        *menu_steps.typed(MASS, "0.1"), "wait 0.2", "state too_light", *menu_steps.typed(MASS, "100"), "wait 0.2", "state taken", *menu_steps.typed("Part width", "8"), "wait 0.2", "state wider", "click-on Undo", "click-on Undo", "wait 0.2", "state undone",
        "slide Mass 1", "wait 0.1", "state heaviest", "slide Mass 0", "wait 0.1", "state lightest", "click-on Undo", "wait 0.1", "state slid_back",
        *MENU_TOP, "click-on round", "wheel 1000 600 -400", "wait 0.2", f"click-on {MASS}", "type ^50", "wait 0.1", "state round_typed", "key esc", "wait 0.1", "state round_left", *menu_steps.typed(MASS, "0"), "wait 0.1", "state weightless",
        *MENU_TOP, "click-on speck", "wheel 1000 600 -400", "wait 0.2", "state speck", f"click-on {MASS}", "wait 0.1", "state speck_after", *MENU_TOP, "click-on table", *menu_steps.typed(MASS, "25000"), "wait 0.1", "state table",
        *MENU_TOP, f"click-on {ONE}", "wait 0.1", "state arm", "quit"], STUDIO)
    check.ran_clean(run)
    now = lambda state, name="block": materials(run[state])[name]
    limits = "At this size it can weigh 0.64 to 768 g."
    steps = lambda state: number(run[state], "undo_steps")
    check("nothing is said until it is needed", not is_noted(run["start"], "At this size"), texts(run["start"]))
    check("while a mass that cannot be is typed the row says what can be", is_noted(run["typing"], limits), texts(run["typing"]))
    check("... and it still weighs what it did", now("typing").density == 620, now("typing"))
    for state in ("too_heavy", "too_light"):
        check(f"{state}: the row goes on saying so", is_noted(run[state], limits), texts(run[state]))
        check(f"{state}: the mass stays, and the material too", (now(state).density, now(state).material) == (620, "Plastic") and says(run[state], "39.68 g"), now(state))
        check(f"{state}: ... with nothing to undo", steps(state) == steps("start"), steps(state))
    check("one that can be is taken, and the row is quiet again", abs(now("taken").mass - 0.1) < 1e-9 and not is_noted(run["taken"], "At this size") and says(run["taken"], "100 g"), now("taken"))
    check.near("twice the size weighs twice as much", now("wider").mass, 0.2, 1e-9)
    check("undo brings back the size and then the mass", (now("undone").density, now("undone").material) == (620, "Plastic") and run["undone"]["parts"] == run["start"]["parts"], now("undone"))
    check.near("the slider goes to the heaviest", now("heaviest").mass, 0.768, 0.768 * 0.011)
    check.near("... and the lightest", now("lightest").mass, 0.00064, 0.00001)
    check("Esc brings back the mass to the last digit", abs(now("round_typed", "round").mass - 0.05) < 1e-9 and now("round_left", "round").density == 620, now("round_left", "round"))
    check("nothing can weigh nothing", now("weightless", "round").density == 620 and is_noted(run["weightless"], "At this size it can weigh"), now("weightless", "round"))
    check("a thing too small for a mass in grams says so", is_noted(run["speck"], "It is too small to be given a mass in grams.") and now("speck_after", "speck") .density == 620, texts(run["speck"]))
    check.near("the table's can be set too", now("table", "table").mass, 25, 1e-9)
    check("the arm keeps its own weights", MASS not in controls(run["arm"]), run["arm"]["controls"])
    for state in ("start", "too_heavy", "speck", "table"): is_tidy(check, state, run[state])


def changed_while_it_plays(check, root, port):
    """While physics is on both can be changed, which resets it first. Those of the arm and its table cannot while the real arm, here a pretend one, is at work."""
    folder = make_folder(root, "locked", {"wave": wave(20)})
    write_scene(folder, "one", [part("block", "box", (0.04,) * 3, (0.30, -0.10, TABLE_TOP))], usual=(robot(anchored=True), BARE_TABLE))
    give_recordings_to(folder, "one")
    first = simulate(folder, port, [*open_scene("one"), "click-on block", "wheel 1000 600 -400", "wait 0.2", "state scrolled", "quit"], STUDIO)
    check.ran_clean(first)
    label = next(text for text in texts(first["scrolled"]) if text.words.startswith("Mass"))
    row = (label.top + label.bottom) / 2
    pull = f"drag {label.left + 130:.0f} {row:.0f} {label.left + 210:.0f} {row:.0f}"
    run = simulate(folder, port, [
        *open_scene("one"), "state start", f"click-on {ONE}", "click-on Play physics", "wait 0.1", "state playing", "click-on Red", "wait 0.1", "state painted",
        "click-on block", "click-on Play physics", "wait 0.1", "state playing_again", f"click-on {MASS}", "type ^55", "key enter", "wait 0.1", "state weighed", "click-on Undo", "click-on Undo", "wait 0.1", "state undone",
        "click-on block", "wheel 1000 600 -400", "wait 0.2", pull, "wait 1.6", "state pulled", "click-on Undo", "wait 0.1", "state again", *MENU_TOP,
        *plays_on_arm(), "wait 2.5", "state at_work", "click-on Red", "wait 0.1", "click-on table", f"click-on {MASS}", "type ^25000", "key enter", "wait 0.1", "state at_work_tried",
        "click-on Stop: back to rest", "wait-for motors_on 0 30", *MENU_TOP, f"click-on {ONE}", "click-on Red", "wait 0.1", "state free", "quit"], STUDIO, timeout=150)
    check.ran_clean(run)
    same = lambda a, b: run[a]["materials"] == run[b]["materials"] and colors(run[a]) == colors(run[b]) and run[a]["undo_steps"] == run[b]["undo_steps"]
    check("while physics is on the arm can be painted, which resets it", run["playing"]["physics"] == "playing" and run["painted"]["physics"] == "off" and colors(run["painted"])[ONE] == RED, (run["painted"]["physics"], colors(run["painted"])))
    check("... and a mass be typed in", run["playing_again"]["physics"] == "playing" and run["weighed"]["physics"] == "off" and abs(materials(run["weighed"])["block"].mass - 0.055) < 1e-9, (run["weighed"]["physics"], materials(run["weighed"])["block"]))
    check("... each in one step to undo", same("undone", "start"), (run["undone"]["materials"], colors(run["undone"])))
    check("the slider moves the mass", materials(run["pulled"])["block"].mass > 0.045, materials(run["pulled"])["block"])
    check("the pretend arm is at work", run["at_work_tried"]["motors_on"] == "1", run["at_work_tried"]["motors_on"])
    check("while it is, neither its color nor its table's mass changes", same("at_work_tried", "at_work"), (run["at_work_tried"]["materials"], colors(run["at_work_tried"])))
    check("afterwards it can be painted", colors(run["free"])[ONE] == RED, colors(run["free"]))


SCENARIOS = [arms_keep_their_colors, mass_of_each_shape, mass_of_what_opens, mass_that_cannot_be, changed_while_it_plays]


if __name__ == "__main__":
    sys.exit(run_in_turns([named_in_the_command(SCENARIOS)], "color-and-mass"))
