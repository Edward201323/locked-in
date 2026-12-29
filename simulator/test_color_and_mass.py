#!/usr/bin/env python3
"""The color of each SO-101 and the mass of each thing, set in Properties of the real program. Needs no arm; about a minute.

    python simulator/test_color_and_mass.py          # everything
    python simulator/test_color_and_mass.py mass     # only the scenarios whose name contains this
    python simulator/test_color_and_mass.py -v       # list every check

Works like test_play.py. What a thing weighs in physics is read from how hard it presses on what it stands on.
"""
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_menu as M  # noqa: E402
import test_openables as O  # noqa: E402
import test_play as Y  # noqa: E402
import test_play_loose as L  # noqa: E402
import test_touches as T  # noqa: E402

RED, BLUE = [0.01, 0.75, 0.85], [0.58, 0.65, 0.80]
ONE, OTHER = "SO-101", "SO-101-2"
MASS = "Mass in grams"
BARE_TABLE = O.WIDE_TABLE.replace('painted="true"', 'painted="false"')
TWO_ARMS = (L.robot(anchored=True), L.robot(OTHER, 0.50, 0.0, turn=(0, 0, 180.0), joints=L.FOLDED, anchored=True), BARE_TABLE)
REACHES = "pose 0 0 0 70 0 0.35"
LOOKS = {"home": ["key 1", M.THERE], "wrist": ["key 5", "wait 0.6"]}


def colors(state: dict) -> dict:
    return {name: None if part.is_plain else part.color for name, part in M.things(state).items() if part.shape == "so101"}


def counted(state: dict, picture: pathlib.Path) -> dict:
    """How many points of the 3D view are red, blue and as dark as a motor. The axes in its corner are left out."""
    wide, _, rows = M.png_pixels(picture)
    window, view = M.numbers(state, "window"), int(M.number(state, "view_width"))
    each = wide / window[0]
    seen = [rows[int(y * each)][3 * int(x * each):3 * int(x * each) + 3] for y in range(60, int(window[1]) - 60) for x in range(view) if x > 110 or y < window[1] - 120]
    return {"red": sum(r > 60 and r > 2.2 * max(g, b) for r, g, b in seen), "blue": sum(b > 60 and b > 1.6 * r and b > 1.15 * g for r, g, b in seen), "dark": sum(max(p) < 50 for p in seen)}


def arms_keep_their_colors(c, root, port):
    """Two arms get a color each. They keep it when the world is saved and opened, copied and undone, and an arm that got none looks as before."""
    folder = M.make_folder(root, "arms", {})
    Y.write_scene(folder, "two", [], usual=TWO_ARMS)
    run = M.simulate(folder, port, [
        *Y.open_scene("two"), "state opened_old", f"click-on {ONE}", "click-on Red", "wait 0.1", "state red", f"click-on {OTHER}", "click-on Blue", "wait 0.1", "state both", "shot menu", "wait 0.2",
        "click-on Undo", "wait 0.1", "state undone", "click-on Blue", "click-on Copy", "wait 0.1", "state copied", "click-on Plain", "wait 0.1", "state copy_plain", "click-on Undo", "click-on Undo",
        "click-on More colors", "slide Hue 0.4", "wait 0.1", "state own_hue", "click-on Undo", "wait 0.1", "state before_saving", *O.MENU_TOP, *M.save_as("colored"), "state saved", *M.NEW, "wait 0.1", "state new", *M.open_world("colored"), "state opened",
        f"click-on {ONE}", "wait 0.1", "click-on Copy", "wait 0.1", "state copied_first", "click-on Undo", *M.save_as("again"), "quit"], M.STUDIO)
    c.ran_clean(run)
    is_painted = lambda name, one, other: colors(run[name])[ONE] == one and colors(run[name])[OTHER] == other
    c("in a world from before arms had a color they have none", is_painted("opened_old", None, None), colors(run["opened_old"]))
    c("a color goes to the arm that is picked", is_painted("red", RED, None), colors(run["red"]))
    c("... and the other gets its own", is_painted("both", RED, BLUE), colors(run["both"]))
    c("each is one step to undo", [M.number(run[name], "undo_steps") - M.number(run["opened_old"], "undo_steps") for name in ("red", "both", "undone")] == [1, 2, 1] and is_painted("undone", RED, None), colors(run["undone"]))
    third = [name for name in colors(run["copied"]) if name not in (ONE, OTHER)]
    c("a copy has the color of its original", len(third) == 1 and colors(run["copied"])[third[0]] == BLUE, colors(run["copied"]))
    c("... and can be plain again by itself", colors(run["copy_plain"])[third[0]] is None and is_painted("copy_plain", RED, BLUE), colors(run["copy_plain"]))
    c("a copy of the one that follows the arm has its color too", any(color == RED for name, color in colors(run["copied_first"]).items() if name != ONE), colors(run["copied_first"]))
    c("one can mix a color of one's own", abs(colors(run["own_hue"])[OTHER][0] - 0.4) < 0.02 and is_painted("before_saving", RED, BLUE), colors(run["own_hue"]))
    c("a new world has its arm plain", list(colors(run["new"]).values()) == [None], colors(run["new"]))
    c("saved and opened again both have their color", is_painted("opened", RED, BLUE) and run["opened"]["scene_unsaved"] == "0", colors(run["opened"]))
    c("... and nothing else has changed", run["opened"]["parts"] == run["both"]["parts"], run["opened"]["parts"])
    files = [(folder / "scenes" / name / "scene.xml").read_text() for name in ("colored", "again")]
    c("... and are saved alike again", [text[text.index("<part"):] for text in files][0] == files[1][files[1].index("<part"):], files[1])
    M.is_tidy(c, "Properties of an arm", run["both"])

    size = ["--size", 900, 560]
    for style in ("studio", "traced"):
        finished = ["wait 0.3", "wait-for traced done 60"] if style == "traced" else ["wait 0.4"]
        steps = lambda world: [*Y.open_scene(world), REACHES, *(step for look, go in LOOKS.items() for step in (*go, *finished, f"state {world}-{look}", f"shot {style}-{world}-{look}", "wait 0.2"))]
        seen = M.simulate(folder, port, [*steps("two"), *steps("colored"), "quit"], ["--style", style, *size])
        c.ran_clean(seen)
        for look in LOOKS:
            plain, painted = (counted(seen[f"{world}-{look}"], folder / f"{style}-{world}-{look}.png") for world in ("two", "colored"))
            what = f"{style}, {look}"
            c(f"{what}: without a color neither red nor blue is seen", max(plain["red"], plain["blue"]) < 60, plain)
            c(f"{what}: both arms are seen in their colors", min(painted["red"], painted["blue"]) > 500, painted)
            c(f"{what}: the motors stay dark", plain["dark"] > 1000 and 0.75 < painted["dark"] / plain["dark"] < 1.6, (plain, painted))


def up_from_below(state: dict, name: str) -> float:
    """With how many newtons all that a thing stands on holds it up."""
    return sum(touch.push[2] * (1 if touch.parts[1] == name else -1) for touch in T.of(state, name))


def weighs_what_is_typed(c, folder: pathlib.Path, port: int, world: str, things: dict) -> None:
    Y.write_scene(folder, world, list(things.values()), usual=(L.robot(anchored=True), BARE_TABLE))
    if "file" in things: Y.write_stl(folder / "scenes" / world / "l.stl", Y.L_BOXES)
    names, first = list(things), next(iter(things))
    pressing = lambda name: ["click-on Play physics", "wait 2", "click-on Pause physics", "wait 0.1", f"state {name}", "click-on Reset", "wait 0.1"]
    run = M.simulate(folder, port, [
        *Y.open_scene(world), *T.SHOW, "state start", *(step for name in names for step in (*O.MENU_TOP, f"click-on {name}", *M.typed(MASS, "100"))), "wait 0.1", "state typed", *pressing("pressing"),
        *O.MENU_TOP, *M.save_as("heavier"), "wait 0.1", *M.NEW, *M.open_world("heavier"), "state opened", *O.MENU_TOP, f"click-on {first}", "click-on Copy", "wait 0.1", "state copied", *pressing("copy_presses"), "key cmd-z", "wait 0.1", "state copy_undone", "quit"], M.STUDIO)
    c.ran_clean(run)
    before, typed = M.materials(run["start"]), M.materials(run["typed"])
    for name in names:
        c(f"{name}: it weighs something else at first", abs(before[name].mass - 0.1) > 0.005, before[name].mass)
        c.near(f"{name}: its mass is what was typed", typed[name].mass, 0.1, 1e-9)
        c.near(f"{name}: ... and it presses with that weight", up_from_below(run["pressing"], name), 0.1 * Y.EARTH, 0.01)
    c("each is one step to undo", M.number(run["typed"], "undo_steps") - M.number(run["start"], "undo_steps") == len(names), run["typed"]["undo_steps"])
    c("only the masses have changed", run["typed"]["parts"] == run["start"]["parts"] and run["typed"]["openings"] == run["start"]["openings"], run["typed"]["parts"])
    c("saved and opened again they weigh the same", run["opened"]["materials"] == run["typed"]["materials"], run["opened"]["materials"])
    copy = next(name for name in M.materials(run["copied"]) if name not in M.materials(run["opened"]))
    c.near(f"a copy of {first} weighs as much", M.materials(run["copied"])[copy].mass, 0.1, 1e-9)
    c.near("... and presses as hard", up_from_below(run["copy_presses"], copy), 0.1 * Y.EARTH, 0.01)
    c("... and undo takes it back", copy not in M.materials(run["copy_undone"]), run["copy_undone"]["materials"])


def mass_of_each_shape(c, root, port):
    """Each shape is set to 100 g, and then presses with the weight of 100 g. Saved, opened and copied it still does."""
    side, top = (0.05,) * 3, Y.TABLE_TOP
    weighs_what_is_typed(c, M.make_folder(root, "shapes", {}), port, "shapes", {
        "block": Y.part("block", "box", side, (0.35, -0.30, top)), "ball": Y.part("ball", "ball", side, (0.45, -0.30, top)), "cylinder": Y.part("cylinder", "cylinder", side, (0.55, -0.30, top)),
        "cup": Y.part("cup", "cup", (0.07,) * 3, (0.35, -0.15, top)), "bin": Y.part("bin", "bin", (0.12, 0.09, 0.05), (0.50, -0.15, top))})


def mass_of_what_opens(c, root, port):
    """The same for the things that open and for one from an STL file."""
    weighs_what_is_typed(c, M.make_folder(root, "openables", {}), port, "openables", {
        O.LID: O.opens(O.LID, (0.12, 0.12, 0.08), (0.40, 0.05)), O.DOOR: O.opens(O.DOOR, (0.12, 0.12, 0.10), (0.62, 0.05)), O.DRAWER: O.opens(O.DRAWER, (0.12, 0.12, 0.10), (0.40, 0.30)),
        "file": Y.part("file", "stl", Y.L_SIZE, (0.62, 0.30, Y.TABLE_TOP), file="l.stl")})


def mass_that_cannot_be(c, root, port):
    """A mass that the size does not allow is not taken, and the row says which ones are. Esc, undo, a new size and the slider."""
    folder = M.make_folder(root, "refused", {})
    Y.write_scene(folder, "one", [Y.part("block", "box", (0.04,) * 3, (0.30, -0.10, Y.TABLE_TOP)), Y.part("round", "ball", (0.0333,) * 3, (0.40, -0.10, Y.TABLE_TOP)), Y.part("speck", "ball", (0.001,) * 3, (0.50, -0.10, Y.TABLE_TOP))],
                  usual=(L.robot(anchored=True), BARE_TABLE))
    run = M.simulate(folder, port, [
        *Y.open_scene("one"), "click-on block", "wheel 1000 600 -400", "wait 0.2", "state start", f"click-on {MASS}", "type ^5000", "wait 0.1", "state typing", "key enter", "wait 0.3", "state too_heavy", "shot too-heavy", "wait 0.2",
        *M.typed(MASS, "0.1"), "wait 0.2", "state too_light", *M.typed(MASS, "100"), "wait 0.2", "state taken", *M.typed("Part width", "8"), "wait 0.2", "state wider", "click-on Undo", "click-on Undo", "wait 0.2", "state undone",
        "slide Mass 1", "wait 0.1", "state heaviest", "slide Mass 0", "wait 0.1", "state lightest", "click-on Undo", "wait 0.1", "state slid_back",
        *O.MENU_TOP, "click-on round", "wheel 1000 600 -400", "wait 0.2", f"click-on {MASS}", "type ^50", "wait 0.1", "state round_typed", "key esc", "wait 0.1", "state round_left", *M.typed(MASS, "0"), "wait 0.1", "state weightless",
        *O.MENU_TOP, "click-on speck", "wheel 1000 600 -400", "wait 0.2", "state speck", f"click-on {MASS}", "wait 0.1", "state speck_after", *O.MENU_TOP, "click-on table", *M.typed(MASS, "25000"), "wait 0.1", "state table",
        *O.MENU_TOP, f"click-on {ONE}", "wait 0.1", "state arm", "quit"], M.STUDIO)
    c.ran_clean(run)
    now = lambda state, name="block": M.materials(run[state])[name]
    limits = "At this size it can weigh 0.64 to 768 g."
    steps = lambda state: M.number(run[state], "undo_steps")
    c("nothing is said until it is needed", not L.is_noted(run["start"], "At this size"), M.texts(run["start"]))
    c("while a mass that cannot be is typed the row says what can be", L.is_noted(run["typing"], limits), M.texts(run["typing"]))
    c("... and it still weighs what it did", now("typing").density == 620, now("typing"))
    for state in ("too_heavy", "too_light"):
        c(f"{state}: the row goes on saying so", L.is_noted(run[state], limits), M.texts(run[state]))
        c(f"{state}: the mass stays, and the material too", (now(state).density, now(state).material) == (620, "Plastic") and M.says(run[state], "39.68 g"), now(state))
        c(f"{state}: ... with nothing to undo", steps(state) == steps("start"), steps(state))
    c("one that can be is taken, and the row is quiet again", abs(now("taken").mass - 0.1) < 1e-9 and not L.is_noted(run["taken"], "At this size") and M.says(run["taken"], "100 g"), now("taken"))
    c.near("twice the size weighs twice as much", now("wider").mass, 0.2, 1e-9)
    c("undo brings back the size and then the mass", (now("undone").density, now("undone").material) == (620, "Plastic") and run["undone"]["parts"] == run["start"]["parts"], now("undone"))
    c.near("the slider goes to the heaviest", now("heaviest").mass, 0.768, 0.768 * 0.011)
    c.near("... and the lightest", now("lightest").mass, 0.00064, 0.00001)
    c("Esc brings back the mass to the last digit", abs(now("round_typed", "round").mass - 0.05) < 1e-9 and now("round_left", "round").density == 620, now("round_left", "round"))
    c("nothing can weigh nothing", now("weightless", "round").density == 620 and L.is_noted(run["weightless"], "At this size it can weigh"), now("weightless", "round"))
    c("a thing too small for a mass in grams says so", L.is_noted(run["speck"], "It is too small to be given a mass in grams.") and now("speck_after", "speck") .density == 620, M.texts(run["speck"]))
    c.near("the table's can be set too", now("table", "table").mass, 25, 1e-9)
    c("the arm keeps its own weights", MASS not in M.controls(run["arm"]), run["arm"]["controls"])
    for state in ("start", "too_heavy", "speck", "table"): M.is_tidy(c, state, run[state])


def changed_while_it_plays(c, root, port):
    """While physics is on both can be changed, which resets it first. Those of the arm and its table cannot while the real arm, here a pretend one, is at work."""
    folder = M.make_folder(root, "locked", {"wave": M.wave(20)})
    Y.write_scene(folder, "one", [Y.part("block", "box", (0.04,) * 3, (0.30, -0.10, Y.TABLE_TOP))], usual=(L.robot(anchored=True), BARE_TABLE))
    M.give_recordings_to(folder, "one")
    first = M.simulate(folder, port, [*Y.open_scene("one"), "click-on block", "wheel 1000 600 -400", "wait 0.2", "state scrolled", "quit"], M.STUDIO)
    c.ran_clean(first)
    label = next(text for text in M.texts(first["scrolled"]) if text.words.startswith("Mass"))
    row = (label.top + label.bottom) / 2
    pull = f"drag {label.left + 130:.0f} {row:.0f} {label.left + 210:.0f} {row:.0f}"
    run = M.simulate(folder, port, [
        *Y.open_scene("one"), "state start", f"click-on {ONE}", "click-on Play physics", "wait 0.1", "state playing", "click-on Red", "wait 0.1", "state painted",
        "click-on block", "click-on Play physics", "wait 0.1", "state playing_again", f"click-on {MASS}", "type ^55", "key enter", "wait 0.1", "state weighed", "click-on Undo", "click-on Undo", "wait 0.1", "state undone",
        "click-on block", "wheel 1000 600 -400", "wait 0.2", pull, "wait 1.6", "state pulled", "click-on Undo", "wait 0.1", "state again", *O.MENU_TOP,
        *M.plays_on_arm(), "wait 2.5", "state at_work", "click-on Red", "wait 0.1", "click-on table", f"click-on {MASS}", "type ^25000", "key enter", "wait 0.1", "state at_work_tried",
        "click-on Stop: back to rest", "wait-for motors_on 0 30", *O.MENU_TOP, f"click-on {ONE}", "click-on Red", "wait 0.1", "state free", "quit"], M.STUDIO, timeout=150)
    c.ran_clean(run)
    same = lambda a, b: run[a]["materials"] == run[b]["materials"] and colors(run[a]) == colors(run[b]) and run[a]["undo_steps"] == run[b]["undo_steps"]
    c("while physics is on the arm can be painted, which resets it", run["playing"]["physics"] == "playing" and run["painted"]["physics"] == "off" and colors(run["painted"])[ONE] == RED, (run["painted"]["physics"], colors(run["painted"])))
    c("... and a mass be typed in", run["playing_again"]["physics"] == "playing" and run["weighed"]["physics"] == "off" and abs(M.materials(run["weighed"])["block"].mass - 0.055) < 1e-9, (run["weighed"]["physics"], M.materials(run["weighed"])["block"]))
    c("... each in one step to undo", same("undone", "start"), (run["undone"]["materials"], colors(run["undone"])))
    c("the slider moves the mass", M.materials(run["pulled"])["block"].mass > 0.045, M.materials(run["pulled"])["block"])
    c("the pretend arm is at work", run["at_work_tried"]["motors_on"] == "1", run["at_work_tried"]["motors_on"])
    c("while it is, neither its color nor its table's mass changes", same("at_work_tried", "at_work"), (run["at_work_tried"]["materials"], colors(run["at_work_tried"])))
    c("afterwards it can be painted", colors(run["free"])[ONE] == RED, colors(run["free"]))


SCENARIOS = [arms_keep_their_colors, mass_of_each_shape, mass_of_what_opens, mass_that_cannot_be, changed_while_it_plays]


if __name__ == "__main__":
    sys.exit(M.run_in_turns([M.named_in_the_command(SCENARIOS)], "color-and-mass"))
