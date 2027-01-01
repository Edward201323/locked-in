#!/usr/bin/env python3

import pathlib
import sys

import menu_steps
from menu_state import check_tidy, controls, materials, menu_says, menu_texts, number, numbers, things
from menu_steps import NEW_WORLD, WAIT_FOR_CAMERA, open_world, play_on_real_arm, save_as
from pictures import png_pixels
from scene_files import EARTH_GRAVITY, TABLE_TOP_METRES, open_and_wait, part_xml, write_scene
from simulator_run import (
    STUDIO_STYLE, chosen_scenarios, make_folder, move_recordings_to_world, run_in_turns, simulate, wave_samples,
)
from test_openables import DOOR, DRAWER, LID, SCROLL_MENU_TO_TOP, WIDE_TABLE_XML, opening_xml
from test_play import L_BOXES, L_SIZE, write_stl
from test_play_loose import menu_notes, robot_xml
from test_touches import SHOW_TOUCHES, touches_of

BLACK_PLASTIC_REFLECTS, WHITE_PLASTIC_REFLECTS = 0.05, 0.70
RED, BLUE = [0.01, 0.75, 0.85], [0.58, 0.65, 0.80]
ONE, OTHER = "SO-101", "SO-101-2"
MASS_FIELD = "Mass in grams"
BARE_TABLE = WIDE_TABLE_XML.replace('painted="true"', 'painted="false"')
SECOND_ARM_JOINTS = "0.02762 -1.776303 1.556909 1.408927 1.769299 0 0.103199"
TWO_ARMS = (
    robot_xml(anchored=True),
    robot_xml(OTHER, 0.50, 0.0, turn=(0, 0, 180.0), joints=SECOND_ARM_JOINTS, anchored=True),
    BARE_TABLE,
)
REACH_POSE = "pose 0 3.5 0 73.2 0 0.35"
LOOK_KEYS = {"home": ["key 1", WAIT_FOR_CAMERA], "wrist": ["key 5", "wait 0.6"]}


def colors_by_part(state: dict) -> dict:
    return {
        name: None if part.is_plain else part.color
        for name, part in things(state).items()
        if part.shape == "so101"
    }


def pixels_of_view(state: dict, picture: pathlib.Path) -> dict:
    wide, _, rows = png_pixels(picture)
    window, view = numbers(state, "window"), int(number(state, "view_width"))
    each = wide / window[0]
    return {
        (x, y): rows[int(y * each)][3 * int(x * each):3 * int(x * each) + 3]
        for y in range(60, int(window[1]) - 60)
        for x in range(view)
        if x > 110 or y < window[1] - 120
    }


def is_red(pixel: bytes) -> bool:
    r, g, b = pixel
    return r > 60 and r > 2.2 * max(g, b)


def is_blue(pixel: bytes) -> bool:
    r, g, b = pixel
    return b > 60 and b > 1.6 * r and b > 1.15 * g


def is_dark(pixel: bytes) -> bool: return max(pixel) < 50


def count_red_blue_dark(seen: dict) -> dict:
    return {
        name: sum(map(is_so, seen.values())) for name, is_so in (("red", is_red), ("blue", is_blue), ("dark", is_dark))
    }


def light_of(pixel: bytes) -> float: return (max(pixel) / 255) ** 2.2


def without_edges(places: set) -> set:
    around = [(across, down) for across in (-1, 0, 1) for down in (-1, 0, 1)]
    return {(x, y) for x, y in places if all((x + across, y + down) in places for across, down in around)}


def motors_as_dark_as_black_plastic(seen: dict, studio_plain: dict, studio_painted: dict) -> dict:
    motors = without_edges({at for at in seen if is_dark(studio_plain[at]) and is_dark(studio_painted[at])})
    plastic = sorted(light_of(seen[at]) for at, pixel in studio_painted.items() if is_red(pixel) or is_blue(pixel))
    of_black = plastic[len(plastic) // 2] * BLACK_PLASTIC_REFLECTS / WHITE_PLASTIC_REFLECTS
    share_below = lambda light: sum(light_of(seen[at]) < light for at in motors) / len(motors)
    return {
        "pixels": len(motors),
        "as dark": share_below(of_black),
        "at most twice as light": share_below(2 * of_black),
    }


def arms_keep_their_colors(check, root, port):
    folder = make_folder(root, "arms", {})
    write_scene(folder, "two", [], usual=TWO_ARMS)
    run = simulate(folder, port, [
        *open_and_wait("two"), "state opened_old",
        f"click-on {ONE}", "click-on Red", "wait 0.1", "state red",
        f"click-on {OTHER}", "click-on Blue", "wait 0.1", "state both",
        "shot menu", "wait 0.2", "click-on Undo", "wait 0.1", "state undone",
        "click-on Blue", "click-on Copy", "wait 0.1", "state copied",
        "click-on Plain", "wait 0.1", "state copy_plain",
        "click-on Undo", "click-on Undo", "click-on More colors", "slide Hue 0.4", "wait 0.1", "state own_hue",
        "click-on Undo", "wait 0.1", "state before_saving",
        *SCROLL_MENU_TO_TOP, *save_as("colored"), "state saved",
        *NEW_WORLD, "wait 0.1", "state new",
        *open_world("colored"), "state opened",
        f"click-on {ONE}", "wait 0.1", "click-on Copy", "wait 0.1", "state copied_first",
        "click-on Undo", *save_as("again"), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    is_painted = lambda name, one, other: colors_by_part(run[name])[ONE] == one and colors_by_part(
        run[name]
    )[OTHER] == other
    check(
        "in a world from before arms had a color they have none",
        is_painted("opened_old", None, None),
        colors_by_part(run["opened_old"]),
    )
    check("a color goes to the arm that is picked", is_painted("red", RED, None), colors_by_part(run["red"]))
    check("... and the other gets its own", is_painted("both", RED, BLUE), colors_by_part(run["both"]))
    check(
        "each is one step to undo",
        (
            [
                number(run[name], "undo_steps") - number(run["opened_old"], "undo_steps")
                for name in ("red", "both", "undone")
            ] == [1, 2, 1]
            and is_painted("undone", RED, None)
        ),
        colors_by_part(run["undone"]),
    )
    third = [name for name in colors_by_part(run["copied"]) if name not in (ONE, OTHER)]
    check(
        "a copy has the color of its original",
        len(third) == 1 and colors_by_part(run["copied"])[third[0]] == BLUE,
        colors_by_part(run["copied"]),
    )
    check(
        "... and can be plain again by itself",
        colors_by_part(run["copy_plain"])[third[0]] is None and is_painted("copy_plain", RED, BLUE),
        colors_by_part(run["copy_plain"]),
    )
    check(
        "a copy of the one that follows the arm has its color too",
        any(color == RED for name, color in colors_by_part(run["copied_first"]).items() if name != ONE),
        colors_by_part(run["copied_first"]),
    )
    check(
        "one can mix a color of one's own",
        abs(colors_by_part(run["own_hue"])[OTHER][0] - 0.4) < 0.02 and is_painted("before_saving", RED, BLUE),
        colors_by_part(run["own_hue"]),
    )
    check(
        "a new world has its arm plain",
        list(colors_by_part(run["new"]).values()) == [None],
        colors_by_part(run["new"]),
    )
    check(
        "saved and opened again both have their color",
        is_painted("opened", RED, BLUE) and run["opened"]["scene_unsaved"] == "0",
        colors_by_part(run["opened"]),
    )
    check.equal("... and nothing else has changed", run["opened"]["parts"], run["both"]["parts"])
    files = [(folder / "scenes" / name / "scene.xml").read_text() for name in ("colored", "again")]
    check(
        "... and are saved alike again",
        [text[text.index("<part"):] for text in files][0] == files[1][files[1].index("<part"):],
        files[1],
    )
    check_tidy(check, "Properties of an arm", run["both"])

    size = ["--size", 900, 560]
    pixels = {}
    for style in ("studio", "traced"):
        finished = ["wait 0.3", "wait-for traced done 60"] if style == "traced" else ["wait 0.4"]
        steps = lambda world: [
            *open_and_wait(world),
            REACH_POSE,
            *(
                step
                for look, go in LOOK_KEYS.items()
                for step in (*go, *finished, f"state {world}-{look}", f"shot {style}-{world}-{look}", "wait 0.2")
            ),
        ]
        seen = simulate(folder, port, [*steps("two"), *steps("colored"), "quit"], ["--style", style, *size])
        check.ran_clean(seen)
        for look in LOOK_KEYS:
            for world in ("two", "colored"):
                picture = folder / f"{style}-{world}-{look}.png"
                pixels[style, world, look] = pixels_of_view(seen[f"{world}-{look}"], picture)
            plain, painted = (count_red_blue_dark(pixels[style, world, look]) for world in ("two", "colored"))
            what = f"{style}, {look}"
            check(f"{what}: without a color neither red nor blue is seen", max(plain["red"], plain["blue"]) < 60, plain)
            check(f"{what}: both arms are seen in their colors", min(painted["red"], painted["blue"]) > 500, painted)
            if style == "studio":
                check(
                    f"{what}: the motors stay dark",
                    plain["dark"] > 950 and 0.75 < painted["dark"] / plain["dark"] < 1.6,
                    (plain, painted),
                )
                continue
            for world, arms in (("two", "plain"), ("colored", "painted")):
                motors = motors_as_dark_as_black_plastic(
                    pixels[style, world, look], pixels["studio", "two", look], pixels["studio", "colored", look]
                )
                check(
                    f"{what}: the motors of {arms} arms are as dark as black plastic beside the lit plastic",
                    motors["pixels"] > 500 and motors["as dark"] > 0.95 and motors["at most twice as light"] > 0.99,
                    motors,
                )


def supporting_newtons(state: dict, name: str) -> float:
    return sum(touch.push[2] * (1 if touch.parts[1] == name else -1) for touch in touches_of(state, name))


def check_weighs_what_is_typed(check, folder: pathlib.Path, port: int, world: str, things: dict) -> None:
    write_scene(folder, world, list(things.values()), usual=(robot_xml(anchored=True), BARE_TABLE))
    if "file" in things: write_stl(folder / "scenes" / world / "l.stl", L_BOXES)
    names, first = list(things), next(iter(things))
    pressing = lambda name: [
        "click-on Play physics", "wait 2", "click-on Pause physics", "wait 0.1", f"state {name}",
        "click-on Reset", "wait 0.1",
    ]
    run = simulate(folder, port, [
        *open_and_wait(world), *SHOW_TOUCHES, "state start",
        *(
            step
            for name in names
            for step in (*SCROLL_MENU_TO_TOP, f"click-on {name}", *menu_steps.type_in(MASS_FIELD, "100"))
        ),
        "wait 0.1", "state typed",
        *pressing("pressing"), *SCROLL_MENU_TO_TOP, *save_as("heavier"), "wait 0.1", *NEW_WORLD, *open_world("heavier"),
        "state opened",
        *SCROLL_MENU_TO_TOP, f"click-on {first}", "click-on Copy", "wait 0.1", "state copied",
        *pressing("copy_presses"), "key cmd-z", "wait 0.1", "state copy_undone",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    before, typed = materials(run["start"]), materials(run["typed"])
    for name in names:
        check(f"{name}: it weighs something else at first", abs(before[name].mass - 0.1) > 0.005, before[name].mass)
        check.near(f"{name}: its mass is what was typed", typed[name].mass, 0.1, 1e-9)
        check.near(
            f"{name}: ... and it presses with that weight",
            supporting_newtons(run["pressing"], name),
            0.1 * EARTH_GRAVITY,
            0.01,
        )
    check(
        "each is one step to undo",
        number(run["typed"], "undo_steps") - number(run["start"], "undo_steps") == len(names),
        run["typed"]["undo_steps"],
    )
    check(
        "only the masses have changed",
        run["typed"]["parts"] == run["start"]["parts"] and run["typed"]["openings"] == run["start"]["openings"],
        run["typed"]["parts"],
    )
    check.equal("saved and opened again they weigh the same", run["opened"]["materials"], run["typed"]["materials"])
    copy = next(name for name in materials(run["copied"]) if name not in materials(run["opened"]))
    check.near(f"a copy of {first} weighs as much", materials(run["copied"])[copy].mass, 0.1, 1e-9)
    check.near("... and presses as hard", supporting_newtons(run["copy_presses"], copy), 0.1 * EARTH_GRAVITY, 0.01)
    check("... and undo takes it back", copy not in materials(run["copy_undone"]), run["copy_undone"]["materials"])


def mass_of_each_shape(check, root, port):
    side, top = (0.05,) * 3, TABLE_TOP_METRES
    check_weighs_what_is_typed(check, make_folder(root, "shapes", {}), port, "shapes", {
        "block": part_xml("block", "box", side, (0.35, -0.30, top)),
        "ball": part_xml("ball", "ball", side, (0.45, -0.30, top)),
        "cylinder": part_xml("cylinder", "cylinder", side, (0.55, -0.30, top)),
        "cup": part_xml("cup", "cup", (0.07,) * 3, (0.35, -0.15, top)),
        "bin": part_xml("bin", "bin", (0.12, 0.09, 0.05), (0.50, -0.15, top)),
    })


def mass_of_what_opens(check, root, port):
    check_weighs_what_is_typed(check, make_folder(root, "openables", {}), port, "openables", {
        LID: opening_xml(LID, (0.12, 0.12, 0.08), (0.40, 0.05)),
        DOOR: opening_xml(DOOR, (0.12, 0.12, 0.10), (0.62, 0.05)),
        DRAWER: opening_xml(DRAWER, (0.12, 0.12, 0.10), (0.40, 0.30)),
        "file": part_xml("file", "stl", L_SIZE, (0.62, 0.30, TABLE_TOP_METRES), file="l.stl"),
    })


def mass_that_cannot_be(check, root, port):
    folder = make_folder(root, "refused", {})
    write_scene(folder, "one", [
        part_xml("block", "box", (0.04,) * 3, (0.30, -0.10, TABLE_TOP_METRES)),
        part_xml("round", "ball", (0.0333,) * 3, (0.40, -0.10, TABLE_TOP_METRES)),
        part_xml("speck", "ball", (0.001,) * 3, (0.50, -0.10, TABLE_TOP_METRES)),
    ], usual=(robot_xml(anchored=True), BARE_TABLE))
    run = simulate(folder, port, [
        *open_and_wait("one"), "click-on block", "wheel 1000 600 -400", "wait 0.2", "state start",
        f"click-on {MASS_FIELD}", "type ^5000", "wait 0.1", "state typing",
        "key enter", "wait 0.3", "state too_heavy",
        "shot too-heavy", "wait 0.2", *menu_steps.type_in(MASS_FIELD, "0.1"), "wait 0.2", "state too_light",
        *menu_steps.type_in(MASS_FIELD, "100"), "wait 0.2", "state taken",
        *menu_steps.type_in("Part width", "8"), "wait 0.2", "state wider",
        "click-on Undo", "click-on Undo", "wait 0.2", "state undone",
        "slide Mass 1", "wait 0.1", "state heaviest",
        "slide Mass 0", "wait 0.1", "state lightest",
        "click-on Undo", "wait 0.1", "state slid_back",
        *SCROLL_MENU_TO_TOP, "click-on round", "wheel 1000 600 -400", "wait 0.2", f"click-on {MASS_FIELD}", "type ^50",
        "wait 0.1", "state round_typed",
        "key esc", "wait 0.1", "state round_left",
        *menu_steps.type_in(MASS_FIELD, "0"), "wait 0.1", "state weightless",
        *SCROLL_MENU_TO_TOP, "click-on speck", "wheel 1000 600 -400", "wait 0.2", "state speck",
        f"click-on {MASS_FIELD}", "wait 0.1", "state speck_after",
        *SCROLL_MENU_TO_TOP, "click-on table", *menu_steps.type_in(MASS_FIELD, "25000"), "wait 0.1", "state table",
        *SCROLL_MENU_TO_TOP, f"click-on {ONE}", "wait 0.1", "state arm",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    now = lambda state, name="block": materials(run[state])[name]
    limits = "At this size it can weigh 0.64 to 768 g."
    steps = lambda state: number(run[state], "undo_steps")
    check("nothing is said until it is needed", not menu_notes(run["start"], "At this size"), menu_texts(run["start"]))
    check(
        "while a mass that cannot be is typed the row says what can be",
        menu_notes(run["typing"], limits),
        menu_texts(run["typing"]),
    )
    check("... and it still weighs what it did", now("typing").density == 620, now("typing"))
    for state in ("too_heavy", "too_light"):
        check(f"{state}: the row goes on saying so", menu_notes(run[state], limits), menu_texts(run[state]))
        check(
            f"{state}: the mass stays, and the material too",
            (now(state).density, now(state).material) == (620, "Plastic") and menu_says(run[state], "39.68 g"),
            now(state),
        )
        check.equal(f"{state}: ... with nothing to undo", steps(state), steps("start"))
    check(
        "one that can be is taken, and the row is quiet again",
        (
            abs(now("taken").mass - 0.1) < 1e-9
            and not menu_notes(run["taken"], "At this size")
            and menu_says(run["taken"], "100 g")
        ),
        now("taken"),
    )
    check.near("twice the size weighs twice as much", now("wider").mass, 0.2, 1e-9)
    check(
        "undo brings back the size and then the mass",
        (
            (now("undone").density, now("undone").material) == (620, "Plastic")
            and run["undone"]["parts"] == run["start"]["parts"]
        ),
        now("undone"),
    )
    check.near("the slider goes to the heaviest", now("heaviest").mass, 0.768, 0.768 * 0.011)
    check.near("... and the lightest", now("lightest").mass, 0.00064, 0.00001)
    check(
        "Esc brings back the mass to the last digit",
        abs(now("round_typed", "round").mass - 0.05) < 1e-9 and now("round_left", "round").density == 620,
        now("round_left", "round"),
    )
    check(
        "nothing can weigh nothing",
        now("weightless", "round").density == 620 and menu_notes(run["weightless"], "At this size it can weigh"),
        now("weightless", "round"),
    )
    check(
        "a thing too small for a mass in grams says so",
        (
            menu_notes(run["speck"], "It is too small to be given a mass in grams.")
            and now("speck_after", "speck") .density == 620
        ),
        menu_texts(run["speck"]),
    )
    check.near("the table's can be set too", now("table", "table").mass, 25, 1e-9)
    check("the arm keeps its own weights", MASS_FIELD not in controls(run["arm"]), run["arm"]["controls"])
    for state in ("start", "too_heavy", "speck", "table"): check_tidy(check, state, run[state])


def changed_while_it_plays(check, root, port):
    folder = make_folder(root, "locked", {"wave": wave_samples(20)})
    write_scene(folder, "one", [
        part_xml("block", "box", (0.04,) * 3, (0.30, -0.10, TABLE_TOP_METRES))
    ], usual=(robot_xml(anchored=True), BARE_TABLE))
    move_recordings_to_world(folder, "one")
    first = simulate(folder, port, [
        *open_and_wait("one"), "click-on block", "wheel 1000 600 -400", "wait 0.2", "state scrolled",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(first)
    label = next(text for text in menu_texts(first["scrolled"]) if text.words.startswith("Mass"))
    row = (label.top + label.bottom) / 2
    pull = f"drag {label.left + 130:.0f} {row:.0f} {label.left + 210:.0f} {row:.0f}"
    run = simulate(folder, port, [
        *open_and_wait("one"), "state start",
        f"click-on {ONE}", "click-on Play physics", "wait 0.1", "state playing",
        "click-on Red", "wait 0.1", "state painted",
        "click-on block", "click-on Play physics", "wait 0.1", "state playing_again",
        f"click-on {MASS_FIELD}", "type ^55", "key enter", "wait 0.1", "state weighed",
        "click-on Undo", "click-on Undo", "wait 0.1", "state undone",
        "click-on block", "wheel 1000 600 -400", "wait 0.2", pull, "wait 1.6", "state pulled",
        "click-on Undo", "wait 0.1", "state again",
        *SCROLL_MENU_TO_TOP, *play_on_real_arm(), "wait 2.5", "state at_work",
        "click-on Red", "wait 0.1", "click-on table", f"click-on {MASS_FIELD}", "type ^25000", "key enter", "wait 0.1",
        "state at_work_tried",
        "click-on Stop: back to rest", "wait-for motors_on 0 30", *SCROLL_MENU_TO_TOP, f"click-on {ONE}",
        "click-on Red", "wait 0.1", "state free",
        "quit",
    ], STUDIO_STYLE, timeout=150)
    check.ran_clean(run)
    same = lambda a, b: (
        run[a]["materials"] == run[b]["materials"]
        and colors_by_part(run[a]) == colors_by_part(run[b])
        and run[a]["undo_steps"] == run[b]["undo_steps"]
    )
    check(
        "while physics is on the arm can be painted, which resets it",
        (
            run["playing"]["physics"] == "playing"
            and run["painted"]["physics"] == "off"
            and colors_by_part(run["painted"])[ONE] == RED
        ),
        (run["painted"]["physics"], colors_by_part(run["painted"])),
    )
    check(
        "... and a mass be typed in",
        (
            run["playing_again"]["physics"] == "playing"
            and run["weighed"]["physics"] == "off"
            and abs(materials(run["weighed"])["block"].mass - 0.055) < 1e-9
        ),
        (run["weighed"]["physics"], materials(run["weighed"])["block"]),
    )
    check(
        "... each in one step to undo",
        same("undone", "start"),
        (run["undone"]["materials"], colors_by_part(run["undone"])),
    )
    check(
        "the slider moves the mass",
        materials(run["pulled"])["block"].mass > 0.045,
        materials(run["pulled"])["block"],
    )
    check.equal("the pretend arm is at work", run["at_work_tried"]["motors_on"], "1")
    check(
        "while it is, neither its color nor its table's mass changes",
        same("at_work_tried", "at_work"),
        (run["at_work_tried"]["materials"], colors_by_part(run["at_work_tried"])),
    )
    check("afterwards it can be painted", colors_by_part(run["free"])[ONE] == RED, colors_by_part(run["free"]))


SCENARIOS = [
    arms_keep_their_colors,
    mass_of_each_shape,
    mass_of_what_opens,
    mass_that_cannot_be,
    changed_while_it_plays,
]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "color-and-mass"))
