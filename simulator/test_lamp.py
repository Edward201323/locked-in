#!/usr/bin/env python3

import math
import sys

import scene_files
from camera import Eye, add, dot
from menu_state import controls, handles_on_screen, number, numbers
from menu_steps import NEW_WORLD, WAIT_FOR_CAMERA, save_as, type_in
from pictures import png_pixels
from scene_files import ARM_XML, open_and_wait, part_xml, write_scene
from simulator_run import STUDIO_STYLE, chosen_scenarios, make_folder, run_in_turns, simulate
from test_traced import WAIT_UNTIL_TRACED

MOVE_CAMERA_ASIDE = ["hold d 0.7", "hold s 0.7", "wait 0.4"]
TABLE_TOP_CM = 3.0
FLOOR_CM = 100 * scene_files.FLOOR_METRES
LAMP = "Desk lamp"
LIGHT_DESK_LAMP = ["click-on View", f"click-on Light: {LAMP}", "wait 0.1", "click-on Home"]
PICK_LAMP = [f"click-on {LAMP}", "wait 0.1"]
HIGH_TABLE_CM = 45.0
LOW_FLOOR_CM = FLOOR_CM + TABLE_TOP_CM - HIGH_TABLE_CM
PALE_TABLE_XML = part_xml(
    "table",
    "table",
    (1.4, 1.2, HIGH_TABLE_CM / 100),
    (0.25, 0.0, 0.0),
    material="Plastic",
    anchored=True,
).replace('strength="0.65"', 'strength="0"').replace('brightness="0.8"', 'brightness="0.55"')
FAR_ARM_XML = ARM_XML.replace('x="0" y="0" up="0.03"', f'x="-0.2" y="0.35" up="{HIGH_TABLE_CM / 100}"')


def write_with_high_table(folder, name, things) -> None:
    file = write_scene(folder, name, things, usual=(FAR_ARM_XML, PALE_TABLE_XML))
    text = file.read_text()
    assert text.count(str(scene_files.FLOOR_METRES)) == 1, text
    file.write_text(text.replace(str(scene_files.FLOOR_METRES), str(LOW_FLOOR_CM / 100)))


def lamp_place(state: dict) -> list: return numbers(state, "lamp")


def drag_lamp_to(x, y, up, floor=FLOOR_CM) -> list:
    return [
        *type_in("Lamp X", str(x)), *type_in("Lamp Y", str(y)), *type_in("Lamp up", str(round(up - floor, 2))),
        "wait 0.1",
    ]


def is_near(a, b, cm: float) -> bool: return math.dist(a, b) <= cm


def moved_and_saved(check, root, port):
    folder = make_folder(root, "moved", {})
    write_scene(folder, "bench", [part_xml("block", "box", (0.05,) * 3, (0.25, -0.12, TABLE_TOP_CM / 100))])
    run = simulate(folder, port, [
        *open_and_wait("bench"), "state other_light",
        *LIGHT_DESK_LAMP, "state lit",
        *PICK_LAMP, "state picked",
        "draghandle lamp -120 60", "wait 1.6", "state dragged",
        "key cmd-z", "wait 0.1", "state undone",
        *PICK_LAMP, "draghandle +x 70 0", "wait 1.6", "state slid",
        *drag_lamp_to(20, -30, 60), "state typed",
        "click-on Lamp up", "type ^1", "wait 0.1", "state too_low",
        "key esc", "wait 0.1", "key esc", "wait 0.1", "state let_go",
        *save_as("lit"), "state saved",
        "click-on View", "click-on Light: Studio", "wait 0.1", "click-on Home", "state studio",
        *NEW_WORLD, "state new",
        *open_and_wait("lit"), "state opened",
        *PICK_LAMP, "click-on Play physics", "wait 0.2", "state playing",
        "draghandle lamp 60 0", "wait 1.6", "state changed",
        "key cmd-z", "wait 0.1", "state reset",
        *PICK_LAMP, "click-on Put it back", "wait 0.1", "state back",
        "key cmd-z", "wait 0.1", "state back_undone",
        "key 5", WAIT_FOR_CAMERA, "wait 0.1", "state wrist",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    listed = lambda name: LAMP in controls(run[name])
    usual = lamp_place(run["lit"])
    check(
        "the lamp is in the Explorer only in its own light",
        not listed("other_light") and listed("lit") and not listed("studio"),
        "",
    )
    check(
        "at first it is where it always was",
        is_near(usual, (55.74, 6.71, 69.45), 0.01) and run["lit"]["lamp_was_moved"] == "0",
        usual,
    )
    check(
        "it can be picked there",
        run["picked"]["picked"] == LAMP and "Lamp X" in controls(run["picked"]),
        run["picked"]["picked"],
    )
    check(
        "... and then has a handle and arrows in the picture, also when it is out of it itself",
        {"lamp", "+x", "-x", "+z"} <= set(handles_on_screen(run["picked"])),
        handles_on_screen(run["picked"]),
    )
    eye = Eye(run["picked"])
    way = add(lamp_place(run["dragged"]), usual, -1)
    depth = dot(add(usual, eye.at, -1), eye.forward)
    expected = [-120 / eye.points_per_slope * depth, -60 / eye.points_per_slope * depth, 0]
    got = [dot(way, axis) for axis in (eye.right, eye.up, eye.forward)]
    check(
        "dragged by its handle it goes as far as the mouse, neither nearer nor farther away",
        is_near(got, expected, 0.6),
        (got, expected),
    )
    check(
        "... which one undo takes back",
        is_near(lamp_place(run["undone"]), usual, 1e-3) and run["undone"]["lamp_was_moved"] == "0",
        lamp_place(run["undone"]),
    )
    slid = add(lamp_place(run["slid"]), usual, -1)
    check("an arrow slides it along that axis alone", abs(slid[0]) > 3 and abs(slid[1]) + abs(slid[2]) < 1e-3, slid)
    check(
        "typed numbers put it there",
        is_near(lamp_place(run["typed"]), (20, -30, 60), 0.02),
        lamp_place(run["typed"]),
    )
    check(
        "... but not into the table",
        is_near(lamp_place(run["too_low"]), (20, -30, 60), 0.02),
        lamp_place(run["too_low"]),
    )
    check.equal("Esc lets go of it", run["let_go"]["picked"], "")
    check(
        "moving it is something to save",
        run["typed"]["scene_unsaved"] == "1" and run["saved"]["scene_unsaved"] == "0",
        (run["typed"]["scene_unsaved"], run["saved"]["scene_unsaved"]),
    )
    check("a new world has it in its usual place", is_near(lamp_place(run["new"]), usual, 1e-3), lamp_place(run["new"]))
    check(
        "the saved one has it where it was put, and its light on",
        (
            is_near(lamp_place(run["opened"]), lamp_place(run["saved"]), 1e-3)
            and listed("opened")
            and run["opened"]["scene_unsaved"] == "0"
        ),
        lamp_place(run["opened"]),
    )
    check(
        "moved while physics is on it resets that first, like every change of the world",
        (
            (run["playing"]["physics"], run["changed"]["physics"]) == ("playing", "off")
            and not is_near(lamp_place(run["changed"]), lamp_place(run["opened"]), 1)
            and is_near(lamp_place(run["reset"]), lamp_place(run["opened"]), 1e-3)
        ),
        (run["changed"]["physics"], lamp_place(run["changed"])),
    )
    check(
        "it can be put back, and that undone",
        (
            is_near(lamp_place(run["back"]), usual, 1e-3)
            and is_near(lamp_place(run["back_undone"]), lamp_place(run["opened"]), 1e-3)
        ),
        (lamp_place(run["back"]), lamp_place(run["back_undone"])),
    )
    check(
        "from the wrist nothing of it is in the picture",
        not handles_on_screen(run["wrist"]),
        handles_on_screen(run["wrist"]),
    )


BLOCK_SIZE_CM, BLOCK_HEIGHT_CM = (25.0, 14.0), 12.0
LAMP_PLACES_CM = {"front": (62.0, -38.0, 62.0), "left": (20.0, 62.0, 58.0), "high": (-18.0, -30.0, 88.0)}


def brightness_along(folder, state: dict, name: str, begin, way, lengths) -> list:
    wide, high, rows = png_pixels(folder / f"{name}.png")
    eye, per_point = Eye(state), high / numbers(state, "window")[1]
    beside = [-way[1], way[0], 0]
    out = []
    for far in lengths:
        total = 0
        for aside in range(-6, 7):
            x, y = eye.on_screen(add(add(begin, way, far), beside, aside * 0.1))
            i, k = int(x * per_point), int(y * per_point)
            total += sum(rows[k][3 * i:3 * i + 3]) / 3
        out.append(total / 13)
    return out


def shadow_edge(lengths, light) -> float:
    half = (min(light) + max(light)) / 2
    for (a, dark), (b, bright) in zip(zip(lengths, light), zip(lengths[1:], light[1:])):
        if dark < half <= bright: return a + (b - a) * (half - dark) / (bright - dark)
    return float("nan")


def shadow_falls_where_it_should(check, root, port):
    folder = make_folder(root, "shadow", {})
    write_with_high_table(folder, "bench", [
        part_xml(
            "block",
            "box",
            (0.05, 0.05, BLOCK_HEIGHT_CM / 100),
            (BLOCK_SIZE_CM[0] / 100, BLOCK_SIZE_CM[1] / 100, HIGH_TABLE_CM / 100),
        )
    ])
    top = FLOOR_CM + TABLE_TOP_CM
    edges = {}
    for style in ("studio", "traced"):
        done = [WAIT_UNTIL_TRACED] if style == "traced" else ["wait 0.5"]
        steps = [
            step
            for name, at in LAMP_PLACES_CM.items()
            for step in (
                *PICK_LAMP,
                *drag_lamp_to(*at, LOW_FLOOR_CM),
                "click-on Workspace",
                *done,
                f"state {name}",
                f"shot {style}_{name}",
                "wait 0.2",
            )
        ]
        looks = ["click-on Settings", "click-on Traced", "click-on Home"] if style == "traced" else []
        run = simulate(folder, port, [
            *open_and_wait("bench"), *LIGHT_DESK_LAMP, "key 4", WAIT_FOR_CAMERA, *MOVE_CAMERA_ASIDE, *looks, *steps,
            "quit",
        ], ["--style", "studio", "--size", 1200, 760], timeout=200)
        check.ran_clean(run)
        for name, lamp in LAMP_PLACES_CM.items():
            check.near(f"{style}, {name}: the lamp is there", math.dist(lamp_place(run[name]), lamp), 0, 0.02)
            across = [BLOCK_SIZE_CM[0] - lamp[0], BLOCK_SIZE_CM[1] - lamp[1]]
            along = max(range(2), key=lambda k: abs(across[k]))
            side = [0, 0]
            side[along] = math.copysign(2.5, across[along])
            corner = [BLOCK_SIZE_CM[0] + side[0], BLOCK_SIZE_CM[1] + side[1], top + BLOCK_HEIGHT_CM]
            share = BLOCK_HEIGHT_CM / (lamp[2] - corner[2])
            lands = [corner[0] + share * (corner[0] - lamp[0]), corner[1] + share * (corner[1] - lamp[1]), top]
            way = [side[0] / 2.5, side[1] / 2.5, 0]
            lengths = [n / 20 for n in range(-50, 51)]
            edges[style, name] = shadow_edge(
                lengths,
                brightness_along(folder, run[name], f"{style}_{name}", lands, way, lengths),
            )
            check.near(
                f"{style}, {name}: the edge of the shadow is where it belongs, in cm",
                edges[style, name],
                0,
                0.5,
            )
    for name in LAMP_PLACES_CM:
        check(
            f"{name}: in both looks the edge is on the same spot, to 5 mm",
            abs(edges["studio", name] - edges["traced", name]) < 0.5,
            (edges["studio", name], edges["traced", name]),
        )


def normal_where_lamp_is_mirrored(middle, radius, lamp, eye) -> list[float]:
    unit = lambda v: [x / math.hypot(*v) for x in v]
    normal = [0, 0, 1]
    for _ in range(30):
        at = add(middle, normal, radius)
        normal = unit(add(unit(add(lamp, at, -1)), unit(add(eye.at, at, -1))))
    return normal


def middle_of_brightest_spot(picture, state, x, y, within) -> tuple[float, float]:
    _, high, rows = png_pixels(picture)
    per_point = high / numbers(state, "window")[1]
    pixels = [
        (sum(rows[k][3 * i:3 * i + 3]), i, k)
        for k in range(int((y - within) * per_point), int((y + within) * per_point), 2)
        for i in range(int((x - within) * per_point), int((x + within) * per_point), 2)
        if math.hypot(i / per_point - x, k / per_point - y) < 0.85 * within
    ]
    brightest = max(pixels)[0]
    bright = [(i / per_point, k / per_point) for light, i, k in pixels if light > 0.97 * brightest]
    return sum(i for i, _ in bright) / len(bright), sum(k for _, k in bright) / len(bright)


def highlight_follows(check, root, port):
    folder = make_folder(root, "shine", {})
    middle, radius = [25.0, 0.0, FLOOR_CM + TABLE_TOP_CM + 6], 6.0
    write_with_high_table(folder, "bench", [
        part_xml("ball", "ball", (0.12,) * 3, (0.25, 0.0, HIGH_TABLE_CM / 100)).replace(
            'brightness="0.8"',
            'brightness="0.25"',
        )
    ])
    seen = {}
    for style in ("studio", "traced"):
        done = [WAIT_UNTIL_TRACED] if style == "traced" else ["wait 0.5"]
        looks = ["click-on Settings", "click-on Traced", "click-on Home"] if style == "traced" else []
        steps = [
            step
            for name, at in LAMP_PLACES_CM.items()
            for step in (
                *PICK_LAMP,
                *drag_lamp_to(*at, LOW_FLOOR_CM),
                "click-on Workspace",
                *done,
                f"state {name}",
                f"shot {style}_{name}",
                "wait 0.2",
            )
        ]
        run = simulate(folder, port, [
            *open_and_wait("bench"), *LIGHT_DESK_LAMP, "key 4", WAIT_FOR_CAMERA, *MOVE_CAMERA_ASIDE, *looks, *steps,
            "quit",
        ], ["--style", "studio", "--size", 1200, 760], timeout=200)
        check.ran_clean(run)
        for name, lamp in LAMP_PLACES_CM.items():
            eye = Eye(run[name])
            normal = normal_where_lamp_is_mirrored(middle, radius, lamp, eye)
            x, y = eye.on_screen(middle)
            points = radius * eye.points_per_slope / dot(add(middle, eye.at, -1), eye.forward)
            seen[style, name] = middle_of_brightest_spot(folder / f"{style}_{name}.png", run[name], x, y, points)
            off = math.dist(seen[style, name], eye.on_screen(add(middle, normal, radius))) / points
            check(
                f"{style}, {name}: the lamp mirrors where it should on the ball",
                off < 0.12,
                f"{off:.3f} of its radius away",
            )
        spots_apart = min(
            math.dist(seen[style, a], seen[style, b])
            for a in LAMP_PLACES_CM
            for b in LAMP_PLACES_CM
            if a != b
        ) / points
        check(f"{style}: the spot moves with the lamp", spots_apart > 0.25, f"{spots_apart:.2f} of its radius")


def rests_in_full(check, root, port):
    folder = make_folder(root, "rests", {})
    write_with_high_table(folder, "bench", [
        part_xml("block", "box", (0.05, 0.05, 0.05), (0.25, 0.14, HIGH_TABLE_CM / 100))
    ])
    looked_at = ["click-on Workspace", "click-on View", "wait 0.6"]
    run = simulate(folder, port, [
        *open_and_wait("bench"), *LIGHT_DESK_LAMP, *PICK_LAMP, "draghandle lamp -120 60", "wait 2", *save_as("lit"),
        *looked_at, "shot rests", "wait 0.2", "state rests",
        "click-on Light: Studio", "wait 0.1", "click-on Home", *NEW_WORLD, *open_and_wait("lit"), *looked_at,
        "shot opened", "wait 0.2", "state opened",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    rests, opened = (png_pixels(folder / f"{name}.png") for name in ("rests", "opened"))
    across = int(number(run["rests"], "view_width") * rests[1] / numbers(run["rests"], "window")[1])
    rows = range(rests[1] // 6, rests[1] * 5 // 6)
    differing = sum(a != b for k in rows for a, b in zip(rests[2][k][:3 * across], opened[2][k][:3 * across]))
    check(
        "at rest it is as if the world had been opened with the lamp there",
        is_near(lamp_place(run["rests"]), lamp_place(run["opened"]), 1e-3) and differing == 0,
        f"{differing} values differ",
    )


SCENARIOS = [moved_and_saved, shadow_falls_where_it_should, highlight_follows, rests_in_full]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "lamp"))
