#!/usr/bin/env python3

import math
import pathlib
import random
import re
import struct
import sys

from menu_state import (
    arms_that_follow, check_tidy, controls, difference, materials, menu_says, menu_texts, number, numbers, things,
    window_says,
)
from menu_steps import (
    ADD_BOX, DELETE_ARM, LOW_LEGLESS_TABLE, NEW_WORLD, PICK_ARM, WAIT_UNTIL_ARM_ARRIVES, WAIT_UNTIL_BALL_LET_GO,
    add_from_toolbox, play_recording, save_as, set_material, set_table, type_in,
)
from scene_files import (
    EARTH_GRAVITY, FLOOR_METRES, MATERIALS, MOON_GRAVITY, SECONDS_PER_PICTURE, SECONDS_PER_STEP, TABLE_TOP_METRES,
    TABLE_XML, moved_parts, open_and_wait, part_xml, physics_seconds, places, write_scene,
)
from simulator_run import (
    STUDIO_STYLE, chosen_scenarios, make_folder, move_recordings_to_world, only_alone_or_only_shared, run_in_turns,
    simulate, wave_samples,
)

HERE = pathlib.Path(__file__).resolve().parent


def buttons(check, root, port):
    folder = make_folder(root, "buttons", {})
    write_scene(folder, "drop", [part_xml("ball", "ball", (0.04,) * 3, (0.2, 0.1, 5.0))])
    speeds = {"¼×": 0.25, "½×": 0.5, "1×": 1, "2×": 2}
    run = simulate(folder, port, [
        *open_and_wait("drop"), "state start",
        "step", "wait 0.1", "state step_0",
        "click-on Step", "wait 0.1", "state step_1",
        "wait 0.2", "state step_1_later",
        "click-on Step", "wait 0.1", "state step_2",
        "click-on Play physics", "wait 0.1", "state playing",
        "wait 0.2", "state playing_on",
        "click-on Pause physics", "wait 0.1", "state paused",
        "wait 0.3", "state paused_later",
        "click-on Step", "wait 0.1", "state step_after_pause",
        "click-on Reset", "wait 0.1", "state reset",
        *(
            step
            for name, at in speeds.items()
            for step in (
                "click-on Speed", f"click-on {name}", "click-on Play physics", "wait 0.1", f"state {at}_a",
                "wait 0.6", f"state {at}_b",
                "click-on Reset", "wait 0.1",
            )
        ),
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    height = lambda name: places(run[name])["ball"].z
    check(
        "before Play nothing runs, and the clock says so",
        (
            run["start"]["physics"] == "off"
            and run["start"]["following"] == "Idle"
            and "Play physics" in controls(run["start"])
        ),
        menu_texts(run["start"])[:6],
    )
    for n in (1, 2):
        check.near(
            f"Step {n} goes on by a sixtieth of a second",
            physics_seconds(run[f"step_{n}"]) - physics_seconds(run["step_0"]),
            n * SECONDS_PER_PICTURE,
            1e-9,
        )
        check(
            f"... and stays paused",
            run[f"step_{n}"]["physics"] == "paused" and "Play physics" in controls(run[f"step_{n}"]),
            run[f"step_{n}"]["physics"],
        )
    check(
        "... for good",
        (
            not moved_parts(run["step_1"], run["step_1_later"])
            and physics_seconds(run["step_1_later"]) == physics_seconds(run["step_1"])
        ),
        (height("step_1"), height("step_1_later")),
    )
    check(
        "each Step moves what falls",
        height("start") > height("step_1") > height("step_2"),
        [height(name) for name in ("start", "step_1", "step_2")],
    )
    check(
        "while it runs the button says Pause",
        (
            run["playing"]["physics"] == "playing"
            and menu_says(run["playing"], "Pause")
            and "Play physics" not in controls(run["playing"])
        ),
        menu_texts(run["playing"])[:6],
    )
    for name, words in (("playing_on", "Playing"), ("paused", "Paused")):
        clock = re.fullmatch(words + r" (\d+\.\d\d) s", run[name]["following"])
        check(
            f"{name}: the clock over the view shows the seconds",
            clock and abs(float(clock[1]) - physics_seconds(run[name])) < 0.05 and window_says(run[name], clock[0]),
            (run[name]["following"], physics_seconds(run[name])),
        )
    check(
        "Pause holds it",
        (
            run["paused"]["physics"] == "paused"
            and physics_seconds(run["paused_later"]) == physics_seconds(run["paused"]) >= physics_seconds(
                run["playing_on"]
            )
            and not moved_parts(run["paused"], run["paused_later"])
        ),
        (physics_seconds(run["paused"]), physics_seconds(run["paused_later"])),
    )
    check.near(
        "Step goes on from there by one more",
        physics_seconds(run["step_after_pause"]) - physics_seconds(run["paused"]),
        SECONDS_PER_PICTURE,
        1e-7,
    )
    for name in ("start", "playing", "reset"):
        check(
            f"{name}: there is no Step",
            "Step" not in controls(run[name]) and not menu_says(run[name], "Step"),
            controls(run[name])[:4],
        )
    check(
        "Step is there while it is paused, between Play and Reset",
        all(
            controls(run[name])[:4] == ["Reset", "Keep", "Step", "Play physics"]
            for name in ("paused", "step_1", "step_after_pause")
        ),
        controls(run["paused"])[:4],
    )
    where = lambda name: [(text.left, text.top) for text in menu_texts(run[name]) if text.words == "Reset"]
    check(
        "Reset stays in its place meanwhile",
        len(where("start")) == 1 and all(where(name) == where("start") for name in ("playing", "paused", "reset")),
        [where(name) for name in ("start", "playing", "paused", "reset")],
    )
    check(
        "nothing on Home says Stop",
        not any("Stop" in text.words for name in ("start", "playing", "paused") for text in menu_texts(run[name])),
        menu_texts(run["playing"])[:6],
    )
    check(
        "Reset puts the part back to the last digit, and the clock to zero",
        (
            run["reset"]["physics"] == "off"
            and physics_seconds(run["reset"]) == 0
            and not moved_parts(run["start"], run["reset"])
        ),
        (run["start"]["places"], run["reset"]["places"]),
    )
    for name, speed in speeds.items():
        a, b = run[f"{speed}_a"], run[f"{speed}_b"]
        check.near(
            f"at {name} time goes {speed} times as fast",
            difference(a, b, "physics_seconds") / difference(a, b),
            speed,
            0.05 * speed,
        )


def ball_from_30_cm(check, root, port):
    radius, height = 0.02, 0.30
    for name, gravity in (("Earth", EARTH_GRAVITY), ("Moon", MOON_GRAVITY)):
        folder = make_folder(root, f"ball-{name}", {})
        write_scene(folder, "drop", [
            part_xml("ball", "ball", (2 * radius,) * 3, (0.2, 0.1, TABLE_TOP_METRES + height), material="Plastic")
        ], gravity)
        lands = math.sqrt(2 * height / gravity)
        pictures = math.ceil(lands / SECONDS_PER_PICTURE) + 2
        run = simulate(folder, port, [
            *open_and_wait("drop"),
            *(step for n in range(1, pictures + 1) for step in ("step", "wait 0.05", f"state {n}")), "click-on Reset",
            "click-on Play physics", "wait 0.1", "state played",
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        above = [
            places(run[str(n)])["ball"].z - FLOOR_METRES - TABLE_TOP_METRES - radius
            for n in range(1, pictures + 1)
        ]
        fell = [a - b for a, b in zip([height, *above], above)]
        landed = next((n for n in range(2, pictures + 1) if fell[n - 1] < fell[n - 2]), 0)
        check(
            f"{name}: it lands within one picture of {lands:.3f} s",
            abs(landed * SECONDS_PER_PICTURE - lands) <= SECONDS_PER_PICTURE,
            (landed * SECONDS_PER_PICTURE, above),
        )
        falling = [
            (n * SECONDS_PER_PICTURE, high)
            for n, high in enumerate(above, 1)
            if n * SECONDS_PER_PICTURE < lands - SECONDS_PER_PICTURE
        ]
        off = max(abs(high - (height - gravity * t * t / 2)) / (gravity * t * SECONDS_PER_STEP) for t, high in falling)
        check(f"{name}: until then it is never further from the formula than it falls in one step", off <= 1, off)
        check(f"{name}: it does not sink into the table", min(above) > -0.0005, min(above))
        t = physics_seconds(run["played"])
        high = places(run["played"])["ball"].z - FLOOR_METRES - TABLE_TOP_METRES - radius
        if t < lands:
            check.near(
                f"{name}: played, it is where the formula has it at that time",
                high,
                height - gravity * t * t / 2,
                gravity * t * SECONDS_PER_STEP,
            )


def ice_and_rubber(check, root, port):
    folder = make_folder(root, "ice", {})
    lean = 25
    slope = math.radians(lean)
    long, thick, block = 0.30, 0.02, 0.03
    lowest_of = lambda wide, high: wide / 2 * math.sin(slope) + high / 2 * math.cos(slope)
    plate_up = 0.15
    plate_middle = plate_up + lowest_of(long, thick)
    away = thick / 2 + block / 2 + 0.0001
    along = -0.08
    x = 0.12 + along * math.cos(slope) + away * math.sin(slope)
    up = plate_middle - along * math.sin(slope) + away * math.cos(slope) - lowest_of(block, block)
    write_scene(folder, "slope", [
        part_xml("plate", "box", (long, 0.2, thick), (0.12, 0.0, plate_up), (0, lean, 0), "Wood", anchored=True),
        part_xml("ice", "box", (block,) * 3, (x, -0.05, up), (0, lean, 0), "Ice"),
        part_xml("rubber", "box", (block,) * 3, (x, 0.05, up), (0, lean, 0), "Rubber"),
    ])
    run = simulate(folder, port, [
        *open_and_wait("slope"), "state start",
        *["step"] * 18, "wait 0.1", "state sliding",
        "click-on Play physics", "wait 1.5", "state later",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    start, sliding, later = (places(run[name]) for name in ("start", "sliding", "later"))
    t = physics_seconds(run["sliding"])
    rubs = math.sqrt(MATERIALS["Ice"][1] * MATERIALS["Wood"][1])
    wanted = EARTH_GRAVITY * (math.sin(slope) - rubs * math.cos(slope)) * t * t / 2
    check.near("ice slides as far as the formula says", sliding["ice"].distance_to(start["ice"]), wanted, 0.05 * wanted)
    check("... and off the plate", later["ice"].z < start["ice"].z - 0.1, (start["ice"], later["ice"]))
    check("rubber stays", later["rubber"].distance_to(start["rubber"]) < 0.001, (start["rubber"], later["rubber"]))
    check.equal("the plate has not moved at all", later["plate"], start["plate"])


def tall_box_tips(check, root, port):
    folder = make_folder(root, "tall", {})
    wide, high, thick = 0.02, 0.10, 0.02
    tips_at = math.degrees(math.atan(wide / high))
    parts = []
    for n, lean in enumerate((tips_at - 1, tips_at + 1)):
        slope = math.radians(lean)
        lowest_of = lambda across, tall: across / 2 * math.sin(slope) + tall / 2 * math.cos(slope)
        plate_up, y = 0.1, -0.1 + 0.2 * n
        away = thick / 2 + high / 2 + 0.0001
        up = plate_up + lowest_of(0.1, thick) + away * math.cos(slope) - lowest_of(wide, high)
        parts += [
            part_xml(f"plate-{n}", "box", (0.1, 0.1, thick), (0.2, y, plate_up), (0, lean, 0), "Rubber", anchored=True),
            part_xml(
                f"tall-{n}",
                "box",
                (wide, 0.04, high),
                (0.2 + away * math.sin(slope), y, up),
                (0, lean, 0),
                "Rubber",
            ),
        ]
    write_scene(folder, "tilted", parts)
    run = simulate(folder, port, [
        *open_and_wait("tilted"), "state start",
        "click-on Play physics", "wait 2.5", "state later",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    start, later = places(run["start"]), places(run["later"])
    check(
        f"one degree under {tips_at:.1f} it stands",
        (
            later["tall-0"].distance_to(start["tall-0"]) < 0.002
            and abs(later["tall-0"].lean_degrees() - start["tall-0"].lean_degrees()) < 0.5
        ),
        (later["tall-0"], later["tall-0"].lean_degrees()),
    )
    check(
        f"one degree over it tips",
        later["tall-1"].lean_degrees() > 60,
        (later["tall-1"], later["tall-1"].lean_degrees()),
    )


def anchored_in_the_air(check, root, port):
    folder = make_folder(root, "anchored", {})
    shelf_up, thick = 0.2, 0.02
    write_scene(folder, "shelf", [
        part_xml("shelf", "box", (0.12, 0.12, thick), (0.2, 0.18, shelf_up), anchored=True),
        part_xml("box", "box", (0.04,) * 3, (0.2, 0.18, 0.3), material="Metal"),
        part_xml("can", "cylinder", (0.03, 0.03, 0.05), (0.24, 0.22, 0.3)),
    ])
    run = simulate(folder, port, [
        *open_and_wait("shelf"), "state start",
        "click-on Play physics", "wait 2.5", "state later",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    start, later = places(run["start"]), places(run["later"])
    check.equal("the shelf is where it was, to the last digit", later["shelf"], start["shelf"])
    for name, high in (("box", 0.04), ("can", 0.05)):
        check.near(f"the {name} lies on it", later[name].z - FLOOR_METRES, shelf_up + thick + high / 2, 0.0005)


def stop_and_undo(check, root, port):
    folder = make_folder(root, "undo", {})
    run = simulate(folder, port, [
        "wait 0.2", *set_table(**LOW_LEGLESS_TABLE), *add_from_toolbox("Box", "Ball", "Cylinder"), "click-on box-1",
        *type_in("Part up", "20"), *set_material("Rubber"), *type_in("Turn about Y", "30"), *save_as("before"),
        "state before",
        "click-on Play physics", "wait 0.6", "state playing",
        *save_as("playing"), "state saved_playing",
        "click-on Pause physics", "wait 0.1", *save_as("paused"), "state paused",
        "click-on Reset", "wait 0.1", "state reset",
        *save_as("after"), "key cmd-z", "wait 0.1", "state undone",
        "key cmd-z", "wait 0.1", "state undone_twice",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    written = {
        name: (folder / "scenes" / name / "scene.xml").read_bytes()
        for name in ("before", "playing", "paused", "after")
    }
    check("things moved while it ran", "box-1" in moved_parts(run["before"], run["playing"]), run["playing"]["places"])
    for name in ("playing", "paused", "after"):
        check(
            f"the scene saved {name} is byte for byte the one from before Play",
            written[name] == written["before"],
            len(written[name]),
        )
        state = run["reset" if name == "after" else "saved_playing" if name == "playing" else name]
        check.equal(f"... and {name} there is nothing left to save", state["scene_unsaved"], "0")
    check(
        "Reset puts every part back, to the last digit",
        not moved_parts(run["before"], run["reset"]) and run["reset"]["parts"] == run["before"]["parts"],
        moved_parts(run["before"], run["reset"]),
    )
    check(
        "there are as many steps to undo as before",
        run["reset"]["undo_steps"] == run["before"]["undo_steps"] != "0",
        (run["before"]["undo_steps"], run["reset"]["undo_steps"]),
    )
    turned = lambda name: things(run[name])["box-1"].turns[1]
    check(
        "undo takes back the last edit",
        (turned("reset"), turned("undone")) == (30, 0) and materials(run["undone"])["box-1"].material == "Rubber",
        (turned("reset"), turned("undone")),
    )
    check(
        "... and then the one before",
        materials(run["undone_twice"])["box-1"].material != "Rubber",
        run["undone_twice"]["materials"],
    )


def a_change_resets_it(check, root, port):
    shelf = [
        part_xml("shelf", "box", (0.1, 0.1, 0.02), (0.2, 0.1, 0.2), anchored=True),
        part_xml("box", "box", (0.04,) * 3, (0.2, -0.1, 0.12)),
    ]
    tries = {
        "typing a place": type_in("Part X", "3"),
        "Anchor": ["click-on Anchor"],
        "Copy": ["click-on Copy"],
        "Delete": ["click-on Delete"],
        "Put down": ["click-on Put down"],
        "+ Box": ADD_BOX,
        "the delete key": ["key delete"],
        "a color": ["click-on Red"],
        "a material": ["click-on Material", "wait 0.1", "click-on Rubber"],
        "the mass": ["slide Mass 0.9"],
        "a tile of the Toolbox": ["click-on Toolbox", "wait 0.1", "click-on Ball", "key enter", "click-on Home"],
        "gravity": ["click-on Gravity like on", "wait 0.1", "click-on Moon"],
        "Undo": ["click-on Undo"],
        "cmd-z": ["key cmd-z"],
    }
    while_on = {"Anchor": ["click-on Anchored"]}
    only_when_off = ("typing a place", "Copy", "Delete", "Put down")
    modes = lambda name: ("off",) if name in only_when_off else ("off", "playing", "paused")
    kept = ("parts", "gravity", "materials", "undo_steps", "scene", "scene_unsaved")
    color_aside = lambda state, name: dict(
        state,
        parts=[part.split(":")[:5] for part in state["parts"].split("|")],
    ) if name in ("+ Box", "a tile of the Toolbox") else state
    for size in ((1280, 800), (900, 600)):
        folder = make_folder(root, f"changed-{size[0]}", {})
        write_scene(folder, "shelf", shelf)
        steps = [
            *open_and_wait("shelf"), "click-on box", "wait 0.1", *type_in("Part Y", "-9"), "wait 0.1", "state start",
        ]
        for name, tried in tries.items():
            back = type_in("Part Y", "-9") if name in ("Undo", "cmd-z") else ["click-on Undo"]
            for mode in modes(name):
                steps += [] if mode == "off" else ["click-on Play physics", "wait 0.25"]
                steps += ["click-on Pause physics", "wait 0.1"] if mode == "paused" else []
                steps += [
                    f"state {mode} before {name}",
                    *(tried if mode == "off" else while_on.get(name, tried)), "wait 0.1", f"state {mode} {name}",
                    *back, "wait 0.1", f"state {mode} after {name}",
                    "click-on box", "wait 0.1",
                ]
        steps += [
            step
            for page in ("Toolbox", "World", "View", "Home")
            for step in (
                f"click-on {page}", "click-on Play physics", "wait 0.1", f"state page {page}",
                "click-on Reset",
            )
        ]
        steps += [
            "click-on Workspace", "click-on Play physics", "wait 0.4", "dragpart shelf 60 -30", "wait 1.2",
            "state not_picked",
            "click-on shelf", "wait 0.1", "dragpart shelf 60 -30", "wait 1.2", "state picked",
            "key 3", "wait 0.8", "click-on View",
            "click-on Daylight", "wait 0.1", "key p", "wait 0.3", "state looked",
            "click-on Home", "click-on Reset", "wait 0.1", "state end",
            "quit",
        ]
        run = simulate(folder, port, steps, STUDIO_STYLE + ["--size", *size], timeout=240)
        check.ran_clean(run)
        what, start = f"{size[0]} x {size[1]}", run["start"]
        for name in tries:
            plain = color_aside(run[f"off {name}"], name)
            begun = color_aside(start, name)
            check(
                f"{what}: without physics {name} changes the world",
                any(plain[key] != begun[key] for key in kept if key != "undo_steps"),
                {key: plain[key] for key in kept},
            )
            if name in ("+ Box", "a tile of the Toolbox"):
                check(f"{what}: {name} adds one thing", len(plain["parts"]) == len(begun["parts"]) + 1, plain["parts"])
            for mode in modes(name)[1:]:
                before, state, after = (run[f"{mode}{when} {name}"] for when in (" before", "", " after"))
                state = color_aside(state, name)
                check(
                    f"{what}, {mode}: things had moved before {name}",
                    before["physics"] == mode and "box" in moved_parts(start, before),
                    before["physics"],
                )
                check(
                    f"{what}, {mode}: {name} resets it and does the same as without physics",
                    state["physics"] == "off" and all(state[key] == plain[key] for key in kept),
                    {key: (plain[key], state[key]) for key in kept if state[key] != plain[key]} or state["physics"],
                )
                check(
                    f"{what}, {mode}: ... and one step takes it back",
                    (
                        all(after[key] == start[key] for key in ("parts", "gravity", "materials"))
                        and not moved_parts(start, after)
                    ),
                    {key: (start[key], after[key]) for key in kept if after[key] != start[key]},
                )
        for mode in ("off", "playing", "paused"):
            at_it = [
                button
                for button in ("Grab", "Copy", "Delete", "Anchor", "Put down")
                if button in controls(run[f"{mode} before Anchor"])
            ]
            check.equal(
                f"{what}, {mode}: what stands beside the thing",
                at_it,
                ["Grab", "Copy", "Delete", "Anchor", "Put down"] if mode == "off" else ["Grab"],
            )
        for page in ("Home", "Toolbox", "World", "View"): check_tidy(check, f"{what}, {page}", run[f"page {page}"])
        check(
            f"{what}: a drag that begins on a thing that was not picked changes nothing",
            run["not_picked"]["physics"] == "playing" and run["not_picked"]["parts"] == start["parts"],
            (run["not_picked"]["physics"], run["not_picked"]["parts"]),
        )
        check(
            f"{what}: ... nor does one that begins on the thing that is picked",
            run["picked"]["physics"] == "playing" and run["picked"]["parts"] == start["parts"],
            (run["picked"]["physics"], run["picked"]["parts"]),
        )
        looked = run["looked"]
        check(
            f"{what}: the camera, the light and pictures leave it alone",
            (
                looked["physics"] == "playing"
                and looked["eye"] != start["eye"]
                and looked["light"] == "Daylight" != start["light"]
                and len(list((folder / "shots").glob("*.png"))) == 1
            ),
            (looked["physics"], looked["eye"], looked["light"]),
        )
        check(
            f"{what}: after Reset all is as it was",
            all(run["end"][key] == start[key] for key in (*kept, "places")),
            run["end"]["parts"],
        )


MOVES_NOTHING_WORDS = "While physics is on, nothing is moved by hand. Press Reset to move things, or Keep to go on from here."
FIELDS_THAT_MOVE = {
    "Part X": (-20, 40), "Part Y": (-30, 30), "Part up": (5, 40), "Part width": (2, 15), "Part depth": (2, 15),
    "Part height": (2, 15), "Turn about X": (-90, 90), "Turn about Y": (-90, 90), "Turn about Z": (-170, 170),
}


def moving_world(root, name: str) -> tuple:
    folder = make_folder(root, name, {})
    write_scene(folder, "moves", [
        part_xml("shelf", "box", (0.1, 0.1, 0.02), (0.25, 0.1, 0.2), anchored=True),
        part_xml("box", "box", (0.04,) * 3, (0.3, -0.1, 0.12)),
        part_xml("ball", "ball", (0.05,) * 3, (0.3, 0.02, 0.03)),
    ])
    return folder, open_and_wait("moves")


def nothing_is_moved_by_hand_meanwhile(check, root, port):
    folder, opened = moving_world(root, "moves")
    drag = lambda name: (name, [f"dragpart {name} 60 -30", "wait 1.2"])
    tries = {
        "dragging what is anchored": drag("shelf"),
        "dragging what is loose": drag("box"),
        **{f"typing {field}": ("shelf", type_in(field, str(high))) for field, (_, high) in FIELDS_THAT_MOVE.items()},
        "typing where the arm stands": ("SO-101", type_in("Part X", "3")),
        "typing how the arm is turned": ("SO-101", type_in("Turn about Z", "20")),
        "taking the tool Scale": ("shelf", ["click-on Scale"]),
        "taking the tool Rotate": ("shelf", ["click-on Rotate"]),
        "taking the tool Move": ("shelf", ["click-on Move"]),
    }
    begin = ["click-on Play physics", "wait-for physics playing 20", "wait 0.4"]
    steps = [*opened, "state start"]
    for mode in ("playing", "paused"):
        fresh = [*begin, *(["click-on Pause physics", "wait 0.1"] if mode == "paused" else [])]
        for name, (thing, tried) in tries.items():
            forgets_words = ["click-on Reset", "wait 0.1", *fresh] if name.startswith("dragging") else ["click-on Select"]
            steps += [
                *forgets_words, f"click-on {thing}", "wait 0.1", f"state {mode} before {name}",
                *tried, "wait 0.1", f"state {mode} {name}",
            ]
        steps += ["click-on Reset", "wait 0.1"]
    steps += [
        *begin, "click-on SO-101", "wait 0.1", "state arm_before", "slide Shoulder pan 0.7", *WAIT_UNTIL_ARM_ARRIVES,
        "state arm_slid", "dragball 40 -20", "wait 0.3", WAIT_UNTIL_BALL_LET_GO, *WAIT_UNTIL_ARM_ARRIVES,
        "state arm_pulled",
        "click-on Pause physics", "wait 0.1", "slide Shoulder pan 0.3", "wait 0.5", "state arm_paused",
        "click-on Play physics", "wait 1.5", "state arm_after_pause",
        "click-on Reset", "wait 0.1", "click-on shelf", "wait 0.1", *type_in("Part X", "10"), "wait 0.1", "state after_reset",
        *begin, "wait 1", "click-on Keep", "wait 0.2", "state kept", "click-on box", "wait 0.1",
        *type_in("Part Y", "-20"), "wait 0.1", "state after_keep",
        *begin, "click-on Reset", "wait 0.1", "click-on shelf", "wait 0.1", "state before_a_drag",
        "dragpart shelf 80 -40", "wait 1.6", "state whole_drag", "click-on Undo", "wait 0.1", "dragpart shelf 80 -40", "wait 0.5", "key space", "wait-for physics playing 20", "wait 0.2", "state begun_in_a_drag",
        "wait 1.2", "state after_the_drag",
        "quit",
    ]
    run = simulate(folder, port, steps, STUDIO_STYLE, timeout=240)
    check.ran_clean(run)
    start = run["start"]
    for mode in ("playing", "paused"):
        for name in tries:
            before, after = run[f"{mode} before {name}"], run[f"{mode} {name}"]
            went_on = physics_seconds(after) - physics_seconds(before)
            check(
                f"{mode}, {name}: physics is as before",
                after["physics"] == mode and (went_on > 0 if mode == "playing" else went_on == 0),
                (after["physics"], went_on),
            )
            check(
                f"{mode}, {name}: ... nothing has another place, angle or size, and there is nothing to undo",
                (after["parts"], after["undo_steps"]) == (start["parts"], start["undo_steps"]),
                after["parts"],
            )
            check(f"{mode}, {name}: ... and there is no handle to pull", after["handles"] == "", after["handles"])
            if mode == "paused":
                check(f"{mode}, {name}: ... or jumps back", not moved_parts(before, after), moved_parts(before, after))
            check(
                f"{mode}, {name}: ... and it says what helps",
                before["status"] != after["status"] == MOVES_NOTHING_WORDS,
                (before["status"], after["status"]),
            )
    poses = [numbers(run[name], "chosen_pose") for name in ("arm_before", "arm_slid", "arm_pulled")]
    check(
        "the slider and the ball move the arm while physics plays",
        (
            all(run[name]["physics"] == "playing" for name in ("arm_before", "arm_slid", "arm_pulled"))
            and abs(poses[1][0] - poses[0][0]) > 0.1
            and max(abs(a - b) for a, b in zip(poses[2][1:5], poses[1][1:5])) > 0.02
        ),
        poses,
    )
    pan = lambda name: numbers(run[name], "chosen_pose")[0]
    check(
        "a slider moved during a pause resets nothing, and the arm goes there after Play",
        (
            run["arm_paused"]["physics"] == "paused"
            and run["arm_after_pause"]["physics"] == "playing"
            and (pan("arm_after_pause") - pan("arm_paused")) * (pan("arm_slid") - pan("arm_before")) < 0
            and abs(pan("arm_after_pause") - pan("arm_paused")) > 0.1
        ),
        [(run[name]["physics"], run[name]["chosen_pose"]) for name in ("arm_paused", "arm_after_pause")],
    )
    check.near("after Reset the same field moves it", things(run["after_reset"])["shelf"].place[0], 10, 0.01)
    check(
        "after Keep too, from where it had fallen",
        (
            things(run["kept"])["box"].place[2] < things(start)["box"].place[2] - 1
            and abs(things(run["after_keep"])["box"].place[1] + 20) < 0.01
        ),
        (things(run["kept"])["box"].place, things(run["after_keep"])["box"].place),
    )
    shelf_at = lambda name: things(run[name])["shelf"].place
    gone = lambda name: math.dist(shelf_at(name), shelf_at("before_a_drag"))
    check(
        "a drag that was under way when Play was pressed ends there, short of where it would have gone",
        (
            run["after_the_drag"]["physics"] == "playing"
            and run["after_the_drag"]["parts"] == run["begun_in_a_drag"]["parts"]
            and 0.5 < gone("after_the_drag") < gone("whole_drag") - 0.5
        ),
        (run["after_the_drag"]["physics"], gone("after_the_drag"), gone("whole_drag")),
    )


def random_moves_change_nothing(check, root, port):
    tries = 25
    for seed in (1, 2, 3):
        chance = random.Random(seed)
        folder, opened = moving_world(root, f"random-moves-{seed}")
        steps, tried, is_playing = [*opened, "state start", "click-on Play physics", "wait-for physics playing 20"], [], True
        for n in range(tries):
            is_pressed = chance.random() < 0.3
            if is_pressed:
                steps += ["click-on " + ("Pause physics" if is_playing else "Play physics"), "wait 0.1"]
                is_playing = not is_playing
            thing = chance.choice(("shelf", "box", "ball", "SO-101"))
            if thing != "SO-101" and chance.random() < 0.4:
                step = f"dragpart {thing} {chance.randint(-150, 150)} {chance.randint(-100, 100)}"
                doing = [step, "wait 1.2"]
            else:
                fields = [field for field in FIELDS_THAT_MOVE if thing != "SO-101" or field.startswith(("Part X", "Part Y", "Turn"))]
                field = chance.choice(fields)
                doing = type_in(field, f"{chance.uniform(*FIELDS_THAT_MOVE[field]):.1f}")
            tried.append((thing, doing, is_playing, is_pressed))
            steps += [f"click-on {thing}", "wait 0.1", *doing, "wait 0.1", f"state {n}"]
        run = simulate(folder, port, [*steps, "quit"], STUDIO_STYLE, timeout=240)
        check.ran_clean(run)
        states = [run[str(n)] for n in range(tries)]
        for n, state in enumerate(states):
            went_on = physics_seconds(state) - (physics_seconds(states[n - 1]) if n else 0)
            is_playing, is_pressed = tried[n][2:]
            check(
                f"seed {seed}, try {n}: nothing was changed, and time went on or stood",
                (
                    state["parts"] == run["start"]["parts"]
                    and state["physics"] == ("playing" if is_playing else "paused")
                    and (went_on > 0 if is_playing or is_pressed else went_on == 0)
                ),
                (tried[n], state["physics"], went_on),
            )


def beside_a_recording(check, root, port):
    folder = make_folder(root, "recording", {"wave": wave_samples(20)})
    write_scene(folder, "drop", [part_xml("box", "box", (0.04,) * 3, (0.2, 0.1, 0.4))])
    move_recordings_to_world(folder, "drop")
    for size in ((1280, 800), (900, 600)):
        run = simulate(folder, port, [
            *open_and_wait("drop"), *PICK_ARM, *play_recording("wave"), "state start",
            "click-on Play physics", "wait 0.5",
            *(
                step
                for page in ("Toolbox", "World", "Home")
                for step in (f"click-on {page}", "wait 0.1", f"state {page}")
            ),
            "click-on Pause physics", "wait 0.1", "state paused",
            "wait 0.5", "state paused_later",
            "click-on Play physics", "wait 0.5", "state goes_on",
            "click-on Reset", "wait 0.1", "state reset",
            "quit",
        ], STUDIO_STYLE + ["--size", *size])
        check.ran_clean(run)
        what, at = f"{size[0]} x {size[1]}", lambda name: number(run[name], "jobs_at")
        for page in ("Home", "Toolbox", "World", "paused"):
            words = [text.words for text in menu_texts(run[page])]
            check(
                f"{what}, {page}: both are at work, and one Reset is there for both",
                (
                    run[page]["jobs_on"] == "1"
                    and run[page]["physics"] == ("paused" if page == "paused" else "playing")
                    and words.count("Reset") == 1
                    and "Stop" not in words
                ),
                words[:12],
            )
            check_tidy(check, f"{what}, {page}", run[page])
        check(f"{what}: it says what plays", run["Home"]["following"].startswith("Playing "), run["Home"]["following"])
        check(
            f"{what}: Pause holds the recording and the things",
            at("paused") == at("paused_later") > 0.5 and not moved_parts(run["paused"], run["paused_later"]),
            (at("paused"), at("paused_later")),
        )
        check(
            f"{what}: Play goes on with both",
            at("goes_on") > at("paused") + 0.3 and run["goes_on"]["physics"] == "playing",
            (at("paused"), at("goes_on")),
        )
        check(
            f"{what}: Reset ends both and puts all back",
            (
                (run["reset"]["physics"], run["reset"]["jobs_on"]) == ("off", "0")
                and not moved_parts(run["start"], run["reset"])
                and run["reset"]["arm_pose"] == run["start"]["arm_pose"]
            ),
            (run["reset"]["physics"], run["reset"]["jobs_on"]),
        )


HEAP_XML = [
    part_xml(
        f"heap-{n}",
        shape,
        size,
        (0.14 + 0.013 * (n % 3), -0.06 + 0.011 * (n % 4), 0.06 + 0.055 * n),
        (11 * n, 17 * n, 23 * n),
        material,
    )
    for n, (shape, size, material) in enumerate(
        [
            ("box", (0.04, 0.04, 0.04), "Wood"),
            ("cylinder", (0.03, 0.03, 0.05), "Plastic"),
            ("box", (0.06, 0.03, 0.02), "Metal"),
            ("ball", (0.03,) * 3, "Rubber"),
            ("box", (0.03, 0.05, 0.03), "Rubber"),
            ("box", (0.05, 0.05, 0.02), "Wood"),
            ("box", (0.04, 0.04, 0.04), "Ice"),
            ("box", (0.05, 0.02, 0.04), "Plastic"),
        ]
    )
]


def the_same_end(check, root, port):
    folder = make_folder(root, "same", {})
    write_scene(folder, "heap", HEAP_XML)
    ends = {}
    for name, speed, first, wait in (
        ("once", "1×", [], 14),
        ("again", "1×", ["click-on Play physics", "wait 1", "click-on Reset"], 14),
        ("at half the speed", "½×", [], 28),
    ):
        run = simulate(folder, port, [
            *open_and_wait("heap"), "state start",
            "click-on Speed", f"click-on {speed}", *first, "click-on Play physics", f"wait {wait}", "state a",
            "wait 0.3", "state b",
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        check(
            f"{name}: all has come to rest",
            not moved_parts(run["a"], run["b"]) and physics_seconds(run["b"]) > physics_seconds(run["a"]) > 8,
            (moved_parts(run["a"], run["b"]), physics_seconds(run["a"])),
        )
        check(
            f"{name}: ... after it fell",
            len(moved_parts(run["start"], run["a"])) == len(HEAP_XML),
            moved_parts(run["start"], run["a"]),
        )
        ends[name] = run["a"]
    for name in ("again", "at half the speed"):
        check(
            f"{name} it ends as it did once",
            not moved_parts(ends["once"], ends[name]),
            moved_parts(ends["once"], ends[name]),
        )


def sharp_at_rest(check, root, port):
    folder = make_folder(root, "sharp", {})
    write_scene(folder, "few", [
        part_xml("a", "box", (0.05,) * 3, (0.2, 0.0, 0.8), (10, 0, 0), "Wood"),
        part_xml("b", "cylinder", (0.04, 0.04, 0.05), (0.2, 0.12, 0.8)),
    ])
    run = simulate(folder, port, [
        *open_and_wait("few"), "wait-for traced done 60", "click-on Play physics", "wait 0.05", "state falling",
        "wait 3", "wait-for traced done 60", "state rest",
        "wait 0.5", "state still",
        "quit",
    ], ["--trace-samples", 24], timeout=200)
    check.ran_clean(run)
    check.equal("while things fall the picture is of the moment", run["falling"]["traced"], "moving")
    check(
        "once all is at rest it gets finished",
        run["rest"]["traced"] == "done" == run["still"]["traced"],
        (run["rest"]["traced"], run["still"]["traced"]),
    )
    check(
        "... and stays, while the clock goes on",
        (
            run["rest"]["traces_started"] == run["still"]["traces_started"]
            and physics_seconds(run["still"]) > physics_seconds(run["rest"])
            and run["still"]["physics"] == "playing"
        ),
        (run["rest"]["traces_started"], run["still"]["traces_started"]),
    )


def write_stl(file: pathlib.Path, boxes: list) -> None:
    triangles = []
    for low, high in boxes:
        corner = lambda n: tuple((low, high)[n >> axis & 1][axis] for axis in range(3))
        for a, b, c, d in ((0, 4, 6, 2), (1, 3, 7, 5), (0, 1, 5, 4), (2, 6, 7, 3), (0, 2, 3, 1), (4, 5, 7, 6)):
            triangles += [(corner(a), corner(b), corner(c)), (corner(a), corner(c), corner(d))]
    file.write_bytes(
        bytes(80)
        + struct.pack("<I", len(triangles))
        + b"".join(
            struct.pack("<12fH", 0, 0, 0, *(number for point in triangle for number in point), 0)
            for triangle in triangles
        )
    )


L_SIZE, L_THICKNESS = (0.08, 0.03, 0.08), 0.02
L_BOXES = [
    ((-0.04, -0.015, -0.04), (0.04, 0.015, -0.04 + L_THICKNESS)),
    ((-0.04, -0.015, -0.04 + L_THICKNESS), (-0.04 + L_THICKNESS, 0.015, 0.04)),
]
LONG_ARM_AREA, SHORT_ARM_AREA = 0.0016, 0.0012
L_CENTRE_OF_MASS = -0.04 + (LONG_ARM_AREA * 0.04 + SHORT_ARM_AREA * 0.01) / (LONG_ARM_AREA + SHORT_ARM_AREA)
SQUARE_AREA, MISSING_TRIANGLE_AREA = 0.0064, 0.0018
L_HULL_CENTRE = -0.04 + (SQUARE_AREA * 0.04 - MISSING_TRIANGLE_AREA * 0.06) / (SQUARE_AREA - MISSING_TRIANGLE_AREA)


def l_at_the_edge(check, root, port):
    folder = make_folder(root, "edge", {})
    edge = 0.09 + 0.26
    between = (L_CENTRE_OF_MASS + L_HULL_CENTRE) / 2
    write_scene(folder, "edge", [
        part_xml("stays", "stl", L_SIZE, (edge - between, -0.08, TABLE_TOP_METRES), material="Rubber", file="l.stl"),
        part_xml("tips", "stl", L_SIZE, (edge + between, 0.08, TABLE_TOP_METRES), (0, 0, 180), "Rubber", file="l.stl"),
    ])
    write_stl(folder / "scenes" / "edge" / "l.stl", L_BOXES)
    run = simulate(folder, port, [
        *open_and_wait("edge"), "state start",
        "click-on Play physics", "wait 2", "state later",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    start, later = places(run["start"]), places(run["later"])
    past = {
        name: tuple(start[name].of(at, 0, 0)[0] - edge for at in (L_CENTRE_OF_MASS, L_HULL_CENTRE))
        for name in ("stays", "tips")
    }
    check(
        "the two centers are on different sides of the edge",
        past["stays"][0] < -0.002 and past["stays"][1] > 0.002 and past["tips"][0] > 0.002 and past["tips"][1] < -0.002,
        past,
    )
    check(
        "with its own center over the table it stays",
        later["stays"].distance_to(start["stays"]) < 0.001,
        (start["stays"], later["stays"]),
    )
    check("with its own center past the edge it falls", later["tips"].z < FLOOR_METRES + 0.05, later["tips"])


def thrown_l(check, root, port):
    folder = make_folder(root, "thrown", {})
    write_scene(folder, "thrown", [
        part_xml("peg", "box", (0.02, 0.1, 0.02), (0.2, 0.0, 1.0), anchored=True),
        part_xml("l", "stl", L_SIZE, (0.17, 0.0, 1.2), material="Rubber", file="l.stl"),
    ])
    write_stl(folder / "scenes" / "thrown" / "l.stl", L_BOXES)
    pictures = 35
    run = simulate(folder, port, [
        *open_and_wait("thrown"),
        *(step for n in range(1, pictures + 1) for step in ("step", "wait 0.05", f"state {n}")),
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    flight = [places(run[str(n)])["l"] for n in range(pictures - 10, pictures + 1)]
    check(
        "it flies free by then, under the peg and above the table",
        all(FLOOR_METRES + TABLE_TOP_METRES + 0.06 < at.z < FLOOR_METRES + 1.0 - 0.06 for at in flight),
        flight,
    )
    turned = [math.dist(a.rows[0], b.rows[0]) for a, b in zip(flight, flight[1:])]
    check("... and turns", min(turned) > 0.1, turned)

    def off_the_parabola(centre: float) -> float:
        way = [at.of(centre, 0, centre) for at in flight]
        falls = (0, 0, -EARTH_GRAVITY * SECONDS_PER_PICTURE ** 2)
        return max(math.dist([p - 2 * q + r for p, q, r in zip(*three)], falls) for three in zip(way, way[1:], way[2:]))

    check(
        "its own center of mass falls as a point would",
        off_the_parabola(L_CENTRE_OF_MASS) < 1e-6,
        off_the_parabola(L_CENTRE_OF_MASS),
    )
    check(
        "... and the center of its hull swings around it",
        off_the_parabola(L_HULL_CENTRE) > 1e-5,
        off_the_parabola(L_HULL_CENTRE),
    )


def box_from_a_file(check, root, port):
    folder = make_folder(root, "file-box", {})
    looks = {
        "plain": ((0.04, 0.03, 0.05), (0, 0, 0), 0.03),
        "stretched": ((0.09, 0.02, 0.04), (0, 0, 0), 0.03),
        "turned": ((0.03, 0.05, 0.08), (0, 24, 10), 0.03),
    }
    parts = [
        part_xml(
            f"{name} {shape}",
            shape,
            size,
            (0.30 - 0.12 * n, y, up),
            turn,
            "Wood",
            file="box.stl" if shape == "stl" else None,
        )
        for n, (name, (size, turn, up)) in enumerate(looks.items())
        for shape, y in (("box", -0.1), ("stl", 0.1))
    ]
    write_scene(folder, "boxes", parts)
    write_stl(folder / "scenes" / "boxes" / "box.stl", [((-0.02, -0.015, -0.025), (0.02, 0.015, 0.025))])
    run = simulate(folder, port, [
        *open_and_wait("boxes"), "state start",
        *["step"] * 12, "wait 0.1", "state falling",
        "click-on Play physics", "wait 2", "state later",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    weights = {name: made.mass for name, made in materials(run["start"]).items()}
    for name in looks:
        check.near(f"{name}: it weighs the same", weights[f"{name} stl"] / weights[f"{name} box"], 1, 1e-5)
        for when in ("falling", "later"):
            at = places(run[when])
            plain, file = at[f"{name} box"], at[f"{name} stl"]
            apart = math.dist((plain.x, plain.y + 0.2, plain.z), (file.x, file.y, file.z))
            check(
                f"{name}, {when}: it is where the plain box is",
                apart < 0.001 and max(math.dist(a, b) for a, b in zip(plain.rows, file.rows)) < 0.02,
                (plain, file, apart),
            )
    check(
        "the turned ones fell over",
        all(
            places(run["later"])[f"turned {shape}"].distance_to(places(run["start"])[f"turned {shape}"]) > 0.005
            for shape in ("box", "stl")
        ),
        places(run["later"]),
    )


def ball_into_a_cup(check, root, port):
    folder = make_folder(root, "cup", {})
    wall, radius = 0.0025, 0.02
    run = simulate(folder, port, [
        "wait 0.2", *set_table(**LOW_LEGLESS_TABLE), *add_from_toolbox("Cup", "Ball", "Bin", "Ball"), "click-on cup-1",
        *type_in("Part X", "25"), *type_in("Part Y", "-12"), "click-on bin-1", *type_in("Part X", "10"),
        *type_in("Part Y", "-14"), *type_in("Part height", "7"), *set_material("Wood"),
        *(
            step
            for ball, x, y in (("ball-1", "25.5", "-12.3"), ("ball-2", "12", "-13"))
            for step in (f"click-on {ball}", *type_in("Part up", "20"), *type_in("Part X", x), *type_in("Part Y", y))
        ),
        "wait 0.1", "state above",
        "click-on Play physics", "wait 0.05", "state begun",
        "wait 2", "state fallen",
        "shot fallen", "click-on Reset", "wait 0.1", "state reset",
        "click-on ball-1", "click-on Put down", "click-on ball-2", "click-on Put down", "wait 0.1", "state put_in",
        *save_as("cups"), "click-on Play physics", "wait 1", "state at_rest",
        "click-on Reset", "wait 0.1", *NEW_WORLD, "wait 0.2", "state new",
        *open_and_wait("cups"), "state opened",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    shapes = {name: thing.shape for name, thing in things(run["above"]).items()}
    check("the Toolbox gives a cup and a bin", (shapes["cup-1"], shapes["bin-1"]) == ("cup", "bin"), shapes)
    check.equal("Play begins at once", run["begun"]["physics"], "playing")
    for ball, vessel in (("ball-1", "cup-1"), ("ball-2", "bin-1")):
        size = [side / 100 for side in things(run["above"])[vessel].size]
        for name in ("fallen", "put_in", "at_rest"):
            now, around = places(run[name])[ball], places(run[name])[vessel]
            check.near(
                f"{name}: {ball} is on the floor of {vessel}",
                now.z - (around.z - size[2] / 2),
                wall + radius,
                0.0005,
            )
            check(
                f"... and between its walls",
                (
                    abs(now.x - around.x) < size[0] / 2 - wall - radius + 0.0005
                    and abs(now.y - around.y) < size[1] / 2 - wall - radius + 0.0005
                ),
                (now, around),
            )
        check(
            f"{vessel} does not go anywhere",
            places(run["fallen"])[vessel].distance_to(places(run["above"])[vessel]) < 0.0005,
            (places(run["above"])[vessel], places(run["fallen"])[vessel]),
        )
        check(
            f"what was put into {vessel} stays as it was put",
            places(run["at_rest"])[ball].distance_to(places(run["put_in"])[ball]) < 0.0005,
            (places(run["put_in"])[ball], places(run["at_rest"])[ball]),
        )
    check(
        "Reset puts all of them back, to the last digit",
        not moved_parts(run["above"], run["reset"]) and run["reset"]["parts"] == run["above"]["parts"],
        moved_parts(run["above"], run["reset"]),
    )
    check(
        "nothing is said to be inside something else",
        (
            not any(run[name]["inside_each_other"] for name in ("above", "put_in", "opened"))
            and run["put_in"]["status_is_warning"] == "0"
        ),
        (run["put_in"]["inside_each_other"], run["put_in"]["status"]),
    )
    check(
        "a saved scene has them again",
        (
            "cup-1" not in things(run["new"])
            and all(run["opened"][key] == run["put_in"][key] for key in ("parts", "materials", "places"))
        ),
        (run["opened"]["parts"], run["put_in"]["parts"]),
    )


def copy_centred_stl(source: pathlib.Path, target: pathlib.Path) -> tuple:
    data = source.read_bytes()
    triangles = list(struct.iter_unpack("<12fH", data[84:]))
    ends = [
        (
            min(t[k] for t in triangles for k in (3 + axis, 6 + axis, 9 + axis)),
            max(t[k] for t in triangles for k in (3 + axis, 6 + axis, 9 + axis)),
        )
        for axis in range(3)
    ]
    middle = [(low + high) / 2 for low, high in ends] * 3
    target.write_bytes(
        data[:84]
        + b"".join(struct.pack("<12fH", *t[:3], *(at - off for at, off in zip(t[3:12], middle)), 0) for t in triangles)
    )
    return tuple(high - low for low, high in ends)


def waits_for_big_files(check, root, port):
    folder = make_folder(root, "waits", {})
    scene = folder / "scenes" / "files"
    scene.mkdir(parents=True)
    names = (
        "under_arm_so101_v1", "upper_arm_so101_v1", "moving_jaw_so101_v1", "base_so101_v2", "wrist_roll_pitch_so101_v2",
    )
    sizes = [
        copy_centred_stl(HERE / "model" / "assets" / f"{name}.stl", scene / f"{n}.stl")
        for n, name in enumerate(names)
    ]
    write_scene(folder, "files", [
        part_xml(f"file-{n}", "stl", size, (0.3 - 0.15 * n, 0.45, 0.2), file=f"{n}.stl")
        for n, size in enumerate(sizes)
    ])
    run = simulate(folder, port, [
        *open_and_wait("files"), *ADD_BOX, "click-on file-0", "wait 0.1", "click-on Appearance", "click-on Transform",
        "wait 0.1", "state opened",
        "click-on Play physics", "wait 0.1", "state waiting",
        "wait 1", "state waiting_on",
        "key delete", "wait 0.1", "state changed",
        "click-on Undo", "wait 0.1", "click-on Play physics", "wait 0.1", "close", "wait 0.2", "state leaving",
        "click-on Cancel", "wait 0.1", "state stays",
        "click-on Cancel Play", "wait 0.1", "state called_off",
        "quit",
    ], STUDIO_STYLE, timeout=200)
    check.ran_clean(run)
    dropped = simulate(folder, port, [
        *open_and_wait("files"), f"drop {scene / '0.stl'}|{scene / '1.stl'}", "wait 0.1", "click-on Play physics",
        "wait 0.1", "state files",
        "click-on Cancel", "wait 0.1", "state no_files",
        "quit",
    ], STUDIO_STYLE, timeout=200)
    check.ran_clean(dropped)
    run.states.update(dropped.states)
    waited = simulate(folder, port, [
        *open_and_wait("files"), "click-on Play physics", "wait 0.05", "state waiting_again",
        "wait-for physics playing 90", "state begun",
        "wait 1", "state later",
        "click-on Reset", "wait 0.1", "click-on file-0", "wait 0.1", "wheel 1000 600 -400", "wait 0.2", "state ready",
        "wait 1", "state ready_on",
        "click-on Play physics", "wait 0.05", "state again",
        "quit",
    ], STUDIO_STYLE, timeout=200)
    check.ran_clean(waited)
    opened, waiting, begun = run["opened"], run["waiting"], waited["begun"]
    says = lambda name, words, of=run: words in " ".join(text.words for text in menu_texts(of[name]))
    check(
        "right after opening the pieces are not there yet, and the part says so",
        opened["pieces"].count("|") < 4 and says("opened", "Where it is hollow is still being worked out."),
        (opened["pieces"], menu_texts(opened)[-12:]),
    )
    cancels = lambda name: sorted(text.words for text in menu_texts(run[name]) if "Cancel" in text.words)
    check(
        "Play waits, says for what, and its button calls that off",
        (
            waiting["physics"] == "waiting"
            and says("waiting", "is hollow. Physics begins by itself then.")
            and cancels("waiting") == ["Cancel"]
            and not moved_parts(opened, waiting)
        ),
        (waiting["physics"], menu_texts(waiting)[:8]),
    )
    check_tidy(check, "while it waits", waiting)
    check(
        "... a change calls it off too, and is made",
        run["changed"]["physics"] == "off" and set(things(opened)) - set(things(run["changed"])) == {"file-0"},
        (run["changed"]["physics"], run["changed"]["parts"]),
    )
    for name, after, what, there in (
        ("leaving", "stays", "whether to leave", ["Cancel"]),
        ("files", "no_files", "what files are", ["Cancel", "Cancel Play"]),
    ):
        check(
            f"while it asks {what} too, what cancels it is not taken for the other",
            run[name]["physics"] == "waiting" and cancels(name) == there,
            cancels(name),
        )
        check_tidy(check, f"while it asks {what} too", run[name])
        check(
            "... and Cancel is for the question",
            run[after]["physics"] == "waiting" and cancels(after) == ["Cancel"],
            (run[after]["physics"], cancels(after)),
        )
    check(
        "called off, all is as before",
        (
            run["called_off"]["physics"] == "off"
            and run["called_off"]["parts"] == opened["parts"]
            and not moved_parts(opened, run["called_off"])
        ),
        run["called_off"]["physics"],
    )
    check(
        "once the pieces are there it begins by itself",
        (
            waited["waiting_again"]["physics"] == "waiting"
            and begun["pieces"].count("|") == 4
            and physics_seconds(begun) < 0.3
        ),
        (waited["waiting_again"]["physics"], begun["pieces"], physics_seconds(begun)),
    )
    counts = [int(text.split(":")[1]) for text in begun["pieces"].split("|")]
    check("... with 40 pieces at most", max(counts) <= 40 and min(counts) > 1, counts)
    check(
        "... and all fall",
        len(moved_parts(waited["waiting_again"], waited["later"])) >= 5,
        moved_parts(waited["waiting_again"], waited["later"]),
    )
    check(
        "a part says how far its hollows are off",
        says("ready", "mm beside what you see.", waited),
        menu_texts(waited["ready"])[-12:],
    )
    check.equal("the next time it begins at once", waited["again"]["physics"], "playing")
    pictures = {
        name: difference(of[a], of[b], "frames") / difference(of[a], of[b])
        for name, of, a, b in (("while it waits", run, "waiting", "waiting_on"), ("later", waited, "ready", "ready_on"))
    }
    check(
        "the window does not stand still while it waits",
        pictures["while it waits"] > 0.5 * pictures["later"],
        pictures,
    )


def standing_robot(check, root, port):
    folder = make_folder(root, "robot", {})
    robot = (
        '<part name="other" shape="so101" x="0" y="0.6" up="0" turn_x="0" turn_y="0" turn_z="0" '
        'follows_arm="false" joints="0 0 0 0 0 0 0"/>'
    )
    above = lambda name, y: part_xml(name, "box", (0.12, 0.12, 0.02), (0.0, y, 0.5), material="Wood")
    write_scene(folder, "robot", [robot, above("on the other", 0.6), above("on the arm", 0.0)])
    run = simulate(folder, port, [
        *open_and_wait("robot"), "state start",
        "click-on Play physics", "wait 3", "state later",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    start, later = places(run["start"]), places(run["later"])
    check.equal("the robot has not moved", later["other"], start["other"])
    aside = {
        name: math.hypot(later[name].x - start[name].x, later[name].y - start[name].y)
        for name in ("on the other", "on the arm")
    }
    check("a plate that falls on it is turned aside", aside["on the other"] > 0.1, (aside, later["on the other"]))
    check("so is one that falls on the arm", aside["on the arm"] > 0.05, (aside, later["on the arm"]))
    sag = [
        abs(math.degrees(a - b))
        for a, b in zip(numbers(run["later"], "arm_pose")[:5], numbers(run["later"], "led_pose"))
    ]
    check("... which stays up", 0.3 < max(sag) < 3, sag)


def without_the_arm(check, root, port):
    folder = make_folder(root, "no-arm", {})
    radius = 0.02
    ball = part_xml("ball", "ball", (2 * radius,) * 3, (0.0, 0.0, 0.3))
    heap = [
        part_xml(f"box-{n}", "box", (0.04,) * 3, (0.2 + 0.005 * n, -0.1, 0.03 + 0.05 * n), material="Wood")
        for n in range(3)
    ]
    write_scene(folder, "with", [*heap])
    write_scene(folder, "without", [ball, *heap], usual=(TABLE_XML,))
    write_scene(folder, "nothing", [], usual=())
    play = ["click-on Play physics", "wait 2"]
    run = simulate(folder, port, [
        *open_and_wait("without"), "state start",
        *play, "state later",
        "click-on Workspace", "wait 0.1", "click-on Add SO-101", "wait 0.1", "state added",
        "click-on Undo", "wait 0.1", "state reset",
        *open_and_wait("with"), *DELETE_ARM, "state deleted",
        *play, "state deleted_later",
        "key cmd-z", "wait 0.1", "state undone",
        *play, "state undone_later",
        "click-on Reset", *open_and_wait("nothing"), "state empty",
        *play, "state empty_later",
        "click-on Reset", "wait 0.1", "state empty_reset",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    start, later = places(run["start"]), places(run["later"])
    check.near(
        "a ball that is let go where the arm stood lands on the table",
        later["ball"].z - FLOOR_METRES,
        TABLE_TOP_METRES + radius,
        0.001,
    )
    check(
        "... and the boxes on the table, one on the other",
        all(
            TABLE_TOP_METRES < later[f"box-{n}"].z - FLOOR_METRES < start[f"box-{n}"].z - FLOOR_METRES + 0.001
            for n in range(3)
        ),
        later,
    )
    check(
        "while it plays the arm can be added, which resets it",
        (
            arms_that_follow(run["added"]) == ["SO-101"]
            and run["added"]["physics"] == "off"
            and all(places(run["added"])[name] == start[name] for name in start)
        ),
        (run["added"]["parts"], run["added"]["physics"]),
    )
    check(
        "... and undone all is back",
        places(run["reset"]) == start and arms_that_follow(run["reset"]) == [],
        run["reset"]["places"],
    )
    check(
        "after the arm is deleted physics plays as well",
        (
            run["deleted_later"]["physics"] == "playing"
            and physics_seconds(run["deleted_later"]) > 1
            and "SO-101" not in places(run["deleted_later"])
        ),
        run["deleted_later"]["places"],
    )
    check(
        "while it plays one Undo brings it back, after a Reset",
        arms_that_follow(run["undone"]) == ["SO-101"] and run["undone"]["physics"] == "off",
        (run["undone"]["parts"], run["undone"]["physics"]),
    )
    check(
        "... and its motors hold it again",
        (
            max(abs(load) for load in numbers(run["undone_later"], "motor_loads")) > 1
            and not numbers(run["deleted_later"], "motor_loads")
        ),
        run["undone_later"]["motor_loads"],
    )
    check(
        "with nothing in the scene the clock goes all the same",
        (
            run["empty"]["parts"] == ""
            and physics_seconds(run["empty_later"]) > 1
            and run["empty_reset"]["physics"] == "off"
        ),
        (run["empty"]["parts"], run["empty_later"]["physics_seconds"]),
    )


def parts_inside_each_other(check, root, port):
    folder = make_folder(root, "inside", {})
    inside = [
        part_xml("a", "box", (0.05,) * 3, (0.18, 0.0, 0.03)),
        part_xml("b", "box", (0.05,) * 3, (0.20, 0.01, 0.04)),
        part_xml("in the table", "box", (0.04,) * 3, (0.2, 0.12, 0.01), material="Metal"),
        part_xml("c", "ball", (0.05,) * 3, (0.2, -0.12, 0.03)),
        part_xml("d", "ball", (0.05,) * 3, (0.2, -0.12, 0.03)),
        part_xml("under the floor", "box", (0.04,) * 3, (0.6, 0.3, 0.0), (45, 0, 0)),
    ]
    write_scene(folder, "inside", inside)
    run = simulate(folder, port, [
        *open_and_wait("inside"), "state start",
        "click-on Play physics", *(step for n in range(8) for step in ("wait 0.05", f"state {n}")), "wait 2",
        "state end",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    start = places(run["start"])
    states = [run[str(n)] for n in range(8)] + [run["end"]]
    for name in ("a", "b", "in the table", "c", "d", "under the floor"):
        way = [places(state)[name].distance_to(start[name]) for state in states]
        highest = max(places(state)[name].z - start[name].z for state in states)
        check(f"{name} is not thrown", max(way) < 0.15 and highest < 0.0505, (way, highest))
    fastest = max(
        places(b)[name].distance_to(places(a)[name]) / difference(a, b, "physics_seconds")
        for a, b in zip(states, states[1:])
        for name in start
    )
    check("nothing gets faster than it could by falling", fastest < 1, fastest)


SCENARIOS = [
    buttons,
    ball_from_30_cm,
    ice_and_rubber,
    tall_box_tips,
    anchored_in_the_air,
    stop_and_undo,
    a_change_resets_it,
    nothing_is_moved_by_hand_meanwhile,
    random_moves_change_nothing,
    beside_a_recording,
    the_same_end,
    sharp_at_rest,
    l_at_the_edge,
    thrown_l,
    box_from_a_file,
    ball_into_a_cup,
    waits_for_big_files,
    standing_robot,
    without_the_arm,
    parts_inside_each_other,
]
# Beside other windows these fail now and then: they measure time and pictures a second.
ALONE = (buttons, waits_for_big_files)


if __name__ == "__main__":
    sys.exit(run_in_turns([only_alone_or_only_shared(chosen_scenarios(SCENARIOS), ALONE)], "physics"))
