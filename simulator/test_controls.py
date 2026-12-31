#!/usr/bin/env python3

import math
import sys

import numpy as np

import arm_uses
from menu_state import check_tidy, controls, handles_on_screen, materials, menu_texts, number, things
from menu_steps import GO_TO_WORLD_PAGE, WAIT_FOR_FILES, add_from_toolbox, save_as, set_material, set_table, type_in
from scene_files import open_and_wait, places
from simulator_run import STUDIO_STYLE, chosen_scenarios, make_folder, run_in_turns, simulate, write_recording
from test_openables import SCROLL_MENU_TO_TOP, WHITE_HSB
from test_play import MOVES_NOTHING_WORDS
from test_play_arm import ON_SCREEN_ONLY, REST_DEGREES, duration
from test_recordings import RECORD_WORLD, SHOW_RECORDINGS_LIST, STOP_AND_SAVE, show_recording

BUTTON, SWITCH, KNOB = "button-1", "switch-1", "knob-1"
TILES = {"Push button": BUTTON, "Switch": SWITCH, "Knob": KNOB}
KINDS = {BUTTON: "button", SWITCH: "switch", KNOB: "knob"}
WHAT_MOVES = {BUTTON: "Cap", SWITCH: "Lever", KNOB: "Knob"}
SIZE_LABEL = {BUTTON: "Cap width", SWITCH: "Lever height", KNOB: "Knob width"}
SIZE_LIMITS = {BUTTON: (10, 22, 44), SWITCH: (10, 17.5, 35), KNOB: (12, 19, 38)}
RESISTANCE_LIMITS = {BUTTON: (1, 3.8, 6), SWITCH: (0.5, 1.84, 4), KNOB: (0.002, 0.01, 0.02)}
MOST_LIGHTS = {BUTTON: 1, SWITCH: 1, KNOB: 11}


class ShownSetting:
    def __init__(self, text: str):
        self.name, set_to, size, resistance, color, share, on, angle, _, _, lights = text.split(":")
        self.set, self.size, self.resistance, self.now, self.angle = (
            float(word)
            for word in (set_to, size, resistance, share, angle)
        )
        self.color, self.is_on = [float(word) for word in color.split()], on == "on"
        self.lit, self.lights = (int(word) for word in lights.split("/"))

    def __repr__(self): return str(vars(self))


def settings(state: dict) -> dict:
    return {setting.name: setting for setting in (ShownSetting(text) for text in state["settings"].split("|") if text)}


def scene_without_physics(state: dict) -> tuple:
    return state["parts"], state["materials"], [
        (name, one.set, one.size, one.resistance, one.color)
        for name, one in settings(state).items()
    ]


def lights_match_setting(one: ShownSetting) -> bool:
    if one.lights == 1: return one.lit == one.is_on
    return one.lit == (1 + math.floor((300 * one.now + 1.5) / 30) if one.is_on else 0)


def come_from_the_toolbox(check, root, port):
    for size in ((1280, 800), (900, 600)):
        what = f"{size[0]} x {size[1]}"
        folder = make_folder(root, f"toolbox-{size[0]}", {})
        run = simulate(folder, port, [
            "wait 0.3", "state start",
            "click-on Toolbox", "wait 0.1", "state toolbox",
            f"wheel {size[0] - 260} 300 -400", "wait 0.1", "state toolbox_below",
            f"wheel {size[0] - 260} 300 400", "wait 0.1",
            *(
                step
                for tile, name in TILES.items()
                for step in (f"click-on {tile}", "key enter", "wait 0.1", f"state {name}")
            ),
            "click-on Home",
            *(step for name in TILES.values() for step in (f"click-on {name}", "wait 0.1", f"state {name}-picked")),
            "click-on Scale",
            *(step for name in TILES.values() for step in (f"click-on {name}", "wait 0.1", f"state {name}-scaled")),
            "quit",
        ], STUDIO_STYLE + ["--size", *size])
        check.ran_clean(run)
        check(
            f"{what}: they have a heading of their own",
            "Controls" in [text.words for state in ("toolbox", "toolbox_below") for text in menu_texts(run[state])],
            run["toolbox_below"]["texts"][:300],
        )
        for before, name in zip(["start", *TILES.values()], TILES.values()):
            now = run[name]
            part, setting, material = things(now)[name], settings(now)[name], materials(now)[name]
            usual = SIZE_LIMITS[name][1]
            check(
                f"{what}, {name}: it has the usual size and stands on a base",
                (
                    part.shape == KINDS[name]
                    and np.allclose(part.size, [usual / 10 + 2, usual / 10 + 2, 2])
                    and setting.size == usual
                ),
                (part, setting),
            )
            check(
                f"{what}, {name}: ... of plastic, and anchored",
                material.material == "Plastic" and material.is_anchored and now["picked_hangs"] == "0",
                material,
            )
            check(
                f"{what}, {name}: ... off, with its light dark, and of the usual resistance",
                (setting.set, setting.now, setting.is_on, setting.lit, setting.lights, setting.resistance) == (
                    0,
                    0,
                    False,
                    0,
                    MOST_LIGHTS[name],
                    RESISTANCE_LIMITS[name][1],
                ),
                setting,
            )
            check(
                f"{what}, {name}: ... white, and what moves has a color of its own",
                part.color == WHITE_HSB and setting.color != WHITE_HSB,
                (part.color, setting.color),
            )
            towards = math.degrees(math.atan2(part.place[1], part.place[0]))
            check(
                f"{what}, {name}: its front looks at the arm",
                part.turns[:2] == [0, 0] and abs(part.turns[2] - towards) <= 0.51,
                (part.turns, towards),
            )
            check(f"{what}, {name}: ... which reaches it", 18.5 <= math.hypot(*part.place[:2]) <= 24.5, part.place)
            check(
                f"{what}, {name}: ... and it is inside of nothing",
                now["inside_each_other"] == "" and now["status_is_warning"] == "0",
                now["inside_each_other"],
            )
            check(
                f"{what}, {name}: it came with one step to undo",
                number(now, "undo_steps") == number(run[before], "undo_steps") + 1,
                now["undo_steps"],
            )
            said = set(controls(run[f"{name}-picked"]))
            check(
                f"{what}, {name}: Properties say how it is set",
                (
                    {"Base", WHAT_MOVES[name], SIZE_LABEL[name], "Resistance"} <= said
                    and ({"Off", "On"} <= said) == (name == SWITCH)
                    and ("Turned" in said) == (name == KNOB)
                ),
                said,
            )
            check(
                f"{what}, {name}: ... and not how it opens, nor three sizes that do not fit together",
                not {"Open", "Frame", "Light", "Stiff", "Part width", "Part height", "Keep proportions"} & said,
                said,
            )
        for name in TILES.values():
            scaled = run[f"{name}-scaled"]
            check.equal(
                f"{what}, {name}: it is picked, with Scale",
                (scaled["picked"], scaled["tool"]),
                (name, "scale"),
            )
            sides = set(handles_on_screen(scaled))
            check(
                f"{what}, {name}: Scale has handles beside it, and none for its height, which is always the same",
                sides and sides <= {"+x", "-x", "+y", "-y"},
                sides,
            )
        check(
            f"{what}: three have three colors",
            len({tuple(setting.color) for setting in settings(run[KNOB]).values()}) == 3,
            run[KNOB]["settings"],
        )
        for name, state in run.states.items(): check_tidy(check, f"{what}, {name}", state)


def all_of_it_is_changed(check, root, port):
    for name in TILES.values():
        folder = make_folder(root, f"changed-{name}", {})
        what = WHAT_MOVES[name]
        own = {
            "material": set_material("Wood"),
            "base": ["click-on Base", "click-on Green"],
            "moving": [f"click-on {what}", "click-on Purple"],
            "own_color": ["click-on More colors", "slide Hue 0.5"],
            **({"set": ["click-on On"]} if name == SWITCH else {"set": ["slide Turned 0.4"]} if name == KNOB else {}),
            "size": [f"slide {SIZE_LABEL[name]} 0.6"],
            "resistance": ["slide Resistance 0.7"],
            "loose": ["click-on Anchored"],
            "turned": type_in("Turn about Z", "25"),
        }
        run = simulate(folder, port, [
            "wait 0.3", *set_table(width=120, depth=120, height=3, x=20), *SCROLL_MENU_TO_TOP,
            *add_from_toolbox(next(tile for tile, one in TILES.items() if one == name)), "wait 0.1", "state start",
            *(step for state, steps in own.items() for step in (*steps, "wait 0.1", f"state {state}")),
            *SCROLL_MENU_TO_TOP, *save_as("changed"), "state saved",
            *["key cmd-z"] * len(own), "wait 0.1", "state undone",
            *SCROLL_MENU_TO_TOP, *GO_TO_WORLD_PAGE, "click-on changed", "click-on Open", "click-on Do not save",
            "wait 0.1", WAIT_FOR_FILES, "state opened",
            "click-on Home", *SCROLL_MENU_TO_TOP, f"click-on {name}", "click-on Copy", "wait 0.1", "state copied",
            "key delete", "wait 0.1", "state deleted",
            f"click-on {name}", "key delete", "wait 0.1", "state both_deleted",
            "key cmd-z", "wait 0.1", "state brought_back",
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        part = lambda state: things(run[state])[name]
        one = lambda state: settings(run[state])[name]
        material = lambda state: materials(run[state])[name]
        check(
            f"{name}: it can be of another material",
            (
                material("material").material == "Wood"
                and abs(material("material").mass / material("start").mass - 700 / 620) < 1e-3
            ),
            material("material"),
        )
        check(
            f"{name}: its base gets a color, and what moves keeps its own",
            part("base").color == [0.38, 0.55, 0.65] and one("base").color == one("start").color,
            (part("base").color, one("base").color),
        )
        check(
            f"{name}: ... and the other way round",
            one("moving").color == [0.76, 0.40, 0.70] and part("moving").color == part("base").color,
            (part("moving").color, one("moving").color),
        )
        check(
            f"{name}: ... one of one's own too",
            abs(one("own_color").color[0] - 0.5) < 0.02 and part("own_color").color == part("base").color,
            one("own_color").color,
        )
        if name != BUTTON:
            check(
                f"{name}: it can be set, and shows it at once",
                (
                    one("set").set == one("set").now == (1 if name == SWITCH else 0.4)
                    and one("set").is_on
                    and part("set").place == part("start").place
                ),
                one("set"),
            )
        else:
            check(
                f"{name}: a button cannot be set, and it says why",
                "It springs back when nothing presses it." in run["start"]["texts"],
                run["start"]["texts"][-600:],
            )
        least, _, most = SIZE_LIMITS[name]
        check(
            f"{name}: its size is changed, and its base goes along",
            (
                abs(one("size").size - (least + 0.6 * (most - least))) < 0.26
                and np.allclose(part("size").size, [one("size").size / 10 + 2] * 2 + [2])
            ),
            (one("size"), part("size").size),
        )
        weak, _, stiff = RESISTANCE_LIMITS[name]
        check(
            f"{name}: it resists more",
            abs(one("resistance").resistance - (weak + 0.7 * (stiff - weak))) < 0.006 * stiff,
            one("resistance"),
        )
        check(
            f"{name}: it can stand loose, and turned",
            not material("loose").is_anchored and part("turned").turns == [0, 0, 25],
            (material("loose"), part("turned").turns),
        )
        for state in own:
            check(f"{name}, {state}: its lights show what it is", lights_match_setting(one(state)), one(state))
        steps = [number(run[state], "undo_steps") for state in ("start", *own)]
        check(f"{name}: each change is one step to undo", {b - a for a, b in zip(steps, steps[1:])} == {1}, steps)
        check(
            f"{name}: ... and all are undone",
            scene_without_physics(run["undone"]) == scene_without_physics(run["start"]),
            run["undone"]["settings"],
        )
        check(
            f"{name}: saved and opened again, all is as it was",
            scene_without_physics(run["opened"]) == scene_without_physics(run["turned"]) != scene_without_physics(
                run["undone"]
            ),
            (run["opened"]["settings"], run["turned"]["settings"]),
        )
        check(
            f"{name}: ... and nothing is left to save",
            run["opened"]["scene_unsaved"] == "0" and run["saved"]["scene_unsaved"] == "0",
            run["opened"]["scene_unsaved"],
        )
        both = settings(run["copied"])
        copies = [other for other in both.values() if other.name != name]
        check(
            f"{name}: a copy is set as the first is",
            (
                len(copies) == 1
                and [copies[0].set, copies[0].size, copies[0].resistance, copies[0].color, copies[0].lit] == [
                    both[name].set,
                    both[name].size,
                    both[name].resistance,
                    both[name].color,
                    both[name].lit,
                ]
            ),
            copies,
        )
        check.equal(f"{name}: ... and stands beside it", run["copied"]["inside_each_other"], "")
        check(
            f"{name}: it is deleted and brought back",
            (
                list(settings(run["deleted"])) == [name]
                and settings(run["both_deleted"]) == {}
                and scene_without_physics(run["brought_back"]) == scene_without_physics(run["deleted"])
            ),
            run["brought_back"]["settings"],
        )

        again = simulate(folder, port, [
            *open_and_wait("changed"), "state opened",
            f"click-on {name}", "slide Resistance 0", f"slide {SIZE_LABEL[name]} 0", "wait 0.1", "state least",
            "slide Resistance 1", f"slide {SIZE_LABEL[name]} 1", "wait 0.1", "state most",
            *SCROLL_MENU_TO_TOP, "click-on Undo", "click-on Undo", "click-on Undo", "click-on Undo", *save_as("again"),
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(again)
        check(
            f"{name}: another day it is still as it was",
            scene_without_physics(again["opened"]) == scene_without_physics(run["turned"]),
            again["opened"]["settings"],
        )
        for state, k in (("least", 0), ("most", 2)):
            check(
                f"{name}: the {state} it can be is what a finger or the gripper can use",
                (
                    np.allclose(
                        (settings(again[state])[name].size, settings(again[state])[name].resistance),
                        (SIZE_LIMITS[name][k], RESISTANCE_LIMITS[name][k]),
                        rtol=1e-9,
                    )
                    and again[state]["inside_each_other"] == ""
                ),
                settings(again[state])[name],
            )
        check(
            f"{name}: saved again it is the same bytes",
            (folder / "scenes" / "again" / "scene.xml").read_bytes() == (
                folder / "scenes" / "changed" / "scene.xml"
            ).read_bytes(),
            "",
        )


def changed_while_playing(check, root, port):
    for how in ("anchored", "loose"):
        folder = make_folder(root, f"playing-{how}", {})
        begin = [
            "wait 0.3", *set_table(width=120, depth=120, height=3, x=20), *SCROLL_MENU_TO_TOP,
            *add_from_toolbox(*TILES),
            *(
                step
                for name in TILES.values()
                for step in (
                    f"click-on {name}",
                    "wait 0.1",
                    *(["click-on Anchored"] if how == "loose" else []),
                    *SCROLL_MENU_TO_TOP,
                )
            ),
            f"click-on {SWITCH}", "wait 0.1", "click-on On", *SCROLL_MENU_TO_TOP, f"click-on {KNOB}", "wait 0.1",
            "slide Turned 0.5", "click-on Appearance", "wait 0.1", "state start",
        ]
        first = simulate(folder, port, [*begin, "quit"], STUDIO_STYLE)
        check.ran_clean(first)
        rows = {
            text.words: (text.left, (text.top + text.bottom) / 2)
            for text in menu_texts(first["start"])
            if text.words in ("Turned", "Knob width", "Resistance")
        }
        check(f"{how}: the sliders of the knob are there", len(rows) == 3, rows)
        pulls = {
            words: [f"drag {left + 130:.0f} {row:.0f} {left + 220:.0f} {row:.0f}", "wait 1.6"]
            for words, (left, row) in rows.items()
        }
        tries = {
            **{words: (KNOB, pull) for words, pull in pulls.items()},
            "its color": (KNOB, ["click-on Appearance", "wait 0.1", "click-on Green", "click-on Appearance"]),
            "Anchored": (KNOB, ["click-on Anchored"]),
            "Off": (SWITCH, ["click-on Off"]),
            "delete": (SWITCH, ["key delete"]),
        }
        moves = ("Turned", "Knob width", "Off")
        steps = [*begin, "click-on Play physics", "wait 2", "state later", "click-on Reset", "wait 0.1", "state reset"]
        for name, (which, tried) in tries.items():
            back = {"off": "click-on Undo", "on": "click-on Reset" if name in moves else "click-on Undo"}
            for mode in ("off", "on"):
                steps += [
                    *SCROLL_MENU_TO_TOP, f"click-on {which}", "wait 0.1",
                    *([] if mode == "off" else ["click-on Play physics", "wait-for physics playing 5", "wait 0.3"]),
                    *tried, "wait 0.1", f"state {name} {mode}",
                    *(SCROLL_MENU_TO_TOP if back[mode] == "click-on Reset" else []), back[mode], "wait 0.1",
                    f"state {name} {mode} undone",
                ]
        run = simulate(folder, port, [*steps, "quit"], STUDIO_STYLE, timeout=150)
        check.ran_clean(run)
        start, later = run["start"], run["later"]
        now = settings(later)
        check(
            f"{how}: the switch stays on, the knob half turned and the button up",
            (
                later["physics"] == "playing"
                and now[SWITCH].is_on
                and abs(now[KNOB].now - 0.5) < 1e-3
                and abs(now[BUTTON].now) < 1e-3
            ),
            now,
        )
        check(
            f"{how}: ... with their lights",
            (
                all(lights_match_setting(one) for one in now.values())
                and [now[name].lit for name in TILES.values()] == [0, 1, 6]
            ),
            now,
        )
        if how == "loose":
            moved = {name: places(later)[name].distance_to(places(start)[name]) for name in TILES.values()}
            check("loose: they stay where they stand", max(moved.values()) < 2e-4, moved)
        check(
            f"{how}: Reset puts all back to the last digit",
            run["reset"]["settings"] == start["settings"] and run["reset"]["places"] == start["places"],
            run["reset"]["settings"],
        )
        for words, of in {"Turned": "set", "Knob width": "size", "Resistance": "resistance"}.items():
            was, is_now = settings(start)[KNOB], settings(run[f"{words} off"])[KNOB]
            moved_by = [
                each
                for each in ("set", "size", "resistance")
                if abs(getattr(was, each) - getattr(is_now, each)) > 1e-6
            ]
            check.equal(f"{how}, {words}: its slider changes that and nothing else", moved_by, [of])
        for name in tries:
            plain, state, undone = run[f"{name} off"], run[f"{name} on"], run[f"{name} on undone"]
            check(
                f"{how}, {name}: it can be changed",
                scene_without_physics(plain) != scene_without_physics(start),
                plain["settings"],
            )
            if name in moves:
                check(
                    f"{how}, {name}: ... but not while physics is on, which goes on",
                    state["physics"] == "playing" and scene_without_physics(state) == scene_without_physics(start),
                    (state["physics"], state["settings"], start["settings"]),
                )
                check.equal(f"{how}, {name}: ... and it says so", state["status"], MOVES_NOTHING_WORDS)
                continue
            check(
                f"{how}, {name}: ... while physics is on too, which that resets",
                state["physics"] == "off" and scene_without_physics(state) == scene_without_physics(plain),
                (state["physics"], state["settings"], plain["settings"]),
            )
            check(
                f"{how}, {name}: ... in one step to undo",
                scene_without_physics(undone) == scene_without_physics(start),
                undone["settings"],
            )


SPOTS_AROUND_ARM = [(0.20, 0, 0), (0.15, 35, 30), (0.17, -50, -60)]
WORLDS = [
    dict(spots=(0, 1, 2), changes={BUTTON: [], SWITCH: [], KNOB: []}, turn=90),
    dict(
        spots=(1, 2, 0),
        changes={
            BUTTON: ["slide Cap width 0.55", "slide Resistance 0.8", "click-on Cap", "click-on Green"],
            SWITCH: [
                "click-on On", "slide Lever height 0.45", "slide Resistance 0.2", "click-on Base", "click-on Blue",
            ],
            KNOB: ["slide Turned 0.6", "slide Knob width 0.4", "slide Resistance 0.6", *set_material("Wood")],
        },
        turn=-80,
    ),
    dict(
        spots=(2, 0, 1),
        changes={
            BUTTON: ["slide Cap width 0.2", "slide Resistance 0.3", *set_material("Rubber")],
            SWITCH: ["slide Lever height 0.7", "slide Resistance 0.55", "click-on Lever", "click-on Purple"],
            KNOB: ["slide Turned 0.2", "slide Knob width 0.6", "slide Resistance 0.1", "click-on Knob", "click-on Red"],
        },
        turn=100,
    ),
]


def typed_pose(spot: int) -> list[str]:
    (x, y), turn = arm_uses.place_from_shoulder(*SPOTS_AROUND_ARM[spot])
    return [
        *type_in("Part up", "50"), *type_in("Turn about Z", f"{turn:.0f}"), *type_in("Part X", f"{100 * x:.1f}"),
        *type_in("Part Y", f"{100 * y:.1f}"), "click-on Put down",
    ]


def placed_pose(state: dict, name: str) -> arm_uses.Control:
    part, one = things(state)[name], settings(state)[name]
    return arm_uses.Control(
        KINDS[name],
        [value / 100 for value in part.place[:2]],
        part.turns[2],
        one.size / 1000,
        one.resistance,
    )


def recording_for(state: dict, turn: float) -> tuple:
    button, switch, knob = (placed_pose(state, name) for name in TILES.values())
    return arm_uses.recording_of([
        (button, arm_uses.press(button)),
        (switch, arm_uses.flip(switch, not settings(state)[SWITCH].is_on)),
        (knob, arm_uses.turn(knob, turn)),
    ], REST_DEGREES)


SECONDS_BETWEEN_STATES = 0.3


def check_the_arm_uses(check, root, port, which: int):
    world = WORLDS[which]
    folder = make_folder(root, f"arm-{which}", {})
    made = simulate(folder, port, [
        "wait 0.3", *set_table(width=120, depth=120, height=3, x=20), *SCROLL_MENU_TO_TOP, "click-on SO-101",
        "click-on Anchor",
        *(
            step
            for (tile, name), spot in zip(TILES.items(), world["spots"])
            for step in (
                *add_from_toolbox(tile),
                *typed_pose(spot),
                "wheel 1000 300 400",
                "wait 0.1",
                *world["changes"][name],
                "wait 0.1",
                *SCROLL_MENU_TO_TOP,
            )
        ),
        *save_as("uses"), "state saved",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(made)
    saved = made["saved"]
    check(
        "the three stand free, and nothing is said against it",
        saved["inside_each_other"] == "" and saved["status_is_warning"] == "0",
        (saved["inside_each_other"], saved["status"]),
    )
    for name, spot in zip(TILES.values(), world["spots"]):
        (x, y), turn = arm_uses.place_from_shoulder(*SPOTS_AROUND_ARM[spot])
        part = things(saved)[name]
        check(
            f"{name}: it stands where that was typed",
            (
                np.allclose(part.place[:2], (100 * x, 100 * y), atol=0.06)
                and abs(math.remainder(part.turns[2] - turn, 360)) < 0.51
            ),
            (part, x, y, turn),
        )
    recording, spans = recording_for(saved, world["turn"])
    recordings = folder / "scenes" / "uses" / "recordings"
    recordings.mkdir(exist_ok=True)
    write_recording(recordings / "uses.txt", recording)

    looks = round(duration(recording) / SECONDS_BETWEEN_STATES) + 4
    run = simulate(folder, port, [
        *open_and_wait("uses"), *ON_SCREEN_ONLY, "state start",
        "click-on SO-101", "wait 0.1", "wheel 1000 600 -400", "wait 0.1", "click-on Recording", "wait 0.1",
        *SCROLL_MENU_TO_TOP, "state job",
        *RECORD_WORLD,
        *(step for n in range(looks) for step in (f"wait {SECONDS_BETWEEN_STATES - 0.05}", f"state at_{n}")),
        *STOP_AND_SAVE, "wait 0.1", "state end",
        "click-on Reset", "wait 0.1", "state reset",
        *show_recording("take-01", "replay", "Replay"),
        *(step for n in range(looks) for step in (f"wait {SECONDS_BETWEEN_STATES - 0.05}", f"state replay_{n}")),
        "wait-for physics paused 20", "wait 0.1", "state replay_end",
        "click-on Reset", "wait 0.2", "state closed",
        *SHOW_RECORDINGS_LIST, "click-on Run again", "wait-for recorded_world run_again 10",
        "wait-for physics paused 90", "wait 0.1", "state again_end",
        "click-on Reset", "wait 0.2", "quit",
    ], STUDIO_STYLE, timeout=240)
    check.ran_clean(run)
    check(
        "nothing is sent to the real arm",
        all(state["motors_on"] == state["with_real_arm"] == "0" for state in run.states.values()),
        "",
    )
    start, end = run["start"], run["end"]
    check(
        "another day all is as it was",
        scene_without_physics(start) == scene_without_physics(saved),
        (scene_without_physics(start), scene_without_physics(saved)),
    )

    begin, last = settings(start), settings(end)
    for how, prefix in (("", "at_"), ("replay: ", "replay_")):
        seen = [(number(run[f"{prefix}{n}"], "physics_seconds"), settings(run[f"{prefix}{n}"])) for n in range(looks)]
        pressed = [seconds for seconds, now in seen if now[BUTTON].is_on]
        check(
            f"{how}the arm presses the button, and it is on just then",
            len(pressed) > 1 and spans[0][0] < min(pressed) and max(pressed) < spans[0][1] + 0.5,
            (pressed, spans[0], [round(now[BUTTON].now, 2) for _, now in seen]),
        )
        check(
            f"{how}... and springs back",
            not seen[-1][1][BUTTON].is_on and seen[-1][1][BUTTON].now < 0.02,
            seen[-1][1][BUTTON],
        )
        flipped = [seconds for seconds, now in seen if now[SWITCH].is_on != begin[SWITCH].is_on]
        check(
            f"{how}it flips the switch, which stays there",
            (
                len(flipped) > 0
                and spans[1][0] < min(flipped) < spans[1][1]
                and flipped == [seconds for seconds, _ in seen if seconds >= min(flipped)]
            ),
            (flipped, spans[1]),
        )
        turned = [(seconds, 300 * (now[KNOB].now - begin[KNOB].now)) for seconds, now in seen]
        check(
            f"{how}it turns the knob by {world['turn']} degrees, within a tenth, which stays there",
            (
                abs(turned[-1][1] - world["turn"]) < 0.1 * abs(world["turn"]) + 3
                and all(abs(by) < 1 for seconds, by in turned if seconds < spans[2][0])
            ),
            [round(by) for _, by in turned],
        )
        check(
            f"{how}the lights show it all the way",
            all(lights_match_setting(one) for _, now in seen for one in now.values()),
            [now for _, now in seen if not all(lights_match_setting(one) for one in now.values())][:1],
        )
    check(
        "Reset puts all back to the last digit",
        run["reset"]["settings"] == start["settings"] and run["reset"]["places"] == start["places"],
        run["reset"]["settings"],
    )
    apart = {name: abs(settings(run["replay_end"])[name].now - last[name].now) for name in TILES.values()}
    check("the replay ends as the run did", max(apart.values()) < 1e-3, apart)
    check(
        "... and closed, the world is as it was",
        (
            run["closed"]["settings"] == start["settings"]
            and scene_without_physics(run["closed"]) == scene_without_physics(run["reset"])
        ),
        run["closed"]["settings"],
    )
    check(
        "run again goes on to the end",
        number(run["again_end"], "physics_seconds") > number(
            run["again_end"],
            "recorded_world_seconds",
        ) - 0.1 > duration(recording),
        (run["again_end"]["physics_seconds"], run["again_end"]["recorded_world_seconds"]),
    )
    check(
        "run again comes to the same end",
        max(abs(settings(run["again_end"])[name].now - last[name].now) for name in TILES.values()) < 1e-6,
        (run["again_end"]["settings"], end["settings"]),
    )


def the_arm_uses_them_at_their_first_spots(check, root, port): check_the_arm_uses(check, root, port, 0)


def the_arm_uses_them_at_their_second_spots(check, root, port): check_the_arm_uses(check, root, port, 1)


def the_arm_uses_them_at_their_third_spots(check, root, port): check_the_arm_uses(check, root, port, 2)


SCENARIOS = [
    come_from_the_toolbox,
    all_of_it_is_changed,
    changed_while_playing,
    the_arm_uses_them_at_their_first_spots,
    the_arm_uses_them_at_their_second_spots,
    the_arm_uses_them_at_their_third_spots,
]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "controls"))
