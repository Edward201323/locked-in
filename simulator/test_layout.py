#!/usr/bin/env python3
"""The layout of the menu, in the real program: that what was wished for it holds. Needs no arm; about three minutes.

    python simulator/test_layout.py            # everything
    python simulator/test_layout.py keep       # only the scenarios whose name contains one of these
    python simulator/test_layout.py -v         # list every check

It works as test_menu.py does, and takes its helpers from there. How a change of the world resets physics is tried one by one in test_play.py, the
arrows in test_placing.py, and the question before the real arm's motors go on in test_menu.py.
"""

import pathlib
import sys

import menu_state
import scene_files
import test_arms
import test_play_arm
from menu_state import TextNow, between, controls, is_tidy, materials, number, numbers, says, texts
from menu_steps import BOX, GRID, NEW, OPEN_REAL_ARM, PICK_ARM, READ, REAL_ARM, SCENE_NAME, SERVOS, SWITCH_ON, THERE, TOOLBOX_SEARCH, plays, plays_on_arm, save_as, typed
from scene_files import ARM, TABLE_TOP, moved_parts, open_scene, places, write_scene
from simulator_run import A_rest_of_servos, PAN, STREAMER, STUDIO, free_port, give_recordings_to, make_folder, named_in_the_command, run_in_turns, simulate, wave, write_recording
from test_arms import ONE, TWO, apart, arms, poses, world
from test_play_arm import PRETEND_SERVOS, REST, motion

import stream_angles

SIZES = ((1280, 800), (900, 600))
AT_THE_THING = {"Copy", "Delete", "Anchor", "Put down", "Grab"}


def written(state: dict, words: str, in_view=False) -> list:
    """Where these words stand, in the menu or over the 3D view."""
    wide = number(state, "view_width")
    everywhere = [TextNow(text) for text in state["texts"].split("|") if text]
    return [text for text in everywhere if text.words == words and (text.left < wide) == in_view]


def shows_key(state: dict, words: str, key: str) -> bool:
    """Whether the key stands right behind the words, on the same button."""
    return any(abs(one.top - other.top) < 6 and 0 <= other.left - one.right < 12 for one in written(state, words) for other in written(state, key))


def four_pages(check, root, port):
    """Home, Toolbox, World and View, and the keys behind "?". All that belongs to an arm stands in its Properties, and what has a key shows it."""
    folder = make_folder(root, "pages", {"wave": wave(4)})
    for size in SIZES:
        what = f"{size[0]} x {size[1]}"
        run = simulate(folder, port, [
            "wait 0.3", "state home", *PICK_ARM, "click-on Real arm", "wait 0.1", "state arm", "click-on Recording", "wait 0.1", "state recording", "click-on Toolbox", "wait 0.1", "state toolbox", "click-on World", "wait 0.1", "state world",
            "click-on View", "wait 0.1", "state view", "click-on Keys", "wait 0.1", "state keys", "quit"], STUDIO + ["--size", *size])
        check.ran_clean(run)
        for page in ("home", "toolbox", "world", "view"):
            shown = controls(run[page])
            rail = shown[max(shown.index("Hide menu") - 6, 0):shown.index("Hide menu") + 1]
            check(f"{what}, {page}: the rail has four pages, the keys and nothing else to open", rail[-6:] == ["Home", "Toolbox", "World", "View", "Keys", "Hide menu"] and not {"Arm", "Recordings"} & set(shown), rail)
        check(f"{what}: the button of the keys is a question mark", bool(written(run["home"], "?")), texts(run["home"])[-8:])
        arm = controls(run["arm"])
        check(f"{what}: an arm has all that is its own: what it does, its sliders, its colors, its place and the real arm",
          {"Hold still", "Sliders", "Recording", *SERVOS.split("|"), "Grab a thing", "Back to rest", "Wrist view (5)", "Red", "Part X", "Anchored", *REAL_ARM.split("|")} <= set(arm), arm)
        check(f"{what}: ... and its recording in the place of the sliders", {"wave", "Loop"} <= set(controls(run["recording"])) and "Elbow" not in controls(run["recording"]), controls(run["recording"]))
        for page in ("home", "toolbox", "world", "view"):
            check(f"{what}, {page}: nothing of the arm's stands elsewhere", not {*SERVOS.split("|"), *REAL_ARM.split("|")} & set(controls(run[page])), controls(run[page]))
        keys = {"home": {"Play": "Space", "Undo": "Cmd Z", "Save": "Cmd S"}, "world": {"Play": "Space", "Save": "Cmd S"}, **({"arm": {"Wrist view": "5"}} if size == SIZES[0] else {}),
                "view": {"Home": "1", "Front": "2", "Side": "3", "Top": "4", "Wrist": "5", "Picture": "P", "Video": "V"}}
        for page, buttons in keys.items():
            without = [words for words, key in buttons.items() if not shows_key(run[page], words, key)]
            check(f"{what}, {page}: the buttons show their keys", not without, (without, texts(run[page])))
        for name, state in run.states.items(): is_tidy(check, f"{what}, {name}", state)


def beside_play(check, root, port):
    """Speed and gravity stand right under Play, on each of the four pages, and work from there while physics is on."""
    folder = make_folder(root, "beside", {})
    write_scene(folder, "drop", [scene_files.part("box", "box", (0.04,) * 3, (0.2, 0.1, 0.8))])
    pages = ("Toolbox", "World", "View", "Home")
    run = simulate(folder, port, [
        *open_scene("drop"), *(step for page in pages for step in (f"click-on {page}", "wait 0.1", f"state {page}")), "click-on Play physics", "wait 0.1", "click-on Speed", "click-on ¼×", "wait 0.1", "state slow", "click-on Reset",
        "click-on Gravity like on", "wait 0.1", "state places", "click-on Moon", "wait 0.1", "state moon", "click-on Play physics", "wait 0.4", "state falls", "quit"], STUDIO)
    check.ran_clean(run)
    for page in pages:
        play, speed, gravity = (written(run[page], words) for words in ("Play", "Speed 1×", "Earth"))
        if not check(f"{page}: all three are there, once each", [len(play), len(speed), len(gravity)] == [1, 1, 1], texts(run[page])[:12]): continue
        check(f"{page}: ... side by side, right under Play", abs(speed[0].top - gravity[0].top) < 3 and 0 < speed[0].top - play[0].bottom < 40, (play[0], speed[0], gravity[0]))
    check("time goes at the speed that is picked, and physics goes on", number(run["slow"], "time_speed") == 0.25 and run["slow"]["physics"] == "playing", (run["slow"]["time_speed"], run["slow"]["physics"]))
    check("gravity is picked from a list of places", {"Earth", "Moon", "Jupiter"} <= set(controls(run["places"])), controls(run["places"]))
    check("... and things fall by it", number(run["moon"], "gravity") == 1.6 and run["falls"]["physics"] == "playing", (run["moon"]["gravity"], run["falls"]["physics"]))


def under_more(check, root, port):
    """Friction, bounce and density are away until one asks for them, and then stay for the next thing."""
    folder = make_folder(root, "more", {})
    run = simulate(folder, port, ["wait 0.3", *BOX, "wait 0.1", "state shut", "click-on More", "wait 0.1", "state open", "slide Friction 0.9", "wait 0.1", "state changed", *BOX, "wait 0.1", "state next", "click-on More", "wait 0.1", "state shut_again", "quit"], STUDIO)
    check.ran_clean(run)
    three = {"Friction", "Bounce", "Density"}
    has = {name: three & set(controls(run[name])) for name in run.states}
    check("at first there is the mass and no more", not has["shut"] and {"Mass", "Mass in grams", "More"} <= set(controls(run["shut"])), controls(run["shut"]))
    check("More shows all three, and another click puts them away", has["open"] == three and not has["shut_again"], has)
    check("they work there", materials(run["changed"])["box-1"].friction != materials(run["open"])["box-1"].friction, materials(run["changed"])["box-1"])
    check("they stay for the next thing", has["next"] == three, has["next"])


def next_free_name(check, root, port):
    """A world without a name is saved under the next one that is free, whatever way it is saved, and no other is written over."""
    folder = make_folder(root, "names", {})
    clear = [SCENE_NAME, "wait 0.1", "type ^<", "key enter", "wait 0.1", READ]
    run = simulate(folder, port, [
        "wait 0.3", *BOX, "click-on Save", "wait 0.1", READ, "state from_home", *NEW, *BOX, "click-on World", *clear, "state from_field", "click-on New", "wait 0.1", "click-on Home", *BOX, "key cmd-s", "wait 0.1", READ, "state by_key", "quit"], STUDIO)
    check.ran_clean(run)
    names = [run[name]["scene"] for name in ("from_home", "from_field", "by_key")]
    check("the button, an empty name and the key each take the next free name", names == ["world-01", "world-02", "world-03"], (names, [run[name]["status"] for name in run.states]))
    check("... and say so", run["from_field"]["status"] == "Saved world-02.", run["from_field"]["status"])
    check("three worlds are on the disk", sorted(path.name for path in (folder / "scenes").iterdir()) == names, list((folder / "scenes").iterdir()))


def box_of(state: dict, key: str) -> list[float]: return numbers(state, key)


def overlap(a: list, b: list) -> float:
    """Of two boxes on screen, each left, top, right and bottom."""
    return max(min(a[2], b[2]) - max(a[0], b[0]), 0) * max(min(a[3], b[3]) - max(a[1], b[1]), 0)


def beside_the_thing(check, root, port):
    """The buttons for what is picked stand beside it in the scene: from every side, near and far, they are in the view and do not cover it. A click on one
    does what it says, and never picks what is behind it."""
    folder = make_folder(root, "thing", {})
    things = [scene_files.part("near", "box", (0.05,) * 3, (0.30, 0.0, TABLE_TOP)), scene_files.part("left", "box", (0.05,) * 3, (0.10, 0.28, TABLE_TOP)), scene_files.part("right", "box", (0.05,) * 3, (0.10, -0.28, TABLE_TOP)),
              scene_files.part("high", "ball", (0.06,) * 3, (0.2, 0.15, 0.4)), scene_files.part("behind", "box", (0.05,) * 3, (1.5, -1.7, 0.0)), scene_files.part("wall", "box", (0.02, 0.9, 0.9), (0.62, 0.0, 0.0), anchored=True)]
    write_scene(folder, "things", things)
    names, views = [part.split('name="')[1].split('"')[0] for part in things[:5]] + ["SO-101"], {"1": "Home", "2": "Front", "3": "Side", "4": "Top"}
    for size in SIZES:
        what = f"{size[0]} x {size[1]}"
        run = simulate(folder, port, [
            *open_scene("things"), *(step for key in views for step in (f"key {key}", THERE, *(step for name in names for step in (f"click-on {name}", "wait 0.1", f"state {key} {name}")))),
            "key 1", THERE, "click-on Workspace", "wait 0.1", "state nothing", "quit"], STUDIO + ["--size", *size])
        check.ran_clean(run)
        seen = 0
        for key, view in views.items():
            for name in names:
                state = run[f"{key} {name}"]
                buttons, thing = box_of(state, "buttons_at_thing"), box_of(state, "thing_on_screen") or [0] * 4
                wide, high = number(state, "view_width"), numbers(state, "window")[1]
                if not check(f"{what}, {view}, {name}: it has its buttons", len(buttons) == 4, state["buttons_at_thing"]): continue
                check(f"{what}, {view}, {name}: they are in the view", buttons[0] >= 0 and buttons[1] >= 0 and buttons[2] <= wide and buttons[3] <= high, (buttons, wide, high))
                fills = overlap(thing, [0, 0, wide, high]) > 0.5 * wide * high
                check(f"{what}, {view}, {name}: they do not cover it", overlap(buttons, thing) == 0 or fills, (buttons, thing))
                around = [text for text in map(TextNow, state["texts"].split("|")) if text.words.startswith(("FPS", "Perspective")) and overlap(buttons, [text.left, text.top, text.right, text.bottom]) > 0]
                check(f"{what}, {view}, {name}: ... nor what is written in the corners", not around, around)
                seen += overlap(thing, [0, 0, wide, high]) > 0
        check(f"{what}: most things were in the picture", seen > 0.7 * len(names) * len(views), seen)
        check(f"{what}: with nothing picked there are none", not AT_THE_THING & set(controls(run["nothing"])) and run["nothing"]["buttons_at_thing"] == "", run["nothing"]["buttons_at_thing"])

    first = simulate(folder, port, [*open_scene("things"), "click-on near", "wait 0.1", "state near", "click-on high", "wait 0.1", "state high", "quit"], STUDIO)
    check.ran_clean(first)

    def press(name: str, words: str) -> str:
        found = written(first[name], words, in_view=True)
        middle = lambda a, b: f"{(a + b) / 2:.0f}"
        return f"click {middle(found[0].left, found[0].right)} {middle(found[0].top, found[0].bottom)}" if found else "wait 0"
    tries = {"Copy": "near", "Delete": "near", "Anchor": "near", "Put down": "high", "Grab": "near"}
    run = simulate(folder, port, [
        *open_scene("things"), "state start", *(step for words, name in tries.items() for step in (f"click-on {name}", "wait 0.1", press(name, words), "wait 0.6", f"state {words}", *(["click-on Reset"] if words == "Grab" else ["click-on Undo"]), "wait 0.2")), "state end", "quit"], STUDIO)
    check.ran_clean(run)
    check("Copy, pressed with the mouse, makes one more and picks it", len(menu_state.things(run["Copy"])) == len(menu_state.things(run["start"])) + 1 and run["Copy"]["picked"] not in menu_state.things(run["start"]), run["Copy"]["picked"])
    check("Delete takes it away", "near" not in menu_state.things(run["Delete"]) and len(menu_state.things(run["Delete"])) == len(menu_state.things(run["start"])) - 1, run["Delete"]["parts"])
    check("Anchor holds it, and is Unanchor then", materials(run["Anchor"])["near"].is_anchored and "Unanchor" in controls(run["Anchor"]), run["Anchor"]["materials"])
    check("Put down lowers what hangs in the air", menu_state.things(run["Put down"])["high"].place[2] < 5 < menu_state.things(run["start"])["high"].place[2], menu_state.things(run["Put down"])["high"].place)
    check("Grab sends the arm to it", run["Grab"]["grab_at_work"] == "1" and run["Grab"]["grab_thing"] == "near", (run["Grab"]["grab"], run["Grab"]["status"]))
    for words, name in tries.items():
        check(f"{words}: the wall behind the button was not picked", run[words]["picked"] != "wall", run[words]["picked"])
    check("each was undone in one step", run["end"]["parts"] == run["start"]["parts"] and run["end"]["materials"] == run["start"]["materials"], run["end"]["parts"])


def keeps_how_it_ended(check, root, port):
    """Keep makes where things rest now the new start, the arms and what is open too. One undo takes it back. Played again from there all stays."""
    folder = make_folder(root, "keep", {"left": motion((1.5, [-50, *REST[1:]]), (0.5, [-50, *REST[1:]]))})
    stack = [scene_files.part("bottom", "box", (0.05,) * 3, (0.30, 0.10, 0.10), (4, 0, 20), "Wood"), scene_files.part("top", "box", (0.04,) * 3, (0.30, 0.10, 0.22), (0, 5, 0), "Rubber"), scene_files.part("ball", "ball", (0.04,) * 3, (0.30, -0.20, 0.3), material="Rubber")]
    write_scene(folder, "falls", stack, usual=(*arms({ONE: ("recording", "left"), TWO: ("sliders",)}), test_arms.TABLE))
    give_recordings_to(folder, "falls")
    run = simulate(folder, port, [
        *open_scene("falls"), "state start", "click-on Play physics", "wait 0.3", "state falls", f"click-on {TWO}", "wait 0.1", "slide Elbow 0.4", "wait 9", "state rests", "click-on Keep", "wait 0.2", "state kept", "shot kept",
        "click-on Play physics", "wait 0.1", f"click-on {ONE}", "click-on Pause physics", "wait 0.1", "state again", "click-on Reset", "wait 0.1", "state reset", *save_as("kept"), "state saved", "click-on Undo", "wait 0.1", "state undone",
        "click-on World", "click-on kept", "click-on Open", "click-on Do not save", "wait 0.1", READ, "click-on Home", "state opened",
        f"click-on {ONE}", "wait 0.1", "click-on Hold still", "wait 0.1", "click-on Play physics", "wait 3", "state stood", "click-on Keep", "wait 0.1", "state nothing_new", "quit"], STUDIO, timeout=150)
    check.ran_clean(run)
    start, rests, kept = (places(run[name]) for name in ("start", "rests", "kept"))
    loose = ("bottom", "top", "ball")
    check("before Play there is no Keep, and while it goes there is", "Keep" not in controls(run["start"]) and "Keep" in controls(run["falls"]), controls(run["start"])[:12])
    check("things had fallen", all(start[name].z - rests[name].z > 0.02 for name in loose), (start, rests))
    check("Keep ends physics", run["kept"]["physics"] == "off" and run["kept"]["jobs_on"] == "0", run["kept"]["physics"])
    check("... and all stands where it came to rest", all(kept[name].from_(rests[name]) < 2e-4 for name in loose), {name: (rests[name], kept[name]) for name in loose})
    turned = {name: max(abs(a - b) for a, b in zip(sum(map(list, rests[name].rows), []), sum(map(list, kept[name].rows), []))) for name in ("bottom", "top")}
    check("... turned as it lies there", all(by < 0.003 for by in turned.values()), turned)
    check("the arms stay where the recording and the slider took them", all(apart(poses(run["kept"])[name], poses(run["rests"])[name]) < 1.5 and apart(poses(run["kept"])[name], poses(run["start"])[name]) > 20 for name in (ONE, TWO)),
      (run["start"]["arm_poses"], run["rests"]["arm_poses"], run["kept"]["arm_poses"]))
    check("nothing is said to be inside anything", run["kept"]["inside_each_other"] == "" and run["kept"]["status_is_warning"] == "0", (run["kept"]["inside_each_other"], run["kept"]["status"]))
    check("Reset now goes back to there", run["reset"]["parts"] == run["kept"]["parts"] and places(run["reset"]) == kept, run["reset"]["places"])
    check("it is one step to undo, which brings back the start with its arms", number(run["kept"], "undo_steps") == number(run["start"], "undo_steps") + 1 and run["undone"]["parts"] == run["start"]["parts"] and run["undone"]["arm_poses"] == run["start"]["arm_poses"] and not moved_parts(run["start"], run["undone"]),
      (run["start"]["undo_steps"], run["kept"]["undo_steps"], run["undone"]["parts"]))
    check("saved and opened again it is as it was kept", run["opened"]["parts"] == run["kept"]["parts"] and all(apart(poses(run["opened"])[name], poses(run["kept"])[name]) < 0.01 for name in (ONE, TWO)), (run["kept"]["arm_poses"], run["opened"]["arm_poses"]))
    stood, opened = places(run["stood"]), places(run["opened"])
    check("played from there all stays where it is", all(stood[name].from_(opened[name]) < 1e-3 for name in loose), {name: (opened[name], stood[name]) for name in loose})


def keeps_the_grip(check, root, port):
    """What the gripper holds when Keep is pressed it still holds when it is played from there, also after the world was saved and opened again. What only rests on something
    is not said to be inside it. An arm whose gripper is moved by its slider afterwards goes by the slider."""
    folder = make_folder(root, "grip", {})
    parts = [scene_files.part("cube", "box", (0.03,) * 3, (0.2, 0.0, TABLE_TOP)), scene_files.part("a", "box", (0.05,) * 3, (0.2, -0.35, 0.05)), scene_files.part("b", "box", (0.05,) * 3, (0.21, -0.35, 0.12)), scene_files.part("cup", "cup", (0.07, 0.07, 0.09), (0.25, 0.2, 0.2), (30, 40, 0))]
    write_scene(folder, "holds", parts)
    run = simulate(folder, port, [
        *open_scene("holds"), "click-on cube", "wait 0.1", "click-on Grab", "wait-for grab holding 25", "wait 3", "state held", "click-on Keep", "wait 0.4", "state kept", *save_as("kept"), "click-on Play physics", "wait 6", "state again",
        *NEW, "click-on World", "click-on kept", "click-on Open", "wait 0.1", READ, "click-on Home", "state opened", "click-on Play physics", "wait 4", "state opened_again", "click-on Reset", "wait 0.2",
        "click-on SO-101", "wait 0.1", "slide Gripper 0.9", "wait 2", "state let_go", "click-on Play physics", "wait 2", "state fell", "quit"], STUDIO, timeout=150)
    check.ran_clean(run)
    at = {name: places(run[name])["cube"] for name in run.states}
    check("the cube is held in the air", at["held"].z > 0.04, at["held"])
    check("nothing is said to be inside anything", run["kept"]["inside_each_other"] == "" and run["kept"]["status_is_warning"] == "0", (run["kept"]["inside_each_other"], run["kept"]["status"]))
    check("played from there it is still held", at["again"].from_(at["kept"]) < 1.5e-3, (at["kept"], at["again"]))
    check("... and also when the world was saved and opened", at["opened"].from_(at["kept"]) < 1e-4 and at["opened_again"].from_(at["kept"]) < 1.5e-3, (at["kept"], at["opened"], at["opened_again"]))
    check("a gripper that its slider opened lets it fall", at["fell"].z < at["kept"].z - 0.02, (at["let_go"], at["fell"]))

    run = simulate(folder, port, [
        *open_scene("kept"), "click-on SO-101", "wait 0.1", "click-on Record the world", "wait 0.5", "slide Shoulder pan 0.6", "wait 3", "click-on Stop and save the world", "wait 0.4", "state recorded", "click-on Reset", "wait 0.2",
        "click-on Workspace", "wait 0.1", "click-on take-01", "click-on Run again", "wait-for recorded_world run_again 10", "wait-for physics playing 5", "wait-for physics paused 20", "wait 0.1", "state again", "quit"], STUDIO, timeout=150)
    check.ran_clean(run)
    recorded, again = (places(run[name])["cube"] for name in ("recorded", "again"))
    check("recorded from there, the arm carries it round", recorded.from_(at["kept"]) > 0.02 and recorded.z > 0.04, recorded)
    check("... and Run again does the very same", run["again"]["places"] == run["recorded"]["places"], (recorded, again))


def sliders_lead_and_change_nothing(check, root, port):
    """A slider can be dragged at once. With physics on it leads the arm and neither resets nor changes the world. Without, the arm is placed by it, which is a change to undo."""
    folder = make_folder(root, "sliders", {})
    write_scene(folder, "one", [scene_files.part("box", "box", (0.04,) * 3, (0.3, 0.15, 0.3))])
    run = simulate(folder, port, [
        *open_scene("one"), "click-on SO-101", "wait 0.1", "state start", "slide Shoulder pan 0.7", "wait 2", "state placed", "click-on Undo", "wait 0.2", "state undone",
        "click-on Play physics", "wait 1", "state plays", "slide Shoulder pan 0.7", "wait 2", "state led", "click-on Reset", "wait 0.2", "state reset", "quit"], STUDIO)
    check.ran_clean(run)
    pan = lambda name: test_play_arm.pose(run[name])[PAN]
    check("one drag moves the arm, with nothing to press before", abs(pan("placed") - pan("start")) > 20 and run["placed"]["source"] == "None", (pan("start"), pan("placed")))
    check("... in one step to undo", number(run["placed"], "undo_steps") == number(run["start"], "undo_steps") + 1 and abs(pan("undone") - pan("start")) < 1e-3, (run["placed"]["undo_steps"], pan("undone")))
    check("with physics on it leads the arm, and physics goes on", abs(pan("led") - pan("plays")) > 20 and run["led"]["physics"] == "playing" and number(run["led"], "physics_seconds") > number(run["plays"], "physics_seconds") + 1.5, (pan("plays"), pan("led"), run["led"]["physics"]))
    check("... and is no change of the world", run["led"]["undo_steps"] == run["plays"]["undo_steps"] and run["led"]["scene_unsaved"] == run["plays"]["scene_unsaved"], (run["plays"]["undo_steps"], run["led"]["undo_steps"]))
    check("Reset takes the arm back too", abs(pan("reset") - pan("start")) < 1e-3, pan("reset"))

    run = simulate(folder, port, [
        *open_scene("one"), "click-on SO-101", "wait 0.1", "state start", "slide Shoulder pan 1", "wait 0.2", "dragpart box 40 20", "wait 0.6", "state dragged", "wait 3", "state there", "click-on Undo", "wait 0.3", "state box_undone",
        "click-on Undo", "wait 0.3", "state arm_undone", "click-on SO-101", "slide Shoulder pan 1", "wait 0.2", "click-on box", *typed("Part X", "40"), "click-on Undo", "wait 0.1", "state typed_undone", "wait 3", "state arrived", "quit"], STUDIO)
    check.ran_clean(run)
    place, steps = lambda name: menu_state.things(run[name])["box"].place, lambda name: number(run[name], "undo_steps") - number(run["start"], "undo_steps")
    check("a thing can be dragged while the arm is still on its way", pan("start") < pan("dragged") < pan("there") - 5 and place("there") != place("start"), (pan("start"), pan("dragged"), pan("there")))
    check("... which is one step to undo for each of the two", steps("there") == 2, steps("there"))
    check("... of which the first undone is the thing's, and leaves the arm where it is", place("box_undone") == place("start") and pan("box_undone") == pan("there") and steps("box_undone") == 1, (place("box_undone"), pan("box_undone")))
    check("... and the second the arm's", abs(pan("arm_undone") - pan("start")) < 1e-3 and steps("arm_undone") == 0, (pan("arm_undone"), steps("arm_undone")))
    check("... and Undo while the arm is on its way lets it go on", place("typed_undone") == place("start") and pan("typed_undone") < pan("arrived") - 5 and abs(pan("arrived") - pan("there")) < 1e-3 and steps("arrived") == 1, (pan("typed_undone"), pan("arrived"), steps("arrived")))


def first_touch_only_asks(check, root, port):
    """With "Move the real arm" on, the first touch of a slider or of the ball brings the question. Until it is answered nothing moves, neither the arm on screen nor
    the real one, here a pretend one. Back to rest is for the arm on screen, and off while the box is ticked."""
    for name, touch in {"slider": ["slide Elbow 0.2"], "ball": ["dragball 40 -40"]}.items():
        folder = make_folder(root, f"asks-{name}", {})
        (folder / "streamer" / "drive_arm.py").write_text(f"#!{sys.executable}\n" + PRETEND_SERVOS.format(streamer=str(STREAMER)))
        log = lambda: [path.name for path in (folder / "streamer").glob("*.log")]
        run = simulate(folder, port, [
            "wait 0.3", *PICK_ARM, "slide Elbow 0.6", "wait 2.5", "click-on Real arm", "wait 0.1", "state off", "tick Move the real arm", "wait 0.1", "state on", "click-on Back to rest", "wait 0.8", "state no_rest",
            *touch, "wait 0.8", "state asked", "click-on Cancel", "wait 0.8", "state cancelled", *touch, "wait 1.6", "key esc", "wait 0.8", "state escaped", "untick Move the real arm", "click-on Back to rest", "wait 0.8", "state to_rest", "quit"], STUDIO)
        check.ran_clean(run)
        asked = run["asked"]
        check(f"{name}: it asks", "Switch the motors on" in controls(asked) and asked["status"].startswith("This switches the real arm's motors on"), asked["status"])
        check(f"{name}: nothing moves on screen", all(run[state]["arm_pose"] == run["on"]["arm_pose"] for state in ("asked", "cancelled", "escaped")), (run["on"]["arm_pose"], asked["arm_pose"]))
        check(f"{name}: Back to rest does nothing while the box is ticked, and works once it is not", run["no_rest"]["arm_pose"] == run["on"]["arm_pose"] != run["to_rest"]["arm_pose"], (run["on"]["arm_pose"], run["no_rest"]["arm_pose"], run["to_rest"]["arm_pose"]))
        check(f"{name}: ... and no script was started", all((state["source"], state["motors_on"]) == ("None", "0") for state in run.states.values()) and log() == [], log())
        check(f"{name}: Cancel and Esc call it off, and the box stays as it was", all("Switch the motors on" not in controls(run[state]) and run[state]["with_real_arm"] == "1" for state in ("cancelled", "escaped")), controls(run["cancelled"]))


def recorded_here_plays_there(check, root, port):
    """What the sliders do while the world is recorded can be played on the real arm afterwards, here a pretend one, from beginning to end."""
    folder = make_folder(root, "there", {})
    run = simulate(folder, port, [
        "wait 0.3", *PICK_ARM, "click-on Record the world", "wait 0.3", "slide Shoulder pan 0.65", "wait 1.5", "slide Elbow 0.6", "wait 1.5", "state made", "key space", "wait 0.6", "click-on Reset", "wait 0.2",
        *plays_on_arm("take-01"), "wait-for source ArmPlayback 10", "wait 2.5", "state plays", "wait-for source None 60", "wait 0.1", "state end", "quit"], STUDIO, timeout=150)
    check.ran_clean(run)
    check("it was recorded by the bar's button alone", run["made"]["world_is_recorded"] == "take-01" and "take-01" in run.recordings(), (run["made"]["world_is_recorded"], run.recordings()))
    check("the pretend arm plays it", run["plays"]["source"] == "ArmPlayback" and run["plays"]["motors_on"] == "1", run["plays"]["source"])
    check("... to its end, and goes back to rest", run["end"]["status"].startswith("Played take-01. The arm is back at rest"), run["end"]["status"])


def the_question_is_about_what_is_there(check, root, port):
    """The question before a recording is played on the real arm, here a pretend one, goes away when the arm no longer has that recording: after Undo, and in
    another world, also where one of the same name is."""
    begin = [*OPEN_REAL_ARM, "tick Move the real arm", *plays("wave"), "click-on Play physics", "wait 0.1", "state asked"]
    ways = {
        "Undo": ["key cmd-z"],
        "New": ["click-on World", "wait 0.1", "click-on New", "wait 0.1", "click-on Do not save", "wait 0.2", READ, "click-on Home"],
        "another world with a wave of its own": ["click-on World", "wait 0.1", "click-on other", "click-on Open", "wait 0.1", "click-on Do not save", "wait 0.2", READ, "click-on Home"],
    }
    for name, leave in ways.items():
        folder = make_folder(root, f"question-{len(name)}", {"wave": wave(6)})
        write_scene(folder, "other", [], usual=(ARM.replace("/>", ' job="recording" recording="wave"/>'), scene_files.TABLE))
        (folder / "scenes" / "other" / "recordings").mkdir()
        write_recording(folder / "scenes" / "other" / "recordings" / "wave.txt", wave(9))
        (folder / "streamer" / "play_on_arm.py").write_text(f"#!{sys.executable}\n" + PRETEND_SERVOS.format(streamer=str(STREAMER)))
        run = simulate(folder, port, ["wait 0.3", *begin, *leave, "wait 0.2", "state left", "quit"], STUDIO)
        check.ran_clean(run)
        check(f"{name}: it had been asked", "Switch the motors on and play" in controls(run["asked"]), controls(run["asked"]))
        check(f"{name}: then the question is gone, and nothing was started", "Switch the motors on and play" not in controls(run["left"]) and (run["left"]["source"], run["left"]["motors_on"]) == ("None", "0") and not list((folder / "streamer").glob("*.log")), controls(run["left"]))


def as_slow_as_the_world(check, root, port):
    """The sliders move an arm in the world's time. So at a quarter of the speed it is seen moving slowly, and the recording, and with it the real arm, is no faster
    than one that was made at 1x."""
    fastest, seen = {}, {}
    for name, speed in (("¼×", 0.25), ("1×", 1), ("2×", 2)):
        folder = make_folder(root, f"slow-{speed}", {})
        run = simulate(folder, port, [
            "wait 0.3", *PICK_ARM, "click-on Speed", f"click-on {name}", "click-on Record the world", "wait 0.2", "slide Shoulder pan 0.9", f"wait {0.7 / speed}", "state a", f"wait {0.6 / speed}", "state b", "wait 0.2", "key space", "wait 0.6", "quit"], STUDIO)
        check.ran_clean(run)
        samples = stream_angles.load_session(folder / "streamer" / "recordings" / "take-01.txt")
        fastest[name] = max(abs(b[1][PAN] - a[1][PAN]) / (b[0] - a[0]) for a, b in zip(samples, samples[60:]))
        seen[name] = abs(numbers(run["b"], "led_pose")[PAN] - numbers(run["a"], "led_pose")[PAN]) / between(run["a"], run["b"])
    check("the recordings are alike in speed", all(abs(fast / fastest["1×"] - 1) < 0.1 for fast in fastest.values()), fastest)
    check("on screen it goes at the speed of the world", abs(seen["¼×"] / seen["1×"] - 0.25) < 0.05 and abs(seen["2×"] / seen["1×"] - 2) < 0.3, seen)


def saves_what_is_open(check, root, port):
    """A name that was typed on the World page and not taken yet counts there, and for a world that has none. Elsewhere Save and Cmd S are for the world that is open,
    and the name is gone when one comes back. A name that is taken leads to the page where another one can be typed."""
    folder = make_folder(root, "half-typed", {})
    for name in ("mine", "other"): write_scene(folder, name, [])
    type_it = lambda name: ["click-on Home", "click-on World", "wait 0.1", SCENE_NAME, "wait 0.1", f"type ^{name}", "wait 0.1"]
    run = simulate(folder, port, [
        *open_scene("mine"), *type_it("abc"), "click-on Home", *BOX, "key cmd-s", "wait 0.1", READ, "state by_key", *BOX, "click-on Save", "wait 0.1", READ, "state by_button",
        *BOX, *type_it("other"), "click-on Home", "click-on World", "click-on other", "click-on Open", "wait 0.1", "click-on Save it first", "wait 0.1", READ, "wait 0.2", READ, "state left",
        "click-on Home", *NEW, *BOX, *type_it("other"), "click-on Home", "click-on Save", "wait 0.1", READ, "state taken", *type_it("kitchen"), "click-on Home", "click-on Save", "wait 0.1", READ, "state new",
        *BOX, *type_it("copy of it"), "click-on Save", "wait 0.1", READ, "state as_another", "quit"], STUDIO)
    check.ran_clean(run)
    check("Cmd S and Save on Home save the world that is open", all((run[state]["scene"], run[state]["status"], run[state]["scene_unsaved"]) == ("mine", "Saved mine.", "0") for state in ("by_key", "by_button")), (run["by_key"]["status"], run["by_button"]["status"]))
    check("... and so does Save it first", run["left"]["scene"] == "other" and (folder / "scenes" / "mine" / "scene.xml").read_text().count('shape="box"') == 3 and not (folder / "scenes" / "abc").exists(), (run["left"]["scene"], controls(run["left"])))
    check("a taken name for a new world is refused where another one can be typed", (run["taken"]["shown"], run["taken"]["scene"]) == ("World", "") and run["taken"]["status"].endswith("Pick another name."), (run["taken"]["shown"], run["taken"]["status"]))
    check("a new world gets the name that was typed for it", run["new"]["scene"] == "kitchen", run["new"]["status"])
    check("on the World page a typed name makes another world", run["as_another"]["scene"] == "copy of it" and (folder / "scenes" / "kitchen").exists(), run["as_another"]["status"])

    before = (folder / "scenes" / "other" / "scene.xml").read_bytes()
    for what, leave in {"Save it first": ["click-on Home", "click-on World", "click-on mine", "click-on Open"], "Save and quit": ["close"]}.items():
        run = simulate(folder, port, ["wait 0.3", *BOX, *type_it("other"), *leave, "wait 0.2", f"state asked_{what[-4:]}", f"click-on {what}", "wait 0.1", READ, "wait 0.5", f"state stayed_{what[-4:]}", "quit"], STUDIO)
        check.ran_clean(run)
        asked, stayed = run[f"asked_{what[-4:]}"], run.states.get(f"stayed_{what[-4:]}")
        check(f"{what} under a taken name: it asked, and the world stays open, still not saved", what in controls(asked) and "Pick another name." not in asked["status"] and stayed and (stayed["scene"], stayed["scene_unsaved"]) == ("", "1") and "box-1" in menu_state.things(stayed) and stayed["status"].endswith("Pick another name."), stayed["status"] if stayed else "it left")
    check("... and the one that has the name is as it was", (folder / "scenes" / "other" / "scene.xml").read_bytes() == before, "")

    for how, away in {"another page": ["click-on Home", "wait 0.1", "click-on World"], "the hidden menu": ["click-on Hide menu", "wait 0.4", "click-on World"]}.items():
        folder = make_folder(root, f"given-up-{len(how)}", {})
        write_scene(folder, "mine", [])
        back = simulate(folder, port, [*open_scene("mine"), *BOX, *type_it("abc"), "state typed", *away, "wait 0.4", "state back", "click-on Save", "wait 0.1", READ, "state saved", "quit"], STUDIO)
        check.ran_clean(back)
        check(f"a name that was not taken is gone after {how}, and Save there is for the world that is open", says(back["typed"], "abc") and not says(back["back"], "abc") and sum(text.words == "mine" for text in texts(back["back"])) == 2 and back["back"]["shown"] == "World" and (back["saved"]["scene"], back["saved"]["scene_unsaved"]) == ("mine", "0") and not (folder / "scenes" / "abc").exists(),
          (back["back"]["shown"], [text.words for text in texts(back["back"])], back["saved"]["scene"]))


def two_clicks_are_for_one_button(check, root, port):
    """The second of two quick clicks at one place is for the button that the first one pressed, never for one that came to stand there meanwhile."""
    folder = make_folder(root, "two-clicks", {})
    (folder / "streamer" / "drive_arm.py").write_text(f"#!{sys.executable}\n" + PRETEND_SERVOS.format(streamer=str(STREAMER)))
    begin = ["wait 0.3", *SWITCH_ON, "wait-for have_ranges 1 10", "wait 0.3"]
    twice = lambda at: [f"click {at[0]:.0f} {at[1]:.0f}", "wait 0.15", f"click {at[0]:.0f} {at[1]:.0f}"]
    where = simulate(folder, port, [*begin, "state on", "click-on Stop: back to rest", "wait-for source None 30", "state off", "quit"], STUDIO)
    check.ran_clean(where)
    stop = next(text for text in texts(where["on"]) if text.words == "Stop: back to rest")
    at = ((stop.left + stop.right) / 2, (stop.top + stop.bottom) / 2)
    run = simulate(folder, port, [*begin, *twice(at), "wait 0.3", "state stopping", "wait-for source None 30", "state stopped", "untick Move the real arm", "quit"], STUDIO)
    check.ran_clean(run)
    check("two clicks on Stop send the arm to rest and start nothing", run["stopping"]["asked_to_finish"] == "1" and all(state["physics"] == "off" and state["jobs_on"] == "0" for state in run.states.values()) and run["stopped"]["motors_on"] == "0", (run["stopping"]["physics"], run["stopped"]["motors_on"]))
    play = next(text for text in texts(where["off"]) if text.words == "Play")
    at = ((play.left + play.right) / 2, (play.top + play.bottom) / 2)
    run = simulate(folder, port, ["wait 0.3", *twice(at), "wait 0.3", "state played", f"click {at[0]:.0f} {at[1]:.0f}", "wait 0.1", "state paused", "quit"], STUDIO)
    check.ran_clean(run)
    check("two on Play play, and one more pauses", (run["played"]["physics"], run["paused"]["physics"]) == ("playing", "paused"), (run["played"]["physics"], run["paused"]["physics"]))

    folder = make_folder(root, "two-clicks-ask", {"wave": wave(4)})
    (folder / "streamer" / "play_on_arm.py").write_text(f"#!{sys.executable}\n" + PRETEND_SERVOS.format(streamer=str(STREAMER)))
    begin = [*OPEN_REAL_ARM, "tick Move the real arm", *plays("wave"), "wait 0.1"]
    where = simulate(folder, port, [*begin, "state ready", "quit"], STUDIO)
    check.ran_clean(where)
    play = next(text for text in texts(where["ready"]) if text.words == "Play")
    at = ((play.left + play.right) / 2, (play.top + play.bottom) / 2)
    run = simulate(folder, port, [*begin, *twice(at), "wait 0.6", "state asked", f"click {at[0]:.0f} {at[1]:.0f}", "wait 0.6", "state once_more", "quit"], STUDIO)
    check.ran_clean(run)
    check("two on Play with the real arm ticked only ask", run["asked"]["page"] == "ConfirmArmPlayback" and run["asked"]["motors_on"] == "0" and not list((folder / "streamer").glob("*.log")), (run["asked"]["page"], run["asked"]["motors_on"]))
    check("... and a click there later does not say yes either", run["once_more"]["page"] == "ConfirmArmPlayback" and run["once_more"]["motors_on"] == "0" and all(says(run[state], "Switch the motors on and play") for state in ("asked", "once_more")), (run["once_more"]["page"], run["once_more"]["motors_on"]))


def saves_the_arm_as_shown(check, root, port):
    """After the real arm was moved the one on screen stands where that one ended. Saved, the world has it so, and not as its sliders had placed it before."""
    folder = make_folder(root, "as-shown", {})
    (folder / "streamer" / "drive_arm.py").write_text(f"#!{sys.executable}\n" + PRETEND_SERVOS.format(streamer=str(STREAMER)))
    write_scene(folder, "other", [])
    run = simulate(folder, port, [
        "wait 0.3", "click-on SO-101", "wait 0.1", "slide Shoulder pan 0.8", "slide Elbow 0.4", "wait 3", "state placed", *save_as("mine"), *SWITCH_ON, "wait-for have_ranges 1 10", "wait 0.3", "slide Shoulder pan 0.3", "wait 3", "state driven",
        "click-on Stop: back to rest", "wait-for source None 30", "untick Move the real arm", "wait 0.3", "state ended", "key cmd-s", "wait 0.1", READ, "state saved",
        "click-on World", "click-on other", "click-on Open", "wait 0.1", READ, "click-on mine", "click-on Open", "wait 0.1", READ, "state opened", "quit"], STUDIO, timeout=150)
    check.ran_clean(run)
    pose = {name: test_play_arm.pose(run[name]) for name in run.states}
    check("the real arm ended somewhere else than its sliders had placed it", apart(pose["ended"], pose["placed"]) > 30 and run["ended"]["motors_on"] == "0", (pose["placed"], pose["ended"]))
    check("saving moves it by no more than to its rest, which the real one hardly missed", apart(pose["saved"], pose["ended"]) < 3 and run["saved"]["scene_unsaved"] == "0", pose["saved"])
    check("opened again it stands as it was shown", apart(pose["opened"], pose["saved"]) < 3, (pose["saved"], pose["opened"]))


def always_within_reach(check, root, port):
    """What stands beside the thing is there in the wrist view too. Where the view has no room for it, it stands in the menu, and nothing covers the menu."""
    folder = make_folder(root, "within-reach", {})
    write_scene(folder, "ball", [scene_files.part("ball", "ball", (0.06,) * 3, (0.25, 0.1, 0.3))])
    for size in ((1280, 800), (640, 480), (400, 300)):
        what = f"{size[0]} x {size[1]}"
        run = simulate(folder, port, [*open_scene("ball"), "click-on ball", "wait 0.1", "state picked", "key 5", "wait 0.8", "state wrist", f"shot wrist{size[0]}", "click-on Put down", "wait 0.2", "state down", "click-on Copy", "wait 0.2", "state copied", "quit"], STUDIO + ["--size", *size])
        check.ran_clean(run)
        for name in ("picked", "wrist"):
            state = run[name]
            check(f"{what}, {name}: all of them are there", {"Grab", "Copy", "Delete", "Anchor", "Put down"} <= set(controls(state)), controls(state))
            buttons = box_of(state, "buttons_at_thing")
            check(f"{what}, {name}: they are in the view, or in the menu", buttons[2] <= number(state, "view_width") if buttons else size[0] < 1000, buttons)
            if size[0] > 400: is_tidy(check, f"{what}, {name}", state)
        check(f"{what}: Put down and Copy work from the wrist view", run["wrist"]["from_wrist"] == run["copied"]["from_wrist"] == "1" and menu_state.things(run["down"])["ball"].place[2] < 10 and len(menu_state.things(run["copied"])) == len(menu_state.things(run["down"])) + 1, (run["down"]["status"], run["copied"]["status"]))


def records_beside_the_real_arm(check, root, port):
    """A recording of the world says whether the real arm, here a pretend one, moves along. Its button names Space only while Space does what the button says."""
    folder = make_folder(root, "beside-real-arm", {})
    run = simulate(folder, port, [
        "wait 0.3", *SWITCH_ON, "wait-for have_ranges 1 10", "wait 0.3", "click-on Record the world", "wait 0.6", "slide Shoulder pan 0.6", "wait 1", "state driven", "key space", "wait 0.2", "state space",
        "wait-for source None 30", "wait 0.2", "state at_rest", "key space", "wait 0.6", "state saved", "quit"], STUDIO)
    check.ran_clean(run)
    said = {name: " ".join(text.words for text in texts(state)) for name, state in run.states.items()}
    driven, space, at_rest = run["driven"], run["space"], run["at_rest"]
    check("the world is recorded while the real arm follows the sliders", (driven["motors_on"], driven["world_is_recorded"]) == ("1", "take-01"), (driven["motors_on"], driven["world_is_recorded"]))
    check("... which is said", "The real arm moves too." in said["driven"] and "On screen only" not in said["driven"], said["driven"])
    check("... and the button that saves names no key", bool(written(driven, "Stop and save")) and not shows_key(driven, "Stop and save", "Space"), said["driven"])
    check("Space sends the arm to rest then, and the recording goes on", (space["asked_to_finish"], space["world_is_recorded"]) == ("1", "take-01"), (space["asked_to_finish"], space["world_is_recorded"]))
    check("with the motors off it is on screen only", (at_rest["motors_on"], at_rest["world_is_recorded"]) == ("0", "take-01") and "On screen only." in said["at_rest"] and "The real arm" not in said["at_rest"], said["at_rest"])
    check("... and the button names the key", shows_key(at_rest, "Stop and save", "Space"), said["at_rest"])
    check("... which saves", run["saved"]["world_is_recorded"] == "" and "take-01" in run["saved"]["recordings"], (run["saved"]["world_is_recorded"], run["saved"]["recordings"]))


def pauses_only_physics(check, root, port):
    """Pause holds the things in the world and not the real arm, here a pretend one. While its motors are on the button says so, and names no key as Space is for the arm then."""
    folder = make_folder(root, "pause-physics", {})
    run = simulate(folder, port, ["wait 0.3", "click-on Play physics", "wait 0.3", "state plain", *SWITCH_ON, "wait-for have_ranges 1 10", "wait 0.3", "state powered", "click-on Pause physics", "wait 0.2", "state paused",
                                    "slide Shoulder pan 0.8", "wait 1.5", "state moved", "quit"], STUDIO)
    check.ran_clean(run)
    shown = {name: [text.words for text in texts(state)] for name, state in run.states.items()}
    check("with the motors off it is Pause, with its key", bool(written(run["plain"], "Pause")) and shows_key(run["plain"], "Pause", "Space") and "Pause physics" not in shown["plain"], shown["plain"])
    check("with the motors on it is Pause physics, without one", (run["powered"]["motors_on"], run["powered"]["physics"]) == ("1", "playing") and "Pause physics" in shown["powered"] and not {"Pause", "Space"} & set(shown["powered"]), shown["powered"])
    folder = world(root, "pause-no-physics", {ONE: ("sliders",), TWO: ("recording", "left")})
    off = simulate(folder, free_port(), [*open_scene("arms"), "untick Physics", *SWITCH_ON, "wait-for have_ranges 1 10", "wait 0.3", "click-on Play physics", "wait 0.3", "state plays", "quit"], STUDIO)
    check.ran_clean(off)
    words = [text.words for text in texts(off["plays"])]
    check("without physics it is only the recordings on screen that pause, so there it is Pause", (off["plays"]["motors_on"], off["plays"]["physics"], off["plays"]["jobs_going"]) == ("1", "off", "1") and "Pause" in words and "Pause physics" not in words, words)
    check("... and that is what it does: the arm still follows the sliders", (run["paused"]["physics"], run["moved"]["physics"], run["moved"]["motors_on"]) == ("paused", "paused", "1") and apart(test_play_arm.pose(run["moved"]), test_play_arm.pose(run["paused"])) > 5, (run["moved"]["physics"], test_play_arm.pose(run["moved"])))


def leaves_when_the_arm_is_there(check, root, port):
    """Who leaves while an arm is on its way to its sliders saves it where they are, or where something stops it, and not halfway."""
    def two_worlds(name: str) -> pathlib.Path:
        folder = make_folder(root, name.replace(" ", "-"), {})
        for world in ("mine", "other"): write_scene(folder, world, [])
        return folder

    arrived = ["wait 0.2", "wait-for chosen_moving 0 20", "wait 0.2"]
    leave = {"Save and quit": ["close"], "Save it first": ["click-on World", "click-on other", "click-on Open"]}
    ways = {"free": ([], "slide Shoulder pan 0.95"), "stopped by the table": (["slide Elbow 0.3", *arrived], "slide Shoulder lift 1")}
    for what, (before, slide) in ways.items():
        begin = [*open_scene("mine"), *PICK_ARM, "wait 0.1", *before, "state start", slide]
        there = simulate(two_worlds(f"there {what}"), port, [*begin, *arrived, "state there", "quit"], STUDIO)
        check.ran_clean(there)
        goal = test_play_arm.pose(there["there"])
        there_free = there["there"] if what == "free" else there_free
        for button, steps in leave.items():
            how, folder = f"{button}, {what}", two_worlds(f"{button} {what}")
            run = simulate(folder, port, [*begin, "wait 0.1", *steps, "wait 0.1", "state asked", f"click-on {button}", "wait 0.1", "state waits", "wait 12", "state later", "quit"], STUDIO)
            check.ran_clean(run)
            asked = run["asked"]
            check(f"{how}: it asked while the arm was on its way", button in controls(asked) and asked["chosen_moving"] == "1" and apart(test_play_arm.pose(asked), goal) > 5, (asked["chosen_moving"], test_play_arm.pose(asked), goal))
            check(f"{how}: ... and says what it waits for", "as soon as its arm stands still" in run["waits"]["status"], run["waits"]["status"])
            check(f"{how}: it left", "later" not in run.states if button == "Save and quit" else (run["later"]["scene"], run["later"]["scene_unsaved"]) == ("other", "0"), list(run.states))
            opened = simulate(folder, port, [*open_scene("mine"), "state opened", "quit"], STUDIO)
            check.ran_clean(opened)
            check(f"{how}: the arm is saved where it came to stand", apart(test_play_arm.pose(opened["opened"]), goal) < 0.5 and apart(goal, test_play_arm.pose(run["start"])) > 10, (test_play_arm.pose(opened["opened"]), goal))
    check("the table did stop it, short of its slider's end", test_play_arm.pose(there["there"])[1] < 95, test_play_arm.pose(there["there"]))

    begin = [*open_scene("mine"), *PICK_ARM, "wait 0.1", "slide Shoulder pan 0.95", "wait 0.1", "close", "wait 0.1", "click-on Save and quit", "wait 0.1"]
    for how, no in {"Cancel": ["click-on Cancel"], "Esc": ["key esc"], "Esc in a search": ["click-on Toolbox", "wait 0.1", TOOLBOX_SEARCH, "wait 0.1", "key esc"]}.items():
        folder = two_worlds(how.replace(" ", "-"))
        file = folder / "scenes" / "mine" / "scene.xml"
        as_it_was = file.read_bytes()
        run = simulate(folder, port, [*begin, *no, "wait 0.1", "state stayed", "wait 6", "state later", "quit"], STUDIO)
        check.ran_clean(run)
        check(f"{how} while it waits: the world stays open and nothing is saved", "later" in run.states and (run["later"]["scene"], run["later"]["scene_unsaved"]) == ("mine", "1") and "Save and quit" not in controls(run["stayed"]) and file.read_bytes() == as_it_was, list(run.states))

    goes = [*open_scene("mine"), *PICK_ARM, "wait 0.1", "slide Shoulder pan 0.95", "wait 0.1"]
    low = ["resize 640 480", "wait 0.2"]
    def world_with_a_recording(name: str) -> pathlib.Path:
        folder = two_worlds(name)
        (folder / "scenes" / "mine" / "recordings").mkdir()
        write_recording(folder / "scenes" / "mine" / "recordings" / "wave.txt", wave(4))
        return folder

    where = simulate(world_with_a_recording("where"), port, [*goes, "close", "wait 0.1", "state asked", *low, "state asked_low", "quit"], STUDIO)
    check.ran_clean(where)
    def click(state: str, down: float) -> str:
        save = next(text for text in texts(where[state]) if text.words == "Save and quit")
        return f"click {(save.left + save.right) / 2:.0f} {(save.top + save.bottom) / 2 + down:.0f}"
    middle, edge = click("asked", 0), click("asked_low", 14)
    again = {"a second click at the same place, some time later": [middle, "wait 0.7", middle], "two clicks at the button's lower edge in a small window": [*low, edge, "wait 0.7", edge],
             "closing the window once more": [middle, "wait 0.3", "close"]}
    for n, (how, steps) in enumerate(again.items()):
        folder = world_with_a_recording(f"again {n}")
        run = simulate(folder, port, [*goes, "close", "wait 0.1", *steps, "wait 0.1", "state waits", "wait 12", "state later", "quit"], STUDIO)
        check.ran_clean(run)
        opened = simulate(folder, port, [*open_scene("mine"), "state opened", "quit"], STUDIO)
        check.ran_clean(opened)
        pan = test_play_arm.pose(opened["opened"])[0]
        check(f"{how} changes nothing: it waits, saves and quits", "waits" in run.states and "later" not in run.states and abs(pan - test_play_arm.pose(there_free)[0]) < 0.5, (list(run.states), pan))


def a_repeated_touch_never_starts_the_motors(check, root, port):
    for width, height in SIZES:
        folder = make_folder(root, f"repeat-{width}", {})
        args = STUDIO + ["--size", width, height]
        begin = ["wait 0.3", "click-on SO-101", "click-on Real arm", "tick Move the real arm", f"wheel {width - 230} {height - 200} -12", "wait 0.1", "state sliders"]
        click = f"click {width - 200} 249"
        run = simulate(folder, port, [*begin, click, "wait 0.2", click, "wait 0.8", "state again", "quit"], args)
        check.ran_clean(run)
        lift = written(run["sliders"], "Shoulder lift")
        check(f"{width}: the pointer is on Shoulder lift", len(lift) == 1 and lift[0].top < 249 < lift[0].bottom, lift)
        again = run["again"]
        check(f"{width}: clicking there again leaves the question open and the motors off",
          (again["page"], again["motors_on"], again["source"]) == ("ConfirmEdit", "0", "None"), (again["page"], again["source"]))
        switch = written(again, "Switch the motors on")
        if not check(f"{width}: the switch is in sight and away from the click", len(switch) == 1 and switch[0].bottom < height and abs((switch[0].top + switch[0].bottom) / 2 - 249) > 20, switch): continue
        at = switch[0]
        confirm = f"click {(at.left + at.right) / 2:.0f} {(at.top + at.bottom) / 2:.0f}"
        run = simulate(folder, port, [*begin, click, click, "wait 0.6", "state twice", confirm, "wait-for motors_on 1 10", "state on",
                                        "click-on Stop: back to rest", "wait-for source None 30", "quit"], args)
        check.ran_clean(run)
        check(f"{width}: only a separate click on the switch starts the pretend motors", (run["twice"]["motors_on"], run["on"]["motors_on"]) == ("0", "1"), run["twice"]["status"])

        elbow = f"click {width - 200} 283"
        run = simulate(folder, port, [*begin, elbow, "key tab", "wait 0.2", "key tab", "wait 0.2", elbow, "wait 0.6", "state back", "quit"], args)
        check.ran_clean(run)
        check(f"{width}: after the question moves out over the view and back the same click still cannot confirm",
          (run["back"]["page"], run["back"]["motors_on"]) == ("ConfirmEdit", "0"), run["back"]["status"])

        folder = make_folder(root, f"repeat-ball-play-{width}", {"wave": wave(4)})
        play = f"click {width - 300} 36"
        run = simulate(folder, port, ["wait 0.3", *OPEN_REAL_ARM, "tick Move the real arm", "state ready", "dragball 0 0", "wait 1.5", "dragball 0 0", "wait 1.5", "state ball",
                                        "key esc", *plays("wave"), play, "wait 0.6", play, "wait 0.3", "state play", "quit"], args)
        check.ran_clean(run)
        check(f"{width}: touching the ball twice only asks", (run["ball"]["page"], run["ball"]["motors_on"], run["ball"]["arm_pose"]) ==
          ("ConfirmEdit", "0", run["ready"]["arm_pose"]), run["ball"]["status"])
        check(f"{width}: pressing Play twice only asks", (run["play"]["page"], run["play"]["motors_on"], run["play"]["physics"]) ==
          ("ConfirmArmPlayback", "0", "off"), run["play"]["status"])


def cancel_stays_in_its_place(check, root, port):
    """The world is recorded, and that ends while it is asked whether the motors may go on, here pretend ones. The question stays where it is then: a click where
    Cancel was must never be one on the button that switches them on."""
    for size in SIZES:
        folder = make_folder(root, f"stays-{size[0]}", {})
        run = simulate(folder, port, [
            "wait 0.3", *OPEN_REAL_ARM, "tick Move the real arm", "click-on Record the world", "wait 0.4", "slide Shoulder pan 0.7", "wait 0.2", "state asked", "click-on Stop and save the world", "wait 0.6", "state saved", "quit"],
            STUDIO + ["--size", *size])
        check.ran_clean(run)
        asked, saved = run["asked"], run["saved"]
        buttons = lambda state: [(text.words, text.left, text.top) for text in texts(state) if text.words in ("Cancel", "Switch the motors on")]
        check(f"{size[0]} x {size[1]}: it is asked while the world is recorded, and still once that is saved", (asked["world_is_recorded"], saved["world_is_recorded"]) == ("take-01", "") and len(buttons(asked)) == len(buttons(saved)) == 2, (buttons(asked), buttons(saved)))
        check(f"{size[0]} x {size[1]}: both buttons stay where they were", buttons(asked) == buttons(saved), (buttons(asked), buttons(saved)))
        cancel = next(text for text in texts(asked) if text.words == "Cancel")
        run = simulate(make_folder(root, f"clicks-{size[0]}", {}), port, [
            "wait 0.3", *OPEN_REAL_ARM, "tick Move the real arm", "click-on Record the world", "wait 0.4", "slide Shoulder pan 0.7", "wait 0.2", "click-on Stop and save the world", "wait 0.6",
            f"click {(cancel.left + cancel.right) / 2:.0f} {(cancel.top + cancel.bottom) / 2:.0f}", "wait 0.6", "state clicked", "quit"], STUDIO + ["--size", *size])
        check.ran_clean(run)
        check(f"{size[0]} x {size[1]}: a click where Cancel was cancels", (run["clicked"]["page"], run["clicked"]["source"], run["clicked"]["motors_on"]) == ("Main", "None", "0"), (run["clicked"]["page"], run["clicked"]["source"]))


def saves_an_arm_that_is_there(check, root, port):
    """Save, with its button or its key, waits for an arm that is on its way to its sliders. What is saved is where they are and not halfway."""
    def two_worlds(name: str) -> pathlib.Path:
        folder = make_folder(root, name, {})
        for world in ("mine", "other"): write_scene(folder, world, [])
        return folder

    ways = {"its button on Home": ["click-on Save"], "its key": ["key cmd-s"], "its button on World": ["click-on World", "wait 0.1", "click-on Save"]}
    for n, (how, save) in enumerate(ways.items()):
        folder = two_worlds(f"save-{n}")
        run = simulate(folder, port, [*open_scene("mine"), *PICK_ARM, "wait 0.1", "state start", "slide Shoulder pan 0.95", *save, "wait 0.1", "state waits", "wait-for chosen_moving 0 20", READ, "wait 0.2", "state saved", "quit"], STUDIO)
        check.ran_clean(run)
        check(f"{how}: it says what it waits for", run["waits"]["chosen_moving"] == "1" and "as soon as its arm stands still" in run["waits"]["status"], run["waits"]["status"])
        check(f"{how}: then it is saved", (run["saved"]["scene_unsaved"], run["saved"]["status"]) == ("0", "Saved mine."), (run["saved"]["scene_unsaved"], run["saved"]["status"]))
        opened = simulate(folder, port, [*open_scene("mine"), "state opened", "quit"], STUDIO)
        check.ran_clean(opened)
        check(f"{how}: opened again the arm is where the slider sent it", test_play_arm.pose(run["saved"])[0] > 90 and apart(test_play_arm.pose(opened["opened"]), test_play_arm.pose(run["saved"])) < 0.5, (test_play_arm.pose(run["saved"]), test_play_arm.pose(opened["opened"])))

    folder = two_worlds("save-as")
    file = folder / "scenes" / "mine" / "scene.xml"
    as_it_was = file.read_bytes()
    run = simulate(folder, port, [*open_scene("mine"), *PICK_ARM, "wait 0.1", "slide Shoulder pan 0.95", "click-on World", SCENE_NAME, "wait 0.1", "type ^copy", "click-on Save", "wait 0.1", "close", "wait 0.1", "click-on Save and quit", "wait 12", "state later", "quit"], STUDIO)
    check.ran_clean(run)
    check("Save under another name, then Save and quit before the arm is there: it is that name that is saved, and the world of before stays as it was",
      "later" not in run.states and (folder / "scenes" / "copy" / "scene.xml").exists() and file.read_bytes() == as_it_was, sorted(path.name for path in (folder / "scenes").iterdir()))

    folder = two_worlds("save-left")
    files = {name: folder / "scenes" / name / "scene.xml" for name in ("mine", "other")}
    before = {name: file.read_bytes() for name, file in files.items()}
    run = simulate(folder, port, [*open_scene("mine"), *PICK_ARM, "wait 0.1", "slide Shoulder pan 0.95", "click-on Save", "wait 0.1", "click-on World", "click-on other", "click-on Open", "wait 0.1", "click-on Do not save", "wait 0.2", READ, "wait 5", "state left", "quit"], STUDIO)
    check.ran_clean(run)
    check("who leaves without saving before the arm is there changes neither world", run["left"]["scene"] == "other" and before == {name: file.read_bytes() for name, file in files.items()}, run["left"]["scene"])


def physics_waits_for_save(check, root, port):
    ways = {"Home": ["click-on Save"], "World": ["click-on World", "click-on Save"], "Cmd-S": ["key cmd-s"]}
    args = STUDIO + ["--size", 900, 600]
    for how, action in (("Home", "click-on Play physics"), ("World", "click-on Play physics"), ("Cmd-S", "step"), ("Cmd-S", "key space"),
                        ("Home", "click-on Record the world"), ("Cmd-S", "click-on Grab")):
        folder = make_folder(root, f"wait-{how}-{action.replace(' ', '-')}", {})
        start, pick = ["wait 0.3"], []
        if action == "click-on Grab":
            write_scene(folder, "world-01", [scene_files.part("cube", "box", (0.03,) * 3, (0.2, 0.0, TABLE_TOP))])
            start, pick = open_scene("world-01"), ["click-on cube"]
        run = simulate(folder, port, [*start, "click-on SO-101", "slide Shoulder pan 1", *ways[how], "wait 0.1", *pick, "state waiting", action,
                                        "wait 0.2", "state tried", READ, "wait 0.2", "state saved", "quit"], args)
        check.ran_clean(run)
        what = f"{how}, then {action}"
        waiting, tried, saved = (run[name] for name in ("waiting", "tried", "saved"))
        check(f"{what}: Save was waiting for the arm", waiting["chosen_moving"] == waiting["scene_busy"] == "1" and test_play_arm.pose(waiting)[0] < 90, waiting["status"])
        if pick: check(f"{what}: the arm could otherwise grab the cube", waiting["grab_why_not"] == "", waiting["grab_why_not"])
        check(f"{what}: the arm goes on without starting physics, a recording or a grab",
          (tried["physics"], tried["world_is_recorded"], tried["grab_at_work"], tried["chosen_moving"], tried["scene_busy"]) == ("off", "", "0", "1", "1"), (tried["physics"], tried["status"]))
        check(f"{what}: the world is saved", (saved["scene"], saved["scene_unsaved"], saved["chosen_moving"]) == ("world-01", "0", "0"), saved["status"])
        opened = simulate(folder, port, [*open_scene("world-01"), "state opened", "quit"], args)
        check.ran_clean(opened)
        check.near(f"{what}: a fresh run finds the arm at 110 degrees", test_play_arm.pose(opened["opened"])[0], 110, 0.1)

    folder = make_folder(root, "save-at-table", {})
    write_scene(folder, "mine", [])
    run = simulate(folder, port, [*open_scene("mine"), "click-on SO-101", "slide Elbow 0.3", "wait-for chosen_moving 0 20", "state before",
                                    "slide Shoulder lift 1", "key cmd-s", "state waits", "click-on Play physics", READ, "state stopped", "quit"], args)
    check.ran_clean(run)
    stopped = run["stopped"]
    check("Save waits even on the way to the table", run["waits"]["scene_busy"] == run["waits"]["chosen_moving"] == "1", run["waits"]["status"])
    check("it finishes at the table with physics off", (stopped["physics"], stopped["chosen_moving"], stopped["scene_unsaved"]) == ("off", "0", "0")
      and test_play_arm.pose(run["before"])[1] + 10 < test_play_arm.pose(stopped)[1] < 95, test_play_arm.pose(stopped))
    opened = simulate(folder, port, [*open_scene("mine"), "state opened", "quit"], args)
    check.ran_clean(opened)
    check("it opens where the table stopped the arm", apart(test_play_arm.pose(opened["opened"]), test_play_arm.pose(stopped)) < 0.5, test_play_arm.pose(opened["opened"]))


def renaming_does_not_cancel_save(check, root, port):
    folder = make_folder(root, "rename-during-save", {})
    args = STUDIO + ["--size", 900, 600]
    rename = ["click-on Rename", "type ^Two", "key enter"]
    run = simulate(folder, port, ["wait 0.3", *save_as("One"), "click-on SO-101", "click-on Red", "slide Shoulder pan 1", "key cmd-s",
                                    "click-on World", "click-on One", "state waiting", *rename, "wait-for chosen_moving 0 20", READ, "state saved", *rename, "wait 0.2", "state renamed", "quit"], args)
    check.ran_clean(run)
    waiting, saved, renamed = (run[name] for name in ("waiting", "saved", "renamed"))
    check("Rename was tried during the save", waiting["scene_busy"] == waiting["chosen_moving"] == "1", waiting["status"])
    check("Rename waits until One is saved", (saved["scene"], saved["scene_unsaved"]) == ("One", "0"), (saved["scene"], saved["status"]))
    check("then it can be renamed", (renamed["scene"], renamed["scene_unsaved"]) == ("Two", "0"), renamed["status"])
    opened = simulate(folder, port, [*open_scene("Two"), "state opened", "quit"], args)
    check.ran_clean(opened)
    arm = menu_state.things(opened["opened"])["SO-101"]
    check("Two opens with the red arm", arm.color == menu_state.things(waiting)["SO-101"].color and not arm.is_plain, arm.color)
    check.near("... at 110 degrees", test_play_arm.pose(opened["opened"])[0], 110, 0.1)


def gripper_after_the_motors_stop(check, root, port):
    folder = make_folder(root, "gripper-after-stop", {})
    run = simulate(folder, port, [
        "wait 0.3", *OPEN_REAL_ARM, "tick Move the real arm", "slide Shoulder pan 0.7", "click-on Switch the motors on", "wait 0.9", "state on",
        "click-on Stop: back to rest", "wait 1.3", "wait-for source None 20", "untick Move the real arm", "wait 0.2", "state off", *save_as("rests"), READ, "state kept", "slide Gripper 0.3", "wait 0.1", "state trying",
        "wait-for chosen_moving 0 10", "state opened", "key cmd-z", "wait 0.3", "state undone", "quit"], STUDIO + ["--size", 1280, 800])
    check.ran_clean(run)
    again = simulate(folder, port, [*open_scene("rests"), "click-on SO-101", "wait 0.2", "state fresh", "slide Gripper 0.3", "wait 0.1", "wait-for chosen_moving 0 10", "state moved", "quit"], STUDIO)
    check.ran_clean(again)
    rested = numbers(run["off"], "last_sample")
    for name, state in (("the sliders show that pose too", numbers(run["off"], "slider_goal")), ("saved, it stays there", numbers(run["kept"], "last_sample")),
                        ("opened again, it stands there", numbers(again["fresh"], "last_sample")), ("undo brings it back there", numbers(run["undone"], "last_sample"))):
        check(name, max(abs(a - b) for a, b in zip(state, rested)) < 1e-3, state)
    check("after undo the world is as it was saved", (run["kept"]["scene_unsaved"], run["opened"]["scene_unsaved"], run["undone"]["scene_unsaved"]) == ("0", "1", "0"), run["undone"]["scene_unsaved"])
    check.near("in the opened world the gripper moves as well", test_play_arm.pose(again["moved"])[5], 0.3, 0.001)
    off, opened = run["off"], run["opened"]
    check("the pretend motors ran and returned to rest", (run["on"]["motors_on"], off["back_at_rest"], off["motors_on"], off["with_real_arm"]) == ("1", "1", "0", "0"), off["status"])
    check("the gripper moves without a table warning", run["trying"]["toast"] != "The table is in the way" and test_play_arm.pose(run["trying"])[5] > test_play_arm.pose(off)[5], run["trying"]["toast"])
    check.near("the gripper reaches 30 percent without another trip to rest", test_play_arm.pose(opened)[5], 0.3, 0.001)
    check("the arm is shown where its motors left it until a slider moves it", max(abs(a - b) for a, b in zip(numbers(off, "last_sample"), A_rest_of_servos())) < 1e-3, off["last_sample"])
    check("... and then stays clear of the table", all(number(run[name], "arm_depth") <= 0 for name in ("trying", "opened")), [run[name]["arm_depth"] for name in ("trying", "opened")])


def says_which_and_what(check, root, port):
    """The words about the real arm, here a pretend one, say which recording it plays and which arm on screen it follows, and offer nothing that is not there."""
    folder = make_folder(root, "which", {"wave": wave(4), "gone": wave(4)})
    run = simulate(folder, port, [
        "wait 0.3", *OPEN_REAL_ARM, "tick Move the real arm", *plays("wave"), "click-on Play physics", "wait 0.2", "state asked", "click-on Cancel", *plays("gone"), "click-on Workspace", "click-on gone", "click-on Delete recording", "click-on Delete", "wait 0.4",
        "click-on Play physics", "wait 0.3", "state gone", "quit"], STUDIO)
    check.ran_clean(run)
    check("the question names the recording", run["asked"]["page"] == "ConfirmArmPlayback" and "Then it plays wave." in run["asked"]["status"], run["asked"]["status"])
    check("one that was deleted is not offered to the real arm", (run["gone"]["page"], run["gone"]["source"], run["gone"]["motors_on"]) == ("Main", "None", "0") and "Switch the motors on and play" not in controls(run["gone"]) and "gone is not there" in run["gone"]["status"], (run["gone"]["page"], run["gone"]["status"]))

    folder = world(root, "whose", {ONE: ("sliders",), TWO: ("sliders",)})
    run = simulate(folder, port, [*open_scene("arms"), *SWITCH_ON, "wait-for have_ranges 1 10", "wait 0.3", f"click-on {TWO}", "wait 0.2", "state other", "quit"], STUDIO)
    check.ran_clean(run)
    check("with two arms it is said whose sliders the real one follows", (run["other"]["motors_on"], run["other"]["chosen_arm"]) == ("1", TWO) and "The real arm follows the sliders of SO-101." in " ".join(text.words for text in texts(run["other"])), texts(run["other"])[:4])

    folder = make_folder(root, "typed", {})
    run = simulate(folder, port, ["wait 0.3", "click-on Record the world", "wait 0.3", "click-on Toolbox", "wait 0.1", "state before", TOOLBOX_SEARCH, "wait 0.1", "type box", "wait 0.1", "state typing", "click-on View", "wait 0.1", "state after", "quit"], STUDIO)
    check.ran_clean(run)
    check("Stop and save names Space, but not while Space is typed into a box", [shows_key(run[name], "Stop and save", "Space") for name in ("before", "typing", "after")] == [True, False, True], texts(run["typing"])[:4])

    folder = make_folder(root, "none", {})
    run = simulate(folder, port, ["wait 0.3", *PICK_ARM, "click-on Delete", "wait 0.2", *BOX, "click-on Workspace", "wait 0.1", "state none", "click-on Record the world", "wait 0.6", "state recorded", "quit"], STUDIO)
    check.ran_clean(run)
    said = " ".join(text.words for text in texts(run["none"]))
    check("without an arm the world can still be recorded, and nothing says otherwise", run["recorded"]["world_is_recorded"] == "take-01" and "no arm to move, record or play" in said and "nothing can be" not in said, said)


def no_is_no_with_the_motors_on(check, root, port):
    """Esc takes back that the window is closed also while the real arm, here a pretend one, goes to rest for it: nothing is saved then, and it is not asked again."""
    begin = [*open_scene("mine"), *BOX, "wait 0.2", *SWITCH_ON, "wait-for have_ranges 1 10", "slide Shoulder pan 0.9", "wait 2", "close", "wait 0.1"]
    asks = [*begin, "close", "wait 0.1", "state asked", "click-on Save and quit", "wait 0.1", "state waits"]
    def fresh_world(how: str) -> tuple:
        folder = make_folder(root, f"{how}-motors", {})
        write_scene(folder, "mine", [])
        file = folder / "scenes" / "mine" / "scene.xml"
        return folder, file, file.read_bytes()
    folder, file, as_it_was = fresh_world("still")
    run = simulate(folder, port, ["resize 640 480", *begin, "close", "wait 0.1", "state asked", "wait-for source None 30", "wait 0.3", "state off", "click-on Save and quit", "wait 1", "state later", "quit"], STUDIO)
    check.ran_clean(run)
    buttons = lambda state: [(text.words, text.left, text.top) for text in texts(state) if text.words in ("Save and quit", "Quit without saving", "Cancel")]
    check("the buttons of the question stay where they are when the motors go off and take a line away", (run["asked"]["motors_on"], run["off"]["motors_on"]) == ("1", "0") and len(buttons(run["asked"])) == 3 and buttons(run["asked"]) == buttons(run["off"]), (buttons(run["asked"]), buttons(run["off"])))
    check("... and still save", "later" not in run.states and file.read_bytes() != as_it_was, list(run.states))

    folder, file, as_it_was = fresh_world("once")
    run = simulate(folder, port, [*begin, "state closing", "key esc", "wait 0.1", "state stayed", "wait-for source None 30", "wait 1", "state later", "quit"], STUDIO)
    check.ran_clean(run)
    check("Esc after the window was closed once: the arm still goes to rest", (run["closing"]["motors_on"], run["stayed"]["asked_to_finish"], run["later"]["motors_on"]) == ("1", "1", "0"), (run["closing"]["motors_on"], run["stayed"]["asked_to_finish"]))
    check("... and nothing is saved", (run["later"]["scene"], run["later"]["scene_unsaved"]) == ("mine", "1") and file.read_bytes() == as_it_was, (run["later"]["scene"], run["later"]["scene_unsaved"]))
    check("... but the program neither says that it quits then, nor asks", "then quitting" in " ".join(text.words for text in texts(run["closing"])) and "then quitting" not in " ".join(text.words for text in texts(run["stayed"])) and "Save and quit" not in controls(run["later"]), controls(run["later"]))
    for how, no in {"Esc": "key esc", "Cancel": "click-on Cancel"}.items():
        folder, file, as_it_was = fresh_world(how)
        run = simulate(folder, port, [*asks, no, "wait 0.1", "state stayed", "wait-for source None 30", "wait 1", "state later", "quit"], STUDIO)
        check.ran_clean(run)
        check(f"{how}: the motors were on when it was asked, and it waited for them", run["asked"]["motors_on"] == run["waits"]["motors_on"] == "1" and "Save and quit" in controls(run["asked"]) and "as soon as its arm stands still" in run["waits"]["status"], (run["asked"]["motors_on"], run["waits"]["status"]))
        check(f"{how}: the world stays open, unsaved, and is not asked about again", "later" in run.states and run["later"]["motors_on"] == "0" and run["later"]["scene_unsaved"] == "1" and not any("Save and quit" in controls(run[name]) for name in ("stayed", "later")) and file.read_bytes() == as_it_was, list(run.states))


def nothing_is_out_of_reach(check, root, port):
    """All that could be pressed in the menu of before has a place in this one, and is there on the way that is said here."""
    folder = make_folder(root, "reach", {"wave": wave(4)})
    write_scene(folder, "mine", [scene_files.part("box", "box", (0.05,) * 3, (0.3, -0.12, TABLE_TOP + 0.2))])
    lamp = "Desk lamp"
    ways = {
        "the bar while paused": (["click-on Play physics", "wait 0.2", "click-on Pause physics"], ["Step", "Keep", "Reset", "Play physics"], ["click-on Reset"]),
        "the bar while playing": (["click-on Play physics", "wait 0.2"], ["Pause physics", "Physics", "Speed", "Gravity like on", "Record the world"], ["click-on Reset"]),
        "gravity's list": (["click-on Gravity like on"], ["Space", "Earth", "Moon", "Jupiter", "Gravity"], ["click-on Gravity like on"]),
        "the speeds": (["click-on Speed"], ["¼×", "½×", "1×", "2×"], ["click-on Speed"]),
        "Home": ([], ["Select", "Move", "Scale", "Rotate", "+ Box", "Undo", "Save", "Explorer", "Properties"], []),
        "nothing picked": (["click-on Workspace"], ["Recordings of this world", "Add it to this world"], []),
        "a recording picked": (["click-on Add it to this world", "wait 0.1", "click-on wave"], ["Replay", "Run again", "Save as video", "Rename", "Delete recording"], []),
        "a new name for it": (["click-on Rename"], ["Save name", "Cancel"], ["click-on Cancel"]),
        "a thing": (["click-on box", "click-on Material", "click-on More", "click-on More colors"],
                    ["Material", "Rubber", "Red", "Hue", "Strength", "Brightness", GRID, "Mass", "Mass in grams", "Friction", "Bounce", "Density", "Part X", "Part Y", "Part up", "Turn about X", "Turn about Y", "Turn about Z",
                     "Keep proportions", "Anchored", "Copy", "Delete", "Anchor", "Put down", "Grab"], []),
        "a box with a lid": (["click-on Toolbox", "click-on Box with lid", "key enter", "click-on Home"], ["Open", "Light", "Normal", "Stiff", "Frame", "Lid"], ["click-on Undo"]),
        "a cabinet": (["click-on Toolbox", "click-on Cabinet with door", "key enter", "click-on Home"], ["Open", "Left", "Right", "Door"], ["click-on Undo"]),
        "a push button": (["click-on Toolbox", "click-on Push button", "key enter", "click-on Home"], ["Base", "Cap", "Cap width", "Resistance", "Mass"], ["click-on Undo"]),
        "a switch": (["click-on Toolbox", "click-on Switch", "key enter", "click-on Home"], ["Off", "On", "Lever", "Lever height", "Resistance"], ["click-on Undo"]),
        "a knob": (["click-on Toolbox", "click-on Knob", "key enter", "click-on Home"], ["Turned", "Knob width", "Resistance", "Anchored"], ["click-on Undo"]),
        "the table": (["click-on table"], ["Plain", GRID, "Part X"], []),
        "an arm": (["click-on SO-101"], ["Hold still", "Sliders", "Recording", *SERVOS.split("|"), "Grab a thing", "Back to rest", "Wrist view (5)", "Red", "Part X", "Turn about Z", "Anchored", "Unanchor", "Copy", "Delete"], []),
        "its recording": (["click-on Recording"], ["wave", "Loop"], ["click-on Undo"]),
        "the real arm": (["click-on Real arm"], REAL_ARM.split("|"), ["click-on Real arm"]),
        "the Toolbox": (["click-on Toolbox"], ["Box", "Ball", "Cylinder", "Cup", "Bin", "Box with lid", "Cabinet with door", "Cabinet with drawer", "Push button", "Switch", "Knob", "Table", "SO-101", "STL file"], []),
        "World": (["click-on World"], ["Save", "New", "Your worlds", "mine", "Open", "Copy", "Rename", "Delete", "Default worlds"], []),
        "a world's new name": (["click-on mine", "click-on Rename"], ["Save name", "Cancel"], ["click-on Cancel"]),
        "a world to delete": (["click-on Delete"], ["Delete", "Cancel"], ["click-on Cancel"]),
        "View": (["click-on View"], ["Home (1)", "Front (2)", "Side (3)", "Top (4)", "Wrist (5)", "Traced", "Studio", "Light", "Daylight", lamp, "Picture (P)", "Video (V)", "Show touches"], []),
        "the desk lamp": ([f"click-on Light: {lamp}", "click-on Home", f"click-on {lamp}"], ["Lamp X", "Lamp Y", "Lamp up", "Put it back"], []),
        "the keys": (["click-on Keys"], ["Close", "Hide menu"], ["click-on Close"]),
    }
    run = simulate(folder, port, [*open_scene("mine"), *(step for name, (there, _, back) in ways.items() for step in (*there, "wait 0.1", f"state {name}", *back, "wait 0.1")), "quit"], STUDIO)
    check.ran_clean(run)
    for name, (_, labels, _) in ways.items():
        missing = [label for label in labels if label not in controls(run[name])]
        check(f"{name}: all of it is there", not missing, (missing, controls(run[name])))


SCENARIOS = [a_repeated_touch_never_starts_the_motors, physics_waits_for_save, renaming_does_not_cancel_save, gripper_after_the_motors_stop,
             saves_the_arm_as_shown, records_beside_the_real_arm, pauses_only_physics, leaves_when_the_arm_is_there, cancel_stays_in_its_place, saves_an_arm_that_is_there, says_which_and_what, no_is_no_with_the_motors_on, keeps_the_grip, saves_what_is_open, two_clicks_are_for_one_button, always_within_reach, the_question_is_about_what_is_there, as_slow_as_the_world, four_pages, nothing_is_out_of_reach, beside_play, under_more, next_free_name, beside_the_thing, keeps_how_it_ended, sliders_lead_and_change_nothing, first_touch_only_asks, recorded_here_plays_there]


if __name__ == "__main__":
    sys.exit(run_in_turns([named_in_the_command(SCENARIOS)], "layout"))
