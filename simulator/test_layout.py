#!/usr/bin/env python3
"""The layout of the menu, in the real program: that what was wished for it holds. Needs no arm; about three minutes.

    python simulator/test_layout.py            # everything
    python simulator/test_layout.py keep       # only the scenarios whose name contains one of these
    python simulator/test_layout.py -v         # list every check

It works as test_menu.py does, and takes its helpers from there. How a change of the world resets physics is tried one by one in test_play.py, the
arrows in test_placing.py, and the question before the real arm's motors go on in test_menu.py.
"""
import math
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_arms as A  # noqa: E402
import test_menu as M  # noqa: E402
import test_play as Y  # noqa: E402
import test_play_arm as R  # noqa: E402

SIZES = ((1280, 800), (900, 600))
AT_THE_THING = {"Copy", "Delete", "Anchor", "Put down", "Grab"}


def written(state: dict, words: str, in_view=False) -> list:
    """Where these words stand, in the menu or over the 3D view."""
    wide = M.number(state, "view_width")
    everywhere = [M.TextNow(text) for text in state["texts"].split("|") if text]
    return [text for text in everywhere if text.words == words and (text.left < wide) == in_view]


def shows_key(state: dict, words: str, key: str) -> bool:
    """Whether the key stands right behind the words, on the same button."""
    return any(abs(one.top - other.top) < 6 and 0 <= other.left - one.right < 12 for one in written(state, words) for other in written(state, key))


def four_pages(c, root, port):
    """Home, Toolbox, World and View, and the keys behind "?". All that belongs to an arm stands in its Properties, and what has a key shows it."""
    folder = M.make_folder(root, "pages", {"wave": M.wave(4)})
    for size in SIZES:
        what = f"{size[0]} x {size[1]}"
        run = M.simulate(folder, port, [
            "wait 0.3", "state home", *M.PICK_ARM, "click-on Real arm", "wait 0.1", "state arm", "click-on Recording", "wait 0.1", "state recording", "click-on Toolbox", "wait 0.1", "state toolbox", "click-on World", "wait 0.1", "state world",
            "click-on View", "wait 0.1", "state view", "click-on Keys", "wait 0.1", "state keys", "quit"], M.STUDIO + ["--size", *size])
        c.ran_clean(run)
        for page in ("home", "toolbox", "world", "view"):
            shown = M.controls(run[page])
            rail = shown[max(shown.index("Hide menu") - 6, 0):shown.index("Hide menu") + 1]
            c(f"{what}, {page}: the rail has four pages, the keys and nothing else to open", rail[-6:] == ["Home", "Toolbox", "World", "View", "Keys", "Hide menu"] and not {"Arm", "Recordings"} & set(shown), rail)
        c(f"{what}: the button of the keys is a question mark", bool(written(run["home"], "?")), M.texts(run["home"])[-8:])
        arm = M.controls(run["arm"])
        c(f"{what}: an arm has all that is its own: what it does, its sliders, its colors, its place and the real arm",
          {"Hold still", "Sliders", "Recording", *M.SERVOS.split("|"), "Grab a thing", "Back to rest", "Wrist view (5)", "Red", "Part X", "Anchored", *M.REAL_ARM.split("|")} <= set(arm), arm)
        c(f"{what}: ... and its recording in the place of the sliders", {"wave", "Loop"} <= set(M.controls(run["recording"])) and "Elbow" not in M.controls(run["recording"]), M.controls(run["recording"]))
        for page in ("home", "toolbox", "world", "view"):
            c(f"{what}, {page}: nothing of the arm's stands elsewhere", not {*M.SERVOS.split("|"), *M.REAL_ARM.split("|")} & set(M.controls(run[page])), M.controls(run[page]))
        keys = {"home": {"Play": "Space", "Undo": "Cmd Z", "Save": "Cmd S"}, "world": {"Play": "Space", "Save": "Cmd S"}, **({"arm": {"Wrist view": "5"}} if size == SIZES[0] else {}),
                "view": {"Home": "1", "Front": "2", "Side": "3", "Top": "4", "Wrist": "5", "Picture": "P", "Video": "V"}}
        for page, buttons in keys.items():
            without = [words for words, key in buttons.items() if not shows_key(run[page], words, key)]
            c(f"{what}, {page}: the buttons show their keys", not without, (without, M.texts(run[page])))
        for name, state in run.states.items(): M.is_tidy(c, f"{what}, {name}", state)


def beside_play(c, root, port):
    """Speed and gravity stand right under Play, on each of the four pages, and work from there while physics is on."""
    folder = M.make_folder(root, "beside", {})
    Y.write_scene(folder, "drop", [Y.part("box", "box", (0.04,) * 3, (0.2, 0.1, 0.8))])
    pages = ("Toolbox", "World", "View", "Home")
    run = M.simulate(folder, port, [
        *Y.open_scene("drop"), *(step for page in pages for step in (f"click-on {page}", "wait 0.1", f"state {page}")), "click-on Play physics", "wait 0.1", "click-on Speed", "click-on ¼×", "wait 0.1", "state slow", "click-on Reset",
        "click-on Gravity like on", "wait 0.1", "state places", "click-on Moon", "wait 0.1", "state moon", "click-on Play physics", "wait 0.4", "state falls", "quit"], M.STUDIO)
    c.ran_clean(run)
    for page in pages:
        play, speed, gravity = (written(run[page], words) for words in ("Play", "Speed 1×", "Earth"))
        if not c(f"{page}: all three are there, once each", [len(play), len(speed), len(gravity)] == [1, 1, 1], M.texts(run[page])[:12]): continue
        c(f"{page}: ... side by side, right under Play", abs(speed[0].top - gravity[0].top) < 3 and 0 < speed[0].top - play[0].bottom < 40, (play[0], speed[0], gravity[0]))
    c("time goes at the speed that is picked, and physics goes on", M.number(run["slow"], "time_speed") == 0.25 and run["slow"]["physics"] == "playing", (run["slow"]["time_speed"], run["slow"]["physics"]))
    c("gravity is picked from a list of places", {"Earth", "Moon", "Jupiter"} <= set(M.controls(run["places"])), M.controls(run["places"]))
    c("... and things fall by it", M.number(run["moon"], "gravity") == 1.6 and run["falls"]["physics"] == "playing", (run["moon"]["gravity"], run["falls"]["physics"]))


def under_more(c, root, port):
    """Friction, bounce and density are away until one asks for them, and then stay for the next thing."""
    folder = M.make_folder(root, "more", {})
    run = M.simulate(folder, port, ["wait 0.3", *M.BOX, "wait 0.1", "state shut", "click-on More", "wait 0.1", "state open", "slide Friction 0.9", "wait 0.1", "state changed", *M.BOX, "wait 0.1", "state next", "click-on More", "wait 0.1", "state shut_again", "quit"], M.STUDIO)
    c.ran_clean(run)
    three = {"Friction", "Bounce", "Density"}
    has = {name: three & set(M.controls(run[name])) for name in run.states}
    c("at first there is the mass and no more", not has["shut"] and {"Mass", "Mass in grams", "More"} <= set(M.controls(run["shut"])), M.controls(run["shut"]))
    c("More shows all three, and another click puts them away", has["open"] == three and not has["shut_again"], has)
    c("they work there", M.materials(run["changed"])["box-1"].friction != M.materials(run["open"])["box-1"].friction, M.materials(run["changed"])["box-1"])
    c("they stay for the next thing", has["next"] == three, has["next"])


def next_free_name(c, root, port):
    """A world without a name is saved under the next one that is free, whatever way it is saved, and no other is written over."""
    folder = M.make_folder(root, "names", {})
    clear = [M.SCENE_NAME, "wait 0.1", "type ^<", "key enter", "wait 0.1", M.READ]
    run = M.simulate(folder, port, [
        "wait 0.3", *M.BOX, "click-on Save", "wait 0.1", M.READ, "state from_home", *M.NEW, *M.BOX, "click-on World", *clear, "state from_field", "click-on New", "wait 0.1", "click-on Home", *M.BOX, "key cmd-s", "wait 0.1", M.READ, "state by_key", "quit"], M.STUDIO)
    c.ran_clean(run)
    names = [run[name]["scene"] for name in ("from_home", "from_field", "by_key")]
    c("the button, an empty name and the key each take the next free name", names == ["world-01", "world-02", "world-03"], (names, [run[name]["status"] for name in run.states]))
    c("... and say so", run["from_field"]["status"] == "Saved world-02.", run["from_field"]["status"])
    c("three worlds are on the disk", sorted(path.name for path in (folder / "scenes").iterdir()) == names, list((folder / "scenes").iterdir()))


def box_of(state: dict, key: str) -> list[float]: return M.numbers(state, key)


def overlap(a: list, b: list) -> float:
    """Of two boxes on screen, each left, top, right and bottom."""
    return max(min(a[2], b[2]) - max(a[0], b[0]), 0) * max(min(a[3], b[3]) - max(a[1], b[1]), 0)


def beside_the_thing(c, root, port):
    """The buttons for what is picked stand beside it in the scene: from every side, near and far, they are in the view and do not cover it. A click on one
    does what it says, and never picks what is behind it."""
    folder = M.make_folder(root, "thing", {})
    things = [Y.part("near", "box", (0.05,) * 3, (0.30, 0.0, Y.TABLE_TOP)), Y.part("left", "box", (0.05,) * 3, (0.10, 0.28, Y.TABLE_TOP)), Y.part("right", "box", (0.05,) * 3, (0.10, -0.28, Y.TABLE_TOP)),
              Y.part("high", "ball", (0.06,) * 3, (0.2, 0.15, 0.4)), Y.part("behind", "box", (0.05,) * 3, (1.5, -1.7, 0.0)), Y.part("wall", "box", (0.02, 0.9, 0.9), (0.62, 0.0, 0.0), anchored=True)]
    Y.write_scene(folder, "things", things)
    names, views = [part.split('name="')[1].split('"')[0] for part in things[:5]] + ["SO-101"], {"1": "Home", "2": "Front", "3": "Side", "4": "Top"}
    for size in SIZES:
        what = f"{size[0]} x {size[1]}"
        run = M.simulate(folder, port, [
            *Y.open_scene("things"), *(step for key in views for step in (f"key {key}", M.THERE, *(step for name in names for step in (f"click-on {name}", "wait 0.1", f"state {key} {name}")))),
            "key 1", M.THERE, "click-on Workspace", "wait 0.1", "state nothing", "quit"], M.STUDIO + ["--size", *size])
        c.ran_clean(run)
        seen = 0
        for key, view in views.items():
            for name in names:
                state = run[f"{key} {name}"]
                buttons, thing = box_of(state, "buttons_at_thing"), box_of(state, "thing_on_screen") or [0] * 4
                wide, high = M.number(state, "view_width"), M.numbers(state, "window")[1]
                if not c(f"{what}, {view}, {name}: it has its buttons", len(buttons) == 4, state["buttons_at_thing"]): continue
                c(f"{what}, {view}, {name}: they are in the view", buttons[0] >= 0 and buttons[1] >= 0 and buttons[2] <= wide and buttons[3] <= high, (buttons, wide, high))
                fills = overlap(thing, [0, 0, wide, high]) > 0.5 * wide * high
                c(f"{what}, {view}, {name}: they do not cover it", overlap(buttons, thing) == 0 or fills, (buttons, thing))
                around = [text for text in map(M.TextNow, state["texts"].split("|")) if text.words.startswith(("FPS", "Perspective")) and overlap(buttons, [text.left, text.top, text.right, text.bottom]) > 0]
                c(f"{what}, {view}, {name}: ... nor what is written in the corners", not around, around)
                seen += overlap(thing, [0, 0, wide, high]) > 0
        c(f"{what}: most things were in the picture", seen > 0.7 * len(names) * len(views), seen)
        c(f"{what}: with nothing picked there are none", not AT_THE_THING & set(M.controls(run["nothing"])) and run["nothing"]["buttons_at_thing"] == "", run["nothing"]["buttons_at_thing"])

    first = M.simulate(folder, port, [*Y.open_scene("things"), "click-on near", "wait 0.1", "state near", "click-on high", "wait 0.1", "state high", "quit"], M.STUDIO)
    c.ran_clean(first)

    def press(name: str, words: str) -> str:
        found = written(first[name], words, in_view=True)
        middle = lambda a, b: f"{(a + b) / 2:.0f}"
        return f"click {middle(found[0].left, found[0].right)} {middle(found[0].top, found[0].bottom)}" if found else "wait 0"
    tries = {"Copy": "near", "Delete": "near", "Anchor": "near", "Put down": "high", "Grab": "near"}
    run = M.simulate(folder, port, [
        *Y.open_scene("things"), "state start", *(step for words, name in tries.items() for step in (f"click-on {name}", "wait 0.1", press(name, words), "wait 0.6", f"state {words}", *(["click-on Reset"] if words == "Grab" else ["click-on Undo"]), "wait 0.2")), "state end", "quit"], M.STUDIO)
    c.ran_clean(run)
    c("Copy, pressed with the mouse, makes one more and picks it", len(M.things(run["Copy"])) == len(M.things(run["start"])) + 1 and run["Copy"]["picked"] not in M.things(run["start"]), run["Copy"]["picked"])
    c("Delete takes it away", "near" not in M.things(run["Delete"]) and len(M.things(run["Delete"])) == len(M.things(run["start"])) - 1, run["Delete"]["parts"])
    c("Anchor holds it, and is Unanchor then", M.materials(run["Anchor"])["near"].is_anchored and "Unanchor" in M.controls(run["Anchor"]), run["Anchor"]["materials"])
    c("Put down lowers what hangs in the air", M.things(run["Put down"])["high"].place[2] < 5 < M.things(run["start"])["high"].place[2], M.things(run["Put down"])["high"].place)
    c("Grab sends the arm to it", run["Grab"]["grab_at_work"] == "1" and run["Grab"]["grab_thing"] == "near", (run["Grab"]["grab"], run["Grab"]["status"]))
    for words, name in tries.items():
        c(f"{words}: the wall behind the button was not picked", run[words]["picked"] != "wall", run[words]["picked"])
    c("each was undone in one step", run["end"]["parts"] == run["start"]["parts"] and run["end"]["materials"] == run["start"]["materials"], run["end"]["parts"])


def keeps_how_it_ended(c, root, port):
    """Keep makes where things rest now the new start, the arms and what is open too. One undo takes it back. Played again from there all stays."""
    folder = M.make_folder(root, "keep", {"left": R.motion((1.5, [-50, *R.REST[1:]]), (0.5, [-50, *R.REST[1:]]))})
    stack = [Y.part("bottom", "box", (0.05,) * 3, (0.30, 0.10, 0.10), (4, 0, 20), "Wood"), Y.part("top", "box", (0.04,) * 3, (0.30, 0.10, 0.22), (0, 5, 0), "Rubber"), Y.part("ball", "ball", (0.04,) * 3, (0.30, -0.20, 0.3), material="Rubber")]
    Y.write_scene(folder, "falls", stack, usual=(*A.arms({A.ONE: ("recording", "left"), A.TWO: ("sliders",)}), A.TABLE))
    M.give_recordings_to(folder, "falls")
    run = M.simulate(folder, port, [
        *Y.open_scene("falls"), "state start", "click-on Play physics", "wait 0.3", "state falls", f"click-on {A.TWO}", "wait 0.1", "slide Elbow 0.4", "wait 9", "state rests", "click-on Keep", "wait 0.2", "state kept", "shot kept",
        "click-on Play physics", "wait 0.1", f"click-on {A.ONE}", "click-on Pause physics", "wait 0.1", "state again", "click-on Reset", "wait 0.1", "state reset", *M.save_as("kept"), "state saved", "click-on Undo", "wait 0.1", "state undone",
        "click-on World", "click-on kept", "click-on Open", "click-on Do not save", "wait 0.1", M.READ, "click-on Home", "state opened",
        f"click-on {A.ONE}", "wait 0.1", "click-on Hold still", "wait 0.1", "click-on Play physics", "wait 3", "state stood", "click-on Keep", "wait 0.1", "state nothing_new", "quit"], M.STUDIO, timeout=150)
    c.ran_clean(run)
    start, rests, kept = (Y.places(run[name]) for name in ("start", "rests", "kept"))
    loose = ("bottom", "top", "ball")
    c("before Play there is no Keep, and while it goes there is", "Keep" not in M.controls(run["start"]) and "Keep" in M.controls(run["falls"]), M.controls(run["start"])[:12])
    c("things had fallen", all(start[name].z - rests[name].z > 0.02 for name in loose), (start, rests))
    c("Keep ends physics", run["kept"]["physics"] == "off" and run["kept"]["jobs_on"] == "0", run["kept"]["physics"])
    c("... and all stands where it came to rest", all(kept[name].from_(rests[name]) < 2e-4 for name in loose), {name: (rests[name], kept[name]) for name in loose})
    turned = {name: max(abs(a - b) for a, b in zip(sum(map(list, rests[name].rows), []), sum(map(list, kept[name].rows), []))) for name in ("bottom", "top")}
    c("... turned as it lies there", all(by < 0.003 for by in turned.values()), turned)
    c("the arms stay where the recording and the slider took them", all(A.apart(A.poses(run["kept"])[name], A.poses(run["rests"])[name]) < 1.5 and A.apart(A.poses(run["kept"])[name], A.poses(run["start"])[name]) > 20 for name in (A.ONE, A.TWO)),
      (run["start"]["arm_poses"], run["rests"]["arm_poses"], run["kept"]["arm_poses"]))
    c("nothing is said to be inside anything", run["kept"]["inside_each_other"] == "" and run["kept"]["status_is_warning"] == "0", (run["kept"]["inside_each_other"], run["kept"]["status"]))
    c("Reset now goes back to there", run["reset"]["parts"] == run["kept"]["parts"] and Y.places(run["reset"]) == kept, run["reset"]["places"])
    c("it is one step to undo, which brings back the start with its arms", M.number(run["kept"], "undo_steps") == M.number(run["start"], "undo_steps") + 1 and run["undone"]["parts"] == run["start"]["parts"] and run["undone"]["arm_poses"] == run["start"]["arm_poses"] and not Y.moved_parts(run["start"], run["undone"]),
      (run["start"]["undo_steps"], run["kept"]["undo_steps"], run["undone"]["parts"]))
    c("saved and opened again it is as it was kept", run["opened"]["parts"] == run["kept"]["parts"] and all(A.apart(A.poses(run["opened"])[name], A.poses(run["kept"])[name]) < 0.01 for name in (A.ONE, A.TWO)), (run["kept"]["arm_poses"], run["opened"]["arm_poses"]))
    stood, opened = Y.places(run["stood"]), Y.places(run["opened"])
    c("played from there all stays where it is", all(stood[name].from_(opened[name]) < 1e-3 for name in loose), {name: (opened[name], stood[name]) for name in loose})


def keeps_the_grip(c, root, port):
    """What the gripper holds when Keep is pressed it still holds when it is played from there, also after the world was saved and opened again. What only rests on something
    is not said to be inside it. An arm whose gripper is moved by its slider afterwards goes by the slider."""
    folder = M.make_folder(root, "grip", {})
    parts = [Y.part("cube", "box", (0.03,) * 3, (0.2, 0.0, Y.TABLE_TOP)), Y.part("a", "box", (0.05,) * 3, (0.2, -0.35, 0.05)), Y.part("b", "box", (0.05,) * 3, (0.21, -0.35, 0.12)), Y.part("cup", "cup", (0.07, 0.07, 0.09), (0.25, 0.2, 0.2), (30, 40, 0))]
    Y.write_scene(folder, "holds", parts)
    run = M.simulate(folder, port, [
        *Y.open_scene("holds"), "click-on cube", "wait 0.1", "click-on Grab", "wait-for grab holding 25", "wait 3", "state held", "click-on Keep", "wait 0.4", "state kept", *M.save_as("kept"), "click-on Play physics", "wait 6", "state again",
        *M.NEW, "click-on World", "click-on kept", "click-on Open", "wait 0.1", M.READ, "click-on Home", "state opened", "click-on Play physics", "wait 4", "state opened_again", "click-on Reset", "wait 0.2",
        "click-on SO-101", "wait 0.1", "slide Gripper 0.9", "wait 2", "state let_go", "click-on Play physics", "wait 2", "state fell", "quit"], M.STUDIO, timeout=150)
    c.ran_clean(run)
    at = {name: Y.places(run[name])["cube"] for name in run.states}
    c("the cube is held in the air", at["held"].z > 0.04, at["held"])
    c("nothing is said to be inside anything", run["kept"]["inside_each_other"] == "" and run["kept"]["status_is_warning"] == "0", (run["kept"]["inside_each_other"], run["kept"]["status"]))
    c("played from there it is still held", at["again"].from_(at["kept"]) < 1.5e-3, (at["kept"], at["again"]))
    c("... and also when the world was saved and opened", at["opened"].from_(at["kept"]) < 1e-4 and at["opened_again"].from_(at["kept"]) < 1.5e-3, (at["kept"], at["opened"], at["opened_again"]))
    c("a gripper that its slider opened lets it fall", at["fell"].z < at["kept"].z - 0.02, (at["let_go"], at["fell"]))

    run = M.simulate(folder, port, [
        *Y.open_scene("kept"), "click-on SO-101", "wait 0.1", "click-on Record the world", "wait 0.5", "slide Shoulder pan 0.6", "wait 3", "click-on Stop and save the world", "wait 0.4", "state recorded", "click-on Reset", "wait 0.2",
        "click-on Workspace", "wait 0.1", "click-on take-01", "click-on Run again", "wait-for recorded_world run_again 10", "wait-for physics playing 5", "wait-for physics paused 20", "wait 0.1", "state again", "quit"], M.STUDIO, timeout=150)
    c.ran_clean(run)
    recorded, again = (Y.places(run[name])["cube"] for name in ("recorded", "again"))
    c("recorded from there, the arm carries it round", recorded.from_(at["kept"]) > 0.02 and recorded.z > 0.04, recorded)
    c("... and Run again does the very same", run["again"]["places"] == run["recorded"]["places"], (recorded, again))


def sliders_lead_and_change_nothing(c, root, port):
    """A slider can be dragged at once. With physics on it leads the arm and neither resets nor changes the world. Without, the arm is placed by it, which is a change to undo."""
    folder = M.make_folder(root, "sliders", {})
    Y.write_scene(folder, "one", [Y.part("box", "box", (0.04,) * 3, (0.3, 0.15, 0.3))])
    run = M.simulate(folder, port, [
        *Y.open_scene("one"), "click-on SO-101", "wait 0.1", "state start", "slide Shoulder pan 0.7", "wait 2", "state placed", "click-on Undo", "wait 0.2", "state undone",
        "click-on Play physics", "wait 1", "state plays", "slide Shoulder pan 0.7", "wait 2", "state led", "click-on Reset", "wait 0.2", "state reset", "quit"], M.STUDIO)
    c.ran_clean(run)
    pan = lambda name: R.pose(run[name])[M.PAN]
    c("one drag moves the arm, with nothing to press before", abs(pan("placed") - pan("start")) > 20 and run["placed"]["source"] == "None", (pan("start"), pan("placed")))
    c("... in one step to undo", M.number(run["placed"], "undo_steps") == M.number(run["start"], "undo_steps") + 1 and abs(pan("undone") - pan("start")) < 1e-3, (run["placed"]["undo_steps"], pan("undone")))
    c("with physics on it leads the arm, and physics goes on", abs(pan("led") - pan("plays")) > 20 and run["led"]["physics"] == "playing" and M.number(run["led"], "physics_seconds") > M.number(run["plays"], "physics_seconds") + 1.5, (pan("plays"), pan("led"), run["led"]["physics"]))
    c("... and is no change of the world", run["led"]["undo_steps"] == run["plays"]["undo_steps"] and run["led"]["scene_unsaved"] == run["plays"]["scene_unsaved"], (run["plays"]["undo_steps"], run["led"]["undo_steps"]))
    c("Reset takes the arm back too", abs(pan("reset") - pan("start")) < 1e-3, pan("reset"))

    run = M.simulate(folder, port, [
        *Y.open_scene("one"), "click-on SO-101", "wait 0.1", "state start", "slide Shoulder pan 1", "wait 0.2", "dragpart box 40 20", "wait 0.6", "state dragged", "wait 3", "state there", "click-on Undo", "wait 0.3", "state box_undone",
        "click-on Undo", "wait 0.3", "state arm_undone", "click-on SO-101", "slide Shoulder pan 1", "wait 0.2", "click-on box", *M.typed("Part X", "40"), "click-on Undo", "wait 0.1", "state typed_undone", "wait 3", "state arrived", "quit"], M.STUDIO)
    c.ran_clean(run)
    place, steps = lambda name: M.things(run[name])["box"].place, lambda name: M.number(run[name], "undo_steps") - M.number(run["start"], "undo_steps")
    c("a thing can be dragged while the arm is still on its way", pan("start") < pan("dragged") < pan("there") - 5 and place("there") != place("start"), (pan("start"), pan("dragged"), pan("there")))
    c("... which is one step to undo for each of the two", steps("there") == 2, steps("there"))
    c("... of which the first undone is the thing's, and leaves the arm where it is", place("box_undone") == place("start") and pan("box_undone") == pan("there") and steps("box_undone") == 1, (place("box_undone"), pan("box_undone")))
    c("... and the second the arm's", abs(pan("arm_undone") - pan("start")) < 1e-3 and steps("arm_undone") == 0, (pan("arm_undone"), steps("arm_undone")))
    c("... and Undo while the arm is on its way lets it go on", place("typed_undone") == place("start") and pan("typed_undone") < pan("arrived") - 5 and abs(pan("arrived") - pan("there")) < 1e-3 and steps("arrived") == 1, (pan("typed_undone"), pan("arrived"), steps("arrived")))


def first_touch_only_asks(c, root, port):
    """With "Move the real arm" on, the first touch of a slider or of the ball brings the question. Until it is answered nothing moves, neither the arm on screen nor
    the real one, here a pretend one. Back to rest is for the arm on screen, and off while the box is ticked."""
    for name, touch in {"slider": ["slide Elbow 0.2"], "ball": ["dragball 40 -40"]}.items():
        folder = M.make_folder(root, f"asks-{name}", {})
        (folder / "streamer" / "drive_arm.py").write_text(f"#!{sys.executable}\n" + R.PRETEND_SERVOS.format(streamer=str(M.STREAMER)))
        log = lambda: [path.name for path in (folder / "streamer").glob("*.log")]
        run = M.simulate(folder, port, [
            "wait 0.3", *M.PICK_ARM, "slide Elbow 0.6", "wait 2.5", "click-on Real arm", "wait 0.1", "state off", "tick Move the real arm", "wait 0.1", "state on", "click-on Back to rest", "wait 0.8", "state no_rest",
            *touch, "wait 0.8", "state asked", "click-on Cancel", "wait 0.8", "state cancelled", *touch, "wait 1.6", "key esc", "wait 0.8", "state escaped", "untick Move the real arm", "click-on Back to rest", "wait 0.8", "state to_rest", "quit"], M.STUDIO)
        c.ran_clean(run)
        asked = run["asked"]
        c(f"{name}: it asks", "Switch the motors on" in M.controls(asked) and asked["status"].startswith("This switches the real arm's motors on"), asked["status"])
        c(f"{name}: nothing moves on screen", all(run[state]["arm_pose"] == run["on"]["arm_pose"] for state in ("asked", "cancelled", "escaped")), (run["on"]["arm_pose"], asked["arm_pose"]))
        c(f"{name}: Back to rest does nothing while the box is ticked, and works once it is not", run["no_rest"]["arm_pose"] == run["on"]["arm_pose"] != run["to_rest"]["arm_pose"], (run["on"]["arm_pose"], run["no_rest"]["arm_pose"], run["to_rest"]["arm_pose"]))
        c(f"{name}: ... and no script was started", all((state["source"], state["motors_on"]) == ("None", "0") for state in run.states.values()) and log() == [], log())
        c(f"{name}: Cancel and Esc call it off, and the box stays as it was", all("Switch the motors on" not in M.controls(run[state]) and run[state]["with_real_arm"] == "1" for state in ("cancelled", "escaped")), M.controls(run["cancelled"]))


def recorded_here_plays_there(c, root, port):
    """What the sliders do while the world is recorded can be played on the real arm afterwards, here a pretend one, from beginning to end."""
    folder = M.make_folder(root, "there", {})
    run = M.simulate(folder, port, [
        "wait 0.3", *M.PICK_ARM, "click-on Record the world", "wait 0.3", "slide Shoulder pan 0.65", "wait 1.5", "slide Elbow 0.6", "wait 1.5", "state made", "key space", "wait 0.6", "click-on Reset", "wait 0.2",
        *M.plays_on_arm("take-01"), "wait-for source ArmPlayback 10", "wait 2.5", "state plays", "wait-for source None 60", "wait 0.1", "state end", "quit"], M.STUDIO, timeout=150)
    c.ran_clean(run)
    c("it was recorded by the bar's button alone", run["made"]["world_is_recorded"] == "take-01" and "take-01" in run.recordings(), (run["made"]["world_is_recorded"], run.recordings()))
    c("the pretend arm plays it", run["plays"]["source"] == "ArmPlayback" and run["plays"]["motors_on"] == "1", run["plays"]["source"])
    c("... to its end, and goes back to rest", run["end"]["status"].startswith("Played take-01. The arm is back at rest"), run["end"]["status"])


def the_question_is_about_what_is_there(c, root, port):
    """The question before a recording is played on the real arm, here a pretend one, goes away when the arm no longer has that recording: after Undo, and in
    another world, also where one of the same name is."""
    begin = [*M.OPEN_REAL_ARM, "tick Move the real arm", *M.plays("wave"), "click-on Play physics", "wait 0.1", "state asked"]
    ways = {
        "Undo": ["key cmd-z"],
        "New": ["click-on World", "wait 0.1", "click-on New", "wait 0.1", "click-on Do not save", "wait 0.2", M.READ, "click-on Home"],
        "another world with a wave of its own": ["click-on World", "wait 0.1", "click-on other", "click-on Open", "wait 0.1", "click-on Do not save", "wait 0.2", M.READ, "click-on Home"],
    }
    for name, leave in ways.items():
        folder = M.make_folder(root, f"question-{len(name)}", {"wave": M.wave(6)})
        Y.write_scene(folder, "other", [], usual=(Y.ARM.replace("/>", ' job="recording" recording="wave"/>'), Y.TABLE))
        (folder / "scenes" / "other" / "recordings").mkdir()
        M.write_recording(folder / "scenes" / "other" / "recordings" / "wave.txt", M.wave(9))
        (folder / "streamer" / "play_on_arm.py").write_text(f"#!{sys.executable}\n" + R.PRETEND_SERVOS.format(streamer=str(M.STREAMER)))
        run = M.simulate(folder, port, ["wait 0.3", *begin, *leave, "wait 0.2", "state left", "quit"], M.STUDIO)
        c.ran_clean(run)
        c(f"{name}: it had been asked", "Switch the motors on and play" in M.controls(run["asked"]), M.controls(run["asked"]))
        c(f"{name}: then the question is gone, and nothing was started", "Switch the motors on and play" not in M.controls(run["left"]) and (run["left"]["source"], run["left"]["motors_on"]) == ("None", "0") and not list((folder / "streamer").glob("*.log")), M.controls(run["left"]))


def as_slow_as_the_world(c, root, port):
    """The sliders move an arm in the world's time. So at a quarter of the speed it is seen moving slowly, and the recording, and with it the real arm, is no faster
    than one that was made at 1x."""
    fastest, seen = {}, {}
    for name, speed in (("¼×", 0.25), ("1×", 1), ("2×", 2)):
        folder = M.make_folder(root, f"slow-{speed}", {})
        run = M.simulate(folder, port, [
            "wait 0.3", *M.PICK_ARM, "click-on Speed", f"click-on {name}", "click-on Record the world", "wait 0.2", "slide Shoulder pan 0.9", f"wait {0.7 / speed}", "state a", f"wait {0.6 / speed}", "state b", "wait 0.2", "key space", "wait 0.6", "quit"], M.STUDIO)
        c.ran_clean(run)
        samples = M.A.load_session(folder / "streamer" / "recordings" / "take-01.txt")
        fastest[name] = max(abs(b[1][M.PAN] - a[1][M.PAN]) / (b[0] - a[0]) for a, b in zip(samples, samples[20:]))
        seen[name] = abs(M.numbers(run["b"], "led_pose")[M.PAN] - M.numbers(run["a"], "led_pose")[M.PAN]) / M.between(run["a"], run["b"])
    c("the recordings are alike in speed", all(abs(fast / fastest["1×"] - 1) < 0.1 for fast in fastest.values()), fastest)
    c("on screen it goes at the speed of the world", abs(seen["¼×"] / seen["1×"] - 0.25) < 0.05 and abs(seen["2×"] / seen["1×"] - 2) < 0.3, seen)


def saves_what_is_open(c, root, port):
    """A name that was typed on the World page and not taken yet counts there, and for a world that has none. Elsewhere, where it is out of sight, Save and Cmd S are for
    the world that is open. A name that is taken leads to the page where another one can be typed."""
    folder = M.make_folder(root, "half-typed", {})
    for name in ("mine", "other"): Y.write_scene(folder, name, [])
    type_it = lambda name: ["click-on Home", "click-on World", "wait 0.1", M.SCENE_NAME, "wait 0.1", f"type ^{name}", "wait 0.1"]
    run = M.simulate(folder, port, [
        *Y.open_scene("mine"), *type_it("abc"), "click-on Home", *M.BOX, "key cmd-s", "wait 0.1", M.READ, "state by_key", *M.BOX, "click-on Save", "wait 0.1", M.READ, "state by_button",
        *M.BOX, *type_it("other"), "click-on Home", "click-on World", "click-on other", "click-on Open", "wait 0.1", "click-on Save it first", "wait 0.1", M.READ, "wait 0.2", M.READ, "state left",
        "click-on Home", *M.NEW, *M.BOX, *type_it("other"), "click-on Home", "click-on Save", "wait 0.1", M.READ, "state taken", *type_it("kitchen"), "click-on Home", "click-on Save", "wait 0.1", M.READ, "state new",
        *M.BOX, *type_it("copy of it"), "click-on Save", "wait 0.1", M.READ, "state as_another", "quit"], M.STUDIO)
    c.ran_clean(run)
    c("Cmd S and Save on Home save the world that is open", all((run[state]["scene"], run[state]["status"], run[state]["scene_unsaved"]) == ("mine", "Saved mine.", "0") for state in ("by_key", "by_button")), (run["by_key"]["status"], run["by_button"]["status"]))
    c("... and so does Save it first", run["left"]["scene"] == "other" and (folder / "scenes" / "mine" / "scene.xml").read_text().count('shape="box"') == 3 and not (folder / "scenes" / "abc").exists(), (run["left"]["scene"], M.controls(run["left"])))
    c("a taken name for a new world is refused where another one can be typed", (run["taken"]["shown"], run["taken"]["scene"]) == ("World", "") and run["taken"]["status"].endswith("Pick another name."), (run["taken"]["shown"], run["taken"]["status"]))
    c("a new world gets the name that was typed for it", run["new"]["scene"] == "kitchen", run["new"]["status"])
    c("on the World page a typed name makes another world", run["as_another"]["scene"] == "copy of it" and (folder / "scenes" / "kitchen").exists(), run["as_another"]["status"])

    before = (folder / "scenes" / "other" / "scene.xml").read_bytes()
    for what, leave in {"Save it first": ["click-on Home", "click-on World", "click-on mine", "click-on Open"], "Save and quit": ["close"]}.items():
        run = M.simulate(folder, port, ["wait 0.3", *M.BOX, *type_it("other"), *leave, "wait 0.2", f"state asked_{what[-4:]}", f"click-on {what}", "wait 0.1", M.READ, "wait 0.5", f"state stayed_{what[-4:]}", "quit"], M.STUDIO)
        c.ran_clean(run)
        asked, stayed = run[f"asked_{what[-4:]}"], run.states.get(f"stayed_{what[-4:]}")
        c(f"{what} under a taken name: it asked, and the world stays open, still not saved", what in M.controls(asked) and "Pick another name." not in asked["status"] and stayed and (stayed["scene"], stayed["scene_unsaved"]) == ("", "1") and "box-1" in M.things(stayed) and stayed["status"].endswith("Pick another name."), stayed["status"] if stayed else "it left")
    c("... and the one that has the name is as it was", (folder / "scenes" / "other" / "scene.xml").read_bytes() == before, "")


def two_clicks_are_for_one_button(c, root, port):
    """The second of two quick clicks at one place is for the button that the first one pressed, never for one that came to stand there meanwhile."""
    folder = M.make_folder(root, "two-clicks", {})
    (folder / "streamer" / "drive_arm.py").write_text(f"#!{sys.executable}\n" + R.PRETEND_SERVOS.format(streamer=str(M.STREAMER)))
    begin = ["wait 0.3", *M.SWITCH_ON, "wait-for have_ranges 1 10", "wait 0.3"]
    twice = lambda at: [f"click {at[0]:.0f} {at[1]:.0f}", "wait 0.15", f"click {at[0]:.0f} {at[1]:.0f}"]
    where = M.simulate(folder, port, [*begin, "state on", "click-on Stop: back to rest", "wait-for source None 30", "state off", "quit"], M.STUDIO)
    c.ran_clean(where)
    stop = next(text for text in M.texts(where["on"]) if text.words == "Stop: back to rest")
    at = ((stop.left + stop.right) / 2, (stop.top + stop.bottom) / 2)
    run = M.simulate(folder, port, [*begin, *twice(at), "wait 0.3", "state stopping", "wait-for source None 30", "state stopped", "untick Move the real arm", "quit"], M.STUDIO)
    c.ran_clean(run)
    c("two clicks on Stop send the arm to rest and start nothing", run["stopping"]["asked_to_finish"] == "1" and all(state["physics"] == "off" and state["jobs_on"] == "0" for state in run.states.values()) and run["stopped"]["motors_on"] == "0", (run["stopping"]["physics"], run["stopped"]["motors_on"]))
    play = next(text for text in M.texts(where["off"]) if text.words == "Play")
    at = ((play.left + play.right) / 2, (play.top + play.bottom) / 2)
    run = M.simulate(folder, port, ["wait 0.3", *twice(at), "wait 0.3", "state played", f"click {at[0]:.0f} {at[1]:.0f}", "wait 0.1", "state paused", "quit"], M.STUDIO)
    c.ran_clean(run)
    c("two on Play play, and one more pauses", (run["played"]["physics"], run["paused"]["physics"]) == ("playing", "paused"), (run["played"]["physics"], run["paused"]["physics"]))

    folder = M.make_folder(root, "two-clicks-ask", {"wave": M.wave(4)})
    (folder / "streamer" / "play_on_arm.py").write_text(f"#!{sys.executable}\n" + R.PRETEND_SERVOS.format(streamer=str(M.STREAMER)))
    begin = [*M.OPEN_REAL_ARM, "tick Move the real arm", *M.plays("wave"), "wait 0.1"]
    where = M.simulate(folder, port, [*begin, "state ready", "quit"], M.STUDIO)
    c.ran_clean(where)
    play = next(text for text in M.texts(where["ready"]) if text.words == "Play")
    at = ((play.left + play.right) / 2, (play.top + play.bottom) / 2)
    run = M.simulate(folder, port, [*begin, *twice(at), "wait 0.6", "state asked", f"click {at[0]:.0f} {at[1]:.0f}", "wait 0.6", "state once_more", "quit"], M.STUDIO)
    c.ran_clean(run)
    c("two on Play with the real arm ticked only ask", run["asked"]["page"] == "ConfirmArmPlayback" and run["asked"]["motors_on"] == "0" and not list((folder / "streamer").glob("*.log")), (run["asked"]["page"], run["asked"]["motors_on"]))
    c("... and a click there later does not say yes either", run["once_more"]["page"] == "ConfirmArmPlayback" and run["once_more"]["motors_on"] == "0" and all(M.says(run[state], "Switch the motors on and play") for state in ("asked", "once_more")), (run["once_more"]["page"], run["once_more"]["motors_on"]))


def saves_the_arm_as_shown(c, root, port):
    """After the real arm was moved the one on screen stands where that one ended. Saved, the world has it so, and not as its sliders had placed it before."""
    folder = M.make_folder(root, "as-shown", {})
    (folder / "streamer" / "drive_arm.py").write_text(f"#!{sys.executable}\n" + R.PRETEND_SERVOS.format(streamer=str(M.STREAMER)))
    Y.write_scene(folder, "other", [])
    run = M.simulate(folder, port, [
        "wait 0.3", "click-on SO-101", "wait 0.1", "slide Shoulder pan 0.8", "slide Elbow 0.4", "wait 3", "state placed", *M.save_as("mine"), *M.SWITCH_ON, "wait-for have_ranges 1 10", "wait 0.3", "slide Shoulder pan 0.3", "wait 3", "state driven",
        "click-on Stop: back to rest", "wait-for source None 30", "untick Move the real arm", "wait 0.3", "state ended", "key cmd-s", "wait 0.1", M.READ, "state saved",
        "click-on World", "click-on other", "click-on Open", "wait 0.1", M.READ, "click-on mine", "click-on Open", "wait 0.1", M.READ, "state opened", "quit"], M.STUDIO, timeout=150)
    c.ran_clean(run)
    pose = {name: R.pose(run[name]) for name in run.states}
    c("the real arm ended somewhere else than its sliders had placed it", A.apart(pose["ended"], pose["placed"]) > 30 and run["ended"]["motors_on"] == "0", (pose["placed"], pose["ended"]))
    c("saving moves it by no more than to its rest, which the real one hardly missed", A.apart(pose["saved"], pose["ended"]) < 3 and run["saved"]["scene_unsaved"] == "0", pose["saved"])
    c("opened again it stands as it was shown", A.apart(pose["opened"], pose["saved"]) < 3, (pose["saved"], pose["opened"]))


def always_within_reach(c, root, port):
    """What stands beside the thing is there in the wrist view too. Where the view has no room for it, it stands in the menu, and nothing covers the menu."""
    folder = M.make_folder(root, "within-reach", {})
    Y.write_scene(folder, "ball", [Y.part("ball", "ball", (0.06,) * 3, (0.25, 0.1, 0.3))])
    for size in ((1280, 800), (640, 480), (400, 300)):
        what = f"{size[0]} x {size[1]}"
        run = M.simulate(folder, port, [*Y.open_scene("ball"), "click-on ball", "wait 0.1", "state picked", "key 5", "wait 0.8", "state wrist", f"shot wrist{size[0]}", "click-on Put down", "wait 0.2", "state down", "click-on Copy", "wait 0.2", "state copied", "quit"], M.STUDIO + ["--size", *size])
        c.ran_clean(run)
        for name in ("picked", "wrist"):
            state = run[name]
            c(f"{what}, {name}: all of them are there", {"Grab", "Copy", "Delete", "Anchor", "Put down"} <= set(M.controls(state)), M.controls(state))
            buttons = box_of(state, "buttons_at_thing")
            c(f"{what}, {name}: they are in the view, or in the menu", buttons[2] <= M.number(state, "view_width") if buttons else size[0] < 1000, buttons)
            if size[0] > 400: M.is_tidy(c, f"{what}, {name}", state)
        c(f"{what}: Put down and Copy work from the wrist view", run["wrist"]["from_wrist"] == run["copied"]["from_wrist"] == "1" and M.things(run["down"])["ball"].place[2] < 10 and len(M.things(run["copied"])) == len(M.things(run["down"])) + 1, (run["down"]["status"], run["copied"]["status"]))


def nothing_is_out_of_reach(c, root, port):
    """All that could be pressed in the menu of before has a place in this one, and is there on the way that is said here."""
    folder = M.make_folder(root, "reach", {"wave": M.wave(4)})
    Y.write_scene(folder, "mine", [Y.part("box", "box", (0.05,) * 3, (0.3, -0.12, Y.TABLE_TOP + 0.2))])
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
                    ["Material", "Rubber", "Red", "Hue", "Strength", "Brightness", M.GRID, "Mass", "Mass in grams", "Friction", "Bounce", "Density", "Part X", "Part Y", "Part up", "Turn about X", "Turn about Y", "Turn about Z",
                     "Keep proportions", "Anchored", "Copy", "Delete", "Anchor", "Put down", "Grab"], []),
        "a box with a lid": (["click-on Toolbox", "click-on Box with lid", "key enter", "click-on Home"], ["Open", "Light", "Normal", "Stiff", "Frame", "Lid"], ["click-on Undo"]),
        "a cabinet": (["click-on Toolbox", "click-on Cabinet with door", "key enter", "click-on Home"], ["Open", "Left", "Right", "Door"], ["click-on Undo"]),
        "a push button": (["click-on Toolbox", "click-on Push button", "key enter", "click-on Home"], ["Base", "Cap", "Cap width", "Resistance", "Mass"], ["click-on Undo"]),
        "a switch": (["click-on Toolbox", "click-on Switch", "key enter", "click-on Home"], ["Off", "On", "Lever", "Lever height", "Resistance"], ["click-on Undo"]),
        "a knob": (["click-on Toolbox", "click-on Knob", "key enter", "click-on Home"], ["Turned", "Knob width", "Resistance", "Anchored"], ["click-on Undo"]),
        "the table": (["click-on table"], ["Plain", M.GRID, "Part X"], []),
        "an arm": (["click-on SO-101"], ["Hold still", "Sliders", "Recording", *M.SERVOS.split("|"), "Grab a thing", "Back to rest", "Wrist view (5)", "Red", "Part X", "Turn about Z", "Anchored", "Unanchor", "Copy", "Delete"], []),
        "its recording": (["click-on Recording"], ["wave", "Loop"], ["click-on Undo"]),
        "the real arm": (["click-on Real arm"], M.REAL_ARM.split("|"), ["click-on Real arm"]),
        "the Toolbox": (["click-on Toolbox"], ["Box", "Ball", "Cylinder", "Cup", "Bin", "Box with lid", "Cabinet with door", "Cabinet with drawer", "Push button", "Switch", "Knob", "Table", "SO-101", "STL file"], []),
        "World": (["click-on World"], ["Save", "New", "Your worlds", "mine", "Open", "Copy", "Rename", "Delete", "Default worlds"], []),
        "a world's new name": (["click-on mine", "click-on Rename"], ["Save name", "Cancel"], ["click-on Cancel"]),
        "a world to delete": (["click-on Delete"], ["Delete", "Cancel"], ["click-on Cancel"]),
        "View": (["click-on View"], ["Home (1)", "Front (2)", "Side (3)", "Top (4)", "Wrist (5)", "Traced", "Studio", "Light", "Daylight", lamp, "Picture (P)", "Video (V)", "Show touches"], []),
        "the desk lamp": ([f"click-on Light: {lamp}", "click-on Home", f"click-on {lamp}"], ["Lamp X", "Lamp Y", "Lamp up", "Put it back"], []),
        "the keys": (["click-on Keys"], ["Close", "Hide menu"], ["click-on Close"]),
    }
    run = M.simulate(folder, port, [*Y.open_scene("mine"), *(step for name, (there, _, back) in ways.items() for step in (*there, "wait 0.1", f"state {name}", *back, "wait 0.1")), "quit"], M.STUDIO)
    c.ran_clean(run)
    for name, (_, labels, _) in ways.items():
        missing = [label for label in labels if label not in M.controls(run[name])]
        c(f"{name}: all of it is there", not missing, (missing, M.controls(run[name])))


SCENARIOS = [saves_the_arm_as_shown, keeps_the_grip, saves_what_is_open, two_clicks_are_for_one_button, always_within_reach, the_question_is_about_what_is_there, as_slow_as_the_world, four_pages, nothing_is_out_of_reach, beside_play, under_more, next_free_name, beside_the_thing, keeps_how_it_ended, sliders_lead_and_change_nothing, first_touch_only_asks, recorded_here_plays_there]


if __name__ == "__main__":
    sys.exit(M.run_in_turns([M.named_in_the_command(SCENARIOS)], "layout"))
