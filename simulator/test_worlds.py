#!/usr/bin/env python3
"""Check the worlds in the real program: saving, opening, copying, renaming and deleting them, and the recordings of each. Needs no arm; about two minutes.

    python simulator/test_worlds.py            # everything
    python simulator/test_worlds.py copy       # only the scenarios whose name contains "copy"

It works as test_menu.py does, and takes its helpers from there. Deleting is checked on a small disk of its own, made for the test and
taken away again: a disk has its own Trash, so nothing of this ends up in the Trash of whoever runs it.
"""

import math
import os
import pathlib
import re
import sys
import time

from menu_state import controls, followers, is_tidy, number, parts, says, texts
from menu_steps import BOX, DELETE_ARM, NEW, OPEN, OPEN_REAL_ARM, PICK_ARM, READ, SCENE_NAME, SWITCH_ON, THERE, WITH_A_RECORDING, open_world, plays, plays_on_arm, save_as, typed
from simulator_run import LIFT, OwnDisk, STREAMER, STUDIO, make_folder, named_in_the_command, run_in_turns, simulate, wave, write_recording
from test_play_arm import ON_SCREEN_ONLY, PRETEND_SERVOS

import test_play_on_arm

ON_WORLD = ["click-on World", "wait 0.1"]
ON_HOME = ["click-on View", "click-on Home", "click-on Workspace", "wait 0.1"]
RECORD = ["click-on Record the world", "wait 0.6", "key space", "wait 0.3", "click-on Reset", "wait 0.2"]
IN_LIST = ["Open", "Copy", "Rename", "Delete"]


def scene_file(folder: pathlib.Path, name: str) -> pathlib.Path:
    return folder / "scenes" / name / "scene.xml"


def worlds_in(folder: pathlib.Path) -> list[str]:
    """What is on the disk, also what no list shows."""
    return sorted(path.name for path in (folder / "scenes").iterdir())


def listed(state: dict) -> list[str]:
    """The worlds in the list, from the top."""
    words = controls(state)
    return words[words.index("Your worlds") + 1:words.index("Open")]


def everything_in(folder: pathlib.Path) -> dict:
    return {str(path.relative_to(folder)): path.read_bytes() for path in folder.rglob("*") if path.is_file()}


def save_on_page(name: str) -> list[str]:
    """On the World page."""
    return [SCENE_NAME, "wait 0.1", f"type ^{name}", "click-on Save", "wait 0.1", READ]


def make_worlds(check, folder, port, names) -> None:
    """Saves worlds with these names, one after the other: the first has one box, the second two, and so on."""
    run = simulate(folder, port, ["wait 0.3", *(step for name in names for step in (*BOX, *save_as(name)))] + ["quit"], STUDIO)
    check.ran_clean(run)


def page(check, root, port):
    """The World page has the name of the world that is open, whether it is saved, Save, New, and the list of all, the one saved last first."""
    folder = make_folder(root, "worlds-page", {})
    run = simulate(folder, port, [
        "wait 0.3", *ON_WORLD, "state empty", *save_on_page("first"), "state first", "click-on Gravity like on", "click-on Moon", "state changed", "click-on Save", "wait 0.1", READ, "state saved_again",
        "click-on New", "state new", "click-on Toolbox", "click-on Ball", "key enter", *ON_WORLD, *save_on_page("second"), "state second", "click-on first", "state picked", "click-on Open", "wait 0.1", READ, "state opened",
        "click-on Save", "wait 0.1", READ, "state saved_last", "click-on Home", "state home", *OPEN, "state from_home", "quit"], STUDIO)
    check.ran_clean(run)
    empty = controls(run["empty"])
    check("the worlds are at the top of the page, under the bar", empty[empty.index("Record the world") + 1:][:4] == ["World", "Save", "New", "Your worlds"], empty)
    check("... with nothing in the list yet", listed(run["empty"]) == [] and says(run["empty"], "None yet"), listed(run["empty"]))
    check("... and a name to save under", run["empty"]["scene"] == "" and says(run["empty"], "world-01"), texts(run["empty"])[:8])
    check("Save makes a world of that name", worlds_in(folder) == ["first", "second"] and (run["first"]["scene"], run["first"]["status"]) == ("first", "Saved first."), run["first"]["status"])
    check("... which is in the list, and open", listed(run["first"]) == ["first"] and says(run["first"], "open"), listed(run["first"]))
    check("the page says when there is something to save", [says(run[name], "Not saved") for name in ("first", "changed", "saved_again")] == [False, True, False] and says(run["saved_again"], "Saved"), texts(run["changed"])[:10])
    check("New begins one with only the arm and the table", parts(run["new"]) == {} and run["new"]["scene"] == "" and listed(run["new"]) == ["first"], run["new"]["parts"])
    check("the one saved last comes first", (listed(run["second"]), listed(run["saved_last"])) == (["second", "first"], ["first", "second"]), (listed(run["second"]), listed(run["saved_last"])))
    check("a click on one picks it and opens nothing", (run["picked"]["picked_world"], run["picked"]["scene"]) == ("first", "second"), (run["picked"]["picked_world"], run["picked"]["scene"]))
    check("... and there is what can be done with it", all(name in controls(run["picked"]) for name in IN_LIST), controls(run["picked"]))
    check("Open opens the one that is picked", (run["opened"]["scene"], run["opened"]["status"], parts(run["opened"]), number(run["opened"], "gravity")) == ("first", "Opened first.", {}, 1.6), (run["opened"]["scene"], run["opened"]["status"]))
    check("... and the page stays", run["opened"]["shown"] == "World", run["opened"]["shown"])
    check("Home has the name of the world that is open, and Save", "Save" in controls(run["home"]) and says(run["home"], "first"), controls(run["home"]))
    check("... and World beside it goes to the list", run["from_home"]["shown"] == "World" and listed(run["from_home"]) == ["first", "second"], run["from_home"]["shown"])
    for name, state in run.states.items(): is_tidy(check, name, state)
    scene_words = [(name, text.words) for name, state in run.states.items() for text in texts(state) if re.search(r"\bscenes?\b", text.words, re.I)]
    check("no word on screen says scene", not scene_words, scene_words)


def copy_and_rename(check, root, port):
    """Copy makes a second world with all that is in the first. Rename changes the name alone. Neither touches another world."""
    folder = make_folder(root, "worlds-copy", {})
    long_name = "a world with 22 letter"
    make_worlds(check, folder, port, ["bench", long_name])
    bench = everything_in(folder / "scenes" / "bench")
    rename_to = lambda name: ["click-on Rename", "wait 0.1", f"type ^{name}"]
    run = simulate(folder, port, [
        "wait 0.3", *ON_WORLD, "click-on bench", "click-on Copy", "wait 0.1", READ, "state copied", "click-on bench", "click-on Copy", "wait 0.1", READ, "state copied_twice", f"click-on {long_name}", "click-on Copy", "wait 0.1", READ, "state copied_long",
        "click-on bench", *rename_to("tower"), "state renaming", "click-on Save name", "state renamed", *rename_to("bench copy"), "key enter", "state taken", "click-on Cancel", "state called_off", *rename_to("<"), "key enter", "state no_name", "key esc", "wait 0.1", "state escaped",
        *rename_to("Tower"), "key enter", "state capitals", "quit"], STUDIO)
    check.ran_clean(run)
    check("Copy makes a second world, says so and picks it", (run["copied"]["status"], run["copied"]["picked_world"], run["copied"]["scene"]) == ("Copied bench to bench copy.", "bench copy", ""), (run["copied"]["status"], run["copied"]["picked_world"]))
    check("... with the same files in it", everything_in(folder / "scenes" / "bench copy") == bench and len(bench) == 1, list(bench))
    check("... at the top of the list", listed(run["copied"])[0] == "bench copy", listed(run["copied"]))
    check("a second copy has another name", "bench copy 2" in listed(run["copied_twice"]), listed(run["copied_twice"]))
    copy_of_long = run["copied_long"]["picked_world"]
    check("the name of a copy is never too long to type", copy_of_long.endswith(" copy") and len(copy_of_long) <= 22 and long_name.startswith(copy_of_long.removesuffix(" copy")), copy_of_long)
    check("Rename has a field for the name", {"Save name", "Cancel"} <= set(controls(run["renaming"])) and "Copy" not in controls(run["renaming"]), controls(run["renaming"]))
    check("... and keeps all that is in the world", (run["renamed"]["status"], run["renamed"]["picked_world"]) == ("Renamed bench to tower.", "tower") and everything_in(folder / "scenes" / "Tower") == bench, run["renamed"]["status"])
    check("a name that is taken is refused", run["taken"]["status"] == "There is already a world called bench copy. Pick another name." and run["taken"]["status_is_warning"] == "1", run["taken"]["status"])
    check("... and so is none", run["no_name"]["status"] == "A world needs a name.", run["no_name"]["status"])
    check("Cancel and Esc leave the name", all("tower" in listed(run[name]) and "Copy" in controls(run[name]) for name in ("called_off", "escaped")), listed(run["escaped"]))
    check("only the capitals can change", run["capitals"]["status"] == "Renamed tower to Tower.", run["capitals"]["status"])
    check("the other worlds are as they were, and there are no more than these", worlds_in(folder) == sorted(["Tower", "bench copy", "bench copy 2", long_name, copy_of_long]), worlds_in(folder))
    for name, state in run.states.items(): is_tidy(check, name, state)

    # The world that is open has a new name from then on.
    run = simulate(folder, port, [
        "wait 0.3", *open_world("Tower"), *BOX, "state changed", *ON_WORLD, "click-on Tower", *rename_to("castle"), "click-on Save name", "state renamed", "click-on New", "click-on Do not save", "click-on Home", "click-on Undo", "wait 0.1", "state undone",
        "click-on Save", "wait 0.1", READ, "state saved", "quit"], STUDIO)
    check.ran_clean(run)
    check("the world that is open keeps its changes when it is renamed", (run["renamed"]["scene"], run["renamed"]["scene_unsaved"], run["renamed"]["parts"]) == ("castle", "1", run["changed"]["parts"]), (run["renamed"]["scene"], run["renamed"]["scene_unsaved"]))
    check("... and Undo after leaving it comes back to the new name", (run["undone"]["scene"], run["undone"]["scene_unsaved"]) == ("castle", "1"), (run["undone"]["scene"], run["undone"]["scene_unsaved"]))
    check("... where Save saves it", run["saved"]["status"] == "Saved castle." and "castle" in worlds_in(folder) and "Tower" not in worlds_in(folder), (run["saved"]["status"], worlds_in(folder)))


def save_under_another_name(check, root, port):
    """Saving under another name makes a new world, and leaves the first as it was saved. No other world is written over."""
    folder = make_folder(root, "worlds-another", {})
    make_worlds(check, folder, port, ["one", "two"])
    one = everything_in(folder / "scenes" / "one")
    run = simulate(folder, port, ["wait 0.3", *open_world("one"), *BOX, *ON_WORLD, *save_on_page("three"), "state three", *save_on_page("two"), "state taken", "quit"], STUDIO)
    check.ran_clean(run)
    check("there is a new world", (run["three"]["scene"], run["three"]["status"]) == ("three", "Saved three.") and worlds_in(folder) == ["one", "three", "two"], worlds_in(folder))
    check("... and the first is as it was saved", everything_in(folder / "scenes" / "one") == one, "")
    check("a name that another world has is refused", run["taken"]["status"] == "There is already a world called two. Pick another name." and run["taken"]["scene"] == "three", run["taken"]["status"])


def delete(check, root, port):
    """Delete asks first, and puts the world into the Trash as it is."""
    (root / "worlds-delete").mkdir()
    with OwnDisk(root / "worlds-delete") as disk:
        folder = make_folder(disk.place, "project", {})
        make_worlds(check, folder, port, ["one", "two", "three"])
        two, three = (everything_in(folder / "scenes" / name) for name in ("two", "three"))
        run = simulate(folder, port, [
            "wait 0.3", *ON_WORLD, "click-on two", "click-on Delete", "wait 0.1", "state asked", "click-on Cancel", "state cancelled", "click-on Delete", "key esc", "wait 0.1", "state escaped", "click-on Delete", "click-on Home", "state elsewhere", "click-on World",
            "click-on Delete", "wait 0.1", "state deleted", "quit"], STUDIO)
        check.ran_clean(run)
        check("Delete asks first, and says where the world goes", run["asked"]["status"] == "Delete the world two? It goes into the Trash, so you can get it back." and run["asked"]["scene"] == "", run["asked"]["status"])
        check("... with only that to press", {"Delete", "Cancel"} <= set(controls(run["asked"])) and not {"Copy", "Save", "Moon"} & set(controls(run["asked"])), controls(run["asked"]))
        check("... on every page", "two?" in run["elsewhere"]["status"] and "Cancel" in controls(run["elsewhere"]), run["elsewhere"]["status"])
        check("Cancel and Esc leave it", all("two" in listed(run[name]) for name in ("cancelled", "escaped")), controls(run["escaped"]))
        check("then it is in the Trash, whole", disk.in_trash() == ["two"] and everything_in(disk.trash() / "two") == two, disk.in_trash())
        check("... and nowhere else", worlds_in(folder) == ["one", "three"] and listed(run["deleted"]) == ["three", "one"] and run["deleted"]["status"] == "Put two into the Trash.", (worlds_in(folder), run["deleted"]["status"]))
        for name, state in run.states.items(): is_tidy(check, name, state)

        run = simulate(folder, port, [
            "wait 0.3", *open_world("three"), *BOX, "state open", *ON_WORLD, "click-on three", "click-on Delete", "wait 0.1", "state asked", "click-on Delete", "wait 0.1", "state deleted", "click-on Home", "click-on Undo", "wait 0.1", "state undone",
            "click-on Save", "wait 0.1", READ, "state saved", "quit"], STUDIO)
        check.ran_clean(run)
        check("of the world that is open it says so", "It is the one that is open." in run["asked"]["status"], run["asked"]["status"])
        check("... and a new one begins in its place", (run["deleted"]["scene"], parts(run["deleted"]), run["deleted"]["scene_unsaved"]) == ("", {}, "0"), (run["deleted"]["scene"], run["deleted"]["parts"]))
        check("... with nothing lost that was not saved: Undo brings it back as a world to save", (run["undone"]["scene"], run["undone"]["scene_unsaved"], run["undone"]["parts"]) == ("", "1", run["open"]["parts"]), (run["undone"]["scene"], run["undone"]["scene_unsaved"]))
        check("... and the one in the Trash stays as it was saved", everything_in(disk.trash() / "three") == three and run["saved"]["scene"] != "three", (disk.in_trash(), run["saved"]["scene"]))


def as_it_was_left(check, root, port):
    """A world comes back with its light, its speed of time and its view. None of these alone is something to save."""
    folder = make_folder(root, "worlds-left", {})
    look = ["click-on View", "click-on Desk lamp", "click-on Top (4)", THERE, *ON_WORLD, "click-on Speed", "click-on ½×"]
    run = simulate(folder, port, [
        "wait 0.3", *look, "state looked", *save_on_page("dim"), "state saved", "click-on Speed", "click-on 2×", "click-on View", "click-on Daylight", "click-on Front (2)", THERE, "state other", "click-on Home", *NEW, "state new", *open_world("dim"), THERE, "state opened",
        "click-on View", "click-on Studio", "click-on Light: Studio", "click-on Home (1)", THERE, "close", "wait 3", "state still_there"], STUDIO)
    check("the program closed without asking about the light, the time and the view", run.code == 0 and "still_there" not in run.states, (run.code, list(run.states)))
    left = lambda state: [state[key] for key in ("light", "time_speed", "eye", "heading_deg", "pitch_deg")]
    check("none of them is something to save", [run[name]["scene_unsaved"] for name in ("looked", "saved", "other")] == ["0"] * 3, run["other"]["scene_unsaved"])
    check("a new world keeps the light and the time that are set", left(run["new"]) == left(run["other"]) and run["new"]["light"] == "Daylight", left(run["new"]))
    check("a world that is opened has them as it was saved", left(run["opened"]) == left(run["saved"]) and left(run["saved"])[:2] == ["Desk lamp", "0.5"], (left(run["opened"]), left(run["saved"])))

    text = scene_file(folder, "dim").read_text()
    older = re.sub(r' (light|time_speed)="[^"]*"', "", text)
    assert older != text
    for name, words in {"older": older, "unknown": text.replace("Desk lamp", "Candle")}.items():
        scene_file(folder, name).parent.mkdir()
        scene_file(folder, name).write_text(words)
    run = simulate(folder, port, ["wait 0.3", "click-on View", "click-on Daylight", *ON_WORLD, "click-on Speed", "click-on 2×", "click-on Home", *open_world("older"), "state older", *open_world("unknown"), "state unknown", "quit"], STUDIO)
    check.ran_clean(run)
    check("one from before these were saved opens with what is set now", (run["older"]["scene"], *left(run["older"])[:2]) == ("older", "Daylight", "2"), left(run["older"]))
    check("... and so does one with a light that this program has not", (run["unknown"]["scene"], *left(run["unknown"])[:2]) == ("unknown", "Daylight", "0.5"), left(run["unknown"]))


def cmd_s(check, root, port):
    """Cmd S saves, from every page and also while one types, and says so where one can see it. It does not move the camera."""
    folder = make_folder(root, "worlds-cmd-s", {})
    run = simulate(folder, port, [
        "wait 0.3", *BOX, "key cmd-s", "wait 0.1", READ, "state home", *ON_WORLD, SCENE_NAME, "wait 0.1", "type ^my bench", "key cmd-s", "wait 0.1", READ, "state typing",
        "click-on Home", *BOX, "click-on View", "wait 0.1", "key cmd-s", "wait 0.1", READ, "wait 0.1", "state view", "wait 3", "click-on Home", *BOX, "key tab", "wait 0.1", "key cmd-s", "wait 0.1", READ, "wait 0.1", "state hidden", "key tab",
        "wait 0.3", "state before", "hold cmd 1.5", "hold s 0.5", "wait 1.5", "state after", "hold s 0.5", "wait 0.7", "state moved", "click-on Keys", "wait 0.1", "state keys", "quit"], STUDIO)
    check.ran_clean(run)
    check("on Home it saves under the name that stands there", (run["home"]["scene"], run["home"]["status"]) == ("world-01", "Saved world-01."), run["home"]["status"])
    check("while one types the name it saves under that", (run["typing"]["scene"], run["typing"]["status"]) == ("my bench", "Saved my bench."), run["typing"]["status"])
    for name in ("view", "hidden"):
        check(f"with other things on screen it saves too ({name})", run[name]["scene_unsaved"] == "0", run[name]["scene_unsaved"])
        check("... and says so", "Saved my bench." in run[name]["texts"], run[name]["texts"][-300:])
    text = scene_file(folder, "my bench").read_text()
    check("... with all that is there", text.count('shape="box"') == 3, text.count('shape="box"'))
    check("S with Cmd does not move the camera", run["before"]["eye"] == run["after"]["eye"], (run["before"]["eye"], run["after"]["eye"]))
    check("... as S alone does", run["moved"]["eye"] != run["after"]["eye"], run["moved"]["eye"])
    check("the Keys page has it", says(run["keys"], "Cmd S") and says(run["keys"], "Save the world"), [text.words for text in texts(run["keys"])])
    is_tidy(check, "Keys", run["keys"])


def many_worlds(check, root, port):
    """More worlds than fit in the list: it scrolls, in a big and in a small window, and every word has room."""
    folder = make_folder(root, "worlds-many", {})
    make_worlds(check, folder, port, ["model"])
    text = scene_file(folder, "model").read_text()
    names = [f"Wide wooden bench {n:02d}" for n in range(1, 31)]
    for age, name in enumerate(names):
        scene_file(folder, name).parent.mkdir()
        scene_file(folder, name).write_text(text)
        os.utime(scene_file(folder, name), (time.time() - 60 * (age + 1),) * 2)
    for size, over_list in (((1280, 800), "1000 330"), ((900, 600), "640 330")):
        run = simulate(folder, port, [
            "wait 0.3", *ON_WORLD, "state top", f"wheel {over_list} -4", "wait 0.2", "state middle", f"wheel {over_list} -40", "wait 0.2", "state end", f"click-on {names[-1]}", "wait 0.1", "state picked", "click-on Rename", "wait 0.1", "state renaming", "key esc",
            "click-on Delete", "wait 0.1", "state asked", "click-on Cancel", "click-on Open", "wait 0.1", READ, "wait 0.1", "state opened", "quit"], STUDIO + ["--size", *size])
        check.ran_clean(run)
        what = f"{size[0]} x {size[1]}"
        check(f"{what}: the first are in sight", listed(run["top"])[0] == "model" and listed(run["top"])[1:] == names[:len(listed(run["top"])) - 1], listed(run["top"]))
        check(f"{what}: the wheel goes on through them", listed(run["middle"])[0] == names[3], listed(run["middle"]))
        check(f"{what}: ... to the last", listed(run["end"])[-1] == names[-1], listed(run["end"]))
        check(f"{what}: and what is out of sight at first can be opened", run["opened"]["scene"] == names[-1], run["opened"]["scene"])
        for name, state in run.states.items(): is_tidy(check, f"{what}, {name}", state)


def left_while_physics_is_on(check, root, port):
    """While physics is on, Open, New and Delete reset it first and then do what they say. A copy can be made while it goes on."""
    folder = make_folder(root, "worlds-physics", {})
    make_worlds(check, folder, port, ["one", "two"])
    run = simulate(folder, port, [
        "wait 0.3", *open_world("two"), *ON_WORLD, "state start", "click-on Play physics", "wait 0.2", "click-on two", "click-on Copy", "wait 0.1", READ, "state copied",
        "click-on one", "click-on Open", "wait 0.1", READ, "state opened", "click-on Play physics", "wait 0.2", "state on_again", "click-on New", "wait 0.1", READ, "state new",
        "click-on two", "click-on Open", "wait 0.1", READ, "click-on Play physics", "wait 0.2", "click-on two", "click-on Delete", "wait 0.1", "state asked", "click-on Delete", "wait 0.2", "state deleted", "quit"], STUDIO)
    check.ran_clean(run)
    check("a copy can be made while it goes on", (run["copied"]["picked_world"], run["copied"]["physics"]) == ("two copy", "playing"), (run["copied"]["picked_world"], run["copied"]["physics"]))
    check("Open resets it and opens the other", (run["opened"]["scene"], run["opened"]["physics"], run["on_again"]["physics"]) == ("one", "off", "playing"), (run["opened"]["scene"], run["opened"]["physics"]))
    check("... with nothing asked, as nothing was to be saved", "Do not save" not in controls(run["opened"]), controls(run["opened"]))
    check("New does so too", (run["new"]["scene"], run["new"]["physics"], parts(run["new"])) == ("", "off", {}), (run["new"]["scene"], run["new"]["physics"]))
    check("... and Delete, once it has asked", run["asked"]["scene"] == "two" and (run["deleted"]["scene"], run["deleted"]["physics"]) == ("", "off") and "two" not in worlds_in(folder), (run["asked"]["status"], run["deleted"]["scene"], worlds_in(folder)))

    ask = lambda mode: ["click-on World", "wait 0.1", f"state {mode}_before", "click-on two copy", "click-on Open", "wait 0.3", f"state {mode}_asked", "click-on Cancel", "wait 0.3", f"state {mode}_stayed", "click-on Home"]
    run = simulate(folder, port, [
        "wait 0.3", *open_world("one"), *BOX, *typed("Part up", "60"), "click-on Play physics", "wait 0.5", *ask("playing"), "click-on Pause physics", "wait 0.1", *ask("paused"), "quit"], STUDIO)
    check.ran_clean(run)
    for mode in ("playing", "paused"):
        before, asked, stayed = (run[f"{mode}_{when}"] for when in ("before", "asked", "stayed"))
        check(f"{mode}: with something unsaved it asks first", "Do not save" in controls(asked), controls(asked))
        check(f"{mode}: ... and Cancel leaves the world as it was", (stayed["scene"], stayed["scene_unsaved"], stayed["parts"]) == ("one", "1", before["parts"]), (stayed["scene"], stayed["scene_unsaved"]))
        went_on = number(stayed, "physics_seconds") - number(before, "physics_seconds")
        check(f"{mode}: ... and physics too", stayed["physics"] == asked["physics"] == mode and (went_on > 0 if mode == "playing" else went_on == 0), (stayed["physics"], went_on))


def loose(folder: pathlib.Path) -> list[str]:
    """The recordings of the world that is not saved yet, and the one that comes with the program."""
    return sorted(path.name for path in (folder / "streamer" / "recordings").iterdir())


def recorded(folder: pathlib.Path, world: str) -> list[str]:
    place = folder / "scenes" / world / "recordings"
    return sorted(path.name for path in place.iterdir()) if place.exists() else []


def heard_of(state: dict) -> list[str]:
    """The recordings in the list, from the top."""
    return [entry.split(":")[0] for entry in state["recordings"].split("|") if entry]


def each_has_its_recordings(check, root, port):
    """Recordings belong to a world. Those of one that is not saved go with it when it is, and what is recorded later goes to it too."""
    folder = make_folder(root, "worlds-recordings", {"wave": wave(4), "lift": wave(4), "demo": wave(4)})
    demo = (folder / "streamer" / "recordings" / "demo.txt").read_bytes()
    run = simulate(folder, port, [
        "wait 0.3", *ON_HOME, "state loose", "click-on demo", "wait 0.1", "state demo", "key delete", "click-on Rename", "click-on Delete recording", "wait 0.1", "state demo_kept", *save_as("one"), *ON_HOME, "state one", "click-on wave", "wait 0.1", "state wave",
        *NEW, *ON_HOME, "state new", *RECORD, "state recorded_loose", *save_as("two"), *ON_HOME, "state two", *RECORD, "state recorded_two",
        *open_world("one"), *ON_HOME, "state one_again", *RECORD, "state recorded_one", "click-on wave", "click-on Rename", "wait 0.1", "type ^demo", "key enter", "wait 0.1", "state taken", "quit"], STUDIO)
    check.ran_clean(run)
    check("a world that is not saved has those of streamer/recordings, and Home says whose they are", heard_of(run["loose"]) == ["lift", "wave", "demo"] and "Recordings of this world" in controls(run["loose"]), heard_of(run["loose"]))
    check("the one that comes with the program is the last, and marked", any(text.words.startswith("comes with the program") for text in texts(run["loose"])), [text.words for text in texts(run["loose"])])
    check("... and can't be renamed or deleted, which is said", run["demo_kept"]["page"] == "Main" and "Save name" not in controls(run["demo_kept"]) and run["demo_kept"]["status"].startswith("This one comes with the program.") and heard_of(run["demo_kept"])[-1] == "demo", (run["demo_kept"]["page"], run["demo_kept"]["status"]))
    check("when it is saved they go with it", heard_of(run["one"]) == ["lift", "wave", "demo"] and run["one"]["scene"] == "one", (heard_of(run["one"]), run["one"]["scene"]))
    check("... and one can be picked as before", run["wave"]["chosen"] == "wave" and set(WITH_A_RECORDING.split("|")) <= set(controls(run["wave"])), controls(run["wave"]))
    check("a new world has none but the one of the program", heard_of(run["new"]) == ["demo"], heard_of(run["new"]))
    check("what is recorded there is its own", heard_of(run["recorded_loose"]) == ["take-01", "demo"], heard_of(run["recorded_loose"]))
    check("... also under that name in a second world", (heard_of(run["two"]), heard_of(run["recorded_two"])) == (["take-01", "demo"], ["take-02", "take-01", "demo"]), (heard_of(run["two"]), heard_of(run["recorded_two"])))
    check("the first has its own as before", heard_of(run["one_again"]) == ["lift", "wave", "demo"] and heard_of(run["recorded_one"])[0] == "take-01", (heard_of(run["one_again"]), heard_of(run["recorded_one"])))
    check("no other one can be called like that of the program", run["taken"]["status"] == "There is already a recording called demo. Pick another name.", run["taken"]["status"])
    check("on the disk each is in the folder of its world", (loose(folder), recorded(folder, "one"), recorded(folder, "two")) == (["demo.txt"], ["lift.txt", "take-01.txt", "wave.txt"], ["take-01.txt", "take-02.txt"]), (loose(folder), recorded(folder, "one"), recorded(folder, "two")))
    check("... and the one of the program is untouched", (folder / "streamer" / "recordings" / "demo.txt").read_bytes() == demo, "")
    for name, state in run.states.items(): is_tidy(check, name, state)


def recordings_of_one_not_saved(check, root, port):
    """A world that is left without being saved loses no recording: they stay, and are those of the next one that is not saved. The question before says how many."""
    folder = make_folder(root, "worlds-loose", {"wave": wave(4), "lift": wave(4)})
    make_worlds(check, make_folder(root, "worlds-loose-model", {}), port, ["other"])
    (folder / "scenes").mkdir()
    (root / "worlds-loose-model" / "scenes" / "other").rename(folder / "scenes" / "other")
    before = everything_in(folder / "streamer" / "recordings")
    run = simulate(folder, port, [
        "wait 0.3", *BOX, *NEW, "state asked", "click-on Do not save", *ON_HOME, "state next", *open_world("other"), *ON_HOME, "state other",
        *BOX, *NEW, "state asked_other", "click-on Do not save", *ON_HOME, "state again", "quit"], STUDIO)
    check.ran_clean(run)
    check("the question says how many there are, and that they are kept", run["asked"]["status"] == "The world is not saved. Save it before you start a new one? It has 2 recordings, kept either way.", run["asked"]["status"])
    check("they are those of the next world that is not saved", heard_of(run["next"]) == heard_of(run["again"]) == ["lift", "wave"], (heard_of(run["next"]), heard_of(run["again"])))
    check("... and not of one that is", heard_of(run["other"]) == [] and run["other"]["scene"] == "other", heard_of(run["other"]))
    check("without any the question says nothing of them", run["asked_other"]["status"] == "The world is not saved. Save it before you start a new one?", run["asked_other"]["status"])
    check("not one byte of them is another", everything_in(folder / "streamer" / "recordings") == before, "")
    for name, state in run.states.items(): is_tidy(check, name, state)


def recordings_go_along(check, root, port):
    """Copy and saving under another name take a copy of the recordings along, Rename keeps them, Delete says how many go into the Trash with the world."""
    (root / "worlds-along").mkdir()
    with OwnDisk(root / "worlds-along") as disk:
        folder = make_folder(disk.place, "project", {"wave": wave(4), "lift": wave(4)})
        make_worlds(check, folder, port, ["bench"])
        bench = everything_in(folder / "scenes" / "bench")
        check("the world has them in its folder", set(bench) == {"scene.xml", "recordings/wave.txt", "recordings/lift.txt"}, list(bench))
        run = simulate(folder, port, [
            "wait 0.3", *ON_WORLD, "click-on bench", "click-on Copy", "wait 0.1", READ, "click-on Open", "wait 0.1", READ, *ON_HOME, "state copied", "click-on wave", "click-on Rename", "type ^mine", "key enter", "wait 0.1", *ON_WORLD,
            "click-on bench copy", "click-on Rename", "wait 0.1", "type ^tower", "key enter", "wait 0.1", *ON_HOME, "state renamed", *ON_WORLD, *save_on_page("third"), *ON_HOME, "state third",
            *ON_WORLD, "click-on tower", "click-on Delete", "wait 0.1", "state asked", "click-on Delete", "wait 0.1", "state deleted", "quit"], STUDIO)
        check.ran_clean(run)
        check("Copy takes them along", heard_of(run["copied"]) == ["lift", "wave"] and run["copied"]["scene"] == "bench copy", (run["copied"]["scene"], heard_of(run["copied"])))
        check("Rename keeps them", (run["renamed"]["scene"], sorted(heard_of(run["renamed"]))) == ("tower", ["lift", "mine"]), (run["renamed"]["scene"], heard_of(run["renamed"])))
        check("saved under another name it has them too", (run["third"]["scene"], sorted(heard_of(run["third"]))) == ("third", ["lift", "mine"]) and recorded(folder, "third") == ["lift.txt", "mine.txt"], (run["third"]["scene"], recorded(folder, "third")))
        check("Delete says how many go with it", run["asked"]["status"] == "Delete the world tower? It goes into the Trash with its 2 recordings, so you can get it back.", run["asked"]["status"])
        in_trash = everything_in(disk.trash() / "tower")
        check("... and there they are", (in_trash["recordings/mine.txt"], in_trash["recordings/lift.txt"]) == (bench["recordings/wave.txt"], bench["recordings/lift.txt"]) and disk.in_trash() == ["tower"], list(in_trash))
        check("the first world is as it was all along", everything_in(folder / "scenes" / "bench") == bench, "")
        for name, state in run.states.items(): is_tidy(check, name, state)


def those_of_no_world(check, root, port):
    """Recordings that belong to no world can be added to the one that is open. None is written over, and none can be added while a recording is played or made."""
    folder = make_folder(root, "worlds-add", {"wave": wave(6), "lift": wave(4), "demo": wave(4)})
    make_worlds(check, make_folder(root, "worlds-add-model", {}), port, ["bench"])
    (folder / "scenes").mkdir()
    (root / "worlds-add-model" / "scenes" / "bench").rename(folder / "scenes" / "bench")
    own = folder / "scenes" / "bench" / "recordings"
    own.mkdir()
    write_recording(own / "wave.txt", wave(5))
    before, own_wave = everything_in(folder / "streamer" / "recordings"), (own / "wave.txt").read_bytes()
    line, button = "2 recordings belong to no world yet", "Add them to this world"

    own.chmod(0o500)
    run = simulate(folder, port, ["wait 0.3", *ON_HOME, "state no_world", *open_world("bench"), *ON_HOME, "state offered", f"click-on {button}", "wait 0.1", "state failed", "quit"], STUDIO)
    own.chmod(0o700)
    check.ran_clean(run)
    check("a world that is not saved has them already, so nothing is offered", not says(run["no_world"], line) and button not in controls(run["no_world"]), controls(run["no_world"]))
    check("in a saved world the page says how many there are, with a button", says(run["offered"], line) and button in controls(run["offered"]) and heard_of(run["offered"]) == ["wave", "demo"], controls(run["offered"]))
    check("when they cannot be added it says so", run["failed"]["status"].startswith("Could not add all of them: ") and run["failed"]["status_is_warning"] == "1", run["failed"]["status"])
    check("... they are still offered, and none is lost", says(run["failed"], line) and everything_in(folder / "streamer" / "recordings") == before, loose(folder))

    run = simulate(folder, port, [
        "wait 0.3", *open_world("bench"), *plays_on_arm(), "wait-for source ArmPlayback 10", "click-on Workspace", f"click-on {button}", "wait 0.1", "state playing", "wait-for source None 30",
        *PICK_ARM, "untick Move the real arm", "click-on Record by hand", "wait 0.2", "click-on Workspace", f"click-on {button}", "wait 0.1", "state counting", "wait-for rec_live 1 10", "wait 0.3", "key space", "wait-for source None 20", "wait 0.1",
        f"click-on {button}", "wait 0.1", "state added", "click-on wave 2", "wait 0.1", "state picked", *NEW, "click-on Do not save", *ON_HOME, "state new", "quit"], STUDIO)
    check.ran_clean(run)
    check("while one is played on the arm the button does nothing", run["playing"]["source"] == "ArmPlayback" and says(run["playing"], line) and heard_of(run["playing"]) == ["wave", "demo"], (run["playing"]["source"], heard_of(run["playing"])))
    check("... nor while one is about to be made", number(run["counting"], "countdown_left") > 0 and says(run["counting"], line) and heard_of(run["counting"]) == ["wave", "demo"], (run["counting"]["countdown_left"], heard_of(run["counting"])))
    check("they are added, and it says so", run["added"]["status"] == "Added 2 recordings to bench." and sorted(heard_of(run["added"])) == ["demo", "lift", "take-01", "wave", "wave 2"], (run["added"]["status"], heard_of(run["added"])))
    check("... the line and the button are gone", not says(run["added"], "belong to no world") and button not in controls(run["added"]), controls(run["added"]))
    check("... and one can be picked", run["picked"]["chosen"] == "wave 2", run["picked"]["chosen"])
    check("a name that was taken stays with the one that had it", (own / "wave.txt").read_bytes() == own_wave and (own / "wave 2.txt").read_bytes() == before["wave.txt"] and (own / "lift.txt").read_bytes() == before["lift.txt"], recorded(folder, "bench"))
    check("only the one of the program is left where they were", loose(folder) == ["demo.txt"] and heard_of(run["new"]) == ["demo"], (loose(folder), heard_of(run["new"])))
    for name, state in run.states.items(): is_tidy(check, name, state)

    # Of a single one it speaks as of one, also in a small window.
    write_recording(folder / "streamer" / "recordings" / "single.txt", wave(4))
    run = simulate(folder, port, ["wait 0.3", *open_world("bench"), *ON_HOME, "wheel 476 400 -400", "wait 0.1", "state one", "click-on Add it to this world", "wait 0.1", "state one_added", "quit"], STUDIO + ["--size", "900", "600"])
    check.ran_clean(run)
    check("one is spoken of as one", says(run["one"], "1 recording belongs to no world yet") and run["one_added"]["status"] == "Added 1 recording to bench." and "single.txt" in recorded(folder, "bench"), run["one_added"]["status"])
    for name, state in run.states.items(): is_tidy(check, name, state)


def sweep(lift: float, elbow: float, seconds: float = 8.0) -> list:
    """From rest to there and back, in ticks of the servos."""
    samples = []
    for k in range(int(seconds * 120)):
        t = k / 120
        s = (1 - math.cos(math.pi * min(t, seconds - t, 3) / 3)) / 2
        samples.append((1000 + t, test_play_on_arm.angles([start + change * s for start, change in zip(test_play_on_arm.REST, (0, lift, elbow, 0, 0, 0))])))
    return samples


def without_the_arm(check, root, port):
    """A world without the arm has its recordings all the same. They are read, renamed, deleted and added to, but not played. The world is copied, renamed and
    deleted as any other. While the arm of another world is in use, it is not opened."""
    (root / "worlds-no-arm").mkdir()
    with OwnDisk(root / "worlds-no-arm") as disk:
        folder = make_folder(disk.place, "worlds", {"wave": wave(6), "lift": wave(4)})
        run = simulate(folder, port, [
            "wait 0.3", *ON_SCREEN_ONLY, *DELETE_ARM, *save_as("bare"), *NEW, *ON_HOME, "state new",
            *open_world("bare"), *ON_HOME, "state list", "click-on wave", "wait 0.1", "state wave", "untick Physics", "click-on Play physics", "wait 0.3", "state not_played", "tick Physics",
            "click-on Rename", "wait 0.1", "type ^far wave", "key enter", "wait 0.3", "click-on lift", "click-on Delete recording", "wait 0.1", "state asked", "click-on Delete", "wait 0.3", "state deleted", "quit"], STUDIO)
        check.ran_clean(run)
        check("its recordings went with it", run["new"]["recordings"] == "" and run["list"]["scene"] == "bare" and followers(run["list"]) == [] and {"wave", "lift"} <= set(controls(run["list"])), (run["new"]["recordings"], controls(run["list"])))
        check("one can be looked at", "Replay" in controls(run["wave"]) and run["wave"]["chosen"] == "wave", (controls(run["wave"]), run["wave"]["chosen"]))
        check("... but not played by an arm", (run["not_played"]["source"], run["not_played"]["countdown_left"], run["not_played"]["jobs_on"]) == ("None", "0", "0"), (run["not_played"]["source"], run["not_played"]["jobs_on"]))
        check("one is renamed and one deleted, in its folder", recorded(folder, "bare") == ["far wave.txt"] and disk.in_trash() == ["lift.txt"], (recorded(folder, "bare"), disk.in_trash()))
        for name, state in run.states.items(): is_tidy(check, name, state)

        run = simulate(folder, port, ["wait 0.3", *RECORD, *open_world("bare"), *ON_HOME, "state offered", "click-on Add it to this world", "wait 0.1", "state added", "quit"], STUDIO)
        check.ran_clean(run)
        check("one that belongs to no world can be added to it", says(run["offered"], "1 recording belongs to no world yet") and len(recorded(folder, "bare")) == 2 and list((folder / "streamer" / "recordings").iterdir()) == [], (recorded(folder, "bare"), run["added"]["status"]))
        for name, state in run.states.items(): is_tidy(check, name, state)

        # The world that is open has the arm. It is in use without a recording, so its world could be left for another with the arm.
        try_it = ["click-on World", "wait 0.1", "click-on bare", "click-on Open", "wait 0.1", READ, "wait 0.1"]
        run = simulate(folder, port, [
            "wait 0.3", *ON_SCREEN_ONLY, *save_as("bench"),
            *OPEN_REAL_ARM, "click-on Follow live arm", "wait-for source Live 5", *try_it, "state live", "click-on Stop following", "wait-for source None 10",
            *PICK_ARM, *SWITCH_ON[len(OPEN_REAL_ARM):], "wait-for have_ranges 1 10", "wait 1", *try_it, "state sliders", "click-on Stop: back to rest", "wait-for source None 20", *try_it[1:], "state free", "quit"], STUDIO)
        check.ran_clean(run)
        for name, source, press in (("live", "Live", "Stop following"), ("sliders", "Edit", "Stop: back to rest")):
            state = run[name]
            check(f"{name}: a world without the arm is not opened while the arm is in use", (state["scene"], followers(state), state["source"]) == ("bench", ["SO-101"], source), (state["scene"], state["parts"], state["source"]))
            said = f'SO-101 is in use, so it has to stay. Press "{press}" first.' if name == "live" else "The real arm follows the sliders."
            check(f"{name}: ... and what to press is there", state["status"] == said and press in controls(state), (state["status"], controls(state)))
        check("once it is free the world is opened", run["free"]["scene"] == "bare" and followers(run["free"]) == [], (run["free"]["scene"], run["free"]["status"]))
        for name, state in run.states.items(): is_tidy(check, name, state)

        before = everything_in(folder / "scenes" / "bare")
        run = simulate(folder, port, [
            "wait 0.3", *open_world("bare"), *ON_WORLD, "click-on bare", "click-on Copy", "wait 0.1", READ, "state copied", "click-on bare", "click-on Rename", "wait 0.1", "type ^floor", "key enter", "wait 0.2", "state renamed",
            "click-on bare copy", "click-on Open", "wait 0.1", READ, *ON_HOME, "state copy_opened", *ON_WORLD, "click-on bare copy", "click-on Delete", "wait 0.1", "state asked", "click-on Delete", "wait 0.2", "state deleted", "quit"], STUDIO)
        check.ran_clean(run)
        check("a copy has all that it has", listed(run["copied"])[0] == "bare copy" and everything_in(folder / "scenes" / "floor") == before and "bare copy" in disk.in_trash() and everything_in(disk.trash() / "bare copy") == before, (listed(run["copied"]), worlds_in(folder), disk.in_trash()))
        check("it is renamed while it is open", run["renamed"]["scene"] == "floor" and worlds_in(folder) == ["bench", "floor"], (run["renamed"]["scene"], worlds_in(folder)))
        check("the copy opens without the arm, with its recordings", run["copy_opened"]["scene"] == "bare copy" and followers(run["copy_opened"]) == [] and "far wave" in controls(run["copy_opened"]), (run["copy_opened"]["scene"], controls(run["copy_opened"])))
        check("when the one that is open is deleted, a new one with the arm begins", (run["deleted"]["scene"], followers(run["deleted"])) == ("", ["SO-101"]), (run["deleted"]["scene"], run["deleted"]["parts"]))
        for name, state in run.states.items(): is_tidy(check, name, state)


def the_one_that_is_checked_is_played(check, root, port):
    """On pretend servos: two worlds have a recording of the same name, and so has the one that is not saved. What is checked before the motors go on, and what the
    motors are then sent, is that of the world that is open."""
    lifts = {"low": 1500, "high": 900, "loose": 300}
    for world, other in (("low", "high"), ("high", "low")):
        folder = make_folder(root, f"worlds-arm-{world}", {})
        (folder / "streamer" / "play_on_arm.py").write_text(f"#!{sys.executable}\n" + PRETEND_SERVOS.format(streamer=str(STREAMER)))
        make_worlds(check, folder, port, ["low", "high"])
        for name, lift in lifts.items():
            place = folder / "streamer" / "recordings" if name == "loose" else folder / "scenes" / name / "recordings"
            place.mkdir(exist_ok=True)
            write_recording(place / "wave.txt", sweep(lift, -900))
        give = lambda name: ["tick Move the real arm", *plays("wave"), "click-on Play physics", "wait 0.1", f"state asked_{name}"]
        run = simulate(folder, port, [
            "wait 0.3", *open_world(other), *OPEN_REAL_ARM, *give(other), "click-on Cancel", *open_world(world)[:-2], "click-on Do not save", "wait 0.1", READ, *PICK_ARM, *give(world),
            "click-on Switch the motors on and play", "wait-for source ArmPlayback 5", "wait 3", "click-on World", f"click-on {other}", "click-on Open", "click-on New", "wait 0.1", "state plays",
            "wait-for source None 40", "wait 0.1", "state end", "quit"], STUDIO)
        check.ran_clean(run)
        into_table = lambda name: run[f"asked_{name}"]["status"].startswith("In this recording the arm goes")
        check(f"{world}: only of the one that goes into the table the question says so", into_table("low") and not into_table("high") and run["asked_high"]["status"].startswith("This switches the real arm's motors on"), (run["asked_low"]["status"], run["asked_high"]["status"]))
        sent = [int(ticks) for ticks in re.findall(r"^Goal_Position .*'shoulder_lift', (\d+)", (folder / "streamer" / "sent.log").read_text(), re.M)]
        furthest = max(sent) - test_play_on_arm.REST[LIFT]
        check(f"{world}: the motors were sent the one of this world", abs(furthest - lifts[world]) < 20, furthest)
        check(f"{world}: no other world was opened meanwhile", (run["plays"]["scene"], run["plays"]["source"]) == (world, "ArmPlayback"), (run["plays"]["scene"], run["plays"]["source"]))
        check(f"{world}: it says what it played", run["end"]["status"].startswith("Played wave. The arm is back at rest"), run["end"]["status"])


def not_left_while_recording(check, root, port):
    """While a recording is played on the real arm, here a pretend one, or made, the world it belongs to is not left, renamed, copied or deleted. It can be saved.
    One that an arm on screen plays holds nothing back."""
    folder = make_folder(root, "worlds-held", {"wave": wave(20)})
    make_worlds(check, folder, port, ["one", "two"])
    try_all = ["click-on World", "wait 0.1", "click-on two", "click-on Open", "click-on New", "click-on one", "click-on Copy", "click-on Rename", "click-on Delete", "wait 0.1"]
    run = simulate(folder, port, [
        "wait 0.3", *open_world("one"), *OPEN_REAL_ARM, "tick Move the real arm", *plays("wave"), *BOX, "click-on Play physics", "click-on Switch the motors on and play", "wait-for source ArmPlayback 10", "click-on Home", *try_all, "state playing",
        *save_on_page("three"), "state another_name", *save_on_page("one"), "state saved", "click-on Home", "click-on Undo", "click-on Undo", "click-on Undo", "wait 0.1", "state undone", "click-on Stop: back to rest", "wait-for source None 30",
        *PICK_ARM, "untick Move the real arm", "click-on Record by hand", "wait 0.3", *try_all, "state counting", "wait-for rec_live 1 10", "click-on Home", *try_all, "state by_hand", "key space", "wait-for source None 20", "wait 0.3",
        "click-on Home", "click-on Record the world", "wait 0.3", *try_all, "state recording", "key space", "wait 0.6",
        "click-on Reset", *PICK_ARM, *plays("wave"), "untick Physics", "click-on Play physics", "wait 0.3", "click-on World", "state on_screen", "click-on two", "click-on Open", "wait 0.1", "state asked", "click-on Do not save", "wait 0.1", READ, "state left", "quit"], STUDIO, timeout=150)
    check.ran_clean(run)
    check("the scenario looked while each was going on", [run["playing"]["source"], number(run["counting"], "countdown_left") > 0, run["by_hand"]["source"], run["recording"]["world_is_recorded"]] == ["ArmPlayback", True, "Record", "take-02"], [run[name]["source"] for name in ("playing", "counting", "by_hand", "recording")])
    for name in ("playing", "counting", "by_hand", "recording"):
        check(f"{name}: the world stays open", run[name]["scene"] == "one" and "?" not in run[name]["status"] and "Do not save" not in controls(run[name]), (run[name]["scene"], run[name]["status"]))
    check("it is not saved as another world", (run["another_name"]["scene"], run["another_name"]["status"]) == ("one", "Stop the recording first. It belongs to this world."), (run["another_name"]["scene"], run["another_name"]["status"]))
    check("... but as itself", (run["saved"]["scene_unsaved"], run["saved"]["status"]) == ("0", "Saved one."), run["saved"]["status"])
    check("Undo takes back what was done in it, and not that it was opened", run["undone"]["scene"] == "one" and number(run["undone"], "undo_steps") == 1 and run["undone"]["source"] == "ArmPlayback", (run["undone"]["scene"], run["undone"]["undo_steps"], run["undone"]["status"]))
    check("nothing on the disk has moved", worlds_in(folder) == ["one", "two"] and recorded(folder, "one") == ["take-01.txt", "take-02.txt", "wave.txt"] and recorded(folder, "two") == ["wave.txt"], (worlds_in(folder), recorded(folder, "one"), recorded(folder, "two")))
    check("while only an arm on screen plays, Open asks at once whether to save", run["on_screen"]["jobs_going"] == "1" and "Do not save" in controls(run["asked"]), (run["on_screen"]["jobs"], run["asked"]["status"]))
    check("... and then opens the other", run["left"]["scene"] == "two" and run["left"]["jobs_on"] == "0", (run["left"]["scene"], run["left"]["jobs_on"]))
    for name, state in run.states.items(): is_tidy(check, name, state)


SCENARIOS = [page, copy_and_rename, save_under_another_name, delete, as_it_was_left, cmd_s, many_worlds, left_while_physics_is_on, each_has_its_recordings, recordings_of_one_not_saved, recordings_go_along, those_of_no_world, without_the_arm, the_one_that_is_checked_is_played, not_left_while_recording]


if __name__ == "__main__":
    sys.exit(run_in_turns([named_in_the_command(SCENARIOS)], "worlds"))
