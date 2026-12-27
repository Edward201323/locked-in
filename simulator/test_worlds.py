#!/usr/bin/env python3
"""Check the worlds in the real program: saving, opening, copying, renaming and deleting them. Needs no arm; about a minute.

    python simulator/test_worlds.py            # everything
    python simulator/test_worlds.py copy       # only the scenarios whose name contains "copy"

It works as test_menu.py does, and takes its helpers from there. Deleting is checked on a small disk of its own, made for the test and
taken away again: a disk has its own Trash, so nothing of this ends up in the Trash of whoever runs it.
"""

import os
import pathlib
import re
import subprocess
import sys
import time

import test_menu as M
from test_menu import NEW, READ, STUDIO, THERE, controls, make_folder, number, parts, says, simulate

ON_WORLD = ["click-on World", "wait 0.1"]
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
    return [M.SCENE_NAME, "wait 0.1", f"type ^{name}", "click-on Save", "wait 0.1", READ]


def make_worlds(c, folder, port, names) -> None:
    """Saves worlds with these names, one after the other: the first has one box, the second two, and so on."""
    run = simulate(folder, port, ["wait 0.3", *(step for name in names for step in ("click-on + Part", *M.save_as(name)))] + ["quit"], STUDIO)
    c.ran_clean(run)


def page(c, root, port):
    """The World page has the name of the world that is open, whether it is saved, Save, New, and the list of all, the one saved last first."""
    folder = make_folder(root, "worlds-page", {})
    run = simulate(folder, port, [
        "wait 0.3", *ON_WORLD, "state empty", *save_on_page("first"), "state first", "click-on Moon", "state changed", "click-on Save", "wait 0.1", READ, "state saved_again",
        "click-on New", "state new", "click-on Toolbox", "click-on Ball", *ON_WORLD, *save_on_page("second"), "state second", "click-on first", "state picked", "click-on Open", "wait 0.1", READ, "state opened",
        "click-on Save", "wait 0.1", READ, "state saved_last", "click-on Home", "state home", *M.OPEN, "state from_home", "quit"], STUDIO)
    c.ran_clean(run)
    empty = controls(run["empty"])
    c("the worlds are at the top of the page", empty[empty.index("World"):][:4] == ["World", "Save", "New", "Your worlds"] and empty.index("Your worlds") < empty.index("Gravity like on"), empty)
    c("... with nothing in the list yet", listed(run["empty"]) == [] and says(run["empty"], "None yet"), listed(run["empty"]))
    c("... and a name to save under", run["empty"]["scene"] == "" and says(run["empty"], "world-01"), M.texts(run["empty"])[:8])
    c("Save makes a world of that name", worlds_in(folder) == ["first", "second"] and (run["first"]["scene"], run["first"]["status"]) == ("first", "Saved first."), run["first"]["status"])
    c("... which is in the list, and open", listed(run["first"]) == ["first"] and says(run["first"], "open"), listed(run["first"]))
    c("the page says when there is something to save", [says(run[name], "Not saved") for name in ("first", "changed", "saved_again")] == [False, True, False] and says(run["saved_again"], "Saved"), M.texts(run["changed"])[:10])
    c("New begins one with only the arm and the table", parts(run["new"]) == {} and run["new"]["scene"] == "" and listed(run["new"]) == ["first"], run["new"]["parts"])
    c("the one saved last comes first", (listed(run["second"]), listed(run["saved_last"])) == (["second", "first"], ["first", "second"]), (listed(run["second"]), listed(run["saved_last"])))
    c("a click on one picks it and opens nothing", (run["picked"]["picked_world"], run["picked"]["scene"]) == ("first", "second"), (run["picked"]["picked_world"], run["picked"]["scene"]))
    c("... and there is what can be done with it", all(name in controls(run["picked"]) for name in IN_LIST), controls(run["picked"]))
    c("Open opens the one that is picked", (run["opened"]["scene"], run["opened"]["status"], parts(run["opened"]), number(run["opened"], "gravity")) == ("first", "Opened first.", {}, 1.6), (run["opened"]["scene"], run["opened"]["status"]))
    c("... and the page stays", run["opened"]["shown"] == "World", run["opened"]["shown"])
    c("Home has the section too", {"World section", "Save", "Open", "New"} <= set(controls(run["home"])) and says(run["home"], "World"), controls(run["home"]))
    c("... where Open goes to the list", run["from_home"]["shown"] == "World" and listed(run["from_home"]) == ["first", "second"], run["from_home"]["shown"])
    for name, state in run.states.items(): M.is_tidy(c, name, state)
    scene_words = [(name, text.words) for name, state in run.states.items() for text in M.texts(state) if re.search(r"\bscenes?\b", text.words, re.I)]
    c("no word on screen says scene", not scene_words, scene_words)


def copy_and_rename(c, root, port):
    """Copy makes a second world with all that is in the first. Rename changes the name alone. Neither touches another world."""
    folder = make_folder(root, "worlds-copy", {})
    long_name = "a world with 22 letter"
    make_worlds(c, folder, port, ["bench", long_name])
    bench = everything_in(folder / "scenes" / "bench")
    rename_to = lambda name: ["click-on Rename", "wait 0.1", f"type ^{name}"]
    run = simulate(folder, port, [
        "wait 0.3", *ON_WORLD, "click-on bench", "click-on Copy", "wait 0.1", READ, "state copied", "click-on bench", "click-on Copy", "wait 0.1", READ, "state copied_twice", f"click-on {long_name}", "click-on Copy", "wait 0.1", READ, "state copied_long",
        "click-on bench", *rename_to("tower"), "state renaming", "click-on Save name", "state renamed", *rename_to("bench copy"), "key enter", "state taken", "click-on Cancel", "state called_off", *rename_to("<"), "key enter", "state no_name", "key esc", "wait 0.1", "state escaped",
        *rename_to("Tower"), "key enter", "state capitals", "quit"], STUDIO)
    c.ran_clean(run)
    c("Copy makes a second world, says so and picks it", (run["copied"]["status"], run["copied"]["picked_world"], run["copied"]["scene"]) == ("Copied bench to bench copy.", "bench copy", ""), (run["copied"]["status"], run["copied"]["picked_world"]))
    c("... with the same files in it", everything_in(folder / "scenes" / "bench copy") == bench and len(bench) == 1, list(bench))
    c("... at the top of the list", listed(run["copied"])[0] == "bench copy", listed(run["copied"]))
    c("a second copy has another name", "bench copy 2" in listed(run["copied_twice"]), listed(run["copied_twice"]))
    copy_of_long = run["copied_long"]["picked_world"]
    c("the name of a copy is never too long to type", copy_of_long.endswith(" copy") and len(copy_of_long) <= 22 and long_name.startswith(copy_of_long.removesuffix(" copy")), copy_of_long)
    c("Rename has a field for the name", {"Save name", "Cancel"} <= set(controls(run["renaming"])) and "Copy" not in controls(run["renaming"]), controls(run["renaming"]))
    c("... and keeps all that is in the world", (run["renamed"]["status"], run["renamed"]["picked_world"]) == ("Renamed bench to tower.", "tower") and everything_in(folder / "scenes" / "Tower") == bench, run["renamed"]["status"])
    c("a name that is taken is refused", run["taken"]["status"] == "There is already a world called bench copy. Pick another name." and run["taken"]["status_is_warning"] == "1", run["taken"]["status"])
    c("... and so is none", run["no_name"]["status"] == "A world needs a name.", run["no_name"]["status"])
    c("Cancel and Esc leave the name", all("tower" in listed(run[name]) and "Copy" in controls(run[name]) for name in ("called_off", "escaped")), listed(run["escaped"]))
    c("only the capitals can change", run["capitals"]["status"] == "Renamed tower to Tower.", run["capitals"]["status"])
    c("the other worlds are as they were, and there are no more than these", worlds_in(folder) == sorted(["Tower", "bench copy", "bench copy 2", long_name, copy_of_long]), worlds_in(folder))
    for name, state in run.states.items(): M.is_tidy(c, name, state)

    # The world that is open has a new name from then on.
    run = simulate(folder, port, [
        "wait 0.3", *M.open_world("Tower"), "click-on + Part", "state changed", *ON_WORLD, "click-on Tower", *rename_to("castle"), "click-on Save name", "state renamed", "click-on New", "click-on Do not save", "click-on Home", "click-on Undo", "wait 0.1", "state undone",
        "click-on Save", "wait 0.1", READ, "state saved", "quit"], STUDIO)
    c.ran_clean(run)
    c("the world that is open keeps its changes when it is renamed", (run["renamed"]["scene"], run["renamed"]["scene_unsaved"], run["renamed"]["parts"]) == ("castle", "1", run["changed"]["parts"]), (run["renamed"]["scene"], run["renamed"]["scene_unsaved"]))
    c("... and Undo after leaving it comes back to the new name", (run["undone"]["scene"], run["undone"]["scene_unsaved"]) == ("castle", "1"), (run["undone"]["scene"], run["undone"]["scene_unsaved"]))
    c("... where Save saves it", run["saved"]["status"] == "Saved castle." and "castle" in worlds_in(folder) and "Tower" not in worlds_in(folder), (run["saved"]["status"], worlds_in(folder)))


def save_under_another_name(c, root, port):
    """Saving under another name makes a new world, and leaves the first as it was saved. No other world is written over."""
    folder = make_folder(root, "worlds-another", {})
    make_worlds(c, folder, port, ["one", "two"])
    one = everything_in(folder / "scenes" / "one")
    run = simulate(folder, port, ["wait 0.3", *M.open_world("one"), "click-on + Part", *ON_WORLD, *save_on_page("three"), "state three", *save_on_page("two"), "state taken", "quit"], STUDIO)
    c.ran_clean(run)
    c("there is a new world", (run["three"]["scene"], run["three"]["status"]) == ("three", "Saved three.") and worlds_in(folder) == ["one", "three", "two"], worlds_in(folder))
    c("... and the first is as it was saved", everything_in(folder / "scenes" / "one") == one, "")
    c("a name that another world has is refused", run["taken"]["status"] == "There is already a world called two. Pick another name." and run["taken"]["scene"] == "three", run["taken"]["status"])


class OwnDisk:
    """A small disk in a file, so that what is moved to the Trash goes to that of this disk."""

    def __init__(self, folder: pathlib.Path):
        self.image, self.place = folder / "disk.dmg", folder / "disk"

    def __enter__(self):
        self.place.mkdir()
        subprocess.run(["hdiutil", "create", "-size", "24m", "-fs", "APFS", "-volname", "so101 test", str(self.image), "-quiet"], check=True)
        subprocess.run(["hdiutil", "attach", str(self.image), "-nobrowse", "-mountpoint", str(self.place), "-quiet"], check=True)
        return self

    def __exit__(self, *_):
        for _ in range(10):
            if subprocess.run(["hdiutil", "detach", str(self.place), "-quiet"]).returncode == 0: return
            time.sleep(0.5)
        subprocess.run(["hdiutil", "detach", str(self.place), "-force", "-quiet"])

    def trash(self) -> pathlib.Path:
        return self.place / ".Trashes" / str(os.getuid())

    def in_trash(self) -> list[str]:
        return sorted(path.name for path in self.trash().iterdir() if path.name != ".DS_Store") if self.trash().exists() else []


def delete(c, root, port):
    """Delete asks first, and puts the world into the Trash as it is."""
    (root / "worlds-delete").mkdir()
    with OwnDisk(root / "worlds-delete") as disk:
        folder = make_folder(disk.place, "project", {})
        make_worlds(c, folder, port, ["one", "two", "three"])
        two, three = (everything_in(folder / "scenes" / name) for name in ("two", "three"))
        run = simulate(folder, port, [
            "wait 0.3", *ON_WORLD, "click-on two", "click-on Delete", "wait 0.1", "state asked", "click-on Cancel", "state cancelled", "click-on Delete", "key esc", "wait 0.1", "state escaped", "click-on Delete", "click-on Home", "state elsewhere", "click-on World",
            "click-on Delete", "wait 0.1", "state deleted", "quit"], STUDIO)
        c.ran_clean(run)
        c("Delete asks first, and says where the world goes", run["asked"]["status"] == "Delete the world two? It goes into the Trash, so you can get it back." and run["asked"]["scene"] == "", run["asked"]["status"])
        c("... with only that to press", {"Delete", "Cancel"} <= set(controls(run["asked"])) and not {"Copy", "Save", "Moon"} & set(controls(run["asked"])), controls(run["asked"]))
        c("... on every page", "two?" in run["elsewhere"]["status"] and "Cancel" in controls(run["elsewhere"]), run["elsewhere"]["status"])
        c("Cancel and Esc leave it", all("two" in listed(run[name]) for name in ("cancelled", "escaped")), controls(run["escaped"]))
        c("then it is in the Trash, whole", disk.in_trash() == ["two"] and everything_in(disk.trash() / "two") == two, disk.in_trash())
        c("... and nowhere else", worlds_in(folder) == ["one", "three"] and listed(run["deleted"]) == ["three", "one"] and run["deleted"]["status"] == "Put two into the Trash.", (worlds_in(folder), run["deleted"]["status"]))
        for name, state in run.states.items(): M.is_tidy(c, name, state)

        run = simulate(folder, port, [
            "wait 0.3", *M.open_world("three"), "click-on + Part", "state open", *ON_WORLD, "click-on three", "click-on Delete", "wait 0.1", "state asked", "click-on Delete", "wait 0.1", "state deleted", "click-on Home", "click-on Undo", "wait 0.1", "state undone",
            "click-on Save", "wait 0.1", READ, "state saved", "quit"], STUDIO)
        c.ran_clean(run)
        c("of the world that is open it says so", "It is the one that is open." in run["asked"]["status"], run["asked"]["status"])
        c("... and a new one begins in its place", (run["deleted"]["scene"], parts(run["deleted"]), run["deleted"]["scene_unsaved"]) == ("", {}, "0"), (run["deleted"]["scene"], run["deleted"]["parts"]))
        c("... with nothing lost that was not saved: Undo brings it back as a world to save", (run["undone"]["scene"], run["undone"]["scene_unsaved"], run["undone"]["parts"]) == ("", "1", run["open"]["parts"]), (run["undone"]["scene"], run["undone"]["scene_unsaved"]))
        c("... and the one in the Trash stays as it was saved", everything_in(disk.trash() / "three") == three and run["saved"]["scene"] != "three", (disk.in_trash(), run["saved"]["scene"]))


def as_it_was_left(c, root, port):
    """A world comes back with its light, its speed of time and its view. None of these alone is something to save."""
    folder = make_folder(root, "worlds-left", {})
    look = ["click-on View", "click-on Desk lamp", "click-on Top (3)", THERE, *ON_WORLD, "click-on ½×"]
    run = simulate(folder, port, [
        "wait 0.3", *look, "state looked", *save_on_page("dim"), "state saved", "click-on 2×", "click-on View", "click-on Daylight", "click-on Front (1)", THERE, "state other", "click-on Home", *NEW, "state new", *M.open_world("dim"), THERE, "state opened",
        "click-on View", "click-on Studio", "click-on Light: Studio", "click-on Home (R)", THERE, "close", "wait 3", "state still_there"], STUDIO)
    c("the program closed without asking about the light, the time and the view", run.code == 0 and "still_there" not in run.states, (run.code, list(run.states)))
    left = lambda state: [state[key] for key in ("light", "time_speed", "eye", "heading_deg", "pitch_deg")]
    c("none of them is something to save", [run[name]["scene_unsaved"] for name in ("looked", "saved", "other")] == ["0"] * 3, run["other"]["scene_unsaved"])
    c("a new world keeps the light and the time that are set", left(run["new"]) == left(run["other"]) and run["new"]["light"] == "Daylight", left(run["new"]))
    c("a world that is opened has them as it was saved", left(run["opened"]) == left(run["saved"]) and left(run["saved"])[:2] == ["Desk lamp", "0.5"], (left(run["opened"]), left(run["saved"])))

    text = scene_file(folder, "dim").read_text()
    older = re.sub(r' (light|time_speed)="[^"]*"', "", text)
    assert older != text
    for name, words in {"older": older, "unknown": text.replace("Desk lamp", "Candle")}.items():
        scene_file(folder, name).parent.mkdir()
        scene_file(folder, name).write_text(words)
    run = simulate(folder, port, ["wait 0.3", "click-on View", "click-on Daylight", *ON_WORLD, "click-on 2×", "click-on Home", *M.open_world("older"), "state older", *M.open_world("unknown"), "state unknown", "quit"], STUDIO)
    c.ran_clean(run)
    c("one from before these were saved opens with what is set now", (run["older"]["scene"], *left(run["older"])[:2]) == ("older", "Daylight", "2"), left(run["older"]))
    c("... and so does one with a light that this program has not", (run["unknown"]["scene"], *left(run["unknown"])[:2]) == ("unknown", "Daylight", "0.5"), left(run["unknown"]))


def cmd_s(c, root, port):
    """Cmd S saves, from every page and also while one types, and says so where one can see it. It does not move the camera."""
    folder = make_folder(root, "worlds-cmd-s", {})
    run = simulate(folder, port, [
        "wait 0.3", "click-on + Part", "key cmd-s", "wait 0.1", READ, "state home", "click-on Workspace", M.SCENE_NAME, "wait 0.1", "type ^my bench", "key cmd-s", "wait 0.1", READ, "state typing",
        "click-on + Part", "click-on View", "wait 0.1", "key cmd-s", "wait 0.1", READ, "wait 0.1", "state view", "wait 3", "click-on Home", "click-on + Part", "key tab", "wait 0.1", "key cmd-s", "wait 0.1", READ, "wait 0.1", "state hidden", "key tab",
        "wait 0.3", "state before", "hold cmd 1.5", "hold s 0.5", "wait 1.5", "state after", "hold s 0.5", "wait 0.7", "state moved", "click-on Keys", "wait 0.1", "state keys", "quit"], STUDIO)
    c.ran_clean(run)
    c("on Home it saves under the name that stands there", (run["home"]["scene"], run["home"]["status"]) == ("world-01", "Saved world-01."), run["home"]["status"])
    c("while one types the name it saves under that", (run["typing"]["scene"], run["typing"]["status"]) == ("my bench", "Saved my bench."), run["typing"]["status"])
    for name in ("view", "hidden"):
        c(f"with other things on screen it saves too ({name})", run[name]["scene_unsaved"] == "0", run[name]["scene_unsaved"])
        c("... and says so", "Saved my bench." in run[name]["texts"], run[name]["texts"][-300:])
    text = scene_file(folder, "my bench").read_text()
    c("... with all that is there", text.count('shape="box"') == 3, text.count('shape="box"'))
    c("S with Cmd does not move the camera", run["before"]["eye"] == run["after"]["eye"], (run["before"]["eye"], run["after"]["eye"]))
    c("... as S alone does", run["moved"]["eye"] != run["after"]["eye"], run["moved"]["eye"])
    c("the Keys page has it", says(run["keys"], "Cmd S") and says(run["keys"], "Save the world"), [text.words for text in M.texts(run["keys"])])
    M.is_tidy(c, "Keys", run["keys"])


def many_worlds(c, root, port):
    """More worlds than fit in the list: it scrolls, in a big and in a small window, and every word has room."""
    folder = make_folder(root, "worlds-many", {})
    make_worlds(c, folder, port, ["model"])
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
        c.ran_clean(run)
        what = f"{size[0]} x {size[1]}"
        c(f"{what}: the first are in sight", listed(run["top"])[0] == "model" and listed(run["top"])[1:] == names[:len(listed(run["top"])) - 1], listed(run["top"]))
        c(f"{what}: the wheel goes on through them", listed(run["middle"])[0] == names[3], listed(run["middle"]))
        c(f"{what}: ... to the last", listed(run["end"])[-1] == names[-1], listed(run["end"]))
        c(f"{what}: and what is out of sight at first can be opened", run["opened"]["scene"] == names[-1], run["opened"]["scene"])
        for name, state in run.states.items(): M.is_tidy(c, f"{what}, {name}", state)


def locked(c, root, port):
    """While physics is on, no other world is opened and the one that is open is not taken away. Its name can change."""
    folder = make_folder(root, "worlds-locked", {})
    make_worlds(c, folder, port, ["one", "two"])
    run = simulate(folder, port, [
        "wait 0.3", *M.open_world("two"), *ON_WORLD, "state start", "click-on Play physics", "wait 0.2", "click-on one", "click-on Open", "click-on New", "click-on two", "click-on Delete", "wait 0.1", "state refused", "click-on Copy", "wait 0.1", READ, "state copied", "click-on Stop physics", "quit"], STUDIO)
    c.ran_clean(run)
    c("Open, New and Delete do nothing", (run["refused"]["scene"], run["refused"]["physics"], run["refused"]["undo_steps"]) == ("two", "playing", run["start"]["undo_steps"]) and "Cancel" not in controls(run["refused"]), (run["refused"]["scene"], controls(run["refused"])))
    c("... but a copy can be made", run["copied"]["picked_world"] == "two copy", run["copied"]["picked_world"])


SCENARIOS = [page, copy_and_rename, save_under_another_name, delete, as_it_was_left, cmd_s, many_worlds, locked]


if __name__ == "__main__":
    sys.exit(M.run_in_turns([M.named_in_the_command(SCENARIOS)], "worlds"))
