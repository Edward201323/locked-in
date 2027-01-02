#!/usr/bin/env python3

import math
import os
import pathlib
import re
import sys
import time

from menu_state import added_parts, arms_that_follow, check_tidy, controls, menu_says, menu_texts, number
from menu_steps import (
    ADD_BOX, DELETE_ARM, FOCUS_SCENE_NAME, GO_TO_WORLD_PAGE, NEW_WORLD, OPEN_REAL_ARM_SECTION, PICK_ARM,
    RECORDING_LABELS, SWITCH_MOTORS_ON, TICK_REAL_ARM, UNTICK_REAL_ARM, WAIT_FOR_ARM_SCRIPT, WAIT_FOR_CAMERA,
    WAIT_FOR_FILES, WAIT_UNTIL_ARM_SCRIPT_ENDS, open_world, play_on_real_arm, play_recording, save_as, type_in,
)
from simulator_run import (
    LIFT, STREAMER, STUDIO_STYLE, TemporaryDisk, chosen_scenarios, make_folder, run_in_turns, simulate, wave_samples,
    write_recording,
)
from test_play_arm import ON_SCREEN_ONLY, PRETEND_SERVOS

import test_play_on_arm

SHOW_WORLD_PAGE = ["click-on World", "wait 0.1"]
SHOW_HOME_PAGE = ["click-on View", "click-on Home", "click-on Workspace", "wait 0.1"]
RECORD_AND_RESET = ["click-on Record the world", "wait 0.6", "key space", "wait 0.3", "click-on Reset", "wait 0.2"]
WORLD_BUTTONS = ["Open", "Copy", "Rename", "Delete"]


def scene_file(folder: pathlib.Path, name: str) -> pathlib.Path:
    return folder / "scenes" / name / "scene.xml"


def worlds_on_disk(folder: pathlib.Path) -> list[str]:
    return sorted(path.name for path in (folder / "scenes").iterdir())


def worlds_in_list(state: dict) -> list[str]:
    words = controls(state)
    return words[words.index("Your worlds") + 1:words.index("Open")]


def file_contents(folder: pathlib.Path) -> dict:
    return {str(path.relative_to(folder)): path.read_bytes() for path in folder.rglob("*") if path.is_file()}


def save_on_page(name: str) -> list[str]:
    return [FOCUS_SCENE_NAME, "wait 0.1", f"type ^{name}", "click-on Save", "wait 0.1", WAIT_FOR_FILES]


def make_worlds(check, folder, port, names) -> None:
    run = simulate(
        folder,
        port,
        ["wait 0.3", *(step for name in names for step in (*ADD_BOX, *save_as(name)))] + ["quit"],
        STUDIO_STYLE,
    )
    check.ran_clean(run)


def page(check, root, port):
    folder = make_folder(root, "worlds-page", {})
    run = simulate(folder, port, [
        "wait 0.3", *SHOW_WORLD_PAGE, "state empty",
        *save_on_page("first"), "state first",
        "click-on Gravity like on", "click-on Moon", "state changed",
        "click-on Save", "wait 0.1", WAIT_FOR_FILES, "state saved_again",
        "click-on New", "state new",
        "click-on Toolbox", "click-on Ball", "key enter", *SHOW_WORLD_PAGE, *save_on_page("second"), "state second",
        "click-on first", "state picked",
        "click-on Open", "wait 0.1", WAIT_FOR_FILES, "state opened",
        "click-on Save", "wait 0.1", WAIT_FOR_FILES, "state saved_last",
        "click-on Home", "state home",
        *GO_TO_WORLD_PAGE, "state from_home",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    empty = controls(run["empty"])
    check(
        "the worlds are at the top of the page, under the bar",
        empty[empty.index("Record the world") + 1:][:4] == ["World", "Save", "New", "Your worlds"],
        empty,
    )
    check(
        "... with nothing in the list yet",
        worlds_in_list(run["empty"]) == [] and menu_says(run["empty"], "None yet"),
        worlds_in_list(run["empty"]),
    )
    check(
        "... and a name to save under",
        run["empty"]["scene"] == "" and menu_says(run["empty"], "world-01"),
        menu_texts(run["empty"])[:8],
    )
    check(
        "Save makes a world of that name",
        (
            worlds_on_disk(folder) == ["first", "second"]
            and (run["first"]["scene"], run["first"]["status"]) == ("first", "Saved first.")
        ),
        run["first"]["status"],
    )
    check(
        "... which is in the list, and open",
        worlds_in_list(run["first"]) == ["first"] and menu_says(run["first"], "open"),
        worlds_in_list(run["first"]),
    )
    check(
        "the page says when there is something to save",
        (
            [menu_says(run[name], "Not saved") for name in ("first", "changed", "saved_again")] == [False, True, False]
            and menu_says(run["saved_again"], "Saved")
        ),
        menu_texts(run["changed"])[:10],
    )
    check(
        "New begins one with only the arm and the table",
        added_parts(run["new"]) == {} and run["new"]["scene"] == "" and worlds_in_list(run["new"]) == ["first"],
        run["new"]["parts"],
    )
    check.equal(
        "the one saved last comes first",
        (worlds_in_list(run["second"]), worlds_in_list(run["saved_last"])),
        (["second", "first"], ["first", "second"]),
    )
    check.equal(
        "a click on one picks it and opens nothing",
        (run["picked"]["picked_world"], run["picked"]["scene"]),
        ("first", "second"),
    )
    check(
        "... and there is what can be done with it",
        all(name in controls(run["picked"]) for name in WORLD_BUTTONS),
        controls(run["picked"]),
    )
    check(
        "Open opens the one that is picked",
        (
            run["opened"]["scene"],
            run["opened"]["status"],
            added_parts(run["opened"]),
            number(run["opened"], "gravity"),
        ) == ("first", "Opened first.", {}, 1.6),
        (run["opened"]["scene"], run["opened"]["status"]),
    )
    check.equal("... and the page stays", run["opened"]["shown"], "World")
    check(
        "Home has the name of the world that is open, and Save",
        "Save" in controls(run["home"]) and menu_says(run["home"], "first"),
        controls(run["home"]),
    )
    check(
        "... and World beside it goes to the list",
        run["from_home"]["shown"] == "World" and worlds_in_list(run["from_home"]) == ["first", "second"],
        run["from_home"]["shown"],
    )
    for name, state in run.states.items(): check_tidy(check, name, state)
    scene_words = [
        (name, text.words)
        for name, state in run.states.items()
        for text in menu_texts(state)
        if re.search(r"\bscenes?\b", text.words, re.I)
    ]
    check("no word on screen says scene", not scene_words, scene_words)


def copy_and_rename(check, root, port):
    folder = make_folder(root, "worlds-copy", {})
    long_name = "a world with 22 letter"
    make_worlds(check, folder, port, ["bench", long_name])
    bench = file_contents(folder / "scenes" / "bench")
    rename_to = lambda name: ["click-on Rename", "wait 0.1", f"type ^{name}"]
    run = simulate(folder, port, [
        "wait 0.3", *SHOW_WORLD_PAGE, "click-on bench", "click-on Copy", "wait 0.1", WAIT_FOR_FILES, "state copied",
        "click-on bench", "click-on Copy", "wait 0.1", WAIT_FOR_FILES, "state copied_twice",
        f"click-on {long_name}", "click-on Copy", "wait 0.1", WAIT_FOR_FILES, "state copied_long",
        "click-on bench", *rename_to("tower"), "state renaming",
        "click-on Save name", "state renamed",
        *rename_to("bench copy"), "key enter", "state taken",
        "click-on Cancel", "state called_off",
        *rename_to("<"), "key enter", "state no_name",
        "key esc", "wait 0.1", "state escaped",
        *rename_to("Tower"), "key enter", "state capitals",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "Copy makes a second world, says so and picks it",
        (run["copied"]["status"], run["copied"]["picked_world"], run["copied"]["scene"]) == (
            "Copied bench to bench copy.",
            "bench copy",
            "",
        ),
        (run["copied"]["status"], run["copied"]["picked_world"]),
    )
    check(
        "... with the same files in it",
        file_contents(folder / "scenes" / "bench copy") == bench and len(bench) == 1,
        list(bench),
    )
    check("... at the top of the list", worlds_in_list(run["copied"])[0] == "bench copy", worlds_in_list(run["copied"]))
    check(
        "a second copy has another name",
        "bench copy 2" in worlds_in_list(run["copied_twice"]),
        worlds_in_list(run["copied_twice"]),
    )
    copy_of_long = run["copied_long"]["picked_world"]
    check(
        "the name of a copy is never too long to type",
        (
            copy_of_long.endswith(" copy")
            and len(copy_of_long) <= 22
            and long_name.startswith(copy_of_long.removesuffix(" copy"))
        ),
        copy_of_long,
    )
    check(
        "Rename has a field for the name",
        {"Save name", "Cancel"} <= set(controls(run["renaming"])) and "Copy" not in controls(run["renaming"]),
        controls(run["renaming"]),
    )
    check(
        "... and keeps all that is in the world",
        (
            (run["renamed"]["status"], run["renamed"]["picked_world"]) == ("Renamed bench to tower.", "tower")
            and file_contents(folder / "scenes" / "Tower") == bench
        ),
        run["renamed"]["status"],
    )
    check(
        "a name that is taken is refused",
        (
            run["taken"]["status"] == "There is already a world called bench copy. Pick another name."
            and run["taken"]["status_is_warning"] == "1"
        ),
        run["taken"]["status"],
    )
    check.equal("... and so is none", run["no_name"]["status"], "A world needs a name.")
    check(
        "Cancel and Esc leave the name",
        all(
            "tower" in worlds_in_list(run[name]) and "Copy" in controls(run[name])
            for name in ("called_off", "escaped")
        ),
        worlds_in_list(run["escaped"]),
    )
    check.equal("only the capitals can change", run["capitals"]["status"], "Renamed tower to Tower.")
    check.equal(
        "the other worlds are as they were, and there are no more than these",
        worlds_on_disk(folder),
        sorted(["Tower", "bench copy", "bench copy 2", long_name, copy_of_long]),
    )
    for name, state in run.states.items(): check_tidy(check, name, state)

    run = simulate(folder, port, [
        "wait 0.3", *open_world("Tower"), *ADD_BOX, "state changed",
        *SHOW_WORLD_PAGE, "click-on Tower", *rename_to("castle"), "click-on Save name", "state renamed",
        "click-on New", "click-on Do not save", "click-on Home", "click-on Undo", "wait 0.1", "state undone",
        "click-on Save", "wait 0.1", WAIT_FOR_FILES, "state saved",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "the world that is open keeps its changes when it is renamed",
        (run["renamed"]["scene"], run["renamed"]["scene_unsaved"], run["renamed"]["parts"]) == (
            "castle",
            "1",
            run["changed"]["parts"],
        ),
        (run["renamed"]["scene"], run["renamed"]["scene_unsaved"]),
    )
    check.equal(
        "... and Undo after leaving it comes back to the new name",
        (run["undone"]["scene"], run["undone"]["scene_unsaved"]),
        ("castle", "1"),
    )
    check(
        "... where Save saves it",
        (
            run["saved"]["status"] == "Saved castle."
            and "castle" in worlds_on_disk(folder)
            and "Tower" not in worlds_on_disk(folder)
        ),
        (run["saved"]["status"], worlds_on_disk(folder)),
    )


def save_under_another_name(check, root, port):
    folder = make_folder(root, "worlds-another", {})
    make_worlds(check, folder, port, ["one", "two"])
    one = file_contents(folder / "scenes" / "one")
    run = simulate(folder, port, [
        "wait 0.3", *open_world("one"), *ADD_BOX, *SHOW_WORLD_PAGE, *save_on_page("three"), "state three",
        *save_on_page("two"), "state taken",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "there is a new world",
        (
            (run["three"]["scene"], run["three"]["status"]) == ("three", "Saved three.")
            and worlds_on_disk(folder) == ["one", "three", "two"]
        ),
        worlds_on_disk(folder),
    )
    check("... and the first is as it was saved", file_contents(folder / "scenes" / "one") == one, "")
    check(
        "a name that another world has is refused",
        (
            run["taken"]["status"] == "There is already a world called two. Pick another name."
            and run["taken"]["scene"] == "three"
        ),
        run["taken"]["status"],
    )


def delete(check, root, port):
    (root / "worlds-delete").mkdir()
    with TemporaryDisk(root / "worlds-delete") as disk:
        folder = make_folder(disk.place, "project", {})
        make_worlds(check, folder, port, ["one", "two", "three"])
        two, three = (file_contents(folder / "scenes" / name) for name in ("two", "three"))
        run = simulate(folder, port, [
            "wait 0.3", *SHOW_WORLD_PAGE, "click-on two", "click-on Delete", "wait 0.1", "state asked",
            "click-on Cancel", "state cancelled",
            "click-on Delete", "key esc", "wait 0.1", "state escaped",
            "click-on Delete", "click-on Home", "state elsewhere",
            "click-on World", "click-on Delete", "wait 0.1", "state deleted",
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        check(
            "Delete asks first, and says where the world goes",
            (
                run["asked"]["status"] == "Delete the world two? It goes into the Trash, so you can get it back."
                and run["asked"]["scene"] == ""
            ),
            run["asked"]["status"],
        )
        check(
            "... with only that to press",
            (
                {"Delete", "Cancel"} <= set(controls(run["asked"]))
                and not {"Copy", "Save", "Moon"} & set(controls(run["asked"]))
            ),
            controls(run["asked"]),
        )
        check(
            "... on every page",
            "two?" in run["elsewhere"]["status"] and "Cancel" in controls(run["elsewhere"]),
            run["elsewhere"]["status"],
        )
        check(
            "Cancel and Esc leave it",
            all("two" in worlds_in_list(run[name]) for name in ("cancelled", "escaped")),
            controls(run["escaped"]),
        )
        check(
            "then it is in the Trash, whole",
            disk.in_trash() == ["two"] and file_contents(disk.trash() / "two") == two,
            disk.in_trash(),
        )
        check(
            "... and nowhere else",
            (
                worlds_on_disk(folder) == ["one", "three"]
                and worlds_in_list(run["deleted"]) == ["three", "one"]
                and run["deleted"]["status"] == "Put two into the Trash."
            ),
            (worlds_on_disk(folder), run["deleted"]["status"]),
        )
        for name, state in run.states.items(): check_tidy(check, name, state)

        run = simulate(folder, port, [
            "wait 0.3", *open_world("three"), *ADD_BOX, "state open",
            *SHOW_WORLD_PAGE, "click-on three", "click-on Delete", "wait 0.1", "state asked",
            "click-on Delete", "wait 0.1", "state deleted",
            "click-on Home", "click-on Undo", "wait 0.1", "state undone",
            "click-on Save", "wait 0.1", WAIT_FOR_FILES, "state saved",
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        check(
            "of the world that is open it says so",
            "It is the one that is open." in run["asked"]["status"],
            run["asked"]["status"],
        )
        check(
            "... and a new one begins in its place",
            (run["deleted"]["scene"], added_parts(run["deleted"]), run["deleted"]["scene_unsaved"]) == ("", {}, "0"),
            (run["deleted"]["scene"], run["deleted"]["parts"]),
        )
        check(
            "... with nothing lost that was not saved: Undo brings it back as a world to save",
            (
                run["undone"]["scene"],
                run["undone"]["scene_unsaved"],
                run["undone"]["parts"],
            ) == ("", "1", run["open"]["parts"]),
            (run["undone"]["scene"], run["undone"]["scene_unsaved"]),
        )
        check(
            "... and the one in the Trash stays as it was saved",
            file_contents(disk.trash() / "three") == three and run["saved"]["scene"] != "three",
            (disk.in_trash(), run["saved"]["scene"]),
        )


def as_it_was_left(check, root, port):
    folder = make_folder(root, "worlds-left", {})
    look = [
        "click-on View", "click-on Desk lamp", "click-on Top (4)", WAIT_FOR_CAMERA, *SHOW_WORLD_PAGE, "click-on Speed",
        "click-on ½×",
    ]
    run = simulate(folder, port, [
        "wait 0.3", *look, "state looked",
        *save_on_page("dim"), "state saved",
        "click-on Speed", "click-on 2×", "click-on View", "click-on Daylight", "click-on Front (2)", WAIT_FOR_CAMERA,
        "state other",
        "click-on Home", *NEW_WORLD, "state new",
        *open_world("dim"), WAIT_FOR_CAMERA, "state opened",
        "click-on Settings", "click-on Studio", "click-on View", "click-on Light: Studio", "click-on Home (1)", WAIT_FOR_CAMERA, "close",
        "wait 3", "state still_there",
    ], STUDIO_STYLE)
    check(
        "the program closed without asking about the light, the time and the view",
        run.code == 0 and "still_there" not in run.states,
        (run.code, list(run.states)),
    )
    left = lambda state: [state[key] for key in ("light", "time_speed", "eye", "heading_deg", "pitch_deg")]
    check(
        "none of them is something to save",
        [run[name]["scene_unsaved"] for name in ("looked", "saved", "other")] == ["0"] * 3,
        run["other"]["scene_unsaved"],
    )
    check(
        "a new world keeps the light and the time that are set",
        left(run["new"]) == left(run["other"]) and run["new"]["light"] == "Daylight",
        left(run["new"]),
    )
    check(
        "a world that is opened has them as it was saved",
        left(run["opened"]) == left(run["saved"]) and left(run["saved"])[:2] == ["Desk lamp", "0.5"],
        (left(run["opened"]), left(run["saved"])),
    )

    text = scene_file(folder, "dim").read_text()
    older = re.sub(r' (light|time_speed)="[^"]*"', "", text)
    assert older != text
    for name, words in {"older": older, "unknown": text.replace("Desk lamp", "Candle")}.items():
        scene_file(folder, name).parent.mkdir()
        scene_file(folder, name).write_text(words)
    run = simulate(folder, port, [
        "wait 0.3", "click-on View", "click-on Daylight", *SHOW_WORLD_PAGE, "click-on Speed", "click-on 2×",
        "click-on Home", *open_world("older"), "state older",
        *open_world("unknown"), "state unknown",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "one from before these were saved opens with what is set now",
        (run["older"]["scene"], *left(run["older"])[:2]) == ("older", "Daylight", "2"),
        left(run["older"]),
    )
    check(
        "... and so does one with a light that this program has not",
        (run["unknown"]["scene"], *left(run["unknown"])[:2]) == ("unknown", "Daylight", "0.5"),
        left(run["unknown"]),
    )


def cmd_s(check, root, port):
    folder = make_folder(root, "worlds-cmd-s", {})
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, "key cmd-s", "wait 0.1", WAIT_FOR_FILES, "state home",
        *SHOW_WORLD_PAGE, FOCUS_SCENE_NAME, "wait 0.1", "type ^my bench", "key cmd-s", "wait 0.1", WAIT_FOR_FILES,
        "state typing",
        "click-on Home", *ADD_BOX, "click-on View", "wait 0.1", "key cmd-s", "wait 0.1", WAIT_FOR_FILES, "wait 0.1",
        "state view",
        "wait 3", "click-on Home", *ADD_BOX, "key tab", "wait 0.1", "key cmd-s", "wait 0.1", WAIT_FOR_FILES, "wait 0.1",
        "state hidden",
        "key tab", "wait 0.3", "state before",
        "hold cmd 1.5", "hold s 0.5", "wait 1.5", "state after",
        "hold s 0.5", "wait 0.7", "state moved",
        "click-on Keys", "wait 0.1", "state keys",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "on Home it saves under the name that stands there",
        (run["home"]["scene"], run["home"]["status"]) == ("world-01", "Saved world-01."),
        run["home"]["status"],
    )
    check(
        "while one types the name it saves under that",
        (run["typing"]["scene"], run["typing"]["status"]) == ("my bench", "Saved my bench."),
        run["typing"]["status"],
    )
    for name in ("view", "hidden"):
        check.equal(f"with other things on screen it saves too ({name})", run[name]["scene_unsaved"], "0")
        check("... and says so", "Saved my bench." in run[name]["texts"], run[name]["texts"][-300:])
    text = scene_file(folder, "my bench").read_text()
    check.equal("... with all that is there", text.count('shape="box"'), 3)
    check(
        "S with Cmd does not move the camera",
        run["before"]["eye"] == run["after"]["eye"],
        (run["before"]["eye"], run["after"]["eye"]),
    )
    check("... as S alone does", run["moved"]["eye"] != run["after"]["eye"], run["moved"]["eye"])
    check(
        "the Keys page has it",
        menu_says(run["keys"], "Cmd S") and menu_says(run["keys"], "Save the world"),
        [text.words for text in menu_texts(run["keys"])],
    )
    check_tidy(check, "Keys", run["keys"])


def many_worlds(check, root, port):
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
            "wait 0.3", *SHOW_WORLD_PAGE, "state top",
            f"wheel {over_list} -4", "wait 0.2", "state middle",
            f"wheel {over_list} -40", "wait 0.2", "state end",
            f"click-on {names[-1]}", "wait 0.1", "state picked",
            "click-on Rename", "wait 0.1", "state renaming",
            "key esc", "click-on Delete", "wait 0.1", "state asked",
            "click-on Cancel", "click-on Open", "wait 0.1", WAIT_FOR_FILES, "wait 0.1", "state opened",
            "quit",
        ], STUDIO_STYLE + ["--size", *size])
        check.ran_clean(run)
        what = f"{size[0]} x {size[1]}"
        check(
            f"{what}: the first are in sight",
            (
                worlds_in_list(run["top"])[0] == "model"
                and worlds_in_list(run["top"])[1:] == names[:len(worlds_in_list(run["top"])) - 1]
            ),
            worlds_in_list(run["top"]),
        )
        check(
            f"{what}: the wheel goes on through them",
            worlds_in_list(run["middle"])[0] == names[3],
            worlds_in_list(run["middle"]),
        )
        check(f"{what}: ... to the last", worlds_in_list(run["end"])[-1] == names[-1], worlds_in_list(run["end"]))
        check.equal(f"{what}: and what is out of sight at first can be opened", run["opened"]["scene"], names[-1])
        for name, state in run.states.items(): check_tidy(check, f"{what}, {name}", state)


def left_while_physics_is_on(check, root, port):
    folder = make_folder(root, "worlds-physics", {})
    make_worlds(check, folder, port, ["one", "two"])
    run = simulate(folder, port, [
        "wait 0.3", *open_world("two"), *SHOW_WORLD_PAGE, "state start",
        "click-on Play physics", "wait 0.2", "click-on two", "click-on Copy", "wait 0.1", WAIT_FOR_FILES,
        "state copied",
        "click-on one", "click-on Open", "wait 0.1", WAIT_FOR_FILES, "state opened",
        "click-on Play physics", "wait 0.2", "state on_again",
        "click-on New", "wait 0.1", WAIT_FOR_FILES, "state new",
        "click-on two", "click-on Open", "wait 0.1", WAIT_FOR_FILES, "click-on Play physics", "wait 0.2",
        "click-on two", "click-on Delete", "wait 0.1", "state asked",
        "click-on Delete", "wait 0.2", "state deleted",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal(
        "a copy can be made while it goes on",
        (run["copied"]["picked_world"], run["copied"]["physics"]),
        ("two copy", "playing"),
    )
    check(
        "Open resets it and opens the other",
        (run["opened"]["scene"], run["opened"]["physics"], run["on_again"]["physics"]) == ("one", "off", "playing"),
        (run["opened"]["scene"], run["opened"]["physics"]),
    )
    check(
        "... with nothing asked, as nothing was to be saved",
        "Do not save" not in controls(run["opened"]),
        controls(run["opened"]),
    )
    check(
        "New does so too",
        (run["new"]["scene"], run["new"]["physics"], added_parts(run["new"])) == ("", "off", {}),
        (run["new"]["scene"], run["new"]["physics"]),
    )
    check(
        "... and Delete, once it has asked",
        (
            run["asked"]["scene"] == "two"
            and (run["deleted"]["scene"], run["deleted"]["physics"]) == ("", "off")
            and "two" not in worlds_on_disk(folder)
        ),
        (run["asked"]["status"], run["deleted"]["scene"], worlds_on_disk(folder)),
    )

    ask = lambda mode: [
        "click-on World", "wait 0.1", f"state {mode}_before",
        "click-on two copy", "click-on Open", "wait 0.3", f"state {mode}_asked",
        "click-on Cancel", "wait 0.3", f"state {mode}_stayed",
        "click-on Home",
    ]
    run = simulate(folder, port, [
        "wait 0.3", *open_world("one"), *ADD_BOX, *type_in("Part up", "60"), "click-on Play physics", "wait 0.5",
        *ask("playing"), "click-on Pause physics", "wait 0.1", *ask("paused"), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for mode in ("playing", "paused"):
        before, asked, stayed = (run[f"{mode}_{when}"] for when in ("before", "asked", "stayed"))
        check(f"{mode}: with something unsaved it asks first", "Do not save" in controls(asked), controls(asked))
        check(
            f"{mode}: ... and Cancel leaves the world as it was",
            (stayed["scene"], stayed["scene_unsaved"], stayed["parts"]) == ("one", "1", before["parts"]),
            (stayed["scene"], stayed["scene_unsaved"]),
        )
        went_on = number(stayed, "physics_seconds") - number(before, "physics_seconds")
        check(
            f"{mode}: ... and physics too",
            stayed["physics"] == asked["physics"] == mode and (went_on > 0 if mode == "playing" else went_on == 0),
            (stayed["physics"], went_on),
        )


def unsaved_recordings(folder: pathlib.Path) -> list[str]:
    return sorted(path.name for path in (folder / "streamer" / "recordings").iterdir())


def recordings_of_world(folder: pathlib.Path, world: str) -> list[str]:
    place = folder / "scenes" / world / "recordings"
    return sorted(path.name for path in place.iterdir()) if place.exists() else []


def recordings_in_list(state: dict) -> list[str]:
    return [entry.split(":")[0] for entry in state["recordings"].split("|") if entry]


def each_has_its_recordings(check, root, port):
    folder = make_folder(root, "worlds-recordings", {
        "wave": wave_samples(4),
        "lift": wave_samples(4),
        "demo": wave_samples(4),
    })
    demo = (folder / "streamer" / "recordings" / "demo.txt").read_bytes()
    run = simulate(folder, port, [
        "wait 0.3", *SHOW_HOME_PAGE, "state loose",
        "click-on demo", "wait 0.1", "state demo",
        "key delete", "click-on Rename", "click-on Delete recording", "wait 0.1", "state demo_kept",
        *save_as("one"), *SHOW_HOME_PAGE, "state one",
        "click-on wave", "wait 0.1", "state wave",
        *NEW_WORLD, *SHOW_HOME_PAGE, "state new",
        *RECORD_AND_RESET, "state recorded_loose",
        *save_as("two"), *SHOW_HOME_PAGE, "state two",
        *RECORD_AND_RESET, "state recorded_two",
        *open_world("one"), *SHOW_HOME_PAGE, "state one_again",
        *RECORD_AND_RESET, "state recorded_one",
        "click-on wave", "click-on Rename", "wait 0.1", "type ^demo", "key enter", "wait 0.1", "state taken",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "a world that is not saved has those of streamer/recordings, and Home says whose they are",
        (
            recordings_in_list(run["loose"]) == ["lift", "wave", "demo"]
            and "Recordings of this world" in controls(run["loose"])
        ),
        recordings_in_list(run["loose"]),
    )
    check(
        "the one that comes with the program is the last, and marked",
        any(text.words.startswith("comes with the program") for text in menu_texts(run["loose"])),
        [text.words for text in menu_texts(run["loose"])],
    )
    check(
        "... and can't be renamed or deleted, which is said",
        (
            run["demo_kept"]["page"] == "Main"
            and "Save name" not in controls(run["demo_kept"])
            and run["demo_kept"]["status"].startswith("This one comes with the program.")
            and recordings_in_list(run["demo_kept"])[-1] == "demo"
        ),
        (run["demo_kept"]["page"], run["demo_kept"]["status"]),
    )
    check(
        "when it is saved they go with it",
        recordings_in_list(run["one"]) == ["lift", "wave", "demo"] and run["one"]["scene"] == "one",
        (recordings_in_list(run["one"]), run["one"]["scene"]),
    )
    check(
        "... and one can be picked as before",
        run["wave"]["chosen"] == "wave" and set(RECORDING_LABELS.split("|")) <= set(controls(run["wave"])),
        controls(run["wave"]),
    )
    check.equal("a new world has none but the one of the program", recordings_in_list(run["new"]), ["demo"])
    check.equal("what is recorded there is its own", recordings_in_list(run["recorded_loose"]), ["take-01", "demo"])
    check.equal(
        "... also under that name in a second world",
        (recordings_in_list(run["two"]), recordings_in_list(run["recorded_two"])),
        (["take-01", "demo"], ["take-02", "take-01", "demo"]),
    )
    check(
        "the first has its own as before",
        (
            recordings_in_list(run["one_again"]) == ["lift", "wave", "demo"]
            and recordings_in_list(run["recorded_one"])[0] == "take-01"
        ),
        (recordings_in_list(run["one_again"]), recordings_in_list(run["recorded_one"])),
    )
    check.equal(
        "no other one can be called like that of the program",
        run["taken"]["status"],
        "There is already a recording called demo. Pick another name.",
    )
    check.equal(
        "on the disk each is in the folder of its world",
        (unsaved_recordings(folder), recordings_of_world(folder, "one"), recordings_of_world(folder, "two")),
        (["demo.txt"], ["lift.txt", "take-01.txt", "wave.txt"], ["take-01.txt", "take-02.txt"]),
    )
    check(
        "... and the one of the program is untouched",
        (folder / "streamer" / "recordings" / "demo.txt").read_bytes() == demo,
        "",
    )
    for name, state in run.states.items(): check_tidy(check, name, state)


def recordings_of_one_not_saved(check, root, port):
    folder = make_folder(root, "worlds-loose", {"wave": wave_samples(4), "lift": wave_samples(4)})
    make_worlds(check, make_folder(root, "worlds-loose-model", {}), port, ["other"])
    (folder / "scenes").mkdir()
    (root / "worlds-loose-model" / "scenes" / "other").rename(folder / "scenes" / "other")
    before = file_contents(folder / "streamer" / "recordings")
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, *NEW_WORLD, "state asked",
        "click-on Do not save", *SHOW_HOME_PAGE, "state next",
        *open_world("other"), *SHOW_HOME_PAGE, "state other",
        *ADD_BOX, *NEW_WORLD, "state asked_other",
        "click-on Do not save", *SHOW_HOME_PAGE, "state again",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal(
        "the question says how many there are, and that they are kept",
        run["asked"]["status"],
        "The world is not saved. Save it before you start a new one? It has 2 recordings, kept either way.",
    )
    check(
        "they are those of the next world that is not saved",
        recordings_in_list(run["next"]) == recordings_in_list(run["again"]) == ["lift", "wave"],
        (recordings_in_list(run["next"]), recordings_in_list(run["again"])),
    )
    check(
        "... and not of one that is",
        recordings_in_list(run["other"]) == [] and run["other"]["scene"] == "other",
        recordings_in_list(run["other"]),
    )
    check.equal(
        "without any the question says nothing of them",
        run["asked_other"]["status"],
        "The world is not saved. Save it before you start a new one?",
    )
    check("not one byte of them is another", file_contents(folder / "streamer" / "recordings") == before, "")
    for name, state in run.states.items(): check_tidy(check, name, state)


def recordings_go_along(check, root, port):
    (root / "worlds-along").mkdir()
    with TemporaryDisk(root / "worlds-along") as disk:
        folder = make_folder(disk.place, "project", {"wave": wave_samples(4), "lift": wave_samples(4)})
        make_worlds(check, folder, port, ["bench"])
        bench = file_contents(folder / "scenes" / "bench")
        check(
            "the world has them in its folder",
            set(bench) == {"scene.xml", "recordings/wave.txt", "recordings/lift.txt"},
            list(bench),
        )
        run = simulate(folder, port, [
            "wait 0.3", *SHOW_WORLD_PAGE, "click-on bench", "click-on Copy", "wait 0.1", WAIT_FOR_FILES,
            "click-on Open", "wait 0.1", WAIT_FOR_FILES, *SHOW_HOME_PAGE, "state copied",
            "click-on wave", "click-on Rename", "type ^mine", "key enter", "wait 0.1", *SHOW_WORLD_PAGE,
            "click-on bench copy", "click-on Rename", "wait 0.1", "type ^tower", "key enter", "wait 0.1",
            *SHOW_HOME_PAGE, "state renamed",
            *SHOW_WORLD_PAGE, *save_on_page("third"), *SHOW_HOME_PAGE, "state third",
            *SHOW_WORLD_PAGE, "click-on tower", "click-on Delete", "wait 0.1", "state asked",
            "click-on Delete", "wait 0.1", "state deleted",
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        check(
            "Copy takes them along",
            recordings_in_list(run["copied"]) == ["lift", "wave"] and run["copied"]["scene"] == "bench copy",
            (run["copied"]["scene"], recordings_in_list(run["copied"])),
        )
        check(
            "Rename keeps them",
            (run["renamed"]["scene"], sorted(recordings_in_list(run["renamed"]))) == ("tower", ["lift", "mine"]),
            (run["renamed"]["scene"], recordings_in_list(run["renamed"])),
        )
        check(
            "saved under another name it has them too",
            (
                (run["third"]["scene"], sorted(recordings_in_list(run["third"]))) == ("third", ["lift", "mine"])
                and recordings_of_world(folder, "third") == ["lift.txt", "mine.txt"]
            ),
            (run["third"]["scene"], recordings_of_world(folder, "third")),
        )
        check.equal(
            "Delete says how many go with it",
            run["asked"]["status"],
            "Delete the world tower? It goes into the Trash with its 2 recordings, so you can get it back.",
        )
        in_trash = file_contents(disk.trash() / "tower")
        check(
            "... and there they are",
            (
                (in_trash["recordings/mine.txt"], in_trash["recordings/lift.txt"]) == (
                    bench["recordings/wave.txt"],
                    bench["recordings/lift.txt"],
                )
                and disk.in_trash() == ["tower"]
            ),
            list(in_trash),
        )
        check("the first world is as it was all along", file_contents(folder / "scenes" / "bench") == bench, "")
        for name, state in run.states.items(): check_tidy(check, name, state)


def those_of_no_world(check, root, port):
    folder = make_folder(root, "worlds-add", {
        "wave": wave_samples(6),
        "lift": wave_samples(4),
        "demo": wave_samples(4),
    })
    make_worlds(check, make_folder(root, "worlds-add-model", {}), port, ["bench"])
    (folder / "scenes").mkdir()
    (root / "worlds-add-model" / "scenes" / "bench").rename(folder / "scenes" / "bench")
    own = folder / "scenes" / "bench" / "recordings"
    own.mkdir()
    write_recording(own / "wave.txt", wave_samples(5))
    before, own_wave = file_contents(folder / "streamer" / "recordings"), (own / "wave.txt").read_bytes()
    line, button = "2 recordings belong to no world yet", "Add them to this world"

    own.chmod(0o500)
    run = simulate(folder, port, [
        "wait 0.3", *SHOW_HOME_PAGE, "state no_world",
        *open_world("bench"), *SHOW_HOME_PAGE, "state offered",
        f"click-on {button}", "wait 0.1", "state failed",
        "quit",
    ], STUDIO_STYLE)
    own.chmod(0o700)
    check.ran_clean(run)
    check(
        "a world that is not saved has them already, so nothing is offered",
        not menu_says(run["no_world"], line) and button not in controls(run["no_world"]),
        controls(run["no_world"]),
    )
    check(
        "in a saved world the page says how many there are, with a button",
        (
            menu_says(run["offered"], line)
            and button in controls(run["offered"])
            and recordings_in_list(run["offered"]) == ["wave", "demo"]
        ),
        controls(run["offered"]),
    )
    check(
        "when they cannot be added it says so",
        run["failed"]["status"].startswith("Could not add all of them: ") and run["failed"]["status_is_warning"] == "1",
        run["failed"]["status"],
    )
    check(
        "... they are still offered, and none is lost",
        menu_says(run["failed"], line) and file_contents(folder / "streamer" / "recordings") == before,
        unsaved_recordings(folder),
    )

    run = simulate(folder, port, [
        "wait 0.3", *open_world("bench"), *play_on_real_arm(), "wait-for source ArmPlayback 10", "click-on Workspace",
        f"click-on {button}", "wait 0.1", "state playing",
        "wait-for source None 30", *PICK_ARM, *UNTICK_REAL_ARM, "click-on Record by hand", "wait 0.2",
        "click-on Workspace", f"click-on {button}", "wait 0.1", "state counting",
        "wait-for rec_live 1 10", "wait 0.3", "key space", "wait-for source None 20", "wait 0.1", f"click-on {button}",
        "wait 0.1", "state added",
        "click-on wave 2", "wait 0.1", "state picked",
        *NEW_WORLD, "click-on Do not save", *SHOW_HOME_PAGE, "state new",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "while one is played on the arm the button does nothing",
        (
            run["playing"]["source"] == "ArmPlayback"
            and menu_says(run["playing"], line)
            and recordings_in_list(run["playing"]) == ["wave", "demo"]
        ),
        (run["playing"]["source"], recordings_in_list(run["playing"])),
    )
    check(
        "... nor while one is about to be made",
        (
            number(run["counting"], "countdown_left") > 0
            and menu_says(run["counting"], line)
            and recordings_in_list(run["counting"]) == ["wave", "demo"]
        ),
        (run["counting"]["countdown_left"], recordings_in_list(run["counting"])),
    )
    check(
        "they are added, and it says so",
        (
            run["added"]["status"] == "Added 2 recordings to bench."
            and sorted(recordings_in_list(run["added"])) == ["demo", "lift", "take-01", "wave", "wave 2"]
        ),
        (run["added"]["status"], recordings_in_list(run["added"])),
    )
    check(
        "... the line and the button are gone",
        not menu_says(run["added"], "belong to no world") and button not in controls(run["added"]),
        controls(run["added"]),
    )
    check.equal("... and one can be picked", run["picked"]["chosen"], "wave 2")
    check(
        "a name that was taken stays with the one that had it",
        (
            (own / "wave.txt").read_bytes() == own_wave
            and (own / "wave 2.txt").read_bytes() == before["wave.txt"]
            and (own / "lift.txt").read_bytes() == before["lift.txt"]
        ),
        recordings_of_world(folder, "bench"),
    )
    check(
        "only the one of the program is left where they were",
        unsaved_recordings(folder) == ["demo.txt"] and recordings_in_list(run["new"]) == ["demo"],
        (unsaved_recordings(folder), recordings_in_list(run["new"])),
    )
    for name, state in run.states.items(): check_tidy(check, name, state)

    write_recording(folder / "streamer" / "recordings" / "single.txt", wave_samples(4))
    run = simulate(folder, port, [
        "wait 0.3", *open_world("bench"), *SHOW_HOME_PAGE, "wheel 476 400 -400", "wait 0.1", "state one",
        "click-on Add it to this world", "wait 0.1", "state one_added",
        "quit",
    ], STUDIO_STYLE + ["--size", "900", "600"])
    check.ran_clean(run)
    check(
        "one is spoken of as one",
        (
            menu_says(run["one"], "1 recording belongs to no world yet")
            and run["one_added"]["status"] == "Added 1 recording to bench."
            and "single.txt" in recordings_of_world(folder, "bench")
        ),
        run["one_added"]["status"],
    )
    for name, state in run.states.items(): check_tidy(check, name, state)


def sweep_samples(lift: float, elbow: float, seconds: float = 8.0) -> list:
    samples = []
    for k in range(int(seconds * 120)):
        t = k / 120
        s = (1 - math.cos(math.pi * min(t, seconds - t, 3) / 3)) / 2
        samples.append(
            (
                1000 + t,
                test_play_on_arm.angles(
                    [start + change * s for start, change in zip(test_play_on_arm.REST, (0, lift, elbow, 0, 0, 0))]
                ),
            )
        )
    return samples


def without_the_arm(check, root, port):
    (root / "worlds-no-arm").mkdir()
    with TemporaryDisk(root / "worlds-no-arm") as disk:
        folder = make_folder(disk.place, "worlds", {"wave": wave_samples(6), "lift": wave_samples(4)})
        run = simulate(folder, port, [
            "wait 0.3", *ON_SCREEN_ONLY, *DELETE_ARM, *save_as("bare"), *NEW_WORLD, *SHOW_HOME_PAGE, "state new",
            *open_world("bare"), *SHOW_HOME_PAGE, "state list",
            "click-on wave", "wait 0.1", "state wave",
            "untick Physics", "click-on Play physics", "wait 0.3", "state not_played",
            "tick Physics", "click-on Rename", "wait 0.1", "type ^far wave", "key enter", "wait 0.3", "click-on lift",
            "click-on Delete recording", "wait 0.1", "state asked",
            "click-on Delete", "wait 0.3", "state deleted",
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        check(
            "its recordings went with it",
            (
                run["new"]["recordings"] == ""
                and run["list"]["scene"] == "bare"
                and arms_that_follow(run["list"]) == []
                and {"wave", "lift"} <= set(controls(run["list"]))
            ),
            (run["new"]["recordings"], controls(run["list"])),
        )
        check(
            "one can be looked at",
            "Replay" in controls(run["wave"]) and run["wave"]["chosen"] == "wave",
            (controls(run["wave"]), run["wave"]["chosen"]),
        )
        check(
            "... but not played by an arm",
            (
                run["not_played"]["source"],
                run["not_played"]["countdown_left"],
                run["not_played"]["jobs_on"],
            ) == ("None", "0", "0"),
            (run["not_played"]["source"], run["not_played"]["jobs_on"]),
        )
        check(
            "one is renamed and one deleted, in its folder",
            recordings_of_world(folder, "bare") == ["far wave.txt"] and disk.in_trash() == ["lift.txt"],
            (recordings_of_world(folder, "bare"), disk.in_trash()),
        )
        for name, state in run.states.items(): check_tidy(check, name, state)

        run = simulate(folder, port, [
            "wait 0.3", *RECORD_AND_RESET, *open_world("bare"), *SHOW_HOME_PAGE, "state offered",
            "click-on Add it to this world", "wait 0.1", "state added",
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        check(
            "one that belongs to no world can be added to it",
            (
                menu_says(run["offered"], "1 recording belongs to no world yet")
                and len(recordings_of_world(folder, "bare")) == 2
                and list((folder / "streamer" / "recordings").iterdir()) == []
            ),
            (recordings_of_world(folder, "bare"), run["added"]["status"]),
        )
        for name, state in run.states.items(): check_tidy(check, name, state)

        try_it = [
            "click-on World", "wait 0.1", "click-on bare", "click-on Open", "wait 0.1", WAIT_FOR_FILES, "wait 0.1",
        ]
        run = simulate(folder, port, [
            "wait 0.3", *ON_SCREEN_ONLY, *save_as("bench"), *OPEN_REAL_ARM_SECTION, "click-on Follow live arm",
            WAIT_FOR_ARM_SCRIPT, *try_it, "state live",
            "click-on Stop following", "wait-for source None 10", *PICK_ARM,
            *SWITCH_MOTORS_ON[len(OPEN_REAL_ARM_SECTION):], "wait 1", *try_it,
            "state sliders",
            "click-on Stop: back to rest", "wait-for source None 20", *try_it[1:], "state free",
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        for name, source, press in (("live", "Live", "Stop following"), ("sliders", "Edit", "Stop: back to rest")):
            state = run[name]
            check(
                f"{name}: a world without the arm is not opened while the arm is in use",
                (state["scene"], arms_that_follow(state), state["source"]) == ("bench", ["SO-101"], source),
                (state["scene"], state["parts"], state["source"]),
            )
            said = (
                f'SO-101 is in use, so it has to stay. Press "{press}" first.'
                if name == "live"
                else "The real arm follows the sliders."
            )
            check(
                f"{name}: ... and what to press is there",
                state["status"] == said and press in controls(state),
                (state["status"], controls(state)),
            )
        check(
            "once it is free the world is opened",
            run["free"]["scene"] == "bare" and arms_that_follow(run["free"]) == [],
            (run["free"]["scene"], run["free"]["status"]),
        )
        for name, state in run.states.items(): check_tidy(check, name, state)

        before = file_contents(folder / "scenes" / "bare")
        run = simulate(folder, port, [
            "wait 0.3", *open_world("bare"), *SHOW_WORLD_PAGE, "click-on bare", "click-on Copy", "wait 0.1",
            WAIT_FOR_FILES, "state copied",
            "click-on bare", "click-on Rename", "wait 0.1", "type ^floor", "key enter", "wait 0.2", "state renamed",
            "click-on bare copy", "click-on Open", "wait 0.1", WAIT_FOR_FILES, *SHOW_HOME_PAGE, "state copy_opened",
            *SHOW_WORLD_PAGE, "click-on bare copy", "click-on Delete", "wait 0.1", "state asked",
            "click-on Delete", "wait 0.2", "state deleted",
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        check(
            "a copy has all that it has",
            (
                worlds_in_list(run["copied"])[0] == "bare copy"
                and file_contents(folder / "scenes" / "floor") == before
                and "bare copy" in disk.in_trash()
                and file_contents(disk.trash() / "bare copy") == before
            ),
            (worlds_in_list(run["copied"]), worlds_on_disk(folder), disk.in_trash()),
        )
        check(
            "it is renamed while it is open",
            run["renamed"]["scene"] == "floor" and worlds_on_disk(folder) == ["bench", "floor"],
            (run["renamed"]["scene"], worlds_on_disk(folder)),
        )
        check(
            "the copy opens without the arm, with its recordings",
            (
                run["copy_opened"]["scene"] == "bare copy"
                and arms_that_follow(run["copy_opened"]) == []
                and "far wave" in controls(run["copy_opened"])
            ),
            (run["copy_opened"]["scene"], controls(run["copy_opened"])),
        )
        check(
            "when the one that is open is deleted, a new one with the arm begins",
            (run["deleted"]["scene"], arms_that_follow(run["deleted"])) == ("", ["SO-101"]),
            (run["deleted"]["scene"], run["deleted"]["parts"]),
        )
        for name, state in run.states.items(): check_tidy(check, name, state)


def the_one_that_is_checked_is_played(check, root, port):
    lifts = {"low": 1500, "high": 900, "loose": 300}
    for world, other in (("low", "high"), ("high", "low")):
        folder = make_folder(root, f"worlds-arm-{world}", {})
        (folder / "streamer" / "play_on_arm.py").write_text(
            f"#!{sys.executable}\n"
            + PRETEND_SERVOS.format(streamer=str(STREAMER))
        )
        make_worlds(check, folder, port, ["low", "high"])
        for name, lift in lifts.items():
            place = folder / "streamer" / "recordings" if name == "loose" else folder / "scenes" / name / "recordings"
            place.mkdir(exist_ok=True)
            write_recording(place / "wave.txt", sweep_samples(lift, -900))
        give = lambda name: [
            *TICK_REAL_ARM, *play_recording("wave"), "click-on Play physics", "wait 0.1",
            f"state asked_{name}",
        ]
        run = simulate(folder, port, [
            "wait 0.3", *open_world(other), *OPEN_REAL_ARM_SECTION, *give(other), "click-on Cancel",
            *open_world(world)[:-2], "click-on Do not save", "wait 0.1", WAIT_FOR_FILES, *PICK_ARM, *give(world),
            "click-on Switch the motors on and play", WAIT_FOR_ARM_SCRIPT, "wait 3", "click-on World",
            f"click-on {other}", "click-on Open", "click-on New", "wait 0.1", "state plays",
            WAIT_UNTIL_ARM_SCRIPT_ENDS, "wait 0.1", "state end",
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        into_table = lambda name: run[f"asked_{name}"]["status"].startswith("In this recording the arm goes")
        check(
            f"{world}: only of the one that goes into the table the question says so",
            (
                into_table("low")
                and not into_table("high")
                and run["asked_high"]["status"].startswith("This switches the real arm's motors on")
            ),
            (run["asked_low"]["status"], run["asked_high"]["status"]),
        )
        sent = [
            int(ticks)
            for ticks in re.findall(
                r"^Goal_Position .*'shoulder_lift', (\d+)",
                (folder / "streamer" / "sent.log").read_text(),
                re.M,
            )
        ]
        furthest = max(sent) - test_play_on_arm.REST[LIFT]
        check(f"{world}: the motors were sent the one of this world", abs(furthest - lifts[world]) < 20, furthest)
        check.equal(
            f"{world}: no other world was opened meanwhile",
            (run["plays"]["scene"], run["plays"]["source"]),
            (world, "ArmPlayback"),
        )
        check(
            f"{world}: it says what it played",
            run["end"]["status"].startswith("Played wave. The arm is back at rest"),
            run["end"]["status"],
        )


def not_left_while_recording(check, root, port):
    folder = make_folder(root, "worlds-held", {"wave": wave_samples(20)})
    make_worlds(check, folder, port, ["one", "two"])
    try_all = [
        "click-on World", "wait 0.1", "click-on two", "click-on Open", "click-on New", "click-on one", "click-on Copy",
        "click-on Rename", "click-on Delete", "wait 0.1",
    ]
    run = simulate(folder, port, [
        "wait 0.3", *open_world("one"), *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, *play_recording("wave"),
        *ADD_BOX, "click-on Play physics", "click-on Switch the motors on and play",
        "wait-for status Playing 20.0 s of recording. 20", "click-on Home", *try_all, "state playing",
        *save_on_page("three"), "state another_name",
        *save_on_page("one"), "state saved",
        "click-on Home", "click-on Undo", "click-on Undo", "click-on Undo", "wait 0.1", "state undone",
        "click-on Stop: back to rest", "wait-for source None 30", *PICK_ARM, *UNTICK_REAL_ARM,
        "click-on Record by hand", "click-on World", "click-on two", "click-on Open", "click-on New", "state counting",
        "click-on Cancel", "wait-for source None 20", *PICK_ARM,
        "click-on Record by hand", "click-on World", "click-on one", "click-on Copy", "click-on Rename", "click-on Delete",
        "state counting_again", "wait-for rec_live 1 10", "click-on Home", *try_all, "state by_hand",
        "key space", "wait-for source None 20", "wait 0.3", "click-on Home", "click-on Record the world", "wait 0.3",
        *try_all, "state recording",
        "key space", "wait 0.6", "click-on Reset", *PICK_ARM, *play_recording("wave"), "untick Physics",
        "click-on Play physics", "wait 0.3", "click-on World", "state on_screen",
        "click-on two", "click-on Open", "wait 0.1", "state asked",
        "click-on Do not save", "wait 0.1", WAIT_FOR_FILES, "state left",
        "quit",
    ], STUDIO_STYLE, timeout=150)
    check.ran_clean(run)
    moments = ["playing", "counting", "counting_again", "by_hand", "recording"]
    check(
        "the scenario looked while each was going on",
        [
            run["playing"]["source"],
            number(run["counting"], "countdown_left") > 0,
            number(run["counting_again"], "countdown_left") > 0,
            run["by_hand"]["source"],
            run["recording"]["world_is_recorded"],
        ] == ["ArmPlayback", True, True, "Record", "take-02"],
        [(run[name]["source"], run[name]["countdown_left"]) for name in moments],
    )
    for name in moments:
        check(
            f"{name}: the world stays open",
            (
                run[name]["scene"] == "one"
                and "?" not in run[name]["status"]
                and not {"Do not save", "Save name"} & {*controls(run[name])}
            ),
            (run[name]["scene"], run[name]["status"], run[name]["controls"]),
        )
    check.equal(
        "it is not saved as another world",
        (run["another_name"]["scene"], run["another_name"]["status"]),
        ("one", "Stop the recording first. It belongs to this world."),
    )
    check(
        "... but as itself",
        (run["saved"]["scene_unsaved"], run["saved"]["status"]) == ("0", "Saved one."),
        run["saved"]["status"],
    )
    check(
        "Undo takes back what was done in it, and not that it was opened",
        (
            run["undone"]["scene"] == "one"
            and number(run["undone"], "undo_steps") == 1
            and run["undone"]["source"] == "ArmPlayback"
        ),
        (run["undone"]["scene"], run["undone"]["undo_steps"], run["undone"]["status"]),
    )
    check(
        "nothing on the disk has moved",
        (
            worlds_on_disk(folder) == ["one", "two"]
            and recordings_of_world(folder, "one") == ["take-01.txt", "take-02.txt", "wave.txt"]
            and recordings_of_world(folder, "two") == ["wave.txt"]
        ),
        (worlds_on_disk(folder), recordings_of_world(folder, "one"), recordings_of_world(folder, "two")),
    )
    check(
        "while only an arm on screen plays, Open asks at once whether to save",
        run["on_screen"]["jobs_going"] == "1" and "Do not save" in controls(run["asked"]),
        (run["on_screen"]["jobs"], run["asked"]["status"]),
    )
    check(
        "... and then opens the other",
        run["left"]["scene"] == "two" and run["left"]["jobs_on"] == "0",
        (run["left"]["scene"], run["left"]["jobs_on"]),
    )
    for name, state in run.states.items(): check_tidy(check, name, state)


SCENARIOS = [
    page,
    copy_and_rename,
    save_under_another_name,
    delete,
    as_it_was_left,
    cmd_s,
    many_worlds,
    left_while_physics_is_on,
    each_has_its_recordings,
    recordings_of_one_not_saved,
    recordings_go_along,
    those_of_no_world,
    without_the_arm,
    the_one_that_is_checked_is_played,
    not_left_while_recording,
]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "worlds"))
