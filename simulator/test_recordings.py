#!/usr/bin/env python3

import pathlib
import re
import sys

from menu_state import controls, menu_texts
from menu_steps import (
    FOCUS_PART_NAME, OPEN_REAL_ARM_SECTION, PICK_ARM, REAL_ARM_LABELS, RECORDING_LABELS, TICK_REAL_ARM, WAIT_FOR_ARM_SCRIPT,
    WAIT_UNTIL_ARM_ARRIVES, WAIT_UNTIL_ARM_SCRIPT_ENDS, WAIT_UNTIL_RECORDING_ENDS, play_recording,
)
from scene_files import TABLE_TOP_METRES, moved_parts, open_and_wait, part_xml, places, write_scene
from simulator_run import (
    STREAMER, STUDIO_STYLE, chosen_scenarios, make_folder, move_recordings_to_world, run_in_turns, simulate,
)
from test_arms import (
    ARM_PLACES, LARGE_TABLE_XML, ONE, REST_DEGREES, THREE, TWO, arms_xml, jobs_by_arm, largest_joint_difference,
    poses_in_degrees, recording,
)
from test_grab import WAIT_UNTIL_HELD, begin_world, block_xml
from test_play_arm import ON_SCREEN_ONLY, PRETEND_SERVOS

import play_on_arm

GO_HOME = ["click-on View", "click-on Home"]
SHOW_RECORDINGS_LIST = [*GO_HOME, "click-on Workspace", "wait 0.1"]
RECORD_WORLD = ["click-on Record the world"]
record_with_slider = lambda pan: [
    *PICK_ARM, "wait 0.1", *RECORD_WORLD, "wait 0.2", f"slide Shoulder pan {pan}", *WAIT_UNTIL_ARM_ARRIVES,
]
STOP_AND_SAVE = ["click-on Stop and save the world", "wait 0.4"]


def recording_page(name: str) -> list: return [*SHOW_RECORDINGS_LIST, f"click-on {name}", "wait 0.1"]


def show_recording(name: str, how: str, button: str) -> list:
    return [*recording_page(name), f"click-on {button}", f"wait-for recorded_world {how} 10"]


def recorded_seconds(state: dict) -> float: return float(state["physics_seconds"])


def recording_file(folder: pathlib.Path, name: str, world="world") -> pathlib.Path:
    return folder / "scenes" / world / "recordings" / f"{name}.txt"


def world_lines(text: str) -> list: return [line for line in text.splitlines() if line.startswith("#w ")]


def sample_lines(text: str) -> list: return [line for line in text.splitlines() if line and not line.startswith("#")]


def swept_things_xml() -> list:
    y = ARM_PLACES[TWO][1]
    return [
        *(part_xml(f"box-{n}", "box", (0.03,) * 3, (0.2, y - 0.06 + 0.04 * n, TABLE_TOP_METRES)) for n in range(4)),
        *(
            part_xml(f"ball-{n}", "ball", (0.03,) * 3, (0.22, -0.02 + 0.012 * n, TABLE_TOP_METRES + 0.03 + 0.032 * n))
            for n in range(5)
        ),
    ]


SWEEP_MOTION = [(1.2, [-35, 5, 25, 50, 0, 0.3]), (1.2, [35, 5, 25, 50, 0, 0.3])]


def busy_world(root, name: str) -> tuple:
    folder = make_folder(root, name, {"sweep": recording(SWEEP_MOTION)})
    write_scene(
        folder,
        "world",
        swept_things_xml(),
        usual=(*arms_xml({ONE: ("sliders",), TWO: ("recording", "sweep"), THREE: ("",)}), LARGE_TABLE_XML),
    )
    move_recordings_to_world(folder, "world")
    return folder, [*open_and_wait("world"), *ON_SCREEN_ONLY]


def metres_apart(a: dict, b: dict) -> float:
    return max(place.distance_to(places(b)[name]) for name, place in places(a).items())


def arms_apart(a: dict, b: dict) -> float:
    return max(largest_joint_difference(pose, poses_in_degrees(b)[name]) for name, pose in poses_in_degrees(a).items())


def check_played_on_screen(check, run) -> None:
    check(
        "the real arm is out of it",
        all(run[state][key] == "0" for state in run.states for key in ("with_real_arm", "edit_real_arm", "motors_on")),
        "",
    )


def replay_and_run_again(check, root, port):
    folder, opened = busy_world(root, "again")
    run = simulate(folder, port, [
        *opened, "state start",
        *RECORD_WORLD, "wait 0.3", "click-on Record the world", "wait 0.1", "state recording",
        "click-on SO-101", "wait 0.1", "slide Shoulder pan 0.7", "wait 1.2", "state middle",
        *WAIT_UNTIL_ARM_ARRIVES, "wait 2", *STOP_AND_SAVE, "state end",
        "state stopped",
        "click-on Reset", "wait 0.2", "state reset",
        "click-on box-1", "wait 0.1", "key delete", "wait 0.2", "state changed",
        *show_recording("take-01", "replay", "Replay"), "wait 0.5", "state replay",
        "click-on Pause physics", "wait 0.1", "state paused",
        "wait 0.3", "state paused_later",
        "click-on Play physics", "wait-for physics playing 5", "wait-for physics paused 20", "wait 0.1",
        "state replay_end",
        "shot replay_end", "click-on Reset", "wait 0.2", "state closed",
        *SHOW_RECORDINGS_LIST,
        *(
            step
            for n in range(2)
            for step in (
                "click-on Run again",
                "wait-for recorded_world run_again 10",
                "wait 0.4",
                f"state again_{n}",
                "wait-for physics paused 30",
                "wait 0.1",
                f"state again_{n}_end",
                "click-on Reset",
                "wait 0.2",
                *SHOW_RECORDINGS_LIST,
            )
        ),
        "state closed_again",
        "key cmd-z", "wait 0.2", "state undone",
        "quit",
    ], STUDIO_STYLE, timeout=240)
    check.ran_clean(run)
    check(
        "Record the world begins physics, and the arms' jobs with it",
        run["recording"]["physics"] == "playing" and run["recording"]["world_is_recorded"] == "take-01",
        (run["recording"]["physics"], run["recording"]["world_is_recorded"]),
    )
    check(
        "... with the button to stop where Play was, and Record does nothing meanwhile",
        (
            "Stop and save the world" in controls(run["recording"])
            and "Play physics" not in controls(run["recording"])
            and "Pause physics" not in controls(run["recording"])
        ),
        controls(run["recording"]),
    )
    check(
        "things were pushed about",
        metres_apart(run["start"], run["end"]) > 0.03,
        metres_apart(run["start"], run["end"]),
    )
    check(
        "it says that it was saved",
        run["stopped"]["status"].startswith("Saved take-01, 0:0"),
        run["stopped"]["status"],
    )
    text = recording_file(folder, "take-01").read_text()
    check(
        "the arm that only its sliders led has its samples in it, beside the world",
        sample_lines(text) and world_lines(text),
        sample_lines(text)[:1],
    )
    check.equal("stopping it stops the world where the recording ends", run["stopped"]["physics"], "paused")
    check(
        "Reset puts all back to the last digit",
        not moved_parts(run["start"], run["reset"]),
        moved_parts(run["start"], run["reset"]),
    )
    check("a box was deleted since", "box-1" not in places(run["changed"]), "")
    check(
        "the replay has the world that was recorded, with that box",
        set(places(run["replay"])) == set(places(run["start"])) and run["replay"]["recorded_world"] == "replay",
        run["replay"]["places"],
    )
    check(
        "... and says so",
        "take-01 as it was recorded" in run["replay"]["controls"] + run["replay"]["status"] + " ".join(
            text.words
            for text in menu_texts(run["replay"])
        ),
        run["replay"]["status"],
    )
    check(
        "Pause holds it",
        recorded_seconds(run["paused"]) == recorded_seconds(run["paused_later"]) > 0,
        (recorded_seconds(run["paused"]), recorded_seconds(run["paused_later"])),
    )
    check(
        "it ends as the recorded run did: things within 0.1 mm",
        metres_apart(run["replay_end"], run["end"]) < 1e-4,
        metres_apart(run["replay_end"], run["end"]) * 1000,
    )
    check(
        "... and the arms within 0.1 degrees",
        arms_apart(run["replay_end"], run["end"]) < 0.1,
        arms_apart(run["replay_end"], run["end"]),
    )
    check(
        "... after the same time",
        abs(recorded_seconds(run["replay_end"]) - recorded_seconds(run["end"])) < 0.02,
        (recorded_seconds(run["replay_end"]), recorded_seconds(run["end"])),
    )
    for state in ("closed", "closed_again"):
        check(
            f"{state}: the changed world is back to the last digit",
            (
                run[state]["parts"] == run["changed"]["parts"]
                and run[state]["recorded_world"] == "none"
                and run[state]["physics"] == "off"
            ),
            run[state]["parts"],
        )
        check.equal(
            f"{state}: ... and is saved or not as before",
            run[state]["scene_unsaved"],
            run["changed"]["scene_unsaved"],
        )
    check.equal(
        "Undo brings back the box: showing recordings is no step of it",
        run["undone"]["parts"],
        run["reset"]["parts"],
    )
    check(
        "Run again starts from the start",
        recorded_seconds(run["again_0"]) < 2 and run["again_0"]["recorded_world"] == "run_again",
        recorded_seconds(run["again_0"]),
    )
    check(
        "... and comes to the same end to the last digit each time",
        run["again_0_end"]["places"] == run["again_1_end"]["places"],
        moved_parts(run["again_0_end"], run["again_1_end"]),
    )
    check(
        "... which is that of the recorded run, as it began with Play",
        run["again_0_end"]["places"] == run["end"]["places"],
        moved_parts(run["again_0_end"], run["end"]),
    )
    check_played_on_screen(check, run)


def is_locked_meanwhile(check, root, port):
    folder, opened = busy_world(root, "locked")
    try_all = ["click-on box-0", "wait 0.1", "key delete", "wait 0.1", "key cmd-z", "wait 0.1"]
    run = simulate(folder, port, [
        *opened, "state start",
        *RECORD_WORLD, "wait 0.6", *try_all, "state recording",
        "wait 4", *STOP_AND_SAVE, "click-on Reset", "wait 0.2", *show_recording("take-01", "replay", "Replay"),
        "wait 0.2", *try_all, "state replay",
        "click-on SO-101", "wait 0.1", "state arm_picked",
        "click-on Back to rest", "click-on Hold still", "wait 0.1", "state arm_tried",
        "key space", "wait 0.1", "state held",
        "wait 0.2", "state held_later",
        "key esc", "wait 0.1", "state let_go",
        "key esc", "wait 0.3", "state escaped",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for state in ("recording", "replay"):
        check(
            f"{state}: box-0 is still there",
            "box-0" in places(run[state]) and set(places(run[state])) == set(places(run["start"])),
            run[state]["places"],
        )
    check(
        "an arm of it cannot be led or given another job",
        (
            run["arm_tried"]["chosen_usable"] == "0"
            and run["arm_tried"]["jobs"] == run["arm_picked"]["jobs"]
            and "This is the world of a recording" in run["replay"]["status"]
        ),
        (run["arm_tried"]["chosen_usable"], run["replay"]["status"]),
    )
    check(
        "Space holds a replay",
        run["held"]["physics"] == "paused" and recorded_seconds(run["held"]) == recorded_seconds(run["held_later"]),
        (run["held"]["physics"], recorded_seconds(run["held"]), recorded_seconds(run["held_later"])),
    )
    check(
        "Esc lets go of the arm that is picked first",
        run["let_go"]["picked"] == "" and run["let_go"]["recorded_world"] == "replay",
        (run["let_go"]["picked"], run["let_go"]["recorded_world"]),
    )
    check(
        "Esc closes it, and the world is back",
        run["escaped"]["recorded_world"] == "none" and run["escaped"]["parts"] == run["start"]["parts"],
        run["escaped"]["recorded_world"],
    )
    check_played_on_screen(check, run)
    folder, opened = busy_world(root, "locked-by-hand")
    run = simulate(folder, port, [
        *opened, "state start",
        *OPEN_REAL_ARM_SECTION, "click-on Record by hand", "wait-for rec_live 1 10", *try_all, "state box",
        "click-on SO-101", "wait 0.1", "key delete", "wait 0.1", "state arm",
        "key space", "wait-for source None 30", "wait 0.6", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    kept = all(set(places(run[state])) == set(places(run["start"])) for state in ("box", "arm"))
    refusal = "While a recording is made, the world cannot be changed. Press \"Stop and save\" first."
    check(
        "by hand: all stays, and it says which button ends the recording",
        kept and run["box"]["status"] == refusal,
        run["box"]["status"],
    )
    check.equal(
        "... also of the arm that is recorded",
        run["arm"]["status"],
        "SO-101 is in use, so it has to stay. Press \"Stop and save\" first.",
    )
    check_played_on_screen(check, run)


def one_that_was_cut_off(check, root, port):
    folder, opened = busy_world(root, "cut")
    run = simulate(folder, port, [*opened, *RECORD_WORLD, "wait 5", *STOP_AND_SAVE, "state made", "quit"], STUDIO_STYLE)
    check.ran_clean(run)
    whole = recording_file(folder, "take-01").read_bytes()
    recording_file(folder, "half").write_bytes(whole[:len(whole) * 6 // 10])
    recording_file(folder, "nothing").write_bytes(whole[:300])
    run = simulate(folder, port, [
        *opened, *show_recording("half", "replay", "Replay"), "wait-for physics paused 20", "wait 0.1", "state end",
        "click-on Reset", *SHOW_RECORDINGS_LIST, "state list",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check("it plays up to there", 1 < recorded_seconds(run["end"]) < 5, recorded_seconds(run["end"]))
    check(
        "... and things had moved by then",
        metres_apart(run["end"], run["list"]) > 0.01,
        metres_apart(run["end"], run["list"]),
    )


def recorded_with_the_sliders(check, root, port):
    folder, opened = busy_world(root, "by-sliders")
    make = [*record_with_slider(0.7), "state made", "key space", "wait 0.6"]
    run = simulate(folder, port, [
        *opened, "click-on Play physics", "wait 0.3", *make, "state saved",
        "click-on Reset", "wait 0.2", *recording_page("take-01"), "state page",
        *PICK_ARM, *play_recording("take-01"), "click-on Play physics", "wait 0.1", "state plays",
        *WAIT_UNTIL_RECORDING_ENDS, "state played",
        "click-on Reset", "wait 0.3", *show_recording("take-01", "replay", "Replay"), "wait-for physics paused 30",
        "wait 0.1", "state replay_end",
        "click-on Reset", "wait 0.2", "quit",
    ], STUDIO_STYLE, timeout=200)
    check.ran_clean(run)
    text = recording_file(folder, "take-01").read_text()
    check(
        "it has the arm's samples and the world",
        len(sample_lines(text)) > 200 and len(world_lines(text)) > 100,
        (len(sample_lines(text)), len(world_lines(text))),
    )
    check.equal(
        "... in one file, and no other is left",
        sorted(path.name for path in recording_file(folder, "x").parent.iterdir()),
        ["sweep.txt", "take-01.txt"],
    )
    check(
        "it says that the sliders moved the arm that is tied to the real one",
        re.search(r"^#w tied \d+ (\d+)$", text, re.M) and re.search(r"^#w made_by \d+ \d+ sliders$", text, re.M),
        [line for line in world_lines(text) if line.startswith(("#w tied", "#w made_by"))],
    )
    check("so the script takes it for the real arm", play_on_arm.may_move_arm(recording_file(folder, "take-01")), "")
    buttons = controls(run["page"])
    check("it has all buttons", all(name in buttons for name in RECORDING_LABELS.split("|")), buttons)
    check(
        "Play moves the arm in this world, as before",
        (
            jobs_by_arm(run["plays"])[ONE] == ("recording", "take-01")
            and int(run["plays"]["jobs_going"]) >= 1
            and run["plays"]["recorded_world"] == "none"
        ),
        (run["plays"]["jobs"], run["plays"]["recorded_world"]),
    )
    made, played = (poses_in_degrees(run[state])[ONE] for state in ("made", "played"))
    check(
        "... to where the slider took it",
        largest_joint_difference(played, made) < 3 and largest_joint_difference(played, REST_DEGREES) > 30,
        (played, made),
    )
    check(
        "Replay shows the other arm too",
        largest_joint_difference(poses_in_degrees(run["replay_end"])[TWO], REST_DEGREES) > 10,
        poses_in_degrees(run["replay_end"])[TWO],
    )
    check_played_on_screen(check, run)


def one_arm_of_it_as_a_job(check, root, port):
    folder, opened = busy_world(root, "job")
    run = simulate(folder, port, [
        *opened, *RECORD_WORLD, "wait 4.5", "state recorded",
        *STOP_AND_SAVE, "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    given = simulate(folder, port, [
        *opened, *GO_HOME, "click-on Workspace", f"click-on {THREE}", "wait 0.1", *play_recording("take-01"),
        "click-on Moves of", "wait 0.1", f"click-on Moves of {TWO}", "wait 0.1", "state given",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(given)
    check(
        "the menu gives it the moves of the arm that is picked in the list",
        jobs_by_arm(given["given"])[THREE] == ("recording", f"take-01/{TWO}"),
        given["given"]["jobs"],
    )
    write_scene(
        folder,
        "world",
        [],
        usual=(*arms_xml({ONE: ("",), TWO: ("",), THREE: ("recording", f"take-01/{TWO}")}), LARGE_TABLE_XML),
    )
    run_job = simulate(folder, port, [
        *opened, "click-on SO-101-3", "wait 0.1", "state start",
        "click-on Play physics", "wait 5", "state end",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run_job)
    check(
        "the job is that arm's part of the recording",
        jobs_by_arm(run_job["start"])[THREE] == ("recording", f"take-01/{TWO}"),
        run_job["start"]["jobs"],
    )
    check(
        "it ends where the other arm did",
        largest_joint_difference(poses_in_degrees(run_job["end"])[THREE], poses_in_degrees(run["recorded"])[TWO]) < 3,
        (poses_in_degrees(run_job["end"])[THREE], poses_in_degrees(run["recorded"])[TWO]),
    )


def two_arms_never_share_a_name(check, root, port):
    folder = make_folder(root, "names", {})
    write_scene(folder, "world", [], usual=(*arms_xml({ONE: ("",), TWO: ("sliders",)}), LARGE_TABLE_XML))
    call_it = lambda name: [FOCUS_PART_NAME, "wait 0.1", f"type ^{name}", "wait 0.1"]
    run = simulate(folder, port, [
        *open_and_wait("world"), *ON_SCREEN_ONLY, f"click-on {TWO}", "wait 0.1", *call_it(ONE), "state taken",
        "key enter", "wait 0.1", "state kept",
        "state start",
        *RECORD_WORLD, "wait 0.2", "slide Shoulder pan 0.85", *WAIT_UNTIL_ARM_ARRIVES, "state moved",
        *STOP_AND_SAVE, "click-on Reset", "wait 0.2", f"click-on {TWO}", "wait 0.1", *play_recording("take-01"),
        "state given",
        "click-on Play physics", *WAIT_UNTIL_RECORDING_ENDS, "state played",
        "click-on Reset", "wait 0.2", *call_it("left arm"), "key enter", "wait 0.1", "state free",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check_played_on_screen(check, run)
    check.equal(
        "a name that another arm has is refused, and it is said why",
        run["taken"]["status"],
        f"There is already an arm called {ONE}. Pick another name.",
    )
    check(
        "... and the arm keeps its own",
        set(poses_in_degrees(run["taken"])) == set(poses_in_degrees(run["kept"])) == {ONE, TWO},
        run["kept"]["arm_poses"],
    )
    check(
        "the one that was moved moved",
        largest_joint_difference(poses_in_degrees(run["moved"])[TWO], poses_in_degrees(run["start"])[TWO]) > 30,
        poses_in_degrees(run["moved"]),
    )
    check(
        "given the recording it moves as it did",
        largest_joint_difference(poses_in_degrees(run["played"])[TWO], poses_in_degrees(run["moved"])[TWO]) < 3,
        (jobs_by_arm(run["given"]), poses_in_degrees(run["played"]), poses_in_degrees(run["moved"])),
    )
    check("a free name is taken", set(poses_in_degrees(run["free"])) == {ONE, "left arm"}, run["free"]["arm_poses"])


def as_a_video(check, root, port):
    folder, opened = busy_world(root, "video")
    run = simulate(folder, port, [
        *opened, *RECORD_WORLD, "wait 2", *STOP_AND_SAVE, "click-on Reset",
        *show_recording("take-01", "film", "Save as video"), "state filming",
        "wait-for recorded_world none 60", "wait 0.5", "state done",
        "quit",
    ], STUDIO_STYLE, timeout=150)
    check.ran_clean(run)
    films = sorted((folder / "videos").glob("*.mp4"))
    check(
        "there is one film, named after the recording",
        len(films) == 1 and films[0].stem.startswith("take-01") and films[0].stat().st_size > 20000,
        [(film.name, film.stat().st_size) for film in films],
    )
    is_back = run["done"]["recorded_world"] == "none"
    if "toast" in run["done"]:
        is_back = is_back and "take-01" in run["done"]["status"] + run["done"]["toast"]
    check(
        "the world is back after it",
        is_back,
        run["done"]["status"],
    )
    check_played_on_screen(check, run)


def only_what_was_made_on_the_tied_arm_reaches_the_real_one(check, root, port):
    folder, opened = busy_world(root, "real")
    by_nobody = ["click-on SO-101", "wait 0.1", "click-on Hold still", "wait 0.1", "click-on Workspace", "wait 0.1"]
    run = simulate(folder, port, [
        *opened, *record_with_slider(0.6), "wait 3", *STOP_AND_SAVE, "click-on Reset", "wait 0.2", *by_nobody,
        *RECORD_WORLD, "wait 1.5", *STOP_AND_SAVE, "quit",
    ], STUDIO_STYLE, timeout=150)
    check.ran_clean(run)
    text = recording_file(folder, "take-01").read_text()
    tied, start = re.search(r"^#w tied \d+ (\d+)$", text, re.M).group(1), text.index("#w ")
    marked = {
        "by-sliders": text,
        "as-before": "\n".join(line for line in text.splitlines() if not line.startswith("#w ")) + "\n",
        "by-grab": re.sub(rf"^(#w made_by \d+ {tied}) \w+$", r"\1 grab", text, flags=re.M),
        "then-grab": text.rstrip("\n") + f"\n#w made_by 200 {tied} grab\n",
        "by-a-recording": re.sub(rf"^(#w made_by \d+ {tied}) \w+$", r"\1 recording", text, flags=re.M),
        "on-another-arm": re.sub(r"^#w tied .*\n", "", text, flags=re.M),
        "unknown": re.sub(rf"^(#w made_by \d+ {tied}) \w+$", "", text, flags=re.M),
    }
    for name, words in marked.items(): recording_file(folder, name).write_text(words)
    recording_file(folder, "a-copy").write_text(recording_file(folder, "take-02").read_text())
    check(
        "the marks are where they should be",
        start > 0 and "grab" in marked["by-grab"] and marked["on-another-arm"] != text and marked["unknown"] != text,
        tied,
    )
    allowed = {"by-sliders", "as-before"}
    for name in (*marked, "take-02", "a-copy"):
        check(
            f"{name}: the script says the same as the menu should",
            play_on_arm.may_move_arm(recording_file(folder, name)) == (name in allowed),
            name,
        )
    logs = {}
    (folder / "streamer" / "play_on_arm.py").write_text(
        f"#!{sys.executable}\n"
        + PRETEND_SERVOS.format(streamer=str(STREAMER))
    )
    for log in ("heard.log", "sent.log"): (folder / "streamer" / log).unlink(missing_ok=True)
    (folder / "streamer" / "drive_arm.py").write_text((folder / "streamer" / "play_on_arm.py").read_text())
    play = lambda name: [
        *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, *play_recording(name), "click-on Play physics", "wait 0.2",
        "click-on Switch the motors on and play",
    ]
    for name in marked:
        end = (
            [WAIT_FOR_ARM_SCRIPT, "wait 2", f"state {name}", WAIT_UNTIL_ARM_SCRIPT_ENDS]
            if name in allowed
            else ["wait 1.5", f"state {name}"]
        )
        run = simulate(folder, port, [*opened, *play(name), *end, "quit"], STUDIO_STYLE, timeout=150)
        log = folder / "streamer" / "sent.log"
        logs[name] = log.read_text() if log.exists() else None
        for each in ("heard.log", "sent.log"): (folder / "streamer" / each).unlink(missing_ok=True)
        state = run[name]
        if name in allowed:
            check.ran_clean(run)
            check(
                f"{name}: it moves the pretend arm",
                state["motors_on"] == "1" and logs[name].count("Goal_Position") > 100,
                state["status"],
            )
        else:
            check(
                f"{name}: no motor is switched on, and the script is not even started",
                state["motors_on"] == "0" and logs[name] is None,
                (state["motors_on"], logs[name] and logs[name][:200]),
            )
            check(
                f"{name}: ... and it says why",
                "stays on the screen" in state["status"] and state["status_is_warning"] == "1",
                state["status"],
            )
    goals = lambda log: [line for line in log.splitlines() if line.startswith("Goal_Position")]
    check(
        "with the world beside them the samples are sent as before, byte for byte",
        goals(logs["by-sliders"]) == goals(logs["as-before"]),
        (len(goals(logs["by-sliders"])), len(goals(logs["as-before"]))),
    )

    run = simulate(folder, port, [
        *opened, *recording_page("take-02"), "state world_only",
        *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, "wait 0.1", "state ticked",
        *show_recording("by-sliders", "replay", "Replay"), "wait 1", "state replay",
        "click-on Reset", "wait 0.2", *show_recording("by-sliders", "run_again", "Run again"), "wait 0.3",
        "state again",
        "click-on SO-101", "wait 0.1", "state arm_picked",
        "slide Elbow 0.6", "wait 0.1", "state slid",
        "wait 0.5", "click-on Switch the motors on", "wait 1", "state tried",
        "quit",
    ], STUDIO_STYLE, timeout=150)
    check(
        "beside a recorded world there is no box to move the real arm with, nor a button for it",
        not {"Move the real arm", *REAL_ARM_LABELS.split("|")} & set(controls(run["world_only"])) and "Replay" in controls(run["world_only"]),
        controls(run["world_only"]),
    )
    check(
        "what was tried was tried in a recorded world, with the tied arm picked",
        (
            [run[state]["recorded_world"] for state in ("replay", "again", "tried")] == [
                "replay",
                "run_again",
                "run_again",
            ]
            and run["tried"]["picked"] == ONE
        ),
        [(run[state]["recorded_world"], run[state]["picked"]) for state in ("replay", "again", "tried")],
    )
    now = run["arm_picked"]
    check.equal(
        "... while it was running, and the box was ticked",
        (now["recorded_world"], now["physics"], now["picked"], now["with_real_arm"]),
        ("run_again", "playing", ONE, "1"),
    )
    slid = run["slid"]
    check.equal(
        "... and still when the elbow was tried",
        (slid["recorded_world"], slid["recorded_world_name"], slid["physics"], slid["with_real_arm"]),
        ("run_again", "by-sliders", "playing", "1"),
    )
    check(
        "... whose slider is there and locked",
        (
            "Elbow" in controls(now)
            and "Elbow" in controls(slid)
            and (now["chosen_usable"], slid["chosen_usable"]) == ("0", "0")
        ),
        (now["chosen_usable"], slid["chosen_usable"], controls(slid)),
    )
    could_not = re.findall(r'^\[do\] nothing on screen is labelled "(.+)"$', run.err, re.M)
    check(
        "... so it cannot be dragged, nor is there a question to say yes to",
        could_not == ["Elbow", "Switch the motors on"],
        run.err[-300:],
    )
    check(
        "... and nothing asked to move the real arm",
        not any(run[state]["page"].startswith("Confirm") for state in ("arm_picked", "slid", "tried")),
        (slid["page"], run["tried"]["page"]),
    )
    check.equal("the box was ticked for all that follows", run["ticked"]["with_real_arm"], "1")
    for state in ("replay", "again", "tried"):
        check(
            f"{state}: no motor is on and no script was started",
            (
                run[state]["motors_on"] == "0"
                and run[state]["source"] == "None"
                and not (folder / "streamer" / "heard.log").exists()
            ),
            (run[state]["motors_on"], run[state]["source"]),
        )

    write_scene(
        folder,
        "world",
        [],
        usual=(*arms_xml({ONE: ("recording", f"by-sliders/{TWO}"), TWO: ("",), THREE: ("",)}), LARGE_TABLE_XML),
    )
    run = simulate(folder, port, [
        *opened, *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, "wait 0.1", "click-on Play physics", "wait 0.1",
        "state refused",
        "wait 0.2", "click-on Switch the motors on and play", "wait 1.2", "state given",
        "quit",
    ], STUDIO_STYLE)
    check(
        "the tied arm had the moves of another arm as its job",
        jobs_by_arm(run["given"])[ONE] == ("recording", f"by-sliders/{TWO}") and run["given"]["with_real_arm"] == "1",
        (run["given"]["jobs"], run["given"]["with_real_arm"]),
    )
    check(
        "... and it is said why they stay on the screen",
        (
            f"by-sliders/{TWO} was made by an arm on screen" in run["refused"]["status"]
            and run["refused"]["status_is_warning"] == "1"
        ),
        run["refused"]["status"],
    )
    check(
        "moves of another arm as the job of the tied one stay on the screen, also with the box ticked",
        (
            run["given"]["motors_on"] == "0"
            and run["given"]["source"] == "None"
            and not (folder / "streamer" / "heard.log").exists()
        ),
        (run["given"]["motors_on"], run["given"]["source"]),
    )


def with_grab(check, root, port):
    folder, opened = begin_world(root, "recorded", [block_xml("a", 0.18, 0.0)])
    run = simulate(folder, port, [
        *opened, *RECORD_WORLD, "wait 0.3", "click-on a", "wait 0.1", "click-on Grab", WAIT_UNTIL_HELD, "wait 0.5",
        *STOP_AND_SAVE, "state held",
        *show_recording("take-01", "replay", "Replay"), "wait-for physics paused 40", "wait 0.1", "state replay_end",
        "quit",
    ], STUDIO_STYLE, timeout=150)
    check.ran_clean(run)
    text = recording_file(folder, "take-01").read_text()
    check(
        "Grab is told as the one that moved the arm",
        re.search(r"^#w made_by \d+ \d+ grab$", text, re.M),
        [line for line in world_lines(text) if line.startswith("#w made_by")],
    )
    check(
        "the replay ends with the block held",
        metres_apart(run["replay_end"], run["held"]) < 1e-4 and places(run["held"])["a"].z > 0.045,
        (metres_apart(run["replay_end"], run["held"]), places(run["held"])["a"]),
    )
    check(
        "... and the arm within 0.1 degrees",
        arms_apart(run["replay_end"], run["held"]) < 0.1,
        arms_apart(run["replay_end"], run["held"]),
    )
    check_played_on_screen(check, run)


SCENARIOS = [
    replay_and_run_again,
    is_locked_meanwhile,
    one_that_was_cut_off,
    recorded_with_the_sliders,
    one_arm_of_it_as_a_job,
    two_arms_never_share_a_name,
    as_a_video,
    only_what_was_made_on_the_tied_arm_reaches_the_real_one,
    with_grab,
]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "recordings"))
