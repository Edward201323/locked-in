#!/usr/bin/env python3
"""Recordings of the whole world in the real program: "Record the world", "Replay", "Run again" and "Save as video". Needs no arm; about three minutes.

    python simulator/test_recordings.py              # everything
    python simulator/test_recordings.py cut real     # only the scenarios whose name contains one of these
    python simulator/test_recordings.py -v           # list every check

Works like test_play.py. How close a replay is, and that the same start gives the same motion, is measured by `simulator_tests recorded`. Here the
buttons are pressed. `only_what_was_made_on_the_tied_arm_reaches_the_real_one` is the one that keeps the real arm safe: it runs the script that moves it
against pretend servos.
"""
import pathlib
import re
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_arms as A  # noqa: E402
import test_grab as G  # noqa: E402
import test_menu as M  # noqa: E402
import test_play as Y  # noqa: E402
import test_play_arm as R  # noqa: E402

sys.path.insert(0, str(M.STREAMER))
import play_on_arm as P  # noqa: E402

HOME = ["click-on View", "click-on Home"]
TO_LIST = [*HOME, "click-on Workspace", "wait 0.1"]
RECORD = ["click-on Record the world"]
BY_SLIDERS = lambda seconds, pan: [*M.PICK_ARM, "wait 0.1", *RECORD, "wait 0.2", f"slide Shoulder pan {pan}", f"wait {seconds}"]
STOP = ["click-on Stop and save the world", "wait 0.4"]


def page_of(name: str) -> list: return [*TO_LIST, f"click-on {name}", "wait 0.1"]
def shown(name: str, how: str, button: str) -> list: return [*page_of(name), f"click-on {button}", f"wait-for recorded_world {how} 10"]
def seconds(state: dict) -> float: return float(state["physics_seconds"])
def file_of(folder: pathlib.Path, name: str, world="world") -> pathlib.Path: return folder / "scenes" / world / "recordings" / f"{name}.txt"
def world_lines(text: str) -> list: return [line for line in text.splitlines() if line.startswith("#w ")]
def samples(text: str) -> list: return [line for line in text.splitlines() if line and not line.startswith("#")]


def things() -> list:
    """What the second arm sweeps through, a lid that stands open, and a heap that falls together at Play."""
    y = A.PLACES[A.TWO][1]
    return [*(Y.part(f"box-{n}", "box", (0.03,) * 3, (0.2, y - 0.06 + 0.04 * n, Y.TABLE_TOP)) for n in range(4)), *(Y.part(f"ball-{n}", "ball", (0.03,) * 3, (0.22, -0.02 + 0.012 * n, Y.TABLE_TOP + 0.03 + 0.032 * n)) for n in range(5))]


SWEEP = [(1.2, [-35, 5, 25, 50, 0, 0.3]), (1.2, [35, 5, 25, 50, 0, 0.3])]


def busy(root, name: str) -> tuple:
    folder = M.make_folder(root, name, {"sweep": A.recording(SWEEP)})
    Y.write_scene(folder, "world", things(), usual=(*A.arms({A.ONE: ("sliders",), A.TWO: ("recording", "sweep"), A.THREE: ("",)}), A.TABLE))
    M.give_recordings_to(folder, "world")
    return folder, [*Y.open_scene("world"), *R.ON_SCREEN_ONLY]


def far(a: dict, b: dict) -> float:
    """In metres."""
    return max(place.from_(Y.places(b)[name]) for name, place in Y.places(a).items())


def arms_apart(a: dict, b: dict) -> float: return max(A.apart(pose, A.poses(b)[name]) for name, pose in A.poses(a).items())
def on_screen(c, run) -> None: c("the real arm is out of it", all(run[state][key] == "0" for state in run.states for key in ("with_real_arm", "edit_real_arm", "motors_on")), "")


def replay_and_run_again(c, root, port):
    """A world with three arms is recorded, changed, and shown again both ways. After each the changed world is back."""
    folder, opened = busy(root, "again")
    run = M.simulate(folder, port, [
        *opened, "state start", *RECORD, "wait 0.3", "click-on Record the world", "wait 0.1", "state recording", "click-on SO-101", "wait 0.1", "slide Shoulder pan 0.7", "wait 1.2", "state middle", "wait 5.5", *STOP, "state end",
        "state stopped", "click-on Reset", "wait 0.2", "state reset", "click-on box-1", "wait 0.1", "key delete", "wait 0.2", "state changed",
        *shown("take-01", "replay", "Replay"), "wait 0.5", "state replay", "click-on Pause physics", "wait 0.1", "state paused", "wait 0.3", "state paused_later", "click-on Play physics",
        "wait-for physics playing 5", "wait-for physics paused 20", "wait 0.1", "state replay_end", "shot replay_end", "click-on Reset", "wait 0.2", "state closed", *TO_LIST,
        *(step for n in range(2) for step in ("click-on Run again", "wait-for recorded_world run_again 10", "wait 0.4", f"state again_{n}", "wait 9", f"state again_{n}_end", "click-on Reset", "wait 0.2", *TO_LIST)),
        "state closed_again", "key cmd-z", "wait 0.2", "state undone", "quit"], M.STUDIO, timeout=240)
    c.ran_clean(run)
    c("Record the world begins physics, and the arms' jobs with it", run["recording"]["physics"] == "playing" and run["recording"]["world_is_recorded"] == "take-01", (run["recording"]["physics"], run["recording"]["world_is_recorded"]))
    c("... with the button to stop where Play was, and Record does nothing meanwhile", "Stop and save the world" in M.controls(run["recording"]) and "Play physics" not in M.controls(run["recording"]) and "Pause physics" not in M.controls(run["recording"]), M.controls(run["recording"]))
    c("things were pushed about", far(run["start"], run["end"]) > 0.03, far(run["start"], run["end"]))
    c("it says that it was saved", run["stopped"]["status"].startswith("Saved take-01, 0:0"), run["stopped"]["status"])
    text = file_of(folder, "take-01").read_text()
    c("the arm that only its sliders led has its samples in it, beside the world", samples(text) and world_lines(text), samples(text)[:1])
    c("stopping it stops the world where the recording ends", run["stopped"]["physics"] == "paused", run["stopped"]["physics"])
    c("Reset puts all back to the last digit", not Y.moved_parts(run["start"], run["reset"]), Y.moved_parts(run["start"], run["reset"]))
    c("a box was deleted since", "box-1" not in Y.places(run["changed"]), "")
    c("the replay has the world that was recorded, with that box", set(Y.places(run["replay"])) == set(Y.places(run["start"])) and run["replay"]["recorded_world"] == "replay", run["replay"]["places"])
    c("... and says so", "take-01 as it was recorded" in run["replay"]["controls"] + run["replay"]["status"] + " ".join(text.words for text in M.texts(run["replay"])), run["replay"]["status"])
    c("Pause holds it", seconds(run["paused"]) == seconds(run["paused_later"]) > 0, (seconds(run["paused"]), seconds(run["paused_later"])))
    c("it ends as the recorded run did: things within 0.1 mm", far(run["replay_end"], run["end"]) < 1e-4, far(run["replay_end"], run["end"]) * 1000)
    c("... and the arms within 0.1 degrees", arms_apart(run["replay_end"], run["end"]) < 0.1, arms_apart(run["replay_end"], run["end"]))
    c("... after the same time", abs(seconds(run["replay_end"]) - seconds(run["end"])) < 0.02, (seconds(run["replay_end"]), seconds(run["end"])))
    for state in ("closed", "closed_again"):
        c(f"{state}: the changed world is back to the last digit", run[state]["parts"] == run["changed"]["parts"] and run[state]["recorded_world"] == "none" and run[state]["physics"] == "off", run[state]["parts"])
        c(f"{state}: ... and is saved or not as before", run[state]["scene_unsaved"] == run["changed"]["scene_unsaved"], run[state]["scene_unsaved"])
    c("Undo brings back the box: showing recordings is no step of it", run["undone"]["parts"] == run["reset"]["parts"], run["undone"]["parts"])
    c("Run again starts from the start", seconds(run["again_0"]) < 2 and run["again_0"]["recorded_world"] == "run_again", seconds(run["again_0"]))
    c("... and comes to the same end to the last digit each time", run["again_0_end"]["places"] == run["again_1_end"]["places"], Y.moved_parts(run["again_0_end"], run["again_1_end"]))
    c("... which is that of the recorded run, as it began with Play", run["again_0_end"]["places"] == run["end"]["places"], Y.moved_parts(run["again_0_end"], run["end"]))
    on_screen(c, run)


def is_locked_meanwhile(c, root, port):
    """While the world is recorded or a recording is shown nothing can be changed, and no arm can be led. Esc closes a recording, Space holds it."""
    folder, opened = busy(root, "locked")
    try_all = ["click-on box-0", "wait 0.1", "key delete", "wait 0.1", "key cmd-z", "wait 0.1"]
    run = M.simulate(folder, port, [
        *opened, "state start", *RECORD, "wait 0.6", *try_all, "state recording", "wait 4", *STOP, "click-on Reset", "wait 0.2", *shown("take-01", "replay", "Replay"), "wait 0.2", *try_all, "state replay",
        "click-on SO-101", "wait 0.1", "state arm_picked", "click-on Back to rest", "click-on Hold still", "wait 0.1", "state arm_tried", "key space", "wait 0.1", "state held", "wait 0.2", "state held_later", "key esc", "wait 0.1", "state let_go", "key esc", "wait 0.3", "state escaped", "quit"], M.STUDIO)
    c.ran_clean(run)
    for state in ("recording", "replay"):
        c(f"{state}: box-0 is still there", "box-0" in Y.places(run[state]) and set(Y.places(run[state])) == set(Y.places(run["start"])), run[state]["places"])
    c("an arm of it cannot be led or given another job", run["arm_tried"]["chosen_usable"] == "0" and run["arm_tried"]["jobs"] == run["arm_picked"]["jobs"] and "This is the world of a recording" in run["replay"]["status"], (run["arm_tried"]["chosen_usable"], run["replay"]["status"]))
    c("Space holds a replay", run["held"]["physics"] == "paused" and seconds(run["held"]) == seconds(run["held_later"]), (run["held"]["physics"], seconds(run["held"]), seconds(run["held_later"])))
    c("Esc lets go of the arm that is picked first", run["let_go"]["picked"] == "" and run["let_go"]["recorded_world"] == "replay", (run["let_go"]["picked"], run["let_go"]["recorded_world"]))
    c("Esc closes it, and the world is back", run["escaped"]["recorded_world"] == "none" and run["escaped"]["parts"] == run["start"]["parts"], run["escaped"]["recorded_world"])
    on_screen(c, run)
    folder, opened = busy(root, "locked-by-hand")
    run = M.simulate(folder, port, [
        *opened, "state start", *M.OPEN_REAL_ARM, "click-on Record by hand", "wait-for rec_live 1 10", *try_all, "state box",
        "click-on SO-101", "wait 0.1", "key delete", "wait 0.1", "state arm", "key space", "wait-for source None 30", "wait 0.6", "quit"], M.STUDIO)
    c.ran_clean(run)
    kept = all(set(Y.places(run[state])) == set(Y.places(run["start"])) for state in ("box", "arm"))
    c("by hand: all stays, and it says which button ends the recording", kept and run["box"]["status"] == "While a recording is made, the world cannot be changed. Press \"Stop and save\" first.", run["box"]["status"])
    c("... also of the arm that is recorded", run["arm"]["status"] == "SO-101 is in use, so it has to stay. Press \"Stop and save\" first.", run["arm"]["status"])
    on_screen(c, run)


def one_that_was_cut_off(c, root, port):
    """The program was gone in the middle of a recording: what is in the file by then can be replayed."""
    folder, opened = busy(root, "cut")
    run = M.simulate(folder, port, [*opened, *RECORD, "wait 5", *STOP, "state made", "quit"], M.STUDIO)
    c.ran_clean(run)
    whole = file_of(folder, "take-01").read_bytes()
    file_of(folder, "half").write_bytes(whole[:len(whole) * 6 // 10])
    file_of(folder, "nothing").write_bytes(whole[:300])
    run = M.simulate(folder, port, [*opened, *shown("half", "replay", "Replay"), "wait-for physics paused 20", "wait 0.1", "state end", "click-on Reset", *TO_LIST, "state list", "quit"], M.STUDIO)
    c.ran_clean(run)
    c("it plays up to there", 1 < seconds(run["end"]) < 5, seconds(run["end"]))
    c("... and things had moved by then", far(run["end"], run["list"]) > 0.01, far(run["end"], run["list"]))


def recorded_with_the_sliders(c, root, port):
    """A recording for which the sliders moved the tied arm has its samples beside the world. They are for the real arm as always, and it can be given to an arm as always."""
    folder, opened = busy(root, "by-sliders")
    make = [*BY_SLIDERS(1.5, 0.7), "state made", "key space", "wait 0.6"]
    run = M.simulate(folder, port, [
        *opened, "click-on Play physics", "wait 0.3", *make, "state saved", "click-on Reset", "wait 0.2", *page_of("take-01"), "state page", *M.PICK_ARM, *M.plays("take-01"), "click-on Play physics", "wait 1", "state plays", "click-on Reset", "wait 0.3",
        *shown("take-01", "replay", "Replay"), "wait-for physics paused 30", "wait 0.1", "state replay_end", "click-on Reset", "wait 0.2", "quit"], M.STUDIO, timeout=200)
    c.ran_clean(run)
    text = file_of(folder, "take-01").read_text()
    c("it has the arm's samples and the world", len(samples(text)) > 200 and len(world_lines(text)) > 100, (len(samples(text)), len(world_lines(text))))
    c("... in one file, and no other is left", sorted(path.name for path in file_of(folder, "x").parent.iterdir()) == ["sweep.txt", "take-01.txt"], sorted(path.name for path in file_of(folder, "x").parent.iterdir()))
    c("it says that the sliders moved the arm that is tied to the real one", re.search(r"^#w tied \d+ (\d+)$", text, re.M) and re.search(r"^#w made_by \d+ \d+ sliders$", text, re.M), [line for line in world_lines(text) if line.startswith(("#w tied", "#w made_by"))])
    c("so the script takes it for the real arm", P.may_move_arm(file_of(folder, "take-01")), "")
    buttons = M.controls(run["page"])
    c("it has all buttons", all(name in buttons for name in M.WITH_A_RECORDING.split("|")), buttons)
    c("Play moves the arm in this world, as before", A.jobs(run["plays"])[A.ONE] == ("recording", "take-01") and int(run["plays"]["jobs_going"]) >= 1 and run["plays"]["recorded_world"] == "none", (run["plays"]["jobs"], run["plays"]["recorded_world"]))
    c("... to where the slider took it", A.apart(A.poses(run["plays"])[A.ONE], A.AT_REST) > 5, A.poses(run["plays"])[A.ONE])
    c("Replay shows the other arm too", A.apart(A.poses(run["replay_end"])[A.TWO], A.AT_REST) > 10, A.poses(run["replay_end"])[A.TWO])
    on_screen(c, run)


def one_arm_of_it_as_a_job(c, root, port):
    """The moves of one arm of a recorded world can be the job of another arm."""
    folder, opened = busy(root, "job")
    run = M.simulate(folder, port, [*opened, *RECORD, "wait 4.5", "state recorded", *STOP, "quit"], M.STUDIO)
    c.ran_clean(run)
    given = M.simulate(folder, port, [*opened, *HOME, "click-on Workspace", f"click-on {A.THREE}", "wait 0.1", *M.plays("take-01"), "click-on Moves of", "wait 0.1", f"click-on Moves of {A.TWO}", "wait 0.1", "state given", "quit"], M.STUDIO)
    c.ran_clean(given)
    c("the menu gives it the moves of the arm that is picked in the list", A.jobs(given["given"])[A.THREE] == ("recording", f"take-01/{A.TWO}"), given["given"]["jobs"])
    Y.write_scene(folder, "world", [], usual=(*A.arms({A.ONE: ("",), A.TWO: ("",), A.THREE: ("recording", f"take-01/{A.TWO}")}), A.TABLE))
    run_job = M.simulate(folder, port, [*opened, "click-on SO-101-3", "wait 0.1", "state start", "click-on Play physics", "wait 5", "state end", "quit"], M.STUDIO)
    c.ran_clean(run_job)
    c("the job is that arm's part of the recording", A.jobs(run_job["start"])[A.THREE] == ("recording", f"take-01/{A.TWO}"), run_job["start"]["jobs"])
    c("it ends where the other arm did", A.apart(A.poses(run_job["end"])[A.THREE], A.poses(run["recorded"])[A.TWO]) < 3, (A.poses(run_job["end"])[A.THREE], A.poses(run["recorded"])[A.TWO]))


def two_arms_never_share_a_name(c, root, port):
    folder = M.make_folder(root, "names", {})
    Y.write_scene(folder, "world", [], usual=(*A.arms({A.ONE: ("",), A.TWO: ("sliders",)}), A.TABLE))
    call_it = lambda name: [M.PART_NAME, "wait 0.1", f"type ^{name}", "wait 0.1"]
    run = M.simulate(folder, port, [
        *Y.open_scene("world"), *R.ON_SCREEN_ONLY, f"click-on {A.TWO}", "wait 0.1", *call_it(A.ONE), "state taken", "key enter", "wait 0.1", "state kept",
        "state start", *RECORD, "wait 0.2", "slide Shoulder pan 0.85", "wait 3", "state moved", *STOP, "click-on Reset", "wait 0.2", f"click-on {A.TWO}", "wait 0.1", *M.plays("take-01"), "state given",
        "click-on Play physics", "wait 5", "state played", "click-on Reset", "wait 0.2", *call_it("left arm"), "key enter", "wait 0.1", "state free", "quit"], M.STUDIO)
    c.ran_clean(run)
    on_screen(c, run)
    c("a name that another arm has is refused, and it is said why", run["taken"]["status"] == f"There is already an arm called {A.ONE}. Pick another name.", run["taken"]["status"])
    c("... and the arm keeps its own", set(A.poses(run["taken"])) == set(A.poses(run["kept"])) == {A.ONE, A.TWO}, run["kept"]["arm_poses"])
    c("the one that was moved moved", A.apart(A.poses(run["moved"])[A.TWO], A.poses(run["start"])[A.TWO]) > 30, A.poses(run["moved"]))
    c("given the recording it moves as it did", A.apart(A.poses(run["played"])[A.TWO], A.poses(run["moved"])[A.TWO]) < 3, (A.jobs(run["given"]), A.poses(run["played"]), A.poses(run["moved"])))
    c("a free name is taken", set(A.poses(run["free"])) == {A.ONE, "left arm"}, run["free"]["arm_poses"])


def as_a_video(c, root, port):
    """Every picture of the film is one thirtieth or sixtieth of a second of the recording, however long the drawing takes."""
    folder, opened = busy(root, "video")
    run = M.simulate(folder, port, [*opened, *RECORD, "wait 2", *STOP, "click-on Reset", *shown("take-01", "film", "Save as video"), "state filming", "wait-for recorded_world none 60", "wait 0.5", "state done", "quit"], M.STUDIO, timeout=150)
    c.ran_clean(run)
    films = sorted((folder / "videos").glob("*.mp4"))
    c("there is one film, named after the recording", len(films) == 1 and films[0].stem.startswith("take-01") and films[0].stat().st_size > 20000, [(film.name, film.stat().st_size) for film in films])
    c("the world is back after it", run["done"]["recorded_world"] == "none" and "take-01" in run["done"]["status"] + run["done"]["toast"] if "toast" in run["done"] else run["done"]["recorded_world"] == "none", run["done"]["status"])
    on_screen(c, run)


def only_what_was_made_on_the_tied_arm_reaches_the_real_one(c, root, port):
    """On pretend servos. The samples of a recording that was made with the sliders are sent as those of one from before, byte for byte. One that was made
    by Grab, on another arm, or by neither, is refused with the motors off, also as a copy or as a job of the tied arm. No replay moves the real arm."""
    folder, opened = busy(root, "real")
    by_nobody = ["click-on SO-101", "wait 0.1", "click-on Hold still", "wait 0.1", "click-on Workspace", "wait 0.1"]
    run = M.simulate(folder, port, [*opened, *BY_SLIDERS(5, 0.6), *STOP, "click-on Reset", "wait 0.2", *by_nobody, *RECORD, "wait 1.5", *STOP, "quit"], M.STUDIO, timeout=150)
    c.ran_clean(run)
    text = file_of(folder, "take-01").read_text()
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
    for name, words in marked.items(): file_of(folder, name).write_text(words)
    file_of(folder, "a-copy").write_text(file_of(folder, "take-02").read_text())
    c("the marks are where they should be", start > 0 and "grab" in marked["by-grab"] and marked["on-another-arm"] != text and marked["unknown"] != text, tied)
    allowed = {"by-sliders", "as-before"}
    for name in (*marked, "take-02", "a-copy"):
        c(f"{name}: the script says the same as the menu should", P.may_move_arm(file_of(folder, name)) == (name in allowed), name)
    logs = {}
    (folder / "streamer" / "play_on_arm.py").write_text(f"#!{sys.executable}\n" + R.PRETEND_SERVOS.format(streamer=str(M.STREAMER)))
    for log in ("heard.log", "sent.log"): (folder / "streamer" / log).unlink(missing_ok=True)
    (folder / "streamer" / "drive_arm.py").write_text((folder / "streamer" / "play_on_arm.py").read_text())
    play = lambda name: [*M.OPEN_REAL_ARM, "tick Move the real arm", *M.plays(name), "click-on Play physics", "wait 0.2", "click-on Switch the motors on and play"]
    for name in marked:
        end = ["wait 2", f"state {name}", "wait-for source None 40"] if name in allowed else ["wait 1.5", f"state {name}"]
        run = M.simulate(folder, port, [*opened, *play(name), *end, "quit"], M.STUDIO, timeout=150)
        log = folder / "streamer" / "sent.log"
        logs[name] = log.read_text() if log.exists() else None
        for each in ("heard.log", "sent.log"): (folder / "streamer" / each).unlink(missing_ok=True)
        state = run[name]
        if name in allowed:
            c.ran_clean(run)
            c(f"{name}: it moves the pretend arm", state["motors_on"] == "1" and logs[name].count("Goal_Position") > 100, state["status"])
        else:
            c(f"{name}: no motor is switched on, and the script is not even started", state["motors_on"] == "0" and logs[name] is None, (state["motors_on"], logs[name] and logs[name][:200]))
            c(f"{name}: ... and it says why", "stays on the screen" in state["status"] and state["status_is_warning"] == "1", state["status"])
    goals = lambda log: [line for line in log.splitlines() if line.startswith("Goal_Position")]
    c("with the world beside them the samples are sent as before, byte for byte", goals(logs["by-sliders"]) == goals(logs["as-before"]), (len(goals(logs["by-sliders"])), len(goals(logs["as-before"]))))

    run = M.simulate(folder, port, [
        *opened, *page_of("take-02"), "state world_only", *M.OPEN_REAL_ARM, "tick Move the real arm", "wait 0.1", "state ticked", *shown("by-sliders", "replay", "Replay"), "wait 1", "state replay", "click-on Reset", "wait 0.2",
        *shown("by-sliders", "run_again", "Run again"), "wait 0.3", "state again", "click-on SO-101", "wait 0.1", "state arm_picked", "slide Elbow 0.6", "wait 0.1", "state slid", "wait 0.5", "click-on Switch the motors on", "wait 1", "state tried", "quit"], M.STUDIO, timeout=150)
    c("beside a recorded world there is no box to move the real arm with", "Move the real arm" not in M.controls(run["world_only"]) and "Replay" in M.controls(run["world_only"]), M.controls(run["world_only"]))
    c("what was tried was tried in a recorded world, with the tied arm picked", [run[state]["recorded_world"] for state in ("replay", "again", "tried")] == ["replay", "run_again", "run_again"] and run["tried"]["picked"] == A.ONE, [(run[state]["recorded_world"], run[state]["picked"]) for state in ("replay", "again", "tried")])
    now = run["arm_picked"]
    c("... while it was running, and the box was ticked", (now["recorded_world"], now["physics"], now["picked"], now["with_real_arm"]) == ("run_again", "playing", A.ONE, "1"), (now["recorded_world"], now["physics"], now["picked"], now["with_real_arm"]))
    slid = run["slid"]
    c("... and still when the elbow was tried", (slid["recorded_world"], slid["recorded_world_name"], slid["physics"], slid["with_real_arm"]) == ("run_again", "by-sliders", "playing", "1"), (slid["recorded_world"], slid["recorded_world_name"], slid["physics"], slid["with_real_arm"]))
    c("... whose slider is there and locked", "Elbow" in M.controls(now) and "Elbow" in M.controls(slid) and (now["chosen_usable"], slid["chosen_usable"]) == ("0", "0"), (now["chosen_usable"], slid["chosen_usable"], M.controls(slid)))
    could_not = re.findall(r'^\[do\] could not do "(.+)"$', run.err, re.M)
    c("... so it cannot be dragged, nor is there a question to say yes to", could_not == ["slide Elbow 0.6", "click-on Switch the motors on"], run.err[-300:])
    c("... and nothing asked to move the real arm", not any(run[state]["page"].startswith("Confirm") for state in ("arm_picked", "slid", "tried")), (slid["page"], run["tried"]["page"]))
    c("the box was ticked for all that follows", run["ticked"]["with_real_arm"] == "1", run["ticked"]["with_real_arm"])
    for state in ("replay", "again", "tried"):
        c(f"{state}: no motor is on and no script was started", run[state]["motors_on"] == "0" and run[state]["source"] == "None" and not (folder / "streamer" / "heard.log").exists(), (run[state]["motors_on"], run[state]["source"]))

    Y.write_scene(folder, "world", [], usual=(*A.arms({A.ONE: ("recording", f"by-sliders/{A.TWO}"), A.TWO: ("",), A.THREE: ("",)}), A.TABLE))
    run = M.simulate(folder, port, [*opened, *M.OPEN_REAL_ARM, "tick Move the real arm", "wait 0.1", "click-on Play physics", "wait 0.1", "state refused", "wait 0.2", "click-on Switch the motors on and play", "wait 1.2", "state given", "quit"], M.STUDIO)
    c("the tied arm had the moves of another arm as its job", A.jobs(run["given"])[A.ONE] == ("recording", f"by-sliders/{A.TWO}") and run["given"]["with_real_arm"] == "1", (run["given"]["jobs"], run["given"]["with_real_arm"]))
    c("... and it is said why they stay on the screen", f"by-sliders/{A.TWO} was made by an arm on screen" in run["refused"]["status"] and run["refused"]["status_is_warning"] == "1", run["refused"]["status"])
    c("moves of another arm as the job of the tied one stay on the screen, also with the box ticked", run["given"]["motors_on"] == "0" and run["given"]["source"] == "None" and not (folder / "streamer" / "heard.log").exists(),
      (run["given"]["motors_on"], run["given"]["source"]))


def with_grab(c, root, port):
    """What Grab does is in the recorded world, marked as Grab's, and is replayed with the thing in the gripper."""
    folder, opened = G.begin(root, "recorded", [G.block("a", 0.18, 0.0)])
    run = M.simulate(folder, port, [*opened, *RECORD, "wait 0.3", "click-on a", "wait 0.1", "click-on Grab", G.HELD, "wait 0.5", *STOP, "state held",
                                    *shown("take-01", "replay", "Replay"), "wait-for physics paused 40", "wait 0.1", "state replay_end", "quit"], M.STUDIO, timeout=150)
    c.ran_clean(run)
    text = file_of(folder, "take-01").read_text()
    c("Grab is told as the one that moved the arm", re.search(r"^#w made_by \d+ \d+ grab$", text, re.M), [line for line in world_lines(text) if line.startswith("#w made_by")])
    c("the replay ends with the block held", far(run["replay_end"], run["held"]) < 1e-4 and Y.places(run["held"])["a"].z > 0.045, (far(run["replay_end"], run["held"]), Y.places(run["held"])["a"]))
    c("... and the arm within 0.1 degrees", arms_apart(run["replay_end"], run["held"]) < 0.1, arms_apart(run["replay_end"], run["held"]))
    on_screen(c, run)


SCENARIOS = [replay_and_run_again, is_locked_meanwhile, one_that_was_cut_off, recorded_with_the_sliders, one_arm_of_it_as_a_job, two_arms_never_share_a_name, as_a_video, only_what_was_made_on_the_tied_arm_reaches_the_real_one, with_grab]


if __name__ == "__main__":
    sys.exit(M.run_in_turns([M.named_in_the_command(SCENARIOS)], "recordings"))
