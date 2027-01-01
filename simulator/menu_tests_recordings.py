import concurrent.futures
import math
import pathlib
import re
import subprocess

from camera import all_close, degrees
from menu_state import (
    controls, difference, labels_in_section, largest_difference, menu_says, menu_texts, number, numbers, stop_buttons,
    table_size_and_place, window_says, written_at,
)
from menu_steps import (
    ARM_LABELS_WITH_A_RECORDING, OPEN_REAL_ARM_SECTION, PHYSICS_BAR_LABELS, PICK_ARM, SMALL_TABLE, WAIT_FOR_ARM_SCRIPT,
    WAIT_UNTIL_ARM_ARRIVES, WAIT_UNTIL_BALL_LET_GO, WAIT_UNTIL_RECORDING_ENDS, labels_with_rail, play_recording, set_table, type_in,
)
from simulator_run import (
    ELBOW, GRIPPER, LIFT, PAN, REST_POSE, ROLL, SIMULATOR, STUDIO_STYLE, WRIST, TemporaryDisk, make_folder,
    rest_of_pretend_servos, simulate, wave_samples, write_recording,
)
from test_traced import FrameLog

import play_on_arm
import stream_angles
import test_play_on_arm
import test_rehearse


def pose_at(samples, seconds: float) -> list[float]:
    first = samples[0][0]
    return min(samples, key=lambda sample: abs(sample[0] - first - seconds))[1]


def playback_on_screen(check, root, port):
    moves = wave_samples(20)
    folder = make_folder(root, "playback", {"other": wave_samples(4), "wave": moves})
    whole = 20 - 1 / 120
    speed = lambda name: ["click-on Speed", f"click-on {name}"]
    run = simulate(folder, port, [
        *PICK_ARM, "wait 0.1", "state before",
        *play_recording("wave"), "state given",
        "click-on Undo", "wait 0.1", "state not_given",
        *play_recording("wave"), "untick Physics", "click-on Real arm", "wait 0.1", "tick Move the real arm",
        "state ticked",
        "untick Move the real arm", "click-on Real arm", "wait 0.1", "state unticked",
        *speed("2×"), "click-on Loop", "wait 0.1", "state settings",
        *speed("1×"), "click-on Loop", "wait 0.1", "state set_back",
        "key space", "wait 1.6", "state playing",
        "wait 0.8", "click-on Hold still", "wait 0.1", "state changed",
        "click-on Undo", "wait 0.1", "state changed_back",
        "key space", "wait 1.6", "key space", "wait 0.6", "state paused",
        "wait 0.6", "state still_paused",
        "seek 0.5", "wait 0.4", "state sought_paused",
        "click-on Play physics", "wait 0.6", "state resumed",
        *speed("2×"), "wait 0.4", "state fast_from",
        "wait 1.0", "state fast_to",
        *speed("¼×"), "wait 0.4", "state slow_from",
        "wait 1.0", "state slow_to",
        *speed("1×"), "seek 0.9", "wait 0.4", "state sought",
        "click-on Loop", "wait 2.2", "state looped",
        "click-on Loop", "seek 0.97", "wait 1.6", "state ended",
        "click-on Play physics", "wait 0.8", "state again",
        "click-on View", "wait 0.1", "state elsewhere",
        "click-on Reset", "wait 0.3", "state stopped",
        "wait 0.3", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    at, total = (lambda state: number(state, "jobs_at")), (lambda state: number(state, "jobs_total"))
    given = run["given"]
    check.equal(
        "a click on a recording in the arm's Properties gives it to the arm",
        (run["before"]["jobs"], given["jobs"]),
        ("SO-101:hold_still:", "SO-101:recording:wave"),
    )
    check(
        "... which the Explorer says",
        menu_says(given, "wave") and menu_says(run["before"], "Holds still"),
        menu_texts(given),
    )
    check.equal(
        "... in place of the sliders",
        labels_in_section(given, "Move"),
        ARM_LABELS_WITH_A_RECORDING.replace("|RECORDINGS|", "|wave|other|").split("|"),
    )
    check.equal("... and which is a step to undo", run["not_given"]["jobs"], run["before"]["jobs"])
    check.equal("... with the real arm not ticked", given["with_real_arm"], "0")
    check(
        "ticked or not, there is the same to press",
        (
            run["ticked"]["with_real_arm"] == "1"
            and labels_in_section(run["ticked"], "Move") == labels_in_section(run["unticked"], "Move")
        ),
        labels_in_section(run["ticked"], "Move"),
    )
    check(
        "speed and loop can be set before playing",
        (
            run["settings"]["time_speed"],
            run["settings"]["loops"],
            run["set_back"]["time_speed"],
            run["set_back"]["loops"],
        ) == ("2", "SO-101", "1", ""),
        (run["settings"]["time_speed"], run["settings"]["loops"]),
    )

    playing = run["playing"]
    check.equal(
        "Space plays it on screen",
        (playing["jobs_going"], playing["source"], playing["physics"]),
        ("1", "None", "off"),
    )
    check("the chip says so, with the time", playing["following"].startswith("Playing 1."), playing["following"])
    check(
        "while it plays one can pause it, and there is its time in the scene",
        (
            "Pause physics" in controls(playing)
            and "Play physics" not in controls(playing)
            and window_says(playing, "0:19")
        ),
        playing["controls"],
    )
    check.near("it knows how long the recording is", total(playing), whole, 0.02)
    ago = difference(run["set_back"], playing) - 0.05
    check(
        "about a second and a half in, it is about that far through",
        0.9 < at(playing) <= ago + 0.05,
        f"at {at(playing)} s, {ago:.2f} s after the key",
    )
    check(
        "the arm on screen has left rest",
        largest_difference(numbers(playing, "chosen_pose"), REST_POSE) > 0.05,
        playing["chosen_pose"],
    )
    for name in ("playing", "paused", "sought_paused", "sought"):
        apart = largest_difference(numbers(run[name], "chosen_pose"), pose_at(moves, at(run[name])))
        check(f"{name}: the arm is where the recording has it by then", apart < math.radians(1.5), degrees(apart))
    check(
        "what the arm does can be changed while it plays: that resets it first",
        (
            (run["changed"]["jobs"], run["changed"]["jobs_on"]) == ("SO-101:hold_still:", "0")
            and all_close(numbers(run["changed"], "chosen_pose"), REST_POSE, 1e-3)
        ),
        (run["changed"]["jobs"], run["changed"]["jobs_on"]),
    )
    check.equal("... and is one step to undo", run["changed_back"]["jobs"], given["jobs"])

    paused, still = run["paused"], run["still_paused"]
    check(
        "Space pauses",
        paused["jobs_going"] == "0" and paused["following"].startswith("Paused "),
        (paused["jobs_going"], paused["following"]),
    )
    check(
        "the button becomes Play",
        "Play physics" in controls(paused) and "Pause physics" not in controls(paused),
        paused["controls"],
    )
    check(
        "paused, it stays where it is",
        (paused["jobs_at"], paused["chosen_pose"]) == (still["jobs_at"], still["chosen_pose"]),
        (paused["jobs_at"], still["jobs_at"]),
    )
    sought = run["sought_paused"]
    check.near("dragging the bar while paused moves to that place", at(sought), 0.5 * whole, 0.15)
    check(
        "... and shows that pose, and goes no further",
        sought["jobs_going"] == "0" and sought["chosen_pose"] != still["chosen_pose"],
        sought["jobs_going"],
    )
    ago, moved = difference(sought, run["resumed"]), difference(sought, run["resumed"], "jobs_at")
    check(
        "Play carries on from there",
        run["resumed"]["jobs_going"] == "1" and 0.2 < moved < ago + 0.05,
        f"{moved:.2f} s further, {ago:.2f} s after the click",
    )
    for speed_now, first, last, low, high in (
        (2, "fast_from", "fast_to", 1.6, 2.4),
        (0.25, "slow_from", "slow_to", 0.18, 0.32),
    ):
        moved, took = difference(run[first], run[last], "jobs_at"), difference(run[first], run[last])
        check(
            f"at {speed_now}x it covers about {speed_now} seconds a second",
            low < moved / took < high,
            f"{moved:.2f} s of recording in {took:.2f} s, which is {moved / took:.2f}",
        )
    ago, moved = difference(run["slow_to"], run["sought"]), at(run["sought"]) - 0.9 * whole
    check(
        "dragging the bar while playing jumps there",
        0.05 < moved < ago + 0.05,
        f"{moved:.2f} s past the place, {ago:.2f} s after the drag",
    )
    looped = run["looped"]
    check(
        "with Loop on it starts again after the end",
        looped["jobs_going"] == "1" and at(looped) < 3,
        looped["jobs_at"],
    )
    ended = run["ended"]
    check(
        "without Loop it ends by itself",
        ended["jobs_going"] == "0" and abs(at(ended) - whole) < 0.02,
        (ended["jobs_going"], ended["jobs_at"]),
    )
    check(
        "... with the arm on screen where the recording ends, at rest",
        largest_difference(numbers(ended, "chosen_pose"), moves[-1][1]) < 0.01,
        ended["chosen_pose"],
    )
    check("... and Play again in place of Pause", "Play physics" in controls(ended), ended["controls"])
    check(
        "Play plays it again, from its start",
        run["again"]["jobs_going"] == "1" and at(run["again"]) < 2,
        (run["again"]["jobs_going"], run["again"]["jobs_at"]),
    )
    check(
        "it goes on on another page, where one can stop it as well",
        run["elsewhere"]["jobs_going"] == "1" and {"Pause physics", "Reset"} <= set(controls(run["elsewhere"])),
        run["elsewhere"]["controls"],
    )
    check(
        "Reset stops it, with the arm where it stood",
        (
            run["stopped"]["jobs_on"] == "0"
            and all_close(numbers(run["stopped"], "chosen_pose"), numbers(run["before"], "chosen_pose"), 1e-9)
        ),
        run["stopped"]["chosen_pose"],
    )


def rename_and_delete(check, root, port):
    (root / "names").mkdir()
    with TemporaryDisk(root / "names") as disk:
        check_renamed_and_deleted(
            check,
            make_folder(disk.place, "names", {
                "gone": wave_samples(4),
                "beta": wave_samples(4),
                "alpha": wave_samples(4),
            }),
            port,
        )
        check.equal("what was deleted is in the Trash", disk.in_trash(), ["delta.txt", "gone.txt"])


def check_renamed_and_deleted(check, folder, port):
    run = simulate(folder, port, [
        "wait 0.2", "click-on alpha", "click-on Rename", "state renaming",
        "type gamma", "key enter", "wait 0.4", "state renamed",
        "click-on Rename", "type beta", "key enter", "state taken", "click-on Cancel", "state cancelled",
        "click-on Rename", "type <", "key enter", "state empty", "click-on Cancel",
        "click-on Rename", "type zzz", "state typing", "key esc", "state escaped",
        "click-on Rename", "type abc{{Z", "state selected_typed", "type <", "type bc[Q", "state inserted",
        "type ^a/b!c d-e_f", "state filtered",
        "type ^abcdefghijklmnopqrstuvwxyz0123", "state capped",
        "type ^delta", "click-on Save name", "wait 0.4", "state saved_by_button",
        "key delete", "state asks", "key esc", "state kept",
        "click-on Delete recording", "state asks_again", "click-on Cancel", "state kept_again",
        "key delete", "key enter", "wait 0.4", "state deleted",
        "click-on gone", "click-on Delete recording", "click-on Delete", "wait 0.4", "state deleted_by_button",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    renaming = run["renaming"]
    check.equal("Rename gives the name box the keyboard", renaming["editing"], "1")
    check(
        "... with Save name and Cancel under it",
        {"Save name", "Cancel"} <= set(labels_in_section(renaming, "Recordings of this world")),
        renaming["controls"],
    )
    renamed = run["renamed"]
    check.equal("Rename selects the whole name, so typing replaces it, and Enter saves", renamed["chosen"], "gamma")
    check.equal("... and says so", renamed["status"], "Renamed alpha to gamma.")
    check(
        "... and the list has the new name",
        "gamma:" in renamed["recordings"] and "alpha:" not in renamed["recordings"],
        renamed["recordings"],
    )
    check("... and the name box is gone", "Save name" not in controls(renamed), renamed["controls"])
    taken = run["taken"]
    check(
        "a name that is taken is refused, in amber",
        (
            taken["status"] == "There is already a recording called beta. Pick another name."
            and taken["status_is_warning"] == "1"
        ),
        taken["status"],
    )
    check.equal("... and nothing is renamed", taken["chosen"], "gamma")
    check(
        "Cancel leaves the old name",
        run["cancelled"]["chosen"] == "gamma" and "Save name" not in controls(run["cancelled"]),
        run["cancelled"]["chosen"],
    )
    check(
        "an empty name is refused",
        run["empty"]["status"] == "A recording needs a name." and run["empty"]["status_is_warning"] == "1",
        run["empty"]["status"],
    )
    check.equal(
        "while a name is typed it is in the box",
        (run["typing"]["name_typed"], run["typing"]["editing"]),
        ("zzz", "1"),
    )
    check.equal(
        "Esc leaves the old name and the box, and does not quit",
        (run["escaped"]["chosen"], run["escaped"]["editing"]),
        ("gamma", "0"),
    )
    check.equal(
        "typing over a selection made with Shift and the arrow replaces it",
        run["selected_typed"]["name_typed"],
        "aZ",
    )
    check.equal("Backspace, then typing in the middle after an arrow key", run["inserted"]["name_typed"], "abQc")
    check.equal("only letters, digits, spaces, - and _ go in", run["filtered"]["name_typed"], "abc d-e_f")
    check.equal("a name stops at 22 characters", run["capped"]["name_typed"], "abcdefghijklmnopqrstuv")
    check(
        "Save name saves as Enter does",
        run["saved_by_button"]["chosen"] == "delta" and run["saved_by_button"]["status"] == "Renamed gamma to delta.",
        run["saved_by_button"]["status"],
    )

    asks = run["asks"]
    check(
        "the Delete key asks first, in amber",
        (
            asks["page"] == "ConfirmDelete"
            and asks["status"] == "Delete the recording delta? It goes into the Trash, so you can get it back."
            and asks["status_is_warning"] == "1"
        ),
        (asks["page"], asks["status"]),
    )
    check.equal("the question offers Delete and Cancel", asks["controls"], labels_with_rail("Delete|Cancel"))
    check(
        "Esc keeps the recording, and does not quit",
        run["kept"]["page"] == "Main" and "delta:" in run["kept"]["recordings"],
        (run["kept"]["page"], run["kept"]["recordings"]),
    )
    check.equal("the Delete button asks too", run["asks_again"]["page"], "ConfirmDelete")
    check(
        "Cancel keeps the recording",
        run["kept_again"]["page"] == "Main" and "delta:" in run["kept_again"]["recordings"],
        run["kept_again"]["recordings"],
    )
    deleted = run["deleted"]
    check.equal(
        "Enter deletes it and goes back to the list",
        (deleted["page"], deleted["status"]),
        ("Main", "Deleted delta."),
    )
    check("... and it is gone from the list", "delta:" not in deleted["recordings"], deleted["recordings"])
    by_button = run["deleted_by_button"]
    check(
        "the two Delete buttons delete as well",
        by_button["status"] == "Deleted gone." and by_button["recordings"].split(":")[0] == "beta",
        by_button["recordings"],
    )
    check.equal("on disk: one renamed twice and deleted, one deleted, one untouched", run.recordings(), ["beta"])


def long_list(check, root, port):
    names = [f"r{n:02d}" for n in range(1, 18)]
    folder = make_folder(root, "list", {name: wave_samples(4) for name in names})
    look = lambda where: [
        f"state top{where}",
        "scroll -3", f"state down_three{where}",
        "scroll -50", f"state bottom{where}",
        "scroll 1", f"state up_one{where}",
        "scroll 50", f"state top_again{where}",
        "scroll -50", "click-on r01", "wait 0.1", f"state picked{where}",
    ]
    run = simulate(folder, port, [
        "wait 0.2", *look(""), *PICK_ARM, "click-on Recording", "wait 0.1", *look("_of_arm"), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)

    def shown(state):
        return [label for label in controls(state) if label.startswith("r") and label[1:].isdigit()]

    check("all seventeen are known", run["top"]["recordings"].count("|") == 16, run["top"]["recordings"])
    for where, what in (("", "on Home"), ("_of_arm", "for the arm")):
        check.equal(f"{what}: three show, the newest first", shown(run["top" + where]), names[:-4:-1])
        check(
            f"{what}: scrolling down three shows the next three",
            shown(run["down_three" + where]) == names[-4:-7:-1] and run["down_three" + where]["first_shown"] == "3",
            shown(run["down_three" + where]),
        )
        check.equal(f"{what}: it does not scroll past the end", shown(run["bottom" + where]), names[2::-1])
        check.equal(f"{what}: scrolling up one comes back by one", run["up_one" + where]["first_shown"], "13")
        check.equal(f"{what}: it does not scroll past the top", run["top_again" + where]["first_shown"], "0")
    check.equal("a recording scrolled into view can be picked", run["picked"]["chosen"], "r01")
    check.equal("... and given to the arm", run["picked_of_arm"]["jobs"], "SO-101:recording:r01")


def call_off_before_the_recorder_has_loaded(check, root, port):
    folder = make_folder(root, "loads-slowly", {})
    recorder = folder / "streamer" / "record.py"
    first_line, rest = recorder.read_text().split("\n", 1)
    life = folder / "life.txt"
    recorder.write_text(
        f"{first_line}\nimport time\ndef note(what): open({str(life)!r}, 'a').write(f'{{what}} {{time.time()}}\\n')\n"
        f"try: note('began'); time.sleep(60)\nfinally: note('ended')\n{rest}"
    )
    ways = {"Cancel": "click-on Cancel", "Esc": "key esc"}
    run = simulate(folder, port, [
        *OPEN_REAL_ARM_SECTION,
        *(
            step
            for name, call_off in ways.items()
            for step in ("click-on Record by hand", "wait 0.5", f"state counting_{name}", call_off, "wait 0.1", f"state after_{name}")
        ),
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name in ways:
        counting, after = run[f"counting_{name}"], run[f"after_{name}"]
        check.equal(f"{name}: no sample has come yet", (counting["source"], counting["samples_received"]), ("Record", "0"))
        check.equal(
            f"{name}: it is called off, which is no mistake",
            (after["source"], after["countdown_left"], after["status"], after["status_is_warning"]),
            ("None", "0", "Cancelled. Nothing was recorded.", "0"),
        )
    check.equal("nothing was recorded", run.recordings(), [])
    notes = [(what, float(when)) for what, when in (line.split() for line in life.read_text().splitlines())] if life.exists() else []
    looked = [written_at(folder, f"after_{name}") for name in ways]
    lives = [next((i for i, look in enumerate(looked) if when < look), len(looked)) for _, when in notes]
    check(
        "... and each recorder that had begun had ended by then",
        [what for what, _ in notes] == ["began", "ended"] * (len(notes) // 2) and lives[::2] == lives[1::2] and len(looked) not in lives,
        (notes, looked),
    )


MOST_A_PICTURE_LAGS = 0.6


def record_by_hand(check, root, port):
    folder = make_folder(root, "by_hand", {"wave": wave_samples(4)})
    recordings = folder / "streamer" / "recordings"
    run = simulate(folder, port, [
        *OPEN_REAL_ARM_SECTION, "state section",
        "click-on Record by hand", "wait 0.6", "state counting",
        WAIT_FOR_ARM_SCRIPT, "state first_sample", "wait 0.8", "state counting_on",
        "wait-for rec_live 1 20", "wait 0.3", "state live",
        "wait 1.5", "state live_on",
        "key space", "wait-for source None 0.7", "state saved",
        "click-on Record by hand", "wait 0.8", "state second",
        "click-on Cancel", "wait 0.8", "state cancelled",
        "click-on Record by hand", "wait 0.8", "state counting_again",
        "key esc", "wait 0.8", "state escaped",
        "click-on Record by hand", "wait-for rec_live 1 20", "wait 1", "click-on Stop and save (Space)",
        "wait-for source None 0.7", "state saved_by_button",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    counting = run["counting"]
    ago = difference(run["section"], counting) - 0.05
    check(
        "Record by hand begins a count from three",
        3 - ago - 0.05 < number(counting, "countdown_left") < 2.5,
        f"{counting['countdown_left']} s left, {ago:.2f} s after the click",
    )
    check.equal(
        "the message box counts with it, and says the name it takes",
        counting["status"],
        "Recording take-01 starts in 3. Get your hands on the arm; nothing is saved until the count reaches zero.",
    )
    check.equal("the chip says it is getting ready", counting["following"], "Getting ready: take-01")
    check(
        "the only thing to start or stop is Cancel, and the bar is away",
        controls(counting)[0] == "Cancel" and not set(PHYSICS_BAR_LABELS.split("|")) & set(controls(counting)),
        counting["controls"],
    )
    check.equal("it does not count as recording yet", counting["rec_live"], "0")
    on = run["counting_on"]
    came = difference(run["first_sample"], on, "samples_received")
    check(
        "during the count the screen already follows the arm",
        number(on, "countdown_left") > 0 and came > 80 * difference(run["first_sample"], on),
        f"{came:.0f} samples in {difference(run['first_sample'], on):.2f} s, {on['countdown_left']} s before zero",
    )
    live = run["live"]
    check(
        "at zero it is recording",
        live["rec_live"] == "1" and live["countdown_left"] == "0",
        (live["rec_live"], live["countdown_left"]),
    )
    check("... and the samples go on arriving", number(run["live_on"], "samples_per_second") > 80, run["live_on"]["samples_per_second"])
    check(
        "the chip and the message box say so",
        live["following"] == "Recording take-01" and live["status"].startswith("Recording take-01, 0:0"),
        (live["following"], live["status"]),
    )
    check(
        "the only thing to start or stop is Stop and save",
        controls(live)[0] == "Stop and save (Space)" and stop_buttons(live) == ["Stop and save (Space)"],
        live["controls"],
    )
    check.near(
        "the clock runs",
        difference(live, run["live_on"], "rec_seconds"),
        difference(live, run["live_on"]),
        0.001,
    )
    saved = run["saved"]
    check.equal("Space stops it", saved["source"], "None")
    check(
        "the message box says it stopped and what was saved",
        saved["status"].startswith("Recording stopped. Saved take-01, 0:0") and saved["status"].endswith(" long."),
        saved["status"],
    )
    check(
        "... and so does the view, for a moment",
        saved["toast"].startswith("Stopped: saved take-01 (0:0"),
        saved["toast"],
    )
    check("the new recording heads the list", saved["recordings"].startswith("take-01:"), saved["recordings"])
    samples = samples_in_file(recordings / "take-01.txt")
    if not check("it has samples", len(samples) > 1, len(samples)): return
    first, last = samples[0][1], samples[-1][1]
    zero = written_at(folder, "counting") + number(counting, "countdown_left")
    check(
        "it begins when the count reaches zero, with nothing from the three seconds before",
        abs(first - zero) < MOST_A_PICTURE_LAGS,
        f"{first - zero:.2f} s after zero",
    )
    check(
        "... and ends when Space is pressed",
        0 < last - written_at(folder, "live_on") < 0.25 + MOST_A_PICTURE_LAGS,
        f"{last - written_at(folder, 'live_on'):.2f} s after the last look, and Space 0.25 s after it",
    )
    length = float(saved["recordings"].split("|")[0].split(":")[1])
    pressed = number(run["live_on"], "time") + 0.25 - number(live, "time") + number(live, "rec_seconds")
    check(
        "it is as long as the time from zero to Space",
        pressed - 0.35 < length < pressed + 0.3,
        f"{length:.2f} s, and Space {pressed:.2f} s after zero",
    )
    check(
        "the file's samples are numbered from 0",
        [seq for seq, _ in samples] == list(range(len(samples))),
        len(samples),
    )
    check(
        "... at the recorder's hundred a second",
        abs(len(samples) / max(length, 0.1) - 100) < 8,
        f"{len(samples)} samples in {length:.2f} s",
    )

    check.equal("the next one takes the next free name", run["second"]["following"], "Getting ready: take-02")
    cancelled = run["cancelled"]
    check.equal("Cancel during the count stops it", (cancelled["source"], cancelled["countdown_left"]), ("None", "0"))
    check(
        "... saying nothing was recorded",
        cancelled["status"] == "Cancelled. Nothing was recorded." and cancelled["status_is_warning"] == "0",
        cancelled["status"],
    )
    check(
        "it can be started again",
        number(run["counting_again"], "countdown_left") > 1.5 and run["counting_again"]["source"] == "Record",
        run["counting_again"]["countdown_left"],
    )
    escaped = run["escaped"]
    check.equal(
        "Esc during the count calls it off, and does not quit",
        (escaped["source"], escaped["status"]),
        ("None", "Cancelled. Nothing was recorded."),
    )
    by_button = run["saved_by_button"]
    check(
        "the Stop and save button stops it as Space does",
        by_button["status"].startswith("Recording stopped. Saved take-02, 0:0"),
        by_button["status"],
    )
    check.equal(
        "on disk: the two that were stopped, and neither that was called off",
        run.recordings(),
        ["take-01", "take-02", "wave"],
    )


def samples_in_file(path: pathlib.Path) -> list[tuple[int, float]]:
    if not path.exists():
        return []
    rows = [line.split() for line in path.read_text().splitlines() if line and not line.startswith("#")]
    return [(int(row[0]), float(row[1])) for row in rows]


def record_with_sliders(check, root, port):
    folder = make_folder(root, "by_sliders", {"wave": wave_samples(4)})
    run = simulate(folder, port, [
        *PICK_ARM, "wait 0.1", "untick Physics", "click-on Sliders", "wait 0.1", "state ready",
        "click-on Record the world", "wait 0.6", "state live",
        "slide Elbow 0.3", "wait 2.5", "state elbow_moving",
        *WAIT_UNTIL_ARM_ARRIVES, "state elbow_there",
        "slide Gripper 1", "slide Wrist roll 0.3", *WAIT_UNTIL_ARM_ARRIVES, "state two_more",
        "dragball -40 -110", "wait 0.8", "state dragging",
        WAIT_UNTIL_BALL_LET_GO, *WAIT_UNTIL_ARM_ARRIVES, "state dragged",
        "dragball 80 600", "wait 0.3", WAIT_UNTIL_BALL_LET_GO, *WAIT_UNTIL_ARM_ARRIVES, "state pushed_down",
        "click-on Back to rest", *WAIT_UNTIL_ARM_ARRIVES, "state rested",
        "key space", "wait 0.6", "state saved",
        "quit",
    ], [*STUDIO_STYLE, "--frame-log", folder / "frames.csv"], timeout=150)
    check.ran_clean(run)
    live = run["live"]
    check(
        "Record begins at once, with the next free name",
        live["world_is_recorded"] == "take-01" and live["following"] == "Recording take-01",
        (live["world_is_recorded"], live["following"]),
    )
    check.equal(
        "... with the sliders and the ball, and the real arm left alone",
        (live["source"], live["have_ranges"], live["ik_shown"], live["motors_on"]),
        ("None", "1", "1", "0"),
    )
    check(
        "... and Stop and save in the place of Play",
        "Stop and save the world" in controls(live) and "Play physics" not in controls(live),
        live["controls"],
    )
    check(
        "the arm on screen starts at rest",
        largest_difference(numbers(live, "led_pose"), REST_POSE) < 1e-4,
        live["led_pose"],
    )
    check("the ball sits at the gripper", number(live, "ik_miss") == 0, live["ik_miss"])
    low, high = numbers(live, "slider_low"), numbers(live, "slider_high")
    wanted = low[ELBOW] + 0.3 * (high[ELBOW] - low[ELBOW])
    moving, there = run["elbow_moving"], run["elbow_there"]
    check.near("a slider sets the pose asked for", numbers(moving, "slider_goal")[ELBOW], wanted, 1e-6)
    gone = degrees(abs(numbers(moving, "led_pose")[ELBOW] - REST_POSE[ELBOW]))
    took = FrameLog(folder / "frames.csv").seconds_the_arm_had(live, moving)
    top_speed, acceleration = 40, 60
    farthest = top_speed * took - top_speed ** 2 / (2 * acceleration)
    check(
        "the arm heads there at no more than 40 degrees a second",
        0.56 * farthest < gone < farthest + 1,
        f"{gone:.1f} degrees in {took:.2f} s, in which it can go {farthest:.1f}",
    )
    check.near("... and arrives", numbers(there, "led_pose")[ELBOW], wanted, 1e-6)
    check(
        "only the elbow moved",
        all(
            abs(numbers(there, "led_pose")[k] - numbers(live, "led_pose")[k]) < 1e-9
            for k in (PAN, LIFT, WRIST, ROLL, GRIPPER)
        ),
        there["led_pose"],
    )
    more = numbers(run["two_more"], "led_pose")
    check.near("two sliders moved together both arrive: the gripper", more[GRIPPER], high[GRIPPER], 1e-6)
    check.near("... and the wrist roll", more[ROLL], low[ROLL] + 0.3 * (high[ROLL] - low[ROLL]), 1e-6)
    dragging, dragged = run["dragging"], run["dragged"]
    check.equal("the ball can be picked up and dragged", dragging["ik_grabbed"], "1")
    check.equal("letting go lets go", dragged["ik_grabbed"], "0")
    turned = [
        degrees(abs(a - b))
        for a, b in zip(numbers(dragged, "slider_goal"), numbers(run["two_more"], "slider_goal"))
    ]
    check(
        "dragging the ball changes the sliders of the joints the solver turns",
        sum(1 for k in (PAN, LIFT, ELBOW, WRIST) if turned[k] > 1) >= 2,
        [round(v) for v in turned],
    )
    check(
        "... and leaves the wrist roll and the gripper alone",
        turned[ROLL] < 1e-6 and turned[GRIPPER] < 1e-6,
        turned[4:],
    )
    check(
        "the arm ends up at the pose the solver found",
        largest_difference(numbers(dragged, "led_pose"), numbers(dragged, "slider_goal")) < 1e-6,
        dragged["led_pose"],
    )
    for name in ("live", "elbow_moving", "elbow_there", "two_more", "dragging", "dragged", "pushed_down"):
        check(
            f"{name}: the arm on screen is not in the table",
            number(run[name], "arm_depth") <= 2e-4,
            f"{number(run[name], 'arm_depth') * 1000:.2f} mm",
        )
        check(
            f"{name}: ... nor in itself",
            number(run[name], "self_depth") <= 0,
            f"{number(run[name], 'self_depth') * 1000:.2f} mm",
        )
    check(
        "Back to rest takes it there",
        largest_difference(numbers(run["rested"], "led_pose"), REST_POSE) < 1e-3,
        run["rested"]["led_pose"],
    )
    saved = run["saved"]
    check(
        "Space stops it, and what was saved is said",
        saved["world_is_recorded"] == "" and re.fullmatch(r"Saved take-01, 0:\d\d long\.", saved["status"]),
        saved["status"],
    )
    check.equal("... and it is the one that is chosen on Home", saved["chosen"], "take-01")

    path = folder / "streamer" / "recordings" / "take-01.txt"
    timed_poses = stream_angles.load_session(path)
    poses = [values for _, values in timed_poses]
    check("the file starts at rest", largest_difference(poses[0], REST_POSE) < 1e-4, poses[0])
    check("the file ends at rest", largest_difference(poses[-1], REST_POSE) < 1e-3, poses[-1])
    check(
        "play_on_arm.py would accept where it starts",
        play_on_arm.at_rest(play_on_arm.to_ticks(poses[0], test_play_on_arm.CAL), test_play_on_arm.CAL),
        "",
    )
    check(
        "there is a sample every 10 ms",
        all(abs(b - a - 0.01) < 1e-4 for (a, _), (b, _) in zip(timed_poses, timed_poses[1:])),
        len(timed_poses),
    )
    turns = [[*map(degrees, pose[:5]), 122 * pose[5]] for pose in poses]
    steps = [[abs(b - a) for a, b in zip(before, after)] for before, after in zip(turns, turns[1:])]
    degrees_in_one_slow_picture = 40 / 30
    ahead = [0.0] * 6
    furthest_ahead = 0.0
    for step in steps:
        ahead = [max(0, before) + way - 0.4 for before, way in zip(ahead, step)]
        furthest_ahead = max(furthest_ahead, *ahead)
    check(
        "in no stretch, short or long, does a joint turn more than 40 degrees a second allow",
        furthest_ahead <= degrees_in_one_slow_picture,
        f"{furthest_ahead:.2f} degrees more",
    )
    check(
        "... and none jumps from one sample to the next",
        max(map(max, steps)) <= 0.85,
        f"{max(map(max, steps)):.3f} degrees",
    )
    check(
        "the gripper opened all the way",
        abs(max(pose[GRIPPER] for pose in poses) - 1) < 0.01,
        max(pose[GRIPPER] for pose in poses),
    )
    furthest = max(degrees(abs(pose[k] - REST_POSE[k])) for pose in poses for k in range(5))
    check("it holds real motion", furthest > 60, f"{furthest:.0f} degrees from rest at most")
    checked = subprocess.run([str(SIMULATOR), "--check-table", str(path)], capture_output=True, text=True)
    check(
        "the whole file keeps the arm out of the table",
        checked.returncode == 0 and "stays clear of the table" in checked.stdout,
        checked.stdout.strip().split(": ")[-1],
    )
    checked = subprocess.run([str(SIMULATOR), "--check-self", str(path)], capture_output=True, text=True)
    check(
        "... and out of itself",
        checked.returncode == 0 and "stays clear of itself" in checked.stdout,
        checked.stdout.strip().split(": ")[-1],
    )

    run = simulate(folder, port, [
        *PICK_ARM, "click-on Recording", "click-on take-01", "wait 0.1", "click-on Real arm", "wait 0.1",
        "tick Move the real arm", "click-on Play physics", "wait 0.1", "state asked",
        "click-on Switch the motors on and play", WAIT_FOR_ARM_SCRIPT, "wait 5", "state playing",
        "click-on Stop: back to rest", "wait-for motors_on 0 30", "wait 0.2", "state stopped",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "the (pretend) real arm can play it, after the question",
        (
            (run["asked"]["page"], run["asked"]["motors_on"]) == ("ConfirmArmPlayback", "0")
            and (run["playing"]["source"], run["playing"]["motors_on"]) == ("ArmPlayback", "1")
        ),
        (run["asked"]["page"], run["playing"]["source"], run["playing"]["status"]),
    )
    check(
        "... and moves",
        largest_difference(numbers(run["playing"], "last_sample"), rest_of_pretend_servos()) > 0.05,
        run["playing"]["last_sample"],
    )


def as_the_real_arm_beside_the_motors(check, root, port):
    folder = make_folder(root, "beside-the-motors", {"wave": wave_samples(8)})
    run = simulate(folder, port, [
        *OPEN_REAL_ARM_SECTION, "tick Move the real arm", *play_recording("wave"), "click-on As the real arm", "untick Physics",
        "key space", "wait 1", "state asks", "click-on Cancel", "wait 0.5", "state cancelled",
        "click-on Record the world", "wait 1.5", "state records_the_world",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    told = lambda name: (run[name]["page"], run[name]["source"], run[name]["jobs_going"], run[name]["with_real_arm"])
    check.equal("with Move the real arm on, Play asks first, and nothing plays yet", told("asks"), ("ConfirmArmPlayback", "None", "0", "1"))
    check.equal("... and after Cancel neither arm moves", told("cancelled"), ("Main", "None", "0", "1"))
    check.equal("while the world is recorded the move plays on screen only", told("records_the_world"), ("Main", "None", "1", "1"))
    check("... with the way there and back of the real arm", number(run["records_the_world"], "jobs_total") > 8.2, run["records_the_world"]["jobs_total"])
    check(
        "no motor is ever switched on, and no program for the real arm starts",
        all(state["motors_on"] == "0" for state in run.states.values()) and "[arm]" not in run.out,
        run.out[-400:],
    )


def build_and_recordings(check, root, port):
    folder = make_folder(root, "build-recordings", {"low": wave_samples(8)})
    small = set_table(**SMALL_TABLE)
    lower_it = [
        *PICK_ARM, "wait-for have_ranges 1 10", "slide Elbow 0.5", *WAIT_UNTIL_ARM_ARRIVES, "slide Shoulder lift 0.9",
        *WAIT_UNTIL_ARM_ARRIVES,
    ]
    run = simulate(folder, port, [*small, *lower_it, "state lowered", "quit"], STUDIO_STYLE)
    check.ran_clean(run)
    low, goal = numbers(run["lowered"], "chosen_pose"), numbers(run["lowered"], "slider_goal")
    check("the arm got down to where the sliders sent it", largest_difference(low, goal) < 0.02, (low, goal))
    write_recording(folder / "streamer" / "recordings" / "low.txt", [(n / 100, low) for n in range(1500)])
    run = simulate(folder, port, [
        *small, *OPEN_REAL_ARM_SECTION, "tick Move the real arm", *play_recording("low"), "wait-for looks_for_stop 0 60",
        "click-on Play physics", "wait 0.1", "state asked_small",
        "click-on Cancel", "click-on table", *type_in("Part width", "60"), *type_in("Part depth", "60"), *PICK_ARM,
        "wait 0.5", "wait-for looks_for_stop 0 60", "click-on Play physics", "wait 0.1", "state asked_wide",
        "click-on Cancel", "untick Move the real arm", "untick Physics", "click-on Play physics", "wait 2.5",
        "state plays_wide",
        "click-on World", "wait 0.1", "state on_world",
        "click-on Reset", "click-on Home", *small, "click-on Play physics", "wait 2.5", "state plays_small",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    usual_question = re.escape(
        "This switches the real arm's motors on, and the arm goes stiff. If it is not folded at rest it folds itself "
        "there first. Keep your hands clear. Then it plays low."
    )
    check(
        "beside a small table a low recording asks as ever",
        re.fullmatch(usual_question, run["asked_small"]["status"]),
        run["asked_small"]["status"],
    )
    check(
        "with a wide table the question says that the arm goes into it, and then where the table would stop the real arm",
        re.fullmatch(
            r"In this recording the arm goes \d+\.\d cm into the table of this world\. "
            r"The real arm would stop on its way to the start: [a-z ]+ is \d+ degrees behind its goal\. "
            r"How the real gripper holds a thing was never measured\. " + usual_question,
            run["asked_wide"]["status"],
        ),
        run["asked_wide"]["status"],
    )
    said = r"Here the arm is \d+\.\d cm inside the table of this world\."
    check(
        "... and so does the status while it plays on screen",
        re.match(said, run["plays_wide"]["status"]) and run["plays_wide"]["status_is_warning"] == "1",
        run["plays_wide"]["status"],
    )
    check("... on World as well", re.match(said, run["on_world"]["status"]), run["on_world"]["status"])
    check(
        "... until the table is small again",
        run["plays_small"]["jobs_going"] == "1" and "inside the table" not in run["plays_small"]["status"],
        (run["plays_small"]["status"], table_size_and_place(run["plays_small"])),
    )


def as_the_real_arm(check, root, port):
    grabbed = (
        "#w scene <part follows_arm=\"true\" joints_by=\"sliders\"/>\n"
        "#w tied 0 0\n#w made_by 0 0 grab\n"
    )
    folder = make_folder(root, "as-the-real-arm", {"flick": test_play_on_arm.recording(test_play_on_arm.REST, flick=True)})
    recordings = folder / "streamer" / "recordings"
    flick, by_grab = recordings / "flick.txt", recordings / "grabbed.txt"
    by_grab.write_text(flick.read_text() + grabbed)
    (recordings / "by helper.txt").write_text("# so101-angles v1\n" + grabbed.replace("#w made_by", "#w arm 0 0 helper\n#w made_by"))
    run = simulate(folder, port, [
        *PICK_ARM, *play_recording("flick"), "click-on Loop", "wait 0.1", "state loops",
        "click-on As the real arm", "wait 0.1", "state ticked",
        "click-on Undo", "wait 0.1", "state undone", "click-on As the real arm", "untick Physics",
        "key space", "wait 1", "state early", "wait 2", "state before_the_flick", "wait 2.2", "state flick_1",
        "wait 0.1", "state flick_2", "wait 0.1", "state flick_3", "wait 1", "state after_the_flick",
        *WAIT_UNTIL_RECORDING_ENDS, "state ended", "click-on Reset",
        "tick Physics", "wait 0.1", "state loose", "tick Anchored", "wait 0.1", "state anchored", "key space", "wait 1", "state with_physics",
        *WAIT_UNTIL_RECORDING_ENDS, "wait 0.5", "state ended_with_physics", "click-on Reset",
        *play_recording("grabbed"), "key space", "wait 0.5", "state refused",
        *play_recording("by helper"), "click-on Loop", "wait 0.1", "state loops_helper",
        "quit",
    ], STUDIO_STYLE, timeout=150)
    check.ran_clean(run)
    shown = lambda state: test_rehearse.in_degrees([float(word) for word in state["arm_poses"].removeprefix("SO-101:").split()])
    start = play_on_arm.to_ticks(numbers(run["loops"], "chosen_pose"), test_play_on_arm.CAL)
    # It says what Ctrl-C does, which only a main thread may, and takes the output of its whole process.
    with concurrent.futures.ProcessPoolExecutor(1) as alone:
        told = alone.submit(test_rehearse.told_by_the_real_program, flick, start, test_rehearse.PromptBus).result()
    goals = [test_rehearse.in_degrees(test_play_on_arm.angles(start)), *told]
    check.near("it lasts as long as the real arm takes, with its way there and back", number(run["early"], "jobs_total"), (len(goals) - 1) / 60, 0.02)
    moments = ["early", "before_the_flick", "flick_1", "flick_2", "flick_3", "after_the_flick"]
    off = {name: test_rehearse.farthest(shown(run[name]), goals[round(number(run[name], "jobs_at") * 60)]) for name in moments}
    check("without physics the arm on screen is at every moment where the real one is sent", max(off.values()) < 2.5, off)
    check.equal(
        "the tick ends Loop, as the real arm plays once, and is one step to undo",
        [(run[name]["as_real_arm"], run[name]["loops"]) for name in ("loops", "ticked", "undone")],
        [("", "SO-101"), ("SO-101", ""), ("", "SO-101")],
    )
    check.equal(
        "with physics a loose arm is said to need its clamp, and an anchored one or none with physics off is not",
        [any(text.words.startswith("The real arm is") for text in menu_texts(run[name])) for name in ("undone", "before_the_flick", "loose", "anchored")],
        [False, False, True, False],
    )
    check.equal("the moves of an arm on screen still loop", run["loops_helper"]["loops"], "SO-101")
    check.near("with physics it plays the same way there and back", number(run["with_physics"], "jobs_total"), (len(goals) - 1) / 60, 0.02)
    for name, within in (("ended", 0.1), ("ended_with_physics", 3)):
        at_the_end = test_rehearse.farthest(shown(run[name]), goals[-1])
        check(f"{name}: it is back at rest", at_the_end < within, at_the_end)
    check("the real arm gets nothing", all(state["motors_on"] == "0" for state in run.states.values()), "")
    refused = run["refused"]
    check(
        "what the real arm would refuse is not played, and it says why",
        "stays on the screen" in refused["status"] and test_rehearse.farthest(shown(refused), shown(run["loops"])) < 3,
        refused["status"],
    )
