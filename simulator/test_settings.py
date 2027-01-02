#!/usr/bin/env python3

import concurrent.futures
import itertools
import os
import pathlib
import random
import signal
import subprocess
import sys
import threading
import time

from menu_state import ShownText, check_tidy, controls, menu_says, menu_texts, number, numbers
from menu_steps import (
    ADD_BOX, OPEN_REAL_ARM_SECTION, RAIL_LABELS, SWITCH_MOTORS_ON, TICK_REAL_ARM, WAIT_UNTIL_ARM_ARRIVES,
    WAIT_UNTIL_ARM_SCRIPT_ENDS, WAIT_UNTIL_BALL_LET_GO, play_recording,
)
from simulator_run import SIMULATOR, STUDIO_STYLE, Run, chosen_scenarios, free_port, make_folder, run_in_turns, simulate
from test_lens import every_order_of_three
from test_play_arm import folder_that_tells, started
from test_wrist_camera import EXAMPLE_FILE

PLAIN, EXAMPLE = "Plain view", "innomaker U20CAM-1080P-S1"
QUALITY, BLUR, CAMERA = {"Traced": "traced", "Studio": "studio"}, {"Sharp": "0", "f/8": "1", "f/4": "2"}, {PLAIN: PLAIN, EXAMPLE: EXAMPLE}
USUAL, OTHER = ("traced", "0", PLAIN), ("studio", "2", EXAMPLE)
CANT_BE_USED = "can't be used"


def pick_camera(name: str) -> list[str]:
    return ["click-on Wrist camera", f"click-on {name}" + " (example)" * (name == EXAMPLE)]


PICK_THE_OTHERS = ["click-on Settings", "click-on Studio", "click-on f/4", *pick_camera(EXAMPLE), "wait 0.1"]


def look_of(state: dict) -> tuple:
    return state["style"], state["lens"], state["wrist_camera"]


def what_is_in(folder: pathlib.Path) -> dict:
    return {path.relative_to(folder).as_posix(): path.read_bytes() for path in folder.rglob("*") if path.is_file()}


def kept_for_the_next_start(check, root, port):
    folder = make_folder(root, "kept", {})
    settings = ["--settings", folder / "not there yet" / "settings"]
    first = simulate(folder, port, ["state at_first", *TICK_REAL_ARM, *PICK_THE_OTHERS, "state picked", "close"], settings)
    check.ran_clean(first)
    check.equal("without anything saved it starts as ever", look_of(first["at_first"]), USUAL)
    check.equal("a choice holds at once", look_of(first["picked"]), OTHER)
    check.equal("the switch was on", first["picked"]["with_real_arm"], "1")
    second = simulate(folder, port, ["state again", "click-on Settings", "click-on Traced", "state one_back", "close"], settings)
    check.ran_clean(second)
    check.equal("the next start has the quality, the blur and the wrist camera", look_of(second["again"]), OTHER)
    check.equal("... and the switch is off", second["again"]["with_real_arm"], "0")
    check("... with no word about it", CANT_BE_USED not in second["again"]["toast"] + second.err, second.err)
    before = what_is_in(folder)
    check.ran_clean(simulate(folder, port, [*TICK_REAL_ARM, "close"], settings))
    check.equal("turning the switch on writes nothing down", what_is_in(folder), before)
    third = simulate(folder, port, ["state last", "quit"], settings)
    check.equal("one that is changed leaves the others", look_of(third["last"]), ("traced", *OTHER[1:]))


def options_win(check, root, port):
    folder = make_folder(root, "options", {})
    settings = ["--settings", folder / "settings"]
    simulate(folder, port, [*PICK_THE_OTHERS, "quit"], settings)
    before = what_is_in(folder / "settings")
    run = simulate(folder, port, ["state start", "quit"], [*settings, "--style", "traced", "--wrist-camera", PLAIN])
    check.ran_clean(run)
    check.equal("an option wins over what is remembered", look_of(run["start"]), ("traced", "2", PLAIN))
    check.equal("... and doesn't overwrite it", what_is_in(folder / "settings"), before)
    run = simulate(folder, port, ["click-on Settings", "click-on Traced", "click-on Sharp", "quit"], [*settings, "--style", "traced"])
    run = simulate(folder, port, ["state after", "quit"], settings)
    check.equal("a click on what an option already chose keeps it too", look_of(run["after"]), ("traced", "0", EXAMPLE))


def damaged_ones_do_no_harm(check, root, port):
    def all_hold(what: bytes):
        return lambda place: [path.write_bytes(what) for path in place.iterdir()]

    def folders_instead(place):
        for path in list(place.iterdir()):
            path.unlink()
            (path / "inside").mkdir(parents=True)

    damages = {
        "empty": all_hold(b""),
        "not text": all_hold(bytes(range(256)) * 40),
        "from another version": all_hold(b'{"version": 7, "move_the_real_arm": true}\n'),
        "without an end": all_hold(b"studio" * 100_000),
        "more after the right word": lambda place: [path.write_bytes(path.read_bytes() + b"more\n") for path in place.iterdir()],
        "folders in their place": folders_instead,
    }
    seen_in_time = 0
    for name, damage in damages.items():
        folder = make_folder(root, name, {})
        place = folder / "settings"
        simulate(folder, port, [*PICK_THE_OTHERS, "quit"], ["--settings", place])
        damage(place)
        run = simulate(folder, port, ["state start", "quit"], ["--settings", place])
        check.ran_clean(run)
        check.equal(f"{name}: it starts as ever", (*look_of(run["start"]), run["start"]["with_real_arm"]), (*USUAL, "0"))
        said = [line for line in run.err.splitlines() if CANT_BE_USED in line]
        check(f"{name}: it says so in one line that names all three", len(said) == 1 and all(
            word in said[0] for word in ("picture quality", "blur", "wrist camera")), run.err)
        is_still_due = number(run["start"], "time") < 3.5
        seen_in_time += is_still_due
        check(f"{name}: ... and in the window, for the first seconds", CANT_BE_USED in run["start"]["toast"] or not is_still_due, run["start"]["toast"])
        if damage is folders_instead: continue
        simulate(folder, port, [*PICK_THE_OTHERS, "quit"], ["--settings", place])
        run = simulate(folder, port, ["state mended", "quit"], ["--settings", place])
        check.equal(f"{name}: new choices take their place", look_of(run["mended"]), OTHER)
    check("some of these looks came while the message is shown", seen_in_time > 0, seen_in_time)

    folder = make_folder(root, "one of them", {})
    place = folder / "settings"
    simulate(folder, port, [*PICK_THE_OTHERS, "quit"], ["--settings", place])
    (place / "move_real_arm").write_text("1\n")
    (place / "wrist_camera").write_text("A camera whose file is gone\n")
    run = simulate(folder, port, ["state start", "quit"], ["--settings", place])
    check.equal("one that can't be used leaves the others", look_of(run["start"]), (*OTHER[:2], PLAIN))
    check.equal("no file can turn the switch on", run["start"]["with_real_arm"], "0")
    check.equal("a camera that is gone for now is not forgotten", (place / "wrist_camera").read_text(), "A camera whose file is gone\n")


def held_back_before_its_first_picture(folder: pathlib.Path, port: int, steps: list[str], log: pathlib.Path, args: list, seconds: float) -> Run:
    steps = [f"state {folder / 'states' / step[6:]}.txt" if step.startswith("state ") else step for step in steps]
    command = [SIMULATOR, "--port", port, "--frame-log", log, *args, "--do", "; ".join(steps)]
    program = subprocess.Popen([str(part) for part in command], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    until = time.monotonic() + 60
    while not log.exists() and program.poll() is None and time.monotonic() < until: time.sleep(0.001)
    try:
        program.send_signal(signal.SIGSTOP)
        time.sleep(seconds)
        program.send_signal(signal.SIGCONT)
        out, err = program.communicate(timeout=60)
    finally:
        program.kill()
    return Run(folder, subprocess.CompletedProcess(command, program.returncode, out, err), 0)


def a_slow_start_leaves_time_to_read(check, root, port):
    if not hasattr(signal, "SIGSTOP"): return
    folder = make_folder(root, "slow start", {})
    place, log = folder / "settings", folder / "frames.csv"
    place.mkdir()
    (place / "blur").write_text("nonsense\n")
    for _ in range(5):
        log.unlink(missing_ok=True)
        run = held_back_before_its_first_picture(folder, port, [*(f"state {n}" for n in range(24)), "quit"], log, ["--settings", place], 5)
        first_picture_is_there = float(log.read_text().splitlines()[2].split(",")[0])
        if first_picture_is_there > 4.5: break
    check.ran_clean(run)
    check("the first picture came late", first_picture_is_there > 4.5, first_picture_is_there)
    said = {number(state, "time") - first_picture_is_there: state["toast"] for state in run.states.values()}
    while_read = [CANT_BE_USED in words for after, words in said.items() if 0 < after < 3.5]
    check("what can't be used is said from the first picture on, for about four seconds", len(while_read) > 5 and all(while_read), said)
    check("... and then nothing is said", {words == "" for after, words in said.items() if 4.2 < after < 6} == {True}, said)


def an_error_at_the_start_comes_first(check, root, port):
    folder = make_folder(root, "error at the start", {})
    place = folder / "settings"
    place.mkdir()
    (place / "blur").write_text("nonsense\n")
    run = simulate(folder, port, [
        "wait-for status_is_warning 1 20", "state start", "wait 1", "state later", "key p", "wait 0.1", "state picture", "quit",
    ], [*STUDIO_STYLE, "--settings", place, "--play", "not there"])
    check.ran_clean(run)
    check.equal("what can't be used doesn't hide an error from the start", ["Could not play" in run[name]["toast"] for name in ("start", "later")], [True, True])
    check("... and the error doesn't hide that a picture was saved", "Saved" in run["picture"]["toast"], run["picture"]["toast"])


def scroll_through(name: str, across: int) -> list[str]:
    return [
        f"wheel {across} 250 400", *(step for n in range(13) for step in ("wait 0.1", f"state {name}_{n}", f"wheel {across} 250 -4")),
    ]


def sights_while_scrolling(run, name: str) -> list[str]:
    return [text.words for n in range(13) for text in menu_texts(run[f"{name}_{n}"]) if text.top > 48]


def says_what_it_could_not_save(check, root, port):
    def file_instead_of_the_folder(place): place.write_text("a file")

    def folders_instead_of_the_files(place):
        for name in ("picture_quality", "blur", "wrist_camera"): (place / name / "inside").mkdir(parents=True)

    def nothing_may_be_written(place):
        place.mkdir()
        place.chmod(0o500)

    for hinder in (file_instead_of_the_folder, folders_instead_of_the_files, nothing_may_be_written):
        name = hinder.__name__
        folder = make_folder(root, name, {})
        place = folder / "settings"
        hinder(place)
        if hinder is nothing_may_be_written and os.access(place, os.W_OK): continue
        picks = {"quality": ["click-on Studio"], "blur": ["click-on f/4"], "camera": pick_camera(EXAMPLE)}
        if hinder is not file_instead_of_the_folder: picks = {"all three": [*itertools.chain(*picks.values())]}
        for what, pick in picks.items():
            run = simulate(folder, port, [
                "click-on Settings", *scroll_through("before", 200), *pick, "wait 0.1", *scroll_through("after", 200), "quit",
            ], [*STUDIO_STYLE, "--settings", place, "--size", 400, 300])
            check.ran_clean(run)
            if what == "all three": check.equal(f"{name}: the choices hold until one quits", look_of(run["after_0"]), OTHER)
            check.equal(f"{name}, {what}: the smallest window says that it isn't saved, and only then",
                        ["Not saved:" in " ".join(sights_while_scrolling(run, when)) for when in ("before", "after")], [False, True])
        place.chmod(0o700)
        check(f"{name}: nothing half written stays", not list(folder.rglob("*.new")), list(folder.rglob("*.new")))


def two_windows(check, root, port):
    folders = [make_folder(root, name, {}) for name in ("one", "other")]
    place = root / "settings of both"
    both = lambda all_steps: list(pool.map(
        lambda folder, its_port, steps: simulate(folder, its_port, [*steps, "quit"], ["--settings", place]), folders, (port, free_port()), all_steps))
    with concurrent.futures.ThreadPoolExecutor(2) as pool:
        later = pool.submit(simulate, folders[1], free_port(), ["state start", "click-on Settings", "wait 8", "click-on f/4", "wait 0.1", "state end", "quit"],
                            ["--settings", place])
        until = time.monotonic() + 60
        while not (folders[1] / "states" / "start.txt").exists() and time.monotonic() < until: time.sleep(0.05)
        first = simulate(folders[0], port, ["click-on Settings", "click-on Studio", "wait 0.1", "state end", "quit"], ["--settings", place])
        runs = [first, later.result()]
        for run in runs: check.ran_clean(run)
        check.equal("each window keeps its own look", [look_of(run["end"]) for run in runs], [("studio", "0", PLAIN), ("traced", "2", PLAIN)])
        run = simulate(folders[0], port, ["state next", "quit"], ["--settings", place])
        check.equal("the next start has what was chosen in both", look_of(run["next"]), ("studio", "2", PLAIN))

        choose = random.Random(38)
        quality, blur = list(QUALITY), list(BLUR)
        picks = [[(choose.choice(quality), choose.choice(blur)) for _ in range(25)] for _ in folders]
        runs = both([["click-on Settings", *(f"click-on {word}" for pick in its for word in pick)] for its in picks])
    for run in runs: check.ran_clean(run)
    run = simulate(folders[0], port, ["state next", "quit"], ["--settings", place])
    last = [(QUALITY[its[-1][0]], BLUR[its[-1][1]]) for its in picks]
    check("after many clicks in both, each setting is the last one of a window",
          run["next"]["style"] in [each[0] for each in last] and run["next"]["lens"] in [each[1] for each in last], (look_of(run["next"]), last))
    check("... nothing was broken on the way", CANT_BE_USED not in run.err, run.err)
    check.equal("... and nothing half written stays", len(what_is_in(place)), 2)


def scripts_leave_mine_alone(check, root, port):
    folder = make_folder(root, "mine", {})
    home = folder / "home"
    place = home / "Library" / "Application Support" / "physics sim"
    place.mkdir(parents=True)
    (place / "picture_quality").write_bytes(b"studio\n")
    (place / "blur").write_bytes(b"broken\n")
    before = what_is_in(home)
    run = simulate(folder, port, ["state start", "click-on Settings", "click-on f/4", *pick_camera(EXAMPLE), "state end", "quit"],
                   environment={"HOME": str(home)})
    check.ran_clean(run)
    check.equal("a run with steps doesn't read them", (look_of(run["start"]), CANT_BE_USED in run.err), (USUAL, False))
    check.equal("... and its choices hold in it", look_of(run["end"]), (USUAL[0], *OTHER[1:]))
    check.equal("... and doesn't write them", what_is_in(home), before)

    only_steps = subprocess.run([str(SIMULATOR), "--port", str(port), "--do", "click-on Settings; click-on Traced; quit"], stdout=subprocess.DEVNULL,
                                stderr=subprocess.PIPE, text=True, timeout=60, env={**os.environ, "HOME": str(home)})
    check("... nor with nothing but its steps", only_steps.returncode == 0 and CANT_BE_USED not in only_steps.stderr and what_is_in(home) == before,
          (only_steps.returncode, only_steps.stderr))

    by_hand = subprocess.Popen([str(SIMULATOR), "--port", str(port)], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True,
                               env={**os.environ, "HOME": str(home)})
    killer = threading.Timer(60, by_hand.kill)
    killer.start()
    said = next((line for line in by_hand.stderr if CANT_BE_USED in line), "")
    by_hand.kill()
    by_hand.communicate()
    killer.cancel()
    check("one that somebody starts by hand does read them", "blur" in said and "quality" not in said, said)


PAGES = ("Home", "Toolbox", "World", "View", "Settings", "Keys")
ORDERS_THAT_ASK_OFTEN = 5
WAIT_UNTIL_DRAG_IS_OVER = ["wait 0.8", WAIT_UNTIL_BALL_LET_GO]
ASKS = {"slider": "ConfirmEdit", "ball": "ConfirmEdit", "play": "ConfirmArmPlayback"}


def steps_of_orders(actions: list[str], seed: int) -> tuple[list[str], list[dict]]:
    order = every_order_of_three(len(actions), random.Random(seed))
    page, next_page, is_on, is_there, elbow, steps, wanted = "Home", itertools.cycle(PAGES), False, True, None, [], []
    question = "Main"

    def go(to: str) -> None:
        nonlocal page
        if page != to: steps.append(f"click-on {to}")
        page = to

    for n, action in enumerate(actions[i] for i in order):
        if question != "Main" and action not in ("switch", "page"):
            steps.append("key esc")
            question = "Main"
        if action == "switch":
            go("Settings")
            steps.append("click-on Move the real arm")
            is_on, question = is_there and not is_on, "Main"
        elif action == "page":
            go(next(other for other in next_page if other != page))
        elif action == "arm":
            go("Home")
            steps += ["click-on Workspace", "click-on SO-101", "click-on Delete"] if is_there else ["click-on Undo"]
            is_there, is_on = not is_there, False
        elif action == "play":
            steps.append("key space")
        elif is_there:
            go("Home")
            steps += ["click-on Workspace", "click-on SO-101", "wait 0.1"]
            steps += [f"slide Elbow {0.5 if elbow == 0.4 else 0.4}"] if action == "slider" else [f"dragball {20 - 40 * (n % 2)} 0", *WAIT_UNTIL_DRAG_IS_OVER]
        asks = is_on and is_there and action in ASKS
        if asks: question = ASKS[action]
        steps += ["wait 0.1", f"state {n}"]
        wanted.append({"action": action, "with_real_arm": str(int(is_on)), "page": question})
        if asks:
            page = "Home"
        elif action == "play":
            steps.append("click-on Reset")
        elif action in ("slider", "ball") and is_there:
            steps += WAIT_UNTIL_ARM_ARRIVES
            if action == "slider": elbow = 0.5 if elbow == 0.4 else 0.4
    return steps, wanted


def switch_in_any_order(check, root, port, name: str, actions: list[str], begin: list[str]):
    folder = folder_that_tells(root, name)
    steps, wanted = steps_of_orders(actions, ORDERS_THAT_ASK_OFTEN)
    run = simulate(folder, port, ["wait 0.3", *begin, "wait 0.1", *steps, "state end", "quit"], STUDIO_STYLE, timeout=600)
    check.ran_clean(run)
    for n, want in enumerate(wanted):
        state = run.states.get(str(n), {})
        seen = {key: state.get(key) for key in ("with_real_arm", "page")}
        before = " > ".join(each["action"] for each in wanted[max(n - 3, 0):n + 1])
        check.equal(f"{n}, {before}: the switch is as it was left, and the question comes only with it on", seen,
                    {key: want[key] for key in seen})
        check.equal(f"{n}, {before}: no script leads the arm", (state.get("source"), state.get("motors_on")), ("None", "0"))
    check("it was asked often, and often not", min(
        sum((want["page"] == "Main") == is_main for want in wanted if want["action"] in ASKS) for is_main in (True, False)) >= 5, wanted)
    check.equal("no script of the real arm was started", started(folder), [])


def switch_and_slider(check, root, port):
    switch_in_any_order(check, root, port, "slider", ["switch", "page", "arm", "slider"], [])


def switch_and_ball(check, root, port):
    switch_in_any_order(check, root, port, "ball", ["switch", "page", "arm", "ball"], [])


def switch_and_play(check, root, port):
    switch_in_any_order(check, root, port, "play", ["switch", "page", "arm", "play"], [*OPEN_REAL_ARM_SECTION, *play_recording("wave")])


TO_ITS_END = ["wait 0.1", "wheel 640 130 -400", "wait 0.2"]


def says_where_the_switch_is(check, root, port):
    folder = folder_that_tells(root, "where")
    words = lambda state: " ".join(text.words for text in menu_texts(state))
    run = simulate(folder, port, [
        "wait 0.3", *OPEN_REAL_ARM_SECTION, *TO_ITS_END, "state off", *TICK_REAL_ARM, *TO_ITS_END, "state on", "click-on Settings", "wait 0.1", "state switch",
        "click-on Home", "wheel 640 130 400", "wait 0.2", "click-on Delete", "click-on Settings", "wait 0.1", "state no_arm", "click-on Home", "click-on Undo",
        *SWITCH_MOTORS_ON, "click-on Settings", "wait 0.1", "click-on Move the real arm", "wait 0.1", "state driven",
        "click-on Stop: back to rest", WAIT_UNTIL_ARM_SCRIPT_ENDS, "quit",
    ], [*STUDIO_STYLE, "--size", 900, 600])
    check.ran_clean(run)
    for state, word in (("off", "off"), ("on", "on")):
        check(f"{state}: the arm's own section says so, and where the switch is", f'"Move the real arm" is {word} in Settings.' in words(run[state]),
              words(run[state]))
    check("the switch is in one place only", "Move the real arm" not in controls(run["on"]), controls(run["on"]))
    check("without the arm it says why there is nothing to switch on", "No SO-101 here" in words(run["no_arm"]), words(run["no_arm"]))
    driven = run["driven"]
    check.equal("while the motors are on the switch can't be turned", (driven["motors_on"], driven["with_real_arm"]), ("1", "1"))
    check.equal("with the question answered the arm's script does start", started(folder), ["drive_arm.py"])


def a_question_goes_with_the_switch(check, root, port):
    touch = ["click-on Workspace", "click-on SO-101", "wait 0.1"]
    asked_by = {
        "slider": [*touch, "slide Elbow 0.45"],
        "ball": [*touch, "dragball 20 0", *WAIT_UNTIL_DRAG_IS_OVER],
        "Play": [*OPEN_REAL_ARM_SECTION, *play_recording("wave"), "click-on Play physics"],
    }
    for name, ask in asked_by.items():
        folder = folder_that_tells(root, f"asked by {name}")
        run = simulate(folder, port, [
            "wait 0.3", *TICK_REAL_ARM, *ask, "wait 0.1", "state asked", "click-on Settings", "wait 0.1", "state still_asked",
            "untick Move the real arm", "wait 0.1", "state off", "tick Move the real arm", "wait 0.1", "state on_again", "click-on Home", "wait 0.1",
            "state home", "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        answers = {state: [label for label in controls(run[state]) if label.startswith("Switch the motors on")] for state in run.states}
        check.equal(f"{name}: the question stays when one only looks at Settings", [len(answers[state]) for state in ("asked", "still_asked")], [1, 1])
        check.equal(f"{name}: with the switch off nobody can say yes any more, nor later",
                    [answers[state] for state in ("off", "on_again", "home")], [[], [], []])
        check.equal(f"{name}: no script was started", started(folder), [])


def sees_the_cable(check, root, port):
    folder = make_folder(root, "cable", {})
    cable = folder / "cable"
    for is_in in (True, False):
        if is_in: cable.write_text("")
        else: cable.unlink()
        run = simulate(folder, port, ["click-on Settings", "wait 0.2", "state now", "quit"], [*STUDIO_STYLE, "--arm-cable", cable])
        check.ran_clean(run)
        check.equal("Settings says whether the cable is in", [menu_says(run["now"], words) for words in ("plugged in", "not plugged in")], [is_in, not is_in])


def a_long_name_is_kept(check, root, port):
    folder = make_folder(root, "long", {})
    (folder / "cameras").mkdir()
    for letter in "ab":
        name = "A camera " * 300 + letter
        (folder / "cameras" / f"{letter}.xml").write_text(EXAMPLE_FILE.read_text(encoding="utf8").replace(EXAMPLE, name, 1), encoding="utf8")
    settings = ["--settings", folder / "settings", "--wrist-cameras", folder / "cameras"]
    label = f"click-on {name} (example)"
    check.ran_clean(simulate(folder, port, ["click-on Settings", "click-on Wrist camera", label, "quit"], settings))
    run = simulate(folder, port, ["state next", "quit"], settings)
    check.equal("a camera with a long name is there again, and no other like it", run["next"]["wrist_camera"], name)


def fits_every_window(check, root, port):
    folder = make_folder(root, "fits", {})
    for size in ((1280, 800), (900, 600), (400, 300)):
        over_page = f"{size[0] - 72 - 150} {size[1] - 40}"
        run = simulate(folder, port, [
            "wait 0.3", *ADD_BOX, "click-on Settings", "wait 0.1", "state top",
            *scroll_through("page", size[0] - 72 - 150), f"wheel {over_page} -400", "wait 0.2", "state bottom", "quit",
        ], [*STUDIO_STYLE, "--size", *size])
        check.ran_clean(run)
        what, seen = f"{size[0]} x {size[1]}", sights_while_scrolling(run, "page")
        for name in ("top", "bottom"):
            check_tidy(check, f"{what}, {name}", {**run[name], "texts": "|".join(
                text for text in run[name]["texts"].split("|") if size[1] > 300 or ShownText(text).top > 48 and ShownText(text).words not in "XYZ")})
        for words in ("Move the real arm", "Picture quality", "Blur of saved pictures", "Wrist camera"):
            check(f"{what}: one can get to {words}", words in seen, seen)
        check(f"{what}: the wrist camera is at the end", menu_says(run["bottom"], "Wrist camera"), seen)
        rail = [text for text in menu_texts(run["top"]) if text.left >= size[0] - 72]
        names = RAIL_LABELS.split("|")[:-2]
        check.equal(f"{what}: the rail names its pages", [text.words for text in rail], [*names, "?"])
        check(f"{what}: ... inside the window", all(0 <= text.top and text.bottom <= numbers(run["top"], "window")[1] for text in rail), rail)
        check(f"{what}: the view keeps some room", number(run["top"], "view_width") >= 28, run["top"]["view_width"])


SCENARIOS = [
    [kept_for_the_next_start, options_win, says_where_the_switch_is, scripts_leave_mine_alone],
    [switch_and_slider, switch_and_ball, switch_and_play, damaged_ones_do_no_harm, says_what_it_could_not_save],
    [two_windows, a_slow_start_leaves_time_to_read, an_error_at_the_start_comes_first, a_question_goes_with_the_switch, sees_the_cable, a_long_name_is_kept, fits_every_window],
]


def main() -> int:
    wanted = chosen_scenarios(list(itertools.chain(*SCENARIOS)))
    return run_in_turns([[s for s in turn if s in wanted] for turn in SCENARIOS], "settings")


if __name__ == "__main__":
    sys.exit(main())
