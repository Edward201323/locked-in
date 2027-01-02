#!/usr/bin/env python3

import concurrent.futures
import itertools
import os
import pathlib
import random
import subprocess
import sys
import threading

from menu_state import ShownText, check_tidy, controls, menu_says, menu_texts, number, numbers
from menu_steps import (
    ADD_BOX, OPEN_REAL_ARM_SECTION, RAIL_LABELS, SWITCH_MOTORS_ON, TICK_REAL_ARM, WAIT_UNTIL_ARM_ARRIVES,
    WAIT_UNTIL_ARM_SCRIPT_ENDS, WAIT_UNTIL_BALL_LET_GO, play_recording,
)
from simulator_run import SIMULATOR, STUDIO_STYLE, chosen_scenarios, free_port, make_folder, run_in_turns, simulate
from test_lens import every_order_of_three
from test_play_arm import folder_that_tells, started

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
    run = simulate(folder, port, ["click-on Settings", "click-on Studio", "quit"], [*settings, *STUDIO_STYLE])
    (folder / "settings" / "blur").unlink()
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
        "folders in their place": folders_instead,
    }
    for name, damage in damages.items():
        folder = make_folder(root, name, {})
        place = folder / "settings"
        simulate(folder, port, [*PICK_THE_OTHERS, "quit"], ["--settings", place])
        check.equal(f"{name}: there are three", len(what_is_in(place)), 3)
        damage(place)
        run = simulate(folder, port, ["state start", "quit"], ["--settings", place])
        check.ran_clean(run)
        check.equal(f"{name}: it starts as ever", (*look_of(run["start"]), run["start"]["with_real_arm"]), (*USUAL, "0"))
        said = [line for line in run.err.splitlines() if CANT_BE_USED in line]
        check(f"{name}: it says so in one line that names all three", len(said) == 1 and all(
            word in said[0] for word in ("picture quality", "blur", "wrist camera")), run.err)
        check(f"{name}: ... and in the window", CANT_BE_USED in run["start"]["toast"], run["start"]["toast"])
        if damage is folders_instead: continue
        simulate(folder, port, [*PICK_THE_OTHERS, "quit"], ["--settings", place])
        run = simulate(folder, port, ["state mended", "quit"], ["--settings", place])
        check.equal(f"{name}: new choices take their place", look_of(run["mended"]), OTHER)

    folder = make_folder(root, "one of them", {})
    place = folder / "settings"
    simulate(folder, port, [*PICK_THE_OTHERS, "quit"], ["--settings", place])
    (place / "move_real_arm").write_text("1\n")
    (place / "wrist_camera").write_text("A camera whose file is gone\n")
    run = simulate(folder, port, ["state start", "quit"], ["--settings", place])
    check.equal("one that can't be used leaves the others", look_of(run["start"]), (*OTHER[:2], PLAIN))
    check.equal("no file can turn the switch on", run["start"]["with_real_arm"], "0")
    check.equal("a camera that is gone for now is not forgotten", (place / "wrist_camera").read_text(), "A camera whose file is gone\n")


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
        run = simulate(folder, port, [
            "wait 5", "state before", "click-on Settings", "click-on Studio", "wait 0.1", "state quality", "wait 5", "click-on f/4", "wait 0.1",
            "state blur", "wait 5", *pick_camera(EXAMPLE), "wait 0.1", "state camera", "quit",
        ], ["--settings", place])
        place.chmod(0o700)
        check.ran_clean(run)
        check.equal(f"{name}: the choices hold until one quits", look_of(run["camera"]), OTHER)
        check("could not be saved" not in run["before"]["toast"], f"{name}: nothing is said before", run["before"]["toast"])
        for state in ("quality", "blur", "camera"):
            check(f"{name}, {state}: it says that it isn't saved", "could not be saved" in run[state]["toast"], run[state]["toast"])
        check(f"{name}: nothing half written stays", not list(folder.rglob("*.new")), list(folder.rglob("*.new")))


def two_windows(check, root, port):
    folders = [make_folder(root, name, {}) for name in ("one", "other")]
    place = root / "settings of both"
    both = lambda all_steps: list(pool.map(
        lambda folder, its_port, steps: simulate(folder, its_port, [*steps, "quit"], ["--settings", place]), folders, (port, free_port()), all_steps))
    with concurrent.futures.ThreadPoolExecutor(2) as pool:
        runs = both([
            ["state start", "click-on Settings", "wait 1", "click-on Studio", "wait 1.5", "state end"],
            ["state start", "click-on Settings", "wait 1.5", "click-on f/4", "wait 1.5", "state end"],
        ])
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
    check.equal("... and nothing else lies there", sorted(what_is_in(place)), ["blur", "picture_quality"])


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

    by_hand = subprocess.Popen([str(SIMULATOR), "--port", str(port)], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True,
                               env={**os.environ, "HOME": str(home)})
    killer = threading.Timer(60, by_hand.kill)
    killer.start()
    said = next((line for line in by_hand.stderr if CANT_BE_USED in line), "")
    by_hand.kill()
    by_hand.communicate()
    killer.cancel()
    check("one that somebody starts by hand does read them", "blur" in said and "quality" not in said, said)


PAGES = ("Home", "Toolbox", "World", "View", "Settings")
ORDERS_THAT_ASK_OFTEN = 5
WAIT_UNTIL_DRAG_IS_OVER = ["wait 0.8", WAIT_UNTIL_BALL_LET_GO]
ASKS = {"slider": "ConfirmEdit", "ball": "ConfirmEdit", "play": "ConfirmArmPlayback"}


def steps_of_orders(actions: list[str], seed: int) -> tuple[list[str], list[dict]]:
    order = every_order_of_three(len(actions), random.Random(seed))
    page, next_page, is_on, is_there, elbow, steps, wanted = "Home", itertools.cycle(PAGES), False, True, None, [], []

    def go(to: str) -> None:
        nonlocal page
        if page != to: steps.append(f"click-on {to}")
        page = to

    for n, action in enumerate(actions[i] for i in order):
        asks = is_on and is_there and action in ASKS
        if action == "switch":
            go("Settings")
            steps.append("click-on Move the real arm")
            is_on = is_there and not is_on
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
        steps += ["wait 0.1", f"state {n}"]
        wanted.append({"action": action, "with_real_arm": str(int(is_on)), "page": ASKS[action] if asks else "Main"})
        if asks:
            steps.append("key esc")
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
        check(f"{state}: the arm's own section says so, and where the switch is", f'"Move the real arm" is {word}.' in words(run[state])
              and "in Settings" in words(run[state]), words(run[state]))
    check("the switch is in one place only", "Move the real arm" not in controls(run["on"]), controls(run["on"]))
    check("Settings says whether the cable is in", "plugged in" in words(run["switch"]), words(run["switch"]))
    check("without the arm it says why there is nothing to switch on", "no SO-101 here" in words(run["no_arm"]), words(run["no_arm"]))
    driven = run["driven"]
    check.equal("while the motors are on the switch can't be turned", (driven["motors_on"], driven["with_real_arm"]), ("1", "1"))
    check.equal("with the question answered the arm's script does start", started(folder), ["drive_arm.py"])


def fits_every_window(check, root, port):
    folder = make_folder(root, "fits", {})
    for size in ((1280, 800), (900, 600), (400, 300)):
        over_page = f"{size[0] - 72 - 150} {size[1] - 40}"
        run = simulate(folder, port, [
            "wait 0.3", *ADD_BOX, "click-on Settings", "wait 0.1", "state top", f"wheel {over_page} -400", "wait 0.2", "state bottom", "quit",
        ], [*STUDIO_STYLE, "--size", *size])
        check.ran_clean(run)
        what, seen = f"{size[0]} x {size[1]}", []
        for name in ("top", "bottom"):
            check_tidy(check, f"{what}, {name}", {**run[name], "texts": "|".join(
                text for text in run[name]["texts"].split("|") if size[1] > 300 or ShownText(text).top > 48 and ShownText(text).words not in "XYZ")})
            seen += [text.words for text in menu_texts(run[name])]
        for words in ("Move the real arm", "Picture quality", "Blur of saved pictures", "Wrist camera"):
            check(f"{what}: one can get to {words}", words in seen or size[1] == 300, seen)
        check(f"{what}: the wrist camera is at the end", menu_says(run["bottom"], "Wrist camera"), seen)
        rail = [text for text in menu_texts(run["top"]) if text.left >= size[0] - 72]
        names = RAIL_LABELS.split("|")[:-2]
        check.equal(f"{what}: the rail names its pages", [text.words for text in rail], [*names, "?"])
        check(f"{what}: ... inside the window", all(0 <= text.top and text.bottom <= numbers(run["top"], "window")[1] for text in rail), rail)
        check(f"{what}: the view keeps some room", number(run["top"], "view_width") >= 28, run["top"]["view_width"])


SCENARIOS = [
    [kept_for_the_next_start, options_win, says_where_the_switch_is, scripts_leave_mine_alone],
    [switch_and_slider, switch_and_ball, switch_and_play, damaged_ones_do_no_harm, says_what_it_could_not_save],
    [two_windows, fits_every_window],
]


def main() -> int:
    wanted = chosen_scenarios(list(itertools.chain(*SCENARIOS)))
    return run_in_turns([[s for s in turn if s in wanted] for turn in SCENARIOS], "settings")


if __name__ == "__main__":
    sys.exit(main())
