import re
import subprocess
import time

from camera import degrees
from menu_state import (
    added_parts, check_tidy, controls, explorer_rows, largest_difference, menu_says, menu_texts, menu_width_points,
    number, numbers, stop_buttons, things,
)
from menu_steps import (
    ADD_BOX, ARM_LABELS, FOCUS_SCENE_NAME, FOCUS_SEARCH, LOW_LEGLESS_TABLE, OPEN_REAL_ARM_SECTION, PHYSICS_BAR_LABELS,
    PICK_ARM, RAIL_LABELS, TICK_REAL_ARM, UNTICK_REAL_ARM, VIEW_PAGE_LABELS, WAIT_FOR_ARM_SCRIPT, WAIT_FOR_ARM_SLIDERS,
    WAIT_FOR_FILES, WAIT_UNTIL_ARM_ARRIVES, WAIT_UNTIL_BALL_LET_GO, WAIT_UNTIL_REAL_ARM_RESTS, labels_with_rail,
    open_world, play_on_real_arm, play_recording, set_table,
)
from pictures import png_pixels, png_size
from simulator_run import (
    ELBOW, REST_POSE, ROLL, SIMULATOR, STUDIO_STYLE, make_folder, simulate, streaming, wave_samples,
)

import stream_angles


def fold_home(check, root, port):
    folder = make_folder(root, "fold_home", {"wave": wave_samples(4)})
    turned = ["slide Elbow 0.7", *WAIT_UNTIL_ARM_ARRIVES, "slide Wrist roll 0", *WAIT_UNTIL_ARM_ARRIVES]
    again = ["slide Elbow 0.5", *WAIT_UNTIL_ARM_ARRIVES, "slide Wrist roll 0.2", *WAIT_UNTIL_ARM_ARRIVES]
    record = "click-on Record the world"
    save = ["click-on Stop and save the world", "wait 0.5"]
    rest = "click-on Back to rest"
    run = simulate(folder, port, [
        *PICK_ARM, "untick Physics", record, "wait 0.3", *turned, "state turned",
        rest, "wait 0.3", "state folding",
        *WAIT_UNTIL_ARM_ARRIVES, "state folded",
        *save, "state saved",
        *PICK_ARM, record, "wait 0.3", *again, "state again",
        rest, *WAIT_UNTIL_ARM_ARRIVES, "state folded_again",
        *save, "state saved_again",
        *ADD_BOX, *PICK_ARM, record, "wait 0.3", "slide Elbow 0.6", "wait 3.2", "slide Wrist roll 0.2", "wait 3",
        "state still_recorded",
        "close", "wait 0.5", "state asked",
        "click-on Quit without saving", "wait 5", "state did_not_quit", "quit",
    ], STUDIO_STYLE, timeout=150)
    check.ran_clean(run)
    check(
        "the wrist is far from where it rests",
        degrees(abs(numbers(run["turned"], "led_pose")[ROLL] - REST_POSE[ROLL])) > 150,
        run["turned"]["led_pose"],
    )
    check(
        "on the way back the chip over the view is not telling anyone that something is in the way",
        not run["folding"]["toast"],
        run["folding"]["toast"],
    )
    for name, saved in (("folded", "saved"), ("folded_again", "saved_again")):
        check(
            f"{name}: the arm on screen is back at rest",
            largest_difference(numbers(run[name], "led_pose"), REST_POSE) < 1e-4,
            run[name]["led_pose"],
        )
        check(
            f"{saved}: it is saved, with nothing to add",
            re.fullmatch(r"Saved take-0\d, 0:\d\d long\.", run[saved]["status"]),
            run[saved]["status"],
        )
    check(
        "closing the window in the middle of a recording asks about the world",
        "Quit without saving" in controls(run["asked"]) and run["asked"]["scene_unsaved"] == "1",
        run["asked"]["controls"],
    )
    check.equal("... while it is still recorded", run["still_recorded"]["world_is_recorded"], "take-03")
    last = numbers(run["still_recorded"], "led_pose")
    kept = [values for _, values in stream_angles.load_session(folder / "streamer" / "recordings" / "take-03.txt")]
    check(
        "... to the end",
        (
            abs(last[ROLL] - REST_POSE[ROLL]) > 0.5
            and abs(last[ELBOW] - REST_POSE[ELBOW]) > 0.1
            and min(largest_difference(one, last) for one in kept) < 0.01
        ),
        (last, kept[-1]),
    )
    check("... and then quits", run.code == 0 and "did_not_quit" not in run.states, (run.code, list(run.states)))
    check.equal("all three were saved", run.recordings(), ["take-01", "take-02", "take-03", "wave"])
    for take in run.recordings()[:-1]:
        path = folder / "streamer" / "recordings" / f"{take}.txt"
        poses = [values for _, values in stream_angles.load_session(path)]
        if take != "take-03": check(f"{take} ends at rest", largest_difference(poses[-1], REST_POSE) < 1e-3, poses[-1])
        for option, what in (("--check-table", "the table"), ("--check-self", "itself")):
            checked = subprocess.run([str(SIMULATOR), option, str(path)], capture_output=True, text=True)
            check(
                f"{take} keeps the arm out of {what}, all the way home",
                checked.returncode == 0,
                checked.stdout.strip().split(": ")[-1],
            )


def tabs(check, root, port):
    folder = make_folder(root, "tabs", {"wave": wave_samples(8), "older": wave_samples(4)})
    view_width_without_menu, view_width_with_menu = 1208, 1280 - menu_width_points()
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        "key p", "wait 0.4", "key tab", "wait 0.2", "state hidden",
        "key p", "wait 0.4", "click-on Show menu", "wait 0.1", "state shown_again",
        "click-on Hide menu", "wait 0.1", "state hidden_again",
        "click-on View", "wait 0.1", "state by_icon",
        "click-on View", "wait 0.1", "state same_icon",
        "key tab", "wait 0.1", "click-on World", FOCUS_SCENE_NAME, "wait 0.1", "type ^lap", "wait 0.1", "state typing",
        "click-on Hide menu", "wait 0.1", "state hidden_while_typing",
        "key tab", "click-on Home", "click-on wave", "wait 0.1", "key tab", "key delete", "wait 0.2", "state no_delete",
        "key tab", "click-on View", "key delete", "wait 0.2", "state no_delete_elsewhere",
        "click-on Home", "click-on SO-101", *play_recording("wave"), "untick Physics", "key tab", "key space",
        "wait 0.8", "state played_hidden",
        "key space", "wait 0.2", "state paused_hidden",
        "key tab", "click-on Reset", "wait 0.2", "state reset",
        *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, "key tab", "key space", "wait 0.2", "state asked_hidden",
        "click-on Cancel", "key tab", "wait 0.1", *UNTICK_REAL_ARM, "click-on Sliders", "wait 0.1",
        "state posing",
        "dragball 60 -90", "wait 0.3", WAIT_UNTIL_BALL_LET_GO, *WAIT_UNTIL_ARM_ARRIVES, "state dropped",
        "click-on View", "wait 0.1", "state posing_view",
        "click-on Home", "wait 0.1", "state posing_home",
        "dragball -60 60", "wait 0.3", WAIT_UNTIL_BALL_LET_GO, *WAIT_UNTIL_ARM_ARRIVES, "state dropped_again",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    is_open = lambda state: state["menu_open"] == "1"
    start, hidden = run["start"], run["hidden"]
    check(
        "it starts with the menu showing, on Home",
        is_open(start) and start["shown"] == "Home",
        (start["menu_open"], start["shown"]),
    )
    check(
        "the 3D view is the part of the window beside it",
        number(start, "view_width") == view_width_with_menu,
        start["view_width"],
    )
    check(
        "Tab hides the page, and the view takes its place",
        not is_open(hidden) and number(hidden, "view_width") == view_width_without_menu,
        (hidden["menu_open"], hidden["view_width"]),
    )
    check.equal(
        "... leaving the rail, with the button that brings it back",
        hidden["controls"],
        RAIL_LABELS.replace("Hide", "Show"),
    )
    check(
        "... which it does",
        is_open(run["shown_again"]) and number(run["shown_again"], "view_width") == view_width_with_menu,
        run["shown_again"]["view_width"],
    )
    check("Hide menu hides it as Tab does", not is_open(run["hidden_again"]), run["hidden_again"]["menu_open"])
    check(
        "an icon opens its page when the menu is hidden",
        (
            is_open(run["by_icon"])
            and run["by_icon"]["controls"] == labels_with_rail(PHYSICS_BAR_LABELS + "|" + VIEW_PAGE_LABELS)
        ),
        run["by_icon"]["controls"],
    )
    check(
        "... and hides it again when it is the one showing",
        not is_open(run["same_icon"]),
        run["same_icon"]["menu_open"],
    )
    shots = [png_size(p) for p in sorted((folder / "shots").glob("*.png"))]
    scale = shots[0][1] // 800 if shots else 1
    check.equal("P saves the view alone, whatever its size", shots, [
        (view_width_with_menu * scale, 800 * scale),
        (view_width_without_menu * scale, 800 * scale),
    ])
    check.equal(
        "hiding the menu takes the keyboard away from its name box",
        (run["typing"]["editing"], run["hidden_while_typing"]["editing"]),
        ("1", "0"),
    )

    for name in ("no_delete", "no_delete_elsewhere"):
        check(
            f"{name}: Delete does nothing to a recording that is out of sight",
            run[name]["page"] == "Main" and run[name]["chosen"] == "wave" and "wave" in run.recordings(),
            (run[name]["page"], run[name]["chosen"]),
        )
    played = run["played_hidden"]
    check.equal("Space plays with the menu hidden", (played["jobs_going"], played["menu_open"]), ("1", "0"))
    check.equal("... and pauses", (run["paused_hidden"]["jobs_going"], run["paused_hidden"]["jobs_on"]), ("0", "1"))
    check.equal("... and Reset ends it", run["reset"]["jobs_on"], "0")
    asked = run["asked_hidden"]
    check(
        "the question about the motors is still asked, and not answered for you",
        (
            (asked["page"], asked["motors_on"]) == ("ConfirmArmPlayback", "0")
            and {"Switch the motors on and play", "Cancel"} <= set(controls(asked))
        ),
        asked["controls"],
    )

    posing = run["posing"]
    moved = lambda after, before: largest_difference(
        numbers(run[after], "ik_target"),
        numbers(run[before], "ik_target"),
    )
    check(
        "the arm on Home has its sliders",
        (posing["source"], posing["shown"]) == ("None", "Home") and set(ARM_LABELS.split("|")) <= set(controls(posing)),
        posing["controls"],
    )
    check(
        "... and the ball can be dragged",
        posing["ik_shown"] == "1" and moved("dropped", "posing") > 0.03,
        moved("dropped", "posing"),
    )
    check(
        "on the view's page there are neither sliders nor the ball",
        (
            run["posing_view"]["controls"] == labels_with_rail(PHYSICS_BAR_LABELS + "|" + VIEW_PAGE_LABELS)
            and run["posing_view"]["ik_shown"] == "0"
        ),
        run["posing_view"]["controls"],
    )
    check(
        "... and back on Home both, for the same arm",
        (
            (run["posing_home"]["ik_shown"], run["posing_home"]["picked"]) == ("1", "SO-101")
            and moved("dropped_again", "posing_home") > 0.03
        ),
        moved("dropped_again", "posing_home"),
    )

    folder = make_folder(root, "tabs-motors", {"wave": wave_samples(8)})
    run = simulate(folder, port, [
        *play_on_real_arm(), "wait 2.5", "key tab", "wait 0.2", "state playing",
        "click-on Stop: back to rest", "wait 0.3", "state stopping",
        *WAIT_UNTIL_REAL_ARM_RESTS, "state stopped", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    playing = run["playing"]
    check(
        "with the motors on and the menu hidden, the way to stop the arm is on screen",
        (playing["motors_on"], playing["menu_open"]) == ("1", "0") and "Stop: back to rest" in controls(playing),
        playing["controls"],
    )
    check(
        "... and it sends the arm back to rest",
        run["stopping"]["asked_to_finish"] == "1" and run["stopped"]["motors_on"] == "0",
        run["stopped"]["status"],
    )

    folder = make_folder(root, "tabs-mouse", {"wave": wave_samples(4)})
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        "drag 1000 780 1100 740", "wait 1.6", "state over_menu",
        "click 1244 238", "wait 0.1", "state other",
        "click 1244 238", "wait 0.1", "state hidden",
        "drag 1000 500 1100 540", "wait 1.6", "state over_view",
        "click 1244 777", "wait 0.1", "state shown",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal(
        "dragging over the menu does not turn the camera",
        run["over_menu"]["heading_deg"],
        run["start"]["heading_deg"],
    )
    check(
        "clicking an icon goes to its page",
        (run["other"]["shown"], run["other"]["menu_open"]) == ("View", "1"),
        run["other"]["shown"],
    )
    check("... and clicking it again hides the page", not is_open(run["hidden"]), run["hidden"]["menu_open"])
    check(
        "dragging where the page was then turns the camera",
        run["over_view"]["heading_deg"] != run["start"]["heading_deg"],
        run["over_view"]["heading_deg"],
    )
    check(
        "the button at the bottom brings the page back",
        (run["shown"]["shown"], run["shown"]["menu_open"]) == ("View", "1"),
        run["shown"]["shown"],
    )

    run = simulate(folder, port, [
        *OPEN_REAL_ARM_SECTION, "click-on Follow live arm", "click-on View", WAIT_FOR_ARM_SCRIPT, "wait 1.5",
        "shot top", "wait 0.2", "wheel 700 270 -6", "wait 0.2", "shot down", "wait 0.2", "wheel 700 270 50", "wait 0.2",
        "shot up", "wait 0.2", "wheel 200 200 -6", "wait 0.2", "shot elsewhere", "wait 0.2", "state pinned",
        "quit",
    ], STUDIO_STYLE + ["--size", 800, 280])
    check.ran_clean(run)
    shots = {}
    for name in ("top", "down", "up", "elsewhere"):
        width, height, rows = png_pixels(folder / f"{name}.png")
        left = 3 * (width * (800 - menu_width_points(800)) // 800 + 2)
        shots[name] = [row[left:] for row in rows]
    message = next(text for text in menu_texts(run["pinned"]) if text.words.startswith("Live"))
    button = next(text for text in menu_texts(run["pinned"]) if text.words == "Stop following")
    pinned = height * int(button.bottom + 8) // 280
    without_rate = height * int(message.bottom + 2) // 280
    check("in a low window the wheel scrolls the menu", shots["down"][pinned:] != shots["top"][pinned:], "")
    check(
        "... all but what is pinned above the page: the message and its Stop button",
        shots["down"][without_rate:pinned] == shots["top"][without_rate:pinned],
        "",
    )
    check("... and back, no further than the top", shots["up"][pinned:] == shots["top"][pinned:], "")
    check("... and not when the mouse is over the view", shots["elsewhere"][pinned:] == shots["top"][pinned:], "")

    run = simulate(folder, port, ["wait 0.3", "state s", "quit"], STUDIO_STYLE + ["--hide-menu"])
    check(
        "--hide-menu starts with it hidden",
        run.code == 0 and run["s"]["menu_open"] == "0",
        f"exit {run.code}: {run.err[-200:]}",
    )
    run = simulate(folder, port, ["wait 2.5", "state s", "quit"], STUDIO_STYLE + ["--press", "|"])
    check("--press | presses Tab", run.code == 0 and run["s"]["menu_open"] == "0", f"exit {run.code}: {run.err[-200:]}")


def pages(check, root, port):
    long_name = "a recording's long name"[:22]
    folder = make_folder(root, "pages", {"wave": wave_samples(8), long_name: wave_samples(4)})
    names = RAIL_LABELS.split("|")[1:-1]
    for size in ((1280, 800), (900, 600)):
        run = simulate(folder, port, [
            "wait 0.3", "state Home",
            *(step for name in names for step in (f"click-on {name}", "wait 0.1", f"state {name}")), "click-on Home",
            f"click-on {long_name}", "wait 0.1", "state recording",
            "click-on Rename", "wait 0.1", "state renaming",
            "key esc", "click-on Delete recording", "wait 0.1", "state deleting",
            "click-on Cancel", "click-on Speed", "wait 0.1", "state speeds",
            "click-on Speed", "click-on Gravity like on", "wait 0.1", "state gravities",
            "click-on Gravity like on", *OPEN_REAL_ARM_SECTION, "state arm",
            *play_recording(long_name), "state plays",
            "untick Physics", "click-on Play physics", "wait 0.6", "state playing",
            "click-on World", "wait 0.1", "state playing_world",
            "click-on Reset", "wait 0.1", "state stopped",
            "click-on Home", *TICK_REAL_ARM, "click-on Play physics", "wait 0.1", "state asked",
            "click-on Cancel", *UNTICK_REAL_ARM, *ADD_BOX, "wait 0.1", "state box",
            "click-on More", "wait 0.1", "state more",
            "quit",
        ], STUDIO_STYLE + ["--size", *size])
        check.ran_clean(run)
        for name, state in run.states.items(): check_tidy(check, f"{size[0]} x {size[1]}, {name}", state)
        check(
            f"{size[0]} x {size[1]}: the 3D view has at least half of the window",
            number(run["Home"], "view_width") >= size[0] / 2,
            run["Home"]["view_width"],
        )
    with_bar = [name for name in ["Home", *names] if set(PHYSICS_BAR_LABELS.split("|")) <= set(controls(run[name]))]
    check.equal(
        "the bar for playing is on every page but the one for the keys",
        with_bar,
        ["Home", "Toolbox", "World", "View", "Settings"],
    )
    check(
        "... in the same place on each",
        len({tuple((text.words, text.left, text.top) for text in menu_texts(run[name])[:5]) for name in with_bar}) == 1,
        "",
    )
    check(
        "Play stands once, also for a recording",
        all(
            controls(run[name]).count("Play physics") == 1 and "Play" not in controls(run[name])
            for name in (*with_bar, "recording", "plays")
        ),
        "",
    )
    world = run["playing_world"]
    check(
        "on every page one sees what plays, and stops it",
        world["jobs_going"] == "1" and {"Pause physics", "Reset"} <= set(controls(world)),
        (world["jobs_going"], world["controls"]),
    )
    check.equal(
        "... and nothing plays once it is stopped",
        (run["stopped"]["jobs_on"], run["stopped"]["pinned"]),
        ("0", ""),
    )


def stop_keys(check, root, port):
    folder = make_folder(root, "stop-keys", {"wave": wave_samples(8)})
    motors = lambda state: (state["shown"], state["motors_on"], state["asked_to_finish"])

    def press_on(page: str, key: str) -> list[str]:
        go = [] if page == "Home" else [f"click-on {page}", "wait 0.1"]
        return [
            "click-on Play physics", "click-on Switch the motors on and play", "wait-for play_total 7.99 20", "wait 0.3", *go, f"state {page}_before",
            f"key {key}", "wait 0.1", f"state {page}",
        ]

    begin = [*OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, *play_recording("wave")]
    at_rest = ["wait-for motors_on 0 20", "wait 0.2", "click-on View", "click-on Home"]
    pages_there = ("Home", "Toolbox", "World", "View", "Settings", "Keys")
    for key in ("space", "esc"):
        run = simulate(folder, port, [
            *begin, *(step for page in pages_there for step in (*press_on(page, key), *at_rest)), "state still_here",
            "quit",
        ], STUDIO_STYLE, timeout=240)
        check.ran_clean(run)
        check(
            f"{key}: the window is still open after the last one",
            (
                run.states.get("still_here", {}).get("motors_on") == "0"
                and run.out.count("[arm] Back at rest.") == len(pages_there)
            ),
            run.out[-200:],
        )
        for page in pages_there:
            before, after = run[page + "_before"], run[page]
            check(
                f"{key} on {page} sends the arm back to rest",
                motors(before) == (page, "1", "0") and after["asked_to_finish"] == "1",
                (motors(before), motors(after)),
            )
    drive = [
        "click-on Sliders", "slide Elbow 0.4", "wait 0.1", "click-on Switch the motors on", WAIT_FOR_ARM_SLIDERS,
        "slide Elbow 0.4", "wait 0.8",
    ]
    places = {
        **{page: [f"click-on {page}"] for page in ("Toolbox", "World", "View", "Keys")},
        "Home": [],
        "hidden": ["key tab"],
    }
    run = simulate(folder, port, [
        *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM,
        *(
            step
            for name, go in places.items()
            for step in (
                *drive,
                *go,
                "wait 0.1",
                f"state {name}_before",
                "key esc",
                "wait 0.1",
                f"state {name}",
                "key esc",
                "wait 0.1",
                f"state {name}_again",
                "wait-for motors_on 0 20",
                "wait 0.2",
                *(go if name == "hidden" else ["click-on View", "click-on Home"]),
                "click-on SO-101",
            )
        ),
        "state still_here",
        "quit",
    ], STUDIO_STYLE, timeout=240)
    check.ran_clean(run)
    asks = lambda state: (state["source"], state["motors_on"], state["asked_to_finish"])
    for name in places:
        seen = [asks(run[state]) for state in (f"{name}_before", name, f"{name}_again")]
        check.equal(
            f"sliders, {name}: Esc sends the arm back to rest, and the window stays open",
            seen,
            [("Edit", "1", "0"), ("Edit", "1", "1"), ("Edit", "1", "1")],
        )
    check(
        "sliders: it got there each time",
        run.out.count("[arm] Back at rest.") == len(places) and run["still_here"]["motors_on"] == "0",
        run.out[-200:],
    )


def esc_never_closes(check, root, port):
    folder = make_folder(root, "esc", {"wave": wave_samples(20)})
    names = RAIL_LABELS.split("|")[:-2]
    twice = lambda name: ["key esc", "key esc", "wait 0.1", f"state {name}"]
    run = simulate(folder, port, [
        "wait 0.3",
        *(step for name in names[1:] + names[:1] for step in (f"click-on {name}", "wait 0.1", *twice(name))),
        "click-on Keys", "wait 0.1", "state keys_open",
        *twice("keys_away"), "key tab", *twice("hidden"), "key tab", *ADD_BOX, "wait 0.1", "state picked",
        *twice("let_go"), *OPEN_REAL_ARM_SECTION, "click-on Follow live arm", WAIT_FOR_ARM_SCRIPT, *twice("live"),
        "click-on Stop following", "wait-for source None 5", *PICK_ARM, *play_recording("wave"), "untick Physics",
        "click-on Play physics", "wait 0.3", *twice("recording"), "click-on Reset", "wait 0.1", *twice("page"), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name in names: check.equal(f"{name}: it stays open, on that page", run.states.get(name, {}).get("shown"), name)
    check.equal(
        "Esc puts the keys away, and the page before them is back",
        (run["keys_open"]["shown"], run["keys_away"]["shown"]),
        ("Keys", "Home"),
    )
    check.equal("with the menu hidden too", run["hidden"]["menu_open"], "0")
    check(
        "what is picked is let go, and stays",
        run["picked"]["picked"] == "box-1" and run["let_go"]["picked"] == "" and "box-1" in added_parts(run["let_go"]),
        (run["picked"]["picked"], run["let_go"]["picked"]),
    )
    for name, source, going in (("live", "Live", "0"), ("recording", "None", "1"), ("page", "None", "0")):
        check.equal(f"{name}: goes on as it was", (run[name]["source"], run[name]["jobs_going"]), (source, going))


def select_lets_go(check, root, port):
    folder = make_folder(root, "select", {})
    tools = ("Move", "Scale", "Rotate", "Select")
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, "wait 0.1", "state built",
        *(
            step
            for tool in tools
            for step in (
                f"click-on {tool}", "click-on box-1", "wait 0.1", f"state {tool}_picked",
                "click-on Select", "wait 0.1", f"state {tool}_let_go",
            )
        ),
        "dragpart box-1 0 0", "wait 1.6", "state clicked",
        "click-on Move", "wait 0.1", "state kept",
        "click-on Play physics", "wait 0.2", "click-on Select", "wait 0.1", "state playing",
        "click-on Reset", "wait 0.1", "click-on SO-101", "wait 0.1", "state arm",
        "click-on Select", "wait 0.1", "state arm_let_go",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for tool in tools:
        before, after = run[f"{tool}_picked"], run[f"{tool}_let_go"]
        check.equal(
            f"from {tool}: what was picked is let go",
            (before["tool"], before["picked"], after["tool"], after["picked"]),
            (tool.lower(), "box-1", "select", ""),
        )
        check(
            f"from {tool}: ... and the world is as it was",
            all(after[key] == run["built"][key] for key in ("parts", "undo_steps")),
            after["parts"],
        )
    check.equal("a click in the view picks it again", run["clicked"]["picked"], "box-1")
    check.equal("another tool keeps it", (run["kept"]["tool"], run["kept"]["picked"]), ("move", "box-1"))
    check.equal("the arm is let go as well", (run["arm"]["picked"], run["arm_let_go"]["picked"]), ("SO-101", ""))
    check.equal("so it is while physics plays", (run["playing"]["physics"], run["playing"]["picked"]), ("playing", ""))


def dock_says_branch(check, root, port):
    folder = make_folder(root, "dock", {})
    names = list((SIMULATOR.parent / "named").iterdir())
    if not check("the build gave it one second name", len(names) == 1 and names[0].samefile(SIMULATOR), names): return
    program = subprocess.Popen([
        str(names[0]),
        "--port",
        str(port),
        "--streamer",
        str(folder / "streamer"),
        "--do",
        f"wait 0.3; state {folder / 'states' / 'started.txt'}; wait 60; quit",
        *STUDIO_STYLE,
    ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        said, until = "", time.time() + 20
        while time.time() < until and not ('"' in said and (folder / "states" / "started.txt").exists()):
            time.sleep(0.3)
            said = subprocess.run(
                ["lsappinfo", "info", "-only", "name", str(program.pid)],
                capture_output=True,
                text=True,
            ).stdout
    finally:
        program.kill()
        program.wait()
    state = dict(
        line.split("=", 1)
        for line in (folder / "states" / "started.txt").read_text().splitlines()
        if "=" in line
    )
    name = re.match(r'(?:"LSDisplayName"=)?"([^"]*)"', said.strip())
    check(
        "macOS calls it as the title does",
        name and name[1] == state["branch"].replace("/", "-"),
        (said, state["branch"]),
    )


def stop_before_sliders(check, root, port):
    unfolded = "[T.REST[0], T.REST[1] + 1900, T.REST[2] - 1900, *T.REST[3:]]"
    changes = {
        "slow to connect": ("import argparse, sys, time\n", "import argparse, sys, time\ntime.sleep(6)\n"),
        "not folded": ("T.FakeBus(Now(), T.REST)", f"T.FakeBus(Now(), {unfolded})"),
    }
    switch_on = ["slide Elbow 0.4", "wait 0.1", "click-on Switch the motors on", "wait 0.3"]
    for name, (usual, changed) in changes.items():
        folder = make_folder(root, name.replace(" ", "-"), {})
        script = folder / "streamer" / "drive_arm.py"
        assert usual in script.read_text()
        script.write_text(script.read_text().replace(usual, changed))
        run = simulate(folder, port, [
            *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, *switch_on, "state Home",
            "click-on World", "wait 0.1", "state World",
            "key tab", "wait 0.1", "state hidden",
            "click-on Stop: back to rest", "wait 0.1", "state pressed",
            "wait-for motors_on 0 40", "wait 0.1", "state at_rest",
            "key tab", *PICK_ARM, *switch_on, "wait-for have_ranges 1 40", "wait 0.1", "state sliders",
            "click-on Stop: back to rest", "wait 0.1", "state stopped",
            "wait-for motors_on 0 40", "quit",
        ], STUDIO_STYLE, timeout=150)
        check.ran_clean(run)
        for where in ("Home", "World", "hidden"):
            state = run[where]
            check(
                f"{name}, {where}: the arm can be stopped before there are sliders",
                (state["motors_on"], state["have_ranges"]) == ("1", "0") and "Stop: back to rest" in controls(state),
                (state["have_ranges"], state["controls"]),
            )
        check(
            f"{name}: the button sends the arm to rest",
            run["pressed"]["asked_to_finish"] == "1" and "Stop: back to rest" not in controls(run["pressed"]),
            (run["pressed"]["asked_to_finish"], run["pressed"]["controls"]),
        )
        check(
            f"{name}: ... where it arrives",
            run["at_rest"]["status"].startswith("The arm is back at rest and its motors are off."),
            run["at_rest"]["status"],
        )
        check(
            f"{name}: once there are sliders the button is the same, and stands above them",
            controls(run["sliders"])[0] == "Stop: back to rest" and "Elbow" in controls(run["sliders"]),
            run["sliders"]["controls"],
        )
        check.equal(f"{name}: ... and works", run["stopped"]["asked_to_finish"], "1")


def one_stop(check, root, port):
    folder = make_folder(root, "one-stop", {"wave": wave_samples(20)})
    bar, pages_with_bar = set(PHYSICS_BAR_LABELS.split("|")), ("Home", "Toolbox", "World", "View")
    look = lambda when: [
        step
        for page in pages_with_bar
        for step in (f"click-on {page}", "wait 0.1", f"state {when}, {page}")
    ]
    stops = lambda state: [text.words for text in menu_texts(state) if re.match(r"Stop\b", text.words)]
    asked, on_arm = "while it is asked about the motors", "while the arm plays"
    said = {asked: [], on_arm: ["Stop: back to rest"]}
    on_screen, live = "while a recording plays on screen", "while it follows the arm"
    run = simulate(folder, port, [
        "wait 0.3", *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, *play_recording("wave"), "wait-for looks_for_stop 0 60", "click-on Keys",
        *look("at first"), "click-on Home", "click-on Play physics", "click-on Keys", *look(asked),
        "click-on Switch the motors on and play", WAIT_FOR_ARM_SCRIPT, "wait 1.5", "click-on Keys", *look(on_arm),
        "click-on Stop: back to rest", "wait 0.1", "state returning",
        "wait-for motors_on 0 30", "wait 0.1", "click-on Keys", *look("with the arm at rest"), *PICK_ARM,
        *UNTICK_REAL_ARM, "untick Physics", "click-on Keys", *look("before it plays"),
        "click-on Play physics", "wait 0.5", "click-on Keys", *look(on_screen), "click-on Reset", "wait 0.1",
        "click-on Keys", *look("with the recording stopped"), *PICK_ARM, "click-on Follow live arm", "wait 0.5",
        "click-on Keys", *look(live), "click-on Stop following", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for when, words in said.items():
        for page in pages_with_bar:
            state = run[f"{when}, {page}"]
            check(
                f"{page} {when}: the bar is {'away' if when == asked else 'under it'}",
                (
                    not bar & set(controls(state)) if when == asked else controls(state)[0] == "Stop: back to rest"
                    and bar <= set(controls(state))
                ),
                state["controls"],
            )
            check(
                f"{page} {when}: ... and Space is said to do nothing else",
                "Space" not in [text.words for text in menu_texts(state)],
                [text.words for text in menu_texts(state)][:12],
            )
            check.equal(f"{page} {when}: ... and says Stop {len(words)} times", stops(state), words)
    check(
        "on its way to rest nothing says Stop any more",
        run["returning"]["motors_on"] == "1" and not stop_buttons(run["returning"]),
        run["returning"]["controls"],
    )
    for page in pages_with_bar:
        plays_now, follows = run[f"{on_screen}, {page}"], run[f"{live}, {page}"]
        check(
            f"{page} {on_screen}: the bar pauses and resets it, and nothing else does",
            {"Pause physics", "Reset"} <= set(controls(plays_now)) and not stops(plays_now),
            (plays_now["controls"], stops(plays_now)),
        )
        check.equal(f"{page} {live}: one thing says Stop", stops(follows), ["Stop following"])
    placed = lambda state: [(text.words, text.left, text.top) for text in menu_texts(state)]
    for before, when in (("at first", "with the arm at rest"), ("before it plays", "with the recording stopped")):
        for page in pages_with_bar:
            state = run[f"{when}, {page}"]
            check(
                f"{page} {when}: the bar is back in its place",
                bar <= set(controls(state)) and placed(state) == placed(run[f"{before}, {page}"]),
                menu_texts(state)[:6],
            )

    with streaming(port, REST_POSE):
        run = simulate(folder, port, ["wait 2.6", "state outside", "quit"], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "a streamer from outside the window cannot be stopped here, so the bar stays",
        run["outside"]["pinned"].startswith("Receiving ") and bar <= set(controls(run["outside"])),
        (run["outside"]["pinned"], run["outside"]["controls"]),
    )


def home_many_parts(check, root, port):
    folder = make_folder(root, "home-many", {})
    run = simulate(folder, port, [
        "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), *ADD_BOX, "click-on Save", "wait 0.1", WAIT_FOR_FILES,
        "state saved",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    saved = (folder / "scenes" / "world-01" / "scene.xml").read_text()
    box = re.search(r'<part name="box-1".*?/>', saved, re.S).group(0)
    names = [f"Wide wooden workbench block number {n:03d}" for n in range(1, 119)]
    at = lambda n: (f"{-0.6 + 0.05 * (n % 12):.3f}", f"{0.3 + 0.05 * (n // 12):.3f}")
    placed = lambda n, name: re.sub(
        r' up="[^"]*"',
        ' up="0"',
        re.sub(
            r' y="[^"]*"',
            f' y="{at(n)[1]}"',
            re.sub(r' x="[^"]*"', f' x="{at(n)[0]}"', box.replace("box-1", name)),
        ),
    )
    (folder / "scenes" / "many").mkdir()
    (folder / "scenes" / "many" / "scene.xml").write_text(
        saved.replace(box, "\n".join(placed(n, name) for n, name in enumerate(names)))
    )
    for size, over_tree in (((1280, 800), "1000 400"), ((900, 600), "640 400")):
        run = simulate(folder, port, [
            "wait 0.3", *open_world("many"), "wait 0.2", "state top",
            f"wheel {over_tree} -20", "wait 0.2", "state middle",
            f"wheel {over_tree} -400", "wait 0.2", "state bottom",
            f"click-on {names[-1]}", "state last_picked",
            f"wheel {over_tree} 400", "wait 0.2", "state top_again",
            "click-on Copy", "state full",
            "key delete", "click-on Undo", "wait 0.2", "state scrolled_by_itself",
            FOCUS_SEARCH, "wait 0.1", "type ^number 07", "state found",
            "click-on More", f"wheel {over_tree.split()[0]} 130 -400", "wait 0.2", "state page_end",
            "quit",
        ], STUDIO_STYLE + ["--size", *size])
        check.ran_clean(run)
        what = f"{size[0]} x {size[1]}"
        check(
            f"{what}: all 120 are there",
            len(things(run["top"])) == 120 and not run["top"]["inside_each_other"],
            (len(things(run["top"])), run["top"]["status"]),
        )
        check(
            f"{what}: the tree shows the first of them",
            explorer_rows(run["top"])[:4] == ["Workspace", "SO-101", "table", names[0]],
            explorer_rows(run["top"]),
        )
        check(
            f"{what}: the wheel over the tree goes on through them",
            (
                explorer_rows(run["middle"])
                and set(explorer_rows(run["middle"])) <= set(names)
                and names[0] not in explorer_rows(run["middle"])
            ),
            explorer_rows(run["middle"]),
        )
        check(
            f"{what}: ... to the last one",
            explorer_rows(run["bottom"])[-1] == names[-1],
            explorer_rows(run["bottom"]),
        )
        again = explorer_rows(run["top_again"])
        check(f"{what}: ... and back", len(again) >= 4 and again == explorer_rows(run["top"])[:len(again)], again)
        heads = [
            [text.top for text in menu_texts(run[name]) if text.words == "Explorer"]
            for name in ("top", "middle", "bottom")
        ]
        check(f"{what}: ... while the page stays", heads[0] and heads[0] == heads[1] == heads[2], heads)
        check(
            f"{what}: no more than 120 can be added",
            len(things(run["full"])) == 120 and "120 parts at most" in run["full"]["status"],
            run["full"]["status"],
        )
        check(
            f"{what}: a part that is picked elsewhere comes into sight",
            run["scrolled_by_itself"]["picked"] == names[-1] and names[-1] in explorer_rows(run["scrolled_by_itself"]),
            explorer_rows(run["scrolled_by_itself"]),
        )
        check(
            f"{what}: the search finds those with 07 in their number, and shows them from the first",
            (
                len(explorer_rows(run["found"])) >= 5
                and explorer_rows(run["found"]) == names[69:69 + len(explorer_rows(run["found"]))]
            ),
            explorer_rows(run["found"]),
        )
        check(
            f"{what}: a long name ends in dots",
            any(text.words.startswith("Wide wooden") and text.words.endswith("...") for text in menu_texts(run["top"])),
            "",
        )
        check(
            f"{what}: the page can be scrolled down to the last property",
            menu_says(run["page_end"], "Anchored") and "Density" in controls(run["page_end"]),
            menu_texts(run["page_end"])[-6:],
        )
        for name, state in run.states.items(): check_tidy(check, f"{what}, {name}", state)


def home_tidy(check, root, port):
    folder = make_folder(root, "home-tidy", {"wave": wave_samples(4), "lap": wave_samples(4)})
    for size, over_page in (((1280, 800), "1000 130"), ((900, 600), "640 130")):
        end = lambda name: [
            f"wheel {over_page} -400", "wait 0.2", f"state {name}_end",
            f"wheel {over_page} 400", "wait 0.2",
        ]
        run = simulate(folder, port, [
            "wait 0.3", "state scene",
            *end("scene"), *ADD_BOX, "state box",
            *end("box"), "click-on More", "click-on More colors", "click-on Material", "state box_open",
            *end("box_open"), "key esc", "click-on table", "wait 0.1", "state table",
            *end("table"), "click-on SO-101", "state robot",
            *end("robot"), "click-on Real arm", "wait 0.1", "state real_arm",
            *end("real_arm"), *play_recording("wave"), "state plays",
            *end("plays"), "click-on Grab a thing", "wait 0.1", "state grab_list",
            "click-on SO-101", "click-on Wrist flex", "state joint",
            *end("joint"), "click-on Settings", "wait 0.1", "state settings", *end("settings"), "click-on World", "wait 0.1", "state choosing",
            "quit",
        ], STUDIO_STYLE + ["--size", *size])
        check.ran_clean(run)
        what = f"{size[0]} x {size[1]}"
        for name, state in run.states.items(): check_tidy(check, f"{what}, {name}", state)
        for name, last in {
            "scene": "Delete",
            "box": "Anchored",
            "box_open": "Anchored",
            "table": "Anchored",
            "real_arm": "Record by hand",
            "settings": "Wrist camera",
        }.items():
            check(
                f"{what}, {name}: the end of the page can be reached",
                menu_says(run[name + "_end"], last),
                menu_texts(run[name + "_end"])[-4:],
            )
