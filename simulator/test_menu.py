#!/usr/bin/env python3

import colorsys
import contextlib
import itertools
import math
import os
import pathlib
import re
import shutil
import socket
import subprocess
import sys
import threading
import time
import typing

from camera import (
    FIELD_OF_VIEW_DEGREES, VIEWS_LOOK_AT, Eye, add, all_close, camera_in_gripper_axes, check_looks_from, cross, degrees,
    dot, link_poses, place_around_arm, turned_axes,
)
from menu_state import (
    added_parts, arms_that_follow, check_tidy, controls, difference, explorer_rows, handles_on_screen,
    labels_in_section, largest_difference, materials, menu_says, menu_texts, menu_width_points, number, numbers,
    stop_buttons, table_size_and_place, table_top_cm, things, toolbox_tiles, window_says,
)
from menu_steps import (
    ADD_BOX, ARM_LABELS_WITH_A_RECORDING, DELETE_ARM, FOCUS_PART_NAME, FOCUS_SCENE_NAME, FOCUS_SEARCH,
    FOCUS_TOOLBOX_SEARCH, GO_TO_WORLD_PAGE, GRID_LABEL, HOME_PAGE_LABELS, JOINT_LABELS, JOINT_NAMES, LIGHT_LABELS,
    LOOK_FROM, LOW_LEGLESS_TABLE, NEW_WORLD, NO_ARM_MESSAGE, OPEN_REAL_ARM_SECTION, PHYSICS_BAR_LABELS, PICK_ARM,
    RAIL_LABELS, REAL_ARM_LABELS, RECORDINGS_SECTION_LABELS, RECORDING_LABELS, SMALL_TABLE, STYLE_LABELS,
    SWITCH_MOTORS_ON, VIEW_PAGE_LABELS, WAIT_FOR_CAMERA, WAIT_FOR_FILES, add_from_toolbox, labels_with_rail, open_world,
    play_on_real_arm, play_recording, save_as, set_material, set_table, type_in,
)
from pictures import highlighted_labels, png_pixels, png_size
from simulator_run import (
    ELBOW, GRIPPER, LIFT, PAN, REST_POSE, ROLL, SIMULATOR, STL_BYTES_PER_TRIANGLE, STL_HEADER_BYTES, STREAMER,
    STUDIO_STYLE, WRIST, TemporaryDisk, chosen_scenarios, make_folder, only_alone_or_only_shared,
    rest_of_pretend_servos, run_in_turns, simulate, wave_samples, write_recording, write_stl,
)

import play_on_arm
import stream_angles
import test_play_on_arm

HERE = pathlib.Path(__file__).resolve().parent

ARM_LABELS = "Hold still|Sliders|Recording|" + JOINT_LABELS + "|Grab a thing|Back to rest|Wrist view (5)"


def idle_views_pictures(check, root, port):
    folder = make_folder(root, "idle", {"older": wave_samples(4), "newer": wave_samples(8)})
    log = folder / "frames.csv"
    run = simulate(folder, port, [
        "state idle",
        "key 2", WAIT_FOR_CAMERA, "state front",
        "key 3", WAIT_FOR_CAMERA, "state side",
        "key 4", WAIT_FOR_CAMERA, "state top",
        "key 1", WAIT_FOR_CAMERA, "state home",
        "click-on View", "state view_page",
        "click-on Front (2)", WAIT_FOR_CAMERA, "state front_button",
        "click-on Top (4)", WAIT_FOR_CAMERA, "state top_button",
        "click-on Side (3)", WAIT_FOR_CAMERA, "state side_button",
        "click-on Home (1)", WAIT_FOR_CAMERA, "state home_button",
        "key p", "wait 0.4", "state after_p",
        "key P", "wait 0.4", "state after_shift_p",
        "click-on Picture (P)", "wait 0.4", "state after_button",
        "click-on World", "state world_page",
        "click-on Keys", "state keys_page",
        *PICK_ARM, "wait 0.1", "state arm_picked",
        "click-on Real arm", "wait 0.1", "state real_arm_open",
        "shot whole", "wait 0.3", "click-on Workspace", "click-on View",
        *(step for n in (4, 3, 2, 5, 1) for step in (f"key keypad-{n}", WAIT_FOR_CAMERA, f"state keypad_{n}")), "key 5",
        "wait 0.1", "state wrist",
        "key 4", WAIT_FOR_CAMERA, "state before_r",
        "key r", "wait 0.8", "state after_r",
        "quit",
    ], ["--frame-log", log])
    check.ran_clean(run)
    idle = run["idle"]
    branch = subprocess.run(
        ["git", "-C", str(HERE), "branch", "--show-current"],
        capture_output=True,
        text=True,
    ).stdout.strip()
    check.equal("the title says which branch this is", idle["branch"], branch or f"{HERE.parent.name} (copy)")
    check.equal("starts on the main page with nothing running", (idle["page"], idle["source"]), ("Main", "None"))
    check(
        "nothing is said to arrive or to be wrong",
        (idle["pinned"], idle["status_is_warning"]) == ("", "0"),
        (idle["pinned"], idle["status"]),
    )
    check.equal("the chip over the view says Idle", idle["following"], "Idle")
    check.equal("it opens on Home", idle["shown"], "Home")
    check.equal(
        "Home has exactly its controls, with the recordings of this world",
        idle["controls"],
        labels_with_rail(
            HOME_PAGE_LABELS.replace(
                RECORDINGS_SECTION_LABELS,
                "Recordings of this world|newer|older|" + RECORDING_LABELS,
            )
        ),
    )
    arm = run["arm_picked"]
    check.equal(
        "with the arm picked its Move section has exactly its controls",
        labels_in_section(arm, "Move"),
        ARM_LABELS.split("|"),
    )
    check.equal("... the section of the real arm is folded", labels_in_section(arm, "Real arm"), [])
    check.equal(
        "... and has exactly its own once it is open",
        labels_in_section(run["real_arm_open"], "Real arm"),
        REAL_ARM_LABELS.split("|"),
    )
    check.equal(
        "... and the view's",
        run["view_page"]["controls"],
        labels_with_rail(PHYSICS_BAR_LABELS + "|" + VIEW_PAGE_LABELS),
    )
    check(
        "... and the world's",
        run["world_page"]["controls"].startswith(PHYSICS_BAR_LABELS + "|World|Save|New|Your worlds|"),
        run["world_page"]["controls"],
    )
    check.equal(
        "the keys' page is only to be read, and closed",
        run["keys_page"]["controls"],
        labels_with_rail("Keys|Close"),
    )
    listed = [entry.split(":") for entry in idle["recordings"].split("|")]
    check("recordings are listed newest first", [name for name, _ in listed] == ["newer", "older"], idle["recordings"])
    check.near("the list knows how long the newer one lasts", float(listed[0][1]), 8 - 1 / 120, 0.02)
    check.near("... and the older one", float(listed[1][1]), 4 - 1 / 120, 0.02)
    check.equal(
        "the sliders, Play and Record leave the real arm alone until one ticks it",
        (idle["edit_real_arm"], idle["with_real_arm"], idle["record_real_arm"]),
        ("0", "0", "0"),
    )
    check.equal("no ball is shown with nothing picked", idle["ik_shown"], "0")

    for name, key in (("home", "1"), ("front", "2"), ("side", "3"), ("top", "4")):
        check_looks_from(check, run[name], name, key)
    for key, button in (
        ("home", "home_button"),
        ("front", "front_button"),
        ("side", "side_button"),
        ("top", "top_button"),
    ):
        check(
            f"the {key} button does what its key does",
            run[key]["eye"] == run[button]["eye"] and run[key]["pitch_deg"] == run[button]["pitch_deg"],
            run[button]["eye"],
        )
    for n, name in enumerate(("home", "front", "side", "top"), 1):
        check(
            f"{n} on the number pad does so too",
            run[f"keypad_{n}"]["eye"] == run[name]["eye"] and run[f"keypad_{n}"]["pitch_deg"] == run[name]["pitch_deg"],
            run[f"keypad_{n}"]["eye"],
        )
    check.equal(
        "5 looks from the wrist, on the number pad too",
        (run["wrist"]["from_wrist"], run["keypad_5"]["from_wrist"]),
        ("1", "1"),
    )
    check(
        "R does nothing without a new object",
        run["after_r"]["eye"] == run["before_r"]["eye"] == run["top"]["eye"] and run["after_r"]["shown"] == "View",
        (run["before_r"]["eye"], run["after_r"]["eye"]),
    )
    listed_keys = [text.words for text in menu_texts(run["keys_page"])]
    for key, what in (
        ("1 to 5", "Home, front, side, top, wrist"),
        ("R", "Turn a thing before you put it down"),
        ("G", "10 cm grid on what is picked"),
        ("Esc", "Let go, or say no. It never"),
    ):
        check(
            f"the list of keys says what {key} does",
            key in listed_keys and listed_keys[listed_keys.index(key) + 1].startswith(what),
            listed_keys,
        )
    check("... and nothing of quitting", not any(re.search(r"[Qq]uit", words) for words in listed_keys), listed_keys)
    check.equal("the home view is where the camera started", run["home"]["eye"], idle["eye"])

    width, height = (int(v) for v in idle["window"].split())
    whole = png_size(folder / "whole.png")
    scale = whole[0] // width
    check.equal("a picture of the whole window is the window's size", whole, (width * scale, height * scale))
    shots = sorted((folder / "shots").glob("*.png"))
    check("P, Shift-P and the button saved three pictures", len(shots) == 3, [p.name for p in shots])
    sizes = sorted(png_size(p) for p in shots)
    view = ((width - menu_width_points(width)) * scale, height * scale)
    check.equal("two are of the 3D view alone and one is of the whole window", sizes, sorted([view, view, whole]))
    check(
        "each picture is named by date and time",
        all(p.name.startswith("so101-20") for p in shots),
        [p.name for p in shots],
    )
    for name in ("after_p", "after_shift_p", "after_button"):
        check(
            f"{name}: the picture's name shows over the view",
            run[name]["toast"].startswith("Saved screenshots/so101-"),
            run[name]["toast"],
        )

    rows = [line.split(",") for line in log.read_text().splitlines()]
    check.equal("the frame log has its seven columns", rows[0], [
        "t_s", "frame_ms", "work_ms", "sample_seq", "sample_age_ms", "traced", "traced_width",
    ])
    frames = [[float(v) if v else None for v in row] for row in rows[1:]]
    drawn = int(run.out.split("Drew ")[1].split(" frames")[0])
    check(
        "it has a line for every frame but the last",
        len(frames) == drawn - 1,
        f"{len(frames)} lines, {drawn} frames",
    )
    check("its times go forwards", all(b[0] > a[0] for a, b in zip(frames, frames[1:])), "")
    check("a frame's start plus its length is the next frame's start",
      all(abs(a[0] + a[1] / 1000 - b[0]) < 2e-4 for a, b in zip(frames, frames[1:])), "")
    check("the program's own work is never longer than the frame", all(0 <= f[2] <= f[1] + 0.01 for f in frames),
      max(f[2] - f[1] for f in frames))
    check("no sample is logged when none arrived", all(f[3] is None and f[4] is None for f in frames), "")
    check(
        "frame times are summed up on exit",
        "Frame time: median" in run.out and "95th percentile" in run.out,
        run.out[-300:],
    )


def gliding(check, root, port):
    folder = make_folder(root, "gliding", {"wave": wave_samples(4)})
    run = simulate(folder, port, [
        "click-on View", "state start",
        "key 2", "state to_front",
        "wait 0.05", "state front",
        "key 3", "state to_side",
        WAIT_FOR_CAMERA, "state side",
        "key 1", WAIT_FOR_CAMERA, "key 4", "wheel 300 300 1", "state scrolled",
        "wait 0.6", "state scrolled_later",
        "key 1", WAIT_FOR_CAMERA, "key 3", "drag 300 300 400 300", "state dragging",
        "wait 1.5", "state dragged",
        "key 1", WAIT_FOR_CAMERA, "key 2", "hold w 0.3", "wait 0.6", "state walked",
        "key 1", WAIT_FOR_CAMERA, "key 4", "key 2", "state turned_off",
        WAIT_FOR_CAMERA, "state then_front",
        "key 1", WAIT_FOR_CAMERA, "key 4", "key 4", "wait 0.1", "state asked_twice",
        "click-on Front (2)", "state button_to_front",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "a view's key lets the camera go there, and does not put it there",
        run["to_front"]["gliding"] == "1" and run["start"]["gliding"] == "0",
        run["to_front"]["gliding"],
    )
    check(
        "it takes about half a second",
        run["front"]["gliding"] == "0",
        f"still on its way {number(run['front'], 'time') - number(run['start'], 'time') - 0.25:.2f} s after the key",
    )
    check_looks_from(check, run["front"], "front", "it arrives")
    for name, first, last in (("to_front", -55, 0), ("to_side", 0, -90), ("button_to_front", -90, 0)):
        around, above, away = place_around_arm(run[name])
        check(
            f"{name}: a quarter of a second later it is on its way",
            min(first, last) + 5 < around < max(first, last) - 5,
            f"at {around:.0f} degrees, from {first} to {last}",
        )
        check(
            f"{name}: ... round the arm and not through it",
            0.98 < away < 1.02 and above > 11,
            f"{away:.3f} m away, {above:.0f} degrees up",
        )
    check.equal("the button glides as the key does", run["button_to_front"]["gliding"], "1")

    scrolled, later = run["scrolled"], run["scrolled_later"]
    check(
        "scrolling over the view stops it where it is",
        scrolled["gliding"] == "0" and scrolled["eye"] == later["eye"] and scrolled["pitch_deg"] == later["pitch_deg"],
        later["eye"],
    )
    check("... half the way up", 25 < place_around_arm(later)[1] < 80, f"{place_around_arm(later)[1]:.0f} degrees up")
    dragging, dragged = run["dragging"], run["dragged"]
    check(
        "dragging takes over at once",
        dragging["gliding"] == "0" and dragging["eye"] == dragged["eye"] and -85 < place_around_arm(dragged)[0] < -60,
        dragged["eye"],
    )
    turned = (number(dragged, "heading_deg") - place_around_arm(dragged)[0]) % 360 - 180
    check.near("... and turns the view from where it looked by then, and nothing else does", turned, -100 * 0.2, 0.5)
    around, above, away = place_around_arm(run["walked"])
    check(
        "a movement key takes over at once",
        run["walked"]["gliding"] == "0" and -50 < around < -5,
        f"at {around:.0f} degrees",
    )
    check.near("... and walks from there, half a metre a second", away, 1 - 0.3 * 0.5, 0.06)
    check(
        "another view chosen on the way is gone to from there",
        run["turned_off"]["gliding"] == "1" and 22 < place_around_arm(run["turned_off"])[1] < 44,
        f"{place_around_arm(run['turned_off'])[1]:.0f} degrees up",
    )
    check_looks_from(check, run["then_front"], "front", "... and arrived at")
    check.equal("asking twice for the same view does not begin afresh", run["asked_twice"]["gliding"], "0")
    check_looks_from(check, run["asked_twice"], "top", "... it is there in the time of one")

    run = simulate(
        folder,
        port,
        ["wait 0.5", "key 1", "wait 0.8", "state end", "quit"],
        STUDIO_STYLE + ["--press", "3"],
    )
    check.ran_clean(run)
    check_looks_from(check, run["end"], "home", "sent away and back at once, it stays")

    run = simulate(folder, port, [
        "key 2", WAIT_FOR_CAMERA, "wheel 300 200 -0.3 0.9", "key 3", "state old",
        WAIT_FOR_CAMERA, "state old_there",
        "wait 1", "key 2", "wheel 300 200 -0.3 0.3", "state new",
        "wait 0.6", "state new_later",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    old, new, later = run["old"], run["new"], run["new_later"]
    check(
        "the rest of an earlier flick does not stop a glide",
        old["gliding"] == "1" and -85 < place_around_arm(old)[0] < -5,
        (old["gliding"], f"at {place_around_arm(old)[0]:.0f} degrees"),
    )
    check_looks_from(check, run["old_there"], "side", "... it arrives")
    check(
        "a flick that begins on the way does",
        new["gliding"] == "0" and new["eye"] == later["eye"],
        (new["gliding"], new["eye"], later["eye"]),
    )
    check(
        "... half the way along",
        -80 < place_around_arm(later)[0] < -10,
        f"at {place_around_arm(later)[0]:.0f} degrees",
    )

    run = simulate(
        folder,
        port,
        ["wait 0.5", "key 2", "state leaving", WAIT_FOR_CAMERA, "state gone", "quit"],
        STUDIO_STYLE + ["--pose", 0, 0, 0, 0, 0, 0.3, "--camera", 0.18, 0.01, 0.18, 1, 0, 0.18, 38],
    )
    check.ran_clean(run)
    around, above, _ = place_around_arm(run["leaving"])
    check(
        "from the crook of the arm the camera does not leave straight through it",
        run["leaving"]["gliding"] == "1" and not (-1 < around < 6 and 11 < above < 30),
        f"at {around:.0f} degrees, {above:.0f} up",
    )
    check_looks_from(check, run["gone"], "front", "... and arrives all the same")


def camera_faster_with_shift(check, root, port):
    folder = make_folder(root, "shift", {})
    timed = lambda name, seconds=0.8: [f"state {name}", f"wait {seconds}", f"state {name}_end"]
    run = simulate(folder, port, [
        "wait 0.3",
        *(
            step
            for key in ("d", "a", "right", "left")
            for step in (
                f"hold {key} 7",
                "wait 0.2",
                *timed(f"{key}_before"),
                f"hold {'shift' if key in 'da' else 'right-shift'} 2",
                *timed(f"{key}_with"),
                "wait 1.2",
                *timed(f"{key}_after"),
                "wait 2",
            )
        ),
        "hold shift 2", "wait 0.2", *timed("alone"), "key P", "wait 1.5", "hold shift 3", "click-on World",
        FOCUS_SCENE_NAME, "wait 0.1", "hold d 2", "wait 0.1", *timed("typing"), "click-on Keys", "wait 0.1",
        "state keys",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    def speed(name):
        start, end = run[name], run[name + "_end"]
        return math.dist(numbers(start, "eye"), numbers(end, "eye")) / difference(start, end)
    for key in ("d", "a", "right", "left"):
        check.near(f"{key}: the camera moves half a metre a second", speed(f"{key}_before"), 0.5, 0.04)
        check.near(f"{key}: with Shift held, a metre", speed(f"{key}_with"), 1.0, 0.08)
        check.near(f"{key}: ... and half a metre again after that", speed(f"{key}_after"), 0.5, 0.04)
    check.equal("Shift alone moves nothing", speed("alone"), 0)
    (wide, high), shots = numbers(run["alone"], "window"), [png_size(p) for p in (folder / "shots").glob("*.png")]
    check("Shift P still saves the whole window", len(shots) == 1 and shots[0][0] / shots[0][1] == wide / high, shots)
    check(
        "while a name is typed nothing moves the camera",
        run["typing"]["editing"] == "1" and speed("typing") == 0,
        speed("typing"),
    )
    check(
        "the Keys page tells of it",
        menu_says(run["keys"], "W A S D") and menu_says(run["keys"], "Move the camera, faster with Shift"),
        menu_texts(run["keys"]),
    )
    check_tidy(check, "the Keys page", run["keys"])


def wrist_view(check, root, port):
    import numpy as np
    import check_fk

    def is_on_wrist(state, what):
        at, ahead, up = camera_in_gripper_axes(state)
        first = camera_in_gripper_axes(poses["reaching"])
        check.equal(f"{what}: the picture is from the wrist", state["from_wrist"], "1")
        check(
            f"{what}: the camera sits where it sat on the gripper, and is turned as it was",
            max(np.abs(a - b).max() for a, b in zip((at, ahead, up), first)) < 1e-6,
            (at.round(6), ahead.round(6), up.round(6)),
        )
        between_fingertips = np.array([-0.0079, -0.000218121, -0.0981274])
        check(
            f"{what}: it looks at the point between the fingertips",
            (
                np.linalg.norm(np.cross(between_fingertips - at, ahead)) < 1e-4
                and (between_fingertips - at) @ ahead > 0.05
            ),
            (between_fingertips - at).round(6),
        )

    def is_free(state, what, like=None):
        check(
            f"{what}: the picture is from the free view, and upright",
            state["from_wrist"] == "0" and abs(number(state, "roll_deg")) < 1e-9,
            (state["from_wrist"], state["roll_deg"]),
        )
        if like:
            check(
                f"{what}: ... from where it was",
                (
                    all_close(numbers(state, "eye"), numbers(like, "eye"))
                    and abs(number(state, "pitch_deg") - number(like, "pitch_deg")) < 1e-6
                ),
                (state["eye"], like["eye"]),
            )

    folder = make_folder(root, "wrist", {"wave": wave_samples(8)})
    shapes = {
        "reaching": "0 0 0 70 0 0.35",
        "rolled": "0 0 0 70 45 0.35",
        "folded": "10 -60 70 60 90 0.1",
        "aside": "-60 20 -30 20 -120 0.2",
    }
    run = simulate(folder, port, [
        "click-on View", "drag 300 300 400 330", "wait 1.4", "state free",
        "key 5", *(step for name, pose in shapes.items() for step in (f"pose {pose}", f"state {name}")),
        "drag 300 300 300 300", "wait 1.4", "state clicked",
        "drag 300 300 360 300", "wait 1.4", "state dragged",
        "click-on Wrist (5)", "state button",
        "shot button", "hold w 0.3", "wait 0.5", "state walked",
        "key 5", "key 2", WAIT_FOR_CAMERA, "state front",
        "key 5", "click-on Top (4)", WAIT_FOR_CAMERA, "state top",
        "key 1", WAIT_FOR_CAMERA, "state home",
        "drag 300 300 380 280", "wait 1.4", "state before_saving",
        "key 5", *save_as("from the wrist"), "state saved",
        "key 1", WAIT_FOR_CAMERA, "key 5", *open_world("from the wrist"), WAIT_FOR_CAMERA, "state opened",
        "key 5", *PICK_ARM, *play_recording("wave"), "untick Physics", "key space", "wait 1",
        *(f"state playing{n}" for n in range(5)), "key space", "click-on Reset", "click-on Sliders", "wait 0.2",
        "state sliders",
        "slide Wrist roll 0.8", "slide Elbow 0.6", "wait 0.3", "state sliding",
        "wait 1", "state slid",
        "key 1", WAIT_FOR_CAMERA, "state ball_again",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    poses = {name: run[name] for name in shapes}
    at = camera_in_gripper_axes(poses["reaching"])[0]
    check(
        "the camera sits at the gripper's wrist end, beside it",
        abs(at[2]) < 0.03 and 0.04 < np.hypot(at[0], at[1]) < 0.09,
        at.round(4),
    )
    for name, state in poses.items(): is_on_wrist(state, name)
    axis = link_poses(poses["reaching"])["gripper_link"][:3, 2]
    level, rolled = (np.array(Eye(poses[name]).up) for name in ("reaching", "rolled"))
    level, rolled = (up - axis * (up @ axis) for up in (level, rolled))
    turned = degrees(math.atan2(np.cross(level, rolled) @ axis, level @ rolled))
    check.near("the wrist rolls by 45 degrees, and so does the picture", turned, 45, 1e-4)
    closed = check_fk.expected([0, 0, 0, 0, 0, 0])
    tip_on_jaw = np.linalg.inv(closed["moving_jaw_so101_v1_link"]) @ closed["gripper_link"] @ [
        -0.0026, -0.0001, -0.1026, 1,
    ]
    for name in ("rolled", "aside"):
        state, there = run[name], link_poses(run[name])
        for finger, tip in (
            ("fixed", there["gripper_link"] @ [-0.0104, 0, -0.1030, 1]),
            ("moving", there["moving_jaw_so101_v1_link"] @ tip_on_jaw),
        ):
            x, y = Eye(state).on_screen(100 * tip[:3])
            check(
                f"{name}: the tip of the {finger} finger is in the picture",
                0 < x < number(state, "view_width") and 0 < y < numbers(state, "window")[1],
                (round(x), round(y)),
            )

    free = run["free"]
    is_on_wrist(run["clicked"], "after a click in the view")
    is_free(run["dragged"], "after a drag", free)
    check.near(
        "... and the drag turns it on from there",
        (number(run["dragged"], "heading_deg") - number(free, "heading_deg") + 180) % 360 - 180,
        -60 * 0.2,
        0.5,
    )
    is_on_wrist(run["button"], "the button")
    check.equal(
        "... which is lit in the menu",
        highlighted_labels(folder / "button.png", run["button"], ["Front", "Wrist"]),
        ["Wrist"],
    )
    is_free(run["walked"], "after W")
    steps = np.array(numbers(run["walked"], "eye")) - numbers(run["dragged"], "eye")
    check(
        "... half a metre a second on from where it was",
        (
            0.09 < steps @ np.array(Eye(run["dragged"]).forward) < 0.21
            and np.linalg.norm(np.cross(steps, Eye(run["dragged"]).forward)) < 1e-6
        ),
        steps.round(4),
    )
    for name in ("front", "top", "home"):
        is_free(run[name], f"after another view is chosen, {name}")
        check_looks_from(check, run[name], name, name)
    is_on_wrist(run["saved"], "when the scene is saved")
    is_free(run["opened"], "a scene saved from the wrist, opened", run["before_saving"])
    for name in [f"playing{n}" for n in range(5)] + ["sliding", "slid"]: is_on_wrist(run[name], name)
    check(
        "the arm moved between the looks",
        len(
            {run[name]["arm_pose"] for name in (*(f"playing{n}" for n in range(5)), "sliders", "sliding", "slid")}
        ) == 8,
        "",
    )
    check.equal(
        "the ball that the mouse drags is not in the wrist's way, and comes back with the free view",
        (run["slid"]["ik_shown"], run["ball_again"]["ik_shown"]),
        ("0", "1"),
    )

    run = simulate(folder, port, [
        "wait 0.4", *open_world("from the wrist"), WAIT_FOR_CAMERA, "state opened",
        *OPEN_REAL_ARM_SECTION, "key 5", "click-on Follow live arm", "wait 2.4", "state live",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    is_free(run["opened"], "opened in a new run of the program")
    is_on_wrist(run["live"], "following the (pretend) arm")

    for size in ((1280, 800), (700, 480)):
        run = simulate(
            folder,
            port,
            ["wait 0.3", "click-on View", "wait 0.1", "state row", "quit"],
            STUDIO_STYLE + ["--size", *size],
        )
        words = [text.words for text in menu_texts(run["row"])]
        row = words[words.index("Camera") + 1:words.index("Style")]
        check.equal(
            f"{size[0]} x {size[1]}: no choice of the camera is cut off",
            row,
            ["Home", "1", "Front", "2", "Side", "3", "Top", "4", "Wrist", "5"],
        )

    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, *type_in("Part X", "26"), *type_in("Part Y", "-5"), f"pose {shapes['rolled']}", "key 5",
        "state box_seen",
        "dragpart box-1 40 0", "wait 1.4", "state box_dragged",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    is_free(run["box_dragged"], "after a drag that begins on a box")
    check(
        "... which moves the box no more than the arm",
        run["box_dragged"]["parts"] == run["box_seen"]["parts"],
        (run["box_seen"]["parts"], run["box_dragged"]["parts"]),
    )

    box, wide = (0.26, -0.05), 4
    for style in ("studio", "traced"):
        run = simulate(
            folder,
            port,
            [
                step
                for name in ("reaching", "rolled")
                for step in (
                    f"pose {shapes[name]}",
                    "key 5",
                    "wait 0.2",
                    *(["wait-for traced done 30"] if style == "traced" else []),
                    f"state {name}",
                    f"shot {style}-{name}",
                )
            ] + ["wait 0.3", "quit"],
            ["--style", style, "--object", "box", *box, "--hide-menu", "--size", 640, 400],
        )
        check.ran_clean(run)
        for name in ("reaching", "rolled"):
            state = run[name]
            width, height, rows = png_pixels(folder / f"{style}-{name}.png")
            scale, view = height / 400, int(number(state, "view_width"))
            red = [
                (x, y)
                for y in range(400)
                for x in range(view)
                if not (x < 110 and y > 290)
                for r, g, b in [rows[int(y * scale)][3 * int(x * scale):3 * int(x * scale) + 3]]
                if r > 60 and r > 2.5 * max(g, b)
            ]
            corners = [
                Eye(state).on_screen(
                    [100 * box[0] + sx * wide / 2, 100 * box[1] + sy * wide / 2, table_top_cm(state) + up]
                )
                for sx in (-1, 1)
                for sy in (-1, 1)
                for up in (0, wide)
            ]
            edges = lambda points: [pick(p[k] for p in points) for k in (0, 1) for pick in (min, max)]
            check(
                f"{style}, {name}: the box is drawn where the wrist's camera sees it",
                red and all_close(edges(red), edges(corners), 6),
                (edges(red) if red else "no red", [round(v) for v in edges(corners)]),
            )


def real_arm_is_off_at_first(check, root, port):
    folder = make_folder(root, "off-at-first", {"wave": wave_samples(8)})
    ticks = lambda state: (state["edit_real_arm"], state["with_real_arm"])
    ticked = simulate(folder, port, [
        *OPEN_REAL_ARM_SECTION, "tick Move the real arm", "wait 0.1", "state ticked",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(ticked)
    check.equal("the box can be ticked", ticks(ticked["ticked"]), ("1", "1"))
    run = simulate(folder, port, [
        "state start",
        *PICK_ARM, "wait 0.1", "slide Elbow 0.4", "wait 0.4", "state sliders",
        *play_recording("wave"), "click-on Play physics", "wait 0.5", "state button",
        "click-on Reset", "wait 0.1", "key space", "wait 0.5", "state space",
        "click-on Reset", "wait 0.1", "click-on Real arm", "wait 0.1", "untick Move the real arm",
        "untick Move the real arm", "state still_off",
        "tick Move the real arm", "tick Move the real arm", "state still_on",
        "untick Move the real arm", "state off_again",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("at the next start it is off", ticks(run["start"]), ("0", "0"))
    for name in ("sliders", "button", "space"):
        check(
            f"{name}: on screen only, and nothing is asked",
            (
                (run[name]["source"], run[name]["motors_on"], run[name]["page"]) == ("None", "0", "Main")
                and "[arm]" not in run.out
            ),
            (run[name]["source"], run[name]["page"]),
        )
    check(
        "... though the arm on screen moves",
        (
            run["sliders"]["chosen_pose"] != run["start"]["chosen_pose"]
            and all(run[name]["jobs_going"] == "1" for name in ("button", "space"))
        ),
        [run[name]["jobs_going"] for name in ("button", "space")],
    )
    check.equal(
        "the steps tick and untick don't turn a box over that is so already",
        [run[name]["with_real_arm"] for name in ("still_off", "still_on", "off_again")],
        ["0", "1", "0"],
    )
    stuck = simulate(folder, port, [
        *PICK_ARM, *play_recording("wave"), "click-on Real arm", "click-on Play physics", "wait 0.5",
        "untick Move the real arm", "wait 0.1", "tick Move the real arm", "wait 0.1", "state stuck",
        "quit",
    ], STUDIO_STYLE)
    check(
        "... and fail if it cannot be changed",
        stuck.code == 3 and stuck.err.count("Move the real arm") == 1 and stuck["stuck"]["with_real_arm"] == "0",
        (stuck.code, stuck.err[-200:]),
    )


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


def played_from_command_line(check, root, port):
    folder = make_folder(root, "played", {"wave": wave_samples(20)})
    whole = 20 - 1 / 120
    log = folder / "frames.csv"
    run = simulate(folder, port, [
        "wait-for source Recording 10", "state begun",
        "wait 1.6", "state playing",
        "wait 0.8", "state later",
        "key space", "wait 0.6", "state paused",
        "wait 0.6", "state still_paused",
        "seek 0.5", "wait 0.4", "state sought_paused",
        "click-on Play physics", "wait 0.6", "state resumed",
        "seek 0.9", "wait 0.4", "state sought",
        "seek 0.97", "wait 1.6", "state ended",
        "quit",
    ], STUDIO_STYLE + ["--play", "wave", "--frame-log", log])
    check.ran_clean(run)
    playing = run["playing"]
    check(
        "the message box and the chip say so",
        playing["pinned"] == "Playing wave on screen only." and playing["following"] == "Playing wave",
        (playing["pinned"], playing["following"]),
    )
    check(
        "samples arrive at the recorded rate",
        100 < number(run["later"], "samples_per_second") < 135,
        run["later"]["samples_per_second"],
    )
    check(
        "none are lost",
        playing["samples_lost"] == "0" and playing["samples_malformed"] == "0",
        playing["samples_lost"],
    )
    paused, still = run["paused"], run["still_paused"]
    check(
        "Space pauses",
        (
            paused["play_paused"] == "1"
            and paused["pinned"] == "Paused wave on screen only."
            and paused["following"] == "Paused wave"
        ),
        (paused["play_paused"], paused["pinned"]),
    )
    check(
        "paused, it stays where it is, and no samples arrive",
        (paused["play_at"], paused["samples_received"]) == (still["play_at"], still["samples_received"]),
        (paused["play_at"], still["play_at"]),
    )
    sought = run["sought_paused"]
    check.near("dragging the bar while paused moves to that place", number(sought, "play_at"), 0.5 * whole, 0.15)
    check(
        "... and shows that pose, with one sample",
        int(sought["samples_received"]) == int(still["samples_received"]) + 1,
        (still["samples_received"], sought["samples_received"]),
    )
    check(
        "Play carries on from there",
        (
            run["resumed"]["play_paused"] == "0"
            and 0.2 < difference(sought, run["resumed"], "play_at") < difference(sought, run["resumed"]) + 0.05
        ),
        run["resumed"]["play_at"],
    )
    check(
        "dragging the bar while playing jumps there",
        0.05 < number(run["sought"], "play_at") - 0.9 * whole < difference(run["resumed"], run["sought"]) + 0.05,
        run["sought"]["play_at"],
    )
    ended = run["ended"]
    check(
        "it ends by itself, saying so",
        (
            ended["source"] == "None"
            and ended["status"] == "Finished wave. The arm is back at rest."
            and ended["status_is_warning"] == "0"
        ),
        (ended["source"], ended["status"]),
    )
    check(
        "... with the arm on screen back where the recording began, at rest",
        largest_difference(numbers(ended, "last_sample"), rest_of_pretend_servos()) < 0.01,
        ended["last_sample"],
    )
    frames = [line.split(",") for line in log.read_text().splitlines()[1:]]
    drawn_samples = [(int(row[3]), float(row[4])) for row in frames if row[3]]
    check("the frame log names the sample each frame drew", len(drawn_samples) > 200, len(drawn_samples))
    check(
        "... and its age, a few milliseconds",
        all(0 <= age < 60 for _, age in drawn_samples),
        max(age for _, age in drawn_samples),
    )
    check("the age of samples is summed up on exit", "Sample age when a frame picked it up" in run.out, run.out[-300:])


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


def record_by_hand(check, root, port):
    folder = make_folder(root, "by_hand", {"wave": wave_samples(4)})
    recordings = folder / "streamer" / "recordings"
    run = simulate(folder, port, [
        *OPEN_REAL_ARM_SECTION, "state section",
        "click-on Record by hand", "wait 0.6", "state counting",
        "wait 1.2", "state counting_on",
        "wait 1.9", "state live",
        "wait 1.5", "state live_on",
        "key space", "wait 0.9", "state saved",
        "click-on Record by hand", "wait 0.8", "state second",
        "click-on Cancel", "wait 0.8", "state cancelled",
        "click-on Record by hand", "wait 0.8", "state counting_again",
        "key esc", "wait 0.8", "state escaped",
        "click-on Record by hand", "wait 4.5", "click-on Stop and save (Space)", "wait 0.9", "state saved_by_button",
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
    check(
        "during the count the screen already follows the arm",
        int(on["samples_received"]) > 60 and number(on, "samples_per_second") > 80,
        (on["samples_received"], on["samples_per_second"]),
    )
    live = run["live"]
    check(
        "at zero it is recording",
        live["rec_live"] == "1" and live["countdown_left"] == "0",
        (live["rec_live"], live["countdown_left"]),
    )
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
    length = float(saved["recordings"].split("|")[0].split(":")[1])
    zero = number(live, "time") - number(live, "rec_seconds")
    soonest, latest = number(run["live_on"], "time") + 0.25 - zero, number(saved, "time") - 1.15 - zero
    check(
        "it is as long as the time from zero to Space",
        soonest - 0.35 < length < latest + 0.3,
        f"{length:.2f} s, and Space {soonest:.2f} to {latest:.2f} s after zero",
    )
    samples = samples_in_file(recordings / "take-01.txt")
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
    check(
        "nothing from the three seconds of the count is in it",
        length < number(saved, "time") - number(counting, "time") - 2.0,
        f"{length:.2f} s long; {number(saved, 'time') - number(counting, 'time'):.2f} s from the start of the count "
        "to after the stop",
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
        "wait 4", "state elbow_there",
        "slide Gripper 1", "slide Wrist roll 0.3", "wait 8", "state two_more",
        "dragball -40 -110", "wait 0.8", "state dragging",
        "wait 4", "state dragged",
        "dragball 80 600", "wait 7.5", "state pushed_down",
        "click-on Back to rest", "wait 13", "state rested",
        "key space", "wait 0.6", "state saved",
        "quit",
    ], STUDIO_STYLE, timeout=150)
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
    took = difference(live, moving)
    top_speed, acceleration = 40, 60
    farthest = top_speed * took - top_speed ** 2 / (2 * acceleration)
    check(
        "the arm heads there at no more than 40 degrees a second",
        60 < gone < farthest + 1,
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
        "click-on Switch the motors on and play", "wait 5", "state playing",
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


def fold_home(check, root, port):
    folder = make_folder(root, "fold_home", {"wave": wave_samples(4)})
    turned = ["slide Elbow 0.7", "wait 3.2", "slide Wrist roll 0", "wait 5"]
    again = ["slide Elbow 0.5", "wait 4", "slide Wrist roll 0.2", "wait 4"]
    record, save, rest = "click-on Record the world", [
        "click-on Stop and save the world",
        "wait 0.5",
    ], "click-on Back to rest"
    run = simulate(folder, port, [
        *PICK_ARM, "untick Physics", record, "wait 0.3", *turned, "state turned",
        rest, "wait 0.3", "state folding",
        "wait 11", "state folded",
        *save, "state saved",
        *PICK_ARM, record, "wait 0.3", *again, "state again",
        rest, "wait 11", "state folded_again",
        *save, "state saved_again",
        *ADD_BOX, *PICK_ARM, record, "wait 0.3", "slide Elbow 0.6", "wait 3.2", "slide Wrist roll 0.2", "wait 3",
        "state still_recorded",
        "close", "wait 0.5", "state asked",
        "click-on Quit without saving", "wait 20",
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
    check("... and then quits", run.code == 0 and run.seconds < 78, f"exit {run.code} after {run.seconds:.0f} s")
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


def pose_on_screen(check, root, port):
    folder = make_folder(root, "pose", {"wave": wave_samples(4)})
    run = simulate(folder, port, [
        "wait 0.3", "click-on SO-101", "wait 0.1", "state on",
        "slide Shoulder lift 0.9", "wait 0.25", "state refused_at_once",
        "wait 0.7", "state refused",
        "slide Elbow 0.25", "wait 7.5", "state opened",
        "slide Shoulder lift 0.45", "wait 5", "state lifted",
        "slide Elbow 1", "wait-for toast The arm is in its own way 10", "state folded_at_once",
        "wait 3.3", "state folded",
        "slide Elbow 0.25", "wait 6", "state reopened",
        "slide Shoulder pan 0.2", "slide Wrist flex 0.6", "wait 5", "state panned",
        "dragball 50 -40", "wait 4.5", "state followed",
        "dragball 0 900", "wait 0.7", "state down_dragging",
        "wait 6.5", "state down",
        "dragball -1300 -1300", "wait 0.6", "state far_dragging",
        "wait 5", "state far_let_go",
        "click-on Back to rest", "wait 0.3", "state finishing",
        "wait 13", "state done",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    on = run["on"]
    check(
        "the sliders are there as soon as the arm is picked, with no question",
        (on["source"], on["page"], on["motors_on"], on["have_ranges"]) == ("None", "Main", "0", "1"),
        (on["source"], on["page"], on["have_ranges"]),
    )
    check(
        "... and the real arm is not touched",
        (
            all(state["motors_on"] == "0" and state["with_real_arm"] == "0" for state in run.states.values())
            and "[arm]" not in run.out
        ),
        "",
    )
    check.equal(
        "the section has the six sliders, Grab, Back to rest and the view from the wrist",
        labels_in_section(on, "Move"),
        ARM_LABELS.split("|"),
    )
    check(
        "the arm on screen is at rest and the ball at its gripper",
        largest_difference(numbers(on, "led_pose"), REST_POSE) < 1e-4 and on["ik_shown"] == "1",
        on["led_pose"],
    )
    check(
        "the arm at rest is just clear of the table",
        -0.01 < number(on, "arm_depth") <= 0,
        f"{number(on, 'arm_depth') * 1000:.2f} mm",
    )
    check(
        "... and counts as clear of itself, whatever the model shows there",
        -0.01 < number(on, "self_depth") <= -0.0015,
        f"{number(on, 'self_depth') * 1000:.2f} mm",
    )

    refused = run["refused"]
    check.equal("the table says no, over the view", run["refused_at_once"]["toast"], "The table is in the way")
    check(
        "the shoulder barely moves",
        degrees(abs(numbers(refused, "led_pose")[LIFT] - REST_POSE[LIFT])) < 3,
        degrees(numbers(refused, "led_pose")[LIFT] - REST_POSE[LIFT]),
    )
    check(
        "its slider goes back to where the joint is",
        abs(numbers(refused, "slider_goal")[LIFT] - numbers(refused, "led_pose")[LIFT]) < 1e-9,
        (refused["slider_goal"], refused["led_pose"]),
    )
    low, high = numbers(on, "slider_low"), numbers(on, "slider_high")
    check.near(
        "with the elbow opened first",
        numbers(run["opened"], "led_pose")[ELBOW],
        low[ELBOW] + 0.25 * (high[ELBOW] - low[ELBOW]),
        1e-6,
    )
    check.near(
        "... the shoulder is free to lift",
        numbers(run["lifted"], "led_pose")[LIFT],
        low[LIFT] + 0.45 * (high[LIFT] - low[LIFT]),
        1e-6,
    )
    folded = run["folded"]
    check.equal(
        "the arm says no to going into itself, over the view",
        run["folded_at_once"]["toast"],
        "The arm is in its own way",
    )
    check(
        "the elbow stops part of the way, short of where its slider was put",
        math.radians(40) < numbers(folded, "led_pose")[ELBOW] < high[ELBOW] - math.radians(10),
        degrees(numbers(folded, "led_pose")[ELBOW]),
    )
    check(
        "... with the gripper up against the base and not in it",
        -0.004 < number(folded, "self_depth") <= -0.001,
        f"{number(folded, 'self_depth') * 1000:.2f} mm",
    )
    check(
        "its slider goes back to where the joint is",
        abs(numbers(folded, "slider_goal")[ELBOW] - numbers(folded, "led_pose")[ELBOW]) < 1e-9,
        (folded["slider_goal"], folded["led_pose"]),
    )
    check(
        "only the elbow moved",
        all(
            abs(numbers(folded, "led_pose")[k] - numbers(run["lifted"], "led_pose")[k]) < 1e-9
            for k in (PAN, LIFT, WRIST, ROLL, GRIPPER)
        ),
        folded["led_pose"],
    )
    check.near(
        "... and it opens again freely",
        numbers(run["reopened"], "led_pose")[ELBOW],
        low[ELBOW] + 0.25 * (high[ELBOW] - low[ELBOW]),
        1e-6,
    )
    panned = numbers(run["panned"], "led_pose")
    check.near("the shoulder pan follows its slider", panned[PAN], low[PAN] + 0.2 * (high[PAN] - low[PAN]), 1e-6)
    check.near("... and the wrist its own", panned[WRIST], low[WRIST] + 0.6 * (high[WRIST] - low[WRIST]), 1e-6)

    followed = run["followed"]
    check(
        "the gripper follows a ball dragged a little way",
        number(followed, "ik_miss") == 0 and followed["slider_goal"] != run["panned"]["slider_goal"],
        followed["slider_goal"],
    )
    check(
        "... the arm on screen arriving at the solver's pose",
        largest_difference(numbers(followed, "led_pose"), numbers(followed, "slider_goal")) < 1e-6,
        "",
    )
    down = run["down"]
    check(
        "dragged far below the table, the ball stops on it",
        numbers(run["down_dragging"], "ik_target")[2] < 0.03,
        run["down_dragging"]["ik_target"],
    )
    check(
        "... and the arm stops at the table instead of going through",
        number(down, "arm_depth") <= 2e-4,
        f"{number(down, 'arm_depth') * 1000:.2f} mm",
    )
    far = run["far_dragging"]
    check(
        "dragged far out of reach, the ball is held and the gripper is short of it",
        far["ik_grabbed"] == "1" and number(far, "ik_miss") > 0.05,
        f"{number(far, 'ik_miss') * 100:.1f} cm short",
    )
    let_go = run["far_let_go"]
    check(
        "let go there, the ball goes back to the gripper",
        (let_go["ik_grabbed"], number(let_go, "ik_miss")) == ("0", 0.0),
        (let_go["ik_grabbed"], let_go["ik_miss"]),
    )
    check(
        "every joint stayed inside its slider's range throughout",
        all(
            l - 1e-9 <= v <= h + 1e-9
            for name in run.states
            for v, l, h in zip(numbers(run[name], "led_pose"), low, high)
        ),
        "",
    )
    for name in (
        "refused", "opened", "lifted", "folded_at_once", "folded", "reopened", "panned", "followed", "down_dragging",
        "down", "far_dragging", "far_let_go",
    ):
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
    check.equal("Back to rest sends it there", run["finishing"]["chosen_moving"], "1")
    done = run["done"]
    check(
        "... where it arrives",
        done["chosen_moving"] == "0" and largest_difference(numbers(done, "led_pose"), REST_POSE) < 1e-3,
        (done["chosen_moving"], done["led_pose"]),
    )
    check.equal("nothing was recorded", run.recordings(), ["wave"])


def drive_the_arm(check, root, port):
    folder = make_folder(root, "drive", {"wave": wave_samples(4)})
    run = simulate(folder, port, [
        *OPEN_REAL_ARM_SECTION, "tick Move the real arm", "wait 0.1", "state ticked",
        "slide Elbow 0.3", "wait 0.1", "state asks",
        "key esc", "state escaped",
        "slide Elbow 0.3", "wait 0.1", "key enter", "key space", "state keys_do_not_answer",
        "click-on Cancel", "state cancelled",
        "dragball -40 -110", "wait 1.6", "state asks_for_ball",
        "click-on Cancel", "wait 0.1", "state ball_cancelled",
        "slide Elbow 0.3", "wait 0.1", "click-on Switch the motors on", "wait 2.0", "state on",
        "slide Elbow 0.3", "wait 1.0", "state moving",
        "wait 3.5", "state there",
        "dragball -40 -110", "wait 4.5", "state dragged",
        "click-on Stop: back to rest", "wait 0.3", "state asked",
        "wait 12", "state done",
        "quit",
    ], STUDIO_STYLE, timeout=150)
    check.ran_clean(run)
    asks = run["asks"]
    check.equal("ticked, the first touch of a slider asks", (asks["page"], asks["source"]), ("ConfirmEdit", "None"))
    check.equal(
        "... and so does that of the ball",
        (run["asks_for_ball"]["page"], run["asks_for_ball"]["source"]),
        ("ConfirmEdit", "None"),
    )
    check(
        "... with a warning in amber that the motors come on",
        asks["status"].startswith("This switches the real arm's motors on") and asks["status_is_warning"] == "1",
        asks["status"],
    )
    check.equal("... and two answers", asks["controls"], labels_with_rail("Cancel|Switch the motors on"))
    check(
        "Esc says no, and does not quit",
        (run["escaped"]["page"], run["escaped"]["source"]) == ("Main", "None"),
        run["escaped"]["page"],
    )
    check.equal(
        "Enter and Space do not say yes: only the click does",
        (run["keys_do_not_answer"]["page"], run["keys_do_not_answer"]["source"]),
        ("ConfirmEdit", "None"),
    )
    check(
        "Cancel says no",
        (run["cancelled"]["page"], run["cancelled"]["source"]) == ("Main", "None"),
        run["cancelled"]["page"],
    )
    before = ("ticked", "asks", "escaped", "keys_do_not_answer", "cancelled", "asks_for_ball", "ball_cancelled")
    check(
        "until then neither arm has moved, nor its sliders",
        (
            len({run[name][key] for name in before for key in ("chosen_pose",)}) == 1
            and len({run[name]["slider_goal"] for name in before}) == 1
            and all(run[name]["motors_on"] == "0" for name in before)
        ),
        [run[name]["chosen_pose"] for name in before],
    )
    on = run["on"]
    check.equal("the click switches the motors on", (on["source"], on["motors_on"]), ("Edit", "1"))
    check(
        "... and the arm begins from where it stands",
        (
            largest_difference(numbers(on, "last_sample"), rest_of_pretend_servos()) < math.radians(1.5)
            and largest_difference(numbers(on, "slider_goal"), numbers(on, "last_sample")) < math.radians(1.5)
        ),
        (on["last_sample"], on["slider_goal"]),
    )
    check(
        "it is said that the arm follows them",
        on["status"] == "The real arm follows the sliders." and on["following"] == "Real arm moves",
        (on["status"], on["following"]),
    )
    check(
        "the supply voltage is shown, now and at its lowest",
        number(on, "supply_now") == 4.6 and number(on, "supply_lowest") == 4.6,
        (on["supply_now"], on["supply_lowest"]),
    )
    check(
        "the page has the sliders and, before all else, the way to stop the arm",
        (
            controls(on)[0] == "Stop: back to rest"
            and labels_in_section(on, "Move") == ARM_LABELS.split("|")
            and stop_buttons(on) == ["Stop: back to rest"]
        ),
        on["controls"],
    )
    check("the ball is at the gripper", on["ik_shown"] == "1" and number(on, "ik_miss") == 0, on["ik_shown"])
    check(
        "what the script says is also printed for the terminal",
        "[arm] Motors on. The arm follows the sliders." in run.out,
        "",
    )
    check("... but not the twice-a-second voltage", "[arm] SUPPLY" not in run.out, "")
    low, high = numbers(on, "slider_low"), numbers(on, "slider_high")
    wanted = low[ELBOW] + 0.3 * (high[ELBOW] - low[ELBOW])
    moving, there = run["moving"], run["there"]
    gone = degrees(abs(numbers(moving, "last_sample")[ELBOW] - numbers(on, "last_sample")[ELBOW]))
    took = difference(on, moving)
    check(
        "a slider drives the arm's joint at no more than 40 degrees a second",
        15 < gone < 40 * took + 3,
        f"{gone:.1f} degrees in {took:.2f} s",
    )
    check.near("... to where the slider says", numbers(there, "last_sample")[ELBOW], wanted, math.radians(1.5))
    dragged = run["dragged"]
    turned = [degrees(abs(a - b)) for a, b in zip(numbers(dragged, "slider_goal"), numbers(there, "slider_goal"))]
    check(
        "dragging the ball changes the sliders",
        sum(1 for k in (PAN, LIFT, ELBOW, WRIST) if turned[k] > 1) >= 2,
        [round(v) for v in turned],
    )
    check(
        "... and the arm goes to the pose they show",
        largest_difference(numbers(dragged, "last_sample")[:4], numbers(dragged, "slider_goal")[:4]) < math.radians(2),
        (dragged["last_sample"], dragged["slider_goal"]),
    )
    check("... so the gripper ends on the ball", number(dragged, "ik_miss") == 0, dragged["ik_miss"])
    asked = run["asked"]
    check(
        "Stop asks the script to take the arm back to rest",
        (
            (asked["asked_to_finish"], asked["status"]) == ("1", "Going back to rest...")
            and "Stop: back to rest" not in controls(asked)
        ),
        (asked["asked_to_finish"], asked["status"], asked["controls"]),
    )
    check.equal("the ball is put away while it does", asked["ik_shown"], "0")
    done = run["done"]
    check(
        "it ends with the arm at rest and the motors off, said plainly",
        (
            done["source"] == "None"
            and done["status"].startswith(
                "The arm is back at rest and its motors are off. Supply voltage: 4.9 V before starting, 4.6 V at "
                "its lowest"
            )
        ),
        done["status"],
    )
    check.equal("... and not as a warning", done["status_is_warning"], "0")
    check(
        "the arm on screen is where rest is",
        largest_difference(numbers(done, "last_sample"), rest_of_pretend_servos()) < math.radians(1),
        done["last_sample"],
    )
    check(
        "the script finished cleanly",
        "[arm] Back at rest." in run.out and "[arm] finished with exit code 0" in run.out,
        run.out[-400:],
    )


def close_while_driving(check, root, port):
    folder = make_folder(root, "close", {"wave": wave_samples(4)})
    run = simulate(folder, port, [
        *SWITCH_MOTORS_ON, "wait 2.0", "slide Elbow 0.5", "wait 2.0", "state away",
        "close", "wait 0.5", "state closing",
    ], STUDIO_STYLE, timeout=60)
    check.ran_clean(run)
    check(
        "the arm had been moved away from rest",
        degrees(abs(numbers(run["away"], "last_sample")[ELBOW] - rest_of_pretend_servos()[ELBOW])) > 40,
        run["away"]["last_sample"],
    )
    closing = run["closing"]
    check(
        "the window stays open while the arm goes back",
        closing["source"] == "Edit" and closing["asked_to_finish"] == "1",
        (closing["source"], closing["asked_to_finish"]),
    )
    check.equal(
        "... saying what it is doing",
        closing["status"],
        "Going back to rest, then quitting. Close the window again to quit now.",
    )
    check(
        "the arm got back to rest before the simulator quit",
        "[arm] Back at rest." in run.out and "[arm] finished with exit code 0" in run.out,
        run.out[-400:],
    )
    check("then it quit by itself", run.code == 0 and run.seconds < 40, f"exit {run.code} after {run.seconds:.0f} s")


def play_on_the_arm(check, root, port):
    folder = make_folder(root, "arm_stop", {"wave": wave_samples(8)})
    run = simulate(folder, port, [
        *OPEN_REAL_ARM_SECTION, "tick Move the real arm", *play_recording("wave"), "key space", "state asks",
        "key space", "key enter", "state still_asks",
        "click-on Cancel", "state cancelled",
        "click-on Play physics", "key esc", "state escaped",
        "click-on Play physics", "click-on Switch the motors on and play", "wait 2.5", "state playing",
        "wait 3.3", "state after_dip",
        "key space", "wait 0.4", "state stopping",
        "wait 12", "state stopped",
        "quit",
    ], STUDIO_STYLE, timeout=150)
    check.ran_clean(run)
    asks = run["asks"]
    check.equal(
        "Space, with the real arm ticked and a recording given to it, asks first",
        (asks["page"], asks["source"]),
        ("ConfirmArmPlayback", "None"),
    )
    check(
        "... with the warning in amber",
        asks["status"].startswith("This switches the real arm's motors on") and asks["status_is_warning"] == "1",
        asks["status"],
    )
    check.equal("... and two answers", asks["controls"], labels_with_rail("Cancel|Switch the motors on and play"))
    check(
        "Space and Enter do not say yes",
        (run["still_asks"]["page"], run["still_asks"]["source"]) == ("ConfirmArmPlayback", "None"),
        run["still_asks"]["page"],
    )
    check(
        "Cancel goes back to the arm",
        (
            run["cancelled"]["page"],
            run["cancelled"]["source"],
            run["cancelled"]["picked"],
        ) == ("Main", "None", "SO-101"),
        run["cancelled"]["page"],
    )
    check(
        "Esc does too",
        (run["escaped"]["page"], run["escaped"]["source"]) == ("Main", "None"),
        run["escaped"]["page"],
    )
    playing = run["playing"]
    check(
        "the click plays it on the arm",
        (playing["source"], playing["motors_on"], playing["following"]) == (
            "ArmPlayback",
            "1",
            "Playing wave on the arm",
        ),
        (playing["source"], playing["following"]),
    )
    check.equal("... and on screen nothing else plays", (playing["jobs_on"], playing["physics"]), ("0", "off"))
    check(
        "the only thing to start or stop is Stop",
        controls(playing)[0] == "Stop: back to rest" and stop_buttons(playing) == ["Stop: back to rest"],
        playing["controls"],
    )
    check.near("the script says how long the recording is", number(playing, "play_total"), 7.99, 0.02)
    ago = difference(run["escaped"], playing) - 0.05
    check(
        "... and how far through it is",
        0.8 < number(playing, "play_at") < ago - 0.15,
        f"at {playing['play_at']} s, {ago:.2f} s after the click",
    )
    check("the supply voltage is shown", number(playing, "supply_now") == 4.6, playing["supply_now"])
    check(
        "the screen shows the arm moving",
        largest_difference(numbers(playing, "last_sample"), rest_of_pretend_servos()) > 0.05,
        playing["last_sample"],
    )
    check.equal("no ball is shown while a recording plays", playing["ik_shown"], "0")
    dip = run["after_dip"]
    check(
        "a dip in the supply is caught as the lowest reading",
        number(dip, "supply_lowest") == 4.1,
        dip["supply_lowest"],
    )
    check("... and the reading recovers", number(dip, "supply_now") == 4.6, dip["supply_now"])
    stopping = run["stopping"]
    check(
        "Space sends the arm back to rest",
        stopping["asked_to_finish"] == "1" and "Stop: back to rest" not in controls(stopping),
        (stopping["asked_to_finish"], stopping["controls"]),
    )
    stopped = run["stopped"]
    check(
        "it ends saying it stopped early, with the arm at rest and the motors off",
        (
            stopped["source"] == "None"
            and stopped["status"].startswith(
                "Stopped early. The arm is back at rest and its motors are off. Supply voltage: 4.9 V before "
                "starting, 4.1 V"
            )
        ),
        stopped["status"],
    )
    check.equal("... which is not a warning", stopped["status_is_warning"], "0")
    check(
        "the arm on screen is at rest",
        largest_difference(numbers(stopped, "last_sample"), rest_of_pretend_servos()) < math.radians(1),
        stopped["last_sample"],
    )
    check(
        "the script went back to rest",
        "[arm] Stopping early." in run.out and "[arm] Back at rest." in run.out,
        run.out[-500:],
    )


def play_on_the_arm_to_the_end(check, root, port):
    folder = make_folder(root, "arm_whole", {"wave": wave_samples(5)})
    run = simulate(folder, port, [
        *play_on_real_arm(), "wait 3.0", "state playing", "wait 8", "state played",
        *play_on_real_arm(again=True), "wait 2.5", "click-on Stop: back to rest", "wait 10", "state stopped",
        "quit",
    ], STUDIO_STYLE, timeout=150)
    check.ran_clean(run)
    check.near("it plays", number(run["playing"], "play_total"), 4.99, 0.02)
    played = run["played"]
    check(
        "it ends by itself, saying it played and that the arm is at rest with its motors off",
        (
            played["source"] == "None"
            and played["status"].startswith(
                "Played wave. The arm is back at rest and its motors are off. Supply voltage:"
            )
        ),
        played["status"],
    )
    check.equal("... which is not a warning", played["status_is_warning"], "0")
    check(
        "the arm is still picked, and there is Play again",
        (played["page"], played["picked"]) == ("Main", "SO-101") and "Play physics" in controls(played),
        played["controls"],
    )
    check("the script finished cleanly", "[arm] finished with exit code 0" in run.out, run.out[-300:])
    check(
        "the Stop button stops it early, back at rest",
        run["stopped"]["status"].startswith("Stopped early. The arm is back at rest and its motors are off."),
        run["stopped"]["status"],
    )


def live_arm(check, root, port):
    folder = make_folder(root, "live", {"wave": wave_samples(4)})
    run = simulate(folder, port, [
        *OPEN_REAL_ARM_SECTION, "click-on Follow live arm", "wait 0.3", "state connecting",
        "wait 2.4", "state live",
        "wait 1.0", "state live_on",
        "click-on World", "wait 0.1", "state live_on_world",
        "click-on Home", "click-on Stop following", "wait 0.3", "state stopped",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("Live arm starts at once", run["connecting"]["source"], "Live")
    live = run["live"]
    check(
        "samples arrive at about 120 a second",
        95 < number(live, "samples_per_second") < 130,
        live["samples_per_second"],
    )
    check(
        "the message box says so",
        live["pinned"].startswith("Live: following the real arm, 1") and live["pinned"].endswith(" samples a second."),
        live["pinned"],
    )
    check.equal("the chip says Live arm", live["following"], "Live arm")
    check(
        "none are lost",
        live["samples_lost"] == "0" and live["samples_malformed"] == "0",
        (live["samples_lost"], live["samples_malformed"]),
    )
    check(
        "a sample is a few milliseconds old when it is drawn",
        0 <= number(live, "latency_ms") < 40,
        live["latency_ms"],
    )
    check("the page offers to stop following", "Stop following" in controls(live), live["controls"])
    elsewhere = run["live_on_world"]
    check(
        "... and so does every other page, with what the arm does",
        "Stop following" in controls(elsewhere) and elsewhere["pinned"].startswith("Live: following the real arm, 1"),
        (elsewhere["pinned"], elsewhere["controls"]),
    )
    check(
        "the arm on screen moves with the arm",
        numbers(live, "last_sample")[ELBOW] != numbers(run["live_on"], "last_sample")[ELBOW],
        live["last_sample"],
    )
    check(
        "... and shows what the servos say",
        abs(numbers(live, "last_sample")[GRIPPER] - 0.5) < 1e-6,
        live["last_sample"],
    )
    check.equal("Stop stops it", run["stopped"]["source"], "None")

    broken = make_folder(root, "live_no_arm", {"wave": wave_samples(4)})
    script = broken / "streamer" / "stream_angles.py"
    script.write_text(
        f"#!{sys.executable}\n"
        "import sys\n"
        "sys.exit(\"No USB serial port found. Is the arm's controller board plugged in?\")\n"
    )
    run = simulate(broken, port, [
        *OPEN_REAL_ARM_SECTION, "click-on Follow live arm", "wait 1.5", "state failed",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    failed = run["failed"]
    check(
        "with no arm, Live arm stops and gives the script's reason, in amber",
        (failed["source"], failed["status"], failed["status_is_warning"]) == (
            "None",
            "Live stopped: No USB serial port found. Is the arm's controller board plugged in?",
            "1",
        ),
        (failed["source"], failed["status"]),
    )
    run = simulate(broken, port, ["wait 2", "state play_failed", "quit"], STUDIO_STYLE + ["--play", "wave"])
    check.ran_clean(run)
    check(
        "a playback that fails gives its reason too",
        (
            run["play_failed"]["status"].startswith("Could not play wave: No USB serial port found")
            and run["play_failed"]["status_is_warning"] == "1"
        ),
        run["play_failed"]["status"],
    )

    script.unlink()
    run = simulate(broken, port, [
        *OPEN_REAL_ARM_SECTION, "click-on Follow live arm", "wait 1.0", "state missing",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "a script that is not there is reported, in amber, and nothing runs",
        run["missing"]["source"] == "None" and run["missing"]["status_is_warning"] == "1",
        run["missing"]["status"],
    )


@contextlib.contextmanager
def streaming(port, values):
    over = threading.Event()

    def send():
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            for seq in itertools.count():
                if over.wait(0.01):
                    return
                sock.sendto(stream_angles.format_sample(seq, time.time(), values).encode(), ("127.0.0.1", port))

    thread = threading.Thread(target=send)
    thread.start()
    try:
        yield
    finally:
        over.set()
        thread.join()


def command_line(check, root, port):
    folder = make_folder(root, "options", {"wave": wave_samples(4)})
    run = simulate(folder, port, ["wait-for source Recording 10", "wait 1.5", "state s", "quit"], ["--play", "wave"])
    check.ran_clean(run)
    check(
        "--play NAME starts playing it at once",
        (run["s"]["source"], run["s"]["playing"]) == ("Recording", "wave") and number(run["s"], "play_at") > 0.5,
        (run["s"]["source"], run["s"]["play_at"]),
    )
    run = simulate(folder, port, ["wait 2.5", "state s", "quit"], ["--live"])
    check.ran_clean(run)
    check(
        "--live starts following the arm at once",
        run["s"]["source"] == "Live" and number(run["s"], "samples_per_second") > 90,
        (run["s"]["source"], run["s"]["samples_per_second"]),
    )

    run = simulate(folder, port, [
        "wait 0.3", "state s",
        "key 3", WAIT_FOR_CAMERA, "key p", "wait 0.4", "state side",
        "wheel 300 300 1", "wait 0.3", "key 2", WAIT_FOR_CAMERA, "state front",
        "key esc", "wait 0.5", "state escaped",
        "quit",
    ], ["--pose", 10, -20, 30, 40, 50, 0.5])
    check(
        "--pose holds that pose, and Esc does not close it",
        run.code == 0 and "escaped" in run.states,
        f"exit {run.code}: {run.err[-200:]}",
    )
    wanted = [math.radians(v) for v in (10, -20, 30, 40, 50)] + [0.5]
    check(
        "... the pose given, in degrees",
        largest_difference(numbers(run["s"], "last_sample"), wanted) < 1e-9,
        run["s"]["last_sample"],
    )
    check.equal("... with no menu", run["s"]["controls"], "")
    check_looks_from(check, run["side"], "side", "... the view keys still working")
    check_looks_from(
        check,
        run["front"],
        "front",
        "... also after a turn of the wheel, which has nothing to scroll there",
    )
    shots = list((folder / "shots").glob("*.png"))
    width, height = (int(v) for v in run["s"]["window"].split())
    size = png_size(shots[0]) if len(shots) == 1 else (0, 0)
    check(
        "... and P saving the view, which is then the whole window",
        size[0] >= width and size[0] * height == size[1] * width,
        [png_size(p) for p in shots],
    )

    run = simulate(folder, port, ["state s", "quit"], STUDIO_STYLE + ["--view", 30, 20])
    a, e = math.radians(30), math.radians(20)
    eye = [
        VIEWS_LOOK_AT[0] + math.cos(e) * math.cos(a),
        VIEWS_LOOK_AT[1] + math.cos(e) * math.sin(a),
        VIEWS_LOOK_AT[2] + math.sin(e),
    ]
    check(
        "--view puts the camera that far round and above",
        largest_difference(numbers(run["s"], "eye"), eye) < 1e-9,
        run["s"]["eye"],
    )
    run = simulate(folder, port, [
        "state s",
        "key 2", WAIT_FOR_CAMERA, "key 1", WAIT_FOR_CAMERA, "state reset",
        "quit",
    ], STUDIO_STYLE + ["--camera", 1, 0, 0.5, 0, 0, 0.1, 45])
    check("--camera puts it exactly", numbers(run["s"], "eye") == [1, 0, 0.5], run["s"]["eye"])
    check(
        "... looking at the point given",
        (
            abs(abs(number(run["s"], "heading_deg")) - 180) < 1e-6
            and abs(number(run["s"], "pitch_deg") + degrees(math.atan2(0.4, 1))) < 1e-6
        ),
        (run["s"]["heading_deg"], run["s"]["pitch_deg"]),
    )
    check(
        "... and R comes back to it",
        run["reset"]["eye"] == run["s"]["eye"] and run["reset"]["pitch_deg"] == run["s"]["pitch_deg"],
        run["reset"]["eye"],
    )

    picture = folder / "one.png"
    run = simulate(folder, port, ["key 2", "state s"], ["--size", 640, 400, "--after", 1.0, "--screenshot", picture])
    size = png_size(picture) if picture.exists() else (0, 0)
    check(
        "--screenshot saves a picture of the window and quits",
        run.code == 0 and size[0] >= 640 and size[0] % 640 == 0 and size[0] * 400 == size[1] * 640,
        f"exit {run.code}, {size}",
    )
    check(
        "... after waiting as long as --after says",
        run.out.count("Saved") == 1 and float(run.out.split(" frames in ")[1].split(" s")[0]) >= 1.0,
        run.out[-200:],
    )
    check_looks_from(
        check,
        run["s"],
        "front",
        "... with nobody to see the camera glide, a view's key puts it there at once",
    )

    def middle(name, *more):
        path = folder / f"{name}.png"
        simulate(folder, port, [], STUDIO_STYLE + ["--hide-menu", "--size", 640, 400, "--screenshot", path, *more])
        width, height, rows = png_pixels(path)
        return b"".join(row[3 * (width // 5):3 * (width * 4 // 5)] for row in rows[height // 5:height * 4 // 5])

    apart = lambda a, b: sum(abs(x - y) for x, y in zip(a[::7], b[::7])) / len(a[::7])
    nothing = middle("nothing")
    stretched_out = [0.5, 0.0, 0.0, 1.0, 0.0, 0.5]
    with streaming(port, stretched_out):
        at_once, later = middle("streamed"), middle("streamed_later", "--after", 0.8)
    check(
        "--screenshot with samples arriving is of the pose they give, not of the arm before the first",
        apart(at_once, nothing) > 2,
        f"{apart(at_once, nothing):.2f} levels apart on average",
    )
    check(
        "... the same as after a while",
        apart(at_once, later) < 0.5,
        f"{apart(at_once, later):.2f} levels apart on average",
    )

    run = simulate(folder, port, ["wait 0.5", "close"], STUDIO_STYLE)
    check("closing the window quits", run.code == 0, f"exit {run.code}")
    check(
        "the rates are printed on the way out",
        "Drew " in run.out and "Received 0 samples" in run.out,
        run.out[-200:],
    )

    first = subprocess.Popen([
        str(SIMULATOR),
        "--port",
        str(port),
        "--streamer",
        str(folder / "streamer"),
        "--do",
        "wait 2.5; quit",
    ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.0)
    second = simulate(folder, port, ["quit"])
    first.wait(timeout=30)
    check(
        "a second simulator on the same port refuses to start",
        second.code == 1 and "Is another simulator" in second.err,
        f"exit {second.code}: {second.err.strip()[-120:]}",
    )

    done = subprocess.run([str(SIMULATOR), "--no-such-option"], capture_output=True, text=True)
    check(
        "an option it does not know prints how to use it, as an error",
        done.returncode == 2 and done.stderr.startswith("Usage: simulator"),
        f"exit {done.returncode}",
    )
    done = subprocess.run([str(SIMULATOR), "--help"], capture_output=True, text=True)
    check(
        "--help prints the same on standard output",
        (
            done.stdout.startswith("Usage: simulator")
            and "--do" in done.stdout
            and "--check-table" in done.stdout
            and "--check-self" in done.stdout
        ),
        done.stdout[:40],
    )
    done = subprocess.run([str(SIMULATOR), "--urdf", str(folder / "none.urdf")], capture_output=True, text=True)
    check(
        "a robot description that is not there is an error",
        done.returncode == 1 and done.stderr.strip(),
        f"exit {done.returncode}: {done.stderr.strip()[:80]}",
    )
    bad_map = folder / "map.txt"
    bad_map.write_text("shoulder_pan 1 0\n")
    done = subprocess.run([str(SIMULATOR), "--joint-map", str(bad_map)], capture_output=True, text=True)
    check(
        "a joint map that misses a joint is an error",
        done.returncode == 1 and done.stderr.strip(),
        f"exit {done.returncode}: {done.stderr.strip()[:80]}",
    )
    run = simulate(folder, port, ["wait 0.3", "click-on No such button", "wait 0.3", "quit"])
    check(
        "a step that names nothing on screen fails the run",
        run.code == 3 and 'nothing on screen is labelled "No such button"' in run.err,
        f"exit {run.code}",
    )
    run = simulate(folder, port, ["dance", "quit"])
    check(
        "a step it does not know fails the run",
        run.code == 3 and 'could not do "dance' in run.err,
        f"exit {run.code}",
    )


def rendering(check, root, port):
    folder = make_folder(root, "rendering", {"wave": wave_samples(4)})

    def picture(name, *pose, view=(-55, 17)):
        path = folder / f"{name}.png"
        done = subprocess.run([
            str(SIMULATOR),
            *STUDIO_STYLE,
            "--size",
            "640",
            "400",
            "--pose",
            *[str(v) for v in pose],
            "--view",
            str(view[0]),
            str(view[1]),
            "--after",
            "0.3",
            "--screenshot",
            str(path),
        ], capture_output=True, text=True, timeout=60)
        assert done.returncode == 0, done.stderr
        return png_pixels(path)

    def differing(a, b, by=1):
        spots = [
            (x, y)
            for y, (row_a, row_b) in enumerate(zip(a[2], b[2]))
            if row_a != row_b
            for x in range(a[0])
            if any(abs(p - q) >= by for p, q in zip(row_a[3 * x:3 * x + 3], row_b[3 * x:3 * x + 3]))
        ]
        if not spots:
            return 0, None
        return len(spots), (
            min(x for x, _ in spots),
            min(y for _, y in spots),
            max(x for x, _ in spots),
            max(y for _, y in spots),
        )

    up = (0, 0, 0, 0, 0, 0.5)
    first, second = picture("first", *up), picture("second", *up)
    width, height, rows = first
    check(
        "the same pose from the same place is drawn exactly the same, every pixel",
        differing(first, second)[0] == 0,
        differing(first, second),
    )

    def pixel(x, y):
        row = rows[min(height - 1, int(y * height))]
        at = 3 * min(width - 1, int(x * width))
        return row[at], row[at + 1], row[at + 2]

    far, near = pixel(0.5, 0.02), pixel(0.5, 0.97)
    check(
        "the top of the picture is the paper further back: grey, without a colour",
        100 < min(far) and max(far) - min(far) < 8,
        far,
    )
    check(
        "the bottom is the table in front: lighter, and warm like wood",
        sum(near) > sum(far) + 60 and near[0] - near[2] > 40,
        near,
    )
    colours = {pixel(x / 20, y / 20) for x in range(20) for y in range(20)}
    check("the picture is not one flat colour", len(colours) > 40, f"{len(colours)} different colours at 400 spots")
    middle = [pixel(0.3 + 0.4 * x / 80, 0.15 + 0.6 * y / 80) for x in range(80) for y in range(80)]
    brighter_than_the_paper = 200
    white = sum(1 for r, g, b in middle if min(r, g, b) > brighter_than_the_paper)
    black = sum(1 for r, g, b in middle if max(r, g, b) < 45)
    check("the arm's white parts are drawn", white > 60, f"{white} of 6400 spots near the middle are white")
    check("... and its black servos", black > 10, f"{black} of 6400 spots near the middle are black")

    folded = picture("folded", 0, -94, 97, 79, 86, 0.13)
    count, box = differing(first, folded, 2)
    check("a different pose is a different picture", count > 0.01 * width * height, f"{count} pixels differ")
    check(
        "... the same along the top and down the left, where only paper is",
        box is not None and box[0] > 0.05 * width and box[1] > 0.02 * height,
        f"the pixels that differ lie in {box} of {width} x {height}",
    )
    grip = picture("grip", 0, 0, 0, 0, 0, 1.0)
    count, box = differing(first, grip, 2)
    check(
        "opening the gripper changes only a small part of the picture",
        0 < count < 0.02 * width * height,
        f"{count} pixels differ, in {box}",
    )
    turned = picture("turned", 40, 0, 0, 0, 0, 0.5)
    check(
        "so does turning the shoulder, more of it",
        differing(first, turned, 2)[0] > count,
        differing(first, turned, 2)[0],
    )
    side = picture("side", *up, view=(-90, 12))
    check(
        "the same pose from somewhere else is a different picture",
        differing(first, side, 2)[0] > 0.05 * width * height,
        differing(first, side, 2)[0],
    )
    top = picture("top", *up, view=(-90, 89))
    width, height, rows = top
    def patch(left, across, top, down):
        spots = [pixel(left + across * x / 40, top + down * y / 40) for x in range(40) for y in range(40)]
        warmth = [p[0] - p[2] for p in spots]
        return sorted(sum(p) for p in spots)[len(spots) // 2], min(warmth), max(warmth)

    lit, shade, paper = patch(0.45, 0.25, 0.62, 0.1), patch(0.37, 0.035, 0.47, 0.06), patch(0.87, 0.1, 0.62, 0.1)
    check(
        "seen from above, the table is all of warm wood, with lit parts and parts in the arm's shadow",
        lit[0] - shade[0] > 60 and min(lit[1], shade[1]) > 30,
        f"{lit} and {shade}",
    )
    check(
        "... and is lighter than the paper it stands on, which is grey",
        lit[0] - paper[0] > 40 and max(map(abs, paper[1:])) < 8,
        f"{lit} and {paper}",
    )

    run = simulate(folder, port, ["shot menu", "wait 0.3", "quit"])
    check.ran_clean(run)
    width, height, rows = png_pixels(folder / "menu.png")
    points = max(1, width // 1280)
    page, rail = (
        [pixel(x, y) for x in across for y in (0.8, 0.9, 0.97)]
        for across in ((0.67, 0.8, 0.935), (0.95, 0.995))
    )
    check(
        "the page of the menu is one flat dark colour",
        len(set(page)) == 1 and 20 < min(page[0]) and max(page[0]) < 60,
        page[0],
    )
    check(
        "... and the rail beside it another, a little darker",
        len(set(rail)) == 1 and 10 < min(rail[0]) and sum(rail[0]) < sum(page[0]),
        rail[0],
    )
    check(
        "the 3D view beside it is not",
        len({pixel(x / 30 * 0.65, y / 30) for x in range(30) for y in range(30)}) > 40,
        "",
    )
    check.equal("the picture is the whole window", (width, height), (1280 * points, 800 * points))


def styles(check, root, port):
    folder = make_folder(root, "styles", {"wave": wave_samples(4)})
    names = [label.lower() for label in STYLE_LABELS.split("|")]
    small = ["--size", 800, 500]
    settle = ["wait-for traced done 30", "wait 0.2"]
    steps = ["click-on View", "wait 0.4", "state start", *settle, "key p", "wait 0.4"]
    for label in STYLE_LABELS.split("|")[1:] + STYLE_LABELS.split("|"):
        steps += [
            f"click-on {label}", "wait 0.4", f"state {label.lower()}",
            *(settle if label == "Traced" else []), f"shot {label.lower()}", "wait 0.3", "key p", "wait 0.4",
        ]
    run = simulate(folder, port, steps + ["quit"], small)
    check.ran_clean(run)
    check.equal(f"it starts in the {names[0]} style", run["start"]["style"], names[0])
    for name in names:
        check.equal(f"the picker switches to {name}", run[name]["style"], name)
        check(
            f"... and {name} leaves the camera, the arm and the page alone",
            all(
                run[name][key] == run["start"][key]
                for key in ("eye", "heading_deg", "last_sample", "page", "controls")
            ),
            "",
        )
    shots = [p.read_bytes() for p in sorted((folder / "shots").glob("*.png"), key=lambda p: p.stat().st_mtime)]
    for n, name in enumerate(names):
        check(
            f"{name} draws the same picture after every other style has been used",
            len(shots) == 4 and shots[n] == shots[n + 2],
            len(shots),
        )
    check("... and not that of the other", len(shots) == 4 and shots[0] != shots[1], len(shots))
    panels = {}
    for name in names:
        width, height, rows = png_pixels(folder / f"{name}.png")
        left = 3 * (width * (800 - menu_width_points(800)) // 800 + 2)
        panels[name] = [row[left:] for row in rows[:height * 146 // 500]]
    for name in names[1:]:
        check(f"the menu above the picker looks the same in {name}", panels[name] == panels[names[0]], "")

    for name in names:
        run = simulate(folder, port, ["wait 0.3", "state s", "quit"], small + ["--style", name])
        check(
            f"--style {name} starts in it",
            run.code == 0 and run["s"]["style"] == name,
            f"exit {run.code}: {run.err[-200:]}",
        )
        first, again = folder / f"{name}-1.png", folder / f"{name}-2.png"
        for path in (first, again):
            simulate(folder, port, [], [
                "--size",
                640,
                400,
                "--style",
                name,
                "--pose",
                20,
                -20,
                30,
                20,
                0,
                0.5,
                "--after",
                0.6,
                "--screenshot",
                path,
            ])
        apart = [
            abs(a - b)
            for x, y in zip(png_pixels(first)[2][::7], png_pixels(again)[2][::7])
            for a, b in zip(x[::5], y[::5])
        ]
        check(
            "... and draws a still arm the same every time, to the eye",
            sum(apart) < 0.5 * len(apart),
            f"{sum(apart) / len(apart):.2f} levels apart on average",
        )
    run = simulate(folder, port, [], ["--style", "nonesuch"])
    check(
        "--style with a name there is none of says which there are",
        run.code == 2 and all(name in run.err for name in names),
        f"exit {run.code}: {run.err[-200:]}",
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
        *OPEN_REAL_ARM_SECTION, "tick Move the real arm", "key tab", "key space", "wait 0.2", "state asked_hidden",
        "click-on Cancel", "key tab", "wait 0.1", "untick Move the real arm", "click-on Sliders", "wait 0.1",
        "state posing",
        "dragball 60 -90", "wait 1.6", "state dropped",
        "click-on View", "wait 0.1", "state posing_view",
        "click-on Home", "wait 0.1", "state posing_home",
        "dragball -60 60", "wait 1.6", "state dropped_again",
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
        "click-on Stop: back to rest", "wait 0.3", "state stopping", "wait 10", "state stopped", "quit"], STUDIO_STYLE)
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
        *OPEN_REAL_ARM_SECTION, "click-on Follow live arm", "click-on View", "wait-for source Live 5", "wait 3",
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
            "click-on Home", "tick Move the real arm", "click-on Play physics", "wait 0.1", "state asked",
            "click-on Cancel", "untick Move the real arm", *ADD_BOX, "wait 0.1", "state box",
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
        ["Home", "Toolbox", "World", "View"],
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
            "click-on Play physics", "click-on Switch the motors on and play", "wait 1.5", *go, f"state {page}_before",
            f"key {key}", "wait 0.1", f"state {page}",
        ]

    begin, at_rest = [*OPEN_REAL_ARM_SECTION, "tick Move the real arm", *play_recording("wave")], [
        "wait-for motors_on 0 20", "wait 0.2", "click-on View", "click-on Home",
    ]
    pages_there = ("Home", "Toolbox", "World", "View", "Keys")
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
        "click-on Sliders", "slide Elbow 0.4", "wait 0.1", "click-on Switch the motors on", "wait-for have_ranges 1 5",
        "slide Elbow 0.4", "wait 0.8",
    ]
    places = {
        **{page: [f"click-on {page}"] for page in ("Toolbox", "World", "View", "Keys")},
        "Home": [],
        "hidden": ["key tab"],
    }
    run = simulate(folder, port, [
        *OPEN_REAL_ARM_SECTION, "tick Move the real arm",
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
        *twice("let_go"), *OPEN_REAL_ARM_SECTION, "click-on Follow live arm", "wait-for source Live 5", *twice("live"),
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
            *OPEN_REAL_ARM_SECTION, "tick Move the real arm", *switch_on, "state Home",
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
    said = {"while it is asked about the motors": [], "while the arm plays": ["Stop: back to rest"]}
    asked, on_arm = said
    on_screen, live = "while a recording plays on screen", "while it follows the arm"
    run = simulate(folder, port, [
        "wait 0.3", *OPEN_REAL_ARM_SECTION, "tick Move the real arm", *play_recording("wave"), "click-on Keys",
        *look("at first"), "click-on Home", "click-on Play physics", "click-on Keys", *look(asked),
        "click-on Switch the motors on and play", "wait 1.5", "click-on Keys", *look(on_arm),
        "click-on Stop: back to rest", "wait 0.1", "state returning",
        "wait-for motors_on 0 30", "wait 0.1", "click-on Keys", *look("with the arm at rest"), *PICK_ARM,
        "untick Move the real arm", "untick Physics", "click-on Keys", *look("before it plays"),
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


def table_grid(check, root, port):
    folder = make_folder(root, "table_grid", {"wave": wave_samples(4)})
    on = lambda state: state["table_grid"] == "1"
    run = simulate(folder, port, [
        "click-on View", "wait 0.3", "state start",
        "key g", "state key_on",
        "key g", "state key_off",
        "click-on Home", "click-on table", "wait 0.1", f"click-on {GRID_LABEL}", "state switch_on",
        "click-on View", "wait 0.1", "shot studio", "wait 0.2", "click-on Traced", "wait 0.3", "state traced",
        "shot traced", "wait 0.2", "key g", "state traced_key",
        "click-on Home", f"click-on {GRID_LABEL}", "state traced_switch",
        "click-on View", "click-on Studio", "wait 0.3", "state back",
        "click-on Home", f"click-on {GRID_LABEL}", "state switch_off",
        "click-on World", "wait 0.2", FOCUS_SCENE_NAME, "wait 0.2", "type g", "wait 0.1", "key g", "wait 0.1",
        "state typing",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check("the grid is off to begin with", not on(run["start"]), run["start"]["table_grid"])
    check("G switches it on", on(run["key_on"]), run["key_on"]["table_grid"])
    check("... and off again", not on(run["key_off"]), run["key_off"]["table_grid"])
    check(
        "its box in Properties does the same",
        on(run["switch_on"]) and not on(run["switch_off"]),
        (run["switch_on"]["table_grid"], run["switch_off"]["table_grid"]),
    )
    check(
        "traced keeps it, and has the same page",
        on(run["traced"]) and controls(run["traced"]) == controls(run["start"]),
        run["traced"]["controls"],
    )
    check(
        "... where G and the box do what they do in studio",
        not on(run["traced_key"]) and on(run["traced_switch"]),
        (run["traced_key"]["table_grid"], run["traced_switch"]["table_grid"]),
    )
    check("the grid is still there back in studio", on(run["back"]), run["back"]["table_grid"])
    check(
        "a g typed into a name is only a letter",
        (
            not on(run["typing"])
            and run["typing"]["editing"] == "1"
            and any(text.words == "g" for text in menu_texts(run["typing"]))
        ),
        (run["typing"]["table_grid"], menu_texts(run["typing"])),
    )
    menus = []
    for name in ("studio", "traced"):
        width, height, rows = png_pixels(folder / f"{name}.png")
        left = 3 * (width * (1280 - menu_width_points()) // 1280 + 2)
        menus.append([row[left:] for row in rows[height * 290 // 800:]])
    check("everything below the styles is in the same place in both", menus[0] == menus[1], "")

    run = simulate(folder, port, ["wait 0.3", "state s", "quit"], STUDIO_STYLE + ["--grid"])
    check("--grid starts with it on", run.code == 0 and on(run["s"]), f"exit {run.code}: {run.err[-200:]}")
    run = simulate(folder, port, ["wait 2.5", "state s", "quit"], STUDIO_STYLE + ["--press", "g"])
    check("--press g presses it", run.code == 0 and on(run["s"]), f"exit {run.code}: {run.err[-200:]}")

    for style, size in (("studio", (1280, 800)), ("traced", (640, 400))):
        def picture(name, *more):
            path = folder / f"{style}-{name}.png"
            simulate(folder, port, [], [
                "--style",
                style,
                "--size",
                *size,
                "--pose",
                0,
                -100,
                95,
                70,
                0,
                0.05,
                "--view",
                0,
                89,
                "--after",
                0.4,
                "--screenshot",
                path,
                *more,
            ])
            return png_pixels(path)

        width, height, plain = picture("plain")
        grid = picture("grid", "--grid")[2]
        changed = [
            (x, y)
            for y, (a, b) in enumerate(zip(plain, grid))
            if a != b
            for x in range(width)
            if sum(a[3 * x:3 * x + 3]) - sum(b[3 * x:3 * x + 3]) > 24
        ]
        check(
            f"{style}: the grid shows in the picture, as thin lines",
            0.0005 < len(changed) / (width * height) < 0.03,
            f"{len(changed)} of {width * height} pixels darker",
        )
        across = sorted({x for x in range(width) if sum(1 for spot in changed if spot[0] == x) > 0.15 * height})
        lines = [x for i, x in enumerate(across) if not i or x > across[i - 1] + 2]
        apart = [b - a for a, b in zip(lines, lines[1:])]
        check(
            f"{style}: thirteen lines run away from the base, 60 cm to either side, evenly spaced and one through "
            "its middle",
            len(lines) == 13 and abs(lines[6] - width / 2) <= 3 and max(apart) - min(apart) <= 3,
            f"at {lines} of {width}",
        )
        check(
            f"{style}: ... all on the table",
            all(y > 0.285 * height for _, y in changed),
            min(y for _, y in changed) / height,
        )


def below_frame_rate(height: int) -> int:
    return height * 50 // 800


def between_chips_and_message(height: int) -> slice:
    return slice(below_frame_rate(height), height * 690 // 800)


def light(check, root, port):
    folder = make_folder(root, "light", {})
    presets = LIGHT_LABELS.split("|")
    pick = lambda name: f"click-on Light: {name}"
    look = lambda name: ["wait 0.2", f"state {name}", f"shot {name}", "wait 0.3"]
    run = simulate(folder, port, [
        "click-on View", "wait 0.4", *look("start"),
        *(step for name in presets[1:] for step in (pick(name), *look(name))), pick(presets[0]), *look("back"), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("it starts in the Studio light", run["start"]["light"], "Studio")
    check("the presets stand under a heading of their own", menu_says(run["start"], "Light"), run["start"]["texts"])
    view = {}
    for name in ("start", *presets[1:], "back"):
        width, height, rows = png_pixels(folder / f"{name}.png")
        across = 3 * int(width * number(run[name], "view_width") / numbers(run[name], "window")[0])
        view[name] = [row[:across] for row in rows[below_frame_rate(height):]]
    apart = lambda a, b: sum(
        sum(abs(p - q) for p, q in zip(one[::7], two[::7]))
        for one, two in zip(view[a][::7], view[b][::7])
    ) / sum(len(row[::7]) for row in view[a][::7])
    for name in presets[1:]:
        check.equal(f"one click picks {name}", run[name]["light"], name)
        check(
            f"... which is the one that is lit in the menu",
            set(highlighted_labels(folder / f"{name}.png", run[name], presets[1:])) == {name},
            highlighted_labels(folder / f"{name}.png", run[name], presets[1:]),
        )
        check(
            f"... and the picture is another one",
            apart("start", name) > 5,
            f"{apart('start', name):.1f} levels apart on average",
        )
        check(
            f"... of the same arm, from the same place, in the same style",
            all(
                run[name][key] == run["start"][key]
                for key in ("eye", "heading_deg", "last_sample", "page", "controls", "style")
            ),
            "",
        )
    check(
        "Daylight and Desk lamp are not the same",
        apart(*presets[1:]) > 5,
        f"{apart(*presets[1:]):.1f} levels apart on average",
    )
    differing = sum(one != two for one, two in zip(view["start"], view["back"]))
    check(
        "back in the Studio light every pixel is as it was",
        run["back"]["light"] == "Studio" and differing == 0,
        f"{differing} rows differ",
    )

    run = simulate(folder, port, [
        "wait 0.3", "click-on View", pick("Desk lamp"), "state picked",
        "click-on Home", *ADD_BOX, *save_as("dim"), "state saved",
        "click-on View", pick("Daylight"), "wait 0.1", "state changed",
        *open_world("dim"), "state opened",
        *NEW_WORLD, "state new",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "another light is nothing to save or to undo",
        (
            (run["picked"]["scene_unsaved"], run["picked"]["undo_steps"]) == ("0", "0")
            and (run["changed"]["scene_unsaved"], run["changed"]["undo_steps"]) == ("0", run["saved"]["undo_steps"])
        ),
        (run["picked"]["scene_unsaved"], run["changed"]["scene_unsaved"]),
    )
    check(
        "a world says in which light it was saved",
        'light="Desk lamp"' in (folder / "scenes" / "dim" / "scene.xml").read_text(),
        "",
    )
    check(
        "... so opened it is seen in that",
        (run["changed"]["light"], run["opened"]["scene"], run["opened"]["light"]) == ("Daylight", "dim", "Desk lamp"),
        (run["opened"]["scene"], run["opened"]["light"]),
    )
    check.equal("... and a new one in the light that is on", run["new"]["light"], "Desk lamp")

    for name in presets:
        run = simulate(folder, port, ["wait 0.3", "state s", "quit"], STUDIO_STYLE + ["--light", name])
        check(
            f"--light {name!r} starts in it",
            run.code == 0 and run["s"]["light"] == name,
            f"exit {run.code}: {run.err[-200:]}",
        )
    run = simulate(folder, port, [], ["--light", "Candle"])
    check(
        "--light with a name there is none of says which there are",
        run.code == 2 and all(name in run.err for name in presets),
        f"exit {run.code}: {run.err[-200:]}",
    )


def video(check, root, port):
    folder = make_folder(root, "video", {"wave": wave_samples(8)})
    videos = folder / "videos"
    run = simulate(folder, port, [
        *PICK_ARM, *play_recording("wave"), "untick Physics", "click-on Play physics", "click-on View", "wait 0.5",
        "state before",
        "key v", "wait 0.5", "state filming",
        "wait 2.5", "state filming_on",
        "key v", "wait 0.6", "state saved",
        "click-on Video (V)", "wait 1.5", "state filming_again",
        "click-on Stop video (V)", "wait 0.6", "state saved_again",
        "key v", "wait 1.0", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "no video is being recorded to begin with",
        run["before"]["filming"] == "0" and "Video (V)" in controls(run["before"]),
        run["before"]["filming"],
    )
    filming = run["filming"]
    check.equal("V starts one", filming["filming"], "1")
    check(
        "the button becomes Stop video",
        "Stop video (V)" in controls(filming) and "Video (V)" not in controls(filming),
        filming["controls"],
    )
    took = number(run["filming_on"], "time") - number(filming, "time")
    pictures = int(run["filming_on"]["video_pictures"]) - int(filming["video_pictures"])
    check(
        "it takes pictures at up to sixty a second",
        30 * took < pictures <= 62 * took,
        f"{pictures} pictures in {took:.2f} s",
    )
    check(
        "the simulator keeps its frame rate while recording",
        number(run["filming_on"], "fps") > 50,
        run["filming_on"]["fps"],
    )
    saved = run["saved"]
    check("V again stops it", saved["filming"] == "0" and "Video (V)" in controls(saved), saved["filming"])
    shortest = difference(run["before"], run["filming_on"]) + 0.25 - (difference(run["before"], filming) - 0.75)
    longest = difference(run["before"], saved) - 0.85 - 0.25
    lengths = [f".mp4 (0:{second:02d})" for second in range(int(shortest - 0.3), int(longest + 0.05) + 1)]
    check(
        "the view says what was saved and how long it is",
        saved["toast"].startswith("Saved videos/so101-20") and saved["toast"].endswith(tuple(lengths)),
        (saved["toast"], f"{shortest:.2f} to {longest:.2f} s"),
    )
    check.equal("the button starts one too", run["filming_again"]["filming"], "1")
    check(
        "... and stops it",
        run["saved_again"]["filming"] == "0" and run["saved_again"]["toast"].startswith("Saved videos/"),
        run["saved_again"]["toast"],
    )
    files = sorted(videos.glob("*.mp4"))
    check(
        "three videos were saved, the last when the simulator quit",
        len(files) == 3 and "the simulator was closed" in run.out,
        [f.name for f in files],
    )
    width, height = (int(v) for v in run["before"]["window"].split())
    for file in files:
        data = file.read_bytes()
        check(
            f"{file.name} is an MPEG-4 file with its index written",
            data[4:8] == b"ftyp" and b"moov" in data and b"avc1" in data,
            f"{len(data)} bytes",
        )
    probe = shutil.which("ffprobe")
    if probe and files:
        said = subprocess.run([
            probe,
            "-v",
            "error",
            "-show_entries",
            "stream=codec_name,width,height,nb_frames:format=duration",
            "-of",
            "default=nw=1",
            str(files[0]),
        ], capture_output=True, text=True).stdout
        facts = dict(line.split("=") for line in said.strip().split("\n") if "=" in line)
        check("it is H.264", facts.get("codec_name") == "h264", facts)
        check(
            "the size of the window, in whole pixels",
            int(facts["width"]) % width == 0 and int(facts["width"]) * height == int(facts["height"]) * width,
            facts,
        )
        check(
            "as long as it was recorded for",
            shortest - 0.3 < float(facts["duration"]) < longest + 0.05,
            f"{facts['duration']} s, recorded for {shortest:.2f} to {longest:.2f} s",
        )
        check(
            "with every picture taken in it",
            abs(int(facts["nb_frames"]) - int(saved["video_pictures"])) <= 1,
            (facts["nb_frames"], saved["video_pictures"]),
        )


def tools(check, root, port):
    folder = make_folder(root, "tools", {"wave": wave_samples(4)})
    demo = STREAMER / "recordings" / "demo.txt"
    if demo.exists():
        done = subprocess.run([str(SIMULATOR), "--check-table", "demo"], capture_output=True, text=True)
        check(
            "--check-table finds the demonstration clear of the table",
            done.returncode == 0 and "stays clear of the table in all" in done.stdout,
            done.stdout.strip().split(": ")[-1],
        )
    through = folder / "through.txt"
    samples = []
    for n in range(240):
        pose = list(REST_POSE)
        pose[LIFT] = REST_POSE[LIFT] + math.radians(60) * n / 239
        samples.append((1000 + n / 120, pose))
    write_recording(through, samples)
    done = subprocess.run([str(SIMULATOR), "--check-table", str(through)], capture_output=True, text=True)
    said = done.stdout.strip().split(": ")[-1]
    check(
        "--check-table finds one that goes through it",
        done.returncode == 1 and "is in the table in" in said and "deepest" in said,
        said,
    )
    deepest = float(said.split("deepest ")[1].split(" mm")[0])
    check("... and by a believable amount", 5 < deepest < 300, f"{deepest} mm")
    done = subprocess.run([str(SIMULATOR), "--check-table", "no such recording"], capture_output=True, text=True)
    check(
        "--check-table on a recording that is not there is an error",
        done.returncode == 1 and "No recording at" in done.stderr,
        done.stderr.strip()[:80],
    )
    empty = folder / "empty.txt"
    empty.write_text("# so101-angles v1\n")
    done = subprocess.run([str(SIMULATOR), "--check-table", str(empty)], capture_output=True, text=True)
    check(
        "... and so is one with no samples",
        done.returncode == 1 and "has no samples" in done.stderr,
        done.stderr.strip()[-40:],
    )

    if demo.exists():
        done = subprocess.run([str(SIMULATOR), "--check-self", "demo"], capture_output=True, text=True)
        check(
            "--check-self finds the demonstration clear of itself",
            done.returncode == 0 and "stays clear of itself in all" in done.stdout,
            done.stdout.strip().split(": ")[-1],
        )
    folding = folder / "folding.txt"
    opened = list(REST_POSE)
    opened[LIFT], opened[ELBOW] = math.radians(-9.5), math.radians(-48.7)
    samples = [(1000 + n / 120, [a + (b - a) * n / 239 for a, b in zip(REST_POSE, opened)]) for n in range(240)]
    for n in range(240):
        pose = list(opened)
        pose[ELBOW] = opened[ELBOW] + (math.radians(97) - opened[ELBOW]) * n / 239
        samples.append((1002 + n / 120, pose))
    write_recording(folding, samples)
    done = subprocess.run([str(SIMULATOR), "--check-self", str(folding)], capture_output=True, text=True)
    said = done.stdout.strip().split(": ")[-1]
    check(
        "--check-self finds one that goes into itself",
        done.returncode == 1 and "is in itself in" in said and "deepest" in said,
        said,
    )
    check("... and says which two parts", "base_link" in said and "gripper_link" in said, said)
    deepest = float(said.split("deepest ")[1].split(" mm")[0])
    check("... and by a believable amount", 3 < deepest < 40, f"{deepest} mm")
    done = subprocess.run([str(SIMULATOR), "--check-table", str(folding)], capture_output=True, text=True)
    check(
        "... though it never touches the table",
        done.returncode == 0 and "stays clear of the table" in done.stdout,
        done.stdout.strip().split(": ")[-1],
    )
    done = subprocess.run([str(SIMULATOR), "--check-self", "no such recording"], capture_output=True, text=True)
    check(
        "--check-self on a recording that is not there is an error",
        done.returncode == 1 and "No recording at" in done.stderr,
        done.stderr.strip()[:80],
    )

    done = subprocess.run([str(SIMULATOR), "--check-ik", "400"], capture_output=True, text=True)
    check("--check-ik passes its own bar", done.returncode == 0, done.stdout.strip()[-200:])
    followed = float(done.stdout.split("all the way in ")[1].split("(")[1].split("%")[0])
    anywhere = float(done.stdout.split("and in ")[1].split("(")[1].split("%")[0])
    check("the solver follows a moving target in at least nine cases in ten", followed >= 90, f"{followed}%")
    check(
        "... and reaches a far-off one nearly always once other starting shapes are tried",
        anywhere >= 98,
        f"{anywhere}%",
    )
    check("... never leaving a joint outside its limits", "No joint ever left its limits." in done.stdout, "")
    again = subprocess.run([str(SIMULATOR), "--check-ik", "400"], capture_output=True, text=True)
    check("the check gives the same answer every time", again.stdout == done.stdout, "")

    done = subprocess.run(
        [str(SIMULATOR), "--dump-fk", "--pose", "0", "0", "0", "0", "0", "0"],
        capture_output=True,
        text=True,
    )
    lines = done.stdout.strip().split("\n")
    check(
        "--dump-fk prints a name and a 4 by 4 matrix for each of the eight links",
        done.returncode == 0 and len(lines) == 8 * 5,
        len(lines),
    )
    check(
        "... with the base at the origin",
        lines[0] == "base_link" and [float(v) for v in lines[1].split()] == [1, 0, 0, 0],
        lines[:2],
    )


def build_parts(check, root, port):
    folder = make_folder(root, "build-parts", {})
    run = simulate(folder, port, [
        "wait 0.3", "wait 0.1", "state empty",
        *set_table(**LOW_LEGLESS_TABLE), *ADD_BOX, *add_from_toolbox("Ball", "Cylinder"), "state added",
        "click-on box-1", "state chosen",
        *type_in("Part Y", "-17"), *type_in("Part width", "12"), *type_in("Part height", "2.5"), "state resized",
        "click-on Keep proportions", *type_in("Part width", "6"), "state in_proportion",
        *type_in("Part X", "3"), *type_in("Part Y", "-15.5"), *type_in("Part up", "7"), "state placed",
        *type_in("Part X", "70"), "state in_the_air",
        "click-on Put down", "state on_floor",
        "click-on Undo", "click-on Undo", "click-on Turn about X", "type ^90", "key tab", "type ^20", "key tab",
        "type ^-45", "key enter", "state turned",
        "click-on Green", "state green",
        "click-on More colors", "slide Hue 0.5", "slide Strength 1", "slide Brightness 0", "state own_color",
        "click-on Copy", "state copied",
        "click-on Copy", "state copied_again",
        "key delete", "state deleted",
        "key cmd-z", "state undone",
        FOCUS_PART_NAME, "wait 0.1", "type ^left wall", "key enter", "state named",
        "click-on Part width", "type ^900", "state too_wide",
        "type ^-", "state no_number",
        "key esc", "state left_alone",
        "click-on ball-1", "dragpart ball-1 -120 -30", "wait 1.6", "state dragged",
        "key cmd-z", "state dragged_back",
        "drag 60 400 60 400", "wait 1.6", "state clicked_beside",
        "dragpart cylinder-1 0 0", "wait 1.6", "state clicked_part",
        "drag 60 400 160 400", "wait 1.6", "state camera_turned",
        "click-on View", "key delete", "state elsewhere",
        "dragpart ball-1 60 0", "wait 1.6", "state dragged_elsewhere",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    empty, added = run["empty"], run["added"]
    check(
        "the page begins with the arm and the table, and nothing else",
        empty["controls"] == labels_with_rail(HOME_PAGE_LABELS) and list(things(empty)) == ["SO-101", "table"],
        empty["controls"],
    )
    check(
        "a new scene has nothing to save or undo",
        (empty["scene_unsaved"], empty["undo_steps"], empty["scene"]) == ("0", "0", ""),
        empty["scene_unsaved"],
    )
    now = added_parts(added)
    check(
        "+ Box and the Toolbox add their shapes",
        [(p.name, p.shape) for p in now.values()] == [("box-1", "box"), ("ball-1", "ball"), ("cylinder-1", "cylinder")],
        added["parts"],
    )
    check(
        "... each in a colour and a place of its own",
        len({tuple(p.color) for p in now.values()}) == 3 and len({tuple(p.place) for p in now.values()}) == 3,
        added["parts"],
    )
    top = table_top_cm(added)
    check(
        "... standing on the table",
        all(all_close([p.middle[2]], [top + p.size[2] / 2], 1e-4) for p in now.values()),
        added["parts"],
    )
    check(
        "the newest is the one picked, with its own fields",
        (
            added["picked"] == "cylinder-1"
            and {
                "Copy", "Delete", "Part width", "Turn about Z", "Material", "More colors", "Mass",
            } <= set(controls(added))
        ),
        added["controls"],
    )
    check.equal("clicking a part in the list picks it", run["chosen"]["picked"], "box-1")

    box = lambda name, part="box-1": added_parts(run[name])[part]
    check("a size is typed in for each side", all_close(box("resized").size, [12, 4, 2.5]), box("resized").size)
    check(
        "... and the part still stands on the table",
        all_close([box("resized").middle[2]], [top + 1.25], 1e-4),
        box("resized").middle,
    )
    check(
        "with proportions kept the other sides follow",
        all_close(box("in_proportion").size, [6, 2, 1.25]),
        box("in_proportion").size,
    )
    check(
        "a place is typed in",
        all_close(box("placed").place, [3, -15.5, 7]) and all_close([box("placed").middle[2]], [top + 4 + 0.625], 1e-4),
        box("placed").middle,
    )
    check(
        "beside the table it stays as high",
        all_close(box("in_the_air").place, [70, -15.5, 7]) and run["in_the_air"]["picked_hangs"] == "1",
        box("in_the_air").place,
    )
    check(
        "... and Put down puts it on the floor",
        all_close([box("on_floor").middle[2]], [top - 3 + 0.625], 1e-3) and run["on_floor"]["picked_hangs"] == "0",
        box("on_floor").middle,
    )
    check(
        "turns are typed in, and Tab goes to the next",
        all_close(box("turned").turns, [90, 20, -45]),
        box("turned").turns,
    )
    check(
        "... and its lowest point stays where it was",
        box("turned").middle[2] > top + 4 + 0.625,
        box("turned").middle,
    )
    check("a swatch colours it", box("green").color != box("turned").color, box("green").color)
    check("... and the sliders do", all_close(box("own_color").color, [0.5, 1, 0], 0.02), box("own_color").color)

    copy = box("copied", "box-2")
    check(
        "Copy makes one just like it, beside it",
        (
            (copy.size, copy.turns, copy.color, copy.shape) == (
                lambda b: (b.size, b.turns, b.color, b.shape)
            )(box("copied"))
            and copy.place != box("copied").place
        ),
        copy,
    )
    check(
        "... and picks it",
        run["copied"]["picked"] == "box-2" and run["copied_again"]["picked"] == "box-3",
        run["copied_again"]["picked"],
    )
    check(
        "Delete takes the picked one away",
        "box-3" not in added_parts(run["deleted"]) and len(added_parts(run["deleted"])) == 4,
        run["deleted"]["parts"],
    )
    check(
        "... and Cmd-Z brings it back as it was",
        run["undone"]["parts"] == run["copied_again"]["parts"] and run["undone"]["picked"] == "box-3",
        run["undone"]["parts"],
    )
    check(
        "a part can be named",
        "left wall" in added_parts(run["named"]) and run["named"]["picked"] == "left wall",
        run["named"]["parts"],
    )

    check(
        "a size that cannot be is not taken, and the limits are said",
        (
            (run["too_wide"]["status"], run["too_wide"]["status_is_warning"]) == ("Part width can be 0.48 to 100.", "1")
            and run["too_wide"]["parts"] == run["named"]["parts"]
        ),
        run["too_wide"]["status"],
    )
    check(
        "... nor is what is no number",
        run["no_number"]["parts"] == run["named"]["parts"],
        run["no_number"]["status"],
    )
    check(
        "Esc leaves the field as it was",
        run["left_alone"]["parts"] == run["named"]["parts"] and run["left_alone"]["editing"] == "0",
        run["left_alone"]["parts"],
    )

    before, after = box("left_alone", "ball-1"), box("dragged", "ball-1")
    check(
        "a part is dragged with the mouse, and stays on the table",
        after.place != before.place and after.place[2] == 3 and all_close([after.middle[2]], [before.middle[2]], 1e-6),
        (before.place, after.place),
    )
    heading, eye = math.radians(number(run["dragged"], "heading_deg")), numbers(run["dragged"], "eye")
    moved = [after.middle[i] - before.middle[i] for i in range(2)]
    to_the_right = moved[0] * math.sin(heading) - moved[1] * math.cos(heading)
    ahead = [after.middle[i] - 100 * eye[i] for i in range(3)]
    pitch = math.radians(number(run["dragged"], "pitch_deg"))
    depth = (ahead[0] * math.cos(heading) + ahead[1] * math.sin(heading)) * math.cos(pitch) + ahead[2] * math.sin(pitch)
    check(
        "... as far to the left as the mouse went",
        abs(to_the_right / (-120 * depth * 2 * math.tan(math.radians(FIELD_OF_VIEW_DEGREES / 2)) / 800) - 1) < 0.1,
        (moved, to_the_right, depth),
    )
    check.equal("... which is one step to undo", run["dragged_back"]["parts"], run["left_alone"]["parts"])
    check.equal("... and does not turn the camera", run["dragged"]["heading_deg"], run["left_alone"]["heading_deg"])
    check.equal("a click beside the parts picks none", run["clicked_beside"]["picked"], "")
    check(
        "a click on a part picks it, and leaves it where it is",
        run["clicked_part"]["picked"] == "cylinder-1" and run["clicked_part"]["parts"] == run["dragged_back"]["parts"],
        run["clicked_part"]["picked"],
    )
    check(
        "dragging beside the parts turns the camera, and the part stays picked",
        (
            run["camera_turned"]["heading_deg"] != run["clicked_part"]["heading_deg"]
            and run["camera_turned"]["picked"] == "cylinder-1"
        ),
        (run["camera_turned"]["heading_deg"], run["camera_turned"]["picked"]),
    )
    check(
        "on another page neither Delete nor the mouse changes a part",
        run["elsewhere"]["parts"] == run["dragged_elsewhere"]["parts"] == run["dragged_back"]["parts"],
        run["dragged_elsewhere"]["parts"],
    )


def home_tools(check, root, port):
    folder = make_folder(root, "home-tools", {})
    drag = lambda across, name: [f"dragpart box-1 {across} 0", "wait 1.6", f"state {name}"]
    picking = [
        step
        for tool in ("Select", "Scale", "Rotate")
        for step in (
            "key 1",
            WAIT_FOR_CAMERA,
            "click-on Workspace",
            f"click-on {tool}",
            *drag(0, tool + "_clicked"),
            "click-on Workspace",
            *drag(90, tool + "_dragged"),
        )
    ]
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        *ADD_BOX, *type_in("Part X", "28"), "state built",
        *picking, "key 1", WAIT_FOR_CAMERA, "click-on Move", "click-on Workspace", *drag(90, "moved"), "click-on Undo",
        "state moved_back",
        "dragpart box-1 90 0", "wait 0.6", "state dragging",
        "key esc", "wait 0.1", "state given_up",
        "wait 1.4", "state let_go",
        "click-on Toolbox", *drag(60, "dragged_on_toolbox"), *drag(0, "clicked_on_toolbox"), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    built = run["built"]
    check.equal("Move is the tool to begin with", run["start"]["tool"], "move")
    for tool in ("Select", "Scale", "Rotate"):
        clicked, dragged = run[tool + "_clicked"], run[tool + "_dragged"]
        check(
            f"{tool}: a click on a part picks it",
            (
                (clicked["tool"], clicked["picked"]) == (tool.lower(), "box-1")
                and clicked["heading_deg"] == built["heading_deg"]
            ),
            (clicked["tool"], clicked["picked"]),
        )
        check(
            f"{tool}: a drag over a part turns the camera, and picks nothing",
            dragged["heading_deg"] != clicked["heading_deg"] and dragged["picked"] == "",
            (dragged["heading_deg"], dragged["picked"]),
        )
        check(
            f"{tool}: ... and the part stays where it is",
            clicked["parts"] == dragged["parts"] == built["parts"],
            dragged["parts"],
        )
    moved = run["moved"]
    check(
        "Move: a drag takes the part along and picks it, and the camera stays",
        (
            moved["parts"] != built["parts"]
            and moved["picked"] == "box-1"
            and moved["heading_deg"] == built["heading_deg"]
        ),
        (moved["parts"], moved["picked"]),
    )
    check.equal("... in one step to undo", run["moved_back"]["parts"], built["parts"])
    check(
        "Esc in the middle of a drag puts the part back",
        (
            run["dragging"]["parts"] != built["parts"]
            and run["given_up"]["parts"] == built["parts"]
            and run["given_up"]["undo_steps"] == run["moved_back"]["undo_steps"]
        ),
        run["given_up"]["parts"],
    )
    check(
        "... and what is left of the drag moves neither it nor the camera",
        (run["let_go"]["parts"], run["let_go"]["heading_deg"]) == (built["parts"], built["heading_deg"]),
        run["let_go"]["heading_deg"],
    )
    check(
        "parts are dragged with the Toolbox open too, and it stays open",
        run["dragged_on_toolbox"]["parts"] != built["parts"] and run["dragged_on_toolbox"]["shown"] == "Toolbox",
        run["dragged_on_toolbox"]["shown"],
    )
    check(
        "... and a click on one shows it on Home",
        (run["clicked_on_toolbox"]["shown"], run["clicked_on_toolbox"]["picked"]) == ("Home", "box-1"),
        run["clicked_on_toolbox"]["shown"],
    )


def pull_side(state: dict, name: str, handle: str, longer: float, carries_arm=False) -> tuple[float, float]:
    part, eye, axis, end = things(state)[name], Eye(state), "xyz".index(handle[1]), 1 if handle[0] == "+" else -1
    axes = turned_axes(part.turns)
    out = [end * v for v in axes[axis]]
    side = add(part.middle, out, part.size[axis] / 2)
    away = longer / 2 * (1 + out[2] * abs(out[2]) * (-1 if carries_arm else 1))
    pressed = handles_on_screen(state)[handle]
    beyond = min(
        (n / 100 for n in range(-3000, 3000)),
        key=lambda cm: math.dist(eye.on_screen(add(side, out, cm)), pressed),
    )
    begin, to = eye.on_screen(add(side, out, beyond)), eye.on_screen(add(side, out, beyond + away))
    return to[0] - begin[0], to[1] - begin[1]


def degrees_between(state: dict, name: str, axis: int, begin, to) -> float:
    part, eye = things(state)[name], Eye(state)
    about = [turned_axes([0, part.turns[1], part.turns[2]])[0], turned_axes([0, 0, part.turns[2]])[1], [0, 0, 1]][axis]
    at = []
    for spot in (begin, to):
        ray = eye.ray(spot)
        far = dot(add(part.middle, eye.at, -1), about) / dot(ray, about)
        at.append(add(add(eye.at, ray, far), part.middle, -1))
    return math.degrees(math.atan2(dot(cross(at[0], at[1]), about), dot(at[0], at[1])))


def scaling(check, root, port):
    folder = make_folder(root, "scaling", {})
    boxes = {
        "upright": [
            *ADD_BOX, *type_in("Part X", "14"), *type_in("Part Y", "-14"), *type_in("Part width", "5"),
            *type_in("Part depth", "4"), *type_in("Part height", "3"),
        ],
        "turned": [
            *ADD_BOX, *type_in("Part X", "14"), *type_in("Part Y", "-14"), *type_in("Part up", "4"),
            *type_in("Turn about X", "20"), *type_in("Turn about Y", "-35"), *type_in("Turn about Z", "50"),
        ],
    }
    for size, how in (((1280, 800), "upright"), ((900, 600), "turned")):
        build = boxes[how]
        what = f"{size[0]} x {size[1]}, {how}"
        shown = [step for view, go in LOOK_FROM.items() for step in (*go, f"state {view}")]
        look = simulate(folder, port, [
            "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), *build, "click-on Scale", *shown, "quit",
        ], STUDIO_STYLE + ["--size", *size])
        check.ran_clean(look)
        tries = [
            (view, handle, (1, -1)[n % 2])
            for view in LOOK_FROM
            for n, handle in enumerate(handles_on_screen(look[view]))
        ]
        check(
            f"{what}: each number has a handle from all sides together, and at least two of them from every one",
            (
                {handle[1] for _, handle, _ in tries} == set("xyz")
                and all(len({handle[1] for handle in handles_on_screen(look[view])}) >= 2 for view in LOOK_FROM)
            ),
            tries,
        )
        steps, last = [], None
        for view, handle, longer in tries:
            right, down = pull_side(look[view], "box-1", handle, longer)
            steps += [
                *(LOOK_FROM[view] if view != last else []), f"draghandle {handle} {right:.2f} {down:.2f}", "wait 1.6",
                f"state {view}{handle}{longer}",
                "click-on Undo", f"state {view}{handle}{longer}_undone",
            ]
            last = view
        run = simulate(folder, port, [
            "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), *build, "click-on Scale", *steps, "quit",
        ], STUDIO_STYLE + ["--size", *size], timeout=300)
        check.ran_clean(run)
        for view, handle, longer in tries:
            before, after, undone = look[view], run[f"{view}{handle}{longer}"], run[f"{view}{handle}{longer}_undone"]
            was, now, axis = added_parts(before)["box-1"], added_parts(after)["box-1"], "xyz".index(handle[1])
            wanted = [side + (longer if i == axis else 0) for i, side in enumerate(was.size)]
            check(
                f"{what}, {view}: {handle} makes that side {longer} cm longer, as far as the mouse goes, and no other",
                all_close(now.size, wanted, 0.11),
                (was.size, now.size),
            )
            check(
                f"{what}, {view}: {handle} leaves the part where it stands",
                all_close(now.place + now.turns, was.place + was.turns, 1e-6),
                (was.place, now.place),
            )
            check(
                f"{what}, {view}: {handle} does not turn the camera",
                all_close(
                    [number(after, k) for k in ("heading_deg", "pitch_deg")],
                    [number(before, k) for k in ("heading_deg", "pitch_deg")],
                    1e-4,
                ),
                after["heading_deg"],
            )
            check(
                f"{what}, {view}: one Undo takes back the drag of {handle}",
                undone["parts"] == before["parts"] and number(after, "undo_steps") == number(undone, "undo_steps") + 1,
                undone["parts"],
            )


def scaling_under_arm(check, root, port):
    folder = make_folder(root, "scaling-under-arm", {})
    longer = {"table": 4, "table lower": -1, "table deeper": 1, "box under the arm": 2, "second table": 4, "box": 3}
    grips = {
        "table": "-z",
        "table lower": "-z",
        "table deeper": "+y",
        "box under the arm": "-z",
        "second table": "+z",
        "box": "+z",
    }
    names = {"box under the arm": "box-2", "second table": "table-2", "box": "box-1"}
    under_arm = [
        "click-on SO-101", *type_in("Part up", "12"), *ADD_BOX, *type_in("Part X", "0"), *type_in("Part Y", "0"),
        *type_in("Part width", "16"), *type_in("Part depth", "16"), "click-on SO-101", "click-on Put down",
        "click-on box-2",
    ]
    picks = {
        "table": ["click-on table"],
        "table lower": [],
        "table deeper": [],
        "second table": [
            *add_from_toolbox("Table"), *type_in("Part height", "3"), *type_in("Part width", "14"),
            *type_in("Part depth", "14"), *type_in("Part Y", "34"), *type_in("Part X", "9"),
        ],
        "box": ["click-on box-1"],
        "box under the arm": under_arm,
    }
    for size in ((1280, 800), (900, 600)):
        def steps(pulls: dict) -> list[str]:
            each = [
                step
                for name, pick in picks.items()
                for step in (*pick, "wait 0.2", f"state {name}", *(pulls[name] if pulls else []))
            ]
            return [
                "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), *ADD_BOX, *type_in("Part X", "20"),
                *type_in("Part Y", "-14"), "click-on Scale", *each, "quit",
            ]

        look = simulate(folder, port, steps({}), STUDIO_STYLE + ["--size", *size])
        check.ran_clean(look)
        pulls = {}
        for name, handle in grips.items():
            right, down = pull_side(look[name], names.get(name, "table"), handle, longer[name], handle == "-z")
            pulls[name] = [
                f"draghandle {handle} {right:.2f} {down:.2f}", "wait 0.7", f"state {name}_held",
                "wait 0.9", f"state {name}_after",
                "click-on Undo", "wait 0.2", f"state {name}_undone",
                f"draghandle {handle} {right:.2f} {down:.2f}", "wait 0.7", "key esc", "wait 0.9",
                f"state {name}_given_up",
            ]
        run = simulate(folder, port, steps(pulls), STUDIO_STYLE + ["--size", *size])
        check.ran_clean(run)
        for name, handle in grips.items():
            what, part = f"{size[0]} x {size[1]}, {name}", names.get(name, "table")
            before, held, after, undone = run[name], run[name + "_held"], run[name + "_after"], run[name + "_undone"]
            was, now, spots = things(before), things(after), handles_on_screen(before)
            carries_arm, axis = handle == "-z" or name == "table deeper", "xyz".index(handle[1])
            check(
                f"{what}: the handle for its height is {'below' if carries_arm else 'on top'}, and only there",
                {spot for spot in spots if spot[1] == "z"} == {"-z" if carries_arm else "+z"},
                before["handles"],
            )
            wanted = [side + (longer[name] if i == axis else 0) for i, side in enumerate(was[part].size)]
            check(
                f"{what}: {handle} makes it {longer[name]} cm longer there, as far as the mouse goes, and nowhere else",
                all_close(now[part].size, wanted, 0.11),
                (was[part].size, now[part].size),
            )
            right, down = pull_side(before, part, handle, longer[name], handle == "-z")
            there = add(spots[handle], (right, down))
            check(
                f"{what}: the handle is where the mouse went",
                math.dist(handles_on_screen(after)[handle], there) < 3,
                (handles_on_screen(after)[handle], there),
            )
            check(
                f"{what}: while it is held no other handle is there",
                list(handles_on_screen(held)) == [handle],
                held["handles"],
            )
            done = (things(held)[part].size[axis] - was[part].size[axis]) / longer[name]
            check(
                f"{what}: ... and it goes along with the side",
                (
                    0.2 < done < 0.95
                    and math.dist(handles_on_screen(held)[handle], add(spots[handle], (right * done, down * done))) < 3
                ),
                (done, handles_on_screen(held)[handle], spots[handle], there),
            )
            check(
                f"{what}: the arm stays where it is on the screen",
                all_close(now["SO-101"].middle, was["SO-101"].middle) and after["eye"] == before["eye"],
                (was["SO-101"].middle, now["SO-101"].middle),
            )
            goes_down = longer[name] if handle == "-z" else 0
            check(
                f"{what}: ... and the floor {'goes the other way' if goes_down else 'stays too'}",
                abs(number(before, "floor_cm") - number(after, "floor_cm") - goes_down) < 0.11,
                (before["floor_cm"], after["floor_cm"]),
            )
            check(
                f"{what}: ... and what stands on it is not inside it",
                not after["inside_each_other"],
                after["inside_each_other"],
            )
            check(
                f"{what}: one Undo brings the size and the floor back",
                (
                    (undone["parts"], undone["floor_cm"]) == (before["parts"], before["floor_cm"])
                    and number(after, "undo_steps") == number(undone, "undo_steps") + 1
                ),
                (undone["parts"], undone["floor_cm"]),
            )
            given_up = run[name + "_given_up"]
            check(
                f"{what}: Esc in the middle of a drag does so too",
                all(given_up[key] == undone[key] for key in ("parts", "floor_cm", "undo_steps")),
                (given_up["parts"], given_up["floor_cm"], given_up["undo_steps"], undone["undo_steps"]),
            )


def turning(check, root, port):
    folder = make_folder(root, "turning", {})
    place = [
        *ADD_BOX, *type_in("Part X", "14"), *type_in("Part Y", "-14"), *type_in("Part up", "6"),
        *type_in("Part width", "5"),
    ]
    boxes = {
        "upright": place,
        "turned": [
            *place, *type_in("Turn about X", "20"), *type_in("Turn about Y", "-35"), *type_in("Turn about Z", "50"),
        ],
    }
    least_facing = 0.25
    for size, how in (((1280, 800), "upright"), ((900, 600), "turned")):
        build = boxes[how]
        what = f"{size[0]} x {size[1]}, {how}"
        shown = [step for view, go in LOOK_FROM.items() for step in (*go, f"state {view}")]
        look = simulate(folder, port, [
            "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), *build, "click-on Rotate", *shown, "quit",
        ], STUDIO_STYLE + ["--size", *size])
        check.ran_clean(look)
        tries = []
        for view in LOOK_FROM:
            spots = handles_on_screen(look[view])
            for axis in "xyz":
                there = [int(name[2:]) for name in spots if name[0] == axis]
                check(f"{what}, {view}: the ring about {axis} can be grabbed", len(there) >= 4, there)
                part, eye = added_parts(look[view])["box-1"], Eye(look[view])
                about = [
                    turned_axes([0, part.turns[1], part.turns[2]])[0],
                    turned_axes([0, 0, part.turns[2]])[1],
                    [0, 0, 1],
                ]["xyz".index(axis)]
                to_part = add(part.middle, eye.at, -1)
                is_seen_from_its_edge = abs(dot(to_part, about)) / math.hypot(*to_part) < least_facing
                if is_seen_from_its_edge: continue
                pairs = [(a, b) for a in there for b in ((a + 45) % 360, (a - 90) % 360) if b in there]
                tries += [(view, axis, *pairs[len(pairs) // 2])] if pairs else []
        check(f"{what}: all three rings are tried", {axis for _, axis, _, _ in tries} == set("xyz"), tries)
        steps, last = [], None
        for view, axis, a, b in tries:
            begin, to = handles_on_screen(look[view])[f"{axis}@{a}"], handles_on_screen(look[view])[f"{axis}@{b}"]
            steps += [
                *(LOOK_FROM[view] if view != last else []),
                f"draghandle {axis}@{a} {to[0] - begin[0]:.2f} {to[1] - begin[1]:.2f}", "wait 1.6",
                f"state {view}{axis}{a}",
                "click-on Undo", f"state {view}{axis}{a}_undone",
            ]
            last = view
        run = simulate(folder, port, [
            "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), *build, "click-on Rotate", *steps, "quit",
        ], STUDIO_STYLE + ["--size", *size], timeout=300)
        check.ran_clean(run)
        for view, axis, a, b in tries:
            before, after, undone = look[view], run[f"{view}{axis}{a}"], run[f"{view}{axis}{a}_undone"]
            was, now, i = added_parts(before)["box-1"], added_parts(after)["box-1"], "xyz".index(axis)
            begin, to = handles_on_screen(before)[f"{axis}@{a}"], handles_on_screen(before)[f"{axis}@{b}"]
            turned = degrees_between(before, "box-1", i, begin, to)
            wanted = [degrees + (turned if k == i else 0) for k, degrees in enumerate(was.turns)]
            check(
                f"{what}, {view}: the ring about {axis} turns by {turned:.0f} degrees with the mouse, and changes "
                "no other number",
                abs(turned) > 40 and all_close(now.turns, wanted, 1.1),
                (was.turns, now.turns),
            )
            check(
                f"{what}, {view}: ... about the middle, with the lowest point as high as before",
                all_close(now.place + now.size, was.place + was.size, 1e-6),
                (was.place, now.place),
            )
            check(
                f"{what}, {view}: ... and not the camera",
                all_close(
                    [number(after, k) for k in ("heading_deg", "pitch_deg")],
                    [number(before, k) for k in ("heading_deg", "pitch_deg")],
                    1e-4,
                ),
                after["heading_deg"],
            )
            check(
                f"{what}, {view}: ... in one step to undo",
                undone["parts"] == before["parts"] and number(after, "undo_steps") == number(undone, "undo_steps") + 1,
                undone["parts"],
            )


def handles_in_use(check, root, port):
    folder = make_folder(root, "handles", {"wave": wave_samples(8)})
    at = lambda x, y: [*type_in("Part X", str(x)), *type_in("Part Y", str(y))]
    size = lambda *sides: [
        step
        for field, side in zip(("Part width", "Part depth", "Part height"), sides)
        for step in type_in(field, str(side))
    ]
    from_top = ["key 4", WAIT_FOR_CAMERA]
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, *at(14, -14), "click-on Select", "click-on box-1", "wait 0.1", "state select",
        "click-on Rotate", "wait 0.1", "state rotate",
        "click-on Scale", "wait 0.1", "state scale",
        "dragpart box-1 90 0", "wait 1.6", "state beside_handles",
        *from_top, *size(6, 4, 2), "click-on Keep proportions", "state apart",
        "draghandle +x 60 0", "wait 1.6", "state together",
        "click-on Undo", "state together_undone",
        "draghandle +x 60 0", "wait 0.4", "state pulling",
        "key esc", "wait 0.1", "state given_up",
        "wait 1.4", "state let_go",
        "click-on Rotate", "draghandle z@0 -30 -60", "wait 0.4", "state swinging",
        "key esc", "wait 0.1", "state given_up_turn",
        "wait 1.4", "draghandle y@0 40 0", "wait 1.6", "state edge_y",
        "click-on Undo", "draghandle x@90 0 40", "wait 1.6", "state edge_x",
        "click-on Undo", *type_in("Turn about Z", "350"), "draghandle z@0 -30 -60", "wait 1.6", "state past_a_turn",
        "key delete", *ADD_BOX, *at(14, -14), *ADD_BOX, *at(20, -14), "click-on box-1", "click-on Scale",
        "draghandle +x 200 0", "wait 1.6", "state stopped",
        "click-on Undo", *size(7.6), "click-on Rotate", "draghandle z@0 -15 -46", "wait 1.6", "state stopped_turn",
        "click-on Undo", *type_in("Turn about Z", "355"), "draghandle z@0 -15 -46", "wait 1.6",
        "state stopped_past_a_turn",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    box = lambda name: added_parts(run[name])["box-1"]
    camera = lambda name: (run[name]["heading_deg"], run[name]["pitch_deg"])
    check(
        "with Select there are no handles",
        handles_on_screen(run["select"]) == {} and "Dragging turns the camera" in run["select"]["status"],
        (run["select"]["handles"], run["select"]["status"]),
    )
    check(
        "Scale has handles, and says what they do",
        (
            set(handles_on_screen(run["scale"])) >= {"+x", "+y", "+z"}
            and "Drag a handle of box-1" in run["scale"]["status"]
        ),
        (run["scale"]["handles"], run["scale"]["status"]),
    )
    check(
        "... but none on the side the part stands on, for that stays where it is",
        "-z" not in handles_on_screen(run["scale"]),
        run["scale"]["handles"],
    )
    check(
        "a drag on the part, but not on a handle, turns the camera",
        camera("beside_handles") != camera("scale") and box("beside_handles") == box("scale"),
        (camera("scale"), camera("beside_handles")),
    )
    check(
        "Rotate has rings, and says what they do",
        (
            {name[0] for name in handles_on_screen(run["rotate"])} == set("xyz")
            and "Drag a ring around box-1" in run["rotate"]["status"]
        ),
        run["rotate"]["status"],
    )
    was, now = box("apart").size, box("together").size
    check(
        "with Keep proportions all the sides go along",
        now[0] > was[0] + 1 and all_close([n / w for n, w in zip(now, was)], [now[0] / was[0]] * 3, 1e-6),
        (was, now),
    )
    check(
        "... and one Undo brings all of them back",
        box("together_undone").size == was,
        run["together_undone"]["parts"],
    )
    check(
        "Esc in the middle of a drag puts the size back",
        box("pulling").size != was and box("given_up").size == was and box("let_go").size == was,
        (box("pulling").size, box("given_up").size),
    )
    check.equal("... and what is left of the drag does not turn the camera", camera("let_go"), camera("apart"))
    check(
        "... and the turn too",
        box("swinging").turns != [0, 0, 0] and box("given_up_turn").turns == [0, 0, 0],
        (box("swinging").turns, box("given_up_turn").turns),
    )
    check(
        "a ring seen from its edge turns the way the mouse goes along it",
        (
            box("edge_y").turns[1] > 15
            and box("edge_y").turns[::2] == [0, 0]
            and box("edge_x").turns[0] > 15
            and box("edge_x").turns[1:] == [0, 0]
        ),
        (box("edge_y").turns, box("edge_x").turns),
    )
    check(
        "a turn past 360 degrees goes on from 0",
        5 < box("past_a_turn").turns[2] < 100 and box("past_a_turn").turns[:2] == [0, 0],
        box("past_a_turn").turns,
    )
    check(
        "a side stops where another part begins",
        (
            7.5 < box("stopped").size[0] < 8.01
            and "in the way" in run["stopped"]["status"]
            and not run["stopped"]["inside_each_other"]
        ),
        (box("stopped").size, run["stopped"]["status"]),
    )
    check(
        "... and so does a turn",
        2 < box("stopped_turn").turns[2] < 12 and not run["stopped_turn"]["inside_each_other"],
        (box("stopped_turn").turns, run["stopped_turn"]["status"]),
    )
    check(
        "... on the way past 360 degrees too",
        2 < box("stopped_past_a_turn").turns[2] < 12 and not run["stopped_past_a_turn"]["inside_each_other"],
        box("stopped_past_a_turn").turns,
    )

    write_stl(folder / "flat.stl", [((0, 0, 0), (60, 0, 0), (60, 40, 0)), ((0, 0, 0), (60, 40, 0), (0, 40, 0))])
    both = lambda name: [
        "click-on Scale", "wait 0.1", f"state {name}_scale",
        "click-on Rotate", "wait 0.1", f"state {name}_rotate",
    ]
    for window in ((1280, 800), (900, 600)):
        run = simulate(folder, port, [
            "wait 0.3", *ADD_BOX, *at(14, -14), *size(0.1, 0.1, 0.1), *both("tiny"), *from_top, *both("tiny_top"),
            "key 2", WAIT_FOR_CAMERA, *both("tiny_front"), "key 1", WAIT_FOR_CAMERA, "click-on Scale",
            "draghandle +z 0 -40", "wait 1.6", "state tiny_grown",
            *size(4, 4, 4), "click-on Rotate", *type_in("Turn about Y", "90"), *both("same_axis"),
            f"drop {folder / 'flat.stl'}", "wait 0.1", WAIT_FOR_FILES, *both("flat"), "click-on SO-101", *both("robot"),
            "click-on Rotate", "draghandle z@0 60 -60", "wait 1.6", "state robot_turned",
            "click-on Undo", *set_table(width=150, depth=100, height=3), *both("large"), "quit",
        ], STUDIO_STYLE + ["--size", *window])
        check.ran_clean(run)
        what = f"{window[0]} x {window[1]}"
        for name in ("tiny_scale", "tiny_top_scale", "tiny_front_scale", "large_scale"):
            spots, wide = handles_on_screen(run[name]), number(run[name], "view_width")
            nearest = min(math.dist(a, b) for i, a in enumerate(spots.values()) for b in list(spots.values())[i + 1:])
            check(f"{what}, {name}: no handle lies on another one", len(spots) >= 4 and nearest >= 20, (nearest, spots))
            check(
                f"{what}, {name}: all of them are in the view",
                all(10 < x < wide - 10 and 10 < y < window[1] - 10 for x, y in spots.values()),
                spots,
            )
        for name in (
            "tiny_rotate", "tiny_top_rotate", "tiny_front_rotate", "same_axis_rotate", "robot_rotate", "large_rotate",
        ):
            count = {axis: sum(spot[0] == axis for spot in handles_on_screen(run[name])) for axis in "xyz"}
            check(f"{what}, {name}: each ring can be grabbed", min(count.values()) >= 4, count)
        check(
            f"{what}: a tiny part grows with the mouse",
            added_parts(run["tiny_grown"])["box-1"].size[2] > 1,
            added_parts(run["tiny_grown"])["box-1"].size,
        )
        check(
            f"{what}: a flat side has no handle, and the others have",
            {name[1] for name in handles_on_screen(run["flat_scale"])} == set("xy"),
            run["flat_scale"]["handles"],
        )
        check(
            f"{what}: an SO-101 has none, and it is said why",
            handles_on_screen(run["robot_scale"]) == {} and "has one size" in run["robot_scale"]["status"],
            (run["robot_scale"]["handles"], run["robot_scale"]["status"]),
        )
        turned = things(run["robot_turned"])["SO-101"].turns
        check(f"{what}: but it can be turned", abs(turned[2]) > 5 and turned[:2] == [0, 0], turned)

    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, *at(14, -14), *play_on_real_arm(), "wait 2", "click-on table", *both("locked"),
        "click-on SO-101", *both("locked_robot"), "click-on box-1", "click-on Scale", "draghandle +z 0 -40", "wait 0.4",
        "state pulling",
        "key esc", "wait 0.1", "state escape",
        "wait 1", "state after",
        "wait-for motors_on 0 15", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "the table and the robot have no handles while the arm is at work",
        all(
            handles_on_screen(run[name]) == {}
            for name in ("locked_scale", "locked_rotate", "locked_robot_scale", "locked_robot_rotate")
        ),
        run["locked_scale"]["handles"],
    )
    check(
        "Esc in the middle of a drag stops the arm first",
        (
            (
                run["pulling"]["motors_on"],
                run["pulling"]["asked_to_finish"],
                run["escape"]["asked_to_finish"],
            ) == ("1", "0", "1")
            and added_parts(run["escape"])["box-1"].size[2] >= added_parts(run["pulling"])["box-1"].size[2] > 4
        ),
        (run["escape"]["asked_to_finish"], run["escape"]["parts"]),
    )

    typed_then_pressed = lambda up, handle, name: [
        "click-on Part up", f"type ^{up}", f"draghandle {handle}", "wait 0.4", "key esc", "wait 0.1", f"state {name}",
        "wait 1.2",
    ]
    run = simulate(folder, port, [
        "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), *ADD_BOX, *at(14, -14), "state before",
        "click-on Scale", *typed_then_pressed(3.5, "+x 0 0", "scale"), "click-on Rotate",
        *typed_then_pressed(4, "z@0 0 0", "rotate"), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for i, (name, up) in enumerate({"scale": 3.5, "rotate": 4}.items()):
        steps = number(run[name], "undo_steps") - number(run["before"], "undo_steps")
        check(
            f"{name}: Esc while a handle is pressed keeps the number that was typed before",
            added_parts(run[name])["box-1"].place[2] == up and steps == i + 1 and run[name]["picked"] == "box-1",
            (added_parts(run[name])["box-1"].place, steps, run[name]["picked"]),
        )


def explorer(check, root, port):
    folder = make_folder(root, "explorer", {})
    whole_tree = ["wheel 1000 330 -40", "wait 0.2"]
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        "click-on SO-101", "state robot",
        "click-on SO-101", "state robot_open",
        *whole_tree, "state robot_open_end",
        "click-on Elbow", "state joint",
        "key delete", "state joint_after_delete",
        "click-on SO-101", "state robot_again",
        "click-on SO-101", "wait 0.1", "state folded",
        *add_from_toolbox("Ball", "SO-101"), "click-on Workspace", "click-on SO-101-2", "click-on SO-101-2",
        "click-on Elbow of SO-101-2", *whole_tree, "state other_joint",
        "click-on SO-101-2", "click-on SO-101-2", FOCUS_SEARCH, "wait 0.1", "type ^BA", "state found",
        "click-on ball-1", "state found_picked",
        FOCUS_SEARCH, "wait 0.1", "type ^elb", "state joints_found",
        "type ^no such thing", "state none",
        "key esc", "state cleared",
        "click-on Transform", "state section_folded",
        "click-on Transform", "click-on Anchor", "state anchored",
        "click-on Undo", "state unanchored",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    start, robot, joint = run["start"], run["robot"], run["joint"]
    check.equal(
        "the tree begins with the scene, the robot and the table",
        explorer_rows(start),
        ["Workspace", "SO-101", "table"],
    )
    check(
        "... and says what the table is and what the robot does",
        menu_says(start, "Holds still") and menu_says(start, "Table"),
        menu_texts(start),
    )
    check(
        "nothing is picked, so below it are the recordings of the world",
        (
            labels_in_section(start, "Recordings of this world") == RECORDING_LABELS.split("|")
            and "Transform" not in controls(start)
        ),
        start["controls"],
    )
    check(
        "a click on a robot picks it",
        robot["picked"] == "SO-101" and explorer_rows(robot) == ["Workspace", "SO-101", "table"],
        explorer_rows(robot),
    )
    check(
        "... another one opens it",
        (
            run["robot_open"]["picked"] == "SO-101"
            and explorer_rows(run["robot_open"])[:2] + explorer_rows(run["robot_open_end"])[-4:] == [
                "Workspace", "SO-101", *JOINT_NAMES[-3:], "table",
            ]
        ),
        (explorer_rows(run["robot_open"]), explorer_rows(run["robot_open_end"])),
    )
    check(
        "... and it shows its own properties",
        (
            {
                "Move",
                *JOINT_NAMES,
                "Appearance",
                "Plain",
                "Transform",
                "Part X",
                "Turn about Z",
                "Real arm",
            } <= set(controls(robot))
            and not {"Part width", "Material", "Mass in grams", "Weight"} & set(controls(robot))
        ),
        robot["controls"],
    )
    check(
        "a joint shows its angle",
        (
            joint["picked"] == "SO-101"
            and "Elbow" in labels_in_section(joint, "Move")
            and any(re.fullmatch(r"-?\d+°", text.words) for text in menu_texts(joint))
        ),
        joint["controls"],
    )
    check(
        "Delete does not take the robot away when a joint is picked",
        "SO-101" in things(run["joint_after_delete"]) and "cannot" not in run["joint_after_delete"]["status"],
        run["joint_after_delete"]["status"],
    )
    check(
        "a click on the robot goes back to all of it",
        "Delete" in controls(run["robot_again"]) and "Delete" not in controls(joint),
        run["robot_again"]["controls"],
    )
    check.equal("... and another one folds it", explorer_rows(run["folded"]), ["Workspace", "SO-101", "table"])
    check(
        "each robot has joints of its own",
        (
            run["other_joint"]["picked"] == "SO-101-2"
            and "Elbow of SO-101-2" in explorer_rows(run["other_joint"])
            and "Elbow" not in explorer_rows(run["other_joint"])
        ),
        explorer_rows(run["other_joint"]),
    )
    check.equal("the search finds by a part of the name, in capitals or not", explorer_rows(run["found"]), ["ball-1"])
    check.equal("... and what it finds can be picked", run["found_picked"]["picked"], "ball-1")
    check(
        "it finds the joints of robots that are not open, and says whose they are",
        (
            explorer_rows(run["joints_found"]) == ["Elbow", "Elbow of SO-101-2"]
            and menu_says(run["joints_found"], "SO-101-2")
        ),
        explorer_rows(run["joints_found"]),
    )
    check(
        "where there is nothing it says so",
        explorer_rows(run["none"]) == [] and menu_says(run["none"], "Nothing by that name."),
        explorer_rows(run["none"]),
    )
    check.equal(
        "Esc empties the search",
        explorer_rows(run["cleared"]),
        ["Workspace", "SO-101", "table", "ball-1", "SO-101-2"],
    )
    check(
        "a section folds, and the others stay",
        (
            "Part X" not in controls(run["section_folded"])
            and {"Transform", "Material", "Weight"} <= set(controls(run["section_folded"]))
        ),
        run["section_folded"]["controls"],
    )
    check("... and opens again", "Part X" in controls(run["anchored"]), run["anchored"]["controls"])
    ball = lambda name: materials(run[name])["ball-1"].is_anchored
    check(
        "Anchor holds a part where it is, and the button becomes Unanchor",
        ball("anchored") and "Unanchor" in controls(run["anchored"]),
        run["anchored"]["controls"],
    )
    check(
        "... and undo lets go of it",
        not ball("unanchored") and "Anchor" in controls(run["unanchored"]),
        run["unanchored"]["controls"],
    )


def toolbox(check, root, port):
    folder = make_folder(root, "toolbox", {})
    shapes, containers, others = ["Box", "Ball", "Cylinder"], ["Cup", "Bin"], ["Table", "SO-101", "STL file"]
    openables, settable = [
        "Box with lid",
        "Cabinet with door",
        "Cabinet with drawer",
    ], ["Push button", "Switch", "Knob"]
    added = {
        "Box": "box-1",
        "Ball": "ball-1",
        "Cylinder": "cylinder-1",
        "Cup": "cup-1",
        "Bin": "bin-1",
        "Box with lid": "box-with-lid-1",
        "Cabinet with door": "door-cabinet-1",
        "Cabinet with drawer": "drawer-cabinet-1",
        "Push button": "button-1",
        "Switch": "switch-1",
        "Knob": "knob-1",
        "Table": "table-2",
        "SO-101": "SO-101-2",
    }
    look = lambda words, name: [FOCUS_TOOLBOX_SEARCH, "wait 0.1", f"type ^{words}", f"state {name}"]
    for size, wheel in (((1280, 800), "wheel 1000"), ((900, 600), "wheel 640")):
        run = simulate(folder, port, [
            "wait 0.3", "click-on Toolbox", "wait 0.1", "state start",
            f"{wheel} 400 -40", "wait 0.2", "state start_end",
            f"{wheel} 400 40", "wait 0.2",
            *(step for tile in added for step in (f"click-on {tile}", "key enter", "wait 0.1", f"state {added[tile]}")),
            "key cmd-z", "state undone",
            "click-on Home", "state home",
            f"{wheel} 330 40", "wait 0.2", "state home_top",
            f"{wheel} 330 -5", "wait 0.2", "state home_middle",
            "click-on Toolbox", *look(" bA ", "ball"), "click-on Ball", "key enter", "wait 0.1", "state another_ball",
            *look("l", "l"), *look("so-1", "robot"), *look("no such thing", "none"), "click-on Home",
            "click-on Toolbox", "wait 0.1", "state none_later",
            FOCUS_TOOLBOX_SEARCH, "key esc", "state escaped",
            *look("cyl", "cylinder"), *look("<", "emptied"), "quit",
        ], STUDIO_STYLE + ["--size", *size])
        check.ran_clean(run)
        what = f"{size[0]} x {size[1]}"
        start = run["start"]
        check(
            f"{what}: shapes come first, then containers, then what opens, then what can be set, then things",
            (
                toolbox_tiles(start) == shapes + containers + openables + settable + others
                and all(
                    menu_says(start, heading) or menu_says(run["start_end"], heading)
                    for heading in ("Shapes", "Containers", "Things that open", "Controls", "Things")
                )
            ),
            start["controls"],
        )
        steps = [number(start, "undo_steps")] + [number(run[name], "undo_steps") for name in added.values()]
        check(
            f"{what}: each tile is one undo step",
            [b - a for a, b in zip(steps, steps[1:])] == [1] * len(added),
            steps,
        )
        for before, name in zip([None, *added.values()], added.values()):
            now = run[name]
            check(
                f"{what}: the tile adds {name}, and picks it",
                (
                    set(things(now)) - set(things(run[before] if before else start)) == {name}
                    and now["picked"] == name
                    and now["shown"] == "Toolbox"
                ),
                (now["parts"], now["picked"]),
            )
            check.equal(f"{what}: ... and says so", now["toast"], f"Added {name}.")
        check(
            f"{what}: each gets a free place",
            not run["SO-101-2"]["inside_each_other"],
            run["SO-101-2"]["inside_each_other"],
        )
        check(
            f"{what}: the last one is undone from here",
            set(things(run["undone"])) == set(things(run["table-2"])),
            run["undone"]["parts"],
        )
        check(
            f"{what}: Home shows the others",
            {
                "box-1",
                "ball-1",
                "cylinder-1",
                "cup-1",
                "bin-1",
                "table-2",
                *(added[name] for name in openables + settable),
            } <= {row for state in ("home", "home_top", "home_middle") for row in explorer_rows(run[state])},
            [explorer_rows(run[state]) for state in ("home", "home_top", "home_middle")],
        )
        check(
            f"{what}: the search finds a part of the name, in capitals or not and with spaces around it",
            toolbox_tiles(run["ball"]) == ["Ball"] and menu_says(run["ball"], "Shapes"),
            run["ball"]["controls"],
        )
        check(
            f"{what}: ... and hides a heading with nothing under it",
            not menu_says(run["ball"], "Containers") and not menu_says(run["ball"], "Things"),
            menu_texts(run["ball"]),
        )
        check(
            f"{what}: what it finds can be added",
            run["another_ball"]["picked"] == "ball-2" and toolbox_tiles(run["another_ball"]) == ["Ball"],
            run["another_ball"]["picked"],
        )
        check(
            f"{what}: it finds in several groups",
            toolbox_tiles(run["l"]) == ["Ball", "Cylinder", "Box with lid", "Table", "STL file"],
            run["l"]["controls"],
        )
        check(
            f"{what}: ... and in the last alone",
            toolbox_tiles(run["robot"]) == ["SO-101"] and not menu_says(run["robot"], "Shapes"),
            run["robot"]["controls"],
        )
        for name in ("none", "none_later"):
            check(
                f"{what}, {name}: where there is nothing it says so",
                (
                    toolbox_tiles(run[name]) == []
                    and menu_says(run[name], "Nothing by that name.")
                    and not menu_says(run[name], "Shapes")
                ),
                menu_texts(run[name]),
            )
        for name in ("escaped", "emptied"):
            check(
                f"{what}, {name}: all of them are back",
                (
                    toolbox_tiles(run[name]) == shapes + containers + openables + settable + others
                    and menu_says(run[name], "Search the Toolbox")
                ),
                run[name]["controls"],
            )
        for name, state in run.states.items(): check_tidy(check, f"{what}, {name}", state)


GRAVITY_CHOICES = {"Space": 0, "Moon": 1.6, "Earth": 9.8, "Jupiter": 24.8}


def world(check, root, port):
    folder = make_folder(root, "world", {})
    others = ["2×", "½×", "¼×"]
    gravities, speeds = "click-on Gravity like on", "click-on Speed"
    for size in ((1280, 800), (900, 600)):
        look = lambda name: ["wait 0.1", f"shot {name}", "wait 0.2", f"state {name}"]
        run = simulate(folder, port, [
            "wait 0.3", "click-on World", speeds, "wait 0.1", "state page_top",
            speeds, gravities, *look("start"),
            *(
                step
                for place in GRAVITY_CHOICES
                for step in (f"click-on {place}", "wait 0.1", f"state {place}_closed", gravities, *look(place))
            ),
            "slide Gravity 0.5", *look("half"), "slide Gravity 0", "state least",
            "slide Gravity 1", "state most",
            gravities, "key cmd-z", "state undone_1",
            "key cmd-z", "state undone_2",
            "key cmd-z", "state undone_3",
            *(step for label in others for step in (speeds, f"click-on {label}")), "wait 0.2", "state others",
            "quit",
        ], STUDIO_STYLE + ["--size", *size])
        check.ran_clean(run)
        what = f"{size[0]} x {size[1]}"
        gravity = lambda name: number(run[name], "gravity")
        shows = lambda name, metres: sum(text.words == f"{metres:.1f} m/s²" for text in menu_texts(run[name])) == (
            2
            if metres in GRAVITY_CHOICES.values()
            else 1
        )
        check(
            f"{what}: a scene begins with the gravity of the Earth",
            gravity("start") == 9.8 and shows("start", 9.8) and run["start"]["scene_unsaved"] == "0",
            run["start"]["gravity"],
        )
        check.equal(
            f"{what}: ... and shows that",
            highlighted_labels(folder / "start.png", run["start"], GRAVITY_CHOICES),
            ["Earth"],
        )
        for place, metres in GRAVITY_CHOICES.items():
            check(
                f"{what}: {place} has its gravity",
                gravity(place) == metres and shows(place, metres),
                run[place]["gravity"],
            )
            check.equal(
                f"{what}: ... and is the one that is lit",
                highlighted_labels(folder / f"{place}.png", run[place], GRAVITY_CHOICES),
                [place],
            )
            check(
                f"{what}: ... and stands beside Play once the list is closed",
                menu_says(run[f"{place}_closed"], place) and "Gravity" not in controls(run[f"{place}_closed"]),
                menu_texts(run[f"{place}_closed"])[:6],
            )
        check.equal(f"{what}: another gravity makes it a scene to save", run["Moon"]["scene_unsaved"], "1")
        check(
            f"{what}: the slider goes from 0 to 25 in steps of 0.1",
            (
                (gravity("least"), gravity("most")) == (0, 25)
                and abs(gravity("half") - 12.5) < 0.6
                and all_close([gravity("half") * 10], [round(gravity("half") * 10)], 1e-6)
            ),
            [gravity(name) for name in ("least", "half", "most")],
        )
        check.equal(
            f"{what}: with a gravity that no place has, none is lit",
            highlighted_labels(folder / "half.png", run["half"], GRAVITY_CHOICES),
            [],
        )
        check.equal(
            f"{what}: each drag of the slider is one step to undo",
            [gravity(f"undone_{n}") for n in (1, 2, 3)],
            [0, gravity("half"), 24.8],
        )
        check(
            f"{what}: the speed of time can be picked, and there is no graph",
            (
                set(others) <= set(controls(run["page_top"]))
                and not {"Graph", "Height"} & set(controls(run["page_top"]))
                and not menu_says(run["start"], "Not ready yet")
            ),
            menu_texts(run["start"]),
        )
        same = [
            key
            for key in run["undone_3"]
            if key in ("page", "shown", "parts", "gravity", "undo_steps", "controls", "source", "status")
        ]
        check(
            f"{what}: the speed of time changes nothing in the scene",
            all(run["others"][key] == run["undone_3"][key] for key in same) and len(same) >= 7,
            {key: run["others"][key] for key in same if run["others"][key] != run["undone_3"][key]},
        )
        check.equal(
            f"{what}: time goes at its usual speed until another is picked",
            (run["start"]["time_speed"], run["others"]["time_speed"]),
            ("1", "0.25"),
        )
        check(
            f"{what}: ... and the one that is picked stands beside Play",
            menu_says(run["start"], "Speed 1×") and menu_says(run["others"], "Speed ¼×"),
            menu_texts(run["others"])[:6],
        )
        for name, state in run.states.items(): check_tidy(check, f"{what}, {name}", state)

    run = simulate(folder, port, [
        "wait 0.3", gravities, "click-on Moon", *save_as("on the moon"), "state saved",
        gravities, "click-on Jupiter", "click-on Toolbox", "key cmd-z", "state undone_on_toolbox",
        "click-on World", gravities, "click-on Jupiter", "click-on Home", "click-on Undo", "state undone_on_home",
        *NEW_WORLD, "state new",
        *open_world("on the moon"), "wait 0.1", "state opened",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "the scene is saved with its gravity",
        (
            run["saved"]["scene_unsaved"] == "0"
            and 'gravity="1.6' in (folder / "scenes" / "on the moon" / "scene.xml").read_text()
        ),
        run["saved"]["scene_unsaved"],
    )
    check(
        "Undo on the Toolbox takes back the gravity",
        number(run["undone_on_toolbox"], "gravity") == 1.6 and run["undone_on_toolbox"]["shown"] == "Toolbox",
        run["undone_on_toolbox"]["gravity"],
    )
    check(
        "... and the button on Home does",
        number(run["undone_on_home"], "gravity") == 1.6 and run["undone_on_home"]["scene_unsaved"] == "0",
        run["undone_on_home"]["gravity"],
    )
    check("a new scene has the gravity of the Earth", number(run["new"], "gravity") == 9.8, run["new"]["gravity"])
    check(
        "... and the saved one has its own again",
        (
            number(run["opened"], "gravity") == 1.6
            and menu_says(run["opened"], "Moon")
            and run["opened"]["scene_unsaved"] == "0"
        ),
        run["opened"]["gravity"],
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
            *end("joint"), "click-on World", "wait 0.1", "state choosing",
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
            "real_arm": "Move the real arm",
        }.items():
            check(
                f"{what}, {name}: the end of the page can be reached",
                menu_says(run[name + "_end"], last),
                menu_texts(run[name + "_end"])[-4:],
            )


def build_colors(check, root, port):
    folder = make_folder(root, "build-colors", {})
    names = ["Red", "Orange", "Yellow", "Green", "Blue", "Purple", "White", "Black"]
    on_the_top = (575, 528)
    steps = [
        "wait 0.5", *ADD_BOX, *type_in("Part X", "20"), *type_in("Part Y", "0"), *type_in("Part width", "9"),
        *type_in("Part depth", "9"),
    ]
    for name in names: steps += [f"click-on {name}", "wait 0.2", f"state {name}", f"shot {name}", "wait 0.1"]
    run = simulate(folder, port, [*steps, "quit"], STUDIO_STYLE)
    check.ran_clean(run)
    for name in names:
        width, _, rows = png_pixels(folder / f"{name}.png")
        x, y = (at * width // 1280 for at in on_the_top)
        seen, picked = rows[y][3 * x:3 * x + 3], [
            255 * v
            for v in colorsys.hsv_to_rgb(*added_parts(run[name])["box-1"].color)
        ]
        check(
            f"{name}: lit from above it is that colour, near enough",
            largest_difference(seen, picked) < 50,
            (tuple(seen), picked),
        )


def build_materials(check, root, port):
    folder = make_folder(root, "build-materials", {"wave": wave_samples(20)})
    whole = lambda name: ["wait 0.3", "wait-for traced done 60", f"state {name}", f"shot {name}", "wait 0.2"]
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, "click-on More", "wheel 1000 600 -400", *whole("plastic"), *set_material("Rubber"),
        *whole("rubber"), "slide Friction 0.6", "wait 1", "state smoother",
        "click-on Undo", "click-on Undo", *whole("undone"), *set_material("Metal"), *type_in("Part width", "8"),
        "state bigger",
        "slide Friction 0.6", "state by_hand",
        *set_material("Ice"), "click-on Save", WAIT_FOR_FILES, "state saved",
        *NEW_WORLD, "state new",
        *open_world("world-01"), "state opened",
        "quit",
    ])
    check.ran_clean(run)
    now = lambda name, part="box-1": materials(run[name])[part]
    plastic, rubber, bigger = now("plastic"), now("rubber"), now("bigger")
    check(
        "a new part is of plastic, and is not anchored",
        (
            plastic.material,
            plastic.friction,
            plastic.bounce,
            plastic.density,
            plastic.is_anchored,
        ) == ("Plastic", 0.4, 0.3, 620, False),
        plastic,
    )
    check.near("... and weighs what 4 x 4 x 4 cm of it do", plastic.mass, 0.03968, 1e-7)
    check(
        "the table is of oak, and is anchored, but the robot is not",
        (
            now("plastic", "table").material == "Oak"
            and now("plastic", "table").is_anchored
            and not now("plastic", "SO-101").is_anchored
        ),
        run["plastic"]["materials"],
    )
    check(
        "rubber has its own friction and bounce",
        (rubber.material, rubber.friction, rubber.bounce) == ("Rubber", 0.9, 0.75),
        rubber,
    )
    check.near("... and weighs more", rubber.mass, 0.0704, 1e-7)
    scene = {}
    for name in ("plastic", "rubber", "undone"):
        width, height, rows = png_pixels(folder / f"{name}.png")
        scene[name] = [row[:3 * (width * 840 // 1280)] for row in rows[between_chips_and_message(height)]]
    check(
        "it looks different, so the picture is traced anew",
        (
            int(run["rubber"]["traces_started"]) > int(run["plastic"]["traces_started"])
            and scene["rubber"] != scene["plastic"]
        ),
        run["rubber"]["traces_started"],
    )
    check(
        "with another friction it does not, so the picture stays",
        (
            now("smoother").friction == 0.6
            and run["smoother"]["traces_started"] == run["rubber"]["traces_started"]
            and run["smoother"]["traced"] == "done"
        ),
        run["smoother"]["traces_started"],
    )
    check.equal("undo brings the plastic back", run["undone"]["materials"], run["plastic"]["materials"])
    check("... and the picture it had", scene["undone"] == scene["plastic"], "another picture")
    check.near("a bigger part weighs more", bigger.mass, 1.0048, 1e-6)
    check(
        "the menu shows the material and the mass",
        (
            menu_says(run["plastic"], "Plastic")
            and menu_says(run["plastic"], "39.68 g")
            and menu_says(run["rubber"], "Rubber")
            and menu_says(run["rubber"], "0.90")
            and menu_says(run["rubber"], "70.4 g")
            and menu_says(run["bigger"], "1004.8 g")
        ),
        menu_texts(run["bigger"]),
    )
    by_hand = now("by_hand")
    check(
        "a number of one's own makes it Custom, and changes nothing else",
        (
            by_hand.material == "Custom"
            and menu_says(run["by_hand"], "Custom")
            and (by_hand.friction, by_hand.bounce, by_hand.density) == (0.6, 0.5, 7850)
        ),
        by_hand,
    )
    check(
        "a scene is opened with the materials it was saved with",
        (
            now("saved").material == "Ice"
            and run["opened"]["materials"] == run["saved"]["materials"]
            and "box-1" not in materials(run["new"])
        ),
        run["opened"]["materials"],
    )

    crossed = folder / "scenes" / "crossed"
    shutil.copytree(folder / "scenes" / "world-01", crossed)
    text = (crossed / "scene.xml").read_text()
    box = re.search(r'<part name="box-1".*?/>', text, re.S).group(0)
    (crossed / "scene.xml").write_text(text.replace(box, box + box.replace("box-1", "box-2")))
    run = simulate(folder, port, [
        *open_world("crossed"), "click-on box-2", "wait 0.2", *set_material("Wood"), "state overlapping",
        *play_on_real_arm(), "wait 2.5", "click-on table", *set_material("Metal"), "state at_work",
        "click-on Stop: back to rest", "wait-for motors_on 0 20", "quit"], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "a part inside another one can be of another material",
        run["overlapping"]["inside_each_other"] == "box-1+box-2" and now("overlapping", "box-2").material == "Wood",
        run["overlapping"]["materials"],
    )
    check(
        "... and so can the table while the arm is at work",
        run["at_work"]["motors_on"] == "1" and now("at_work", "table").material == "Metal",
        run["at_work"]["status"],
    )


def build_table(check, root, port):
    folder = make_folder(root, "build-table", {"wave": wave_samples(8)})
    table = lambda name: table_size_and_place(run[name])
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        *set_table(width=80, depth=60, height=20, x=12, y=-5), "state typed",
        *type_in("Part width", "60"), "wait 0.3", "shot square", "wait 0.2", "click-on Undo", "state before_square",
        "click-on Part depth", "type ^5", "state too_small",
        "key esc", "click-on Part X", "type ^95", "state away_from_arm",
        "key esc", "state as_before",
        *NEW_WORLD, "click-on Do not save", "state new",
        "key cmd-z", "state undone",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check("the table is today's to begin with", all_close(table("start"), [60, 140, 73, 20, 0]), table("start"))
    check("its size and place are typed in", all_close(table("typed"), [80, 60, 20, 12, -5]), table("typed"))
    width, height, rows = png_pixels(folder / "square.png")
    black = sum(1 for row in rows for x in range(0, 3 * (width * 840 // 1280), 3) if row[x:x + 3] == b"\0\0\0")
    check("a square table leaves no black holes in the picture", black == 0, f"{black} black pixels")
    check(
        "its top stays under the arm, which goes up with it",
        (
            all_close([table_top_cm(run["typed"])], [table_top_cm(run["start"])])
            and all_close(things(run["typed"])["SO-101"].place, [0, 0, 20])
        ),
        (table_top_cm(run["typed"]), things(run["typed"])["SO-101"].place),
    )
    check(
        "a table too small to be one is not taken",
        run["too_small"]["status"] == "Part depth can be 6 to 200." and all_close(table("too_small"), table("typed")),
        run["too_small"]["status"],
    )
    check(
        "moved out from under the arm, only the table moves",
        (
            all_close(table("away_from_arm"), [80, 60, 20, 95, -5])
            and things(run["away_from_arm"])["SO-101"] == things(run["typed"])["SO-101"]
        ),
        run["away_from_arm"]["parts"],
    )
    check("Esc leaves it as it was", all_close(table("as_before"), table("typed")), table("as_before"))
    check("New brings back today's table", all_close(table("new"), table("start")), table("new"))
    check("... and undo the other", all_close(table("undone"), table("typed")), table("undone"))

    lower_it = [*PICK_ARM, "wait 0.2", "slide Elbow 0.5", "wait 2.5", "slide Shoulder lift 0.9", "wait 3.5"]
    small = set_table(**SMALL_TABLE)
    run = simulate(folder, port, [
        *small, "state small",
        *lower_it, "state lowered",
        "click-on table", "state building_meanwhile",
        "click-on Part width", "type ^90", "state in_the_way",
        "key enter", "state still_small",
        *type_in("Part height", "25"), "state lower_table",
        *PICK_ARM, "slide Shoulder lift 0.3", "wait 3.5", "click-on table", *type_in("Part width", "90"),
        "state now_bigger",
        *PICK_ARM, "slide Shoulder lift 0.9", "wait 3.5", "state stopped_by_bigger",
        "click-on Back to rest", "wait 0.3", "click-on table", "click-on Part width", "type ^70", "state going_to_rest",
        "key esc", "wait 12", "state at_rest",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    below = lambda name: numbers(run[name], "ik_target")[2] * 100 - table_top_cm(run[name])
    check(
        "beside a small table the gripper goes down below its top",
        below("lowered") < -3,
        f"{below('lowered'):.1f} cm",
    )
    for name in ("lowered", "lower_table", "now_bigger", "stopped_by_bigger", "going_to_rest", "at_rest"):
        check(
            f"{name}: the arm is in no part of the table",
            number(run[name], "arm_depth") <= 2e-4,
            f"{number(run[name], 'arm_depth') * 1000:.2f} mm",
        )
    check(
        "the sliders and the table are on one page",
        (
            run["lowered"]["shown"],
            run["building_meanwhile"]["shown"],
            run["building_meanwhile"]["picked"],
        ) == ("Home", "Home", "table"),
        run["building_meanwhile"]["shown"],
    )
    check(
        "a table where the arm is now is not taken, and that is said",
        (
            run["in_the_way"]["status"] == "table does not fit there: SO-101 is in the way."
            and run["in_the_way"]["status_is_warning"] == "1"
            and all_close(table("still_small"), table("small"))
        ),
        (run["in_the_way"]["status"], table("still_small")),
    )
    check(
        "... but one that is clear of it is",
        all_close(table("lower_table"), [14, 14, 25, 0, 0]),
        table("lower_table"),
    )
    check(
        "with the arm out of the way the bigger one is",
        all_close(table("now_bigger")[:1], [90]),
        table("now_bigger"),
    )
    check(
        "... and stops the arm where the small one did not",
        below("stopped_by_bigger") > -0.5,
        f"{below('stopped_by_bigger'):.1f} cm",
    )


def build_while_moving(check, root, port):
    folder = make_folder(root, "build-moving", {})
    small = set_table(**SMALL_TABLE)
    moments = {"early": 0.7, "midway": 1.0, "late": 1.3}
    steps = [*small, *PICK_ARM, "wait 0.2", "slide Elbow 0.5", "wait 2.5"]
    for name, seconds in moments.items():
        steps += [
            "slide Shoulder lift 0.9", f"wait {seconds}", "click-on table", *type_in("Part width", "60"),
            f"state {name}",
            "wait 2.5", f"state {name}_settled",
            *type_in("Part width", "14"), *PICK_ARM, "slide Shoulder lift 0.3", "wait 2.5",
        ]
    run = simulate(folder, port, [*steps, "quit"], STUDIO_STYLE)
    check.ran_clean(run)
    for name in moments:
        settled = run[name + "_settled"]
        check(
            f"{name}: the arm is in no part of the table",
            number(settled, "arm_depth") <= 2e-4,
            (settled["arm_depth"], table_size_and_place(run[name]), run[name]["status"]),
        )


def build_with_motors(check, root, port):
    folder = make_folder(root, "build-motors", {"wave": wave_samples(20)})
    table = lambda name: table_size_and_place(run[name])
    run = simulate(folder, port, [
        *play_on_real_arm(), "wait 2.5", "state playing",
        "click-on table", "click-on Part width", "type ^70", "dragpart table 60 0", "wait 1.6", "click-on Delete",
        "click-on SO-101", "click-on Part X", "type ^5", "dragpart SO-101 60 0", "wait 1.6", "state refused",
        *ADD_BOX, "state added",
        *NEW_WORLD, "state other_scene",
        "click-on Stop: back to rest", "wait 10", "state stopped",
        *set_table(width=70), "state free_again",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "with the motors on the way to stop the arm is on Home too",
        run["playing"]["motors_on"] == "1" and "Stop: back to rest" in controls(run["playing"]),
        run["playing"]["controls"],
    )
    check.equal("... and the table and the arm stay as they are", run["refused"]["parts"], run["playing"]["parts"])
    check.equal(
        "... which is said",
        run["refused"]["status"],
        "The tables and the robot stay as they are while the arm is at work.",
    )
    check("... while parts can be added", "box-1" in added_parts(run["added"]), run["added"]["parts"])
    check(
        "... but no other scene is opened or begun",
        run["other_scene"]["parts"] == run["added"]["parts"] and "Do not save" not in controls(run["other_scene"]),
        run["other_scene"]["controls"],
    )
    check(
        "afterwards it can be changed again",
        run["stopped"]["motors_on"] == "0" and all_close(table("free_again")[:1], [70]),
        table("free_again"),
    )


def build_stop_keys(check, root, port):
    folder = make_folder(root, "build-stop", {"wave": wave_samples(8)})
    begun = ["click-on Switch the motors on and play", "wait 2"]
    first, again = [*play_on_real_arm(), "wait 2"], ["click-on View", "click-on Home", "click-on Play physics", *begun]
    run = simulate(folder, port, [
        *first, *ADD_BOX, "click-on Part width", "state typing",
        "key space", "state space",
        "wait-for motors_on 0 20", *again, *ADD_BOX, FOCUS_PART_NAME, "wait 0.1", "key esc", "state escape",
        "wait-for motors_on 0 20", "state after_escape",
        *(
            step
            for page, field in (("Home", [FOCUS_SEARCH]), ("Toolbox", ["click-on Toolbox", FOCUS_TOOLBOX_SEARCH]))
            for key in ("space", "esc")
            for step in (
                *again,
                *field,
                "wait 0.1",
                "type ^ta",
                f"state searching_{page}_{key}",
                f"key {key}",
                f"state {key}_in_{page}",
                "wait-for motors_on 0 20",
            )
        ),
        "quit",
    ], STUDIO_STYLE, timeout=180)
    check.ran_clean(run)
    for page, key in ((page, key) for page in ("Home", "Toolbox") for key in ("space", "esc")):
        before, after = run[f"searching_{page}_{key}"], run[f"{key}_in_{page}"]
        check(
            f"{key} stops the arm while something is typed in the search of {page}",
            (
                before["shown"] == page
                and (
                    before["editing"],
                    before["motors_on"],
                    before["asked_to_finish"],
                    after["asked_to_finish"],
                ) == ("1", "1", "0", "1")
            ),
            (before["editing"], after["asked_to_finish"]),
        )
    check(
        "a field has the focus while the arm moves",
        (run["typing"]["editing"], run["typing"]["motors_on"], run["typing"]["asked_to_finish"]) == ("1", "1", "0"),
        run["typing"]["editing"],
    )
    check.equal("Space sends the arm back to rest all the same", run["space"]["asked_to_finish"], "1")
    check.equal("... and so does Esc", run["escape"]["asked_to_finish"], "1")
    check(
        "... without closing the program",
        "after_escape" in run.states and "box-2" in added_parts(run["after_escape"]),
        list(run.states),
    )

    fails = folder / "streamer" / "play_on_arm.py"
    fails.write_text(
        f"#!{sys.executable}\n"
        "import sys, time\n"
        "time.sleep(4)\n"
        "print('Joint elbow_flex did not answer.', file=sys.stderr)\n"
        "sys.exit(1)\n"
    )
    run = simulate(folder, port, [
        *first, *ADD_BOX, "state running",
        "wait-for motors_on 0 20", "wait 0.2", "state failed",
        *add_from_toolbox("Ball"), "state went_on",
        "quit",
    ], STUDIO_STYLE)
    check(
        "that the arm did not get back to rest is said on Home",
        (
            run["running"]["motors_on"] == "1"
            and "NOT get back to rest" in run["failed"]["status"]
            and run["failed"]["status_is_warning"] == "1"
        ),
        run["failed"]["status"],
    )
    check(
        "... for as long as the page has nothing newer to say",
        "NOT get back to rest" in run["went_on"]["status"],
        run["went_on"]["status"],
    )


def build_and_recordings(check, root, port):
    folder = make_folder(root, "build-recordings", {"low": wave_samples(8)})
    small = set_table(**SMALL_TABLE)
    lower_it = [
        *PICK_ARM, "wait-for have_ranges 1 10", "slide Elbow 0.5", "wait 2.5", "slide Shoulder lift 0.9", "wait 7",
    ]
    run = simulate(folder, port, [*small, *lower_it, "state lowered", "quit"], STUDIO_STYLE)
    check.ran_clean(run)
    low, goal = numbers(run["lowered"], "chosen_pose"), numbers(run["lowered"], "slider_goal")
    check("the arm got down to where the sliders sent it", largest_difference(low, goal) < 0.02, (low, goal))
    write_recording(folder / "streamer" / "recordings" / "low.txt", [(n / 100, low) for n in range(1500)])
    run = simulate(folder, port, [
        *small, *OPEN_REAL_ARM_SECTION, "tick Move the real arm", *play_recording("low"), "click-on Play physics",
        "wait 0.1", "state asked_small",
        "click-on Cancel", "click-on table", *type_in("Part width", "60"), *type_in("Part depth", "60"), *PICK_ARM,
        "click-on Play physics", "wait 0.1", "state asked_wide",
        "click-on Cancel", "untick Move the real arm", "untick Physics", "click-on Play physics", "wait 2.5",
        "state plays_wide",
        "click-on World", "wait 0.1", "state on_world",
        "click-on Reset", "click-on Home", *small, "click-on Play physics", "wait 2.5", "state plays_small",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "beside a small table a low recording asks as ever",
        run["asked_small"]["status"].startswith("This switches the real arm's motors on"),
        run["asked_small"]["status"],
    )
    check(
        "with a wide table the question says that the arm goes into it",
        re.match(
            r"In this recording the arm goes \d+\.\d cm into the table of this world\. This switches",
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


def build_fields(check, root, port):
    folder = make_folder(root, "build-fields", {})
    write_stl(folder / "sheet.stl", [
        tuple((x * 200, y * 100, z * 0.01) for x, y, z in triangle)
        for triangle in wedge_triangles(1, 1, 1)
    ])
    write_stl(folder / "slow.stl", wedge_triangles(), times=40000)
    look = simulate(folder, port, [
        "wait 0.3", "click-on table", "click-on Appearance", "wait 0.1", "state look",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(look)
    written = menu_texts(look["look"])
    line = next(text for text in written if text.words == "Size")
    width = next(
        text
        for text in written
        if text.words == "60" and text.left > line.right and abs(text.top - line.top) < 6
    )
    width_field = (round((width.left + width.right) / 2), round((width.top + width.bottom) / 2))
    run = simulate(folder, port, [
        "wait 0.3", "click-on table", "click-on Appearance", "wait 0.1",
        f"drag {width_field[0]} {width_field[1]} {width_field[0] + 40} {width_field[1]}", "wait 1.6",
        "state dragged_number",
        f"click {width_field[0]} {width_field[1]}", "wait 0.2", "state clicked_number",
        "type ^70", "key enter", "state typed_number",
        *ADD_BOX, FOCUS_PART_NAME, "wait 0.1", "type ^left wall", *add_from_toolbox("Ball"), "wait 0.1",
        "state other_picked",
        FOCUS_PART_NAME, "wait 0.1", "type ^moon", "click-on Undo", "wait 0.1", "state undone",
        FOCUS_PART_NAME, "wait 0.1", "type ^moon", "key esc", "wait 0.1", "state escaped",
        "click-on Part X", "click-on left wall", "wait 0.1", "state row_picked",
        "click-on Part X", "dragpart ball-1 0 0", "wait 1.6", "state picked_in_view",
        "type ^3", "key esc", "wait 0.1", "state typed_nowhere",
        "dragpart ball-1 0 0", "wait 1.6", "key delete", "state deleted",
        "click-on Undo", "wait 0.1", "dragpart ball-1 60 0", "wait 0.3", f"drop {folder / 'slow.stl'}", "wait 1.6",
        WAIT_FOR_FILES, "wait 0.1", "state dragged_while_reading",
        f"drop {folder / 'sheet.stl'}", "wait 0.1", WAIT_FOR_FILES, "state sheet",
        *type_in("Part height", "0.5"), "state sheet_height",
        "click-on Keep proportions", *type_in("Part height", "0.5"), "state sheet_thicker",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    table = lambda name: table_size_and_place(run[name])
    check(
        "dragging a number sideways changes it by a millimetre a point",
        all_close(table("dragged_number"), [64, 140, 73, 20, 0], 0.11) and table("dragged_number")[0] > 63,
        table("dragged_number"),
    )
    check.equal("... in one step to undo", run["dragged_number"]["undo_steps"], "1")
    check(
        "a click on it begins typing",
        (
            run["clicked_number"]["editing"] == "1"
            and all_close(table("clicked_number"), table("dragged_number"))
            and all_close(table("typed_number")[:1], [70])
        ),
        table("typed_number"),
    )
    check(
        "the name typed for one part stays with it when another is picked",
        list(added_parts(run["other_picked"])) == ["left wall", "ball-1"],
        run["other_picked"]["parts"],
    )
    check(
        "Undo takes a typed name back at once",
        list(added_parts(run["undone"])) == ["left wall", "ball-1"],
        run["undone"]["parts"],
    )
    check("... and so does Esc", list(added_parts(run["escaped"])) == ["left wall", "ball-1"], run["escaped"]["parts"])
    check.equal(
        "picking another part ends what is typed",
        (run["row_picked"]["picked"], run["row_picked"]["editing"]),
        ("left wall", "0"),
    )
    check.equal(
        "... in the view too",
        (run["picked_in_view"]["picked"], run["picked_in_view"]["editing"]),
        ("ball-1", "0"),
    )
    check.equal("... and changes neither", run["typed_nowhere"]["parts"], run["escaped"]["parts"])
    check(
        "then Delete takes the part away",
        list(added_parts(run["deleted"])) == ["left wall"],
        run["deleted"]["parts"],
    )
    late = added_parts(run["dragged_while_reading"])
    check(
        "a file that is ready while a part is dragged stays where it is put",
        "slow" in late and all_close(late["slow"].place[:2], [round(v) for v in late["slow"].place[:2]]),
        run["dragged_while_reading"]["parts"],
    )
    check(
        "... and the part that is dragged goes with the mouse",
        late["ball-1"].place != added_parts(run["escaped"])["ball-1"].place,
        late["ball-1"].place,
    )
    sheet = lambda name: added_parts(run[name])["sheet"].size
    check(
        "a sheet too thin to keep its proportions at another height stays as it is",
        all_close(sheet("sheet_height"), sheet("sheet")) and sheet("sheet")[2] > 0,
        sheet("sheet_height"),
    )
    check(
        "... and without them can be made thicker",
        all_close(sheet("sheet_thicker"), [20, 10, 0.5], 1e-4),
        sheet("sheet_thicker"),
    )

    esc = lambda name: ["key esc", "wait 0.1", f"state {name}", "wait 1.2"]
    run = simulate(folder, port, [
        "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), "click-on Move", *ADD_BOX, *type_in("Part X", "28"),
        "state before",
        FOCUS_PART_NAME, "wait 0.1", "type ^kept", "dragpart kept 0 0", "wait 0.4", *esc("name_kept"),
        "click-on Part up", "type ^3.5", "dragpart kept 60 0", "wait 0.5", "state dragged",
        *esc("up_kept"), "click-on Part up", "type ^4", "liftpart 0", "wait 0.4", *esc("up_kept_again"),
        "click-on Turn about Y", "type ^4", "type ^0", "key tab", "type ^45", "key enter", "state turned",
        "click-on Undo", "wait 0.1", "state turned_back",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    steps = lambda name: number(run[name], "undo_steps") - number(run["before"], "undo_steps")
    kept = lambda name: added_parts(run[name])["kept"]
    check(
        "Esc while the part is pressed keeps the name that was typed",
        (
            list(added_parts(run["name_kept"])) == ["kept"]
            and steps("name_kept") == 1
            and run["name_kept"]["picked"] == "kept"
        ),
        (run["name_kept"]["parts"], steps("name_kept")),
    )
    check(
        "Esc in a drag gives up the drag, and keeps the number that was typed",
        kept("dragged").place[0] > 29 and all_close(kept("up_kept").place, [28, -12, 3.5]) and steps("up_kept") == 2,
        (kept("dragged").place, kept("up_kept").place, steps("up_kept")),
    )
    check(
        "... and so it is with the arrow that lifts it",
        (
            all_close(kept("up_kept_again").place, [28, -12, 4])
            and steps("up_kept_again") == 3
            and run["up_kept_again"]["picked"] == "kept"
        ),
        (kept("up_kept_again").place, steps("up_kept_again")),
    )
    check(
        "a number typed and typed back is no step to undo",
        kept("turned").turns == [0, 0, 45] and steps("turned") == 4,
        (kept("turned").turns, steps("turned")),
    )
    check(
        "... so one Undo takes back what was typed after it",
        kept("turned_back").turns == [0, 0, 0] and steps("turned_back") == 3,
        (kept("turned_back").turns, steps("turned_back")),
    )


def wedge_triangles(long=60, wide=30, high=20):
    a, b, c, d, e, f = (0, 0, 0), (long, 0, 0), (long, wide, 0), (0, wide, 0), (0, 0, high), (0, wide, high)
    return [(a, c, b), (a, d, c), (a, b, e), (d, f, c), (a, e, f), (a, f, d), (b, c, f), (b, f, e)]


def longest_frame_ms(log: pathlib.Path) -> float:
    rows = [line.split(",") for line in log.read_text().splitlines()[1:]]
    return max(float(row[1]) for row in rows if float(row[0]) > 1)


def build_files(check, root, port):
    folder = make_folder(root, "build-files", {})
    stls = folder / "stls"
    stls.mkdir()
    write_stl(stls / "wedge.stl", wedge_triangles())
    write_stl(stls / "huge.stl", [], count=40_000_000)
    os.truncate(stls / "huge.stl", STL_HEADER_BYTES + STL_BYTES_PER_TRIANGLE * 40_000_000)
    write_stl(stls / "cut-short.stl", wedge_triangles(), count=9)
    (stls / "empty.stl").touch()
    (stls / "letter.stl").write_text("Dear reader, this is not a mesh. " * 9)
    write_stl(stls / "damaged.stl", [((float("nan"), 0, 0), (1, 0, 0), (0, 1, 0))])
    bad = {
        "huge": (
            "huge.stl is too big: it has 40,000,000 triangles, and a part can have 1,000,000 at most. Make it "
            "simpler in a 3D program first."
        ),
        "cut-short": "cut-short.stl is cut short: it should have 9 triangles, but only 8 are there.",
        "empty": "empty.stl is empty.",
        "letter": "letter.stl is not an STL file, or it is damaged.",
        "damaged": "damaged.stl is damaged: some of its corners are not numbers.",
        "gone": "gone.stl is not there any more.",
    }
    log = folder / "frames.csv"
    dropped = [
        step
        for name in bad
        for step in (f"drop {stls / (name + '.stl')}", "wait 0.1", WAIT_FOR_FILES, f"state {name}")
    ]
    run = simulate(folder, port, [
        "wait 1", f"drop {stls / 'wedge.stl'}", "wait 0.1", WAIT_FOR_FILES, "state wedge",
        *dropped, f"drop {stls / 'wedge.stl'}", "wait 0.1", WAIT_FOR_FILES, "state again",
        "click-on View", f"drop {stls / 'wedge.stl'}", "wait 0.1", WAIT_FOR_FILES, "state elsewhere",
        "quit",
    ], STUDIO_STYLE + ["--frame-log", log])
    check.ran_clean(run)
    part = added_parts(run["wedge"]).get("wedge")
    check(
        "a dropped STL file becomes a part, in millimetres",
        (
            part
            and part.shape == "stl"
            and all_close(part.size, [6, 3, 2], 1e-4)
            and run["wedge"]["status"] == "Added wedge."
        ),
        (run["wedge"]["status"], part),
    )
    check(
        "... on the table and picked",
        (
            part
            and all_close([part.middle[2]], [table_top_cm(run["wedge"]) + 1], 1e-4)
            and run["wedge"]["picked"] == "wedge"
        ),
        part,
    )
    for name, words in bad.items():
        check(
            f"{name}: what is wrong is said",
            (run[name]["status"], run[name]["status_is_warning"]) == (words, "1"),
            run[name]["status"],
        )
        check.equal(f"{name}: ... and the scene is as it was", run[name]["parts"], run["wedge"]["parts"])
    check(
        "afterwards a good file is taken as before",
        list(added_parts(run["again"])) == ["wedge", "wedge-2"],
        run["again"]["parts"],
    )
    check(
        "a file dropped on another page is added too, and Home opens",
        len(added_parts(run["elsewhere"])) == 3 and run["elsewhere"]["shown"] == "Home",
        (run["elsewhere"]["shown"], run["elsewhere"]["parts"]),
    )
    check(
        "the window never waits for a file",
        longest_frame_ms(log) < 400,
        f"{longest_frame_ms(log):.0f} ms in one frame",
    )


def ring_triangles(outer=30, inner=15, high=60, sides=48):
    rim = lambda i, radius, z: (
        radius * math.cos(2 * math.pi * i / sides),
        radius * math.sin(2 * math.pi * i / sides),
        z,
    )
    triangles = []
    for i in range(sides):
        for a, b, d, e in (
            ((outer, 0), (outer, high), (0, 1), (1, 1)),
            ((inner, high), (inner, 0), (0, 1), (1, 1)),
            ((inner, high), (outer, high), (0, 1), (1, 1)),
            ((outer, 0), (inner, 0), (0, 1), (1, 1)),
        ):
            corners = rim(i, *a), rim(i + 1, *a), rim(i + 1, *b), rim(i, *b)
            triangles += [(corners[0], corners[1], corners[2]), (corners[0], corners[2], corners[3])]
    return triangles


def check_nothing_overlaps(check, run, but=()):
    seen = {
        name: state["inside_each_other"]
        for name, state in run.states.items()
        if name not in but and state["inside_each_other"]
    }
    check("nothing is ever inside anything else", not seen, seen)


def build_touching(check, root, port):
    folder = make_folder(root, "build-touching", {})
    write_stl(folder / "ring.stl", ring_triangles())
    drag = lambda part, across, down: [f"dragpart {part} {across} {down}", "wait 1.6"]
    run = simulate(folder, port, [
        "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), *ADD_BOX, *type_in("Part X", "22"), *ADD_BOX,
        *type_in("Part X", "30"), *type_in("Part Y", "-8"), *type_in("Part width", "2"), *type_in("Part depth", "16"),
        *type_in("Part height", "8"), "state wall",
        *drag("box-1", 200, 0), "state against",
        *drag("box-1", 60, 0), "state still_against",
        "click-on Undo", "click-on Undo", "state back",
        "click-on box-2", *type_in("Part height", "4"), "click-on box-1", "liftpart 90", "wait 1.6", "state lifted",
        *type_in("Part X", "30"), *type_in("Part Y", "-8"), "click-on Put down", "state on_wall",
        "liftpart -150", "wait 1.6", "state pushed_down",
        "click-on box-2", *type_in("Part height", "7"), "state higher_wall",
        *type_in("Part height", "3"), "state lower_wall",
        "click-on Undo", "click-on Undo", "state wall_undone",
        "click-on box-1", *type_in("Part X", "20"), *type_in("Part up", "3"), "state beside",
        "click-on Part X", "type ^29", "state into_wall",
        "key enter", "state still_beside",
        *type_in("Part X", "26.9"), "state near",
        "click-on Turn about Z", "type ^45", "state no_turn",
        "key esc", "click-on Part width", "type ^5", "state no_size",
        "key esc", "click-on Copy", "state copied",
        "key delete", "click-on box-2", "key delete", "click-on box-1", "key delete", "state cleared",
        f"drop {folder / 'ring.stl'}", "wait 0.1", WAIT_FOR_FILES, *type_in("Part X", "22"), *type_in("Part Y", "-8"),
        *add_from_toolbox("Cylinder"), *type_in("Part width", "2.5"), *type_in("Part depth", "2.5"),
        *type_in("Part up", "20"), *type_in("Part X", "22"), *type_in("Part Y", "-8"), "click-on Put down",
        "state in_ring",
        *drag("cylinder-1", 150, 0), "state held_by_ring",
        *type_in("Part up", "20"), *type_in("Part width", "4"), *type_in("Part depth", "4"), "click-on Put down",
        "state on_ring",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check_nothing_overlaps(check, run)
    box = lambda name, part="box-1": added_parts(run[name])[part]
    check(
        "a box that is dragged against a high wall stops at it",
        all_close([box("against").place[0]], [30 - 1 - 2], 0.01),
        box("against").place,
    )
    check(
        "... and slides along it",
        box("against").place[1] > box("wall").place[1] + 2,
        (box("wall").place, box("against").place),
    )
    check(
        "... for as long as it is dragged",
        (
            all_close([box("still_against").place[0]], [27], 0.01)
            and box("still_against").place[1] > box("against").place[1] + 1
        ),
        box("still_against").place,
    )
    check.equal("... and each drag is one step to undo", run["back"]["parts"], run["wall"]["parts"])
    check(
        "the arrow up lifts a part",
        (
            box("lifted").place[2] > 8
            and all_close(box("lifted").place[:2], box("back").place[:2])
            and run["lifted"]["picked_hangs"] == "1"
        ),
        box("lifted").place,
    )
    check(
        "it can be put on top of another",
        all_close(box("on_wall").place, [30, -8, 7], 0.01) and run["on_wall"]["picked_hangs"] == "0",
        box("on_wall").place,
    )
    check(
        "... and cannot be pushed down into it",
        all_close(box("pushed_down").place, box("on_wall").place, 0.01),
        box("pushed_down").place,
    )
    check(
        "what stands on a part goes up with it",
        all_close([box("higher_wall").place[2]], [10], 0.01),
        box("higher_wall").place,
    )
    check("... and down", all_close([box("lower_wall").place[2]], [6], 0.01), box("lower_wall").place)
    check.equal("... and undo brings both back", run["wall_undone"]["parts"], run["pushed_down"]["parts"])
    in_the_way = "box-1 does not fit there: box-2 is in the way."
    for name, what in (("into_wall", "a place"), ("no_turn", "a turn"), ("no_size", "a size")):
        check(
            f"{what} that does not fit is refused, and why is said",
            (run[name]["status"], run[name]["status_is_warning"]) == (in_the_way, "1"),
            run[name]["status"],
        )
    check(
        "... and the part stays as it was",
        (
            run["still_beside"]["parts"] == run["beside"]["parts"]
            and run["no_turn"]["parts"] == run["no_size"]["parts"] == run["near"]["parts"]
        ),
        (run["still_beside"]["parts"], run["no_size"]["parts"]),
    )
    check("a copy finds a free place", len(added_parts(run["copied"])) == 3, run["copied"]["parts"])
    check(
        "a thin part goes through the hole of a ring onto the table",
        all_close(box("in_ring", "cylinder-1").place, [22, -8, 3], 0.01),
        box("in_ring", "cylinder-1").place,
    )
    moved = math.dist(box("held_by_ring", "cylinder-1").place[:2], [22, -8])
    check("... where it can only move as far as the hole is wide", 0.1 < moved < 0.3, moved)
    check(
        "... and one that is too thick stays on top of it",
        all_close([box("on_ring", "cylinder-1").place[2]], [9], 0.06),
        box("on_ring", "cylinder-1").place,
    )


def build_tables(check, root, port):
    folder = make_folder(root, "build-tables", {})
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        "dragpart table 60 -20", "wait 1.6", "state dragged",
        "click-on Undo", "state dragged_back",
        "click-on table", *type_in("Turn about Z", "30"), "state turned",
        "click-on Blue", "state blue",
        "click-on Plain", "state plain",
        "click-on Undo", "click-on Undo", "click-on Undo", "state plain_again",
        *add_from_toolbox("Table"), "state added",
        *type_in("Part up", "20"), "state raised",
        "click-on Copy", "state copied",
        "key delete", "state one_less",
        "click-on table", "key delete", "state without",
        *ADD_BOX, "state box",
        "click-on Undo", "click-on Undo", "state with_it",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check_nothing_overlaps(check, run)
    start = things(run["start"])
    now = lambda name, thing="table": things(run[name])[thing]
    check(
        "the table is dragged with the mouse",
        now("dragged").place != start["table"].place and run["dragged"]["picked"] == "table",
        now("dragged").place,
    )
    check.equal("... and nothing else moves", now("dragged", "SO-101"), start["SO-101"])
    check.equal("... in one step to undo", run["dragged_back"]["parts"], run["start"]["parts"])
    check(
        "it can be turned",
        all_close(now("turned").turns, [0, 0, 30]) and now("turned", "SO-101") == start["SO-101"],
        now("turned").turns,
    )
    check(
        "... painted, and made plain again",
        start["table"].is_plain and not now("blue").is_plain and now("plain").is_plain,
        [now(name).is_plain for name in ("start", "blue", "plain")],
    )
    check.equal("... and undo takes each of it back", run["plain_again"]["parts"], run["start"]["parts"])
    check(
        "the Toolbox adds another on the floor beside it",
        (
            list(added_parts(run["added"])) == ["table-2"]
            and now("added", "table-2").place[2] == 0
            and now("added", "table-2").is_plain
        ),
        run["added"]["parts"],
    )
    check("... that can hang on a wall", now("raised", "table-2").place[2] == 20, now("raised", "table-2").place)
    check(
        "it can be copied and deleted",
        (
            list(added_parts(run["copied"])) == ["table-2", "table-3"]
            and list(added_parts(run["one_less"])) == ["table-2"]
        ),
        run["copied"]["parts"],
    )
    check(
        "... also the one that the arm stands on",
        "table" not in things(run["without"]) and now("without", "SO-101") == start["SO-101"],
        run["without"]["parts"],
    )
    check(
        "then a new part goes on the table that is left",
        now("box", "box-1").place[2] == 93,
        now("box", "box-1").place,
    )
    check.equal("... and undo brings the table back", run["with_it"]["parts"], run["one_less"]["parts"])


def build_tables_stop_arm(check, root, port):
    folder = make_folder(root, "build-tables-stop-arm", {})
    lower_it = [*PICK_ARM, "wait 0.2", "slide Elbow 0.5", "wait 2.5", "slide Shoulder lift 0.9", "wait 6"]
    for how, change in {
        "beside the first": [],
        "turned": type_in("Turn about Z", "15"),
        "in the air": [*type_in("Part height", "3"), *type_in("Part up", "24")],
    }.items():
        run = simulate(folder, port, [
            *set_table(**SMALL_TABLE), *add_from_toolbox("Table"), *type_in("Part width", "30"),
            *type_in("Part depth", "60"), *type_in("Part height", "27"), *type_in("Part X", "24"),
            *type_in("Part Y", "0"), *change, "state set",
            *lower_it, "state lowered",
            "shot lowered", "wait 0.2", "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        state = run["lowered"]
        over = numbers(state, "ik_target")[2] * 100 - table_top_cm(state, "table-2")
        check(
            f"a second table {how}: it is where it was put",
            all_close(table_size_and_place(state, "table-2")[3:], [24, 0]),
            table_size_and_place(state, "table-2"),
        )
        check(
            "... and the arm stops at its top",
            -0.5 < over < 6 and number(state, "arm_depth") <= 2e-4,
            f"{over:.1f} cm over it, {number(state, 'arm_depth') * 1000:.2f} mm in it",
        )


def build_robots(check, root, port):
    folder = make_folder(root, "build-robots", {})
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        *add_from_toolbox("SO-101"), "state added",
        *type_in("Part X", "-60"), *type_in("Part Y", "20"), *type_in("Turn about Z", "40"), "state placed",
        "click-on Copy", "state copied",
        "key delete", "state deleted",
        "key cmd-z", "state undone",
        "key delete", "dragpart SO-101-2 -20 30", "wait 1.6", "state dragged",
        "click-on SO-101", "key delete", "state arm_deleted",
        "key cmd-z", "state arm_undone",
        "dragpart SO-101 40 40", "wait 1.6", "state arm_dragged",
        "click-on Undo", *type_in("Turn about Z", "90"), *type_in("Part X", "12"), "state arm_placed",
        "click-on Copy", "state arm_copied",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check_nothing_overlaps(check, run)
    now = lambda name, thing="SO-101-2": things(run[name])[thing]
    of = lambda name: [thing for thing, part in things(run[name]).items() if part.shape == "so101"]
    check(
        "the Toolbox adds a whole robot",
        of("added") == ["SO-101", "SO-101-2"] and run["added"]["picked"] == "SO-101-2",
        run["added"]["parts"],
    )
    check(
        "... that does not follow the arm",
        now("added", "SO-101").follows_arm and not now("added").follows_arm,
        run["added"]["parts"],
    )
    check(
        "... and has a color, but no size and no material to change",
        (
            not {"Part width", "Material"} & set(controls(run["added"]))
            and {"Red", "Plain", "Part X", "Turn about Z", "Copy", "Delete"} <= set(controls(run["added"]))
        ),
        run["added"]["controls"],
    )
    check(
        "it can be moved and turned",
        all_close(now("placed").place[:2], [-60, 20]) and all_close(now("placed").turns, [0, 0, 40]),
        now("placed"),
    )
    check(
        "... copied, deleted and brought back",
        (
            of("copied") == of("undone") == ["SO-101", "SO-101-2", "SO-101-3"]
            and of("deleted") == ["SO-101", "SO-101-2"]
            and run["undone"]["parts"] == run["copied"]["parts"]
        ),
        run["undone"]["parts"],
    )
    check("... and dragged", now("dragged").place[:2] != now("deleted").place[:2], now("dragged").place)
    check(
        "the robot that follows the arm can be deleted too, and what then does is said",
        (
            of("arm_deleted") == ["SO-101-2"]
            and run["arm_deleted"]["status"].startswith("Deleted SO-101. The next one that you add follows the arm.")
        ),
        run["arm_deleted"]["status"],
    )
    check.equal("... and it is brought back", run["arm_undone"]["parts"], run["dragged"]["parts"])
    check(
        "... but dragged",
        now("arm_dragged", "SO-101").place[:2] != [0, 0] and now("arm_dragged", "table") == now("start", "table"),
        now("arm_dragged", "SO-101").place,
    )
    check(
        "... and turned",
        (
            all_close(now("arm_placed", "SO-101").place[:2], [12, 0])
            and all_close(now("arm_placed", "SO-101").turns, [0, 0, 90])
        ),
        now("arm_placed", "SO-101"),
    )
    check(
        "a copy of it stands still too",
        (
            [part.follows_arm for part in things(run["arm_copied"]).values() if part.shape == "so101"].count(True) == 1
            and len(of("arm_copied")) == 3
        ),
        run["arm_copied"]["parts"],
    )

    sliders = ["slide Shoulder pan 0.4", "wait 2", "slide Elbow 0.4", "wait 2.5"]
    plain = simulate(folder, port, [*PICK_ARM, *sliders, "state posed", "quit"], STUDIO_STYLE)
    run = simulate(folder, port, [
        *set_table(width=120, depth=80), "click-on SO-101", *type_in("Turn about Z", "90"), *type_in("Part X", "15"),
        *add_from_toolbox("SO-101"), *type_in("Part X", "-35"), *type_in("Part Y", "0"), "click-on SO-101", "key 3",
        WAIT_FOR_CAMERA, "key 2", WAIT_FOR_CAMERA, "wait 0.5", "shot before", "wait 0.2", *sliders, "state posed",
        "shot after", "wait 0.2", "dragball 0 -60", "wait 3", "state ball_dragged",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(plain)
    check.ran_clean(run)
    x, y, z = numbers(plain["posed"], "ik_target")
    check(
        "the gripper of a robot that was moved and turned is there too",
        all_close(numbers(run["posed"], "ik_target"), [0.15 - y, x, z], 0.002),
        (numbers(run["posed"], "ik_target"), [0.15 - y, x, z]),
    )
    check(
        "... and follows the ball that is dragged",
        numbers(run["ball_dragged"], "ik_target")[2] > z + 0.01 and number(run["ball_dragged"], "ik_miss") < 0.002,
        (numbers(run["ball_dragged"], "ik_target"), run["ball_dragged"]["ik_miss"]),
    )
    check(
        "the sliders move the arm, and no part of the scene",
        (
            run["posed"]["parts"].split("|")[2] == run["ball_dragged"]["parts"].split("|")[2]
            and number(run["posed"], "arm_depth") <= 2e-4
        ),
        run["posed"]["parts"],
    )


def build_without_arm(check, root, port):
    folder = make_folder(root, "build-without-arm", {})
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        *DELETE_ARM, "state deleted",
        "click-on Undo", "state undone",
        "key delete", "state by_key",
        "click-on table", "click-on Delete", "wait 0.2", "state empty",
        "key cmd-z", "key cmd-z", "wait 0.2", "state back",
        *DELETE_ARM, *add_from_toolbox("SO-101"), "state again",
        *set_table(**LOW_LEGLESS_TABLE), *add_from_toolbox("SO-101"), "state second",
        *DELETE_ARM, "state one_still",
        "click-on SO-101-2", "click-on Copy", "state copied",
        *add_from_toolbox("SO-101"), "state follows_again",
        *PICK_ARM, "slide Shoulder pan 0.4", "wait 2", "state moved",
        *DELETE_ARM, "state taken",
        *add_from_toolbox("SO-101"), "wait 0.2", "state elsewhere",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check_nothing_overlaps(check, run)
    start = run["start"]
    check(
        "Delete takes it away, and the table stays",
        list(things(run["deleted"])) == ["table"] and things(run["deleted"])["table"] == things(start)["table"],
        run["deleted"]["parts"],
    )
    check(
        "Undo brings it back as it was",
        run["undone"]["parts"] == start["parts"] and run["undone"]["picked"] == "SO-101",
        run["undone"]["parts"],
    )
    check("the Delete key does the same", list(things(run["by_key"])) == ["table"], run["by_key"]["parts"])
    check(
        "an empty floor is a scene",
        run["empty"]["parts"] == "" and run["empty"]["status_is_warning"] == "0",
        (run["empty"]["parts"], run["empty"]["status"]),
    )
    check.equal("... from which all comes back", run["back"]["parts"], start["parts"])
    again = things(run["again"])["SO-101"]
    check(
        "the next one from the Toolbox follows the arm, has its name and stands where it stood at the start",
        arms_that_follow(run["again"]) == ["SO-101"] and vars(again) == vars(things(start)["SO-101"]),
        again,
    )
    check(
        "... and one more stands still",
        arms_that_follow(run["second"]) == ["SO-101"] and "SO-101-2" in things(run["second"]),
        run["second"]["parts"],
    )
    check(
        "without the arm that one goes on standing still",
        "SO-101-2" in things(run["one_still"]) and arms_that_follow(run["one_still"]) == [],
        run["one_still"]["parts"],
    )
    check(
        "... and so does a copy of it",
        len(things(run["copied"])) == 3 and arms_that_follow(run["copied"]) == [],
        run["copied"]["parts"],
    )
    check(
        "... and the next one from the Toolbox follows",
        arms_that_follow(run["follows_again"]) == ["SO-101"],
        run["follows_again"]["parts"],
    )
    check(
        "the sliders move it",
        (
            abs(numbers(run["moved"], "chosen_pose")[PAN]) > 0.1
            and (run["moved"]["ik_shown"], run["moved"]["chosen_arm"]) == ("1", "SO-101")
        ),
        (run["moved"]["chosen_pose"], run["moved"]["ik_shown"]),
    )
    check(
        "... and not the others",
        {name: part for name, part in things(run["moved"]).items()} == things(run["follows_again"]),
        run["moved"]["parts"],
    )
    check(
        "the copy has taken its place",
        any(part.place[:2] == [0, 0] for part in things(run["taken"]).values()),
        run["taken"]["parts"],
    )
    check(
        "... so the next one stands somewhere else",
        (
            arms_that_follow(run["elsewhere"]) == ["SO-101"]
            and math.hypot(*things(run["elsewhere"])["SO-101"].place[:2]) > 5
        ),
        things(run["elsewhere"])["SO-101"],
    )

    run = simulate(folder, port, [
        "wait 0.3", *DELETE_ARM, "click-on table", "click-on Delete", *add_from_toolbox("SO-101"), "wait 0.2",
        "state on_floor",
        "click-on Delete", *ADD_BOX, FOCUS_PART_NAME, "wait 0.1", "type ^SO-101", "key enter",
        *add_from_toolbox("SO-101"), "state name_taken",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check_nothing_overlaps(check, run)
    check(
        "on an empty floor it stands in the same place, on the floor",
        (
            arms_that_follow(run["on_floor"]) == ["SO-101"]
            and things(run["on_floor"])["SO-101"].place == [0, 0, 0]
            and run["on_floor"]["picked_hangs"] == "0"
        ),
        run["on_floor"]["parts"],
    )
    check(
        "if its name is taken it gets a number",
        arms_that_follow(run["name_taken"]) == ["SO-101-2"] and "SO-101" in things(run["name_taken"]),
        run["name_taken"]["parts"],
    )


def pages_without_arm(check, root, port):
    says_so = lambda state: any(text.words.startswith(NO_ARM_MESSAGE[:30]) for text in menu_texts(state))
    for size in ((1280, 800), (900, 600)):
        what = f"{size[0]} x {size[1]}"
        (root / f"no-arm-{size[0]}").mkdir()
        with TemporaryDisk(root / f"no-arm-{size[0]}") as disk:
            folder = make_folder(disk.place, "no-arm", {"wave": wave_samples(8), "other": wave_samples(4)})
            run = simulate(folder, port, [
                "wait 0.3", "state start",
                *OPEN_REAL_ARM_SECTION, "state arm_there",
                *DELETE_ARM, "state home",
                "click-on View", "click-on Home", "click-on Add SO-101", "wait 0.1", "state added",
                *DELETE_ARM, "untick Physics", "click-on Play physics", "wait 0.2", "state pressed",
                "key space", "wait 0.2", "state pressed_space",
                "click-on wave", "wait 0.1", "state wave",
                "click-on Rename", "wait 0.1", "type ^my wave", "key enter", "wait 0.3", "state renamed",
                "click-on Delete recording", "wait 0.1", "state asked",
                "click-on Delete", "wait 0.3", "state deleted",
                "quit",
            ], STUDIO_STYLE + ["--size", *size])
            check.ran_clean(run)
            home = run["home"]
            check(
                f"{what}: with the arm nothing of this is said",
                (
                    not says_so(run["start"])
                    and "Add SO-101" not in controls(run["start"])
                    and set(REAL_ARM_LABELS.split("|")) <= set(controls(run["arm_there"]))
                ),
                run["start"]["controls"],
            )
            check(
                f"{what}: Home says that it is not there",
                says_so(home) and "Add SO-101" in controls(home),
                home["texts"],
            )
            check(
                f"{what}: ... shows no servos, and nothing that needs the real arm",
                (
                    not set((JOINT_LABELS + "|" + REAL_ARM_LABELS).split("|")) & set(controls(home))
                    and home["ik_shown"] == "0"
                ),
                home["controls"],
            )
            check(
                f"{what}: ... and has the list of recordings",
                {"wave", "other"} <= set(controls(home)),
                home["controls"],
            )
            check(
                f"{what}: one button adds it",
                (
                    arms_that_follow(run["added"]) == ["SO-101"]
                    and run["added"]["shown"] == "Home"
                    and not says_so(run["added"])
                    and "Shoulder pan" in controls(run["added"])
                ),
                run["added"]["controls"],
            )
            check.equal(f"{what}: ... which is said", run["added"]["toast"], "Added SO-101.")
            check(
                f"{what}: nothing plays a recording",
                all(
                    (run[name]["source"], run[name]["jobs_on"]) == ("None", "0")
                    for name in ("pressed", "pressed_space")
                ),
                [(run[name]["source"], run[name]["jobs_on"]) for name in ("pressed", "pressed_space")],
            )
            check(
                f"{what}: ... which Play and Space are told",
                all("no arm here has one" in run[name]["status"] for name in ("pressed", "pressed_space")),
                run["pressed_space"]["status"],
            )
            check(
                f"{what}: a recording can be looked at",
                run["wave"]["chosen"] == "wave" and says_so(run["wave"]) and menu_says(run["wave"], "1 arm    0:07"),
                run["wave"]["texts"],
            )
            check(
                f"{what}: it can be renamed",
                run["renamed"]["chosen"] == "my wave" and run["renamed"]["recordings"].count("my wave") == 1,
                (run["renamed"]["chosen"], run["renamed"]["recordings"]),
            )
            check(
                f"{what}: ... and deleted",
                (
                    run["asked"]["page"] == "ConfirmDelete"
                    and run.recordings() == ["other"]
                    and disk.in_trash() == ["my wave.txt"]
                ),
                (run["asked"]["page"], run.recordings(), disk.in_trash()),
            )
            for name in ("home", "wave", "renamed", "deleted"): check_tidy(check, f"{what}: {name}", run[name])

            run = simulate(folder, port, [
                "wait 0.3", *OPEN_REAL_ARM_SECTION, "tick Move the real arm", "wait 0.1", "state ticked",
                *DELETE_ARM, "wait 0.1", "state without",
                "click-on Undo", "wait 0.1", "state back",
                "quit",
            ], STUDIO_STYLE + ["--size", *size])
            check.ran_clean(run)
            check.equal(
                f"{what}: with the arm goes the leave to move the real one, and does not come back by itself",
                [run[name]["with_real_arm"] for name in ("ticked", "without", "back")],
                ["1", "0", "0"],
            )

    folder = make_folder(root, "no-room", {})
    simulate(folder, port, [
        "wait 0.3", *add_from_toolbox("SO-101"), *DELETE_ARM, *save_as("one"), "wait 0.1", "quit",
    ], STUDIO_STYLE)
    scene = (folder / "scenes" / "one" / "scene.xml").read_text()
    still = re.search(r'<part name="SO-101-2".*?/>', scene, re.S).group(0)
    (folder / "scenes" / "six").mkdir()
    (folder / "scenes" / "six" / "scene.xml").write_text(
        scene.replace(
            still,
            "".join(
                re.sub(r' x="[^"]*"', f' x="{0.5 + n / 2}"', still.replace("SO-101-2", f"SO-101-{n + 2}"))
                for n in range(-3, 3)
            ),
        )
    )
    run = simulate(folder, port, [
        "wait 0.3", *open_world("six"), "wait 0.1", "state six_still",
        "click-on Add SO-101", "wait 0.1", "state refused",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "with six that stand still it cannot be added, and Home says why",
        (
            len(things(run["six_still"])) == 7
            and arms_that_follow(run["refused"]) == []
            and run["refused"]["status"] == "A world can have 6 robots at most."
        ),
        (run["refused"]["parts"], run["refused"]["status"]),
    )


def build_arm_in_use(check, root, port):
    uses = {
        **{
            f"about to be recorded ({how})": ArmUse(
                [*OPEN_REAL_ARM_SECTION, "click-on Record by hand"],
                "wait 0.1",
                "Cancel",
                "Press \"Cancel\" first.",
                (how,),
            )
            for how in ("button", "key", "undo")
        },
        "followed": ArmUse(
            [*OPEN_REAL_ARM_SECTION, "click-on Follow live arm"],
            "wait-for source Live 5",
            "Stop following",
            "Press \"Stop following\" first.",
        ),
        "recorded by hand": ArmUse(
            [*OPEN_REAL_ARM_SECTION, "click-on Record by hand"],
            "wait-for rec_live 1 10",
            "Stop and save (Space)",
            "Press \"Stop and save\" first.",
            ("key", "undo", "open"),
        ),
    }
    check_arm_stays_while_in_use(check, root, port, uses)


def arm_on_screen_may_go(check, root, port):
    folder = make_folder(root, "on-screen-may-go", {"wave": wave_samples(30)})
    begin = {
        "plays": [*PICK_ARM, *play_recording("wave"), "untick Physics", "click-on Play physics", "wait 0.8"],
        "sliders": [*PICK_ARM, "slide Elbow 0.2", "wait 0.4"],
        "rest": [*PICK_ARM, "slide Elbow 0.2", "wait 3", "click-on Back to rest", "wait 0.2"],
    }
    for name, steps in begin.items():
        run = simulate(folder, port, [
            "wait 0.3", *steps, "state used",
            *PICK_ARM, "key delete", "wait 0.2", "state gone",
            "click-on Undo", "wait 0.2", "state back",
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        check(
            f"{name}: the arm is at work on screen, and the real one is not",
            (
                (run["used"]["jobs_going"] == "1" or run["used"]["chosen_moving"] == "1")
                and run["used"]["motors_on"] == "0"
            ),
            (run["used"]["jobs_going"], run["used"]["chosen_moving"]),
        )
        check(
            f"{name}: it can be deleted at once, and nothing goes on without it",
            arms_that_follow(run["gone"]) == [] and (run["gone"]["jobs_on"], run["gone"]["source"]) == ("0", "None"),
            (run["gone"]["parts"], run["gone"]["jobs_on"], run["gone"]["status"]),
        )
        check(
            f"{name}: ... and one Undo brings it back",
            arms_that_follow(run["back"]) == ["SO-101"] and run["back"]["jobs"] == run["used"]["jobs"],
            (run["back"]["parts"], run["back"]["jobs"]),
        )
    run = simulate(folder, port, [
        "wait 0.3", *PICK_ARM, "click-on Record the world", "wait 0.6", "state used",
        "key delete", "wait 0.1", "state by_key",
        "click-on Undo", "wait 0.1", "state by_undo",
        "click-on Stop and save the world", "wait 0.6", *PICK_ARM, "key delete", "wait 0.1", "state gone",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name in ("by_key", "by_undo"):
        check(
            f"recorded, {name}: it stays",
            run[name]["parts"] == run["used"]["parts"] and "Stop and save the world" in controls(run[name]),
            run[name]["parts"],
        )
    check.equal(
        "... and what to press is said",
        run["by_key"]["status"],
        "While a recording is made, the world cannot be changed. Press \"Stop and save\" first.",
    )
    check("... afterwards it can be deleted", arms_that_follow(run["gone"]) == [], run["gone"]["parts"])


class ArmUse(typing.NamedTuple):
    begin: list[str]
    until: str
    press_first: str
    message: str
    tried: tuple = ("button", "key", "undo", "open")


def check_arm_stays_while_in_use(check, root, port, uses: dict[str, ArmUse]):
    tries = {
        "button": ["click-on SO-101", "click-on Delete"],
        "key": ["click-on SO-101", "key delete"],
        "undo": ["click-on Undo"],
        "open": [
            *GO_TO_WORLD_PAGE, "wait 0.1", "click-on no arm", "click-on Open", "click-on Do not save", "wait 0.1",
            WAIT_FOR_FILES, "click-on Home",
        ],
    }
    for n, (use, (begin, until, press_first, message, tried)) in enumerate(uses.items()):
        folder = make_folder(root, f"in-use-{n}", {"wave": wave_samples(30)})
        is_recording = "recorded" in use
        steps = (
            {
                **tries,
                "open": [
                    *GO_TO_WORLD_PAGE, "wait 0.1", "click-on no arm", "click-on Open", "wait 0.1", "click-on Home",
                ],
            }
            if is_recording
            else tries
        )
        if "click-on wave" in begin: steps = {**steps, "undo": ["click-on Undo"] * 2}
        returns = use in ("driven", "played on")
        run = simulate(folder, port, [
            "wait 0.3", *DELETE_ARM, *save_as("no arm"), *add_from_toolbox("SO-101"), "state before",
            *begin, until, "state used",
            *(step for how in tried for step in (*steps[how], "wait 0.1", f"state {how}")), "state still_used",
            f"click-on {press_first}", "wait 0.1",
            *(
                ["click-on SO-101", "key delete", "wait 0.1", "state returning", "wait-for source None 40"]
                if returns
                else []
            ),
            "wait 0.2", *DELETE_ARM, "state deleted",
            "quit",
        ], STUDIO_STYLE, timeout=150)
        check.ran_clean(run)
        check(
            f"while it is {use}, Home has \"{press_first}\"",
            press_first in controls(run["used"]),
            run["used"]["controls"],
        )
        for how in tried:
            check.equal(f"{use}, {how}: it stays", run[how]["parts"], run["before"]["parts"])
            if how == "open" and is_recording:
                check(
                    f"{use}, {how}: ... and nothing is asked, as the recording belongs to this world",
                    "Do not save" not in controls(run[how]) and press_first in controls(run[how]),
                    run[how]["controls"],
                )
                continue
            check(
                f"{use}, {how}: ... and what to press is said",
                (
                    run[how]["status"] == f"SO-101 is in use, so it has to stay. {message}"
                    and run[how]["status_is_warning"] == "1"
                ),
                run[how]["status"],
            )
        same = [
            (run[name]["source"], run[name]["motors_on"], run[name]["countdown_left"] != "0")
            for name in ("used", "still_used")
        ]
        check(f"{use}: ... and nothing of its run is changed", same[0] == same[1], same)
        if returns:
            check(
                f"{use}: on its way back to rest it stays as well",
                (
                    arms_that_follow(run["returning"]) == ["SO-101"]
                    and run["returning"]["status"].endswith("It is going back to rest. Wait until it is there.")
                ),
                run["returning"]["status"],
            )
        check(f"{use}: afterwards it can be deleted", arms_that_follow(run["deleted"]) == [], run["deleted"]["parts"])


def view_without_arm(check, root, port):
    folder = make_folder(root, "view-without-arm", {})
    views = {"home": "key 1", "front": "key 2", "side": "key 3", "top": "key 4"}
    look = lambda when: [step for name, key in views.items() for step in (key, WAIT_FOR_CAMERA, f"state {name}_{when}")]
    why = "This world has no SO-101 to look from. Add one first."
    run = simulate(folder, port, [
        "wait 0.3", *look("at_start"), *DELETE_ARM, *look("gone_at_start"), "key cmd-z", "click-on SO-101",
        *type_in("Turn about Z", "90"), *type_in("Part X", "12"), *look("moved"), *DELETE_ARM, *look("gone"), "key 5",
        "wait 0.1", "state wrist_key",
        "click-on View", "wait 0.1", "state view",
        "click-on Wrist (5)", "wait 0.3", "state wrist_button",
        "shot wrist_button", "click-on Home", "key cmd-z", "key 1", WAIT_FOR_CAMERA, "state home",
        "drag 300 300 420 330", "wait 1.4", "key 5", "wait 0.2", "state on_wrist",
        "key delete", "state at_once",
        WAIT_FOR_CAMERA, "state glided",
        "key cmd-z", "wait 0.2", "state undone",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    camera = lambda name: [*numbers(run[name], "eye"), number(run[name], "heading_deg"), number(run[name], "pitch_deg")]
    for name in views:
        check(
            f"{name}: without the arm it is the same view",
            camera(f"{name}_gone_at_start") == camera(f"{name}_at_start"),
            (camera(f"{name}_at_start"), camera(f"{name}_gone_at_start")),
        )
        check(
            f"{name}: ... also after the arm had been moved",
            camera(f"{name}_gone") == camera(f"{name}_moved") != camera(f"{name}_at_start"),
            (camera(f"{name}_moved"), camera(f"{name}_gone")),
        )
    check(
        "the key for the wrist does nothing, and says why",
        (
            run["wrist_key"]["from_wrist"] == "0"
            and run["wrist_key"]["toast"] == why
            and camera("wrist_key") == camera("top_gone")
        ),
        (run["wrist_key"]["from_wrist"], run["wrist_key"]["toast"]),
    )
    check(
        "... and so does its button",
        run["wrist_button"]["from_wrist"] == "0" and run["wrist_button"]["toast"] == why,
        (run["wrist_button"]["from_wrist"], run["wrist_button"]["toast"]),
    )
    check(
        "the View page says it without being asked",
        why in " ".join(text.words for text in menu_texts(run["view"])),
        run["view"]["texts"],
    )
    check_tidy(check, "the View page", run["view"])
    check(
        "from the wrist, deleting the arm leads to the free view",
        run["on_wrist"]["from_wrist"] == "1" and run["at_once"]["from_wrist"] == "0",
        (run["on_wrist"]["from_wrist"], run["at_once"]["from_wrist"]),
    )
    check.equal("... which glides", run["at_once"]["gliding"], "1")
    check("... to Home", all_close(camera("glided"), camera("home"), 1e-6), (camera("glided"), camera("home")))
    check(
        "Undo brings the arm back, and leaves the camera there",
        (
            arms_that_follow(run["undone"]) == ["SO-101"]
            and run["undone"]["from_wrist"] == "0"
            and all_close(camera("undone"), camera("home"), 1e-6)
        ),
        camera("undone"),
    )


def build_saved_without_arm(check, root, port):
    folder = make_folder(root, "saved-without-arm", {})
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        *ADD_BOX, *add_from_toolbox("SO-101"), *DELETE_ARM, *save_as("no arm"), "state saved",
        *NEW_WORLD, "wait 0.1", "state new",
        *open_world("no arm"), "wait 0.2", "state opened",
        "click-on Undo", "state undone",
        *open_world("no arm"), "click-on table", "click-on Delete", "click-on SO-101-2", "click-on Delete",
        "click-on box-1", "click-on Delete", *save_as("empty"), "wait 0.1", "state emptied",
        *NEW_WORLD, *open_world("empty"), "wait 0.2", "state empty_opened",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    scene = (folder / "scenes" / "no arm" / "scene.xml").read_text()
    check(
        "it is saved without the arm",
        run["saved"]["scene_unsaved"] == "0" and 'follows_arm="true"' not in scene and scene.count("follows_arm") == 1,
        scene[-400:],
    )
    check.equal("a new scene begins with the arm and the table", run["new"]["parts"], run["start"]["parts"])
    check(
        "it opens as it was",
        run["opened"]["parts"] == run["saved"]["parts"] and run["opened"]["scene_unsaved"] == "0",
        run["opened"]["parts"],
    )
    check(
        "... with nobody that follows the arm",
        arms_that_follow(run["opened"]) == [] and "SO-101-2" in things(run["opened"]),
        run["opened"]["parts"],
    )
    check.equal("... and Undo brings back the arm that was there before", run["undone"]["parts"], run["new"]["parts"])
    check(
        "an empty floor is saved and opened as well",
        run["emptied"]["parts"] == run["empty_opened"]["parts"] == "" and run["empty_opened"]["scene"] == "empty",
        (run["empty_opened"]["scene"], run["empty_opened"]["parts"]),
    )

    two = folder / "scenes" / "two arms"
    two.mkdir()
    still = re.search(r'<part name="SO-101-2".*?/>', scene, re.S).group(0)
    follows = re.sub(r'follows_arm="false" joints="[^"]*"', 'follows_arm="true"', still)
    (two / "scene.xml").write_text(scene.replace(still, follows + follows.replace("SO-101-2", "SO-101-3")))
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        *open_world("two arms"), "wait 0.1", "state refused",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "one with two that follow the arm is not opened, and that is said",
        (
            run["refused"]["parts"] == run["start"]["parts"]
            and "more than one of its robots follows the arm" in run["refused"]["status"]
        ),
        run["refused"]["status"],
    )


def build_objects(check, root, port):
    folder = make_folder(root, "build-objects", {})
    block = lambda low, high: [
        tuple(tuple(high[i] if corner >> i & 1 else low[i] for i in range(3)) for corner in face)
        for face in (
            (0, 6, 4),
            (0, 2, 6),
            (1, 5, 7),
            (1, 7, 3),
            (0, 5, 1),
            (0, 4, 5),
            (2, 3, 7),
            (2, 7, 6),
            (0, 1, 3),
            (0, 3, 2),
            (4, 7, 5),
            (4, 6, 7),
        )
    ]
    names = {
        "shelf-left": block((0, 0, 0), (5, 60, 120)),
        "shelf-right": block((95, 0, 0), (100, 60, 120)),
        "shelf-top": block((0, 0, 120), (100, 60, 125)),
    }
    for name, triangles in names.items(): write_stl(folder / f"{name}.stl", triangles)
    together = "drop " + "|".join(str(folder / f"{name}.stl") for name in names)
    run = simulate(folder, port, [
        "wait 0.3", "pose 0 0 0 0 0 0", together, "wait 0.1", "state asked",
        "click-on Cancel", "state cancelled",
        together, "wait 0.1", "key esc", "state escaped",
        together, "wait 0.1", "click-on One object", "wait 0.1", WAIT_FOR_FILES, "state one",
        *ADD_BOX, *type_in("Part width", "3"), *type_in("Part depth", "3"), *type_in("Part up", "30"), "state box",
        "click-on shelf", *type_in("Part X", "20"), *type_in("Part Y", "-10"), "click-on box-1",
        *type_in("Part up", "3"), *type_in("Part Y", "-18"), *type_in("Part X", "20"), *type_in("Part Y", "-10"),
        "state in_shelf",
        *[f"click-on Undo"] * 10, "click-on Undo", "state undone",
        together, "wait 0.1", "click-on Separate parts", "wait 0.1", WAIT_FOR_FILES, "state separate",
        "click-on Undo", "state none",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check_nothing_overlaps(check, run)
    check(
        "several files at once: it asks what they are",
        (
            run["asked"]["files_asked_about"] == "3"
            and {"One object", "Separate parts", "Cancel"} <= set(controls(run["asked"]))
            and "+ Box" not in controls(run["asked"])
        ),
        run["asked"]["controls"],
    )
    check(
        "Cancel and Esc add nothing",
        all(added_parts(run[name]) == {} and "+ Box" in controls(run[name]) for name in ("cancelled", "escaped")),
        run["escaped"]["controls"],
    )
    one = added_parts(run["one"])
    check(
        "as one object they keep the positions they have to each other",
        list(one) == ["shelf"] and all_close(one["shelf"].size, [10, 6, 12.5], 1e-4),
        run["one"]["parts"],
    )
    check(
        "... and what is between them stays free",
        all_close(added_parts(run["in_shelf"])["box-1"].place, [20, -10, 3], 0.01),
        run["in_shelf"]["parts"],
    )
    check("... and it is one step to undo", "shelf" not in things(run["undone"]), run["undone"]["parts"])
    check(
        "as separate parts each has its own place",
        (
            {name: part.size for name, part in added_parts(run["separate"]).items()}
            and list(added_parts(run["separate"])) == list(names)
        ),
        run["separate"]["parts"],
    )
    check("... and that is one step to undo as well", added_parts(run["none"]) == {}, run["none"]["parts"])


def build_overlaps(check, root, port):
    folder = make_folder(root, "build-overlaps", {})
    old = lambda name, shape, x, y, lift: (
        f'<part name="{name}" shape="{shape}" width="0.04" depth="0.04" height="0.04" keep_proportions="false" '
        f'x="{x}" y="{y}" lift="{lift}" '
        'turn_x="0" turn_y="0" turn_z="0" hue="0.3" strength="0.7" brightness="0.8"/>'
    )
    scene = folder / "scenes" / "from before"
    scene.mkdir(parents=True)
    (scene / "scene.xml").write_text(
        '<scene version="1"><table width="0.6" depth="0.5" height="0.05" x="0.09" y="0"/><view x="0.55" y="-0.65" '
        'z="0.36" heading="125" pitch="-25" table_grid="false"/>'
        + old("one", "box", 0.25, -0.1, 0)
        + old("two", "box", 0.27, -0.08, 0)
        + old("three", "ball", 0.2, -0.17, 0)
        + old("low", "box", 0.5, 0.1, 0)
        + old("held", "cylinder", 0, 0, 0.02)
        + "</scene>"
    )
    open_it = [*open_world("from before"), "wait 0.2"]
    run = simulate(folder, port, [
        "wait 0.3", *open_it, "state opened",
        "wheel 1000 330 -40", "wait 0.2", "state opened_end",
        "wheel 1000 330 40", "wait 0.5", "state later",
        "click-on two", "state picked",
        "dragpart two -30 -10", "wait 1.6", "state deeper",
        "click-on Undo", "dragpart two 80 0", "wait 1.6", "state apart",
        "dragpart held 10 70", "wait 1.6", "state all_apart",
        "click-on Save", "wait 0.1", WAIT_FOR_FILES, *NEW_WORLD, *open_it, "state again",
        *NEW_WORLD, *set_table(**LOW_LEGLESS_TABLE), *ADD_BOX, *type_in("Part up", "24"), *type_in("Part X", "38"),
        *type_in("Part Y", "0"), "state before_pose",
        "pose 0 32 -20 0 0 0.3", "wait 0.8", "state hit",
        "dragpart box-1 0 90", "wait 1.6", "state out",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    opened = run["opened"]
    check(
        "a scene from before opens as it was",
        {name: part.place for name, part in things(opened).items()} == {
            "SO-101": [0, 0, 5],
            "table": [9, 0, 0],
            "one": [25, -10, 5],
            "two": [27, -8, 5],
            "three": [20, -17, 5],
            "low": [50, 10, 0],
            "held": [0, 0, 7],
        },
        opened["parts"],
    )
    check.equal("... with what is inside each other marked", opened["inside_each_other"], "SO-101+held|one+two")
    marked = {
        name
        for state in (opened, run["opened_end"])
        for name in explorer_rows(state)
        for row in menu_texts(state)
        if row.words == name
        for text in menu_texts(state)
        if text.words == "overlaps" and abs(text.top - row.top) < 6
    }
    check.equal("... in the tree as well", marked, {"SO-101", "held", "one", "two"})
    check(
        "... and nothing jumps",
        run["later"]["parts"] == run["picked"]["parts"] == opened["parts"],
        run["later"]["parts"],
    )
    overlaps = "SO-101 and held are inside each other. Drag one of them out. One more pair overlaps."
    check(
        "... and it is said",
        run["picked"]["status"] == "Opened from before. " + overlaps and run["picked"]["status_is_warning"] == "1",
        run["picked"]["status"],
    )
    way_out = lambda name: min(
        4 - abs(a - b)
        for a, b in zip(things(run[name])["one"].place[:2], things(run[name])["two"].place[:2])
    )
    check(
        "they cannot be dragged deeper into each other",
        way_out("deeper") <= way_out("opened") + 0.01,
        (way_out("opened"), way_out("deeper")),
    )
    check(
        "... but apart",
        run["apart"]["inside_each_other"] == "SO-101+held" and run["all_apart"]["inside_each_other"] == "",
        (run["apart"]["inside_each_other"], run["all_apart"]["inside_each_other"]),
    )
    check(
        "saved again, it opens the same",
        run["again"]["parts"] == run["all_apart"]["parts"] and run["again"]["scene"] == "from before",
        run["again"]["parts"],
    )
    check(
        "a part that the arm moves into is marked, and stays where it is",
        (
            run["before_pose"]["inside_each_other"] == ""
            and run["hit"]["inside_each_other"] == "SO-101+box-1"
            and run["hit"]["parts"] == run["before_pose"]["parts"]
        ),
        (run["hit"]["inside_each_other"], run["hit"]["parts"]),
    )
    check.equal("... and can be dragged out", run["out"]["inside_each_other"], "")


def build_limits(check, root, port):
    folder = make_folder(root, "build-limits", {})
    small = wedge_triangles(1.5, 1.5, 1.5)
    field = [
        tuple((x + 2 * column, y + 2 * row, z) for x, y, z in triangle)
        for row in range(30)
        for column in range(30)
        for triangle in small
    ]
    write_stl(folder / "big.stl", field, times=125)
    write_stl(folder / "stacked.stl", wedge_triangles(), times=112_500)
    big, copy, log = f"drop {folder / 'big.stl'}", "click-on Copy", folder / "frames.csv"
    run = simulate(folder, port, [
        "wait 1",
        f"drop {folder / 'stacked.stl'}",
        "wait 0.1",
        WAIT_FOR_FILES,
        "wait 1",
        "state stacked",
        "click-on Delete",
        big,
        "wait 0.1",
        WAIT_FOR_FILES,
        copy,
        copy,
        "state three",
        copy,
        "state fourth_copy",
        big,
        "wait 0.1",
        WAIT_FOR_FILES,
        "state fourth_file",
        *ADD_BOX,
        "state box",
        "click-on Undo",
        "click-on Undo",
        copy,
        "state room_again",
        "quit",
    ], STUDIO_STYLE + ["--frame-log", log])
    check.ran_clean(run)
    check(
        "a file of triangles that all lie in one place becomes a part",
        list(added_parts(run["stacked"])) == ["stacked"],
        run["stacked"]["parts"],
    )
    three = added_parts(run["three"])
    check(
        "a big file fits three times",
        len(three) == 3 and run["three"]["status_is_warning"] == "0",
        run["three"]["parts"],
    )
    check(
        "a fourth copy is refused, and why is said",
        (
            len(added_parts(run["fourth_copy"])) == 3
            and run["fourth_copy"]["status"].startswith("Another big")
            and "too big together" in run["fourth_copy"]["status"]
        ),
        run["fourth_copy"]["status"],
    )
    check(
        "... and so is the file once more",
        (
            len(added_parts(run["fourth_file"])) == 3
            and run["fourth_file"]["status"] == "big does not fit: the STL parts in this world are too big together."
        ),
        run["fourth_file"]["status"],
    )
    check("a shape still fits", len(added_parts(run["box"])) == 4, run["box"]["parts"])
    check(
        "with one taken away there is room for a copy again",
        len(added_parts(run["room_again"])) == 3 and run["room_again"]["status_is_warning"] == "0",
        (run["room_again"]["parts"], run["room_again"]["status"]),
    )
    check(
        "the window does not stand still for any of it",
        longest_frame_ms(log) < 400,
        f"{longest_frame_ms(log):.0f} ms in one frame",
    )


def build_scenes(check, root, port):
    folder = make_folder(root, "build-scenes", {})
    write_stl(folder / "wedge.stl", wedge_triangles())
    of_scene = ("parts", "floor_cm", "eye", "heading_deg", "pitch_deg", "table_grid", "grids")
    seen = lambda state: [state[key] for key in of_scene]
    build = [
        *set_table(width=75, depth=40, height=9, x=15), *add_from_toolbox("Table"),
        *(
            step
            for field, value in (("height", 3), ("width", 52), ("depth", 40))
            for step in type_in(f"Part {field}", str(value))
        ),
        *type_in("Turn about Z", "20"), "click-on Orange", *add_from_toolbox("SO-101"), *type_in("Turn about Z", "-15"),
        *ADD_BOX, *type_in("Part width", "7.77"), *type_in("Turn about Z", "33"), "click-on Purple",
        *add_from_toolbox("Ball", "Cylinder"), *type_in("Turn about X", "90"), f"drop {folder / 'wedge.stl'}",
        "wait 0.1", WAIT_FOR_FILES, *type_in("Turn about Y", "-25"), "click-on Copy",
    ]
    run = simulate(folder, port, [
        "wait 0.3", *build, "key g", "drag 60 400 130 380", "wait 1.6", "drag 60 400 60 400", "wait 1.6", "state built",
        "shot built", *save_as("my bench"), "state saved",
        *ADD_BOX, "state changed",
        "click-on Undo", "state changed_back",
        *NEW_WORLD, "state new",
        "key 1", WAIT_FOR_CAMERA, *GO_TO_WORLD_PAGE, "wait 0.1", "state choosing",
        "click-on Home", *open_world("my bench"), WAIT_FOR_CAMERA, "state opened",
        "wait 0.3", "shot opened", *NEW_WORLD, *add_from_toolbox("Ball"), "click-on World", FOCUS_SCENE_NAME,
        "wait 0.1", "type ^my bench", "click-on Save", "state name_taken",
        "click-on Home", "click-on Undo", "click-on Undo", "state undone_to_opened",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    built, saved, opened = run["built"], run["saved"], run["opened"]
    check(
        "what was built is not saved yet",
        (built["scene_unsaved"], built["scene"]) == ("1", ""),
        built["scene_unsaved"],
    )
    check(
        "Save saves it under the name typed",
        (saved["scene_unsaved"], saved["scene"], saved["status"]) == ("0", "my bench", "Saved my bench."),
        saved["status"],
    )
    files = sorted(p.name for p in (folder / "scenes" / "my bench").iterdir())
    check(
        "... with the STL file in it once, though two parts have it",
        len(files) == 2 and files[1] == "scene.xml" and files[0].endswith(".stl"),
        files,
    )
    check(
        "a change makes it unsaved, and undoing that saved again",
        (run["changed"]["scene_unsaved"], run["changed_back"]["scene_unsaved"]) == ("1", "0"),
        run["changed_back"]["scene_unsaved"],
    )
    check(
        "New leaves only the arm and the table",
        list(things(run["new"])) == ["SO-101", "table"] and run["new"]["scene"] == "",
        run["new"]["parts"],
    )
    check("Open lists the scenes there are", "my bench" in controls(run["choosing"]), run["choosing"]["controls"])
    check(
        "opened, every part, table and robot, the grid and the view are as they were saved",
        seen(opened) == seen(built),
        list(zip(seen(opened), seen(built))),
    )
    check(
        "... and it is known as saved",
        (opened["scene"], opened["scene_unsaved"], opened["status"]) == ("my bench", "0", "Opened my bench."),
        opened["status"],
    )
    width, height, first = png_pixels(folder / "built.png")
    second = png_pixels(folder / "opened.png")[2]
    view = 3 * (width * 840 // 1280)
    rows = between_chips_and_message(height)
    differing = sum(
        1
        for a, b in zip(first[rows], second[rows])
        for x in range(0, view, 3)
        if largest_difference(a[x:x + 3], b[x:x + 3]) > 2
    )
    check("... and the picture is the same", differing == 0, f"{differing} pixels differ")
    taken = run["name_taken"]
    check(
        "another scene is not written over",
        taken["status"].startswith("There is already a world called my bench.") and taken["scene_unsaved"] == "1",
        taken["status"],
    )
    check(
        "undo goes back to the scene that was open",
        run["undone_to_opened"]["parts"] == opened["parts"] and run["undone_to_opened"]["scene"] == "my bench",
        run["undone_to_opened"]["scene"],
    )

    scenes = folder / "scenes"
    text = (scenes / "my bench" / "scene.xml").read_text()
    for name, broken in {
        "cut": text[:400],
        "newer": text.replace('version="3"', 'version="7"'),
        "no file": text.replace(files[0], "lost.stl"),
        "wrong": text.replace('hue="0.', 'hue="-0.'),
    }.items():
        (scenes / name).mkdir()
        (scenes / name / "scene.xml").write_text(broken)
    words = {
        "cut": "its scene.xml is damaged.",
        "newer": "it was saved by a newer version of the simulator.",
        "no file": "lost.stl is not there any more.",
        "wrong": "is missing or wrong.",
    }
    for style in ("studio", "traced"):
        opened_anew = ["wait 0.5", *open_world("my bench"), WAIT_FOR_CAMERA, "state opened"]
        tries = [step for name in words for step in (*open_world(name), f"state {name}")]
        run = simulate(
            folder,
            port,
            opened_anew + (tries if style == "studio" else ["wait-for traced done 20"]) + ["state end", "quit"],
            ["--style", style],
        )
        check.ran_clean(run)
        check(
            f"{style}: opened in a new run of the program it is the same",
            seen(run["opened"]) == seen(built),
            list(zip(seen(run["opened"]), seen(built))),
        )
        if style == "traced":
            continue
        for name, why in words.items():
            said = run[name]
            check(
                f"a scene that is broken ({name}) is not opened, and the reason is said",
                (
                    said["status"].startswith(f"Could not open {name}: ")
                    and said["status"].endswith(why)
                    and said["status_is_warning"] == "1"
                ),
                said["status"],
            )
            check(
                f"... and the scene that was open stays ({name})",
                said["parts"] == run["opened"]["parts"] and said["scene"] == "my bench",
                said["scene"],
            )

    run = simulate(folder, port, [
        "wait 0.4", *open_world("my bench"), "state opened",
        *open_world("my bench"), "state again",
        "click-on Undo", "wait 0.1", "state undone",
        *NEW_WORLD, *ADD_BOX, *type_in("Part X", "24.8"), *save_as("one box"), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "opening the scene that is open is one step",
        number(run["again"], "undo_steps") == number(run["opened"], "undo_steps") + 1,
        run["again"]["undo_steps"],
    )
    undone = run["undone"]
    check(
        "... and after its Undo the scene still counts as saved",
        (undone["scene"], undone["scene_unsaved"], undone["undo_steps"], undone["parts"]) == (
            "my bench",
            "0",
            run["opened"]["undo_steps"],
            run["opened"]["parts"],
        ),
        (undone["scene_unsaved"], undone["undo_steps"]),
    )

    file = scenes / "one box" / "scene.xml"
    x, width = 0.2477409103746701, 0.0412345678901
    assert all(metres * 100 / 100 != metres for metres in (x, width))
    before, box = file.read_text().split('<part name="box-1"')
    for side, metres in {"x": x, "width": width}.items():
        box = re.sub(rf'\b{side}="[^"]*"', f'{side}="{metres!r}"', box, count=1)
    file.write_text(f'{before}<part name="box-1"{box}')
    esc = lambda field, name: [f"click-on {field}", "type ^20", "state typing", "key esc", "wait 0.1", f"state {name}"]
    run = simulate(folder, port, [
        "wait 0.4", *open_world("one box"), "click-on box-1", "state opened",
        *esc("Part X", "place"), *esc("Part width", "size"), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("typing a number makes the scene unsaved", run["typing"]["scene_unsaved"], "1")
    for name in ("place", "size"):
        now = run[name]
        check.equal(
            f"Esc puts the {name} back to the last digit: the scene is saved as before, with nothing more to undo",
            (now["scene_unsaved"], now["undo_steps"], now["parts"]),
            ("0", run["opened"]["undo_steps"], run["opened"]["parts"]),
        )


def build_leaving(check, root, port):
    folder = make_folder(root, "build-leaving", {})
    scene = lambda name: (folder / "scenes" / name / "scene.xml").read_text()
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, *save_as("first"), *add_from_toolbox("Ball"), *save_as("second"), "state second",
        "click-on Undo", "state undone",
        *add_from_toolbox("Cylinder"), "click-on Save", "wait 0.1", WAIT_FOR_FILES, "state saved_again",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "undo after saving under another name keeps that name",
        (
            run["undone"]["scene"],
            run["undone"]["scene_unsaved"],
            list(added_parts(run["undone"])),
        ) == ("second", "1", ["box-1"]),
        run["undone"]["scene"],
    )
    check(
        "... so that the next Save goes there",
        run["saved_again"]["status"] == "Saved second." and "cylinder-1" in scene("second"),
        run["saved_again"]["status"],
    )
    check(
        "... and leaves the first scene alone",
        "box-1" in scene("first") and "cylinder-1" not in scene("first") and "ball-1" not in scene("first"),
        scene("first"),
    )

    (folder / "scenes" / "half").mkdir()
    (folder / "scenes" / "half" / "wedge.stl").touch()
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, *GO_TO_WORLD_PAGE, "wait 0.1", "state choosing",
        "click-on Home", *save_as("half"), "state saved_half",
        "quit",
    ], STUDIO_STYLE)
    check(
        "a folder without a scene in it is not offered to open",
        "half" not in controls(run["choosing"]) and "first" in controls(run["choosing"]),
        run["choosing"]["controls"],
    )
    check(
        "... and its name can still be used",
        run["saved_half"]["status"] == "Saved half." and "box-1" in scene("half"),
        run["saved_half"]["status"],
    )

    open_first = [*GO_TO_WORLD_PAGE, "wait 0.1", "click-on first", "click-on Open"]
    run = simulate(folder, port, [
        "wait 0.3", *add_from_toolbox("Ball"), *NEW_WORLD, "state asked_new",
        "click-on Cancel", "state cancelled",
        *NEW_WORLD, "key esc", "state escaped",
        *open_first, "state asked_open",
        "click-on Do not save", "wait 0.1", WAIT_FOR_FILES, "state opened",
        "click-on Home", "click-on Undo", "state undone",
        *open_first, "click-on Save it first", "wait 0.1", WAIT_FOR_FILES, "wait 0.1", WAIT_FOR_FILES,
        "state saved_and_opened",
        "click-on Home", *NEW_WORLD, "state new",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "New asks first when something is not saved",
        (
            {"Save it first", "Do not save", "Cancel"} <= set(controls(run["asked_new"]))
            and "ball-1" in added_parts(run["asked_new"])
            and "start a new one?" in run["asked_new"]["status"]
        ),
        run["asked_new"]["status"],
    )
    check(
        "... Cancel and Esc go on",
        all("ball-1" in added_parts(run[name]) and "+ Box" in controls(run[name]) for name in ("cancelled", "escaped")),
        run["escaped"]["controls"],
    )
    check("Open asks too", "open first?" in run["asked_open"]["status"], run["asked_open"]["status"])
    check(
        "... without saving it opens the other one",
        list(added_parts(run["opened"])) == ["box-1"] and run["opened"]["scene"] == "first",
        run["opened"]["parts"],
    )
    check(
        "... and undo still brings the unsaved one back",
        list(added_parts(run["undone"])) == ["ball-1"] and run["undone"]["scene"] == "",
        (run["undone"]["parts"], run["undone"]["scene"]),
    )
    check(
        "... and saving first does both",
        run["saved_and_opened"]["scene"] == "first" and "ball-1" in scene("world-01"),
        run["saved_and_opened"]["scene"],
    )
    check(
        "with nothing unsaved New does not ask",
        added_parts(run["new"]) == {} and run["new"]["scene"] == "",
        run["new"]["parts"],
    )


def leaving_with_motors(check, root, port):
    folder = make_folder(root, "leaving-motors", {"wave": wave_samples(20)})
    first, again = [*play_on_real_arm(), "wait 1.5"], [
        *PICK_ARM, "tick Move the real arm", *play_recording("wave"), "key cmd-s", "wait 0.1", WAIT_FOR_FILES,
        "click-on Play physics", "click-on Switch the motors on and play", "wait 1.5",
    ]
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, *save_as("one"), *add_from_toolbox("Ball"), *save_as("two"), *ADD_BOX, *first,
        "click-on World", "wait 0.1", "click-on one", "state list",
        "click-on Open", "wait 0.2", "state pressed",
        "key esc", "wait 0.1", "state escaped",
        "wait-for motors_on 0 30", "wait 0.1", "click-on Open", "wait 0.1", "state asked",
        "click-on Do not save", "wait 0.1", WAIT_FOR_FILES, "state opened",
        *again, "click-on World", "wait 0.1", "click-on two", "click-on Open", "wait 0.3", "state all_saved",
        "click-on Home", "wait 0.1", "state back",
        "click-on Stop: back to rest", "wait-for motors_on 0 30", "wait 0.1", *open_world("two"), "state opened_two",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    can_be_stopped = lambda name: (
        run[name]["motors_on"],
        run[name]["asked_to_finish"],
    ) == ("1", "0") and "Stop: back to rest" in controls(run[name])
    check(
        "the list of scenes is up while the arm plays",
        can_be_stopped("list") and "one" in controls(run["list"]),
        run["list"]["controls"],
    )
    check(
        "a click on a scene asks nothing then, and the button that stops the arm stays",
        can_be_stopped("pressed") and "Do not save" not in controls(run["pressed"]),
        run["pressed"]["controls"],
    )
    check(
        "... and nothing is opened",
        (run["pressed"]["scene"], run["pressed"]["parts"]) == ("two", run["list"]["parts"]),
        run["pressed"]["scene"],
    )
    check.equal("... and Esc sends the arm to rest", run["escaped"]["asked_to_finish"], "1")
    check(
        "with the arm at rest the same click asks",
        "Do not save" in controls(run["asked"]) and "open one?" in run["asked"]["status"],
        run["asked"]["status"],
    )
    check(
        "... and opens the scene",
        run["opened"]["scene"] == "one" and list(added_parts(run["opened"])) == ["box-1"],
        (run["opened"]["scene"], run["opened"]["parts"]),
    )
    check(
        "a scene that is all saved is not swapped either while the arm plays",
        (
            can_be_stopped("all_saved")
            and (run["all_saved"]["scene"], run["all_saved"]["parts"]) == ("one", run["opened"]["parts"])
        ),
        run["all_saved"]["scene"],
    )
    check(
        "... but one can go back from the list",
        can_be_stopped("back") and "+ Box" in controls(run["back"]),
        run["back"]["controls"],
    )
    check.equal("... and with the arm at rest it is", run["opened_two"]["scene"], "two")

    write_recording(folder / "streamer" / "recordings" / "wave.txt", wave_samples(20))
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, *play_on_real_arm(), "wait 3", "close", "wait 0.1", "close", "wait 0.1", "state asked",
        "click-on Quit without saving", "wait 5", "state still_there",
    ], STUDIO_STYLE)
    asked = run["asked"]
    check(
        "closing the window twice asks about the scene, but by then the arm was told to go to rest",
        (asked["motors_on"], asked["asked_to_finish"]) == ("1", "1") and "Quit without saving" in controls(asked),
        (asked["asked_to_finish"], asked["controls"]),
    )
    check(
        "... and it can still be quit at once",
        run.code == 0 and "still_there" not in run.states,
        (run.code, list(run.states)),
    )


def build_quit(check, root, port):
    folder = make_folder(root, "build-quit", {})
    scenes = folder / "scenes"
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, "click-on View", "close", "wait 0.2", "state asked",
        "click-on Cancel", "wait 0.2", "state stayed",
        "click-on SO-101", "close", "wait 0.2", "state asked_on_arm",
        "click-on Cancel", "close", "wait 0.2", "click-on Save and quit", "wait 5", "state still_there",
    ], STUDIO_STYLE)
    check(
        "closing the window asks, whatever page is open",
        {"Save and quit", "Quit without saving", "Cancel"} <= set(controls(run["asked"])),
        run["asked"]["controls"],
    )
    check(
        "... with nothing else to press on that page",
        (
            not {"Shoulder pan", "Play physics", "+ Box"} & set(controls(run["asked_on_arm"]))
            and "Save and quit" in controls(run["asked_on_arm"])
        ),
        run["asked_on_arm"]["controls"],
    )
    check(
        "Cancel goes on",
        "Save and quit" not in controls(run["stayed"]) and "box-1" in added_parts(run["stayed"]),
        run["stayed"]["controls"],
    )
    check(
        "Save and quit does both",
        run.code == 0 and "still_there" not in run.states and [p.name for p in scenes.iterdir()] == ["world-01"],
        (run.code, list(run.states)),
    )
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, "close", "wait 0.2", "click-on Quit without saving", "wait 5", "state after",
    ], STUDIO_STYLE)
    check(
        "Quit without saving only quits",
        run.code == 0 and "after" not in run.states and [p.name for p in scenes.iterdir()] == ["world-01"],
        (run.code, list(run.states)),
    )
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, "click-on Undo", "close", "wait 5", "state after",
    ], STUDIO_STYLE)
    check(
        "with nothing unsaved it quits at once",
        run.code == 0 and "after" not in run.states,
        (run.code, list(run.states)),
    )


SCENARIOS = [
    tabs,
    pages,
    stop_keys,
    esc_never_closes,
    select_lets_go,
    dock_says_branch,
    stop_before_sliders,
    one_stop,
    home_tools,
    scaling,
    scaling_under_arm,
    turning,
    handles_in_use,
    explorer,
    toolbox,
    world,
    home_many_parts,
    home_tidy,
    build_parts,
    build_colors,
    build_materials,
    build_table,
    build_while_moving,
    build_with_motors,
    build_stop_keys,
    build_and_recordings,
    build_fields,
    build_touching,
    build_tables,
    build_tables_stop_arm,
    build_robots,
    build_without_arm,
    pages_without_arm,
    build_arm_in_use,
    view_without_arm,
    build_saved_without_arm,
    build_objects,
    build_overlaps,
    build_files,
    build_limits,
    build_scenes,
    build_leaving,
    leaving_with_motors,
    build_quit,
    fold_home,
    idle_views_pictures,
    gliding,
    wrist_view,
    real_arm_is_off_at_first,
    playback_on_screen,
    rename_and_delete,
    long_list,
    record_by_hand,
    record_with_sliders,
    pose_on_screen,
    drive_the_arm,
    close_while_driving,
    play_on_the_arm,
    play_on_the_arm_to_the_end,
    live_arm,
    command_line,
    rendering,
    styles,
    table_grid,
    light,
    video,
    tools,
    camera_faster_with_shift,
    played_from_command_line,
    arm_on_screen_may_go,
]
# Beside these a window in Studio falls under 30 frames a second, and the pretend arm behind the clock.
TRACING = (idle_views_pictures, command_line, build_materials)
# Beside other windows these fail now and then: they time things, or compare pictures pixel by pixel.
ALONE = (build_files, build_limits, video, gliding, rendering, styles, table_grid, light, build_scenes)


def main() -> int:
    wanted = only_alone_or_only_shared(chosen_scenarios(SCENARIOS), ALONE)
    turns = [
        [s for s in wanted if s in TRACING],
        [s for s in wanted if s not in TRACING + ALONE],
        *([s] for s in wanted if s in ALONE),
    ]
    return run_in_turns(turns, "menu")


if __name__ == "__main__":
    sys.exit(main())
