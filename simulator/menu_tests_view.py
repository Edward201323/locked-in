import math
import re
import shutil
import subprocess
from itertools import combinations

import cv2

from camera import Eye, all_close, camera_in_gripper_axes, check_looks_from, degrees, link_poses, place_around_arm
from menu_state import (
    check_tidy, controls, difference, labels_in_section, menu_says, menu_texts, menu_width_points, number, numbers,
    table_top_cm,
)
from menu_steps import (
    ADD_BOX, ARM_LABELS, FOCUS_SCENE_NAME, GRID_LABEL, HOME_PAGE_LABELS, LIGHT_LABELS, NEW_WORLD,
    OPEN_REAL_ARM_SECTION, PHYSICS_BAR_LABELS, PICK_ARM, REAL_ARM_LABELS, RECORDINGS_SECTION_LABELS, RECORDING_LABELS, SETTINGS_PAGE_LABELS,
    STYLE_LABELS, VIEW_PAGE_LABELS, WAIT_FOR_ARM_SCRIPT, WAIT_FOR_CAMERA, WAIT_UNTIL_ARM_ARRIVES,
    WAIT_UNTIL_BALL_LET_GO, labels_with_rail, open_world, play_recording, save_as, type_in,
)
from pictures import below_frame_rate, highlighted_labels, png_pixels, png_size
from simulator_run import HERE, SIMULATOR, STUDIO_STYLE, make_folder, simulate, wave_samples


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
        "click-on Settings", "wait 0.1", "state settings_page", "click-on View",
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
    check.equal(
        "... and the settings'",
        run["settings_page"]["controls"],
        labels_with_rail(PHYSICS_BAR_LABELS + "|" + SETTINGS_PAGE_LABELS),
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
        ("T", "Try that place in 100 wrong worlds"),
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
        "reaching": "0 3.5 0 73.2 0 0.35",
        "rolled": "0 3.5 0 73.2 45 0.35",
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
    closed = check_fk.link_poses([0, 0, 0, 0, 0, 0])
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
        "the ball shows from the wrist as from the free view",
        (run["slid"]["ik_shown"], run["ball_again"]["ik_shown"]),
        ("1", "1"),
    )

    run = simulate(folder, port, [
        "wait 0.4", *open_world("from the wrist"), WAIT_FOR_CAMERA, "state opened",
        *OPEN_REAL_ARM_SECTION, "key 5", "click-on Follow live arm", WAIT_FOR_ARM_SCRIPT, "wait 0.3", "state live",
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
        row = words[words.index("Camera") + 1:words.index("Light")]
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


def is_orange(red: int, green: int, blue: int) -> bool: return red > 1.25 * green and green > 1.25 * blue


def ball_in_view(picture, state: dict) -> bool:
    (x, y), (_, height, rows) = numbers(state, "ik_ball_at"), png_pixels(picture)
    scale = height / numbers(state, "window")[1]
    return is_orange(*rows[int(y * scale)][3 * int(x * scale):][:3])


def frames_with_ball(video, state: dict) -> tuple:
    (x, y), film, seen = numbers(state, "ik_ball_at"), cv2.VideoCapture(str(video)), []
    while (frame := film.read())[0]:
        scale = frame[1].shape[0] / numbers(state, "window")[1]
        blue, green, red = (int(part) for part in frame[1][int(y * scale), int(x * scale)])
        seen.append(is_orange(red, green, blue))
    return sum(seen), len(seen)


def ball_from_the_wrist(check, root, port):
    ways = {
        "nothing picked": ["click-on Workspace"],
        "the arm picked": PICK_ARM,
        "the page View": ["click-on View"],
        "physics on": [*PICK_ARM, "click-on Play physics", "wait-for physics playing 20", "wait 1"],
        "the arm on its way": ["slide Elbow 0.7", "wait 0.4"],
    }
    folder = make_folder(root, "wrist-ball", {})
    steps = ["wait 0.4"]
    for name, way in ways.items():
        steps += [*way, "wait 0.1", "key 1", WAIT_FOR_CAMERA, f"state {name}, free", "key 5", "wait 0.2", f"state {name}, wrist"]
    run = simulate(folder, port, [
        *steps, "click-on Reset", "wait 0.1", "pose 0 0 0 70 0 0.9", "wait 0.3", "state open", "shot open",
        "key p", "wait 0.5", "key P", "wait 0.5", "state after_pictures",
        "key v", "wait 0.5", "state filming", "key v", "wait 0.6", "state filmed",
        "dragball 60 -40", "wait 0.3", WAIT_UNTIL_BALL_LET_GO, *WAIT_UNTIL_ARM_ARRIVES, "state pulled",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name in ways:
        free, wrist = run[f"{name}, free"], run[f"{name}, wrist"]
        check(
            f"{name}: the ball shows from the wrist if it shows from the free view",
            (free["from_wrist"], wrist["from_wrist"]) == ("0", "1") and free["ik_shown"] == wrist["ik_shown"],
            (free["ik_shown"], wrist["ik_shown"]),
        )
    check.equal(
        "... which is so while the arm is in use",
        [run[f"{name}, wrist"]["ik_shown"] for name in ways],
        ["0", "1", "0", "1", "1"],
    )
    state = run["open"]
    check("the ball can be seen between the fingers", ball_in_view(folder / "open.png", state), state["ik_ball_at"])
    x, y = numbers(state, "ik_ball_at")
    check("... inside the picture", 0 < x < number(state, "view_width") and 0 < y < numbers(state, "window")[1], (x, y))
    pictures = sorted((folder / "shots").glob("*.png"))
    check("P and Shift-P saved two pictures", len(pictures) == 2, pictures)
    for picture in pictures:
        check(f"... without the ball, {png_size(picture)}", not ball_in_view(picture, state), picture)
    check.equal(
        "it is back in the view after that, and away while a video is made",
        [run[name]["ik_shown"] for name in ("after_pictures", "filming", "filmed")],
        ["1", "0", "1"],
    )
    videos = sorted((folder / "videos").glob("*.mp4"))
    with_ball, frames = frames_with_ball(videos[0], state) if videos else (0, 0)
    check("no picture of the saved video has the ball", len(videos) == 1 and frames > 10 and with_ball == 0, (with_ball, frames))
    check(
        "the mouse can't drag it from there, as the camera would go along",
        run["pulled"]["ik_grabbed"] == "0" and run["pulled"]["slider_goal"] == state["slider_goal"],
        (state["slider_goal"], run["pulled"]["slider_goal"]),
    )


def rendering(check, root, port):
    folder = make_folder(root, "rendering", {"wave": wave_samples(4)})

    def picture(name, *pose, view=(-55, 17), camera=None):
        path = folder / f"{name}.png"
        done = subprocess.run([
            str(SIMULATOR),
            *STUDIO_STYLE,
            "--size",
            "640",
            "400",
            "--pose",
            *[str(v) for v in pose],
            *(["--camera", *map(str, camera)] if camera else ["--view", str(view[0]), str(view[1])]),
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
        across, down = zip(*spots)
        return len(spots), (min(across), min(down), max(across), max(down))

    up = (0, 0, 0, 0, 0, 0.5)
    first, second = picture("first", *up), picture("second", *up)
    width, height, rows = first
    check(
        "the same pose from the same place is drawn exactly the same, every pixel",
        differing(first, second)[0] == 0,
        differing(first, second),
    )

    screw = picture("screw", *up, camera=(0.05, -0.35, 0.12, 0.0645, 0, 0.121, 1.5))

    def change_to_next_pixel(across, down):
        green = [row[3 * across[0] + 1:3 * across[1] + 1:3] for row in screw[2][down[0]:down[1]]]
        steps = [abs(a - b) for row in green for a, b in zip(row, row[1:])]
        return sum(steps) / len(steps)

    on_plastic, on_screw = change_to_next_pixel((32, 160), (50, 300)), change_to_next_pixel((275, 400), (115, 150))
    check(
        "from close up, the plastic of the arm shows its print lines, and the metal head of a screw does not get them",
        on_plastic > 4 and on_screw < 14,
        (on_plastic, on_screw),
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
        "the bottom is the table in front: warm like wood",
        near[0] - near[2] > 40,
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
        "... and is darker than the paper it stands on, which is white",
        paper[0] - lit[0] > 20 and max(map(abs, paper[1:])) < 8,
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
    steps = ["click-on Settings", "wait 0.4", "state start", *settle, "key p", "wait 0.4"]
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


def grid_on_plastic(check, root, port):
    folder = make_folder(root, "grid_on_plastic", {})
    (folder / "scenes" / "cube").mkdir(parents=True)
    (folder / "scenes" / "cube" / "scene.xml").write_text(
        '''<scene version="3" floor="-0.03" gravity="9.8">
<view x="0.23" y="-0.36" z="0.07" heading="90" pitch="0" table_grid="false"/>
<part name="box-1" shape="box" x="0.2" y="-0.2" up="0" turn_x="0" turn_y="0" turn_z="0" width="0.2" depth="0.2"
 height="0.2" keep_proportions="false" painted="true" hue="0.1" strength="0.03" brightness="0.95" anchored="true"
 density="620" friction="0.4" bounce="0.3" look="Plastic" grid="true"/>
</scene>
''')
    run = simulate(folder, port, [
        "wait 0.4", "click-on World", "wait 0.1", "click-on cube", "click-on Open", "wait 0.6",
        "wait-for scene_busy 0 20", "wait 0.8", "shot cube", "wait 0.3", "quit",
    ], [*STUDIO_STYLE, "--size", 1208, 800])
    check.ran_clean(run)
    rows = [row[3 * 60 + 1:3 * 740 + 1:3] for row in png_pixels(folder / "cube.png")[2][150:600]]
    inked = sum(level < 115 for row in rows for level in row) / sum(len(row) for row in rows)
    check(
        "the grid on a plastic cube is thin lines of ink, also on a side that lies on one of its planes",
        0.01 < inked < 0.1,
        inked,
    )


def table_grid(check, root, port):
    folder = make_folder(root, "table_grid", {"wave": wave_samples(4)})
    on = lambda state: state["table_grid"] == "1"
    run = simulate(folder, port, [
        "click-on View", "wait 0.3", "state start",
        "key g", "state key_on",
        "key g", "state key_off",
        "click-on Home", "click-on table", "wait 0.1", f"click-on {GRID_LABEL}", "state switch_on",
        "click-on Settings", "wait 0.1", "state studio", "shot studio", "wait 0.2", "click-on Traced", "wait 0.3", "state traced",
        "shot traced", "wait 0.2", "key g", "state traced_key",
        "click-on Home", f"click-on {GRID_LABEL}", "state traced_switch",
        "click-on Settings", "click-on Studio", "wait 0.3", "state back",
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
        on(run["traced"]) and controls(run["traced"]) == controls(run["studio"]),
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
        menus.append([row[left:] for row in rows[height * 345 // 800:]])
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
            all(y > 0.28 * height for _, y in changed),
            min(y for _, y in changed) / height,
        )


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

    def apart(a, b):
        some_of_a, some_of_b = ([row[::7] for row in view[name][::7]] for name in (a, b))
        difference = sum(abs(p - q) for one, two in zip(some_of_a, some_of_b) for p, q in zip(one, two))
        return difference / sum(len(row) for row in some_of_a)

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
    for one, two in combinations(presets[1:], 2):
        check(f"{one} and {two} are not the same", apart(one, two) > 5, f"{apart(one, two):.1f} levels apart on average")
    differing = sum(one != two for one, two in zip(view["start"], view["back"]))
    check(
        "back in the Studio light every pixel is as it was",
        run["back"]["light"] == "Studio" and differing == 0,
        f"{differing} rows differ",
    )

    for saved, world in (("Desk lamp", "dim"), ("Room", "in_room")):
        run = simulate(folder, port, [
            "wait 0.3", "click-on View", pick(saved), "state picked",
            "click-on Home", *ADD_BOX, *save_as(world), "state saved",
            "click-on View", pick("Daylight"), "wait 0.1", "state changed",
            *open_world(world), "state opened",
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
            f'light="{saved}"' in (folder / "scenes" / world / "scene.xml").read_text(),
            "",
        )
        check(
            "... so opened it is seen in that",
            (run["changed"]["light"], run["opened"]["scene"], run["opened"]["light"]) == ("Daylight", world, saved),
            (run["opened"]["scene"], run["opened"]["light"]),
        )
        check.equal("... and a new one in the light that is on", run["new"]["light"], saved)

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
