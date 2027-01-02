#!/usr/bin/env python3

import math
import pathlib
import re
import sys

import numpy as np
from scipy.optimize import least_squares

import check_fk
import menu_steps
import simulator_run
from camera import camera_in_gripper_axes
from menu_state import (
    arms_that_follow, check_tidy, controls, difference, largest_difference, menu_texts, menu_width_points, numbers,
)
from menu_steps import (
    DELETE_ARM, OPEN_REAL_ARM_SECTION, PICK_ARM, REAL_ARM_LABELS, SWITCH_MOTORS_ON, TICK_REAL_ARM, UNTICK_REAL_ARM,
    WAIT_FOR_ARM_SCRIPT, WAIT_FOR_ARM_SLIDERS, WAIT_FOR_FILES, WAIT_UNTIL_ARM_ARRIVES, WAIT_UNTIL_ARM_SCRIPT_ENDS,
    WAIT_UNTIL_REAL_ARM_ARRIVES, play_on_real_arm, play_recording, save_as,
)
from pictures import png_pixels
from scene_files import (
    ARM_XML, MATERIALS, TABLE_TOP_METRES, TABLE_XML, moved_parts, open_and_wait, part_xml, places, write_scene,
)
from simulator_run import (
    ELBOW, GRIPPER, LIFT, PAN, ROLL, STAND_IN_SCRIPTS, STREAMER, STUDIO_STYLE, WRIST, chosen_scenarios, make_folder,
    move_recordings_to_world, run_in_turns, simulate, wave_samples,
)
from menu_tests_tables_and_arms import ArmUse, check_arm_stays_while_in_use

FULL_EFFORT_DEGREES = 10
WRIST_IS_TOLD_AT_MOST_DEGREES = 101.2
ARM_BASE_METRES = TABLE_TOP_METRES
OPEN_GRIPPER, SHUT_GRIPPER = 0.35, 0.0
JOINT_FIELDS = ("Shoulder pan", "Shoulder lift", "Elbow", "Wrist flex", "Wrist roll", "Gripper")
REST_DEGREES = [*(math.degrees(turn) for turn in simulator_run.REST_POSE[:5]), simulator_run.REST_POSE[5]]
# These steps come first: they keep whatever follows from moving a real arm.
ON_SCREEN_ONLY = [
    *OPEN_REAL_ARM_SECTION, *UNTICK_REAL_ARM, "state unticked",
    "click-on Real arm", "click-on Workspace", "wait 0.1",
]


def on_screen_only(recording: str) -> list[str]:
    return [*ON_SCREEN_ONLY, *PICK_ARM, *play_recording(recording)]


def pose_reaching(x: float, y: float, up: float, lean: float = 0, gripper: float = OPEN_GRIPPER) -> list[float]:
    def off(turns):
        links = check_fk.link_poses([*turns, -13, gripper])
        tip, ahead = links["gripper_frame_link"][:3, 3], -links["gripper_link"][:3, 2]
        leans = math.degrees(math.atan2(math.hypot(ahead[0], ahead[1]), -ahead[2])) * math.copysign(
            1,
            ahead[0] * x + ahead[1] * y,
        )
        return [*(100 * (tip - np.array([x, y, up]))), 0.05 * (leans - lean)]
    found = least_squares(off, (0, 20, 20, 60))
    assert found.cost < 0.02 and abs(found.x[3]) < WRIST_IS_TOLD_AT_MOST_DEGREES, (x, y, up, lean, found)
    return [*found.x, -13, gripper]


def pose_beside_box(x: float, y: float, side: float, up: float, lean: float = 0) -> list[float]:
    nearer = 1 - (side / 2 + 0.003) / math.hypot(x, y)
    return pose_reaching(x * nearer, y * nearer, up, lean)


def with_gripper(pose: list[float], gripper: float) -> list[float]: return [*pose[:5], gripper]


def samples_through_poses(*keys) -> list:
    now, t, samples = REST_DEGREES, 0.0, [(1000.0, REST_DEGREES)]
    for lasts, pose in keys:
        steps = round(lasts * 100)
        for n in range(1, steps + 1):
            share = (1 - math.cos(math.pi * n / steps)) / 2
            samples.append((1000 + t + n / 100, [a + (b - a) * share for a, b in zip(now, pose)]))
        t, now = t + steps / 100, pose
    return [(at, [*(math.radians(turn) for turn in pose[:5]), pose[5]]) for at, pose in samples]


def set_sliders(state: dict, now: list[float], pose: list[float]) -> list[str]:
    low, high = numbers(state, "slider_low"), numbers(state, "slider_high")
    wanted = [*(math.radians(turn) for turn in pose[:5]), pose[5]]
    order = [k for k in (LIFT, ELBOW, WRIST, PAN, ROLL, GRIPPER) if abs(pose[k] - now[k]) > 1e-9]
    return [
        step
        for k in order
        for step in (
            f"slide {JOINT_FIELDS[k]} {(wanted[k] - low[k]) / (high[k] - low[k])}", *WAIT_UNTIL_ARM_ARRIVES,
        )
    ]


def duration(samples: list) -> float: return samples[-1][0] - samples[0][0]


def pose_in_degrees(state: dict, key: str = "arm_pose") -> list[float]:
    *turns, gripper = numbers(state, key)
    return [*(math.degrees(turn) for turn in turns), gripper]


def motor_loads(state: dict) -> list[float]: return numbers(state, "motor_loads")


def degrees_behind_goal(state: dict, key: str = "led_pose") -> list[float]:
    return [abs(a - b) for a, b in zip(pose_in_degrees(state)[:5], pose_in_degrees(state, key)[:5])]


def box_xml(name, size, at, grams=None, friction=0.4, **more) -> str:
    text = part_xml(name, "box", size, (*at, ARM_BASE_METRES), **more)
    if grams is None: return text
    kinds = MATERIALS[more.get("material", "Plastic")]
    density = grams / 1000 / (size[0] * size[1] * size[2])
    return text.replace(f'density="{kinds[0]}" friction="{kinds[1]}"', f'density="{density!r}" friction="{friction}"')


def is_text_red(state: dict, picture: pathlib.Path, text) -> bool:
    wide, _, rows = png_pixels(picture)
    scale = wide / numbers(state, "window")[0]
    return any(
        rows[y][3 * x] > 220 and rows[y][3 * x + 1] < 140
        for y in range(int(text.top * scale), int(text.bottom * scale))
        for x in range(int(text.left * scale), int(text.right * scale))
    )


def sags_and_is_put_back(check, root, port):
    folder = make_folder(root, "sliders", {})
    write_scene(folder, "post", [
        part_xml("post", "box", (0.04, 0.04, 0.3), (0.2, 0.12, ARM_BASE_METRES), anchored=True)
    ])
    run = simulate(folder, port, [
        *ON_SCREEN_ONLY, *open_and_wait("post"), *PICK_ARM, "wait 0.1", "state start",
        "click-on Play physics", "wait 0.1", "slide Shoulder lift 0.4", "slide Elbow 0.5", "slide Wrist flex 0.7",
        *WAIT_UNTIL_ARM_ARRIVES, "wait 1", "state held",
        "wait 0.5", "state held_later",
        "key 5", "wait 0.8", "state wrist_on",
        "click-on Reset", "wait 0.2", "state wrist_off",
        "key 3", "wait 0.8", "state off",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("the real arm is out of it from the start", run["unticked"]["edit_real_arm"], "0")
    held, off = run["held"], run["off"]
    check(
        "the sliders move it to where they are, but for what it sags",
        max(degrees_behind_goal(held, "slider_goal")) < FULL_EFFORT_DEGREES,
        degrees_behind_goal(held, "slider_goal"),
    )
    check(
        "... which the shoulder and the elbow do",
        min(degrees_behind_goal(held)[LIFT], degrees_behind_goal(held)[ELBOW]) > 0.3,
        degrees_behind_goal(held),
    )
    check(
        "what the sliders ask for is not touched by that",
        largest_difference(numbers(held, "slider_goal"), numbers(held, "led_pose")) < 1e-9,
        (held["slider_goal"], held["led_pose"]),
    )
    check(
        "it stands still, to the last digit",
        run["held_later"]["arm_pose"] == held["arm_pose"],
        (held["arm_pose"], run["held_later"]["arm_pose"]),
    )
    check(
        "each motor's load goes with how far it is behind",
        all(
            abs(load - 100 * gap / FULL_EFFORT_DEGREES) < 1
            for load, gap in zip(motor_loads(held), degrees_behind_goal(held))
        ),
        (motor_loads(held), degrees_behind_goal(held)),
    )
    words = [text.words for text in menu_texts(held)]
    check(
        "beside the sliders stand the loads",
        all(f"{round(load)} %" in words for load in motor_loads(held)),
        (motor_loads(held), words),
    )
    check(
        "after Reset it is where it stood before Play, to the last digit",
        (
            run["wrist_off"]["physics"] == "off"
            and off["arm_pose"] == run["start"]["arm_pose"]
            and off["slider_goal"] == run["start"]["slider_goal"]
        ),
        (off["arm_pose"], run["start"]["arm_pose"]),
    )
    check(
        "... and there are no loads",
        off["motor_loads"] == "" and not any(text.words.endswith(" %") for text in menu_texts(off)),
        off["motor_loads"],
    )
    on, without = (camera_in_gripper_axes(run[name]) for name in ("wrist_on", "wrist_off"))
    check(
        "the camera on the wrist sits on the gripper where physics has it, as it does without",
        max(np.abs(a - b).max() for a, b in zip(on, without)) < 1e-5,
        (on, without),
    )
    check(
        "... which is somewhere else",
        math.dist(numbers(run["wrist_on"], "eye"), numbers(run["wrist_off"], "eye")) > 0.003,
        (run["wrist_on"]["eye"], run["wrist_off"]["eye"]),
    )


def shows_who_cannot(check, root, port):
    for size in ((400, 300), (900, 600), (1280, 800)):
        folder = make_folder(root, f"blocked-{size[0]}", {})
        write_scene(folder, "post", [
            part_xml("post", "box", (0.04, 0.04, 0.3), (0.2, 0.12, ARM_BASE_METRES), anchored=True)
        ])
        run = simulate(folder, port, [
            *ON_SCREEN_ONLY, *open_and_wait("post"), *PICK_ARM, "click-on Play physics", "wait 0.1",
            "slide Shoulder lift 0.4", "slide Elbow 0.5", "slide Wrist flex 0.7",
            *WAIT_UNTIL_ARM_ARRIVES, "state free", "slide Shoulder pan 0.2", *WAIT_UNTIL_ARM_ARRIVES,
            *([f"wheel {size[0] - menu_width_points(size[0]) + 6} 200 -16", "wait 0.1"] if size[0] < 900 else []),
            "state blocked",
            "shot blocked", "quit",
        ], STUDIO_STYLE + ["--size", *size])
        check.ran_clean(run)
        what, blocked = f"{size[0]} x {size[1]}", run["blocked"]
        check(
            f"{what}: the post stops it, and its pan motor does all it can",
            degrees_behind_goal(blocked)[PAN] > 20 and motor_loads(blocked)[PAN] > 99.5,
            (degrees_behind_goal(blocked), motor_loads(blocked)),
        )
        check(
            f"{what}: the sliders know nothing of that",
            abs(pose_in_degrees(blocked, "led_pose")[PAN] - pose_in_degrees(blocked, "slider_goal")[PAN]) < 0.01,
            (blocked["led_pose"], blocked["slider_goal"]),
        )
        full = [text for text in menu_texts(blocked) if text.words == "100 %"]
        check(
            f"{what}: its load is written in red",
            len(full) == 1 and is_text_red(blocked, folder / "blocked.png", full[0]),
            full,
        )
        of_rows = re.compile(r"Shoulder .*|Elbow|Wrist flex|Wrist roll|Gripper|-?\d+°|\d+ ?%")
        check_tidy(
            check,
            f"{what}: blocked",
            dict(
                blocked,
                texts="|".join(
                    words
                    for words in blocked["texts"].split("|")
                    if of_rows.fullmatch(words.split(" ", 4)[-1])
                ),
            ),
        )


def pushes_and_is_stopped(check, root, port):
    away, across = pose_reaching(0.24, 0.0, 0.015), pose_reaching(0.24, 0.0, 0.015)
    away[0], across[0] = 30, -30
    raised = [30, -40, 60, 40, -13, 0.1]
    sweep = samples_through_poses(
        (1.5, raised),
        (1.5, with_gripper(away, 0.1)),
        (3, with_gripper(across, 0.1)),
        (4, with_gripper(across, 0.1)),
    )
    for anchored in (False, True):
        folder = make_folder(root, f"push-{anchored}", {"sweep": sweep})
        write_scene(folder, "box", [box_xml("box", (0.04, 0.04, 0.05), (0.24, 0.0), 50, anchored=anchored)])
        move_recordings_to_world(folder, "box")
        run = simulate(folder, port, [
            *open_and_wait("box"), *on_screen_only("sweep"), "state start",
            "click-on Play physics", f"wait {duration(sweep) - 2}", "state swept",
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        start, swept = places(run["start"])["box"], places(run["swept"])["box"]
        gap, load = degrees_behind_goal(run["swept"])[PAN], motor_loads(run["swept"])[PAN]
        if anchored:
            check.equal("the anchored box has not moved", swept, start)
            check("... and stopped the arm, whose motor does all it can", gap > 15 and load > 99.5, (gap, load))
        else:
            check("it pushed the box along", swept.y - start.y > 0.05, (start, swept))
            check(
                "... on the table",
                abs(swept.z - start.z) < 0.001 and swept.lean_degrees() < 1,
                (swept, swept.lean_degrees()),
            )
            check("... and got to where it was going", gap < 1 and load < 40, (gap, load))


def grips_and_lets_slip(check, root, port):
    at, side, slippery = (0.24, 0.0), 0.03, 0.008
    low, high = pose_beside_box(*at, side, 0.012), pose_beside_box(*at, side, 0.075, 10)
    lift = samples_through_poses(
        (2, high),
        (1.2, low),
        (0.3, low),
        (1, with_gripper(low, SHUT_GRIPPER)),
        (0.4, with_gripper(low, SHUT_GRIPPER)),
        (1.5, with_gripper(high, SHUT_GRIPPER)),
        (13, with_gripper(high, SHUT_GRIPPER)),
    )
    light_enough, too_heavy = 20, 300
    for grams in (light_enough, too_heavy):
        folder = make_folder(root, f"grip-{grams}", {"lift": lift})
        write_scene(folder, "box", [box_xml("box", (side,) * 3, at, grams, slippery)])
        move_recordings_to_world(folder, "box")
        run = simulate(folder, port, [
            *open_and_wait("box"), *on_screen_only("lift"), "state start",
            "click-on Play physics", "wait 6.9", "state lifted",
            "shot lifted", "wait 10", "state later",
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        start, lifted, later = (places(run[name])["box"] for name in ("start", "lifted", "later"))
        if grams == 20:
            check("the light box is lifted", lifted.z - start.z > 0.04, (start, lifted))
            check(
                "... and held for 10 s",
                difference(run["lifted"], run["later"], "physics_seconds") > 9.9 and later.distance_to(lifted) < 0.001,
                (lifted, later),
            )
            check(
                "the gripper needs all it has for that",
                motor_loads(run["lifted"])[GRIPPER] > 99.5,
                motor_loads(run["lifted"]),
            )
            low, high = (with_gripper(pose, 0.6) for pose in (low, high))
            by_hand = simulate(folder, port, [
                *open_and_wait("box"), *ON_SCREEN_ONLY, "click-on View", "wait 0.1", "click-on Show touches",
                "wait 0.1", "click-on Home", "wait 0.1", *PICK_ARM, "click-on Play physics", "wait 0.1",
                *set_sliders(run["start"], REST_DEGREES, high), *set_sliders(run["start"], high, low),
                "state around_it",
                "slide Gripper 0", *WAIT_UNTIL_ARM_ARRIVES, "wait 1", "state shut",
                "click-on View", "wait 0.1", "click-on Show touches", "wait 0.1", "click-on Home", "wait 0.2",
                "state row",
                "shot row", "wait 0.2", "quit",
            ], STUDIO_STYLE)
            check.ran_clean(by_hand)
            around, shut = by_hand["around_it"], by_hand["shut"]
            check(
                "led there by the sliders it stands around the box",
                largest_difference(pose_in_degrees(around)[:5], low) < 2,
                (pose_in_degrees(around), low),
            )
            check(
                "... with its fingers open",
                abs(pose_in_degrees(around)[GRIPPER] - low[GRIPPER]) < 0.02,
                (pose_in_degrees(around)[GRIPPER], low[GRIPPER]),
            )
            check(
                "... and grips it with all it has",
                (
                    motor_loads(shut)[GRIPPER] > 99.5
                    and 0.05 < pose_in_degrees(shut)[GRIPPER] < OPEN_GRIPPER - 0.02
                ),
                (motor_loads(shut), pose_in_degrees(shut)),
            )
            on_box = {
                name: [touch for touch in state["touches"].split("|") if touch.startswith(("box+SO-101", "SO-101+box"))]
                for name, state in (("around", around), ("shut", shut))
            }
            check(
                "... which its fingers touch only then",
                (
                    not on_box["around"]
                    and len(on_box["shut"]) >= 1
                    and sum(float(touch.split(":")[2]) for touch in on_box["shut"]) > 1
                ),
                (around["touches"], shut["touches"]),
            )
            row = {text.top for text in menu_texts(by_hand["row"]) if text.words == "Gripper"}
            full = [text for text in menu_texts(by_hand["row"]) if text.words == "100 %" and text.top in row]
            check(
                "... and beside its slider that is as it should be and not red",
                len(full) == 1 and not is_text_red(by_hand["row"], folder / "row.png", full[0]),
                full,
            )
        else:
            check("the heavy one slips out and stays on the table", later.z - start.z < 0.005, (start, lifted, later))
            check(
                "... though the gripper went up",
                pose_in_degrees(run["later"])[LIFT] < low[LIFT] - 5,
                pose_in_degrees(run["later"]),
            )


def follows_the_real_arm(check, root, port):
    folder = make_folder(root, "live", {})
    write_scene(folder, "wall", [part_xml("wall", "box", (0.02, 0.1, 0.25), (0.3, 0.0, 0.2), anchored=True)])
    run = simulate(folder, port, [
        *ON_SCREEN_ONLY, *open_and_wait("wall"), "click-on Play physics", "wait 0.1", *OPEN_REAL_ARM_SECTION,
        "click-on Follow live arm", WAIT_FOR_ARM_SCRIPT, "wait 2.5",
        *(step for n in range(8) for step in ("wait 0.4", f"state live_{n}")), "click-on Pause physics", "wait 0.1",
        "state paused",
        "wait 0.5", "state paused_later",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    states = [run[f"live_{n}"] for n in range(8)]
    off = [degrees_behind_goal(state, "last_sample")[ELBOW] for state in states]
    elbow_degrees_per_second = 40
    check(
        "it goes with the real arm, a thirtieth of a second later",
        max(off) < elbow_degrees_per_second / 30 + 0.7,
        off,
    )
    check(
        "... which moves",
        max(pose_in_degrees(state)[ELBOW] for state in states) - min(
            pose_in_degrees(state)[ELBOW]
            for state in states
        ) > 20,
        [pose_in_degrees(state)[ELBOW] for state in states],
    )
    check(
        "the other joints are just where they are measured",
        max(
            gap
            for state in states
            for joint, gap in enumerate(degrees_behind_goal(state, "last_sample"))
            if joint != ELBOW
        ) < 1e-4,
        degrees_behind_goal(states[0], "last_sample"),
    )
    check("no motor is worked out", all(state["motor_loads"] == "" for state in states), states[0]["motor_loads"])
    paused, later = run["paused"], run["paused_later"]
    check(
        "while physics is paused it goes on as measured",
        (
            max(degrees_behind_goal(later, "last_sample")) < 1e-3
            and pose_in_degrees(later)[ELBOW] != pose_in_degrees(paused)[ELBOW]
        ),
        (paused["arm_pose"], later["arm_pose"], later["last_sample"]),
    )


PRETEND_SERVOS = """
import argparse, os, pathlib, select, sys, time
sys.path.insert(0, {streamer!r})
import play_on_arm as P
import drive_arm as D
import test_play_on_arm as T
from stream_angles import load_session

here = pathlib.Path(__file__).resolve().parent
heard, sent = open(here / "heard.log", "ab", 0), open(here / "sent.log", "a", 1)

class Clock(T.Clock):
    home_by = float("inf")
    def sleep(self, seconds):
        time.sleep(seconds)
        super().sleep(seconds)
        if self.t > self.home_by:
            (here / "not home in time.txt").write_text(f"{{self.t - self.home_by:.1f}} s late on its own clock")
            os._exit(3)

class Servos(T.FakeBus):
    def write(self, name, joint, value, **how):
        print(name, joint, value, file=sent)
        super().write(name, joint, value, **how)
    def sync_write(self, name, values, **how):
        print(name, *values.items(), file=sent)
        super().sync_write(name, values, **how)
    def enable_torque(self, **how):
        print("torque on", file=sent)
        super().enable_torque(**how)
    def disable_torque(self, joint, **how):
        print("torque off", joint, file=sent)
        super().disable_torque(joint, **how)

read = os.read
def listen(file, most):
    data = read(file, most)
    heard.write(data)
    if b"q" in data: clock.home_by = min(clock.home_by, clock.t + 30)
    return data
os.read = listen

parser = argparse.ArgumentParser()
parser.add_argument("session", nargs="?")
parser.add_argument("--udp-port", type=int)
parser.add_argument("--from-anywhere", action="store_true")
args = parser.parse_args()
sys.stdout, sys.stderr = P.NeverFailingOutput(sys.stdout), P.NeverFailingOutput(sys.stderr)
P.REPORT_PROGRESS = True
P.time = clock = Clock()
servos = Servos(clock, T.REST)
if args.session:
    P.RECORDINGS = here / "recordings"
    samples = load_session(P.recording_file(args.session))
    clock.home_by = samples[-1][0] - samples[0][0] + 28
    code = P.play(servos, T.CAL, samples, 1, args.udp_port, args.from_anywhere)
else:
    code = D.drive(servos, T.CAL, D.Goals(), args.udp_port)
while select.select([sys.stdin], [], [], 0)[0] and os.read(sys.stdin.fileno(), 4096): pass
sys.exit(code)
"""


def the_arm_is_sent_the_same(check, root, port):
    tips_over = [
        "slide Shoulder lift 0.97", "slide Elbow 0.27", "slide Wrist flex 0.45", *WAIT_UNTIL_ARM_ARRIVES,
        "wait 1", "click-on Back to rest",
        "wait 0.3", "wait-for chosen_moving 0 20",
    ]

    stretched = ["pose 0 0 0 0 0 0", "wait 0.1"]

    def told(name, physics, steps, loose=False, first=()):
        folder = make_folder(root, f"{name}-{physics}-{loose}-{len(first)}", {"wave": wave_samples(5)})
        for script in ("drive_arm.py", "play_on_arm.py"):
            (folder / "streamer" / script).write_text(
                f"#!{sys.executable}\n"
                + PRETEND_SERVOS.format(streamer=str(STREAMER))
            )
        write_scene(
            folder,
            "full",
            [
                *(
                    box_xml(f"tower-{n}", (0.03,) * 3, (0.2, 0.1)).replace(
                        f'up="{ARM_BASE_METRES!r}"',
                        f'up="{ARM_BASE_METRES + 0.03 * n!r}"',
                    )
                    for n in range(5)
                ),
                box_xml("under it", (0.05,) * 3, (0.12, 0.0)),
                part_xml("in the way", "box", (0.04, 0.04, 0.3), (0.2, -0.1, ARM_BASE_METRES), anchored=True),
            ],
            usual=(ARM_XML.replace("/>", ' anchored="false"/>') if loose else ARM_XML, TABLE_XML),
        )
        move_recordings_to_world(folder, "full")
        run = simulate(folder, port, [
            *open_and_wait("full"), "state placed",
            *PICK_ARM, *(["click-on Play physics", "wait 0.2"] if physics else []), *(tips_over if loose else []),
            *first, "state start",
            *steps(physics), "quit",
        ], STUDIO_STYLE, timeout=200)
        check.ran_clean(run)
        placed, start, end = (places(run[state])["SO-101"] for state in ("placed", "start", "end"))
        if loose: check(f"{name}: the loose arm had fallen over", start.lean_degrees() > 45, start.lean_degrees())
        check(
            f"{name}: the arm on screen stood where it was placed, to the last digit"
            + (", though it is loose" if loose else ""),
            end == placed,
            (placed, end),
        )
        check(f"{name}: the motors were on at the end", run["end"]["motors_on"] == "1", run["end"]["source"])
        check(
            f"{name}: physics was " + ("on, and the arm pushed things about" if physics else "off"),
            bool(moved_parts(run["start"], run["end"])) == physics == (run["end"]["physics"] != "off"),
            run["end"]["places"],
        )
        return run, *((folder / "streamer" / log).read_bytes() for log in ("heard.log", "sent.log"))

    pause = lambda physics: [
        "click-on Pause physics", "wait 0.3", "click-on Step", "click-on Play physics",
    ] if physics else ["wait 0.3"]
    slides = [
        ("Elbow", 0.3),
        ("Shoulder lift", 0.55),
        ("Shoulder pan", 0.2),
        ("Wrist flex", 0.8),
        ("Gripper", 0.05),
        ("Shoulder pan", 0.8),
    ]
    drive = lambda physics: [
        *SWITCH_MOTORS_ON, "wait 0.5",
        *(
            step
            for n, (name, to) in enumerate(slides)
            for step in (f"slide {name} {to}", *WAIT_UNTIL_REAL_ARM_ARRIVES, f"state slid_{n}", *(pause(physics) if n == 2 else []))
        ),
        "state end",
        "click-on Stop: back to rest", WAIT_UNTIL_ARM_SCRIPT_ENDS,
    ]
    on_arm = lambda physics: [
        *(["click-on Reset", "wait 0.2"] if physics else []), *play_on_real_arm("wave"),
        *(["wait 0.1", "tick Physics", "click-on Play physics"] if physics else []), WAIT_FOR_ARM_SCRIPT,
        "wait 3", "state end",
        WAIT_UNTIL_ARM_SCRIPT_ENDS,
    ]

    def once(log):
        lines = log.split(b"\n")
        return b"\n".join(line for line, before in zip(lines, [None, *lines]) if line != before)

    without, heard, sent = told("sliders", False, drive)
    with_it, heard_on, sent_on = told("sliders", True, drive)
    with_loose, heard_loose, sent_loose = told("sliders", True, drive, loose=True)
    before, heard_before, sent_before = told("sliders", False, drive, first=stretched)
    check(
        "sliders: the script was told a pose for each slide, and to finish",
        heard.count(b"\n") == len(slides) + 1 and heard.endswith(b"q\n"),
        heard,
    )
    check("sliders: with physics on it was told the same, byte for byte", heard_on == heard, (heard, heard_on))
    check("sliders: ... and with a loose arm on screen", heard_loose == heard, (heard, heard_loose))
    check(
        "sliders: ... and with one that did not begin folded",
        heard_before == heard and math.dist(pose_in_degrees(before["start"]), pose_in_degrees(without["start"])) > 50,
        (heard, heard_before),
    )
    def still_to_go(state):
        asked = [
            min(max(goal, low), high)
            for goal, low, high in zip(*(numbers(state, key) for key in ("slider_goal", "slider_low", "slider_high")))
        ]
        return max(math.degrees(abs(a - b)) for a, b in zip(asked[:5], numbers(state, "last_sample")))
    left = [still_to_go(run[f"slid_{n}"]) for run in (without, with_it, with_loose, before) for n in range(len(slides))]
    check("sliders: each slide had arrived before the next", max(left) < 0.2, left)
    check(
        "sliders: the motors were sent many goals",
        once(sent).count(b"Goal_Position") > 300,
        once(sent).count(b"Goal_Position"),
    )
    check(
        "sliders: with physics on they were sent the same, byte for byte",
        once(sent_on) == once(sent),
        (len(once(sent)), len(once(sent_on))),
    )
    check(
        "sliders: ... and with a loose arm on screen",
        once(sent_loose) == once(sent),
        (len(once(sent)), len(once(sent_loose))),
    )
    check(
        "sliders: ... and with one that did not begin folded",
        once(sent_before) == once(sent),
        (len(once(sent)), len(once(sent_before))),
    )
    check(
        "sliders: the arm on screen was where it was measured, with physics on too",
        (
            max(degrees_behind_goal(with_it["end"], "last_sample")) < 0.01
            and with_it["end"]["last_sample"] == without["end"]["last_sample"]
        ),
        (with_it["end"]["arm_pose"], without["end"]["last_sample"]),
    )

    _, heard, sent = told("recording", False, on_arm)
    _, heard_on, sent_on = told("recording", True, on_arm)
    _, heard_loose, sent_loose = told("recording", True, on_arm, loose=True)
    _, heard_before, sent_before = told("recording", False, on_arm, first=stretched)
    check(
        "recording: the motors were sent many goals",
        sent.count(b"Goal_Position") > 300,
        sent.count(b"Goal_Position"),
    )
    check(
        "recording: with physics on all was the same, byte for byte",
        (heard_on, sent_on) == (heard, sent),
        (len(heard), len(heard_on), len(sent), len(sent_on)),
    )
    check(
        "recording: ... and with a loose arm on screen",
        (heard_loose, sent_loose) == (heard, sent),
        (len(heard), len(heard_loose), len(sent), len(sent_loose)),
    )
    check(
        "recording: ... and with one that did not begin folded",
        (heard_before, sent_before) == (heard, sent),
        (len(heard), len(heard_before), len(sent), len(sent_before)),
    )


def the_ball_sends_the_goal(check, root, port):
    folder = make_folder(root, "ball-goal", {})
    body = PRETEND_SERVOS.format(streamer=str(STREAMER))
    stays = (
        "first = []\n"
        "as_it_is = P.format_sample\n"
        "def at_rest(seq, t, values):\n"
        "    first.append(values)\n"
        "    return as_it_is(seq, t, first[0])\n"
        "P.format_sample = at_rest\n"
    )
    assert body.count("parser = argparse") == 1
    (folder / "streamer" / "drive_arm.py").write_text(
        f"#!{sys.executable}\n"
        + body.replace("parser = argparse", stays + "parser = argparse")
    )
    run = simulate(folder, port, [
        "wait 0.3", *PICK_ARM, "click-on Play physics", "wait 0.2", *SWITCH_MOTORS_ON,
        "wait 3", "dragball -40 -110", "state first",
        "state early",
        "wait 0.3", "state held",
        "wait 3", "state there",
        "click-on Stop: back to rest", WAIT_UNTIL_ARM_SCRIPT_ENDS, "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    there, shown = run["there"], numbers(run["there"], "arm_pose")
    apart = lambda one, other: largest_difference(one, other)
    told = [
        [float(word) for word in line.split()]
        for line in (folder / "streamer" / "heard.log").read_text().splitlines()
        if line != "q"
    ]
    check("ball: each time it was told all six", len(told) > 10 and all(len(one) == 6 for one in told), told[:2])
    for name in ("first", "early", "held"):
        state, goal = run[name], numbers(run[name], "slider_goal")
        check.equal(
            f"ball, {name}: physics is on, and the ball leads the real arm",
            (state["physics"], state["source"], state["ik_grabbed"]),
            ("playing", "Edit", "1"),
        )
        check(
            f"ball, {name}: the arm on screen still rests, away from the goal",
            apart(numbers(state, "arm_pose"), shown) < 1e-3 and apart(goal, shown) > 0.03,
            (state["arm_pose"], goal),
        )
        check(
            f"ball, {name}: ... and the goal is what the script is told",
            any(apart(one, goal) < 1e-4 for one in told),
            (goal, len(told)),
        )
    nearest = min((apart(one, shown) for one in told[2:]), default=0)
    check("ball: never is it told where the arm on screen is", nearest > 0.005, (nearest, told[:4], shown))
    check(
        "ball: the last pose the script was told is the goal",
        bool(told) and apart(told[-1], numbers(there, "slider_goal")) < 1e-4,
        (told[-1:], there["slider_goal"]),
    )


def a_recording_is_saved_the_same(check, root, port):
    folder = make_folder(root, "record", {})
    write_scene(folder, "post", [
        part_xml("post", "box", (0.04, 0.04, 0.3), (0.2, 0.12, ARM_BASE_METRES), anchored=True)
    ])
    run = simulate(folder, port, [
        *ON_SCREEN_ONLY, *open_and_wait("post"), *PICK_ARM, "click-on Play physics", "wait 0.1",
        "click-on Record the world", "wait 0.1", "slide Shoulder lift 0.4", "slide Elbow 0.5", "slide Wrist flex 0.7",
        *WAIT_UNTIL_ARM_ARRIVES, "slide Shoulder pan 0.2", *WAIT_UNTIL_ARM_ARRIVES, "state blocked",
        "key space", "wait 0.6", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    blocked = run["blocked"]
    check(
        "physics had the arm somewhere else",
        degrees_behind_goal(blocked)[PAN] > 20 and degrees_behind_goal(blocked)[ELBOW] > 0.3,
        degrees_behind_goal(blocked),
    )
    files = list((folder / "scenes" / "post" / "recordings").glob("*.txt"))
    check(
        "one recording was saved, in the folder of the world that is open",
        len(files) == 1 and not run.recordings(),
        files,
    )
    samples = [
        [float(word) for word in line.split()[2:8]]
        for line in files[0].read_text().splitlines()
        if not line.startswith("#")
    ]
    goal = numbers(blocked, "slider_goal")
    check(
        "the recording goes to just where the sliders were",
        min(largest_difference(sample, goal) for sample in samples) < 2e-5,
        goal,
    )
    check("... begins at rest", largest_difference(samples[0], simulator_run.REST_POSE) < 1e-4, samples[0])
    check("... and ends there, where it was stopped", largest_difference(samples[-1], goal) < 2e-5, samples[-1])


def stays_while_its_motors_are_on(check, root, port):
    check_arm_stays_while_in_use(check, root, port, {
        "driven": ArmUse(
            [*SWITCH_MOTORS_ON, "slide Elbow 0.2"],
            "wait 1.5",
            "Stop: back to rest",
            'Press "Stop: back to rest" first.',
            ("button", "key", "undo"),
        ),
        "played on": ArmUse(
            play_on_real_arm(),
            "wait 1.5",
            "Stop: back to rest",
            'Press "Stop: back to rest" first.',
            ("button", "key", "undo"),
        ),
    })


def folder_that_tells(root: pathlib.Path, name: str) -> pathlib.Path:
    folder = make_folder(root, name, {"wave": wave_samples(5)})
    for script in STAND_IN_SCRIPTS:
        file = folder / "streamer" / script
        body = (
            PRETEND_SERVOS.format(streamer=str(STREAMER))
            if script in ("drive_arm.py", "play_on_arm.py")
            else STAND_IN_SCRIPTS[script].format(streamer=str(STREAMER))
        )
        file.write_text(
            f"#!{sys.executable}\n"
            f"with open({str(folder / 'started')!r}, 'a') as started: print({script!r}, file=started)\n"
            + body
        )
    return folder


REACHES_NO_ARM = "would_stop.py"


def all_started(folder: pathlib.Path) -> list[str]:
    return (folder / "started").read_text().split() if (folder / "started").exists() else []


def started(folder: pathlib.Path) -> list[str]:
    return [script for script in all_started(folder) if script != REACHES_NO_ARM]


def without_it_nothing_reaches_the_real_arm(check, root, port):
    logs = lambda folder: [log.name for log in (folder / "streamer").glob("*.log") if log.stat().st_size]
    drive = SWITCH_MOTORS_ON[:-2]
    until_it_is_known = "wait-for looks_for_stop 0 60"
    choose = [*OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, *play_recording("wave"), "wait 0.1", until_it_is_known]
    try_all = [
        "untick Physics", "click-on Play physics", "wait 0.2", "key space", "wait 0.3", "key enter", "wait 0.2",
        "click-on wave", "key space", "key enter", "wait 0.2", "tick Physics", "click-on Play physics", "wait 0.5",
        "click-on Reset", "wait 0.2",
    ]

    folder = folder_that_tells(root, "with the arm")
    run = simulate(folder, port, [
        *drive, "click-on Switch the motors on", WAIT_FOR_ARM_SLIDERS, "slide Elbow 0.4", "wait 0.5",
        "state driven",
        "click-on Stop: back to rest", WAIT_UNTIL_ARM_SCRIPT_ENDS, "click-on Follow live arm", WAIT_FOR_ARM_SCRIPT,
        "click-on Stop following", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "with the arm the same buttons start the scripts and send goals",
        started(folder) == ["drive_arm.py", "stream_angles.py"] and set(logs(folder)) == {"heard.log", "sent.log"},
        (started(folder), logs(folder)),
    )

    ways = {
        "with the box ticked": ([*OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM], try_all),
        "the question before the motors go on": (
            [*drive, "wait 0.1", "state asked", "key delete", "wait 0.1"],
            try_all,
        ),
        "the question before a recording is played on the arm": ([
            *choose, "click-on Play physics", "wait 0.1", "state asked",
            "key delete", "wait 0.1",
        ], try_all),
        "a recording that the arm had, with the box ticked": (choose, try_all),
        "a recording that the arm had, on screen only": ([
            *OPEN_REAL_ARM_SECTION,
            *UNTICK_REAL_ARM,
            *play_recording("wave"),
            "wait 0.1", until_it_is_known,
        ], try_all),
        "a recording of the world": ([*OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM], [
            "click-on Record the world", "wait 0.6", "key space", "wait 0.6", *try_all,
        ]),
        "a scene without it that is opened": ([
            *DELETE_ARM, *save_as("no arm"), "click-on Undo", *drive, "wait 0.1", "state asked",
            "click-on Cancel", "wait 0.1", *menu_steps.GO_TO_WORLD_PAGE, "click-on no arm", "click-on Open",
            "click-on Do not save", "wait 0.1", WAIT_FOR_FILES, "click-on Home", "wait 0.2",
        ], try_all),
    }
    for n, (way, (before, then)) in enumerate(ways.items()):
        folder = folder_that_tells(root, f"way {n}")
        is_opened = "opened" in way
        is_deleted_before = is_opened or way.startswith("the question")
        run = simulate(folder, port, [
            "wait 0.3", *before, *([] if is_deleted_before else DELETE_ARM), "state gone",
            *then, "state tried",
            "wait 0.5", "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        gone, tried = run["gone"], run["tried"]
        check(
            f"{way}: the arm was not there",
            arms_that_follow(gone) == [] and arms_that_follow(tried) == [],
            tried["parts"],
        )
        if "asked" in run.states:
            check(
                f"{way}: ... and the question had been asked",
                "Switch the motors on" in run["asked"]["controls"],
                run["asked"]["controls"],
            )
        check(
            f"{way}: ... and no button that needs the real one",
            (
                not set(REAL_ARM_LABELS.split("|")) & set(controls(gone))
                and not set(REAL_ARM_LABELS.split("|")) & set(controls(tried))
            ),
            controls(tried),
        )
        check.equal(f"{way}: no script was started", started(folder), [])
        check.equal(f"{way}: ... and without the arm no stop is looked for", tried["looks_for_stop"], "0")
        was_picked = "recording" in way and way != "a recording of the world"
        check.equal(f"{way}: ... not even for a moment", all_started(folder), [REACHES_NO_ARM] * was_picked)
        check.equal(f"{way}: ... so no motor heard anything", logs(folder), [])
        check(
            f"{way}: nothing runs, and nothing asks to switch motors on",
            (
                (tried["source"], tried["motors_on"], tried["countdown_left"]) == ("None", "0", "0")
                and "Switch the motors on" not in tried["controls"]
            ),
            (tried["source"], tried["controls"]),
        )

    folder = folder_that_tells(root, "begun with --play")
    run = simulate(folder, port, [
        "wait-for source Recording 5", *DELETE_ARM, "state not_deleted",
        "click-on Stop", "wait 0.2", *choose, *DELETE_ARM, "state gone",
        *try_all, "wait 0.5", "state tried",
        "quit",
    ], STUDIO_STYLE + ["--play", "wave"])
    check.ran_clean(run)
    check(
        "--play: while it plays the arm stays",
        (
            arms_that_follow(run["not_deleted"]) == ["SO-101"]
            and run["not_deleted"]["source"] == "Recording"
            and 'Press "Stop" first.' in run["not_deleted"]["status"]
        ),
        run["not_deleted"]["status"],
    )
    check(
        "--play: once it is stopped the arm can go, and nothing is played any more",
        arms_that_follow(run["gone"]) == [] and run["tried"]["source"] == "None",
        run["tried"]["source"],
    )
    check(
        "--play: the one script that ever ran was the replay on screen",
        started(folder) == ["stream_angles.py"] and all_started(folder).count(REACHES_NO_ARM) == 1 and logs(folder) == [],
        (all_started(folder), logs(folder)),
    )


SCENARIOS = [
    sags_and_is_put_back,
    shows_who_cannot,
    pushes_and_is_stopped,
    grips_and_lets_slip,
    follows_the_real_arm,
    the_arm_is_sent_the_same,
    the_ball_sends_the_goal,
    a_recording_is_saved_the_same,
    stays_while_its_motors_are_on,
    without_it_nothing_reaches_the_real_arm,
]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "arm physics"))
