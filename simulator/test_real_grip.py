#!/usr/bin/env python3

import math
import pathlib
import random
import statistics
import sys

import arm_opens
import test_openables
from menu_state import number, numbers
from menu_steps import (
    OPEN_REAL_ARM_SECTION, PICK_ARM, WAIT_FOR_ARM_SCRIPT, WAIT_UNTIL_ARM_SCRIPT_ENDS, WAIT_UNTIL_PLAYING_RECORDING_ENDS,
    WAIT_UNTIL_RECORDING_PLAYS, play_on_real_arm, play_recording,
)
from scene_files import ARM_XML, open_and_wait, places, write_scene
from simulator_run import (
    STREAMER, STUDIO_STYLE, chosen_scenarios, make_folder, move_recordings_to_world, run_in_turns, simulate,
    write_recording,
)
from test_openables import OPENED_BY_ARM, WIDE_TABLE_XML, open_share, opening_xml, openings_by_name
from test_play_arm import (
    ON_SCREEN_ONLY, OPEN_GRIPPER, PRETEND_SERVOS, REST_DEGREES, SHUT_GRIPPER, box_xml, degrees_behind_goal,
    pose_beside_box, pose_in_degrees, samples_through_poses, with_gripper,
)

BOX_SIDE_METRES = 0.04
TAKEN_FROM, PUT_DOWN_AT = (0.17, 0.15), (0.23, -0.04)
CABINET_WITH_DOOR = OPENED_BY_ARM[test_openables.DOOR]
SECONDS_AT_REST_FIRST = 6.0
ANCHORED_ARM_XML = ARM_XML.replace("/>", ' anchored="true"/>')
SAMPLES_PER_SECOND = 100

PRETEND_HAND_SCRIPT = """
import pathlib, sys, time
sys.path.insert(0, {streamer!r})
import stream_angles as S

class Servos:
    samples = [values for _, values in S.load_session(pathlib.Path(__file__).resolve().parent / "hand.txt")]
    begun = None
    def sync_read(self, name, num_retry=0):
        now = time.perf_counter()
        if self.begun is None: self.begun = now
        *angles, gripper = self.samples[min(int((now - self.begun) * {rate}), len(self.samples) - 1)]
        return dict(zip(S.JOINTS, [*(S.math.degrees(angle) for angle in angles), 100 * gripper]))
    def disconnect(self, disable_torque=True): pass

S.open_bus = lambda port, handshake=False: (Servos(), {{"pretend": True}})
S.find_port = lambda: "pretend arm"
sys.exit(S.main())
"""


def with_tremor(samples: list, seed: int = 1) -> list:
    pick, step = random.Random(seed), 2 * math.pi / 4096
    waves = [
        [
            (math.radians(0.05) * pick.uniform(0.5, 1.5), 2 * math.pi * pick.uniform(6, 12), pick.uniform(0, 7))
            for _ in range(2)
        ]
        for _ in range(5)
    ]
    return [
        (t, [
            *(
                round((angle + sum(size * math.sin(fast * t + phase) for size, fast, phase in own)) / step) * step
                for angle, own in zip(angles, waves)
            ),
            gripper,
        ])
        for t, (*angles, gripper) in samples
    ]


def carrying(rests: float = 0.8) -> tuple[list, dict]:
    above_from, at_from = (pose_beside_box(*TAKEN_FROM, BOX_SIDE_METRES, up) for up in (0.08, 0.012))
    above_to, at_to = (pose_beside_box(*PUT_DOWN_AT, BOX_SIDE_METRES, up) for up in (0.08, 0.012))
    held = lambda pose: with_gripper(pose, SHUT_GRIPPER)
    goes = [
        ("above", 1.8, above_from),
        ("around", 1.0, at_from),
        ("held", 0.6, held(at_from)),
        ("lifted", 1.0, held(above_from)),
        ("carried", 1.8, held(above_to)),
        ("lowered", 1.0, held(at_to)),
        ("opened", 0.5, at_to),
        ("let go", 0.8, above_to),
    ]
    keys, moments, now = [(SECONDS_AT_REST_FIRST, REST_DEGREES)], {}, SECONDS_AT_REST_FIRST
    for name, takes, pose in goes:
        keys += [(takes, pose), (rests, pose)]
        now += takes + rests
        moments[name] = now - rests / 2
    return keys, moments


def carrying_then_opening(rests: float = 0.8) -> tuple[list, dict]:
    keys, moments = carrying(rests)
    samples = samples_through_poses(*keys)
    last, begins = keys[-1][1], samples[-1][0]
    opened, (let_go,) = arm_opens.opening([CABINET_WITH_DOOR], last, before=0.2, by_hand=True)
    begun = sum(lasts for lasts, _ in keys)
    moments |= {"door opened": begun + let_go - arm_opens.STEP_SECONDS["let_go"] - 0.2, "door let go": begun + let_go}
    samples += [(begins + (n + 1) / SAMPLES_PER_SECOND, opened[n // 2][1]) for n in range(2 * len(opened))]
    return with_tremor(samples), moments


def install_pretend_hand(folder: pathlib.Path, samples: list) -> None:
    write_recording(folder / "streamer" / "hand.txt", samples)
    (folder / "streamer" / "stream_angles.py").write_text(
        f"#!{sys.executable}\n"
        + PRETEND_HAND_SCRIPT.format(streamer=str(STREAMER), rate=SAMPLES_PER_SECOND)
    )


def write_grip_world(folder: pathlib.Path, name: str) -> None:
    turn = math.degrees(math.atan2(TAKEN_FROM[1], TAKEN_FROM[0] - arm_opens.SHOULDER_X))
    write_scene(folder, name, [
        box_xml("box", (BOX_SIDE_METRES,) * 3, TAKEN_FROM, turn=(0, 0, turn)),
        opening_xml(
            test_openables.DOOR,
            CABINET_WITH_DOOR.size,
            tuple(map(float, CABINET_WITH_DOOR.middle[:2])),
            float(CABINET_WITH_DOOR.turn.as_euler("zyx", degrees=True)[0]),
            hinge="left",
        ),
    ], usual=(ARM_XML, WIDE_TABLE_XML))


FOLLOW_LIVE_ARM = [*OPEN_REAL_ARM_SECTION, "click-on Follow live arm", WAIT_FOR_ARM_SCRIPT]


def look_for_seconds(seconds: float) -> list[str]:
    return [step for n in range(round(seconds / 0.2)) for step in ("wait 0.1", f"state at_{n}")]


def states_nearest_to(run, samples: list, moments: dict) -> dict:
    states = [state for name, state in run.states.items() if name.startswith("at_")]
    clock = lambda state: number(state, "time")
    sampled = lambda state: min(
        samples,
        key=lambda sample: math.dist(sample[1], numbers(state, "last_sample")),
    )[0] - samples[0][0]
    begun = statistics.median(
        clock(state) - at
        for state, at in ((state, sampled(state)) for state in states)
        if at < samples[-1][0] - samples[0][0]
    )
    if max(map(clock, states)) - begun < max(moments.values()):
        raise ValueError("the last state was written before the hand was done")
    return {name: min(states, key=lambda state: abs(clock(state) - begun - at)) for name, at in moments.items()}


def carries_a_box_and_opens_a_door(check, root, port):
    folder = make_folder(root, "holds", {})
    samples, moments = carrying_then_opening()
    install_pretend_hand(folder, samples)
    write_grip_world(folder, "box and door")
    run = simulate(folder, port, [
        *ON_SCREEN_ONLY, *open_and_wait("box and door"), "state start",
        "click-on Play physics", *FOLLOW_LIVE_ARM, *look_for_seconds(moments["door let go"] + 0.5), "click-on Reset",
        "wait 0.2", "state stopped",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "nothing is sent to the real arm",
        all(state["motors_on"] == "0" for state in run.states.values()),
        run["start"]["edit_real_arm"],
    )
    states = {"start": run["start"], **states_nearest_to(run, samples, moments)}
    box = {name: places(state)["box"] for name, state in states.items()}
    jaw = {name: pose_in_degrees(state)[5] for name, state in states.items()}
    real = {name: pose_in_degrees(state, "last_sample")[5] for name, state in states.items()}
    check("the real gripper is shut on air", max(real[name] for name in ("held", "lifted", "lowered")) < 1e-4, real)
    check(
        "the one on screen has stopped at the box",
        (
            0.1 < min(jaw[name] for name in ("held", "lifted", "carried"))
            and max(jaw[name] for name in ("held", "lifted", "carried")) < OPEN_GRIPPER - 0.05
        ),
        jaw,
    )
    check("... which was not moved by that", box["held"].distance_to(box["start"]) < 0.006, (box["start"], box["held"]))
    check("the box is lifted", box["lifted"].z - box["start"].z > 0.06, (box["start"], box["lifted"]))
    check(
        "... and carried",
        (
            math.dist((box["carried"].x, box["carried"].y), PUT_DOWN_AT) < 0.01
            and box["carried"].z - box["start"].z > 0.06
        ),
        box["carried"],
    )
    check(
        "... and put down",
        (
            math.dist((box["let go"].x, box["let go"].y), PUT_DOWN_AT) < 0.01
            and abs(box["let go"].z - box["start"].z) < 0.001
            and box["let go"].lean_degrees() < 0.5
        ),
        (box["start"], box["let go"]),
    )
    check(
        "the jaw is where the real one is as soon as nothing is between the fingers",
        max(abs(jaw[name] - real[name]) for name in ("above", "around", "opened", "let go")) * 122.2 < 0.5,
        (jaw, real),
    )
    check(
        "the other joints are where they are measured",
        max(max(degrees_behind_goal(states[name], "last_sample")) for name in ("held", "lowered")) < 0.5,
        [degrees_behind_goal(states[name], "last_sample") for name in ("held", "lowered")],
    )
    whole = open_share(test_openables.DOOR, CABINET_WITH_DOOR)
    opened = openings_by_name(states["door opened"])[test_openables.DOOR].now
    left = openings_by_name(states["door let go"])[test_openables.DOOR].now
    check("the door is opened by its handle", opened > 2 / 3 * whole, (opened, whole))
    check("... and stays open", left > 2 / 3 * whole, (left, whole))
    check(
        "no motor's load is shown",
        all(state["motor_loads"] == "" for state in run.states.values()),
        states["held"]["motor_loads"],
    )
    stopped = run["stopped"]
    check(
        "after Reset the jaw is where it is measured, to the last digit",
        stopped["physics"] == "off" and numbers(stopped, "arm_pose") == numbers(stopped, "last_sample"),
        (stopped["arm_pose"], stopped["last_sample"]),
    )


def without_physics_nothing_changes(check, root, port):
    folder = make_folder(root, "off", {})
    samples, moments = carrying_then_opening()
    install_pretend_hand(folder, samples)
    write_grip_world(folder, "box and door")
    run = simulate(folder, port, [
        *ON_SCREEN_ONLY, *open_and_wait("box and door"), "state start",
        *FOLLOW_LIVE_ARM, *look_for_seconds(moments["let go"]), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "the arm on screen is where it is measured, to the last digit",
        all(numbers(state, "arm_pose") == numbers(state, "last_sample") for state in run.states.values()),
        [(state["arm_pose"], state["last_sample"]) for state in run.states.values()],
    )
    states = states_nearest_to(run, samples, moments)
    check(
        "... and the gripper is shut, through the box",
        pose_in_degrees(states["lifted"])[5] == 0,
        states["lifted"]["arm_pose"],
    )
    check(
        "nothing has moved",
        "box" in places(run["start"]) and all(state["places"] == run["start"]["places"] for state in states.values()),
        states["lifted"]["places"],
    )


def the_same_is_sent_while_it_holds(check, root, port):
    keys = [(0.5, REST_DEGREES), *carrying(rests=0.3)[0][1:]]

    def sent(physics):
        folder = make_folder(root, f"sent-{physics}", {"carry": samples_through_poses(*keys)})
        (folder / "streamer" / "play_on_arm.py").write_text(
            f"#!{sys.executable}\n"
            + PRETEND_SERVOS.format(streamer=str(STREAMER))
        )
        write_grip_world(folder, "to carry")
        move_recordings_to_world(folder, "to carry")
        run = simulate(folder, port, [
            *open_and_wait("to carry"), *play_on_real_arm("carry"), "wait-for source ArmPlayback 5",
            *(["click-on Play physics"] if physics else []),
            *(step for n in range(26) for step in ("wait 0.4", f"state at_{n}")), WAIT_UNTIL_ARM_SCRIPT_ENDS, "quit",
        ], STUDIO_STYLE, timeout=200)
        check.ran_clean(run)
        return [run[f"at_{n}"] for n in range(26)], *(
            (folder / "streamer" / log).read_bytes()
            for log in ("heard.log", "sent.log")
        )
    (without, heard, goals), (states, heard_on, goals_on) = sent(False), sent(True)
    ahead = lambda states: max(pose_in_degrees(state)[5] - pose_in_degrees(state, "last_sample")[5] for state in states)
    check(
        "with physics on the jaw on screen was held open by the box",
        ahead(states) > 0.1 and max(places(state)["box"].z for state in states) - places(states[0])["box"].z > 0.05,
        ahead(states),
    )
    check.equal("... and with physics off it was not", ahead(without), 0)
    check("the motors were sent many goals", goals.count(b"Goal_Position") > 300, goals.count(b"Goal_Position"))
    check(
        "they were sent the same, byte for byte",
        (heard_on, goals_on) == (heard, goals),
        (len(heard), len(heard_on), len(goals), len(goals_on)),
    )


def plays_as_the_real_arm(check, root, port, name: str, parts: list, more: list[str]):
    to_carried = [(0.5, REST_DEGREES), *carrying(rests=0.3)[0][1:11]]
    folder = make_folder(root, name, {"carry": samples_through_poses(*to_carried)})
    write_scene(folder, name, parts, usual=(ANCHORED_ARM_XML, WIDE_TABLE_XML))
    move_recordings_to_world(folder, name)
    run = simulate(folder, port, [
        *open_and_wait(name), "state start", *PICK_ARM, *play_recording("carry"), "click-on As the real arm", "wait 0.1",
        "click-on Play physics", "wait-for physics playing 20", "state plays", WAIT_UNTIL_RECORDING_PLAYS,
        *(step for n in range(20) for step in ("wait 0.4", f"state at_{n}")),
        *WAIT_UNTIL_PLAYING_RECORDING_ENDS, "wait 0.5", "state ended", *more, "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    at_rest = [abs(a - b) for a, b in zip(pose_in_degrees(run["ended"])[:5], REST_DEGREES)]
    check("the arm is back at rest", max(at_rest) < 3, at_rest)
    return run


def as_the_real_arm_it_puts_back_what_it_holds(check, root, port):
    turn = math.degrees(math.atan2(TAKEN_FROM[1], TAKEN_FROM[0] - arm_opens.SHOULDER_X))
    run = plays_as_the_real_arm(check, root, port, "holds a box", [box_xml("box", (BOX_SIDE_METRES,) * 3, TAKEN_FROM, turn=(0, 0, turn))], [])
    box = {name: places(state)["box"] for name, state in run.states.items()}
    highest = max(place.z for place in box.values())
    check("the box is lifted", highest - box["start"].z > 0.04, (box["start"], highest))
    check(
        "... and put back where it was taken",
        box["ended"].distance_to(box["start"]) < 0.02 and box["ended"].lean_degrees() < 1,
        (box["start"], box["ended"]),
    )


def as_the_real_arm_with_nothing_in_its_grip(check, root, port):
    run = plays_as_the_real_arm(check, root, port, "holds nothing", [], [
        "click-on Reset", "untick Physics", "click-on Play physics", "wait 0.5", "state without_physics",
    ])
    took, worked_out = (numbers(run[name], "jobs_total")[0] for name in ("ended", "plays"))
    check("it goes home the way that was worked out at first", abs(took - worked_out) < 0.2, (took, worked_out))
    check(
        "with physics off it says that the real arm may hold something",
        "would put it back first" in run["without_physics"]["status"],
        run["without_physics"]["status"],
    )
    check("with physics on it does not", "put it back" not in run["plays"]["status"], run["plays"]["status"])


SCENARIOS = [
    carries_a_box_and_opens_a_door,
    without_physics_nothing_changes,
    the_same_is_sent_while_it_holds,
    as_the_real_arm_it_puts_back_what_it_holds,
    as_the_real_arm_with_nothing_in_its_grip,
]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "real grip"))
