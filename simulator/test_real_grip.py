#!/usr/bin/env python3
"""The gripper on screen holds things while it follows the real arm, in the real program. Needs no arm; about a minute.

    python simulator/test_real_grip.py             # everything
    python simulator/test_real_grip.py door sent   # only the scenarios whose name contains one of these
    python simulator/test_real_grip.py -v          # list every check

Works like test_play_arm.py. The real arm is a pretend one: the script that reads it is the real one, and the servos behind it answer with angles made up here,
as if a hand moved them. That hand trembles, and shuts the gripper all the way, since between its fingers is nothing but air. How often this works with a hand that
is some millimetres off is in tests/real_grip_tests.cpp.
"""

import math
import pathlib
import random
import statistics
import sys

import arm_opens
import test_openables
from menu_state import number, numbers
from menu_steps import OPEN_REAL_ARM, plays_on_arm
from scene_files import ARM, open_scene, places, write_scene
from simulator_run import STREAMER, STUDIO, give_recordings_to, make_folder, named_in_the_command, run_in_turns, simulate, write_recording
from test_openables import OPENED_BY_ARM, WIDE_TABLE, openings, opens, share_of
from test_play_arm import ON_SCREEN_ONLY, OPEN, PRETEND_SERVOS, REST, SHUT, behind, beside, box, motion, pose, with_gripper

SIDE = 0.04
FROM, TO = (0.17, 0.15), (0.23, -0.04)  # Where the box is taken, and where it is put down: 20 cm apart.
DOOR = OPENED_BY_ARM[test_openables.DOOR]
WAITS = 6.0  # Seconds that the pretend arm rests at first, while the program gets ready.
SAMPLES = 100  # A second, as R.motion makes them.

PRETEND_HAND = """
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


def by_a_hand(samples: list, seed: int = 1) -> list:
    """The same motion with a tremor of about half a millimetre at the finger tips, in the steps of the servos."""
    pick, step = random.Random(seed), 2 * math.pi / 4096
    waves = [[(math.radians(0.05) * pick.uniform(0.5, 1.5), 2 * math.pi * pick.uniform(6, 12), pick.uniform(0, 7)) for _ in range(2)] for _ in range(5)]
    return [(t, [*(round((angle + sum(size * math.sin(fast * t + phase) for size, fast, phase in own)) / step) * step for angle, own in zip(angles, waves)), gripper]) for t, (*angles, gripper) in samples]


def carrying(rests: float = 0.8) -> tuple[list, dict]:
    """The poses with which a hand carries the box, each with its time. After each it rests, and the middle of that rest is told too."""
    above_from, at_from = (beside(*FROM, SIDE, up) for up in (0.08, 0.012))
    above_to, at_to = (beside(*TO, SIDE, up) for up in (0.08, 0.012))
    held = lambda pose: with_gripper(pose, SHUT)
    goes = [("above", 1.8, above_from), ("around", 1.0, at_from), ("held", 0.6, held(at_from)), ("lifted", 1.0, held(above_from)), ("carried", 1.8, held(above_to)),
            ("lowered", 1.0, held(at_to)), ("opened", 0.5, at_to), ("let go", 0.8, above_to)]
    keys, moments, now = [(WAITS, REST)], {}, WAITS
    for name, takes, pose in goes:
        keys += [(takes, pose), (rests, pose)]
        now += takes + rests
        moments[name] = now - rests / 2
    return keys, moments


def moves(rests: float = 0.8) -> tuple[list, dict]:
    """The same, and then it opens the door."""
    keys, moments = carrying(rests)
    samples = motion(*keys)
    last, begins = keys[-1][1], samples[-1][0]
    opened, (let_go,) = arm_opens.opening([DOOR], last, before=0.2, by_hand=True)
    begun = sum(lasts for lasts, _ in keys)
    moments |= {"door opened": begun + let_go - arm_opens.SECONDS["let_go"] - 0.2, "door let go": begun + let_go}
    # Those come 50 times a second.
    return by_a_hand(samples + [(begins + (n + 1) / SAMPLES, opened[n // 2][1]) for n in range(2 * len(opened))]), moments


def pretend(folder: pathlib.Path, samples: list) -> None:
    write_recording(folder / "streamer" / "hand.txt", samples)
    (folder / "streamer" / "stream_angles.py").write_text(f"#!{sys.executable}\n" + PRETEND_HAND.format(streamer=str(STREAMER), rate=SAMPLES))


def world(folder: pathlib.Path, name: str) -> None:
    turn = math.degrees(math.atan2(FROM[1], FROM[0] - arm_opens.SHOULDER))
    write_scene(folder, name, [box("box", (SIDE,) * 3, FROM, turn=(0, 0, turn)), opens(test_openables.DOOR, DOOR.size, tuple(map(float, DOOR.middle[:2])), float(DOOR.turn.as_euler("zyx", degrees=True)[0]), hinge="left")], usual=(ARM, WIDE_TABLE))


FOLLOW = [*OPEN_REAL_ARM, "click-on Follow live arm", "wait-for source Live 5"]


def looked_at(seconds: float) -> list[str]:
    """The state again and again, for at least so long if to write one takes 0.1 seconds. It takes up to 0.4, so they are at no moment that was chosen."""
    return [step for n in range(round(seconds / 0.2)) for step in ("wait 0.1", f"state at_{n}")]


def at_moments(run, samples: list, moments: dict) -> dict:
    """The states that are nearest to those moments. When the hand began is known from the poses it is seen in."""
    states = [state for name, state in run.states.items() if name.startswith("at_")]
    clock = lambda state: number(state, "time")
    sampled = lambda state: min(samples, key=lambda sample: math.dist(sample[1], numbers(state, "last_sample")))[0] - samples[0][0]
    begun = statistics.median(clock(state) - at for state, at in ((state, sampled(state)) for state in states) if at < samples[-1][0] - samples[0][0])
    if max(map(clock, states)) - begun < max(moments.values()): raise ValueError("the last state was written before the hand was done")
    return {name: min(states, key=lambda state: abs(clock(state) - begun - at)) for name, at in moments.items()}


def carries_a_box_and_opens_a_door(check, root, port):
    """He shuts the real gripper on air. On screen it stops at the box, which is lifted, carried 20 cm and put down, and then the door is opened by its handle."""
    folder = make_folder(root, "holds", {})
    samples, moments = moves()
    pretend(folder, samples)
    world(folder, "box and door")
    run = simulate(folder, port, [*ON_SCREEN_ONLY, *open_scene("box and door"), "state start", "click-on Play physics", *FOLLOW, *looked_at(moments["door let go"] + 0.5),
                                    "click-on Reset", "wait 0.2", "state stopped", "quit"], STUDIO)
    check.ran_clean(run)
    check("nothing is sent to the real arm", all(state["motors_on"] == "0" for state in run.states.values()), run["start"]["edit_real_arm"])
    states = {"start": run["start"], **at_moments(run, samples, moments)}
    box = {name: places(state)["box"] for name, state in states.items()}
    jaw = {name: pose(state)[5] for name, state in states.items()}
    real = {name: pose(state, "last_sample")[5] for name, state in states.items()}
    check("the real gripper is shut on air", max(real[name] for name in ("held", "lifted", "lowered")) < 1e-4, real)
    check("the one on screen has stopped at the box", 0.1 < min(jaw[name] for name in ("held", "lifted", "carried")) and max(jaw[name] for name in ("held", "lifted", "carried")) < OPEN - 0.05, jaw)
    check("... which was not moved by that", box["held"].from_(box["start"]) < 0.006, (box["start"], box["held"]))
    check("the box is lifted", box["lifted"].z - box["start"].z > 0.06, (box["start"], box["lifted"]))
    check("... and carried", math.dist((box["carried"].x, box["carried"].y), TO) < 0.01 and box["carried"].z - box["start"].z > 0.06, box["carried"])
    check("... and put down", math.dist((box["let go"].x, box["let go"].y), TO) < 0.01 and abs(box["let go"].z - box["start"].z) < 0.001 and box["let go"].upright() < 0.5, (box["start"], box["let go"]))
    check("the jaw is where the real one is as soon as nothing is between the fingers", max(abs(jaw[name] - real[name]) for name in ("above", "around", "opened", "let go")) * 122.2 < 0.5, (jaw, real))
    check("the other joints are where they are measured", max(max(behind(states[name], "last_sample")) for name in ("held", "lowered")) < 0.5, [behind(states[name], "last_sample") for name in ("held", "lowered")])
    whole, opened, left = share_of(test_openables.DOOR, DOOR), openings(states["door opened"])[test_openables.DOOR].now, openings(states["door let go"])[test_openables.DOOR].now
    check("the door is opened by its handle", opened > 2 / 3 * whole, (opened, whole))
    check("... and stays open", left > 2 / 3 * whole, (left, whole))
    check("no motor's load is shown", all(state["motor_loads"] == "" for state in run.states.values()), states["held"]["motor_loads"])
    stopped = run["stopped"]
    check("after Reset the jaw is where it is measured, to the last digit", stopped["physics"] == "off" and numbers(stopped, "arm_pose") == numbers(stopped, "last_sample"), (stopped["arm_pose"], stopped["last_sample"]))


def without_physics_nothing_changes(check, root, port):
    """The same hand, and no physics: the arm on screen is shown just as it is measured, straight through the box."""
    folder = make_folder(root, "off", {})
    samples, moments = moves()
    pretend(folder, samples)
    world(folder, "box and door")
    run = simulate(folder, port, [*ON_SCREEN_ONLY, *open_scene("box and door"), "state start", *FOLLOW, *looked_at(moments["let go"]), "quit"], STUDIO)
    check.ran_clean(run)
    check("the arm on screen is where it is measured, to the last digit", all(numbers(state, "arm_pose") == numbers(state, "last_sample") for state in run.states.values()), [(state["arm_pose"], state["last_sample"]) for state in run.states.values()])
    states = at_moments(run, samples, moments)
    check("... and the gripper is shut, through the box", pose(states["lifted"])[5] == 0, states["lifted"]["arm_pose"])
    check("nothing has moved", "box" in places(run["start"]) and all(state["places"] == run["start"]["places"] for state in states.values()), states["lifted"]["places"])


def the_same_is_sent_while_it_holds(check, root, port):
    """A recording is played on the real arm, here a pretend one, which shuts its gripper on air while the one on screen holds a box. What goes to its motors is the same byte for byte with physics on and off."""
    keys = [(0.5, REST), *carrying(rests=0.3)[0][1:]]

    def sent(physics):
        folder = make_folder(root, f"sent-{physics}", {"carry": motion(*keys)})
        (folder / "streamer" / "play_on_arm.py").write_text(f"#!{sys.executable}\n" + PRETEND_SERVOS.format(streamer=str(STREAMER)))
        world(folder, "to carry")
        give_recordings_to(folder, "to carry")
        run = simulate(folder, port, [*open_scene("to carry"), *plays_on_arm("carry"), "wait-for source ArmPlayback 5", *(["click-on Play physics"] if physics else []),
                                        *(step for n in range(26) for step in ("wait 0.4", f"state at_{n}")), "wait-for source None 40", "quit"], STUDIO, timeout=200)
        check.ran_clean(run)
        return [run[f"at_{n}"] for n in range(26)], *((folder / "streamer" / log).read_bytes() for log in ("heard.log", "sent.log"))
    (without, heard, goals), (states, heard_on, goals_on) = sent(False), sent(True)
    ahead = lambda states: max(pose(state)[5] - pose(state, "last_sample")[5] for state in states)
    check("with physics on the jaw on screen was held open by the box", ahead(states) > 0.1 and max(places(state)["box"].z for state in states) - places(states[0])["box"].z > 0.05, ahead(states))
    check("... and with physics off it was not", ahead(without) == 0, ahead(without))
    check("the motors were sent many goals", goals.count(b"Goal_Position") > 300, goals.count(b"Goal_Position"))
    check("they were sent the same, byte for byte", (heard_on, goals_on) == (heard, goals), (len(heard), len(heard_on), len(goals), len(goals_on)))


SCENARIOS = [carries_a_box_and_opens_a_door, without_physics_nothing_changes, the_same_is_sent_while_it_holds]


if __name__ == "__main__":
    sys.exit(run_in_turns([named_in_the_command(SCENARIOS)], "real grip"))
