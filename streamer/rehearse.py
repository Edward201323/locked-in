#!/usr/bin/env python3
import argparse
import contextlib
import dataclasses
import io
import json
import sys

import play_on_arm
from stream_angles import CALIBRATION_FILE, JOINTS, REFERENCE_CALIBRATION, format_sample, was_calibrated

WHAT_TALKS_TO_MOTORS = ("lerobot", "serial", "scservo_sdk")
ANSWERS = {"Operating_Mode": play_on_arm.POSITION_MODE, "Present_Voltage": 50, "Torque_Enable": 1}


class ClockThatNeverWaits:
    now = 0.0

    def perf_counter(self) -> float:
        return self.now

    time = perf_counter

    def sleep(self, seconds: float) -> None:
        self.now += seconds


class NoNetwork:
    AF_INET = SOCK_DGRAM = None

    def socket(self, family, kind):
        raise OSError("A rehearsal sends nothing.")


class ArmThatObeysAtOnce:
    def __init__(self, clock: ClockThatNeverWaits, start: list[int]) -> None:
        self.clock = clock
        self.held_open_at = 0
        self.position = dict(zip(JOINTS, start))
        self.told = [(-1 / play_on_arm.CONTROL_HZ, start)]

    def sync_read(self, register: str, **_) -> dict[str, int]:
        return dict(self.position) if register == "Present_Position" else dict.fromkeys(JOINTS, ANSWERS[register])

    def write(self, register: str, joint: str, value: int, **_) -> None:
        self.position[joint] = value

    def sync_write(self, register: str, values: dict[str, int], **_) -> None:
        if values["gripper"] > self.held_open_at:
            self.held_open_at = 0
        self.position = {**values, "gripper": max(values["gripper"], self.held_open_at)}
        self.told.append((self.clock.now, [values[joint] for joint in JOINTS]))

    def hold(self, jaw: int) -> None:
        self.held_open_at = jaw
        self.position["gripper"] = max(self.position["gripper"], jaw)

    def enable_torque(self, **_) -> None:
        pass

    def disable_torque(self, joint: str, **_) -> None:
        pass

    def disconnect(self, **_) -> None:
        pass


def calibration_of_the_real_arm() -> dict:
    saved = json.loads(CALIBRATION_FILE.read_text()) if CALIBRATION_FILE.is_file() else REFERENCE_CALIBRATION
    return saved if was_calibrated(saved) else REFERENCE_CALIBRATION


def ticks_at(pose: list[float], calibration: dict) -> list[int]:
    at_zero, at_one = (play_on_arm.to_angles([ticks] * len(JOINTS), calibration) for ticks in (0, 1))
    return [round((value - zero) / (one - zero)) for value, zero, one in zip(pose, at_zero, at_one)]


def ticks_within_its_ends(pose: list[float], calibration: dict) -> list[int]:
    return [
        min(max(ticks, calibration[joint]["range_min"]), calibration[joint]["range_max"])
        for joint, ticks in zip(JOINTS, ticks_at(pose, calibration))
    ]


class DoesNotPlay(Exception):
    pass


@dataclasses.dataclass
class Rehearsed:
    moves: list[tuple[float, list[float]]]
    way_home_begins: float
    jaw_then: int
    puts_something_back: bool


def play_without_the_real_arm(recording: str, arm: ArmThatObeysAtOnce, calibration: dict, **instead) -> None:
    # Without this, a later change in how play_on_arm.py opens the motors could let a rehearsal move the real arm.
    sys.modules.update(dict.fromkeys(WHAT_TALKS_TO_MOTORS))
    play_on_arm.time, play_on_arm.socket = arm.clock, NoNetwork()
    play_on_arm.input = lambda prompt="": ""
    play_on_arm.open_bus = lambda port, handshake: (arm, calibration)
    sys.argv = ["play_on_arm.py", recording, "--from-anywhere", "--port", "none"]
    the_real_ones = {name: getattr(play_on_arm, name) for name in instead}
    said = io.StringIO()
    vars(play_on_arm).update(instead)
    try:
        with contextlib.redirect_stdout(said), contextlib.redirect_stderr(said):
            failed = play_on_arm.main()
    finally:
        vars(play_on_arm).update(the_real_ones)
    if failed:
        raise DoesNotPlay(said.getvalue())


def rehearse(recording: str, pose: list[float], calibration: dict, jaw_on_the_way_home: int = 0) -> Rehearsed:
    clock = ClockThatNeverWaits()
    arm = ArmThatObeysAtOnce(clock, ticks_within_its_ends(pose, calibration))
    begun = []

    class WayHome(play_on_arm.WayHome):
        def go(self) -> None:
            begun.append((self, arm.told[-1][0], arm.position["gripper"]))
            arm.hold(jaw_on_the_way_home)
            super().go()

    play_without_the_real_arm(recording, arm, calibration, WayHome=WayHome)
    way_home, began_at, jaw_then = begun[-1]
    moves = [(seconds, play_on_arm.to_angles(ticks, calibration)) for seconds, ticks in arm.told]
    return Rehearsed(moves, began_at, jaw_then, way_home.taken_at is not None)


def way_if_it_holds(recording: str, pose: list[float], calibration: dict, jaw: int) -> Rehearsed | None:
    try:
        way = rehearse(recording, pose, calibration, jaw)
    except DoesNotPlay:
        return None
    return way if way.puts_something_back else None


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run play_on_arm.py on an arm that isn't there, and print every pose it would send the real one, in the format of a recording."
    )
    parser.add_argument("recording")
    parser.add_argument("pose", nargs=len(JOINTS), type=float, help="where the arm stands before: five angles in radians, then the gripper from 0 to 1")
    parser.add_argument("--jaw", type=float, help="how far something holds the gripper open when the way home begins, from 0 to 1")
    args = parser.parse_args()
    calibration = calibration_of_the_real_arm()
    jaw = 0 if args.jaw is None else ticks_within_its_ends([*args.pose[:-1], args.jaw], calibration)[play_on_arm.JAW]
    try:
        way = rehearse(args.recording, args.pose, calibration)
    except DoesNotPlay as why:
        sys.exit(str(why))
    if jaw:
        way = way_if_it_holds(args.recording, args.pose, calibration, jaw) or way
    print("# so101-angles v1")
    print("\n".join(format_sample(number, seconds, pose) for number, (seconds, pose) in enumerate(way.moves)))
    print(f"# way_home_begins {way.way_home_begins:.6f}")
    a_little_wider = way.jaw_then + 2 * play_on_arm.JAW_MOVED_TICKS
    if not way.puts_something_back and way_if_it_holds(args.recording, args.pose, calibration, a_little_wider):
        print("# may_hold_something")


if __name__ == "__main__":
    main()
