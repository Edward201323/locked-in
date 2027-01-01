#!/usr/bin/env python3
import argparse
import contextlib
import io
import json
import sys

import play_on_arm
from stream_angles import CALIBRATION_FILE, JOINTS, REFERENCE_CALIBRATION, format_sample, was_calibrated

WHAT_TALKS_TO_MOTORS = ("lerobot", "serial", "scservo_sdk")
ANSWERS = {"Operating_Mode": play_on_arm.POSITION_MODE, "Present_Voltage": 50, "Torque_Enable": 1}


Moves = list[tuple[float, list[float]]]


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
    def __init__(self, clock: ClockThatNeverWaits, start: list[int], narrowest_jaw: int = 0) -> None:
        self.clock = clock
        self.narrowest_jaw = narrowest_jaw
        self.position = dict(zip(JOINTS, start))
        self.told = [(-1 / play_on_arm.CONTROL_HZ, start)]

    def sync_read(self, register: str, **_) -> dict[str, int]:
        return dict(self.position) if register == "Present_Position" else dict.fromkeys(JOINTS, ANSWERS[register])

    def write(self, register: str, joint: str, value: int, **_) -> None:
        self.position[joint] = value

    def sync_write(self, register: str, values: dict[str, int], **_) -> None:
        self.position = {**values, "gripper": max(values["gripper"], self.narrowest_jaw)}
        self.told.append((self.clock.now, [values[joint] for joint in JOINTS]))

    def enable_torque(self, **_) -> None:
        pass

    def disable_torque(self, joint: str, **_) -> None:
        pass

    def disconnect(self, **_) -> None:
        pass


def calibration_of_the_real_arm() -> dict:
    saved = json.loads(CALIBRATION_FILE.read_text()) if CALIBRATION_FILE.is_file() else REFERENCE_CALIBRATION
    return saved if was_calibrated(saved) else REFERENCE_CALIBRATION


def ticks_within_its_ends(pose: list[float], calibration: dict) -> list[int]:
    at_zero, at_one = (play_on_arm.to_angles([ticks] * len(JOINTS), calibration) for ticks in (0, 1))
    return [
        min(max(round((value - zero) / (one - zero)), calibration[joint]["range_min"]), calibration[joint]["range_max"])
        for joint, value, zero, one in zip(JOINTS, pose, at_zero, at_one)
    ]


def rehearse(recording: str, pose: list[float], calibration: dict, narrowest_jaw: int = 0) -> Moves:
    clock = ClockThatNeverWaits()
    arm = ArmThatObeysAtOnce(clock, ticks_within_its_ends(pose, calibration), narrowest_jaw)
    # Without this, a later change in how play_on_arm.py opens the motors could let a rehearsal move the real arm.
    sys.modules.update(dict.fromkeys(WHAT_TALKS_TO_MOTORS))
    play_on_arm.time, play_on_arm.socket = clock, NoNetwork()
    play_on_arm.input = lambda prompt="": ""
    play_on_arm.open_bus = lambda port, handshake: (arm, calibration)
    sys.argv = ["play_on_arm.py", recording, "--from-anywhere", "--port", "none"]
    said = io.StringIO()
    with contextlib.redirect_stdout(said), contextlib.redirect_stderr(said):
        failed = play_on_arm.main()
    if failed:
        sys.exit(said.getvalue())
    return [(seconds, play_on_arm.to_angles(ticks, calibration)) for seconds, ticks in arm.told]


def narrowest_jaw_that_holds(calibration: dict) -> int:
    return play_on_arm.to_ticks([0] * len(JOINTS), calibration)[play_on_arm.JAW] + play_on_arm.JAW_MOVED_TICKS + 1


def where_they_part(moves: Moves, others: Moves) -> int:
    return next((k for k, (move, other) in enumerate(zip(moves, others)) if move != other), min(len(moves), len(others)))


def say(moves: Moves) -> None:
    print("\n".join(format_sample(number, seconds, pose) for number, (seconds, pose) in enumerate(moves)))


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run play_on_arm.py on an arm that isn't there, and print every pose it would send the real one, in the format of a recording."
    )
    parser.add_argument("recording")
    parser.add_argument("pose", nargs=len(JOINTS), type=float, help="where the arm stands before: five angles in radians, then the gripper from 0 to 1")
    args = parser.parse_args()
    calibration = calibration_of_the_real_arm()
    moves = rehearse(args.recording, args.pose, calibration)
    print("# so101-angles v1")
    say(moves)
    holding = narrowest_jaw_that_holds(calibration)
    ways_part = where_they_part(moves, held := rehearse(args.recording, args.pose, calibration, holding))
    if ways_part < max(len(moves), len(held)):
        print(f"# if_jaw_wider_than {play_on_arm.to_angles([holding - 0.5] * len(JOINTS), calibration)[play_on_arm.JAW]:.6f}")
        say(held[ways_part:])


if __name__ == "__main__":
    main()
