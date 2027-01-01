#!/usr/bin/env python3
import argparse
import contextlib
import json
import math
import pathlib
import socket
import sys
import time

from drive_arm import Goals
from play_on_arm import limits, rest_pose, tell_the_sliders, to_angles
from stream_angles import (
    CALIBRATION_FILE,
    GRIPPER_DEGREES,
    HOST,
    JOINTS,
    PORT,
    RECORDINGS,
    for_simulator,
    format_sample,
    pace,
    recorded_now,
    recording_header,
)

SLIDER_DEGREES_PER_SECOND = 40
SLIDER_ACCEL = 60
EXACT_DEGREES_PER_SECOND = 1.25 * SLIDER_DEGREES_PER_SECOND
DEGREE = [math.radians(1)] * 5 + [1 / GRIPPER_DEGREES]


def follow(pose: list[float], speed: list[float], wanted: list[float], hz: float) -> tuple[list[float], list[float]]:
    new_pose, new_speed = [], []
    for position, velocity, goal, degree in zip(pose, speed, wanted, DEGREE):
        fastest, max_change = SLIDER_DEGREES_PER_SECOND * degree, SLIDER_ACCEL * degree / hz
        distance = goal - position
        speed_that_can_stop = math.sqrt(2 * SLIDER_ACCEL * degree * abs(distance))
        wanted_speed = math.copysign(min(fastest, speed_that_can_stop), distance)
        velocity += min(max(wanted_speed - velocity, -max_change), max_change)
        if abs(distance) <= abs(velocity) / hz and abs(velocity) <= 2 * max_change:
            position, velocity = goal, 0.0
        else:
            position += velocity / hz
        new_pose.append(position)
        new_speed.append(velocity)
    return new_pose, new_speed


class PretendArm:
    def __init__(self, calibration: dict, hz: float, exact: bool) -> None:
        self.hz = hz
        self.exact = exact
        self.lows, self.highs = limits(calibration)
        self.rest = to_angles(rest_pose(calibration), calibration)
        self.pose = list(self.rest)
        self.speed = [0.0] * len(JOINTS)

    def within_limits(self, pose: list[float]) -> list[float]:
        return [min(max(angle, low), high) for angle, low, high in zip(pose, self.lows, self.highs)]

    def move_toward(self, target: list[float]) -> None:
        if self.exact:
            self.pose = step_at_most(self.pose, target, [EXACT_DEGREES_PER_SECOND * degree / self.hz for degree in DEGREE])
            return
        self.pose, self.speed = follow(self.pose, self.speed, target, self.hz)
        for joint, (low, high) in enumerate(zip(self.lows, self.highs)):
            if not low <= self.pose[joint] <= high:
                self.pose[joint] = min(max(self.pose[joint], low), high)
                self.speed[joint] = 0.0


def step_at_most(pose: list[float], target: list[float], largest_steps: list[float]) -> list[float]:
    return [
        goal if abs(goal - position) <= largest_step else position + math.copysign(largest_step, goal - position)
        for position, goal, largest_step in zip(pose, target, largest_steps)
    ]


def record(path: pathlib.Path | None, calibration: dict, goals: Goals, hz: float, udp_port: int, exact: bool = False) -> int:
    arm = PretendArm(calibration, hz, exact)
    tell_the_sliders(arm.lows, arm.highs, arm.pose)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sent = 0
    sample_time = time.time()
    how_it_was_made = "# made with the simulator's sliders: a pretend arm, not measured on the real one\n"
    header = recording_header(recorded_now(hz) + how_it_was_made, calibration)
    with path.open("x", buffering=1) if path else contextlib.nullcontext() as file:
        if file:
            file.write(header)

        def send_and_save_pose() -> None:
            nonlocal sent
            line = format_sample(sent, sample_time, arm.pose)
            sock.sendto(for_simulator(line), (HOST, udp_port))
            if file:
                file.write(f"{line} 0.000\n")
            sent += 1

        wanted = arm.rest
        try:
            for _ in pace(hz):
                asked = goals.poll()
                if asked is not None:
                    wanted = arm.within_limits(asked)
                if goals.done:
                    break
                arm.move_toward(wanted)
                sample_time = time.time()
                send_and_save_pose()
        except KeyboardInterrupt:
            pass
        last = wanted if exact else arm.rest
        for _ in pace(hz):
            if arm.pose == last:
                break
            arm.move_toward(last)
            sample_time += 1 / hz
            send_and_save_pose()
    return sent


def main() -> int:
    parser = argparse.ArgumentParser(description="Make a recording from the simulator's sliders, without the arm.")
    parser.add_argument("name", nargs="?", help="name for the recording, or a whole path")
    parser.add_argument("--no-save", action="store_true", help="only move the pretend arm; write no recording")
    parser.add_argument("--exact", action="store_true", help="put the arm straight in each pose sent, with no easing of its own")
    parser.add_argument("--hz", type=float, default=120, help="samples per second (default: 120)")
    parser.add_argument("--udp-port", type=int, default=PORT, help=f"UDP port on {HOST} the simulator listens on (default: {PORT})")
    args = parser.parse_args()
    if bool(args.name) == args.no_save:
        parser.error("give a name for the recording, or --no-save, not both")
    if sys.stdin.isatty():
        sys.exit("This is started by the simulator's menu, which sends it the poses to move to.")
    if not CALIBRATION_FILE.exists():
        sys.exit(f"No calibration at {CALIBRATION_FILE}, so the sliders' limits are unknown. Run streamer/calibrate_leader.py first.")
    path = None
    if args.name:
        path = RECORDINGS / f"{args.name.removesuffix('.txt')}.txt"
        if path.exists():
            sys.exit(f"{path} already exists; pick another name.")
        path.parent.mkdir(parents=True, exist_ok=True)
    count = record(path, json.loads(CALIBRATION_FILE.read_text()), Goals(), args.hz, args.udp_port, args.exact)
    print(f"Saved {path} ({count} samples)" if path else "Finished.", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
