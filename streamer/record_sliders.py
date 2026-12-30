#!/usr/bin/env python3
import argparse
import contextlib
import json
import math
import socket
import sys
import time

import play_on_arm as P
from drive_arm import Goals
from stream_angles import CALIBRATION, HOST, JOINTS, PORT, RECORDINGS, format_sample, pace

SLIDER_SPEED = 40
SLIDER_ACCEL = 60
EXACT_SPEED = 1.25 * SLIDER_SPEED
GRIPPER_DEGREES = 122
DEGREE = [math.radians(1)] * 5 + [1 / GRIPPER_DEGREES]


def follow(pose: list[float], speed: list[float], wanted: list[float], hz: float) -> tuple[list[float], list[float]]:
    new_pose, new_speed = [], []
    for position, velocity, goal, degree in zip(pose, speed, wanted, DEGREE):
        fastest, max_change = SLIDER_SPEED * degree, SLIDER_ACCEL * degree / hz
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


def limits(calibration: dict) -> tuple[list[float], list[float]]:
    lows = P.to_angles([calibration[joint]["range_min"] + P.MARGIN_TICKS for joint in JOINTS], calibration)
    highs = P.to_angles([calibration[joint]["range_max"] - P.MARGIN_TICKS for joint in JOINTS], calibration)
    return lows, highs


def record(path, calibration: dict, goals, hz: float, udp_port: int, exact: bool = False) -> int:
    lows, highs = limits(calibration)
    rest = P.to_angles(P.rest_pose(calibration), calibration)
    pose, speed = list(rest), [0.0] * len(JOINTS)
    print("RANGES " + " ".join(f"{low:.5f} {high:.5f}" for low, high in zip(lows, highs)), flush=True)
    print("POSE " + " ".join(f"{value:.5f}" for value in pose), flush=True)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    poses = []
    sample_time = time.time()
    with path.open("x") if path else contextlib.nullcontext() as file:
        if file:
            file.write(
                "# so101-angles v1\n"
                f"# columns: seq t_unix_s {' '.join(joint + '_rad' for joint in JOINTS[:5])} gripper_0to1 read_ms\n"
                f"# recorded {time.strftime('%Y-%m-%dT%H:%M:%S%z')} at {hz:g} Hz\n"
                "# made with the simulator's sliders: a pretend arm, not measured on the real one\n"
                f"# calibration: {json.dumps(calibration)}\n"
            )

        def move_toward(target: list[float]) -> None:
            nonlocal pose, speed
            if exact:
                reach = [EXACT_SPEED * degree / hz for degree in DEGREE]
                pose = [goal if abs(goal - position) <= most else position + math.copysign(most, goal - position) for position, goal, most in zip(pose, target, reach)]
                return
            pose, speed = follow(pose, speed, target, hz)
            for joint, (low, high) in enumerate(zip(lows, highs)):
                if not low <= pose[joint] <= high:
                    pose[joint], speed[joint] = min(max(pose[joint], low), high), 0.0

        def save_sample(values: list[float], sample_time: float) -> None:
            line = format_sample(len(poses), sample_time, values)
            sock.sendto(line.encode(), (HOST, udp_port))
            if file:
                file.write(f"{line} 0.000\n")
            poses.append(values)

        wanted = rest
        try:
            for _ in pace(hz):
                asked = goals.poll()
                if asked is not None:
                    wanted = [min(max(goal, low), high) for goal, low, high in zip(asked, lows, highs)]
                if goals.done:
                    break
                move_toward(wanted)
                sample_time = time.time()
                save_sample(pose, sample_time)
        except KeyboardInterrupt:
            pass
        last = wanted if exact else rest
        for _ in pace(hz):
            if pose == last:
                break
            move_toward(last)
            sample_time += 1 / hz
            save_sample(pose, sample_time)
    return len(poses)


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
    if not CALIBRATION.exists():
        sys.exit(f"No calibration at {CALIBRATION}, so the sliders' limits are unknown. Run streamer/calibrate_leader.py first.")
    path = None
    if args.name:
        path = RECORDINGS / f"{args.name.removesuffix('.txt')}.txt"
        if path.exists():
            sys.exit(f"{path} already exists; pick another name.")
        path.parent.mkdir(parents=True, exist_ok=True)
    count = record(path, json.loads(CALIBRATION.read_text()), Goals(), args.hz, args.udp_port, args.exact)
    print(f"Saved {path} ({count} samples)" if path else "Finished.", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
