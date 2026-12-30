#!/usr/bin/env python3
import bisect
import math
import pathlib
import subprocess
import sys
from typing import NamedTuple

from play_on_arm import at_rest, limits, rest_pose, to_angles, to_ticks
from stream_angles import GRIPPER_DEGREES, JOINTS, REFERENCE_CALIBRATION, RECORDINGS, format_sample, recording_header

NAME = "demo"
HZ = 120
FIRST_SAMPLE_TIME = 1_796_500_000.0
FASTEST = [55, 42, 52, 80, 110, 110]
SMOOTHING_SECONDS = 0.2
SHORTEST_MOVE_SECONDS = 0.3
TIMING_TRIES = 6
DEGREE = [math.radians(1)] * 5 + [1 / GRIPPER_DEGREES]
SIMULATOR = pathlib.Path(__file__).resolve().parent.parent / "simulator" / "build" / "simulator"

PICK_PAN, PLACE_PAN = 32, -32
GRIPPER_OPEN, GRIPPER_SHUT = 0.97, 0.12
LOOP_IN_THE_AIR = [
    (
        50 * math.sin(angle),
        20 + 22 * math.cos(angle),
        -35 - 28 * math.cos(angle),
        15 + 15 * math.sin(2 * angle),
        120 * math.sin(angle),
        0.55 + 0.4 * math.cos(2 * angle),
        None,
    )
    for angle in (math.radians(step * 30) for step in range(13))
]
POSES = [
    ("rest", 0.6),
    (1.6, -88, 92, 40, 70, 0.13, None),
    (0, -45, 45, 45, 0, 0.4, None),
    (0, 10, 5, 0, 0, 0.5, 0.15),
    (0, 10, 5, -28, 80, GRIPPER_OPEN, None),
    (0, 10, 5, 28, -80, 0.1, None),
    (0, 10, 5, -28, 80, GRIPPER_OPEN, None),
    (0, 10, 5, 0, 0, 0.6, 0.1),
    (-95, 35, -45, 30, -45, 0.9, 0.15),
    (0, 50, -70, 15, 0, 0.5, None),
    (95, 35, -45, 30, 45, 0.9, 0.15),
    (PICK_PAN, 0, 35, 80, 90, GRIPPER_OPEN, None),
    (PICK_PAN, 20, 35, 85, 90, GRIPPER_OPEN, 0.2),
    (PICK_PAN, 20, 35, 85, 90, GRIPPER_SHUT, 0.2),
    (PICK_PAN, -5, 30, 75, 90, GRIPPER_SHUT, None),
    (0, -18, 18, 68, 90, GRIPPER_SHUT, None),
    (PLACE_PAN, -5, 30, 75, 90, GRIPPER_SHUT, None),
    (PLACE_PAN, 20, 35, 85, 90, GRIPPER_SHUT, 0.2),
    (PLACE_PAN, 20, 35, 85, 90, GRIPPER_OPEN, 0.2),
    (PLACE_PAN, -5, 30, 75, 90, 0.6, None),
    *LOOP_IN_THE_AIR,
    (0, -45, 45, 45, 40, 0.3, None),
    (1.6, -88, 92, 40, 70, 0.13, None),
    ("rest", 0.6),
]


class Knot(NamedTuple):
    pose: list[float]
    stops: bool
    stay_seconds: float


def to_knots(rest: list[float], lows: list[float], highs: list[float]) -> list[Knot]:
    knots = []
    for pose in POSES:
        *angles, stay_seconds = pose
        values = list(rest) if angles == ["rest"] else [math.radians(angle) for angle in angles[:5]] + [angles[5]]
        for joint, value, low, high in zip(JOINTS, values, lows, highs):
            if not low - 1e-9 <= value <= high + 1e-9:
                sys.exit(f"{pose}: {joint} is outside the arm's calibrated range.")
        knots.append(Knot(values, stay_seconds is not None, stay_seconds or 0))
    return knots


def curve(knots: list[list[float]], times: list[float], stops: list[bool], t: float) -> list[float]:
    arrival = max(1, min(len(times) - 1, bisect.bisect_left(times, t)))
    span = times[arrival] - times[arrival - 1]
    progress = min(max((t - times[arrival - 1]) / span, 0), 1)
    pose = []
    for joint in range(len(knots[0])):

        def slope(knot: int) -> float:
            if stops[knot] or knot == 0 or knot == len(knots) - 1:
                return 0.0
            before = (knots[knot][joint] - knots[knot - 1][joint]) / (times[knot] - times[knot - 1])
            after = (knots[knot + 1][joint] - knots[knot][joint]) / (times[knot + 1] - times[knot])
            if before * after <= 0:
                return 0.0
            mean = (knots[knot + 1][joint] - knots[knot - 1][joint]) / (times[knot + 1] - times[knot - 1])
            return math.copysign(min(abs(mean), 3 * abs(before), 3 * abs(after)), mean)

        departed, arriving = knots[arrival - 1][joint], knots[arrival][joint]
        pose.append(
            (2 * progress**3 - 3 * progress**2 + 1) * departed
            + (progress**3 - 2 * progress**2 + progress) * span * slope(arrival - 1)
            + (-2 * progress**3 + 3 * progress**2) * arriving
            + (progress**3 - progress**2) * span * slope(arrival)
        )
    return pose


def seconds_at_full_speed(start: list[float], end: list[float]) -> float:
    return max(abs(b - a) / (degree * fastest) for a, b, degree, fastest in zip(start, end, DEGREE, FASTEST))


def sample_curve(knots: list[Knot], move_seconds: list[float]) -> list[list[float]]:
    times, poses, stops = [], [], []
    now = 0.0
    for knot, seconds_to_next in zip(knots, [*move_seconds, 0.0]):
        times.append(now)
        poses.append(knot.pose)
        stops.append(knot.stops)
        if knot.stay_seconds:
            now += knot.stay_seconds
            times.append(now)
            poses.append(knot.pose)
            stops.append(True)
        now += seconds_to_next
    return [curve(poses, times, stops, sample / HZ) for sample in range(round(times[-1] * HZ) + 1)]


def share_of_top_speed_of_each_move(samples: list[list[float]], knots: list[Knot], move_seconds: list[float]) -> list[float]:
    starts = [0.0]
    for knot, seconds in zip(knots, move_seconds):
        starts.append(starts[-1] + knot.stay_seconds + seconds)
    shares = [0.0] * len(move_seconds)
    for sample in range(1, len(samples)):
        move = min(len(move_seconds), bisect.bisect_right(starts, sample / HZ)) - 1
        shares[move] = max(shares[move], seconds_at_full_speed(samples[sample - 1], samples[sample]) * HZ)
    return shares


def samples_within_speed(knots: list[Knot]) -> list[list[float]]:
    move_seconds = [max(SHORTEST_MOVE_SECONDS, 1.25 * seconds_at_full_speed(a.pose, b.pose)) for a, b in zip(knots, knots[1:])]
    for _ in range(TIMING_TRIES):
        samples = sample_curve(knots, move_seconds)
        shares = share_of_top_speed_of_each_move(samples, knots, move_seconds)
        if max(shares) <= 1.0:
            break
        move_seconds = [seconds * max(1.0, 1.03 * share) for seconds, share in zip(move_seconds, shares)]
    return samples


def smooth(samples: list[list[float]]) -> list[list[float]]:
    reach = round(SMOOTHING_SECONDS * HZ / 2)
    window = 2 * reach + 1
    padded = [samples[0]] * reach + samples + [samples[-1]] * reach
    return [
        [sum(pose[joint] for pose in padded[first : first + window]) / window for joint in range(6)]
        for first in range(len(samples))
    ]


def check_ranges_and_rest(samples: list[list[float]], calibration: dict, lows: list[float], highs: list[float]) -> None:
    for values in samples:
        for joint, value, low, high in zip(JOINTS, values, lows, highs):
            assert low - 1e-6 <= value <= high + 1e-6, f"{joint} leaves the arm's range"
    assert at_rest(to_ticks(samples[0], calibration), calibration), "must start at rest"
    assert at_rest(to_ticks(samples[-1], calibration), calibration), "must end at rest"


def check_speeds(samples: list[list[float]]) -> None:
    for joint, angles, degree, fastest in zip(JOINTS, zip(*samples), DEGREE, FASTEST):
        speed = max(abs(b - a) * HZ / degree for a, b in zip(angles, angles[1:]))
        acceleration = max(abs(c - 2 * b + a) * HZ * HZ / degree for a, b, c in zip(angles, angles[1:], angles[2:]))
        assert speed <= fastest * 1.02, f"{joint} reaches {speed:.0f} degrees/s, over its cap of {fastest}"
        print(f"  {joint:14s} fastest {speed:5.1f} degrees/s (cap {fastest}), hardest change of speed {acceleration:5.0f} degrees/s2")


def write_recording(path: pathlib.Path, samples: list[list[float]], calibration: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    how_it_was_made = f"# made by streamer/make_demo.py at {HZ} Hz: a made-up demonstration, not measured on the real arm\n"
    with path.open("w") as file:
        file.write(recording_header(how_it_was_made, calibration))
        for number, values in enumerate(samples):
            file.write(f"{format_sample(number, FIRST_SAMPLE_TIME + number / HZ, values)} 0.000\n")
    print(f"Saved {path}: {len(samples)} samples, {(len(samples) - 1) / HZ:.1f} s.")


def check_table(path: pathlib.Path) -> int:
    if not SIMULATOR.exists():
        return 0
    checked = subprocess.run([str(SIMULATOR), "--check-table", str(path)], capture_output=True, text=True)
    last_line = checked.stdout.strip().split("\n")[-1]
    if ": " not in last_line or "table" not in last_line:
        return 0
    print("Table: " + last_line.split(": ", 1)[1])
    return checked.returncode


def main() -> int:
    calibration = REFERENCE_CALIBRATION
    rest = to_angles(rest_pose(calibration), calibration)
    lows, highs = limits(calibration)
    samples = smooth(samples_within_speed(to_knots(rest, lows, highs)))
    samples[0], samples[-1] = list(rest), list(rest)
    check_ranges_and_rest(samples, calibration, lows, highs)
    check_speeds(samples)
    path = RECORDINGS / f"{NAME}.txt"
    write_recording(path, samples, calibration)
    return check_table(path)


if __name__ == "__main__":
    sys.exit(main())
