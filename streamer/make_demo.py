#!/usr/bin/env python3
import json
import math
import pathlib
import subprocess
import sys

import play_on_arm as P
from record_sliders import GRIPPER_DEGREES, limits
from stream_angles import JOINTS, MEASURED_WITH, RECORDINGS, format_sample

NAME = "demo"
HZ = 120
FIRST_SAMPLE_TIME = 1_796_500_000.0
FASTEST = [55, 42, 52, 80, 110, 110]
SMOOTHING_SECONDS = 0.2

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


def as_sample(pose) -> list[float]:
    return [math.radians(angle) for angle in pose[:5]] + [pose[5]]


def curve(knots: list[list[float]], times: list[float], stops: list[bool], t: float) -> list[float]:
    arrival = max(1, min(len(times) - 1, next((knot for knot, knot_time in enumerate(times) if knot_time >= t), len(times) - 1)))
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


def main() -> int:
    calibration = MEASURED_WITH
    rest = P.to_angles(P.rest_pose(calibration), calibration)
    lows, highs = limits(calibration)
    degree = [math.radians(1)] * 5 + [1 / GRIPPER_DEGREES]

    knots, stops, stay_seconds = [], [], []
    for pose in POSES:
        values = list(rest) if pose[0] == "rest" else as_sample(pose)
        for joint, value, low, high in zip(JOINTS, values, lows, highs):
            if not low - 1e-9 <= value <= high + 1e-9:
                sys.exit(f"{pose}: {joint} is outside the arm's calibrated range.")
        stay = pose[-1]
        knots.append(values)
        stops.append(stay is not None)
        stay_seconds.append(stay or 0)

    def with_stays(spans: list[float]):
        times, points, halts = [0.0], [knots[0]], [stops[0]]
        for i in range(len(knots)):
            if i:
                times.append(times[-1] + spans[i - 1])
                points.append(knots[i])
                halts.append(stops[i])
            if stay_seconds[i]:
                times.append(times[-1] + stay_seconds[i])
                points.append(knots[i])
                halts.append(True)
        return times, points, halts

    def seconds_at_full_speed(a, b) -> float:
        return max(abs(q - p) / (unit * fastest) for p, q, unit, fastest in zip(a, b, degree, FASTEST))

    spans = [max(0.3, 1.25 * seconds_at_full_speed(a, b)) for a, b in zip(knots, knots[1:])]
    for _ in range(6):
        times, points, halts = with_stays(spans)
        samples = [curve(points, times, halts, sample / HZ) for sample in range(round(times[-1] * HZ) + 1)]
        starts = [0.0]
        for i, span in enumerate(spans):
            starts.append(starts[-1] + stay_seconds[i] + span)
        worst_overspeed = [0.0] * len(spans)
        for sample in range(1, len(samples)):
            move = max(0, min(len(spans) - 1, next((i for i, at in enumerate(starts) if at > sample / HZ), len(starts)) - 1))
            worst_overspeed[move] = max(worst_overspeed[move], seconds_at_full_speed(samples[sample - 1], samples[sample]) * HZ)
        if max(worst_overspeed) <= 1.0:
            break
        spans = [span * max(1.0, 1.03 * over) for span, over in zip(spans, worst_overspeed)]

    width = round(SMOOTHING_SECONDS * HZ / 2)
    padded = [samples[0]] * width + samples + [samples[-1]] * width
    samples = [
        [sum(padded[sample + offset][joint] for offset in range(2 * width + 1)) / (2 * width + 1) for joint in range(6)]
        for sample in range(len(samples))
    ]
    samples[0], samples[-1] = list(rest), list(rest)

    for values in samples:
        for joint, value, low, high in zip(JOINTS, values, lows, highs):
            assert low - 1e-6 <= value <= high + 1e-6, f"{joint} leaves the arm's range"
    assert P.at_rest(P.to_ticks(samples[0], calibration), calibration), "must start at rest"
    assert P.at_rest(P.to_ticks(samples[-1], calibration), calibration), "must end at rest"
    speeds = [max(abs(b[joint] - a[joint]) * HZ / degree[joint] for a, b in zip(samples, samples[1:])) for joint in range(6)]
    accelerations = [max(abs(c[joint] - 2 * b[joint] + a[joint]) * HZ * HZ / degree[joint] for a, b, c in zip(samples, samples[1:], samples[2:])) for joint in range(6)]
    for joint, speed, fastest, acceleration in zip(JOINTS, speeds, FASTEST, accelerations):
        assert speed <= fastest * 1.02, f"{joint} reaches {speed:.0f} degrees/s, over its cap of {fastest}"
        print(f"  {joint:14s} fastest {speed:5.1f} degrees/s (cap {fastest}), hardest change of speed {acceleration:5.0f} degrees/s2")

    path = RECORDINGS / f"{NAME}.txt"
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w") as file:
        file.write(
            "# so101-angles v1\n"
            f"# columns: seq t_unix_s {' '.join(joint + '_rad' for joint in JOINTS[:5])} gripper_0to1 read_ms\n"
            f"# made by streamer/make_demo.py at {HZ} Hz: a made-up demonstration, not measured on the real arm\n"
            f"# calibration: {json.dumps(calibration)}\n"
        )
        for sample, values in enumerate(samples):
            file.write(f"{format_sample(sample, FIRST_SAMPLE_TIME + sample / HZ, values)} 0.000\n")
    print(f"Saved {path}: {len(samples)} samples, {(len(samples) - 1) / HZ:.1f} s.")

    simulator = pathlib.Path(__file__).resolve().parent.parent / "simulator" / "build" / "simulator"
    if simulator.exists():
        checked = subprocess.run([str(simulator), "--check-table", str(path)], capture_output=True, text=True)
        said = checked.stdout.strip().split("\n")[-1] if checked.stdout.strip() else ""
        if ": " in said and "table" in said:
            print("Table: " + said.split(": ", 1)[1])
            return checked.returncode
    return 0


if __name__ == "__main__":
    sys.exit(main())
