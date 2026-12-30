#!/usr/bin/env python3

import contextlib
import io
import math
import pathlib
import subprocess
import sys
import tempfile

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import make_demo  # noqa: E402
import play_on_arm  # noqa: E402
import stream_angles  # noqa: E402
import test_play_on_arm  # noqa: E402
from record_sliders import limits  # noqa: E402

DEMO = HERE / "recordings" / "demo.txt"
SIMULATOR = HERE.parent / "simulator" / "build" / "simulator"
failures = 0


def check(what: str, ok: bool, seen="") -> None:
    global failures
    failures += not ok
    seen = " | ".join(str(seen).split("\n"))
    print(f"{'ok  ' if ok else 'FAIL'}  {what}" + (f": {seen}" if seen != "" else ""))


def check_the_file():
    samples = stream_angles.load_session(DEMO)
    times, poses = [t for t, _ in samples], [values for _, values in samples]
    seconds = times[-1] - times[0]
    check("the demonstration loads", len(samples) > 1000, f"{len(samples)} samples, {seconds:.1f} s")
    check("it is between half a minute and a minute long", 30 <= seconds <= 60, f"{seconds:.1f} s")
    gaps = [b - a for a, b in zip(times, times[1:])]
    check(
        "its samples are a 120th of a second apart, every one",
        max(abs(gap - 1 / make_demo.HZ) for gap in gaps) < 2e-6,
        f"{min(gaps) * 1000:.4f} to {max(gaps) * 1000:.4f} ms",
    )
    rows = [line.split() for line in DEMO.read_text().splitlines() if line and not line.startswith("#")]
    check(
        "numbered from 0, nine fields each",
        [int(row[0]) for row in rows] == list(range(len(rows))) and all(len(row) == 9 for row in rows),
    )
    check(
        "its header says it is made up, not measured",
        any("made-up" in line and "not measured" in line for line in DEMO.read_text().splitlines()[:5]),
    )
    return poses


def check_that_it_starts_and_ends_at_rest(poses):
    rest = play_on_arm.to_angles(play_on_arm.rest_pose(test_play_on_arm.CAL), test_play_on_arm.CAL)
    check("it starts folded at rest", max(abs(a - b) for a, b in zip(poses[0], rest)) < 1e-4, poses[0])
    check("it ends folded at rest", max(abs(a - b) for a, b in zip(poses[-1], rest)) < 1e-4, poses[-1])
    check(
        "play_on_arm.py accepts where it starts",
        play_on_arm.at_rest(play_on_arm.to_ticks(poses[0], test_play_on_arm.CAL), test_play_on_arm.CAL),
    )
    check(
        "... and where it ends, so the arm is let go at rest",
        play_on_arm.at_rest(play_on_arm.to_ticks(poses[-1], test_play_on_arm.CAL), test_play_on_arm.CAL),
    )


def check_that_it_stays_in_range(poses):
    lows, highs = limits(test_play_on_arm.CAL)
    inside = min(min(v - low, high - v) for pose in poses for v, low, high in zip(pose, lows, highs))
    check(
        "every joint stays inside its calibrated range throughout",
        inside >= -1e-6,
        f"nearest to a limit: {inside:.5f}",
    )
    ticks = [play_on_arm.to_ticks(pose, test_play_on_arm.CAL) for pose in poses]
    check(
        "... also as the encoder ticks the servos are sent",
        all(
            test_play_on_arm.CAL[j]["range_min"] <= tick <= test_play_on_arm.CAL[j]["range_max"]
            for pose in ticks
            for j, tick in zip(stream_angles.JOINTS, pose)
        ),
    )
    return highs, lows


def check_its_speeds_and_travel(poses, highs, lows):
    degree = [math.radians(1)] * 5 + [1 / make_demo.GRIPPER_DEGREES]
    for k, (joint, cap) in enumerate(zip(stream_angles.JOINTS, make_demo.FASTEST)):
        fastest = max(abs(b[k] - a[k]) for a, b in zip(poses, poses[1:])) * make_demo.HZ / degree[k]
        check(f"{joint} never goes faster than its cap", fastest <= cap * 1.02, f"{fastest:.1f} of {cap} degrees/s")
    check(
        "no joint outruns what play_on_arm.py will follow",
        all(cap <= play_on_arm.PLAY_DEGREES_PER_SECOND for cap in make_demo.FASTEST),
        f"playback follows up to {play_on_arm.PLAY_DEGREES_PER_SECOND} degrees/s",
    )
    for k, joint in enumerate(stream_angles.JOINTS):
        swing = (max(pose[k] for pose in poses) - min(pose[k] for pose in poses)) / degree[k]
        travel = (highs[k] - lows[k]) / degree[k]
        check(
            f"it shows off {joint}: at least half of its travel",
            swing >= 0.5 * travel,
            f"{swing:.0f} of {travel:.0f} degrees",
        )
    still = sum(1 for a, b in zip(poses, poses[1:]) if a == b) / len(poses)
    check("the arm is moving for most of it", still < 0.35, f"standing still {still * 100:.0f}% of the time")


def check_that_nothing_is_touched():
    if SIMULATOR.exists():
        checked = subprocess.run([str(SIMULATOR), "--check-table", str(DEMO)], capture_output=True, text=True)
        check(
            "the model of the arm stays clear of the table in every sample",
            checked.returncode == 0 and "stays clear of the table" in checked.stdout,
            checked.stdout.strip().split(": ")[-1],
        )
        checked = subprocess.run([str(SIMULATOR), "--check-self", str(DEMO)], capture_output=True, text=True)
        check(
            "... and clear of itself",
            checked.returncode == 0 and "stays clear of itself" in checked.stdout,
            checked.stdout.strip().split(": ")[-1],
        )
    else:
        print("skip  the table check: the simulator has not been built")


def check_that_the_script_makes_it():
    with tempfile.TemporaryDirectory() as folder:
        kept = make_demo.RECORDINGS
        make_demo.RECORDINGS = pathlib.Path(folder)
        try:
            with contextlib.redirect_stdout(io.StringIO()) as said:
                code = make_demo.main()
        finally:
            make_demo.RECORDINGS = kept
        made = (pathlib.Path(folder) / "demo.txt").read_text()
        check("make_demo.py runs and is content with what it makes", code == 0, said.getvalue().strip().split("\n")[-1])
        check(
            "it makes exactly the demonstration that is there",
            made == DEMO.read_text(),
            f"{len(made)} characters made, {len(DEMO.read_text())} there",
        )
        check("it does not touch the real one while being tested", DEMO.exists())


def main() -> int:
    if not DEMO.exists():
        sys.exit(f"No demonstration at {DEMO}. Make it with: python streamer/make_demo.py")
    poses = check_the_file()
    check_that_it_starts_and_ends_at_rest(poses)
    highs, lows = check_that_it_stays_in_range(poses)
    check_its_speeds_and_travel(poses, highs, lows)
    check_that_nothing_is_touched()
    check_that_the_script_makes_it()
    if failures:
        print(f"\n{failures} checks FAILED.")
        return 1
    print("\nAll demonstration checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
