#!/usr/bin/env python3

import contextlib
import math
import os
import pathlib
import subprocess
import sys
import tempfile
import threading
import time

import play_on_arm
import record_sliders
import stream_angles
import test_play_on_arm

HERE = pathlib.Path(__file__).resolve().parent


def start(scratch: pathlib.Path, *arguments: str) -> tuple[subprocess.Popen, str]:
    child = subprocess.Popen(
        [sys.executable, str(scratch / "record_sliders.py"), *arguments, "--udp-port", "18499"],
        env={**os.environ, "SO101_JOINTS": (HERE.parent / "simulator" / "joint_map.txt").read_text()},
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
    )
    too_long = threading.Timer(40, child.kill)
    too_long.daemon = True
    too_long.start()
    return child, child.stdout.readline()


def finish(child: subprocess.Popen, said_first: str, last_pose: str = "") -> str:
    with contextlib.suppress(OSError):
        tell(child, f"{last_pose}q\n")
    with contextlib.suppress(OSError):
        child.stdin.close()
    output = said_first + child.stdout.read()
    child.wait()
    return output


def tell(child: subprocess.Popen, text: str) -> None:
    child.stdin.write(text)
    child.stdin.flush()


def is_near(pose: list[float], other: list[float]) -> bool:
    return all(abs(a - b) < 1e-4 for a, b in zip(pose, other))


def record_a_take(scratch):
    child, said_first = start(scratch, "made-up")
    asked = [0.6, -0.4, 0.3, 0.2, 0.5, 0.9]
    time.sleep(0.5)
    tell(child, " ".join(map(str, asked)) + "\n")
    time.sleep(1.2)
    tell(child, "9 9 9 9 9 9\n")
    time.sleep(0.8)
    output = finish(child, said_first)
    assert child.returncode == 0, output
    lines = output.strip().split("\n")
    assert lines[0].startswith("RANGES") and lines[1].startswith("POSE") and lines[-1].startswith("Saved"), output

    samples = stream_angles.load_session(scratch / "recordings" / "made-up.txt")
    rest = play_on_arm.to_angles(play_on_arm.rest_pose(test_play_on_arm.CAL), test_play_on_arm.CAL)
    lows, highs = record_sliders.limits(test_play_on_arm.CAL)
    poses = [values for _, values in samples]
    assert is_near(poses[0], rest), "must start folded at rest"
    assert is_near(poses[-1], rest), "must end back at rest"
    assert all(
        low - 1e-4 <= v <= high + 1e-4
        for pose in poses
        for v, low, high in zip(pose, lows, highs)
    ), "left the arm's range"
    moved = max(abs(pose[k] - rest[k]) for pose in poses for k in range(5))
    fastest = max(abs(math.degrees(b[k] - a[k])) * 120 for a, b in zip(poses, poses[1:]) for k in range(5))
    print(
        f"{len(samples)} samples, furthest joint moved {math.degrees(moved):.0f} degrees, fastest joint "
        f"{fastest:.0f} degrees/s,"
        " starts and ends at rest, stays inside the arm's range."
    )
    assert moved > math.radians(20) and fastest <= record_sliders.SLIDER_DEGREES_PER_SECOND + 1
    assert play_on_arm.at_rest(
        play_on_arm.to_ticks(poses[0], test_play_on_arm.CAL),
        test_play_on_arm.CAL,
    ), "play_on_arm.py must accept where it starts"
    return asked, rest


def move_without_saving(scratch, asked):
    before = sorted(f.name for f in (scratch / "recordings").iterdir())
    child, said_first = start(scratch, "--no-save")
    time.sleep(0.4)
    output = finish(child, said_first, " ".join(map(str, asked)) + "\n")
    assert child.returncode == 0 and output.strip().split("\n")[-1] == "Finished.", output
    assert sorted(f.name for f in (scratch / "recordings").iterdir()) == before, "--no-save wrote a file"
    print("--no-save: moved the pretend arm, went back to rest, wrote nothing.")
    return before


def record_to_a_whole_path(scratch, before):
    taken = scratch / "a world" / "recordings" / "made-up.txt"
    for code, words in ((0, f"Saved {taken}"), (1, "already exists")):
        child, said_first = start(scratch, str(taken))
        time.sleep(0.4)
        output = finish(child, said_first)
        assert child.returncode == code and words in output, output
    assert stream_angles.load_session(taken) and sorted(f.name for f in (scratch / "recordings").iterdir()) == before
    print("a whole path: saved there and nowhere else, and not over what is there.")


def go_exactly_where_it_is_sent(scratch, rest):
    child, said_first = start(scratch, "exactly", "--exact")
    time.sleep(0.4)
    near = [value - math.copysign(0.01, value) for value in rest[:5]] + [rest[5]]
    tell(child, " ".join(f"{value:.5f}" for value in near) + "\n")
    time.sleep(0.3)
    output = finish(child, said_first)
    assert child.returncode == 0, output
    poses = [values for _, values in stream_angles.load_session(scratch / "recordings" / "exactly.txt")]
    there = [k for k, pose in enumerate(poses) if is_near(pose, near)]
    assert there, "never got to the pose that was sent"
    leaving = max(k for k in range(there[0]) if is_near(poses[k], rest))
    cap = math.radians(record_sliders.EXACT_DEGREES_PER_SECOND) / 120
    assert there[0] - leaving <= 3, f"took {there[0] - leaving} samples to cover a hundredth of a radian"
    assert all(
        abs(poses[k][j] - poses[k - 1][j]) <= cap + 1e-5
        for k in range(1, there[0] + 1)
        for j in range(5)
    ), "faster than its cap"
    assert is_near(poses[-1], near), "must stop at the last pose it was sent, not find a way to rest of its own"
    print(
        f"--exact: reached the pose it was sent in {there[0] - leaving} samples, no faster than its cap, and "
        "stopped there."
    )
    return near


def finish_a_pose_sent_just_before_the_end(scratch, near, rest):
    child, said_first = start(scratch, "home", "--exact")
    time.sleep(0.4)
    tell(child, " ".join(f"{value:.5f}" for value in near) + "\n")
    time.sleep(0.3)
    output = finish(child, said_first, " ".join(f"{value:.5f}" for value in rest) + "\n")
    assert child.returncode == 0, output
    poses = [values for _, values in stream_angles.load_session(scratch / "recordings" / "home.txt")]
    assert any(is_near(pose, near) for pose in poses), "never got to the pose that was sent"
    assert is_near(poses[-1], rest), "a pose sent just before q must still be reached"
    print("--exact: a pose sent just before it is told to finish is still reached.")


def save_each_sample_at_once(scratch):
    path, seen = scratch / "cut-short.txt", []

    class LooksAtTheFile:
        done = False

        def poll(self):
            seen.append(sum(not line.startswith("#") for line in path.read_text().splitlines()))
            self.done = len(seen) > 20

    record_sliders.record(path, test_play_on_arm.CAL, LooksAtTheFile(), hz=120, udp_port=18499)
    assert seen == list(range(21)), f"a recording ended by force would lose samples, the file had {seen}"
    print("each sample is in the file before the next one, so a recording ended by force keeps them.")


def follow_within_speed_and_acceleration():
    hz = 120
    pose, speed, wanted = [0.0] * 6, [0.0] * 6, [1.0, -1.0, 0.5, 0.0, 0.002, 1.0]
    fastest = hardest = 0.0
    for step in range(2000):
        if step == 300:
            wanted = [-1.0, 1.0, 0.5, 0.3, 0.002, 0.0]
        nearer, quicker = record_sliders.follow(pose, speed, wanted, hz)
        for k in range(6):
            fastest = max(fastest, abs(quicker[k]) / record_sliders.DEGREE[k])
            if nearer[k] != wanted[k]:
                hardest = max(hardest, abs(quicker[k] - speed[k]) * hz / record_sliders.DEGREE[k])
            else:
                assert abs(speed[k]) / record_sliders.DEGREE[k] <= 2, "arrived at more than a crawl"
        pose, speed = nearer, quicker
    print(
        f"fastest {fastest:.1f} degrees/s (cap {record_sliders.SLIDER_DEGREES_PER_SECOND}), hardest change of speed "
        f"{hardest:.1f} degrees/s2"
        f" (limit {record_sliders.SLIDER_ACCEL})"
    )
    assert fastest <= record_sliders.SLIDER_DEGREES_PER_SECOND + 1e-6
    assert hardest <= record_sliders.SLIDER_ACCEL + 1e-6
    assert pose == wanted and speed == [0.0] * 6, (pose, speed)


def main():
    follow_within_speed_and_acceleration()
    with tempfile.TemporaryDirectory() as folder:
        scratch = pathlib.Path(folder)
        for script in ("record_sliders.py", "drive_arm.py", "play_on_arm.py", "stream_angles.py", "joint_zeros.py", "motor_log.py", "reference_calibration.txt"):
            (scratch / script).write_text((HERE / script).read_text())
        asked, rest = record_a_take(scratch)
        before = move_without_saving(scratch, asked)
        record_to_a_whole_path(scratch, before)
        near = go_exactly_where_it_is_sent(scratch, rest)
        finish_a_pose_sent_just_before_the_end(scratch, near, rest)
        save_each_sample_at_once(scratch)
    print("All record_sliders checks passed.")


if __name__ == "__main__":
    main()
