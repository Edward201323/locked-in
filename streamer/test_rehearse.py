#!/usr/bin/env python3

import concurrent.futures
import contextlib
import io
import json
import math
import os
import pathlib
import random
import subprocess
import sys
import tempfile

import test_play_on_arm as T
from stream_angles import JOINTS, format_sample, load_session, parse_sample

HERE = pathlib.Path(__file__).resolve().parent
GRIPPER_DEGREES = 122
FASTEST_DEGREES_PER_SECOND = {"folding": 30, "to the start": 45, "playing": 120}
GOALS_PER_SECOND = 60
ROUNDING_DEGREES = 0.2
REST_DEGREES = [1.6, -94.2, 96.7, 78.7, 86.4, 0.13 * GRIPPER_DEGREES]
LYING = [2046, 1500, 2500, 2800, 2010, 2045]


class PromptBus(T.FakeBus):
    def _advance(self):
        super()._advance()
        if self.stiff and None not in self.goal: self.position = [float(goal) for goal in self.goal]


def in_degrees(values):
    return [math.degrees(value) for value in values[:5]] + [values[5] * GRIPPER_DEGREES]


def farthest(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def write(path, samples, header="", footer=""):
    lines = [format_sample(number, seconds, values) + " 0.000" for number, (seconds, values) in enumerate(samples)]
    path.write_text("# so101-angles v1\n" + header + "\n".join(lines) + "\n" + footer)


def rehearse(path, start, calibration_file=None, packages=""):
    command = [sys.executable, str(HERE / "rehearse.py"), str(path), *(f"{value:.5f}" for value in start)]
    settings = {**os.environ, "PYTHONPATH": os.pathsep.join(filter(None, (packages, os.environ.get("PYTHONPATH"))))}
    if calibration_file: settings["SO101_CALIBRATION"] = str(calibration_file)
    done = subprocess.run(command, capture_output=True, text=True, env=settings)
    poses = [parse_sample(line)[1:] for line in done.stdout.splitlines() if not line.startswith("#")]
    return done, [(seconds - poses[0][0], in_degrees(values)) for seconds, values in poses]


def told_by_the_real_program(path, start, bus_kind, calibration=T.CAL):
    before, T.FakeBus = T.FakeBus, bus_kind
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            samples = T.play_on_arm.on_this_arm(load_session(path), T.play_on_arm.made_with(path), calibration)
            bus, code, _ = T.run("the real program", start, samples, from_anywhere=True, calibration=calibration)
    finally:
        T.FakeBus = before
    assert code == 0, bus.output
    return [in_degrees(T.angles(ticks, calibration)) for ticks in bus.sent]


def without_repeats(poses):
    return [pose for pose, before in zip(poses, [None, *poses]) if pose != before]


def random_moves(chance):
    poses = [[chance.uniform(900, 3200) for _ in range(6)] for _ in range(chance.randint(2, 6))]
    samples, seconds = [], 1000.0
    for a, b in zip(poses, poses[1:]):
        count = chance.choice((6, 30, 120, 360))
        for k in range(count):
            samples.append((seconds, T.angles([x + (y - x) * k / count for x, y in zip(a, b)])))
            seconds += 1 / 120
    return samples


def check_against_the_real_program(folder, name, samples, start):
    path = folder / f"{name}.txt"
    write(path, samples)
    _, screen = rehearse(path, T.angles(start))
    prompt = told_by_the_real_program(path, start, PromptBus)
    assert len(screen) == len(prompt) + 1, (name, len(screen), len(prompt))
    worst = max(farthest(pose, goal) for (_, pose), goal in zip(screen[1:], prompt))
    assert worst < 0.01, f"{name}: the screen is {worst:.2f} degrees from what the real arm is sent"
    assert farthest(screen[0][1], in_degrees(T.angles(start))) < ROUNDING_DEGREES, "it must begin where the arm stands"
    assert farthest(screen[-1][1], REST_DEGREES) < 2, "it must end at rest"
    assert all(abs(seconds - k / GOALS_PER_SECOND) < 1e-3 for k, (seconds, _) in enumerate(screen)), "60 goals a second"
    steps = [farthest(a[1], b[1]) * GOALS_PER_SECOND for a, b in zip(screen, screen[1:])]
    rounding = ROUNDING_DEGREES * GOALS_PER_SECOND / 2
    assert max(steps) < FASTEST_DEGREES_PER_SECOND["playing"] + rounding, (name, max(steps))
    return path, screen, steps


def check_a_sluggish_arm_is_sent_the_same(path, screen, samples):
    sluggish = without_repeats(told_by_the_real_program(path, T.REST, T.FakeBus))
    shown = without_repeats([pose for _, pose in screen[1:]])
    length = round((samples[-1][0] - samples[0][0]) * GOALS_PER_SECOND) // 2
    assert all(farthest(a, b) < 0.01 for a, b in zip(sluggish[:length], shown[:length]))


def check_fast_and_slow(folder):
    flick = T.recording(T.REST, flick=True)
    path, screen, _ = check_against_the_real_program(folder, "flick", flick, T.REST)
    check_a_sluggish_arm_is_sent_the_same(path, screen, flick)
    recorded = [(seconds - flick[0][0], in_degrees(values)) for seconds, values in flick]

    def behind_if_it_began_at(step):
        during_it = [(seconds - step / GOALS_PER_SECOND, pose) for seconds, pose in screen[step:]]
        return [(at, recorded[round(at * 120)][1][0] - pose[0]) for at, pose in during_it if at < recorded[-1][0]]

    def farthest_before_the_flick(behind):
        return max(abs(lag) for at, lag in behind if at < 4.9)

    behind = min(map(behind_if_it_began_at, range(GOALS_PER_SECOND)), key=farthest_before_the_flick)
    assert 45 < max(lag for _, lag in behind) < 60, max(lag for _, lag in behind)
    assert farthest_before_the_flick(behind) < 1, "slow moves are followed at once"


def check_the_way_there(folder):
    far = T.recording([2400, 1700, 2000, 2000, 2010, 2045])
    _, screen, steps = check_against_the_real_program(folder, "far", far, LYING)
    at_rest = next(k for k, (_, pose) in enumerate(screen) if farthest(pose, REST_DEGREES) < 2)
    at_start = next(k for k, (_, pose) in enumerate(screen) if k > at_rest and farthest(pose, in_degrees(far[0][1])) < 2)
    rounding = ROUNDING_DEGREES * GOALS_PER_SECOND / 2
    assert 20 < max(steps[:at_rest]) < FASTEST_DEGREES_PER_SECOND["folding"] + rounding, max(steps[:at_rest])
    assert 35 < max(steps[at_rest:at_start]) < FASTEST_DEGREES_PER_SECOND["to the start"] + rounding, max(steps[at_rest:at_start])


def check_another_calibration(folder):
    path, file = folder / "recalibrated.txt", folder / "calibration.json"
    write(path, T.recording(T.REST, come_back=True))
    file.write_text(json.dumps(T.NEW_CALIBRATION))
    start = T.in_ticks_of(T.REST, T.NEW_CALIBRATION)
    _, screen = rehearse(path, T.angles(start, T.NEW_CALIBRATION), file)
    goals = told_by_the_real_program(path, start, PromptBus, T.NEW_CALIBRATION)
    assert len(screen) == len(goals) + 1 and max(farthest(pose, goal) for (_, pose), goal in zip(screen[1:], goals)) < 0.01


def check_what_it_refuses(folder):
    path = folder / "grabbed.txt"
    world = "#w scene <part follows_arm=\"true\" joints_by=\"sliders\"/>\n#w tied 0 0\n#w made_by 0 0 "
    for maker, is_played in (("sliders", True), ("grab", False)):
        write(path, T.recording(T.REST, seconds=1), footer=world + maker + "\n")
        done, poses = rehearse(path, T.angles(T.REST))
        assert (done.returncode == 0, bool(poses)) == (is_played, is_played), (maker, done.stderr)
    assert "stays on the screen" in done.stderr
    path.write_text("# so101-angles v1\n")
    done, poses = rehearse(path, T.angles(T.REST))
    assert done.returncode and not poses


def check_it_never_opens_the_real_arm(folder):
    packages = folder / "packages"
    packages.mkdir()
    for name in ("lerobot", "serial", "scservo_sdk"):
        (packages / f"{name}.py").write_text("import os\nos._exit(9)\n")
    path = folder / "demo.txt"
    write(path, T.recording(T.REST, seconds=1))
    done, poses = rehearse(path, T.angles(T.REST), packages=str(packages))
    assert done.returncode == 0 and poses, "a rehearsal must not load what talks to the motors"


def main():
    chance = random.Random(28)
    with tempfile.TemporaryDirectory() as made:
        folder = pathlib.Path(made)
        check_fast_and_slow(folder)
        check_the_way_there(folder)
        check_another_calibration(folder)
        check_what_it_refuses(folder)
        check_it_never_opens_the_real_arm(folder)
        for number in range(12):
            start = T.REST if number % 2 else [chance.randint(T.CAL[joint]["range_min"] + 30, T.CAL[joint]["range_max"] - 30) for joint in JOINTS]
            check_against_the_real_program(folder, f"random {number}", random_moves(chance), start)
    print("The screen gets what the real arm gets.")


if __name__ == "__main__":
    main()
