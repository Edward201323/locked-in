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
SHUT = T.CAL["gripper"]["range_min"]
LYING = [2046, 1500, 2500, 2800, 2010, 2045]


class PromptBus(T.FakeBus):
    def _advance(self):
        super()._advance()
        if self.stiff and None not in self.goal: self.position = [float(goal) for goal in self.goal]


class HoldingBus(PromptBus):
    width, has_opened, is_between = 0, False, True

    def _advance(self):
        super()._advance()
        if not self.stiff or None in self.goal: return
        is_wider = self.goal[5] > self.width
        self.is_between = self.is_between and not (is_wider and self.holds)
        self.has_opened = self.has_opened or is_wider
        self.holds = self.has_opened and self.is_between and not is_wider
        if self.holds: self.position[5] = self.width

    holds = False


def in_degrees(values):
    return [math.degrees(value) for value in values[:5]] + [values[5] * GRIPPER_DEGREES]


def farthest(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def write(path, samples, header="", footer=""):
    lines = [format_sample(number, seconds, values) + " 0.000" for number, (seconds, values) in enumerate(samples)]
    path.write_text("# so101-angles v1\n" + header + "\n".join(lines) + "\n" + footer)


def rehearse(path, start, calibration=T.CAL, jaw=None):
    calibration_file = path.with_suffix(".json")
    calibration_file.write_text(json.dumps(calibration))
    command = [sys.executable, str(HERE / "rehearse.py"), str(path), *(f"{value:.15f}" for value in start), *([] if jaw is None else [f"--jaw={jaw}"])]
    done = subprocess.run(command, capture_output=True, text=True, env={**os.environ, "SO101_CALIBRATION": str(calibration_file)})
    return done, moves_in(done.stdout)


def moves_in(text):
    poses = [parse_sample(line)[1:] for line in text.splitlines() if len(line.split()) > 6 and not line.startswith("#")]
    return [(seconds - poses[0][0], in_degrees(values)) for seconds, values in poses]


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
    return path, *check_the_same_is_sent(name, path, start, rehearse(path, T.angles(start))[1])


def check_the_same_is_sent(name, path, start, screen):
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
    return screen, steps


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
    path = folder / "recalibrated.txt"
    write(path, T.recording(T.REST, come_back=True))
    start = T.in_ticks_of(T.REST, T.NEW_CALIBRATION)
    _, screen = rehearse(path, T.angles(start, T.NEW_CALIBRATION), T.NEW_CALIBRATION)
    goals = told_by_the_real_program(path, start, PromptBus, T.NEW_CALIBRATION)
    assert len(screen) == len(goals) + 1 and max(farthest(pose, goal) for (_, pose), goal in zip(screen[1:], goals)) < 0.01


def closing(to, opens_again_to=None):
    far = [T.REST[0] + 300, T.REST[1] + 900, T.REST[2] - 1000, T.REST[3] - 500, T.REST[4], T.REST[5] + 500]
    samples = []
    for k in range(600):
        t = k / 120
        pose = [a + (b - a) * min(t / 2, 1) for a, b in zip(T.REST, far)]
        pose[1] -= 300 * max(t - 4, 0)
        if t > 3: pose[5] = max(to, far[5] - 900 * (t - 3))
        if opens_again_to and t > 4: pose[5] = min(opens_again_to, to + 900 * (t - 4))
        samples.append((t, T.angles(pose)))
    return samples


def check_the_way_home_while_it_holds(folder):
    endings = {
        "shut": ((SHUT + 5,), (60, 100, 160)),
        "half shut": ((SHUT + 200,), (260, 300, 360)),
        "opening a little": ((SHUT + 5, SHUT + 90), (110, 140, 165)),
        "opened again": ((SHUT + 5, SHUT + 500), (60, 100, 160)),
    }
    for name, (jaw, widths) in endings.items():
        path = folder / f"{name}.txt"
        write(path, closing(*jaw))
        done, screen = rehearse(path, T.angles(T.REST))
        check_the_same_is_sent(name, path, T.REST, screen)
        begins = float(done.stdout.split("# way_home_begins ")[1].split()[0]) + 1 / GOALS_PER_SECOND
        assert ("# may_hold_something" in done.stdout) == (name in ("shut", "opening a little")), name
        for width in widths:
            HoldingBus.width = SHUT + width
            _, shown = rehearse(path, T.angles(T.REST), jaw=T.angles([*T.REST[:5], SHUT + width])[5])
            held = told_by_the_real_program(path, T.REST, HoldingBus)
            assert len(shown) == len(held) + 1, (name, width, len(shown), len(held))
            worst = max(farthest(a, b) for (_, a), b in zip(shown[1:], held))
            assert worst < 0.01, f"{name}: with {width} ticks between the fingers it is {worst:.2f} degrees from what the real arm is sent"
            part_at = next((seconds for (seconds, a), (_, b) in zip(screen, shown) if a != b), None)
            if part_at is None:
                assert name in ("half shut", "opened again"), f"{name}: with {width} ticks between the fingers it goes home the same way"
            else:
                assert begins < part_at < begins + 1.5 / GOALS_PER_SECOND, f"{name}: the ways part after {part_at:.3f} s, and the way home begins after {begins:.3f}"


def check_what_it_refuses(folder):
    path = folder / "grabbed.txt"
    world = "#w scene <part follows_arm=\"true\" joints_by=\"sliders\"/>\n#w tied 0 0\n#w made_by 0 0 "
    for maker, is_played in (("sliders", True), ("grab", False)):
        write(path, T.recording(T.REST, seconds=1), footer=world + maker + "\n")
        done, poses = rehearse(path, T.angles(T.REST))
        assert (done.returncode == 0, bool(poses)) == (is_played, is_played), (maker, done.stderr)
        if is_played: check_the_same_is_sent(maker, path, T.REST, poses)
    assert "stays on the screen" in done.stderr
    path.write_text("# so101-angles v1\n")
    done, poses = rehearse(path, T.angles(T.REST))
    assert done.returncode and not poses


WATCHED = """
import glob, os, runpy, sys
def watch(event, args):
    if event.startswith("socket.") or event in ("subprocess.Popen", "os.system", "os.posix_spawn", "ctypes.dlopen"): os._exit(9)
    if event == "open" and (str(args[0]).startswith(("/dev/", "COM", "\\\\\\\\.")) or set(str(args[1])) & set("wax+")): os._exit(9)
PORT = "/dev/tty.usbmodem"
glob.glob = lambda pattern: [PORT + "1"] if pattern.startswith(PORT) else []
sys.addaudithook(watch)
sys.path.insert(0, sys.argv[1])
import play_on_arm, rehearse, stream_angles
{change}
sys.argv = [sys.argv[0], *sys.argv[2:]]
rehearse.main()
"""
OTHER_WAYS_TO_THE_MOTORS = (
    "play_on_arm.in_position_mode = lambda bus: stream_angles.open_bus(PORT + '1', handshake=True)",
    "play_on_arm.in_position_mode = lambda bus: stream_angles.connect(PORT + '1', True)",
    "play_on_arm.in_position_mode = lambda bus: open(PORT + '1', 'rb+')",
)


def check_it_never_opens_the_real_arm(folder):
    packages, path, shuts = folder / "packages", folder / "short.txt", folder / "shuts.txt"
    (packages / "lerobot" / "motors").mkdir(parents=True)
    opens = "open('/dev/tty.usbmodem1', 'rb+')\n"
    for name in ("lerobot/__init__.py", "serial.py", "scservo_sdk.py"):
        (packages / name).write_text(opens)
    write(path, T.recording(T.REST, seconds=1))
    write(shuts, closing(SHUT + 5))
    settings = {name: folder / f"{name}.json" for name in ("calibrated", "never calibrated", "broken", "missing")}
    settings["calibrated"].write_text(json.dumps(T.CAL))
    settings["never calibrated"].write_text(json.dumps({joint: {**T.CAL[joint], "range_min": 0, "range_max": 4095} for joint in JOINTS}))
    settings["broken"].write_text("{")

    def exit_code(calibration, change="", path=path, more=()):
        return subprocess.run(
            [sys.executable, "-c", WATCHED.replace("{change}", change), str(HERE), str(path), *(f"{value:.15f}" for value in T.angles(T.REST)), *more],
            capture_output=True, text=True, env={
                **os.environ, "SO101_CALIBRATION": str(calibration), "PYTHONDONTWRITEBYTECODE": "1", "PYTHONPATH": os.pathsep.join([str(packages), os.environ.get("PYTHONPATH", "")]),
            },
        ).returncode

    with concurrent.futures.ThreadPoolExecutor() as pool:
        codes = dict(zip(settings, pool.map(exit_code, settings.values())))
        while_it_holds = pool.submit(exit_code, settings["calibrated"], "", shuts, ["--jaw=0.1"]).result()
        otherwise = list(pool.map(lambda change: exit_code(settings["calibrated"], change), OTHER_WAYS_TO_THE_MOTORS))
    assert codes == {"calibrated": 0, "never calibrated": 0, "broken": 1, "missing": 0}, f"a rehearsal reached for a port, a file or the network: {codes}"
    assert while_it_holds == 0, f"a rehearsal of a way home with something in the gripper reached for a port, a file or the network: {while_it_holds}"
    assert otherwise == [1, 1, 9], f"the motors must stay out of reach whatever play_on_arm.py does: {otherwise}"


def check_random_recordings(folder):
    chance = random.Random(28)
    starts, paths = [], [folder / f"random {number}.txt" for number in range(12)]
    for number, path in enumerate(paths):
        write(path, random_moves(chance))
        starts.append(T.REST if number % 2 else [chance.randint(T.CAL[joint]["range_min"] + 30, T.CAL[joint]["range_max"] - 30) for joint in JOINTS])
    with concurrent.futures.ThreadPoolExecutor(4) as pool:
        rehearsed = list(pool.map(rehearse, paths, map(T.angles, starts)))
    for path, start, (_, screen) in zip(paths, starts, rehearsed):
        check_the_same_is_sent(path.stem, path, start, screen)


def main():
    with tempfile.TemporaryDirectory() as made:
        folder = pathlib.Path(made)
        check_fast_and_slow(folder)
        check_the_way_there(folder)
        check_another_calibration(folder)
        check_the_way_home_while_it_holds(folder)
        check_what_it_refuses(folder)
        check_it_never_opens_the_real_arm(folder)
        check_random_recordings(folder)
    print("passed: the screen gets what the real arm gets")


if __name__ == "__main__":
    main()
