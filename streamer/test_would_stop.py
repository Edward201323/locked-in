#!/usr/bin/env python3

import concurrent.futures
import contextlib
import io
import json
import os
import pathlib
import random
import re
import subprocess
import sys
import tempfile

import test_play_on_arm as T
import test_rehearse
from stream_angles import JOINTS, load_session

HERE = pathlib.Path(__file__).resolve().parent
PAN, LIFT, ELBOW, ROLL = 0, 1, 2, 4
ONE_GOAL_SECONDS = 1 / T.play_on_arm.CONTROL_HZ
TOO_FAR_BEHIND_DEGREES = T.play_on_arm.MAX_LAG_TICKS / T.TICKS_PER_DEGREE
TOO_LONG_BEHIND_SECONDS = T.play_on_arm.MAX_LAG_STEPS * ONE_GOAL_SECONDS
WATCHED = test_rehearse.WATCHED.replace("play_on_arm, rehearse", "play_on_arm, would_stop").replace("rehearse.main()", "would_stop.main()")


class PretendArm:
    def __init__(self, wall=None, wall_from_second=0.0, always_at=None):
        self.ticks, self.now, self.seen = None, 0.0, []
        self.wall, self.wall_from_second, self.always_at = wall, wall_from_second, always_at
        self.ways_home, self.wall_on_the_way_home = [], None

    def sets_off_home(self) -> None:
        self.ways_home.append(len(self.seen))
        if self.wall_on_the_way_home: self.wall, self.wall_from_second = self.wall_on_the_way_home, 0.0

    def answer(self, until: float, second: float, goal: list[float]) -> list[float]:
        if self.ticks is None: self.ticks = [float(tick) for tick in T.play_on_arm.to_ticks(goal, T.CAL)]
        passed, self.now = until - self.now, until
        farthest = T.SERVO_DEGREES_PER_SECOND * T.TICKS_PER_DEGREE * passed
        for joint, wanted in enumerate(T.play_on_arm.to_ticks(goal, T.CAL)):
            self.ticks[joint] += max(-farthest, min(farthest, (wanted - self.ticks[joint]) * min(1, 25 * passed)))
            if self.wall and self.wall[0] == joint and second >= self.wall_from_second: self.ticks[joint] = min(self.ticks[joint], self.wall[1])
        if self.always_at: self.ticks[self.always_at[0]] = self.always_at[1]
        pose = T.angles(self.ticks)
        behind = [abs(a - b) for a, b in zip(test_rehearse.in_degrees(goal), test_rehearse.in_degrees(pose))]
        self.seen.append((until, second, behind, test_rehearse.in_degrees(goal)))
        return pose


def would_stop(path, arm, command=(str(HERE / "would_stop.py"),), calibration=None, more={}):
    calibration_file = calibration or path.with_suffix(".json")
    if not calibration: calibration_file.write_text(json.dumps(T.CAL))
    with subprocess.Popen(
        [sys.executable, *command, str(path)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        env={**os.environ, "SO101_CALIBRATION": str(calibration_file), **more},
    ) as program:
        said = ""
        for line in program.stdout:
            kind, *words = line.split()
            if kind == "way_home":
                arm.sets_off_home()
                continue
            if kind != "until":
                said = line.strip()
                continue
            until, second, *goal = map(float, words)
            program.stdin.write(" ".join(f"{value:.9f}" for value in arm.answer(until, second, goal)) + "\n")
            program.stdin.flush()
        trouble = program.stderr.read()
    return program.returncode, said, trouble


def why_the_real_program_stops(path, wall):
    with contextlib.redirect_stdout(io.StringIO()):
        bus, _, _ = T.run("the real program", T.REST, load_session(path), wall=wall)
    stopped = re.search(r"Stopped: (.+)\. Something may be in its way", bus.output)
    return stopped and stopped[1]


def second_by_the_rule(seen):
    since = None
    for until, second, behind, _ in seen:
        if max(behind) <= TOO_FAR_BEHIND_DEGREES: since = None
        elif since is None: since = until - ONE_GOAL_SECONDS
        if since is not None and until - since >= TOO_LONG_BEHIND_SECONDS - 1e-6: return second
    return None


def check_the_stop_is_what_the_arm_did(name, said, arm, recorded):
    second, joint, degrees = re.fullmatch(r"stops (\S+) (\w+) is (\d+) degrees behind its goal", said).groups()
    _, _, behind, goal = arm.seen[-1]
    assert abs(behind[JOINTS.index(joint)] - int(degrees)) <= 1, (name, said, behind)
    at_that_second = test_rehearse.in_degrees(min(recorded, key=lambda sample: abs(sample[0] - recorded[0][0] - float(second)))[1])
    assert test_rehearse.farthest(goal, at_that_second) < 3, (name, said, goal, at_that_second)


def check_it_says_what_the_real_program_says(folder):
    chance = random.Random(7)
    most = {PAN: T.REST[PAN] + 480, LIFT: T.REST[LIFT] + 880, ROLL: T.REST[ROLL] + 560}
    tries = [(joint, chance.uniform(T.REST[joint] + 20, most[joint])) for joint in most for _ in range(5)]
    path = folder / "waves.txt"
    recorded = T.recording(T.REST)
    test_rehearse.write(path, recorded)

    def compare(number):
        arm = PretendArm(tries[number])
        own = folder / f"waves {number}.txt"
        own.write_text(path.read_text())
        return arm, would_stop(own, arm)

    with concurrent.futures.ThreadPoolExecutor(8) as pool: compared = list(pool.map(compare, range(len(tries))))
    stopped = 0
    for wall, (arm, (code, said, trouble)) in zip(tries, compared):
        name = f"{JOINTS[wall[0]]} held at {wall[1]:.0f}"
        assert code == 0, (name, trouble)
        real, by_the_rule = why_the_real_program_stops(path, wall), second_by_the_rule(arm.seen)
        if real is None:
            assert said == "plays_to_the_end" and by_the_rule is None, (name, said, by_the_rule)
            continue
        stopped += 1
        kind, second, why = said.split(" ", 2)
        assert kind == "stops" and abs(float(second) - by_the_rule) < 2.5 * ONE_GOAL_SECONDS, (name, said, by_the_rule)
        check_the_stop_is_what_the_arm_did(name, said, arm, recorded)
        joint, degrees = re.fullmatch(r"(\w+) is (\d+) degrees behind its goal", why).groups()
        real_joint, real_degrees = re.fullmatch(r"(\w+) is (\d+) degrees behind its goal", real).groups()
        assert joint == real_joint == JOINTS[wall[0]] and abs(int(degrees) - int(real_degrees)) <= 1, (name, why, real)
    assert 3 < stopped < len(tries), f"some of the walls must stop it and some not: {stopped} of {len(tries)}"


def check_moving_fast_is_no_stop(folder):
    path = folder / "flick.txt"
    test_rehearse.write(path, T.recording(T.REST, flick=True))
    code, said, trouble = would_stop(path, PretendArm())
    assert (code, said) == (0, "plays_to_the_end"), (code, said, trouble)


def check_a_fast_end_does_not_move_the_stop(folder):
    path, recorded = folder / "fast end.txt", T.recording(T.REST, seconds=4)
    recorded += [(recorded[-1][0] + 1 / 120, T.angles([T.REST[0] - 900, *T.REST[1:]]))]
    test_rehearse.write(path, recorded)
    arm = PretendArm((LIFT, T.REST[LIFT] + 100))
    _, said, _ = would_stop(path, arm)
    check_the_stop_is_what_the_arm_did("a fast end", said, arm, recorded)
    free = PretendArm()
    assert would_stop(path, free)[1] == "plays_to_the_end"
    assert abs(free.seen[-1][1] - (recorded[-1][0] - recorded[0][0])) < 1e-6, free.seen[-1][1]
    for _, second, _, goal in free.seen:
        at_that_second = test_rehearse.in_degrees(min(recorded, key=lambda sample: abs(sample[0] - recorded[0][0] - second))[1])
        assert second > 3.9 or test_rehearse.farthest(goal, at_that_second) < 3, (second, goal, at_that_second)


def check_an_arm_beyond_its_end(folder):
    path, recorded = folder / "beyond.txt", T.recording(T.REST)
    test_rehearse.write(path, recorded)
    arm = PretendArm(always_at=(ROLL, T.CAL["wrist_roll"]["range_max"] + 30 * T.TICKS_PER_DEGREE))
    _, said, _ = would_stop(path, arm)
    _, _, behind, _ = arm.seen[-1]
    assert abs(int(re.search(r"wrist_roll is (\d+) ", said)[1]) - behind[ROLL]) <= 1, (said, behind)


def check_it_goes_home_too(folder):
    path, recorded = folder / "ends far away.txt", T.recording(T.REST)
    test_rehearse.write(path, recorded)
    free = PretendArm()
    code, said, trouble = would_stop(path, free)
    assert (code, said, len(free.ways_home)) == (0, "plays_to_the_end", 1), (code, said, free.ways_home, trouble)
    assert test_rehearse.farthest(free.seen[0][3], test_rehearse.REST_DEGREES) < 2, "the real arm begins folded at rest"
    *_, (_, last_second, _, last_goal) = free.seen[:free.ways_home[0]]
    assert abs(last_second - 8) < 0.1 and test_rehearse.farthest(last_goal, test_rehearse.in_degrees(recorded[-1][1])) < 1, (last_second, last_goal)
    way = free.seen[free.ways_home[0]:]
    assert {second for _, second, _, _ in way} == {last_second}, last_second
    jumps = [test_rehearse.farthest(before[3], after[3]) for before, after in zip(free.seen[free.ways_home[0] - 1:], way)]
    assert max(jumps) < 5, f"it goes home in small steps: {max(jumps)}"
    assert test_rehearse.farthest(way[-1][3], test_rehearse.REST_DEGREES) < 2, way[-1][3]


def check_what_blocks_only_the_way_home_is_no_stop(folder):
    path = folder / "ends far away.txt"
    test_rehearse.write(path, T.recording(T.REST))
    arm = PretendArm()
    arm.wall_on_the_way_home = (ELBOW, T.REST[ELBOW] - 900)
    code, said, trouble = would_stop(path, arm)
    assert (code, said, len(arm.ways_home)) == (0, "plays_to_the_end", 1), (code, said, arm.ways_home, trouble)
    behind = max(behind[ELBOW] for _, _, behind, _ in arm.seen[arm.ways_home[0]:])
    assert behind > TOO_FAR_BEHIND_DEGREES, f"the wall must hold the arm up, or this checks nothing: {behind}"


def check_a_stop_ends_it_before_the_way_home(folder):
    path = folder / "stops.txt"
    test_rehearse.write(path, T.recording(T.REST))
    arm = PretendArm((LIFT, T.REST[LIFT] + 100))
    _, said, _ = would_stop(path, arm)
    assert said.startswith("stops ") and not arm.ways_home, (said, arm.ways_home)


def check_a_stop_on_the_way_to_the_start(folder):
    path = folder / "far.txt"
    test_rehearse.write(path, T.recording([2400, 1700, 2000, 2000, 2010, 2045]))
    code, said, trouble = would_stop(path, PretendArm((LIFT, T.REST[LIFT] + 100)))
    assert code == 0 and re.match(r"stops 0\.0+ shoulder_lift is ", said), (code, said, trouble)


def check_what_the_real_program_refuses(folder):
    path = folder / "grabbed.txt"
    world = "#w scene <part follows_arm=\"true\" joints_by=\"sliders\"/>\n#w tied 0 0\n#w made_by 0 0 grab\n"
    test_rehearse.write(path, T.recording(T.REST, seconds=1), footer=world)
    arm = PretendArm()
    code, said, trouble = would_stop(path, arm)
    assert code and not said and not arm.seen and "stays on the screen" in trouble, (code, said, trouble)
    path.write_text("# so101-angles v1\n")
    code, said, trouble = would_stop(path, arm)
    assert code and not said and trouble, (code, said, trouble)


def check_it_plays_again_for_each_line(folder):
    path = folder / "again.txt"
    test_rehearse.write(path, T.recording(T.REST))
    path.with_suffix(".json").write_text(json.dumps(T.CAL))
    wall = (LIFT, T.REST[LIFT] + 100)
    alone = {held: would_stop(path, PretendArm(held))[1] for held in (None, wall)}
    with subprocess.Popen(
        [sys.executable, str(HERE / "would_stop.py"), str(path), "--again"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
        env={**os.environ, "SO101_CALIBRATION": str(path.with_suffix(".json"))},
    ) as program:
        for number, held in enumerate((None, wall, None)):
            if number: print("again", file=program.stdin, flush=True)
            arm = PretendArm(held)
            while (said := program.stdout.readline().strip()).startswith("until "):
                print(" ".join(f"{value:.9f}" for value in arm.answer(*map(float, said.split()[1:3]), [*map(float, said.split()[3:])])), file=program.stdin, flush=True)
            assert said == alone[held], (number, said, alone[held])
        program.stdin.close()
        assert program.wait(20) == 0 and not program.stdout.read()
    assert alone[None] != alone[wall], alone


def check_it_never_opens_the_real_arm(folder):
    packages, path = folder / "packages", folder / "short.txt"
    (packages / "lerobot" / "motors").mkdir(parents=True)
    for name in ("lerobot/__init__.py", "serial.py", "scservo_sdk.py"):
        (packages / name).write_text("open('/dev/tty.usbmodem1', 'rb+')\n")
    test_rehearse.write(path, T.recording(T.REST, seconds=1))
    calibration = folder / "calibrated.json"
    calibration.write_text(json.dumps(T.CAL))
    more = {"PYTHONDONTWRITEBYTECODE": "1", "PYTHONPATH": os.pathsep.join([str(packages), os.environ.get("PYTHONPATH", "")])}
    codes = [
        would_stop(path, PretendArm(wall), ("-c", WATCHED.replace("{change}", change), str(HERE)), calibration, more)[0]
        for wall, change in ((None, ""), ((LIFT, T.REST[LIFT] + 20), ""), *((None, change) for change in test_rehearse.OTHER_WAYS_TO_THE_MOTORS))
    ]
    assert codes == [0, 0, 1, 1, 9], f"it reached for a port, a file or the network: {codes}"


def main():
    with tempfile.TemporaryDirectory() as made:
        folder = pathlib.Path(made)
        check_it_says_what_the_real_program_says(folder)
        check_moving_fast_is_no_stop(folder)
        check_a_fast_end_does_not_move_the_stop(folder)
        check_an_arm_beyond_its_end(folder)
        check_it_goes_home_too(folder)
        check_what_blocks_only_the_way_home_is_no_stop(folder)
        check_a_stop_ends_it_before_the_way_home(folder)
        check_a_stop_on_the_way_to_the_start(folder)
        check_what_the_real_program_refuses(folder)
        check_it_plays_again_for_each_line(folder)
        check_it_never_opens_the_real_arm(folder)
    print("passed: it says when the real program would stop")


if __name__ == "__main__":
    main()
