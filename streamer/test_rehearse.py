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
        if self.stiff and None not in self.goal: self.position = [*map(float, self.goal[:5]), self.jaw(self.position[5], self.goal[5])]

    def jaw(self, turned, goal):
        return float(goal)


class SluggishJaw(PromptBus):
    def jaw(self, turned, goal):
        return turned


class JawOnAThing(PromptBus):
    width, has_opened, is_between, holds = 0, False, True, False

    def jaw(self, turned, goal):
        is_wider = goal > self.width
        self.is_between = self.is_between and not (is_wider and self.holds)
        self.has_opened = self.has_opened or is_wider
        self.holds = self.has_opened and self.is_between and not is_wider
        return self.width if self.holds else goal


class JawThatSticks(PromptBus):
    def jaw(self, turned, goal):
        return min(turned, SHUT + 300)


class RestlessJaw(PromptBus):
    seed = 0

    def jaw(self, turned, goal):
        held = random.Random(f"{self.seed} {int(self.clock.t * 2)}").choice((0, 0, 15, 60, 250))
        return min(goal + held, T.CAL["gripper"]["range_max"])


def in_degrees(values):
    return [math.degrees(value) for value in values[:5]] + [values[5] * GRIPPER_DEGREES]


def farthest(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def write(path, samples, header="", footer=""):
    lines = [format_sample(number, seconds, values) + " 0.000" for number, (seconds, values) in enumerate(samples)]
    path.write_text("# so101-angles v1\n" + header + "\n".join(lines) + "\n" + footer)


def command_for(path, start, calibration=T.CAL):
    calibration_file = path.with_suffix(".json")
    calibration_file.write_text(json.dumps(calibration))
    command = [sys.executable, str(HERE / "rehearse.py"), str(path), *(f"{value:.15f}" for value in start)]
    return command, {**os.environ, "SO101_CALIBRATION": str(calibration_file)}


def rehearse(path, start, calibration=T.CAL):
    command, environment = command_for(path, start, calibration)
    done = subprocess.run(command, capture_output=True, text=True, env=environment)
    return done, moves_in(done.stdout)


class WithTheJawOnScreen:
    def __init__(self, path, start):
        command, environment = command_for(path, T.angles(start))
        self.jaws = path.with_suffix(".jaws")
        self.program = subprocess.Popen([*command, f"--screen={self.jaws}"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=environment)
        self.hear()

    def hear(self):
        heard = []
        for line in self.program.stdout:
            if line.startswith(("# ready", "# asks", "# ends")): return heard, line
            heard.append(line)
        raise AssertionError("the program has ended")

    def tell(self, answer):
        self.program.stdin.write(f"{answer}\n")
        self.program.stdin.flush()
        return self.hear()

    def play(self, jaw_at, known=(), stop_after=math.inf):
        self.jaws.write_text("".join(f"{at} {jaw}\n" for at, jaw in known))
        said, asked = [], []
        heard, last = self.tell("again")
        while last.startswith("# asks"):
            said += heard
            asked.append(float(last.split()[2]))
            if asked[-1] > stop_after: return said, asked
            heard, last = self.tell(f"{jaw_at(asked[-1]):.15f}")
        return said + heard, asked

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.program.stdin.close()
        self.program.stdout.close()
        assert self.program.wait(10) == 0, "it ends when the screen is gone"


def moves_in(text):
    poses = [parse_sample(line)[1:] for line in text.splitlines() if len(line.split()) > 6 and not line.startswith("#")]
    return [(seconds - poses[0][0], in_degrees(values)) for seconds, values in poses]


def bus_of_the_real_program(path, start, bus_kind, calibration=T.CAL):
    before, T.FakeBus = T.FakeBus, bus_kind
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            samples = T.play_on_arm.on_this_arm(load_session(path), T.play_on_arm.made_with(path), calibration)
            bus, code, _ = T.run("the real program", start, samples, from_anywhere=True, calibration=calibration)
    finally:
        T.FakeBus = before
    return bus, code


def told_by_the_real_program(path, start, bus_kind, calibration=T.CAL):
    bus, code = bus_of_the_real_program(path, start, bus_kind, calibration)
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


def check_it_follows_the_jaw(name, path, start, bus_kind):
    bus, code = bus_of_the_real_program(path, start, bus_kind)
    read = {round(seconds, 4): T.angles(ticks)[5] for seconds, ticks in bus.readings}
    goals = [in_degrees(T.angles(ticks)) for ticks in bus.sent]
    middle = max(read) / 2

    def jaw_at(seconds):
        return read[round(seconds, 4)]

    def check_goals(said, when):
        shown = [pose for _, pose in moves_in("".join(said))][1:]
        assert len(shown) == len(goals), (name, when, len(shown), len(goals))
        worst = max(map(farthest, shown, goals))
        assert worst < 0.01, f"{name}, {when}: the screen is {worst:.2f} degrees from what the real arm is sent"

    with WithTheJawOnScreen(path, start) as screen:
        said, asked = screen.play(jaw_at)
        check_goals(said, "asked for each jaw")
        assert farthest([asked[-1]], [max(read)]) < 0.2, (name, asked[-1], max(read))
        warnings = [line.removeprefix("# says ").strip() for line in said if line.startswith("# says ")]
        assert all(warning in bus.output for warning in warnings), (name, warnings)
        assert bool(warnings) == any(word in bus.output for word in ("Stopped", "Could not")), (name, warnings, bus.output)
        screen.play(lambda _: 0.5, stop_after=middle)
        said, asked = screen.play(jaw_at, [(seconds, jaw) for seconds, jaw in read.items() if seconds <= middle])
        check_goals(said, "the first half known")
        assert min(asked) > middle, (name, min(asked), middle)
    return goals, warnings, code


def check_the_jaw_on_screen(folder):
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
        with_nothing = told_by_the_real_program(path, T.REST, PromptBus)
        JawOnAThing.width = jaw[-1] + 2 * T.play_on_arm.JAW_MOVED_TICKS
        with_something, _ = bus_of_the_real_program(path, T.REST, JawOnAThing)
        goes_another_way = [in_degrees(T.angles(ticks)) for ticks in with_something.sent] != with_nothing
        assert ("# may_hold_something" in done.stdout) == goes_another_way, (name, goes_another_way)
        for width in widths:
            JawOnAThing.width = SHUT + width
            goals, *_ = check_it_follows_the_jaw(f"{name}, {width} ticks between the fingers", path, T.REST, JawOnAThing)
            assert goals != with_nothing or name != "shut", f"{width} ticks between the fingers must change the way home"
        check_it_follows_the_jaw(f"{name}, sluggish", path, T.REST, SluggishJaw)
    write(path, T.recording(T.REST, seconds=1))
    assert "# may_hold_something" not in rehearse(path, T.angles(T.REST))[0].stdout, "a gripper that never shut holds nothing"
    write(path, closing(SHUT + 5, SHUT + 500))
    _, warnings, code = check_it_follows_the_jaw("sticks", path, T.REST, JawThatSticks)
    assert warnings[0].startswith("Stopped: gripper"), (warnings, code)


def check_random_jaws(folder):
    chance = random.Random(2828)
    for number in range(8):
        path = folder / f"restless {number}.txt"
        write(path, random_moves(chance))
        RestlessJaw.seed = number
        check_it_follows_the_jaw(path.stem, path, T.REST, RestlessJaw)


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
    packages, path, shuts, nothing_known = (folder / name for name in ("packages", "short.txt", "shuts.txt", "nothing known"))
    (packages / "lerobot" / "motors").mkdir(parents=True)
    opens = "open('/dev/tty.usbmodem1', 'rb+')\n"
    for name in ("lerobot/__init__.py", "serial.py", "scservo_sdk.py"):
        (packages / name).write_text(opens)
    write(path, T.recording(T.REST, seconds=1))
    write(shuts, closing(SHUT + 5))
    nothing_known.write_text("")
    settings = {name: folder / f"{name}.json" for name in ("calibrated", "never calibrated", "broken", "missing")}
    settings["calibrated"].write_text(json.dumps(T.CAL))
    settings["never calibrated"].write_text(json.dumps({joint: {**T.CAL[joint], "range_min": 0, "range_max": 4095} for joint in JOINTS}))
    settings["broken"].write_text("{")

    def watched(calibration, change="", path=path, more=(), told=""):
        return subprocess.run(
            [sys.executable, "-c", WATCHED.replace("{change}", change), str(HERE), str(path), *(f"{value:.15f}" for value in T.angles(T.REST)), *more],
            capture_output=True, text=True, input=told, env={
                **os.environ, "SO101_CALIBRATION": str(calibration), "PYTHONDONTWRITEBYTECODE": "1", "PYTHONPATH": os.pathsep.join([str(packages), os.environ.get("PYTHONPATH", "")]),
            },
        )

    def exit_code(*args):
        return watched(*args).returncode

    JawOnAThing.width = SHUT + 100
    bus, _ = bus_of_the_real_program(shuts, T.REST, JawOnAThing)
    jaws = {round(seconds, 4): T.angles(ticks)[5] for seconds, ticks in bus.readings}
    answers = "again\n" + "".join(f"{jaw:.15f}\n" for jaw in jaws.values())
    with concurrent.futures.ThreadPoolExecutor() as pool:
        codes = dict(zip(settings, pool.map(exit_code, settings.values())))
        while_it_holds = pool.submit(watched, settings["calibrated"], "", shuts, [f"--screen={nothing_known}"], answers).result()
        otherwise = list(pool.map(lambda change: exit_code(settings["calibrated"], change), OTHER_WAYS_TO_THE_MOTORS))
    assert codes == {"calibrated": 0, "never calibrated": 0, "broken": 1, "missing": 0}, f"a rehearsal reached for a port, a file or the network: {codes}"
    assert while_it_holds.returncode == 0, f"a rehearsal with something in the gripper reached for a port, a file or the network: {while_it_holds.returncode}"
    with_it = while_it_holds.stdout.split("# ready")[1]
    assert "Stopped" not in with_it and "# ends" in with_it, "it must put back what it holds under that watch"
    assert len(moves_in(with_it)) == len(bus.sent) + 1, (len(moves_in(with_it)), len(bus.sent))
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
        check_the_jaw_on_screen(folder)
        check_random_jaws(folder)
        check_what_it_refuses(folder)
        check_it_never_opens_the_real_arm(folder)
        check_random_recordings(folder)
    print("passed: the screen gets what the real arm gets")


if __name__ == "__main__":
    main()
