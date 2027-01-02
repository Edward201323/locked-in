#!/usr/bin/env python3
import argparse
import atexit
import builtins
import contextlib
import io
import itertools
import json
import math
import os
import pathlib
import random
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import types
import unittest.mock

import drive_arm
import motor_log
import play_on_arm
import record
import stream_angles
import tap_table
import test_drive_arm
import test_jaw_holds
import test_motors_let_go
import test_play_on_arm
from stream_angles import JOINTS
from test_play_on_arm import CAL, REST

FOLDER = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
atexit.register(FOLDER.cleanup)
NUMBERS = {joint: CAL[joint]["id"] for joint in JOINTS}
LIFT, ELBOW = JOINTS.index("shoulder_lift"), JOINTS.index("elbow_flex")
SECONDS_FOR_A_LOST_ANSWER = 0.05
BEGINS_AT = 1.0
ROWS_BEFORE_IT_IS_KILLED = 50


class Clock(test_play_on_arm.Clock):
    def monotonic_ns(self):
        return round(self.t * 1e9)


def reporting(bus_kind=test_play_on_arm.FakeBus):
    class MotorsThatReport(bus_kind):
        motors = {joint: types.SimpleNamespace(id=number, model="sts3215") for joint, number in NUMBERS.items()}
        port = "/dev/tty.usbmodem12345"
        seconds_a_question, seconds_a_motor = 0.0, 0.0
        luck, most_seconds_more, share_lost = None, 0.0, 0.0
        volts_at = staticmethod(lambda moment: 46)

        def __init__(self, *args, **more):
            super().__init__(*args, **more)
            self.asked, self.answers, self.hold_ups, self.lost = [], [], [], 0

        def take(self, motors, *question):
            self.asked.append((self.clock.t, *question))
            self.clock.sleep(self.seconds_a_question + motors * self.seconds_a_motor)
            if self.hold_ups and self.clock.t >= self.hold_ups[0][0]:
                self.clock.sleep(self.hold_ups.pop(0)[1])
            if self.luck:
                self.clock.sleep(self.luck.random() ** 4 * self.most_seconds_more)

        def sync_read(self, name, motors=None, *, normalize=True, num_retry=0):
            begun = self.clock.t
            for tries_left in reversed(range(1 + num_retry)):
                self.take(1 if motors else 6, "read", name, motors, normalize, tries_left)
                try:
                    if self.luck and self.torque and self.luck.random() < self.share_lost:
                        self.lost += 1
                        self.clock.sleep(SECONDS_FOR_A_LOST_ANSWER)
                        raise ConnectionError("There is no status packet!")
                    values = super().sync_read(name, normalize, 0, motors)
                    break
                except ConnectionError:
                    if not tries_left:
                        raise
            if name == "Present_Voltage" and not motors:
                values = {joint: self.volts_at(self.clock.t) + number % 3 for number, joint in enumerate(JOINTS)}
            if normalize and name == "Present_Position":
                values = {joint: ticks * 360 / 4095 for joint, ticks in values.items()}
            self.answers.append((begun, self.clock.t, name, motors, normalize, dict(values)))
            return values

        def sync_write(self, name, values, *, normalize=True, num_retry=0):
            self.take(0, "write all", name, tuple(values.items()), normalize, num_retry)
            super().sync_write(name, values, normalize, num_retry)

        def write(self, name, joint, value, *, normalize=True, num_retry=0):
            self.take(1, "write", name, joint, value, normalize, num_retry)
            super().write(name, joint, value, normalize, num_retry)

        def enable_torque(self, motors=None, num_retry=0):
            self.take(6, "torque on", motors, num_retry)
            super().enable_torque(num_retry=num_retry)

        def disable_torque(self, motors=None, num_retry=0):
            self.take(1, "torque off", motors, num_retry)
            super().disable_torque(motors, num_retry=num_retry)

        def disconnect(self, disable_torque=True):
            self.asked.append((self.clock.t, "disconnect", disable_torque))
            super().disconnect(disable_torque)

    return MotorsThatReport


@contextlib.contextmanager
def logs_in_a_folder_of_their_own():
    # On a busy computer the log may need longer than the program gives it.
    patient = unittest.mock.patch.object(motor_log, "CLOSING_SECONDS", 60)
    with tempfile.TemporaryDirectory(dir=FOLDER.name, ignore_cleanup_errors=True) as folder, unittest.mock.patch.dict(os.environ, SO101_MOTOR_LOGS=folder), patient:
        yield pathlib.Path(folder)


def only_log_in(folder):
    (path,) = folder.glob("*/*.jsonl")
    return motor_log.read_log(path)


def rows_of(header, rows, kind):
    columns = motor_log.columns_of(header, rows, kind)
    return [dict(zip(columns, values)) for values in zip(*columns.values())]


def watch_from_now_on(bus):
    with contextlib.redirect_stdout(io.StringIO()) as said:
        watched = motor_log.watched(bus, CAL)
    assert isinstance(watched, motor_log.WatchedBus) and not said.getvalue(), said.getvalue()
    assert not bus.asked, f"the log asked the motors for something: {bus.asked}"
    return watched


def act(program, with_log, set_up=lambda bus: None, kind=test_play_on_arm.FakeBus, ctrl_c_at=(), waits_for_git=True):
    clock = Clock()
    bus = reporting(kind)(clock, REST)
    set_up(bus)
    wire = test_play_on_arm.FakeSocket()
    play_on_arm.time = motor_log.time = clock
    play_on_arm.socket = wire
    bus.datagrams = wire.datagrams
    used = bus.used = watch_from_now_on(bus) if with_log else bus
    assert clock.t == 0, f"opening the arm takes {clock.t:.3f} s longer"
    clock.sleep(BEGINS_AT - clock.t)
    if with_log and waits_for_git:
        used.log.asking_git.join()
    for at in ctrl_c_at:
        clock.events.append((BEGINS_AT + at, lambda: signal.raise_signal(signal.SIGINT)))
    output = io.StringIO()
    with contextlib.redirect_stdout(output), contextlib.redirect_stderr(output), unittest.mock.patch.object(builtins, "input", lambda prompt="": ""):
        bus.code = program(used, clock)
    bus.output = output.getvalue()
    return bus


def playing(samples):
    return lambda bus, clock: play_on_arm.play(bus, CAL, samples, 1)


def following(steps, quit_at):
    return lambda bus, clock: drive_arm.drive(bus, CAL, test_drive_arm.PretendSliders(clock, steps, quit_at))


def short_recording(seed):
    luck = random.Random(seed)
    far = [luck.uniform(-1, 1) * 400 for _ in JOINTS]
    samples = []
    for k in range(360):
        away = k / 360
        pose = [REST[0] + far[0] * away, REST[1] + 600 * away, REST[2] - 700 * away, REST[3] + far[3] * away - 200 * away, REST[4] + far[4] * away, REST[5] + 500 * away]
        samples.append((1000 + k / 120, test_play_on_arm.angles([round(ticks) for ticks in pose])))
    return samples


def real_cable(bus):
    bus.seconds_a_question, bus.seconds_a_motor = 0.0005, 0.0001


def too_slow_for_60_a_second(bus):
    bus.seconds_a_question, bus.seconds_a_motor = 0.0005, 0.002


CABLES = {"a quick cable": real_cable, "motors too slow for 60 a second": too_slow_for_60_a_second}
RANDOM_RUNS = 60


def lines_besides_the_log(bus):
    return [line for line in bus.output.splitlines() if not line.startswith("The log of the motors")]


def assert_moves_as_without_log(bus, before, what):
    for number, (with_log, without) in enumerate(itertools.zip_longest(bus.asked, before.asked)):
        assert with_log == without, f"{what}: question {number} to the motors is {with_log}, and without the log {without}"
    assert bus.code == before.code and bus.stiff == before.stiff, f"{what}: {bus.code}, and without the log {before.code}"
    assert bus.datagrams == before.datagrams, f"{what}: the simulator was sent something else"
    assert lines_besides_the_log(bus) == lines_besides_the_log(before), f"{what}: {bus.output}"


def ask_the_motors_the_same_at_the_same_time():
    steps = [(1.5, test_drive_arm.ARM_RAISED), (4.0, test_drive_arm.TO_THE_SIDE)]
    programs = {f"recording {seed}": playing(short_recording(seed)) for seed in range(4)}
    programs |= {"the sliders": following(steps, 7.0), "tapping": carefully(200)}
    for (cable, set_up), (name, program) in itertools.product(CABLES.items(), programs.items()):
        before = act(program, with_log=False, set_up=set_up)
        with logs_in_a_folder_of_their_own():
            bus = act(program, with_log=True, set_up=set_up)
        assert_moves_as_without_log(bus, before, f"{name}, {cable}")
        assert len(bus.sent) > 100, f"{name}, {cable}: {len(bus.sent)} goals"
    print(f"A. {len(programs)} moves on {len(CABLES)} cables: with the log the motors are asked and told the same, each at the same time as without it.")


def log_what_the_motors_said():
    with logs_in_a_folder_of_their_own() as folder, unittest.mock.patch.object(motor_log, "SECONDS_FOR_GIT", 60):
        bus = act(playing(short_recording(1)), with_log=True, set_up=real_cable)
        header, rows = only_log_in(folder)
    assert header["so101_motor_log"] == 1 and header["joints"] == list(JOINTS) and header["calibration"] == CAL
    assert header["port"] == bus.port and header["source"] == "real arm"
    assert set(header["rows"]) >= {row[0] for row in rows}, {row[0] for row in rows}
    switched_on = next(at for at, *question in bus.asked if question[0] == "torque on")
    logged = [(row[1], row[3], row[4]) for row in rows if row[0] == "read" and row[1] > switched_on]
    said = [(at, name, [values[joint] for joint in JOINTS]) for at, _, name, motors, _, values in bus.answers if at > switched_on and not motors]
    assert [row[1:] for row in logged] == [row[1:] for row in said], "the log has other values than the motors said"
    assert all(abs(row[0] - at) < 2e-6 for row, (at, *_) in zip(logged, said)), "the log has other times"
    assert {name for _, name, _ in logged} == {"Present_Position", "Present_Voltage", "Torque_Enable"}, {name for _, name, _ in logged}
    took = [(row[2], (until - at) * 1000) for row, (at, until, _, motors, *_) in zip([row for row in rows if row[0] == "read" and row[1] > switched_on], [each for each in bus.answers if each[0] > switched_on and not each[3]])]
    assert all(abs(in_log - really) < 0.002 for in_log, really in took), "how long a read took is wrong"
    goals = rows_of(header, rows, "goals")
    assert [goal["ticks"] for goal in goals] == bus.sent
    assert all(0.49 < goal["took_ms"] < 0.51 for goal in goals), "how long it took to send the goals is wrong"
    told_alone = [list(question[1:4]) for _, *question in bus.asked if question[0] == "write"]
    assert [row[3:] for row in rows if row[0] == "write"] == told_alone and len(told_alone) == 6, "the log has other goals for single motors"
    told_at = [at for at, *question in bus.asked if question[0] == "write all"]
    assert all(abs(goal["seconds"] - at) < 2e-6 for goal, at in zip(goals, told_at)), "the goals have other times"
    gaps = [later - earlier for earlier, later in zip(told_at[2:], told_at[3:])]
    assert 1 / 60.5 < sum(gaps) / len(gaps) < 1 / 59.5, sum(gaps) / len(gaps)
    assert {row[0] for row in rows} >= {"torque_on", "write"}, {row[0] for row in rows}
    assert [row[3] for row in rows if row[0] == "torque_off"] == list(JOINTS), [row for row in rows if row[0] == "torque_off"]
    answer = subprocess.run(["git", "-C", os.path.dirname(__file__), "rev-parse", "HEAD"], capture_output=True, text=True)
    (code,) = rows_of(header, rows, "code")
    assert code["commit"] == (answer.stdout.strip() or None), code
    print(f"B. {len(logged)} answers and {len(goals)} goals in the log are what the motors said and were told, and when.")


class Disk:
    def __init__(self, file, on_write):
        self.file, self.on_write, self.lines = file, on_write, 0

    def write(self, text):
        self.lines += 1
        self.on_write(self.lines)
        return self.file.write(text)

    def __getattr__(self, name):
        return getattr(self.file, name)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.file.close()


@contextlib.contextmanager
def disk_that(on_write):
    the_real_one = pathlib.Path.open

    def open_it(path, *how, **more):
        file = the_real_one(path, *how, **more)
        return Disk(file, on_write) if path.suffix == ".jsonl" and "x" in how else file

    with unittest.mock.patch.object(pathlib.Path, "open", open_it):
        yield


def play_on_when_the_disk_fails():
    samples = short_recording(3)
    before = act(playing(samples), with_log=False, set_up=real_cable)

    def is_full(line):
        if line > 100:
            raise OSError(28, "No space left on device")

    with logs_in_a_folder_of_their_own() as folder, disk_that(is_full):
        bus = act(playing(samples), with_log=True, set_up=real_cable)
        header, rows = only_log_in(folder)
    assert_moves_as_without_log(bus, before, "a full disk")
    assert "The log of the motors ended early" in bus.output and "No space left" in bus.output and len(rows) == 99, (len(rows), bus.output)

    hangs = threading.Event()
    with logs_in_a_folder_of_their_own(), disk_that(lambda line: line > 100 and hangs.wait(60)), unittest.mock.patch.object(motor_log, "CLOSING_SECONDS", 0.2):
        bus = act(playing(samples), with_log=True, set_up=real_cable)
        assert_moves_as_without_log(bus, before, "a disk that hangs")
        assert "ended early" in bus.output, bus.output
        hangs.set()
        bus.used.log.writer.join()

    hangs = threading.Event()
    with logs_in_a_folder_of_their_own(), disk_that(lambda line: line > 100 and hangs.wait(60)), unittest.mock.patch.multiple(motor_log, CLOSING_SECONDS=0.2, MOST_ROWS_WAITING=300):
        bus = act(playing(samples), with_log=True, set_up=real_cable)
        waiting = bus.used.log.rows.qsize()
        hangs.set()
        bus.used.log.writer.join()
    assert_moves_as_without_log(bus, before, "a disk that hangs for long")
    assert waiting <= 301, f"{waiting} rows wait for a disk that hangs"

    fails = types.SimpleNamespace(qsize=lambda: 0, empty=lambda: True, put=unittest.mock.Mock(side_effect=MemoryError("no memory")))

    def runs_out(bus):
        real_cable(bus)
        bus.clock.events.append((BEGINS_AT + 1, lambda: setattr(bus.used.log, "rows", fails)))

    with logs_in_a_folder_of_their_own():
        bus = act(playing(samples), with_log=True, set_up=runs_out)
    assert_moves_as_without_log(bus, before, "no memory for the log")
    assert fails.put.called and "ended early: no memory" in bus.output, bus.output

    with logs_in_a_folder_of_their_own() as folder, unittest.mock.patch.object(motor_log, "MOST_BYTES", 50_000):
        bus = act(playing(samples), with_log=True, set_up=real_cable)
        (path,) = folder.glob("*/*.jsonl")
        assert 40_000 < path.stat().st_size < 70_000, path.stat().st_size
    assert_moves_as_without_log(bus, before, "a log that is long enough")
    assert "ended early: it has reached" in bus.output, bus.output

    with logs_in_a_folder_of_their_own() as folder, unittest.mock.patch.object(motor_log, "SECONDS_FOR_GIT", 0):
        bus = act(playing(samples), with_log=True, set_up=real_cable)
        header, rows = only_log_in(folder)
    assert_moves_as_without_log(bus, before, "git that does not answer")
    (code,) = [row for row in rows if row[0] == "code"]
    assert code[3] is None and len(rows) > 2 * len(bus.sent) and "The log" not in bus.output, (code, bus.output)

    nearly_full = lambda path: types.SimpleNamespace(free=10**8)
    with logs_in_a_folder_of_their_own() as folder, unittest.mock.patch.object(motor_log.shutil, "disk_usage", nearly_full):
        bus = act(playing(samples), with_log=True, set_up=real_cable)
        assert "ended early: less than 1 GB is free" in bus.output and not list(folder.glob("*/*.jsonl")), bus.output
    assert_moves_as_without_log(bus, before, "a disk that is nearly full")

    in_the_way = pathlib.Path(FOLDER.name) / "a file where the folder should be"
    in_the_way.write_text("")
    with unittest.mock.patch.dict(os.environ, SO101_MOTOR_LOGS=str(in_the_way)):
        bus = act(playing(samples), with_log=True, set_up=real_cable)
    assert "The log of the motors ended early" in bus.output, bus.output
    assert_moves_as_without_log(bus, before, "no folder")
    print("D. A full disk, one that hangs and a folder that can't be made: the arm moves as without the log, and the program says so.")


FILE_WORK = ("open", "os.mkdir", "os.listdir", "os.scandir", "os.rename", "shutil.copyfile", "subprocess.Popen")
file_work = []
sys.addaudithook(lambda event, args: file_work.append((event, str(args)[:200])) if event in FILE_WORK and threading.current_thread() is threading.main_thread() else None)


def leave_all_work_with_files_to_the_background():
    recording = pathlib.Path(FOLDER.name) / "played.txt"
    recording.write_text("# a recording\n")
    program = logged_in_full(playing(short_recording(3)), recording)
    act(program, with_log=False, set_up=real_cable)
    file_work.clear()
    before = act(program, with_log=False, set_up=real_cable)
    done_without_log = list(file_work)
    with logs_in_a_folder_of_their_own() as folder:
        file_work.clear()
        bus = act(program, with_log=True, set_up=real_cable)
        done_while_it_waits = [work for work in file_work if work not in done_without_log]
        assert [path.read_text() for path in folder.glob("*/.gitignore")] == ["*\n"], "git would take the logs along"
    assert not done_while_it_waits, f"the program waits for work with files: {done_while_it_waits[:3]}"
    assert_moves_as_without_log(bus, before, "with a copy")

    places = {
        "the folder": (motor_log.pathlib.Path, "mkdir"), "the space": (motor_log.shutil, "disk_usage"), "the file": (motor_log.pathlib.Path, "open"),
        "a copy": (motor_log.shutil, "copyfile"), "the version of LeRobot": (motor_log, "version_of"), "git": (motor_log.subprocess, "run"),
    }
    for what, (where, name) in places.items():
        hangs, was_asked, gave_up = threading.Event(), threading.Event(), []
        the_real_one = getattr(where, name)

        def hang(*given, **more):
            if threading.current_thread() is threading.main_thread():
                return the_real_one(*given, **more)
            was_asked.set()
            gave_up.append(not hangs.wait(60))
            raise OSError("it hung")

        with logs_in_a_folder_of_their_own(), unittest.mock.patch.object(where, name, hang), unittest.mock.patch.object(motor_log, "CLOSING_SECONDS", 0.2):
            bus = act(program, with_log=True, set_up=real_cable, waits_for_git=False)
            hangs.set()
            bus.used.log.writer.join()
            bus.used.log.asking_git.join()
        assert was_asked.is_set() and not any(gave_up), f"{what}: asked for: {was_asked.is_set()}, and the program waited for it: {any(gave_up)}"
        assert_moves_as_without_log(bus, before, f"{what} hangs")
    print("M. All work with files is done in the background: when one of them hangs from the start, the program goes on as without the log.")


def raise_nothing_in_the_program():
    recording = pathlib.Path(FOLDER.name) / "played.txt"
    recording.write_text("# a recording\n")
    silent = lambda bus: (real_cable(bus), setattr(bus, "silent", (BEGINS_AT + 3, BEGINS_AT + 3.4)))
    program = logged_in_full(playing(short_recording(3)), recording)
    before = act(program, with_log=False, set_up=silent)
    places = [(motor_log.WatchedBus, name) for name in vars(motor_log.WatchedBus) if name.startswith("note_") or name == "tells_something_new"]
    places += [(motor_log.LoggedStream, "note_lines"), *((motor_log.MotorLog, name) for name in ("note", "row", "keep_a_copy", "finish"))]
    for where, name in places:
        the_real_one, calls, fails_from = getattr(where, name), 0, math.inf

        def fail(*given, **more):
            nonlocal calls
            if threading.current_thread() is threading.main_thread():
                calls += 1
                if calls >= fails_from:
                    raise MemoryError("no memory")
            return the_real_one(*given, **more)

        with unittest.mock.patch.object(where, name, fail):
            with logs_in_a_folder_of_their_own():
                act(program, with_log=True, set_up=silent)
            assert calls, f"{name} is never called"
            for fails_from in sorted({1, calls // 2 + 1, calls}):
                calls = 0
                with logs_in_a_folder_of_their_own():
                    bus = act(program, with_log=True, set_up=silent)
                assert_moves_as_without_log(bus, before, f"no memory in {name}, from call {fails_from} on")
                assert not bus.stiff and isinstance(bus.used.log.error, MemoryError), f"{name} from call {fails_from} on: {bus.used.log.error}"
    print(f"N. Without memory at the start, in the middle or at the end of any of {len(places)} steps of the log, the motors are still let go as without it.")


def hold_the_arm_as_without_log():
    kind = test_motors_let_go.failing(test_play_on_arm.FakeBus, [(BEGINS_AT + 3, "let go", (ELBOW,), 0.0)], False)
    presses = [(30, 30.3), *((3.6 + k * 0.0173, 3.9 + k * 0.0173, 12, 12.3) for k in range(20))]
    for ctrl_c_at in presses:
        before = act(playing(short_recording(4)), with_log=False, set_up=real_cable, kind=kind, ctrl_c_at=ctrl_c_at)
        with logs_in_a_folder_of_their_own() as folder:
            bus = act(playing(short_recording(4)), with_log=True, set_up=real_cable, kind=kind, ctrl_c_at=ctrl_c_at)
            _, rows = only_log_in(folder)
        assert_moves_as_without_log(bus, before, f"held, Ctrl-C at {ctrl_c_at}")
        assert "elbow_flex has let go" in bus.output and not bus.stiff, bus.output
        assert [row[3] for row in rows if row[0] == "torque_off"] == list(JOINTS), "the end is missing"
        temperatures = [(row[1], row[4], row[5]) for row in rows if row[0] == "read_one" and row[3] == "Present_Temperature"]
        said = [(round(at, 6), motor, values[motor]) for at, _, name, motor, _, values in bus.answers if name == "Present_Temperature"]
        assert said and temperatures == said, (temperatures[:3], said[:3])
    print("E. While the others hold the arm after one motor let go, two Ctrl-C switch the motors off at the same moment as without the log.")


def log_an_arm_that_is_moved_by_hand():
    def live(with_log):
        clock = Clock()
        bus = reporting()(clock, REST)
        real_cable(bus)
        motor_log.time = clock
        used = watch_from_now_on(bus) if with_log else bus
        bus.goal = list(REST)
        used.enable_torque()
        for joint in JOINTS:
            used.disable_torque(joint)
        seen = []
        for k in range(120 * 20):
            clock.t = BEGINS_AT + k / 120
            bus.position[0] = REST[0] + (max(k / 120 - 10, 0) * 300)
            seen.append(used.sync_read("Present_Position", num_retry=1))
        if with_log:
            used.disconnect(disable_torque=False)
        return seen, [question for question in bus.asked if question[1] != "disconnect"]

    with logs_in_a_folder_of_their_own() as folder:
        seen, questions = live(True)
        assert (seen, questions) == live(False), "by hand, the program gets other angles or asks something else than without the log"
        header, rows = only_log_in(folder)
    positions = [(row[1], row[4]) for row in rows if row[0] == "read"]
    still, moving = ([at for at, _ in positions if begins < at < ends] for begins, ends in ((BEGINS_AT, 9.5), (11.5, 16.5)))
    assert len(still) in (8, 9) and 598 <= len(moving) <= 602, (len(still), len(moving))
    assert all(values == list(seen[round((at - BEGINS_AT) * 120)].values()) for at, values in positions if at > 11.5), "the log has other angles than the program got"
    for (cable, set_up), rate, hold_up in itertools.product(CABLES.items(), (60, 120, 180), (0, 0.0021, 0.0045)):
        counts = [samples_recorded(with_log, set_up, rate, hold_up) for with_log in (False, True)]
        assert counts[0] == counts[1] > 100, f"{cable}, held up by {hold_up * 1000} ms now and then: of {rate} samples a second {counts[0]} were recorded in 2 s, {counts[1]} with the log"
    print(f"F. Moved by hand, the arm is asked the same: the log has the positions that the program reads, here {len(moving) / 5:.0f} a second, and about one a second while it stands still.")


def samples_recorded(with_log, set_up, rate, hold_up):
    clock = Clock()
    clock.strftime = time.strftime
    motor_log.time = clock
    bus = reporting()(clock, REST)
    set_up(bus)
    wire = test_play_on_arm.FakeSocket()
    path = pathlib.Path(FOLDER.name) / f"by hand {with_log} {set_up.__name__} {rate} {hold_up}.txt"

    def open_bus(*_):
        used = watch_from_now_on(bus) if with_log else bus
        ends_at = clock.t + 2
        bus.hold_ups = [(clock.t + k * 0.17, hold_up) for k in range(12)]

        def sync_read(*args, **more):
            if clock.t >= ends_at:
                raise KeyboardInterrupt
            return used.sync_read(*args, **more)

        return types.SimpleNamespace(sync_read=sync_read, disconnect=used.disconnect), CAL

    with (
        logs_in_a_folder_of_their_own(),
        unittest.mock.patch.multiple(stream_angles, open_bus=open_bus, find_port=lambda: "pretend arm", socket=wire, time=clock),
        unittest.mock.patch.object(sys, "argv", ["record.py", str(path), "--hz", str(rate)]),
        contextlib.redirect_stdout(io.StringIO()),
    ):
        record.main()
    return stream_angles.count_samples(path)


def survive_being_killed():
    with logs_in_a_folder_of_their_own() as folder:
        child = subprocess.Popen([sys.executable, __file__, "--until-killed"], stdout=subprocess.PIPE, text=True)
        seconds = [tuple(map(float, child.stdout.readline().split())) for _ in range(ROWS_BEFORE_IT_IS_KILLED)]
        gives_up_at = time.monotonic() + 60
        written = lambda: "".join(path.read_text(encoding="utf8") for path in folder.glob("*/*.jsonl")).count('["read",')
        while time.monotonic() < gives_up_at and written() < ROWS_BEFORE_IT_IS_KILLED:
            time.sleep(0.1)
        child.kill()
        child.wait()
        header, rows = only_log_in(folder)
    readings = [row for row in rows if row[0] == "read"][-ROWS_BEFORE_IT_IS_KILLED:]
    fits = [before - 1e-5 <= row[1] <= after + 1e-5 for row, (before, after) in zip(readings, seconds)]
    assert len(fits) == ROWS_BEFORE_IT_IS_KILLED and all(fits), f"the log ends at {rows[-1][1]}, the program at {seconds[-1]}"
    print("I. When the program is killed, its log has everything up to then.")


def read_until_killed():
    bus = reporting()(types.SimpleNamespace(t=0.0, sleep=lambda seconds: None), REST)
    watched = motor_log.watched(bus, CAL)
    watched.motors_are_on = True
    for _ in range(ROWS_BEFORE_IT_IS_KILLED):
        time.sleep(1 / 60)
        before = time.perf_counter()
        watched.sync_read("Present_Position", normalize=False, num_retry=3)
        print(before - watched.log.started, time.perf_counter() - watched.log.started, flush=True)
    time.sleep(60)


def begin_with_every_program_that_opens_the_arm():
    def logs_after(start, clock):
        bus = reporting()(clock, REST)
        motor_log.time = clock
        opening = {"connect": lambda *_: bus, "CALIBRATION_FILE": saved, "read_stored_calibration": lambda bus: CAL}
        with logs_in_a_folder_of_their_own() as folder, unittest.mock.patch.multiple(stream_angles, **opening):
            with contextlib.redirect_stdout(io.StringIO()) as printed, contextlib.redirect_stderr(io.StringIO()):
                start()
            bus.output = printed.getvalue()
            header, rows = only_log_in(folder)
            copies = [path.read_bytes() for path in folder.glob("*/*") if path.suffix == ".txt" or path.suffix == ".xml"]
        assert any(row[0] == "read" for row in rows), rows[:5]
        return bus, [row[3] for row in rows if row[0] == "said"], copies

    saved = pathlib.Path(FOLDER.name) / "my_leader_arm.json"
    saved.write_text(json.dumps(CAL))

    def only_read():
        opened, calibration = stream_angles.open_bus("pretend arm")
        opened.sync_read("Present_Position", num_retry=1)
        opened.disconnect(disable_torque=False)

    logs_after(only_read, Clock())

    def started_with(program, *words, **instead):
        def start():
            with (
                unittest.mock.patch.object(sys, "argv", [program.__file__, "--port", "pretend arm", *words]),
                unittest.mock.patch.object(builtins, "input", lambda prompt="": ""),
                unittest.mock.patch.object(play_on_arm, "REPORT_PROGRESS", False),
                unittest.mock.patch.dict(vars(program), instead),
            ):
                program.main()

        return start

    world = pathlib.Path(FOLDER.name) / "a world"
    (world / "recordings").mkdir(parents=True)
    (world / "scene.xml").write_text('<scene><part name="box" width="0.034" density="700"/></scene>')
    recording = world / "recordings" / "made by hand.txt"
    lines = [stream_angles.format_sample(k, at, values) + "\n" for k, (at, values) in enumerate(short_recording(6))]
    recording.write_text("".join(lines))
    clock = play_on_arm.time = Clock()
    play_on_arm.socket = test_play_on_arm.FakeSocket()
    bus, said, copies = logs_after(started_with(play_on_arm, str(recording)), clock)
    assert len(bus.sent) > 200 and "Back at rest." in said, said
    assert sorted(copies) == sorted([recording.read_bytes(), (world / "scene.xml").read_bytes()]), f"{len(copies)} copies, and not of the recording and its world"

    the_real_copy = shutil.copyfile

    def copy_or_refuse(path, copy):
        if path.name == "scene.xml":
            raise PermissionError(13, "Permission denied")
        return the_real_copy(path, copy)

    def refuse_to_look(path):
        if path.name == "scene.xml":
            raise PermissionError(13, "Permission denied")
        return the_real_look(path)

    the_real_look = pathlib.Path.is_file
    (pathlib.Path(FOLDER.name) / "recordings").mkdir()
    without_world = pathlib.Path(FOLDER.name) / "recordings" / "of no world.txt"
    without_world.write_bytes(recording.read_bytes())
    for path, copies_expected, complaints in ((recording, 1, 1), (without_world, 1, 0)):
        clock = play_on_arm.time = Clock()
        with (
            unittest.mock.patch.object(motor_log.shutil, "copyfile", copy_or_refuse if complaints else the_real_copy),
            unittest.mock.patch.object(pathlib.Path, "is_file", refuse_to_look),
        ):
            bus, said, copies = logs_after(started_with(play_on_arm, str(path)), clock)
        complained = bus.output.count("The log of the motors has no copy of scene.xml")
        assert len(bus.sent) > 200 and (len(copies), complained) == (copies_expected, complaints), (len(bus.sent), len(copies), said)

    clock = play_on_arm.time = Clock()
    sliders = lambda: test_drive_arm.PretendSliders(clock, [(1.0, test_drive_arm.ARM_RAISED)], 3.0)
    with unittest.mock.patch.object(sys, "stdin", io.StringIO()):
        bus, said, copies = logs_after(started_with(drive_arm, Goals=sliders, LOG=pathlib.Path(FOLDER.name) / "drive_arm.log"), clock)
    assert len(bus.sent) > 100 and "Back at rest." in said and not any(line.startswith("SUPPLY") for line in said), said

    def tap(bus, *_):
        print("Touch 1")
        bus.sync_read("Present_Position", normalize=False)
        bus.disconnect(disable_torque=False)

    bus, said, copies = logs_after(started_with(tap_table, "--live", run=tap), Clock())
    assert said == ["Touch 1"] and copies == [tap_table.JOINT_MAP.read_bytes()], (said, len(copies))
    print("J. Whoever opens the arm gets a log: to read it, for a recording, for the sliders and to tap the table.")


def say_in_short_what_is_in_a_log():
    with logs_in_a_folder_of_their_own() as folder:
        bus = act(playing(short_recording(5)), with_log=True, set_up=real_cable)
        (path,) = folder.glob("*/*.jsonl")
        with path.open("a") as file:
            file.write('["failed",9,0,"copy of scene.xml","PermissionError"]\n["read",9')
        said = motor_log.summary(path)
    assert "usually 16.7 ms apart" in said and "0 reads or writes failed" in said and ", 0 a whole step late" in said, said
    lowest, highest = (edge(round(position[ELBOW]) for _, position in bus.readings) for edge in (min, max))
    assert re.search(rf"^elbow_flex +{lowest} to {highest} +4\.\d$", said, re.M), (lowest, highest, said)
    with logs_in_a_folder_of_their_own() as folder:
        act(playing(short_recording(5)), with_log=True, set_up=lambda bus: (real_cable(bus), bus.hold_ups.append((BEGINS_AT + 1, 0.021))))
        (path,) = folder.glob("*/*.jsonl")
        assert ", 1 a whole step late" in motor_log.summary(path), motor_log.summary(path)
    broken = [pathlib.Path(FOLDER.name) / "broken" / "arm" / f"{name}.jsonl" for name in ("cut off", "empty")]
    broken[0].parent.mkdir(parents=True)
    for path, text in zip(broken, ('{"so101_motor_log": 1, "sou', "")):
        path.write_text(text)
    with contextlib.redirect_stdout(io.StringIO()) as listed, unittest.mock.patch.object(sys, "argv", ["motor_log.py", "--all"]):
        with unittest.mock.patch.dict(os.environ, SO101_MOTOR_LOGS=str(broken[0].parent.parent)):
            motor_log.main()
    assert listed.getvalue().count("can't be read") == 2, listed.getvalue()
    print("K. The summary of a log, here one whose last line was cut off:\n    | " + said.replace("\n", "\n    | "))


def logged_in_full(program, file):
    def run(bus, clock):
        motor_log.log_what_is_said(bus)
        motor_log.keep_a_copy(bus, file)
        return program(bus, clock)

    return run


def carrying_a_box():
    poses, samples = [REST, *test_jaw_holds.carry()], []
    for number, (before, after) in enumerate(zip(poses, poses[1:])):
        samples += [(1000 + number * 3 + k / 120, test_play_on_arm.angles([a + (b - a) * min(k / 240, 1) for a, b in zip(before, after)])) for k in range(360)]
    return samples


def one_after_another(values):
    return [value for k, value in enumerate(values) if k == 0 or value != values[k - 1]]


def say_what_the_program_was_doing():
    recording = pathlib.Path(FOLDER.name) / "a recording.txt"
    recording.write_bytes(b"# made by hand\n1 2 3\r\n")

    def steps_of(program, **how):
        with logs_in_a_folder_of_their_own() as folder:
            bus = act(logged_in_full(program, recording), with_log=True, **{"set_up": real_cable} | how)
            header, rows = only_log_in(folder)
            bus.copies = [path.read_bytes() for path in folder.glob("*/*recording.txt")]
        steps, goals = rows_of(header, rows, "step"), rows_of(header, rows, "goals")
        bus.said = [row[3] for row in rows if row[0] == "said"]
        assert len(steps) == len(goals) == len(bus.sent), (len(steps), len(goals), len(bus.sent))
        return bus, [step | {"sent": goal["ticks"], "goal_at": goal["seconds"]} for step, goal in zip(steps, goals)]

    bus, steps = steps_of(playing(carrying_a_box()), kind=test_jaw_holds.Box)
    assert bus.code == 0 and bus.copies == [recording.read_bytes()], (bus.output, bus.copies)
    doing = one_after_another([step["doing"] for step in steps])
    assert doing[:2] == ["going to the start", "playing"] and doing[-1] == "arrive" and len(doing) >= 4, doing
    seconds = [step["recording_seconds"] for step in steps if step["doing"] == "playing"]
    assert seconds == sorted(seconds) and 17 < seconds[-1] <= 18 and max(later - earlier for earlier, later in zip(seconds, seconds[1:])) < 0.02 and all(step["recording_seconds"] is None for step in steps if step["doing"] == "arrive")
    for step in steps:
        assert step["sent"][:5] == step["wanted"][:5] and step["sent"][5] >= step["wanted"][5], step
        assert step["jaw_held_gently"] or step["sent"] == step["wanted"] or step["doing"] == "playing", step
    gentler = [step for step in steps if step["sent"][5] - step["wanted"][5] > 20]
    held = sum(step["jaw_held_gently"] and step["jaw_shut_on_something"] for step in steps)
    assert len(gentler) > 200 and held > 200, (len(gentler), held)
    assert "Going back to rest..." in bus.said and "Back at rest." in bus.said, bus.said
    usual = sorted(step["late_ms"] for step in steps)[len(steps) // 2]
    assert 1 < usual < 4, f"a goal is out {usual} ms after its turn, and the cable alone takes 2.2 ms"
    for held_up in (0.009, 0.021):
        bus, steps = steps_of(playing(short_recording(1)), set_up=lambda bus: (real_cable(bus), bus.hold_ups.append((BEGINS_AT + 1, held_up))))
        late = [step["late_ms"] - usual for step in steps[2:]]
        worst = late.index(max(late))
        assert abs(late[worst] - held_up * 1000) < 1 and abs(late[worst + 1]) < 1, f"held up by {held_up * 1000} ms, the log says {late[worst - 1 : worst + 2]}"

    bus, steps = steps_of(playing(short_recording(1)), set_up=lambda bus: (real_cable(bus), setattr(bus, "seconds_a_motor", 0.004)))
    gaps = [(later["goal_at"] - earlier["goal_at"]) * 1000 for earlier, later in zip(steps[1:], steps[2:])]
    late = [step["late_ms"] for step in steps[2:]]
    off = [abs(gap - late_ms) for gap, late_ms, step in zip(gaps, late, steps[2:]) if step["doing"] == "playing"]
    assert sum(late_ms > 0 for late_ms in late) > 0.9 * len(late) and sorted(off)[len(off) // 2] < 0.5, (late[:5], off[:5])

    blocked = lambda bus: (real_cable(bus), setattr(bus, "wall", (LIFT, REST[LIFT] + 300)))
    bus, steps = steps_of(playing(short_recording(1)), set_up=blocked)
    assert any(line.startswith("Stopped: shoulder_lift is ") and "behind its goal" in line for line in bus.said), bus.said

    bus, steps = steps_of(playing(short_recording(1)), ctrl_c_at=(1.5,))
    assert one_after_another([step["stop_presses"] for step in steps]) == [0, 1] and "Stopping early." in bus.said, bus.said

    sags = lambda bus: (real_cable(bus), setattr(bus, "volts_at", lambda moment: 40 if 3 <= moment < 3.5 else 46))
    bus, steps = steps_of(following([(1.0, test_drive_arm.ARM_RAISED)], 9.0), set_up=sags)
    waits = one_after_another([step["waits_for"] for step in steps])
    assert waits == [None, "supply", None] and any(step["doing"] == "following the sliders" for step in steps), waits
    slow = lambda bus: (real_cable(bus), setattr(bus, "weak", (ELBOW, 14)))
    bus, steps = steps_of(following([(1.0, test_drive_arm.ELBOW_OUT)], 9.0), set_up=slow, kind=test_drive_arm.WeakServos)
    assert {step["waits_for"] for step in steps} == {None, "elbow_flex"}, {step["waits_for"] for step in steps}
    print("G. For each step the log says what the program was doing, which goal it wanted, how late it was and what it waited for, and why it stopped.")


def pass_on_what_goes_wrong():
    class Dead(reporting()):
        def _answer(self):
            self.raised = ConnectionError("dead")
            raise self.raised

        def sync_write(self, *args, **more):
            self._answer()

    clock = Clock()
    motor_log.time = clock
    with logs_in_a_folder_of_their_own() as folder:
        watched = watch_from_now_on(Dead(clock, REST))
        calls = {
            f"sync_write Goal_Position {dict.fromkeys(JOINTS, 2000)}": lambda: watched.sync_write("Goal_Position", dict.fromkeys(JOINTS, 2000)),
            "write Goal_Position elbow_flex 2000": lambda: watched.write("Goal_Position", "elbow_flex", 2000),
            "enable_torque": watched.enable_torque,
            "disable_torque gripper": lambda: watched.disable_torque("gripper"),
            "sync_read Torque_Enable": lambda: watched.sync_read("Torque_Enable"),
            "sync_read Present_Position num_retry=1": lambda: watched.sync_read("Present_Position", num_retry=1),
            "sync_read Present_Temperature motors=gripper": lambda: watched.sync_read("Present_Temperature", motors="gripper"),
        }
        for what, call in calls.items():
            try:
                call()
            except ConnectionError as error:
                assert error is watched.bus.raised, f"{what}: the program gets another error"
                continue
            raise AssertionError(f"{what} failed, and the program was not told")
        watched.disconnect(disable_torque=False)
        _, rows = only_log_in(folder)
    failed = [(row[3], row[4]) for row in rows if row[0] == "failed"]
    assert failed == [(what, "ConnectionError: dead") for what in calls], failed
    print("H. What fails on the cable still reaches the program, and each is in the log.")


def carefully(samples):
    def program(bus, clock):
        tap_table.time = clock
        stop = play_on_arm.StopRequests()
        driver = tap_table.CarefulDriver(bus, CAL, stop)
        play_on_arm.switch_motors_on(bus, list(REST), stop)
        driver.most_degrees_behind = 30
        try:
            for k in range(samples):
                driver.send([REST[0] + k, *REST[1:]])
        except play_on_arm.Blocked as blocked:
            return f"{blocked}"
        except KeyboardInterrupt:
            return "stopped"
        finally:
            play_on_arm.release(bus)

    return program


def a_random_run(seed):
    luck = random.Random(seed)
    question, more, lost = luck.uniform(0.0003, 0.006), luck.choice([0, 0.003, 0.03]), luck.choice([0, 0.002, 0.05])
    sags = [(BEGINS_AT + luck.uniform(1, 5), luck.uniform(0.02, 0.4), luck.choice([30, 40])) for _ in range(luck.choice([0, 1, 3]))]
    presses = luck.choice([(), (luck.uniform(0, 6),), (at := luck.uniform(0, 6), at + 0.3)])
    lets_go_at = luck.choice([None, luck.uniform(1, 5)])
    if lets_go_at:
        presses = (*presses, 20, 20.3)
    moves = luck.choice([carefully(luck.randrange(150, 350)), playing(short_recording(seed)), following([(1.0, test_drive_arm.ARM_RAISED)], 6.0)])

    def set_up(bus):
        bus.luck, bus.seconds_a_question, bus.most_seconds_more, bus.share_lost = random.Random(seed), question, more, lost
        bus.volts_at = lambda moment: min([volts for begins, lasts, volts in sags if begins <= moment < begins + lasts], default=46)

    def run(with_log):
        kind = test_motors_let_go.failing(test_play_on_arm.FakeBus, [(BEGINS_AT + lets_go_at, "let go", (ELBOW,), 0.0)] if lets_go_at else [], False)
        with logs_in_a_folder_of_their_own():
            return act(moves, with_log, set_up, kind, presses)

    return run, f"seed {seed}, {question * 1000:.2f} ms a question, up to {more} s more, {lost} lost, sags {sags}, Ctrl-C at {presses}, lets go at {lets_go_at}"


def ask_the_same_whatever_happens():
    said, lost, sagged = "", 0, 0
    for seed in range(RANDOM_RUNS):
        run, what = a_random_run(seed)
        bus, without = run(True), run(False)
        assert_moves_as_without_log(bus, without, what)
        said, lost = said + bus.output, lost + bus.lost
        sagged += any(name == "Present_Voltage" and min(values.values()) <= 40 for *_, name, _, _, values in bus.answers)
    happened = {what: said.count(what) for what in ("Stopping early.", "Back at rest.", "has let go")} | {"lost answers": lost, "a low supply": sagged}
    assert min(happened.values()) >= 5, f"these runs try too little: {happened}"
    print(f"L. {RANDOM_RUNS} random runs on slow, uneven and lossy cables, with Ctrl-C, drops of the supply and a motor that lets go: each goes exactly as without the log.")


def main():
    ask_the_motors_the_same_at_the_same_time()
    ask_the_same_whatever_happens()
    log_what_the_motors_said()
    play_on_when_the_disk_fails()
    leave_all_work_with_files_to_the_background()
    raise_nothing_in_the_program()
    hold_the_arm_as_without_log()
    log_an_arm_that_is_moved_by_hand()
    say_what_the_program_was_doing()
    pass_on_what_goes_wrong()
    motor_log.time = time
    survive_being_killed()
    begin_with_every_program_that_opens_the_arm()
    say_in_short_what_is_in_a_log()
    print("\nAll checks of the motor log passed.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--until-killed", action="store_true")
    read_until_killed() if parser.parse_args().until_killed else main()
