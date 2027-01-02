#!/usr/bin/env python3
import argparse
import atexit
import builtins
import contextlib
import io
import itertools
import json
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
from test_play_on_arm import CAL, REST, TICKS_PER_DEGREE

FOLDER = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
atexit.register(FOLDER.cleanup)
NUMBERS = {joint: CAL[joint]["id"] for joint in JOINTS}
SETTINGS = {"Return_Delay_Time": (7, 1), "Phase": (18, 1), "P_Coefficient": (21, 1), "Torque_Limit": (48, 2), "Present_Position": (56, 2)}
FAULTY_ELBOW = 32
FAULTY_FROM = 3.4
LIFT, ELBOW = JOINTS.index("shoulder_lift"), JOINTS.index("elbow_flex")
SECONDS_FOR_A_LOST_ANSWER = 0.05
NO_ANSWER = -6
REGISTERS = {
    "position": (56, 2, 15), "speed": (58, 2, 15), "load": (60, 2, 10), "volts": (62, 1, None), "temperature": (63, 1, None), "register_64": (64, 1, None),
    "faults": (65, 1, None), "moving": (66, 1, None), "goal_in_motor": (67, 2, 15), "current": (69, 2, 15),
}
BEGINS_AT = 1.0
ROWS_BEFORE_IT_IS_KILLED = 50


class Clock(test_play_on_arm.Clock):
    def monotonic_ns(self):
        return round(self.t * 1e9)


def with_sign(value, sign_bit):
    return abs(value) | (1 << sign_bit if value < 0 else 0)


def reporting(bus_kind=test_play_on_arm.FakeBus):
    class MotorsThatReport(bus_kind):
        motors = {joint: types.SimpleNamespace(id=number, model="sts3215") for joint, number in NUMBERS.items()}
        model_ctrl_table, model_number_table = {"sts3215": SETTINGS}, {"sts3215": 777}
        port = "/dev/tty.usbmodem12345"
        seconds_a_question, seconds_a_motor, seconds_a_byte = 0.0, 0.0, 0.0
        extra_seconds_for_long_answers = 0.0
        loses = staticmethod(lambda is_long: False)
        cuts_answers_to = None
        lost_looks = frozenset()
        volts_at = staticmethod(lambda moment: 46)

        def __init__(self, *args, **more):
            super().__init__(*args, **more)
            self.sync_reader = types.SimpleNamespace(data_dict={})
            self.truth, self.goal_times, self.long_questions, self.released_times = [], [], [], []
            self.hold_ups, self.looks = [], 0

        def take_time_for(self, motors, size):
            self.clock.sleep(self.seconds_a_question + motors * (self.seconds_a_motor + (6 + size) * self.seconds_a_byte))
            if self.hold_ups and self.clock.t >= self.hold_ups[0][0]:
                self.clock.sleep(self.hold_ups.pop(0)[1])

        def loses_this_look(self, of_all_positions):
            if not (of_all_positions and self.torque):
                return False
            self.looks += 1
            if self.looks in self.lost_looks:
                self.clock.sleep(SECONDS_FOR_A_LOST_ANSWER)
                return True
            return False

        def loses_an_answer(self, is_long):
            if self.loses(is_long):
                self.clock.sleep(SECONDS_FOR_A_LOST_ANSWER)
                return True
            return False

        def sync_read(self, name, normalize=True, num_retry=0, motors=None):
            if name in ("ID", "Model_Number"):
                self.take_time_for(6, 1)
                return NUMBERS if name == "ID" else dict.fromkeys(JOINTS, 777)
            for tries_left in reversed(range(1 + num_retry)):
                self.take_time_for(1 if motors else 6, 2 if name == "Present_Position" else 1)
                try:
                    if self.loses_this_look(name == "Present_Position" and not motors) or self.loses_an_answer(is_long=False):
                        raise ConnectionError("There is no status packet!")
                    values = super().sync_read(name, normalize, 0, motors)
                    break
                except ConnectionError:
                    if not tries_left:
                        raise
            if name == "Present_Voltage" and not motors:
                return {joint: self.volts_at(self.clock.t) + number % 3 for number, joint in enumerate(JOINTS)}
            if normalize and name == "Present_Position":
                return {joint: degrees for joint, degrees in zip(values, self._normalize({NUMBERS[j]: v for j, v in values.items()}).values())}
            return values

        def _normalize(self, ids_values):
            return {number: ticks * 360 / 4095 for number, ticks in ids_values.items()}

        def memory_of(self, joint, position):
            number = JOINTS.index(joint)
            moment = round(self.clock.t * 1000)
            said = {
                "position": position, "speed": (moment * 7 + number) % 801 - 400, "load": (moment * 3 + number) % 1601 - 800,
                "volts": self.volts_at(self.clock.t) + number % 3, "temperature": 30 + number, "register_64": 7 + number, "faults": FAULTY_ELBOW if number == ELBOW and self.clock.t > FAULTY_FROM else 0,
                "moving": moment % 2, "goal_in_motor": round(self.goal[number] or 0), "current": (moment + 11 * number) % 301 - 150,
            }
            memory = bytearray(range(100, 200))
            memory[18], memory[48:50] = 4, (1000).to_bytes(2, "little")
            for (address, size, sign_bit), value in zip(
                ((56, 2, 15), (58, 2, 15), (60, 2, 10), (62, 1, 7), (63, 1, 7), (64, 1, 7), (65, 1, 7), (66, 1, 7), (67, 2, 15), (69, 2, 15)), said.values()
            ):
                memory[address : address + size] = with_sign(value, sign_bit).to_bytes(size, "little")
            return memory, said

        def _is_comm_success(self, outcome):
            return outcome == 0

        def _sync_read(self, first, size, numbers, *, num_retry, raise_on_error):
            assert num_retry == 0 and not raise_on_error, "a longer question was asked more than once"
            self.long_questions.append(self.clock.t)
            self.sync_reader.data_dict = {number: [] for number in numbers}
            joints = [joint for joint in JOINTS if NUMBERS[joint] in numbers]
            self.take_time_for(len(joints), size)
            self.clock.sleep(self.extra_seconds_for_long_answers)
            if self.loses_this_look(first == 56 and len(joints) == 6) or self.loses_an_answer(is_long=True):
                return {}, NO_ANSWER
            alone = {"motors": joints[0]} if len(joints) == 1 else {}
            try:
                where = super().sync_read("Present_Position", normalize=False, **alone)
                holds = super().sync_read("Torque_Enable", normalize=False, **alone)
            except ConnectionError:
                return {}, NO_ANSWER
            said = {}
            for joint in joints:
                memory, said[joint] = self.memory_of(joint, where[joint])
                memory[40] = holds[joint]
                self.sync_reader.data_dict[NUMBERS[joint]] = list(memory[first : first + size][: self.cuts_answers_to])
            if first in (40, 56):
                self.truth.append((self.clock.t, said))
            return dict.fromkeys(numbers, 0), 0

        def sync_write(self, name, values, normalize=True, num_retry=0):
            self.goal_times.append(self.clock.t)
            super().sync_write(name, values, normalize, num_retry)

        def disable_torque(self, motors=None, **more):
            self.released_times.append(self.clock.t)
            super().disable_torque(motors, **more)

    return MotorsThatReport


@contextlib.contextmanager
def logs_in_a_folder_of_their_own():
    with tempfile.TemporaryDirectory(dir=FOLDER.name, ignore_cleanup_errors=True) as folder, unittest.mock.patch.dict(os.environ, SO101_MOTOR_LOGS=folder):
        yield pathlib.Path(folder)


def only_log_in(folder):
    (path,) = folder.glob("*/*.jsonl")
    return motor_log.read_log(path)


def rows_of(header, rows, kind):
    columns = motor_log.columns_of(header, rows, kind)
    return [dict(zip(columns, values)) for values in zip(*columns.values())]


def watch_from_now_on(bus, has_a_log=True):
    with contextlib.redirect_stdout(io.StringIO()) as said:
        watched = motor_log.watched(bus, CAL)
    assert isinstance(watched, motor_log.WatchedBus) == has_a_log, said.getvalue()
    bus.readings.clear()
    bus.truth.clear()
    bus.long_questions.clear()
    bus.said_at_opening = said.getvalue()
    return watched


def act(program, with_log, set_up=lambda bus: None, kind=test_play_on_arm.FakeBus, ctrl_c_at=(), has_a_log=True):
    clock = Clock()
    bus = reporting(kind)(clock, REST)
    set_up(bus)
    wire = test_play_on_arm.FakeSocket()
    play_on_arm.time = motor_log.time = clock
    play_on_arm.socket = wire
    bus.datagrams = wire.datagrams
    used = bus.used = watch_from_now_on(bus, has_a_log) if with_log else bus
    assert clock.t < BEGINS_AT, f"opening the arm takes {clock.t:.2f} s longer"
    clock.sleep(BEGINS_AT - clock.t)
    if with_log and has_a_log:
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
    bus.seconds_a_question, bus.seconds_a_byte = 0.0005, 0.00001


def motors_slow_to_answer(bus):
    real_cable(bus)
    bus.seconds_a_motor = 0.0005


def too_slow_for_60_a_second(bus):
    real_cable(bus)
    bus.seconds_a_motor = 0.0015


CABLES = {"a quick cable": real_cable, "motors that wait 0.5 ms": motors_slow_to_answer, "motors too slow for 60 a second": too_slow_for_60_a_second}


def lines_besides_the_log(bus):
    return [line for line in bus.output.splitlines() if not line.startswith(("Supply voltage", "The log of the motors"))]


def assert_moves_as_without_log(bus, before, what, seconds_later=1e-6):
    assert bus.code == before.code and bus.sent == before.sent, f"{what}: the log changed what the arm was told"
    assert lines_besides_the_log(bus) == lines_besides_the_log(before), f"{what}: {bus.output}"
    late = max(with_log - without for with_log, without in zip(bus.goal_times, before.goal_times))
    assert late < seconds_later, f"{what}: a goal came {late * 1000:.2f} ms later than without the log"
    assert len(bus.released_times) == len(before.released_times), f"{what}: {len(bus.released_times)} motors were switched off"
    assert max(with_log - without for with_log, without in zip(bus.released_times, before.released_times)) < seconds_later, f"{what}: the motors were switched off later"


def never_hold_up_a_move():
    steps = [(1.5, test_drive_arm.ARM_RAISED), (4.0, test_drive_arm.TO_THE_SIDE)]
    programs = {f"recording {seed}": playing(short_recording(seed)) for seed in range(4)} | {"the sliders": following(steps, 7.0)}
    for cable, set_up in CABLES.items():
        for name, program in programs.items():
            # The sliders' goals depend on the clock, so on a cable that is too slow they come at other places.
            if name == "the sliders" and set_up is too_slow_for_60_a_second:
                continue
            before = act(program, with_log=False, set_up=set_up)
            with logs_in_a_folder_of_their_own():
                bus = act(program, with_log=True, set_up=set_up)
            assert_moves_as_without_log(bus, before, f"{name}, {cable}")
            if set_up is real_cable:
                early = max(without - with_log for with_log, without in zip(bus.goal_times, before.goal_times))
                assert early < 0.001, f"{name}: a goal came {early * 1000:.2f} ms earlier than without the log"
    print(f"A. {len(programs)} moves on {len(CABLES)} cables: the arm is told the same goals, and none comes later than without the log.")


def log_what_the_motors_said():
    with logs_in_a_folder_of_their_own() as folder:
        bus = act(playing(short_recording(1)), with_log=True, set_up=real_cable)
        header, rows = only_log_in(folder)
    assert header["so101_motor_log"] == 1 and header["joints"] == list(JOINTS) and header["calibration"] == CAL
    assert header["settings"]["elbow_flex"]["Torque_Limit"] == 1000 and header["settings"]["gripper"]["Phase"] == 4, header["settings"]
    assert bytes.fromhex(header["settings_as_read"]["0"]["elbow_flex"])[48:50] == (1000).to_bytes(2, "little")
    assert header["port"] == bus.port and header["source"] == "real arm"
    described = {name: (said["address"], said["bytes"], said["direction_bit"]) for name, said in header["registers"].items()}
    assert described == REGISTERS and all(said["meaning"] for said in header["registers"].values()), described
    logged = rows_of(header, rows, "reading")
    said = [truth for _, truth in bus.truth]
    assert len(logged) >= len(said), (len(logged), len(said))
    for reading, truth in zip(logged[-len(said):], said):
        for name in REGISTERS:
            assert reading[name] == [truth[joint][name] for joint in JOINTS], (name, reading, truth)
    goals = rows_of(header, rows, "goals")
    assert [goal["ticks"] for goal in goals] == bus.sent
    at_opening = logged[:-len(said)]
    gaps = [later["seconds"] - earlier["seconds"] for earlier, later in zip(logged[len(at_opening) + 2:], logged[len(at_opening) + 3:])]
    assert 1 / 60.5 < sum(gaps) / len(gaps) < 1 / 59.5 and max(gaps) < 0.03, (sum(gaps) / len(gaps), max(gaps))
    switched_on = next(row[1] for row in rows if row[0] == "torque_on")
    assert len(at_opening) >= 3 and at_opening[-1]["seconds"] < switched_on, "nothing was logged before the motors were switched on"
    assert all(0.5 < reading["took_ms"] < 3 for reading in logged), "how long a read took is wrong"
    assert any(reading["current"][0] < 0 for reading in logged) and any(reading["load"][0] < 0 for reading in logged)
    assert {row[0] for row in rows} >= {"torque_on", "write", "read"}, {row[0] for row in rows}
    assert [row[3] for row in rows if row[0] == "torque_off"] == list(JOINTS), [row for row in rows if row[0] == "torque_off"]
    answer = subprocess.run(["git", "-C", os.path.dirname(__file__), "rev-parse", "HEAD"], capture_output=True, text=True)
    (code,) = rows_of(header, rows, "code")
    assert code["commit"] == (answer.stdout.strip() or None), code
    print(f"B. {len(logged)} readings and {len(goals)} goals in the log are what the motors said and were told, 60 a second.")


def play_on_when_reports_fail():
    samples = short_recording(2)
    before = act(playing(samples), with_log=False, set_up=real_cable)
    always = lambda bus: (real_cable(bus), setattr(bus, "loses", lambda is_long: is_long))
    cut_off = lambda bus: (real_cable(bus), setattr(bus, "cuts_answers_to", 9))
    slow = lambda bus: (real_cable(bus), setattr(bus, "extra_seconds_for_long_answers", 0.004))
    for what, set_up in {"never answered": always, "cut off": cut_off, "slow": slow}.items():
        with logs_in_a_folder_of_their_own() as folder:
            bus = act(playing(samples), with_log=True, set_up=set_up)
            header, rows = only_log_in(folder)
        assert_moves_as_without_log(bus, before, f"long reads {what}")
        assert not bus.long_questions, f"long reads {what}: the log still tries them while the arm moves"
        assert "gets only positions and volts" in bus.said_at_opening, bus.said_at_opening
        assert sum(row[0] == "read" and row[3] == "Present_Position" for row in rows) >= len(bus.sent), "the positions are missing"

    for seed in range(12):
        luck = random.Random(seed)
        share = luck.choice([0.01, 0.05, 0.1])
        moving_only = lambda bus: lambda is_long: bus.torque and luck.random() < share
        set_up = lambda bus: (real_cable(bus), setattr(bus, "loses", moving_only(bus)))
        with logs_in_a_folder_of_their_own() as folder:
            bus = act(playing(samples), with_log=True, set_up=set_up)
            header, rows = only_log_in(folder)
        assert test_play_on_arm.off_rest(bus) <= 3, f"seed {seed}: {bus.output}"
        assert any(row[0] == "failed" for row in rows) or share < 0.1
        assert all(row[5] == list(JOINTS) for row in rows if row[0] == "failed" and row[3] == "reading"), "who did not answer is missing"
        lost_looks = {luck.randrange(4, 300) for _ in range(luck.randrange(1, 9))}
        set_up = lambda bus: (real_cable(bus), setattr(bus, "lost_looks", lost_looks))
        with logs_in_a_folder_of_their_own():
            bus = act(playing(samples), with_log=True, set_up=set_up)
        without = act(playing(samples), with_log=False, set_up=set_up)
        assert_moves_as_without_log(bus, without, f"looks {sorted(lost_looks)} lost", seconds_later=0.001 * len(lost_looks))

    def grows_slow(bus):
        real_cable(bus)
        bus.clock.events.append((BEGINS_AT + 1, lambda: setattr(bus, "extra_seconds_for_long_answers", 0.01)))

    with logs_in_a_folder_of_their_own():
        bus = act(playing(samples), with_log=True, set_up=grows_slow)
    assert_moves_as_without_log(bus, before, "long reads that grow slow", seconds_later=0.05)
    assert 50 < len(bus.long_questions) < 70, f"{len(bus.long_questions)} long reads, though they had become slow"
    lost = iter(range(10**6))
    every_tenth = lambda bus: (real_cable(bus), setattr(bus, "loses", lambda is_long: is_long and bus.torque and next(lost) % 10 == 0))
    with logs_in_a_folder_of_their_own():
        bus = act(playing(samples), with_log=True, set_up=every_tenth)
    assert len(bus.long_questions) > 0.95 * len(bus.sent), "the log stopped asking though most answers came"

    with logs_in_a_folder_of_their_own():
        breaks = lambda bus: (real_cable(bus), setattr(bus, "loses", lambda is_long: is_long and bus.torque))
        bus = act(playing(samples), with_log=True, set_up=breaks)
    assert len(bus.long_questions) <= 2 + 3, f"{len(bus.long_questions)} long reads were tried though none came back"
    assert bus.code == 0 and test_play_on_arm.off_rest(bus) <= 3
    print("C. Reports that never come, are cut off, are slow or get lost now and then: the arm plays to the end, and the log stops asking if they keep failing.")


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
        bus = act(playing(samples), with_log=True, set_up=real_cable, has_a_log=False)
        assert "less than 1 GB is free" in bus.said_at_opening and not list(folder.glob("*/*")), bus.said_at_opening
    assert_moves_as_without_log(bus, before, "a disk that is nearly full")

    in_the_way = pathlib.Path(FOLDER.name) / "a file where the folder should be"
    in_the_way.write_text("")
    with unittest.mock.patch.dict(os.environ, SO101_MOTOR_LOGS=str(in_the_way)):
        bus = act(playing(samples), with_log=True, set_up=real_cable, has_a_log=False)
    assert "can't be written" in bus.said_at_opening, bus.said_at_opening
    assert_moves_as_without_log(bus, before, "no folder")
    print("D. A full disk, one that hangs and a folder that can't be made: the arm moves as without the log, and the program says so.")


def log_while_the_arm_is_held():
    lets_go_at = BEGINS_AT + 3
    kind = test_motors_let_go.failing(test_play_on_arm.FakeBus, [(lets_go_at, "let go", (ELBOW,), 0.0)], False)
    with logs_in_a_folder_of_their_own() as folder:
        bus = act(playing(short_recording(4)), with_log=True, set_up=real_cable, kind=kind, ctrl_c_at=(30, 30.3))
        header, rows = only_log_in(folder)
    assert "elbow_flex has let go" in bus.output, bus.output
    held = [reading for reading in rows_of(header, rows, "reading") if 6 < reading["seconds"] < 29]
    assert 20 <= len(held) <= 24, f"{len(held)} readings in 23 s of holding"
    assert all(reading["temperature"] == [30 + number for number in range(6)] and any(reading["load"]) for reading in held)
    alone = [truth for _, truth in bus.truth if len(truth) == 1]
    logged_alone = [{one["joint"]: {name: one[name] for name in header["registers"]}} for one in rows_of(header, rows, "reading_of_one")]
    assert alone and logged_alone == alone, (logged_alone[:2], alone[:2])
    assert [row[3] for row in rows if row[0] == "torque_off"] == list(JOINTS), "the end is missing"

    def grows_slow(bus):
        real_cable(bus)
        bus.clock.events.append((BEGINS_AT + 6, lambda: setattr(bus, "extra_seconds_for_long_answers", 0.012)))

    with logs_in_a_folder_of_their_own():
        bus = act(playing(short_recording(4)), with_log=True, set_up=grows_slow, kind=kind, ctrl_c_at=(30, 30.3))
    slow = [at for at in bus.long_questions if at > BEGINS_AT + 6]
    assert "elbow_flex has let go" in bus.output and len(slow) <= 5, f"{len(slow)} long questions while the arm is held, though they had become slow"
    print("E. While the others hold the arm after one motor let go, the load and temperature of all are logged once a second.")


def log_an_arm_that_is_moved_by_hand():
    def live(with_log):
        clock = Clock()
        bus = reporting()(clock, REST)
        real_cable(bus)
        motor_log.time = clock
        used = watch_from_now_on(bus) if with_log else bus
        clock.sleep(BEGINS_AT - clock.t)
        seen = []
        for k in range(120 * 20):
            clock.t = BEGINS_AT + k / 120
            bus.position[0] = REST[0] + (max(k / 120 - 10, 0) * 300)
            seen.append(used.sync_read("Present_Position", num_retry=1))
        if with_log:
            used.disconnect(disable_torque=False)
        return seen

    with logs_in_a_folder_of_their_own() as folder:
        assert live(True) == live(False), "the recording gets other angles than without the log"
        header, rows = only_log_in(folder)
    readings = rows_of(header, rows, "reading")
    times = [reading["seconds"] for reading in readings]
    still, moving = sum(BEGINS_AT < time < 9.5 for time in times), sum(11.5 <= time < 16.5 for time in times)
    assert 7 <= still <= 10 and 298 <= moving <= 302, (still, moving)
    first_fault = next(reading["seconds"] for reading in readings if any(reading["faults"]))
    assert 0 <= first_fault - FAULTY_FROM <= 0.05, f"a fault of an arm that stands still is logged only after {first_fault - FAULTY_FROM:.2f} s"

    def grows_too_slow(bus):
        real_cable(bus)
        bus.seconds_a_motor = 0.00015

    cases = [(cable, *case) for cable in CABLES.items() for case in itertools.product((60, 120, 180), (0, 0.001, 0.0028))]
    for (cable, set_up), rate, seconds_slower in cases:
        counts = [samples_recorded(with_log, set_up, rate, seconds_slower) for with_log in (False, True)]
        assert counts[0] == counts[1] > 100, f"{cable}, {seconds_slower * 1000} ms slower: of {rate} samples a second {counts[0]} were recorded in 2 s, {counts[1]} with the log"
    counts = [samples_recorded(with_log, grows_too_slow, 180, 0.00295) for with_log in (False, True)]
    assert counts[1] >= counts[0] - 1, f"a cable that becomes too slow: {counts[0]} samples recorded in 2 s, {counts[1]} with the log"
    print(f"F. Moved by hand, the arm is logged {moving / 5:.0f} times a second, and about once a second while it stands still.")


def samples_recorded(with_log, set_up, rate, seconds_slower):
    clock = Clock()
    clock.strftime = time.strftime
    motor_log.time = clock
    bus = reporting()(clock, REST)
    set_up(bus)
    wire = test_play_on_arm.FakeSocket()
    path = pathlib.Path(FOLDER.name) / f"by hand {with_log} {set_up.__name__} {rate} {seconds_slower}.txt"

    def open_bus(*_):
        used = watch_from_now_on(bus) if with_log else bus
        ends_at = clock.t + 2
        bus.seconds_a_question += seconds_slower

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
        time.sleep(1)
        child.kill()
        child.wait()
        header, rows = only_log_in(folder)
    readings = [row for row in rows if row[0] == "reading"][-ROWS_BEFORE_IT_IS_KILLED:]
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
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                start()
            header, rows = only_log_in(folder)
            copies = [path.read_bytes() for path in folder.glob("*/*") if path.suffix != ".jsonl"]
        assert any(row[0] == "reading" for row in rows), rows[:5]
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

    (pathlib.Path(FOLDER.name) / "recordings").mkdir()
    without_world = pathlib.Path(FOLDER.name) / "recordings" / "of no world.txt"
    without_world.write_bytes(recording.read_bytes())
    for path, copies_expected, complaints in ((recording, 1, 1), (without_world, 1, 0)):
        clock = play_on_arm.time = Clock()
        with unittest.mock.patch.object(motor_log.shutil, "copyfile", copy_or_refuse if complaints else the_real_copy):
            bus, said, copies = logs_after(started_with(play_on_arm, str(path)), clock)
        complained = sum("has no copy of scene.xml" in line for line in said)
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
            file.write('["reading",9')
        said = motor_log.summary(path)
    assert "usually 16.7 ms apart" in said and "0 reads or writes failed" in said, said
    elbow = next(line for line in said.splitlines() if line.startswith("elbow_flex"))
    assert elbow.endswith(f"[{FAULTY_ELBOW}]") and "none" not in elbow and ", 0 a whole step late" in said, said
    with logs_in_a_folder_of_their_own() as folder:
        act(playing(short_recording(5)), with_log=True, set_up=lambda bus: (real_cable(bus), bus.hold_ups.append((BEGINS_AT + 1, 0.021))))
        (path,) = folder.glob("*/*.jsonl")
        assert ", 1 a whole step late" in motor_log.summary(path), motor_log.summary(path)
    with logs_in_a_folder_of_their_own() as folder:
        act(playing(short_recording(5)), with_log=True, set_up=lambda bus: (real_cable(bus), setattr(bus, "loses", lambda is_long: is_long and bus.torque)))
        (path,) = folder.glob("*/*.jsonl")
        without_table = motor_log.summary(path)
    positions_only = int(re.search(r"Of the looks, (\d+) gave only the positions", without_table)[1])
    assert positions_only > 300 and "0 reads or writes failed" not in without_table, without_table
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
    assert seconds == sorted(seconds) and seconds[-1] > 17 and all(step["recording_seconds"] is None for step in steps if step["doing"] == "arrive")
    for step in steps:
        assert step["sent"][:5] == step["wanted"][:5] and step["sent"][5] >= step["wanted"][5], step
        assert step["jaw_held_gently"] or step["sent"] == step["wanted"] or step["doing"] == "playing", step
    gentler = [step for step in steps if step["sent"][5] - step["wanted"][5] > 20]
    held = sum(step["jaw_held_gently"] and step["jaw_shut_on_something"] for step in steps)
    assert len(gentler) > 200 and held > 200, (len(gentler), held)
    assert "Going back to rest..." in bus.said and "Back at rest." in bus.said, bus.said
    usual = sorted(step["late_ms"] for step in steps)[len(steps) // 2]
    assert 1 < usual < 4, f"a goal is out {usual} ms after its turn, and the cable alone takes 2 to 3 ms"
    for held_up in (0.009, 0.021):
        bus, steps = steps_of(playing(short_recording(1)), set_up=lambda bus: (real_cable(bus), bus.hold_ups.append((BEGINS_AT + 1, held_up))))
        late = [step["late_ms"] - usual for step in steps[2:]]
        worst = late.index(max(late))
        assert abs(late[worst] - held_up * 1000) < 1 and abs(late[worst + 1]) < 0.5, f"held up by {held_up * 1000} ms, the log says {late[worst - 1 : worst + 2]}"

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
        is_dead = False

        def _answer(self):
            if self.is_dead:
                raise ConnectionError("dead")
            super()._answer()

        def sync_write(self, *args, **more):
            self._answer()

    clock = Clock()
    motor_log.time = clock
    with logs_in_a_folder_of_their_own() as folder:
        bus = Dead(clock, REST)
        watched = watch_from_now_on(bus)
        watched.sync_read("Present_Position", normalize=False)
        seen = watched.sync_read("Present_Voltage", normalize=False)
        bus.volts_at = lambda moment: 30
        again = watched.sync_read("Present_Voltage", normalize=False)
        clock.sleep(0.02)
        watched.sync_read("Present_Position", normalize=False)
        clock.sleep(1)
        much_later = watched.sync_read("Present_Voltage", normalize=False)
        assert seen["gripper"] == 46 + 5 % 3 and again["gripper"] == much_later["gripper"] == 32, "an old voltage was taken for a new one"

        def look_that_takes_long():
            bus.volts_at, bus.hold_ups = lambda moment: 48, [(0, 0.014)]
            watched.sync_read("Present_Position", normalize=False)
            bus.volts_at = lambda moment: 30

        no_answer = lambda: setattr(bus, "loses", lambda is_long: is_long)
        between = {
            "2 ms": (lambda: clock.sleep(0.002), 50),
            "10 ms": (lambda: clock.sleep(0.01), 32),
            "another look": (lambda: (clock.sleep(0.005), watched.sync_read("Present_Position", normalize=False)), 32),
            "a look that took 14 ms": (lambda: (clock.sleep(0.011), look_that_takes_long()), 32),
            "a look that failed": (lambda: (clock.sleep(0.011), no_answer(), watched.sync_read("Present_Position", normalize=False, num_retry=1)), 32),
            "a goal": (lambda: watched.sync_write("Goal_Position", dict.fromkeys(JOINTS, 2000), normalize=False), 32),
            "the motors switched on": (lambda: (setattr(bus, "goal", list(map(round, bus.position))), watched.enable_torque()), 32),
            "one motor switched off": (lambda: watched.disable_torque("gripper"), 32),
        }
        watched.motors_are_on = True
        for what, (happens, expected) in between.items():
            clock.sleep(1)
            bus.loses, bus.volts_at = (lambda is_long: False), lambda moment: 48
            watched.sync_read("Present_Position", normalize=False)
            bus.volts_at = lambda moment: 30
            happens()
            volts = watched.sync_read("Present_Voltage", normalize=False)["gripper"]
            assert volts == expected, f"{what} after the last look, the voltage is {volts}"
        bus.is_dead = True
        calls = {
            f"goals {[2000] * 6}": lambda: watched.sync_write("Goal_Position", dict.fromkeys(JOINTS, 2000)),
            "write Goal_Position elbow_flex 2000": lambda: watched.write("Goal_Position", "elbow_flex", 2000),
            "torque_on": watched.enable_torque,
            "torque_off gripper": lambda: watched.disable_torque("gripper"),
            "read Torque_Enable": lambda: watched.sync_read("Torque_Enable"),
            "read Present_Position": lambda: watched.sync_read("Present_Position"),
        }
        for what, call in calls.items():
            try:
                call()
            except ConnectionError:
                continue
            raise AssertionError(f"{what} failed, and the program was not told")
        watched.disconnect(disable_torque=False)
        header, rows = only_log_in(folder)
    failed = [row[3] for row in rows if row[0] == "failed" and row[3] != "reading"]
    assert failed == list(calls), failed
    print("H. What fails on the cable still reaches the program, each is in the log, and no voltage is used twice.")


def main():
    never_hold_up_a_move()
    log_what_the_motors_said()
    play_on_when_reports_fail()
    play_on_when_the_disk_fails()
    log_while_the_arm_is_held()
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
