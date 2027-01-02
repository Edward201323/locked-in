#!/usr/bin/env python3
import argparse
import contextlib
import datetime
import json
import math
import os
import pathlib
import queue
import shutil
import subprocess
import sys
import threading
import time
from collections.abc import Iterator

from joint_zeros import zeros_now

VERSION = 1
LOGS = pathlib.Path.home() / "Library/Application Support/SO101/motors"
# address, bytes and the bit for the direction in a Feetech STS3215
REPORTED = {
    "position": (56, 2, 15),
    "speed": (58, 2, 15),
    "load": (60, 2, 10),
    "volts": (62, 1, None),
    "temperature": (63, 1, None),
    "register_64": (64, 1, None),
    "faults": (65, 1, None),
    "moving": (66, 1, None),
    "goal_in_motor": (67, 2, 15),
    "current": (69, 2, 15),
}
FIRST_ADDRESS = min(address for address, _, _ in REPORTED.values())
BYTES_REPORTED = max(address + size for address, size, _ in REPORTED.values()) - FIRST_ADDRESS
POSITION, VOLTS, FAULTS = (list(REPORTED).index(name) for name in ("position", "volts", "faults"))
SETTINGS_BLOCKS = ((0, 56), (80, 7))
TORQUE_ADDRESS = 40
TRIES_FOR_SETTINGS = 3
MOST_LOST_BEFORE_THE_MOTORS_GO_ON = 3
SECONDS_FOR_A_LATE_ANSWER = 0.1
MODEL_ADDRESS = 3
MEANINGS = {
    "position": "ticks, 4096 a turn",
    "speed": "ticks a second if bit 2 of the setting Phase is 1, else 50 ticks a second",
    "load": "0.1 % of the supply's voltage that the motor is given, not a measured torque",
    "volts": "0.1 V",
    "temperature": "degrees Celsius",
    "register_64": "not described by the maker",
    "faults": "bits: 1 voltage, 2 encoder, 4 temperature, 8 current, 32 overload",
    "moving": "1 while the motor is on its way to its goal",
    "goal_in_motor": "ticks, the goal that the motor itself has, by the table of Waveshare",
    "current": "6.5 mA",
}
ROWS = {
    "reading": ["seconds", "took_ms", *REPORTED],
    "reading_of_one": ["seconds", "took_ms", "joint", *REPORTED],
    "goals": ["seconds", "took_ms", "ticks"],
    "step": [
        "seconds", "took_ms", "doing", "waits_for", "wanted", "recording_seconds", "late_ms", "jaw_shut_on_something", "jaw_held_gently", "stop_presses",
    ],
    "write": ["seconds", "took_ms", "register", "joint", "value"],
    "read": ["seconds", "took_ms", "register", "values"],
    "torque_on": ["seconds", "took_ms"],
    "torque_off": ["seconds", "took_ms", "joint"],
    "failed": ["seconds", "took_ms", "what", "error", "not_heard"],
    "said": ["seconds", "took_ms", "text"],
    "copy": ["seconds", "took_ms", "file", "copy_of"],
    "code": ["seconds", "took_ms", "commit", "changed_files"],
}
ABOUT_ROWS = {
    "every row": "begins with its kind; seconds is when it began, counted from began, and seconds + took_ms / 1000 is when the answer was in or the goals were out",
    "every list of six": "one value for each of joints, in that order",
    "reading": "the registers as read, with the bit for the direction still in them",
    "reading_of_one": "the same of one motor",
    "goals": "what was sent to the motors, in ticks",
    "step": "one for each goals row, just after it: wanted is the goal before the jaw was made gentle, in ticks; late_ms is how long after its turn it was out, which has the time to read the motors in it, and the pause before it in the first step; above 16.7 it was a whole step late",
    "read": "a register that was read on its own; positions in ticks unless it says degrees",
    "failed": "not_heard are the motors without a whole answer: the first one that was silent and those behind it, which were not waited for",
    "said": "what the program printed until it let go of the motors: why it waited, stopped or started again, and what it noticed",
    "settings": "registers as numbers, with the bit for the direction still in them, such as bit 11 of Homing_Offset",
    "copy": "a file beside this one, as it was when the run began; scene.xml is the world of the recording, with the sizes in metres and densities in kg/m3 that were drawn there, which may be guesses",
    "code": "the version of this project, and its files that differ from it",
}
TRIES_BEFORE_THE_MOTORS_GO_ON = 5
MOST_SECONDS_SLOWER = 0.0005
MOST_OF_THE_TIME_BY_HAND = 0.5
SLOW_SECONDS = 0.003
MOST_SLOW_IN_A_ROW = 5
MOST_FAILS_IN_A_ROW = 3
VOLTS_STAY_FRESH_SECONDS = 0.005
LEAST_SECONDS_BETWEEN_LOOKS = 0.01
STILL_SECONDS = 1
STILL_TICKS = 1
CLOSING_SECONDS = 0.5
MOST_ROWS_WAITING = 20_000
MILLISECONDS_OF_A_STEP = 1000 / 60
MOST_CHANGED_FILES = 50
LEAST_FREE_BYTES = 10**9
MOST_BYTES = 500 * 10**6
SECONDS_FOR_GIT = 1
PROGRESS = ("SUPPLY ", "AT ")
ONE_RUN_FOR_TESTING_IN = 4


class MotorLog:
    def __init__(self, path: pathlib.Path, header: dict, started: float) -> None:
        self.path, self.started, self.error = path, started, None
        self.rows = queue.SimpleQueue()
        self.file = path.open("x", encoding="utf8")
        self.file.write(json.dumps(header) + "\n")
        self.file.flush()
        self.writer = threading.Thread(target=self.write_rows, daemon=True)
        self.writer.start()
        self.asking_git = threading.Thread(target=self.note_version_of_this_project, daemon=True)
        self.asking_git.start()

    def note(self, kind: str, begun: float, *values) -> None:
        self.put(kind, begun, time.perf_counter() - begun, *values)

    def put(self, kind: str, begun: float, took: float, *values) -> None:
        if self.error is not None:
            return
        try:
            if self.rows.qsize() >= MOST_ROWS_WAITING:
                raise TimeoutError("the disk is too slow")
            self.rows.put((kind, round(begun - self.started, 6), round(took * 1000, 3), *values))
        except Exception as error:
            self.error = error

    def note_version_of_this_project(self) -> None:
        begun = time.perf_counter()
        self.note("code", begun, *version_of_this_project())

    def write_rows(self) -> None:
        try:
            with self.file:
                written = 0
                for row in iter(self.rows.get, None):
                    line = json.dumps(row, separators=(",", ":")) + "\n"
                    written += len(line)
                    if written > MOST_BYTES:
                        raise OSError(f"it has reached {MOST_BYTES // 10**6} MB")
                    self.file.write(line)
                    if self.rows.empty():
                        self.file.flush()
        except Exception as error:
            self.error = error

    def close(self) -> None:
        self.asking_git.join(CLOSING_SECONDS)
        try:
            self.rows.put(None)
            self.writer.join(CLOSING_SECONDS)
        except Exception as error:
            self.error = self.error or error
        if self.writer.is_alive():
            self.error = self.error or TimeoutError("the disk is too slow")
        if self.error:
            with contextlib.suppress(OSError):
                print(f"The log of the motors ended early: {self.error}.", flush=True)


def version_of_this_project() -> tuple[str | None, list[str] | None]:
    project = pathlib.Path(__file__).resolve().parent.parent
    # Without --no-optional-locks, this could get in the way of a git command that runs at the same time.
    question = ["git", "--no-optional-locks", "-C", str(project), "status", "--porcelain=v2", "--branch", "--untracked-files=no"]
    try:
        lines = subprocess.run(question, capture_output=True, text=True, timeout=SECONDS_FOR_GIT, check=True).stdout.splitlines()
    except (OSError, subprocess.SubprocessError):
        return None, None
    commit = next((line.split()[-1] for line in lines if line.startswith("# branch.oid ")), None)
    return commit, [line for line in lines if not line.startswith("#")][:MOST_CHANGED_FILES]


def with_direction(value: int, direction_bit: int | None) -> int:
    if direction_bit is None or not value >> direction_bit & 1:
        return value
    return -(value & (1 << direction_bit) - 1)


def number_in(data: bytes, address: int, size: int) -> int:
    return int.from_bytes(data[address : address + size], "little")


def not_heard(bus, joints: list[str], size: int) -> list[str] | None:
    answers = getattr(getattr(bus, "sync_reader", None), "data_dict", None)
    if answers is None:
        return None
    return [joint for joint in joints if len(answers.get(bus.motors[joint].id, ())) != size]


def ask_once(bus, joints: list[str], first: int, size: int) -> dict[str, bytes] | None:
    numbers = {joint: bus.motors[joint].id for joint in joints}
    _, outcome = bus._sync_read(first, size, list(numbers.values()), num_retry=0, raise_on_error=False)
    if not bus._is_comm_success(outcome) or not_heard(bus, joints, size):
        return None
    return {joint: bytes(bus.sync_reader.data_dict[number]) for joint, number in numbers.items()}


def reports_in(answers: dict[str, bytes], first: int) -> dict[str, list[int]]:
    return {joint: [number_in(data, address - first, size) for address, size, _ in REPORTED.values()] for joint, data in answers.items()}


def named(blocks: dict[int, dict[str, bytes]], bus, joint: str) -> dict[str, int]:
    return {
        name.strip(): number_in(answers[joint], address - first, size)
        for name, (address, size) in bus.model_ctrl_table[bus.motors[joint].model].items()
        for first, answers in blocks.items()
        if first <= address and address + size <= first + len(answers[joint])
    }


class OutOfStep(ConnectionError):
    pass


def let_others_ask(bus) -> None:
    with contextlib.suppress(Exception):
        bus.port_handler.is_using = False
        bus.port_handler.ser.reset_input_buffer()


class Opening:
    def __init__(self, bus, joints: list[str]) -> None:
        self.bus, self.joints = bus, joints
        self.took = {"all_at_once": [], "position": [], "volts": []}
        self.readings, self.blocks = [], {}
        self.lost = 0
        self.time_the_reads()
        if self.took["all_at_once"]:
            self.read_settings()
        # Without this, a late answer could be taken for the next one, such as whether the motors may go on.
        if self.lost and not any(self.ask(question) for question in (self.hears_their_numbers, self.hears_their_models, self.hears_both)):
            raise OutOfStep("the answers of the motors come late or not at all")

    def ask(self, question):
        answer = None
        with contextlib.suppress(Exception):
            answer = question()
        if answer is None:
            self.lost += 1
            time.sleep(SECONDS_FOR_A_LATE_ANSWER)
            let_others_ask(self.bus)
        return answer

    def hears_their_numbers(self) -> bool | None:
        return self.bus.sync_read("ID", normalize=False) == {joint: self.bus.motors[joint].id for joint in self.joints} or None

    def hears_their_models(self) -> bool | None:
        models = {joint: self.bus.model_number_table[self.bus.motors[joint].model] for joint in self.joints}
        return self.bus.sync_read("Model_Number", normalize=False) == models or None

    def hears_both(self) -> bool | None:
        answers = ask_once(self.bus, self.joints, MODEL_ADDRESS + 1, 2)
        both = {
            joint: bytes([self.bus.model_number_table[motor.model] >> 8, motor.id]) for joint, motor in self.bus.motors.items()
        }
        return answers == both or None

    def time_the_reads(self) -> None:
        ways = {
            "all_at_once": lambda: ask_once(self.bus, self.joints, FIRST_ADDRESS, BYTES_REPORTED),
            "position": lambda: self.bus.sync_read("Present_Position", normalize=False),
            "volts": lambda: self.bus.sync_read("Present_Voltage", normalize=False),
        }
        for _ in range(TRIES_BEFORE_THE_MOTORS_GO_ON):
            for way, question in ways.items():
                begun = time.perf_counter()
                answer = self.ask(question)
                if answer is not None:
                    self.took[way].append(time.perf_counter() - begun)
                    if way == "all_at_once":
                        self.readings.append((begun, self.took[way][-1], reports_in(answer, FIRST_ADDRESS)))
            if self.lost >= MOST_LOST_BEFORE_THE_MOTORS_GO_ON or not self.took["position"]:
                return

    def read_settings(self) -> None:
        for first, size in SETTINGS_BLOCKS:
            for _ in range(TRIES_FOR_SETTINGS):
                answers = self.ask(lambda: ask_once(self.bus, self.joints, first, size))
                if answers is not None:
                    self.blocks[first] = answers
                    break

    def can_read_all_at_once(self) -> bool:
        at_once, position, volts = self.took.values()
        if len(at_once) <= TRIES_BEFORE_THE_MOTORS_GO_ON // 2 or not position or not volts:
            return False
        return median(at_once) <= median(position) + median(volts) + MOST_SECONDS_SLOWER


def in_columns(reports: dict[str, list[int]]) -> list[list[int]]:
    return [list(column) for column in zip(*reports.values())]


def median(values: list[float]) -> float:
    return sorted(values)[len(values) // 2]


class WatchedBus:
    def __init__(self, bus, log: MotorLog, reads_all_at_once: bool, usual_seconds: float = 0.0) -> None:
        self.bus, self.log = bus, log
        self.joints = list(bus.motors)
        self.reads_all_at_once = reads_all_at_once
        self.usual_seconds = self.last_seconds = usual_seconds
        self.fails_in_a_row = self.slow_in_a_row = 0
        self.motors_are_on = False
        self.volts, self.volts_read_at = None, 0.0
        self.looked_at = self.row_at = self.asked_at = -math.inf
        self.seconds_between = math.inf
        self.last_row = None

    def __getattr__(self, name: str):
        return getattr(self.bus, name)

    @contextlib.contextmanager
    def noting(self, kind: str, *values) -> Iterator[None]:
        self.volts = None
        begun = time.perf_counter()
        try:
            yield
        except Exception as error:
            self.note_failed(begun, " ".join([kind, *map(str, values)]), error)
            raise
        self.log.note(kind, begun, *values)

    def note_failed(self, begun: float, what: str, error: Exception, silent: list[str] | None = None) -> None:
        self.log.note("failed", begun, what, f"{type(error).__name__}: {error}", silent)

    def sync_read(self, register: str, motors: str | None = None, *, normalize: bool = True, num_retry: int = 0) -> dict:
        volts, self.volts = self.volts, None
        if register == "Present_Voltage" and not motors and volts and time.perf_counter() - self.volts_read_at < self.usual_seconds + VOLTS_STAY_FRESH_SECONDS:
            return volts
        how = {"normalize": normalize, "num_retry": num_retry} | ({"motors": motors} if motors else {})
        if register == "Present_Position" and not motors:
            now = time.perf_counter()
            self.seconds_between, self.asked_at = now - self.asked_at, now
        first = self.start_of_a_longer_question(register, motors)
        if first is not None:
            values = self.ask_for_more(first, [motors] if motors else self.joints, normalize)
            if values is not None:
                return values
            if num_retry == 0:
                raise ConnectionError(f"Failed to read {register}: no whole answer.")
            how["num_retry"] = num_retry - 1
        if register == "Present_Position" and not self.motors_are_on:
            if time.perf_counter() - self.row_at < STILL_SECONDS:
                return self.bus.sync_read(register, **how)
            self.row_at = time.perf_counter()
        return self.read_as_before(register, how)

    def start_of_a_longer_question(self, register: str, motors: str | None) -> int | None:
        has_time = self.last_seconds / MOST_OF_THE_TIME_BY_HAND <= self.seconds_between < STILL_SECONDS
        if not self.reads_all_at_once or not (self.motors_are_on or has_time):
            return None
        seconds_since = time.perf_counter() - self.looked_at
        if register == "Present_Position" and (motors or seconds_since >= LEAST_SECONDS_BETWEEN_LOOKS):
            return FIRST_ADDRESS
        if register == "Torque_Enable" and not motors and self.motors_are_on and seconds_since >= STILL_SECONDS:
            return TORQUE_ADDRESS
        return None

    def read_as_before(self, register: str, how: dict) -> dict:
        begun = time.perf_counter()
        try:
            values = self.bus.sync_read(register, **how)
        except Exception as error:
            self.note_failed(begun, f"read {register}", error)
            raise
        unit = " in degrees, gripper in percent" if register == "Present_Position" and how["normalize"] else ""
        self.log.note("read", begun, register + unit, dict(values))
        return values

    def ask_for_more(self, first: int, joints: list[str], normalize: bool) -> dict | None:
        begun, size = time.perf_counter(), FIRST_ADDRESS + BYTES_REPORTED - first
        if joints is self.joints:
            self.looked_at = begun
        try:
            answers = ask_once(self.bus, joints, first, size)
        except Exception as error:
            let_others_ask(self.bus)
            self.note_failed(begun, "reading", error)
            raise
        if answers is None:
            self.fails_in_a_row += 1
            if self.fails_in_a_row >= MOST_FAILS_IN_A_ROW:
                self.reads_all_at_once = False
            self.note_failed(begun, "reading", ConnectionError("no whole answer"), not_heard(self.bus, joints, size))
            return None
        self.fails_in_a_row = 0
        self.note_how_long_it_took(time.perf_counter() - begun, joints)
        reports = reports_in(answers, first)
        if joints is not self.joints:
            self.log.note("reading_of_one", begun, *joints, *reports[joints[0]])
        else:
            self.note_reading(begun, in_columns(reports))
        if first == TORQUE_ADDRESS:
            torque = {joint: data[0] for joint, data in answers.items()}
            self.log.note("read", begun, "Torque_Enable", torque)
            return torque
        positions = {joint: with_direction(report[POSITION], REPORTED["position"][2]) for joint, report in reports.items()}
        if not normalize:
            return positions
        numbers = {self.bus.motors[joint].id: ticks for joint, ticks in positions.items()}
        return dict(zip(joints, self.bus._normalize(numbers).values()))

    def note_reading(self, begun: float, columns: list[list[int]]) -> None:
        self.volts, self.volts_read_at = dict(zip(self.joints, columns[VOLTS])), begun
        if self.motors_are_on or self.tells_something_new(columns):
            self.row_at, self.last_row = begun, columns
            self.log.note("reading", begun, *columns)

    def note_how_long_it_took(self, seconds: float, joints: list[str]) -> None:
        if joints is self.joints:
            self.last_seconds = seconds
        self.slow_in_a_row = self.slow_in_a_row + 1 if seconds > self.usual_seconds + SLOW_SECONDS else 0
        if self.slow_in_a_row >= MOST_SLOW_IN_A_ROW:
            self.reads_all_at_once = False

    def tells_something_new(self, columns: list[list[int]]) -> bool:
        if self.last_row is None or time.perf_counter() - self.row_at >= STILL_SECONDS:
            return True
        has_moved = any(abs(now - before) > STILL_TICKS for now, before in zip(columns[POSITION], self.last_row[POSITION]))
        return has_moved or columns[FAULTS] != self.last_row[FAULTS]

    def sync_write(self, register: str, values: dict, *, normalize: bool = True, num_retry: int = 0) -> None:
        with self.noting("goals" if register == "Goal_Position" else f"write {register}", [values.get(joint) for joint in self.joints]):
            self.bus.sync_write(register, values, normalize=normalize, num_retry=num_retry)

    def write(self, register: str, joint: str, value, *, normalize: bool = True, num_retry: int = 0) -> None:
        with self.noting("write", register, joint, value):
            self.bus.write(register, joint, value, normalize=normalize, num_retry=num_retry)

    def enable_torque(self, *args, **more) -> None:
        self.motors_are_on = True
        with self.noting("torque_on"):
            self.bus.enable_torque(*args, **more)

    def disable_torque(self, motors: str | None = None, **more) -> None:
        with self.noting("torque_off", motors):
            self.bus.disable_torque(motors, **more)

    def disconnect(self, *args, **more) -> None:
        try:
            self.bus.disconnect(*args, **more)
        finally:
            self.log.close()


def version_of(package: str) -> str | None:
    import importlib.metadata

    try:
        return importlib.metadata.version(package)
    except importlib.metadata.PackageNotFoundError:
        return None


def start_log(bus, calibration: dict) -> WatchedBus:
    now, monotonic_ns, started = datetime.datetime.now().astimezone(), time.monotonic_ns(), time.perf_counter()
    port = str(getattr(bus, "port", "unknown"))
    logs = pathlib.Path(os.environ.get("SO101_MOTOR_LOGS") or LOGS)
    folder = logs / pathlib.Path(port).name
    folder.mkdir(parents=True, exist_ok=True)
    with contextlib.suppress(FileExistsError), (logs / ".gitignore").open("x") as ignored:
        ignored.write("*\n")
    if shutil.disk_usage(folder).free < LEAST_FREE_BYTES:
        raise OSError("less than 1 GB is free")
    joints = list(bus.motors)
    opening = Opening(bus, joints)
    reads_all_at_once = opening.can_read_all_at_once()
    program, millisecond = pathlib.Path(sys.argv[0]).stem, now.microsecond // 1000
    header = {
        "so101_motor_log": VERSION,
        "source": "real arm",
        "began": now.isoformat(),
        "began_unix_s": now.timestamp(),
        "began_monotonic_ns": monotonic_ns,
        "program": program,
        "arguments": sys.argv[1:],
        "port": port,
        "meant_for": "testing" if millisecond % ONE_RUN_FOR_TESTING_IN == 0 else "fitting",
        "lerobot": version_of("lerobot"),
        "joints": joints,
        "rows": ROWS,
        "about_rows": ABOUT_ROWS,
        "registers": {
            name: {"address": address, "bytes": size, "direction_bit": bit, "meaning": MEANINGS[name]} for name, (address, size, bit) in REPORTED.items()
        },
        "calibration": calibration,
        "joint_zeros_degrees": zeros_now(),
        "settings": {joint: named(opening.blocks, bus, joint) for joint in joints},
        "settings_as_read": {first: {joint: data.hex() for joint, data in answers.items()} for first, answers in opening.blocks.items()},
        "reads_all_at_once": reads_all_at_once,
        "answers_lost_at_the_start": opening.lost,
        "trial_reads_ms": {way: [round(seconds * 1000, 3) for seconds in tries] for way, tries in opening.took.items()},
    }
    log = MotorLog(folder / f"{now:%Y%m%d-%H%M%S}-{millisecond:03d}-{program}.jsonl", header, started)
    for begun, seconds, reports in opening.readings:
        log.put("reading", begun, seconds, *in_columns(reports))
    if not reads_all_at_once:
        print("The log of the motors gets only positions and volts: the other values can't be read fast enough here.", flush=True)
    return WatchedBus(bus, log, reads_all_at_once, median(opening.took["all_at_once"]) if reads_all_at_once else 0.0)


def watched(bus, calibration: dict):
    try:
        return start_log(bus, calibration)
    except OutOfStep:
        with contextlib.suppress(Exception):
            bus.disconnect(disable_torque=False)
        raise
    except Exception as error:
        print(f"The log of the motors can't be written: {error}.", flush=True)
        return bus


def tell_the_log(bus, kind: str, *values) -> None:
    if isinstance(bus, WatchedBus):
        bus.log.note(kind, time.perf_counter(), *values)


def keep_a_copy(bus, path: pathlib.Path, may_be_missing: bool = False) -> None:
    if not isinstance(bus, WatchedBus):
        return
    begun, copy = time.perf_counter(), bus.log.path.with_name(f"{bus.log.path.stem}-{path.name}")
    try:
        shutil.copyfile(path, copy)
    except OSError as error:
        if may_be_missing and isinstance(error, FileNotFoundError):
            return
        bus.note_failed(begun, f"copy of {path}", error)
        print(f"The log of the motors has no copy of {path.name}: {error}.", flush=True)
    else:
        bus.log.note("copy", begun, copy.name, str(path))


class LoggedStream:
    def __init__(self, stream, log: MotorLog) -> None:
        self.stream, self.log = stream, log

    def __getattr__(self, name: str):
        return getattr(self.stream, name)

    def write(self, text: str) -> int:
        written = self.stream.write(text)
        for line in text.splitlines():
            if line.strip() and not line.startswith(PROGRESS):
                self.log.note("said", time.perf_counter(), line)
        return written


def log_what_is_said(bus) -> None:
    if isinstance(bus, WatchedBus):
        sys.stdout, sys.stderr = LoggedStream(sys.stdout, bus.log), LoggedStream(sys.stderr, bus.log)


def read_log(path: pathlib.Path) -> tuple[dict, list[list]]:
    with path.open(encoding="utf8") as file:
        lines = [line for line in file if line.endswith("\n")]
    header, *rows = map(json.loads, lines)
    return header, rows


def columns_of(header: dict, rows: list[list], kind: str) -> dict[str, list]:
    columns = dict(zip(header["rows"][kind], map(list, zip(*(row[1:] for row in rows if row[0] == kind)))))
    for name in columns.keys() & header["registers"].keys():
        bit = header["registers"][name]["direction_bit"]
        columns[name] = [[with_direction(each, bit) for each in value] if isinstance(value, list) else with_direction(value, bit) for value in columns[name]]
    return columns


def summary(path: pathlib.Path) -> str:
    header, rows = read_log(path)
    lines = [in_one_line(path, header, rows)]
    readings = columns_of(header, rows, "reading")
    if readings:
        times = readings["seconds"]
        gaps = [later - earlier for earlier, later in zip(times, times[1:])] or [0]
        lines += [
            f"{len(times)} readings, usually {median(gaps) * 1000:.1f} ms apart, at most {max(gaps) * 1000:.1f} ms",
            f"One took {median(readings['took_ms']):.2f} ms, at most {max(readings['took_ms']):.2f} ms",
        ]
    steps = columns_of(header, rows, "step")
    if steps:
        late = [late_ms for late_ms in steps["late_ms"][1:] if late_ms > MILLISECONDS_OF_A_STEP]
        waited = sum(reason is not None for reason in steps["waits_for"])
        lines.append(f"{len(steps['doing'])} steps, {len(late)} a whole step late, at most {max(late, default=0):.1f} ms; {waited} waited for a joint or the supply")
    plain = sum(row[0] == "read" and row[3].startswith("Present_Position") for row in rows)
    lines.append(f"{header['answers_lost_at_the_start']} answers were lost at the start. Of the looks, {plain} gave only the positions, which are not in this table:")
    if readings:
        lines.append(f"{'':15}{'ticks':>12}{'volts':>7}{'degrees C':>11}{'most load':>11}{'most current':>14}  faults")
        for number, joint in enumerate(header["joints"]):
            of = {name: [row[number] for row in readings[name]] for name in ("position", "volts", "temperature", "load", "current", "faults")}
            faults = sorted({fault for fault in of["faults"] if fault})
            lines.append(
                f"{joint:15}{min(of['position']):>7}-{max(of['position']):<4}{min(of['volts']) / 10:>7.1f}{max(of['temperature']):>11}"
                f"{max(map(abs, of['load'])) / 10:>10.1f}%{max(map(abs, of['current'])) * 6.5:>11.0f} mA  {faults or 'none'}"
            )
    fails = [row for row in rows if row[0] == "failed"]
    lines.append(f"{len(fails)} reads or writes failed" + (f", the first after {fails[0][1]:.1f} s: {fails[0][3]}: {fails[0][4]}" if fails else ""))
    return "\n".join(lines)


def in_one_line(path: pathlib.Path, header: dict, rows: list[list]) -> str:
    seconds = rows[-1][1] if rows else 0
    said = [row[3] for row in rows if row[0] == "said"]
    return f"{path.name}: {seconds:.1f} s of {header['program']}.py, begun {header['began'][:19]}" + (f". Said last: {said[-1]}" if said else "")


def main() -> None:
    parser = argparse.ArgumentParser(description="Say in short what a log of the real arm's motors has in it.")
    parser.add_argument("log", nargs="?", type=pathlib.Path, help="default: the newest one")
    parser.add_argument("--all", action="store_true", help="one line for each log")
    args = parser.parse_args()
    folder = pathlib.Path(os.environ.get("SO101_MOTOR_LOGS") or LOGS)
    logs = [args.log] if args.log else sorted(folder.glob("*/*.jsonl"), key=lambda path: path.name)
    if not logs:
        print(f"There are no logs in {folder}.")
    elif args.all:
        print("\n".join(in_one_line(path, *read_log(path)) for path in logs))
    else:
        print(summary(logs[-1]))


if __name__ == "__main__":
    main()
