#!/usr/bin/env python3
import argparse
import contextlib
import datetime
import itertools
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
TRIES_FOR_SETTINGS = 3
MEANINGS = {
    "position": "ticks, 4096 a turn",
    "speed": "ticks a second if bit 2 of the setting Phase is 1, else 50 ticks a second",
    "load": "0.1 % of the supply's voltage that the motor is given, not a measured torque",
    "volts": "0.1 V",
    "temperature": "degrees Celsius",
    "register_64": "not described by the maker",
    "faults": "bits: 1 voltage, 2 encoder, 4 temperature, 8 current, 32 overload",
    "moving": "1 while the motor is on its way to its goal",
    "goal_in_motor": "ticks, the goal that the motor itself has",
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
    "every row": "begins with its kind; seconds is when it began, counted from began, and seconds + took_ms is when the answer was in or the goals were out",
    "every list of six": "one value for each of joints, in that order",
    "reading": "the registers as read, with the bit for the direction still in them",
    "reading_of_one": "the same of one motor",
    "goals": "what was sent to the motors, in ticks",
    "step": "one for each goals row, just after it: wanted is the goal before the jaw was made gentle, in ticks; late_ms is how long after its turn it went out",
    "read": "a register that was read on its own; positions in ticks unless it says degrees",
    "failed": "not_heard are the motors without a whole answer: the first one that was silent and those behind it, which were not waited for",
    "said": "what the program printed: why it waited, stopped or started again, and what it noticed",
    "copy": "a file beside this one, as it was when the run began",
    "code": "the version of this project, and its files that differ from it",
}
TRIES_BEFORE_THE_MOTORS_GO_ON = 5
MOST_SECONDS_SLOWER = 0.001
MOST_FAILS_IN_A_ROW = 3
VOLTS_STAY_FRESH_SECONDS = 0.05
LEAST_SECONDS_BETWEEN_LOOKS = 0.01
STILL_SECONDS = 1
STILL_TICKS = 1
CLOSING_SECONDS = 2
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

    def note(self, kind: str, begun: float, *values) -> None:
        self.put(kind, begun, time.perf_counter() - begun, *values)

    def put(self, kind: str, begun: float, took: float, *values) -> None:
        if self.error is None:
            self.rows.put((kind, round(begun - self.started, 6), round(took * 1000, 3), *values))

    def write_rows(self) -> None:
        try:
            with self.file:
                written = 0
                for row in itertools.chain([("code", 0, 0, *version_of_this_project())], iter(self.rows.get, None)):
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
        self.rows.put(None)
        self.writer.join(CLOSING_SECONDS)
        if self.writer.is_alive():
            self.error = self.error or TimeoutError("the disk is too slow")
        if self.error:
            print(f"The log of the motors ended early: {self.error}.", flush=True)


def version_of_this_project() -> tuple[str | None, list[str] | None]:
    project = pathlib.Path(__file__).resolve().parent.parent
    # Without --no-optional-locks, this could get in the way of a git command that runs at the same time.
    question = ["git", "--no-optional-locks", "-C", str(project), "status", "--porcelain=v2", "--branch"]
    try:
        lines = subprocess.run(question, capture_output=True, text=True, timeout=SECONDS_FOR_GIT, check=True).stdout.splitlines()
    except (OSError, subprocess.SubprocessError):
        return None, None
    commit = next((line.split()[-1] for line in lines if line.startswith("# branch.oid ")), None)
    return commit, [line for line in lines if not line.startswith("#")]


def with_direction(value: int, direction_bit: int | None) -> int:
    if direction_bit is None or not value >> direction_bit & 1:
        return value
    return -(value & (1 << direction_bit) - 1)


def number_in(data: bytes, address: int, size: int) -> int:
    return int.from_bytes(data[address : address + size], "little")


def not_heard(bus, joints: list[str]) -> list[str] | None:
    answers = getattr(getattr(bus, "sync_reader", None), "data_dict", None)
    if answers is None:
        return None
    return [joint for joint in joints if len(answers.get(bus.motors[joint].id, ())) != BYTES_REPORTED]


def read_bytes(bus, joints: list[str], first: int, size: int, num_retry: int = 0) -> dict[str, bytes]:
    numbers = {joint: bus.motors[joint].id for joint in joints}
    bus._sync_read(first, size, list(numbers.values()), num_retry=num_retry, raise_on_error=True, err_msg="The motors did not report.")
    answers = {joint: bytes(bus.sync_reader.data_dict[number]) for joint, number in numbers.items()}
    for joint, answer in answers.items():
        if len(answer) != size:
            raise ConnectionError(f"{joint} reported {len(answer)} bytes instead of {size}.")
    return answers


def read_reports(bus, joints: list[str]) -> dict[str, list[int]]:
    return {
        joint: [number_in(data, address - FIRST_ADDRESS, size) for address, size, _ in REPORTED.values()]
        for joint, data in read_bytes(bus, joints, FIRST_ADDRESS, BYTES_REPORTED).items()
    }


def read_settings(bus, joints: list[str]) -> dict[int, dict[str, bytes]]:
    return {first: read_bytes(bus, joints, first, size, TRIES_FOR_SETTINGS - 1) for first, size in SETTINGS_BLOCKS}


def named(blocks: dict[int, dict[str, bytes]], bus, joint: str) -> dict[str, int]:
    return {
        name.strip(): number_in(answers[joint], address - first, size)
        for name, (address, size) in bus.model_ctrl_table[bus.motors[joint].model].items()
        for first, answers in blocks.items()
        if first <= address and address + size <= first + len(answers[joint])
    }


def time_the_reads(bus, joints: list[str]) -> tuple[dict[str, list[float]], list[tuple[float, float, dict]]]:
    ways = {
        "all_at_once": lambda: read_reports(bus, joints),
        "position": lambda: bus.sync_read("Present_Position", normalize=False),
        "volts": lambda: bus.sync_read("Present_Voltage", normalize=False),
    }
    took, readings = {way: [] for way in ways}, []
    for _ in range(TRIES_BEFORE_THE_MOTORS_GO_ON):
        for way, read in ways.items():
            begun = time.perf_counter()
            with contextlib.suppress(Exception):
                answers = read()
                took[way].append(time.perf_counter() - begun)
                if way == "all_at_once":
                    readings.append((begun, took[way][-1], answers))
        if not took["position"]:
            break
    return took, readings


def in_columns(reports: dict[str, list[int]]) -> list[list[int]]:
    return [list(column) for column in zip(*reports.values())]


def median(values: list[float]) -> float:
    return sorted(values)[len(values) // 2]


def can_read_all_at_once(took: dict[str, list[float]]) -> bool:
    if not took["position"] or not took["volts"]:
        return True
    if len(took["all_at_once"]) <= TRIES_BEFORE_THE_MOTORS_GO_ON // 2:
        return False
    at_once, position, volts = (median(took[way]) for way in ("all_at_once", "position", "volts"))
    return at_once <= position + volts + MOST_SECONDS_SLOWER


class WatchedBus:
    def __init__(self, bus, log: MotorLog, reads_all_at_once: bool) -> None:
        self.bus, self.log = bus, log
        self.joints = list(bus.motors)
        self.reads_all_at_once = reads_all_at_once
        self.fails_in_a_row = 0
        self.motors_are_on = False
        self.volts, self.volts_read_at = None, 0.0
        self.looked_at = self.row_at = -math.inf
        self.last_row = None

    def __getattr__(self, name: str):
        return getattr(self.bus, name)

    @contextlib.contextmanager
    def noting(self, kind: str, *values) -> Iterator[None]:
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
        how = {"normalize": normalize, "num_retry": num_retry} | ({"motors": motors} if motors else {})
        if register == "Present_Voltage" and not motors and self.has_fresh_volts():
            volts, self.volts = self.volts, None
            return volts
        if register != "Present_Position":
            values = self.read_as_before(register, how)
            if register == "Torque_Enable" and not motors:
                self.look_at_an_arm_that_is_only_held()
            return values
        is_due = bool(motors) or time.perf_counter() - self.looked_at >= LEAST_SECONDS_BETWEEN_LOOKS
        if not is_due:
            return self.read_as_before(register, how) if self.motors_are_on else self.bus.sync_read(register, **how)
        if not motors:
            self.looked_at = time.perf_counter()
        if not self.reads_all_at_once:
            return self.read_as_before(register, how)
        positions = self.look([motors] if motors else self.joints, normalize)
        if positions is None:
            positions = self.read_as_before(register, how | {"num_retry": max(num_retry - 1, 0)})
            self.fails_in_a_row += 1
            self.reads_all_at_once = self.fails_in_a_row < MOST_FAILS_IN_A_ROW
        return positions

    def look_at_an_arm_that_is_only_held(self) -> None:
        if self.motors_are_on and self.reads_all_at_once and time.perf_counter() - self.looked_at >= STILL_SECONDS:
            self.looked_at = time.perf_counter()
            self.look(self.joints, normalize=False)

    def has_fresh_volts(self) -> bool:
        return self.volts is not None and time.perf_counter() - self.volts_read_at < VOLTS_STAY_FRESH_SECONDS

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

    def look(self, joints: list[str], normalize: bool) -> dict | None:
        begun = time.perf_counter()
        try:
            reports = read_reports(self.bus, joints)
            positions = {joint: with_direction(report[POSITION], REPORTED["position"][2]) for joint, report in reports.items()}
            if normalize:
                numbers = {self.bus.motors[joint].id: ticks for joint, ticks in positions.items()}
                positions = dict(zip(joints, self.bus._normalize(numbers).values()))
        except Exception as error:
            self.note_failed(begun, "reading", error, not_heard(self.bus, joints))
            return None
        self.fails_in_a_row = 0
        if joints is not self.joints:
            self.log.note("reading_of_one", begun, *joints, *reports[joints[0]])
            return positions
        columns = in_columns(reports)
        self.volts, self.volts_read_at = dict(zip(joints, columns[VOLTS])), time.perf_counter()
        if self.motors_are_on or self.tells_something_new(columns):
            self.row_at, self.last_row = begun, columns
            self.log.note("reading", begun, *columns)
        return positions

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
    folder = pathlib.Path(os.environ.get("SO101_MOTOR_LOGS") or LOGS) / pathlib.Path(port).name
    folder.mkdir(parents=True, exist_ok=True)
    if shutil.disk_usage(folder).free < LEAST_FREE_BYTES:
        raise OSError("less than 1 GB is free")
    joints = list(bus.motors)
    took, readings = time_the_reads(bus, joints)
    blocks = settings = None
    with contextlib.suppress(Exception):
        blocks = read_settings(bus, joints)
        settings = {joint: named(blocks, bus, joint) for joint in joints}
    reads_all_at_once = can_read_all_at_once(took)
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
        "settings": settings,
        "settings_as_read": blocks and {first: {joint: data.hex() for joint, data in answers.items()} for first, answers in blocks.items()},
        "reads_all_at_once": reads_all_at_once,
        "trial_reads_ms": {way: [round(seconds * 1000, 3) for seconds in tries] for way, tries in took.items()},
    }
    log = MotorLog(folder / f"{now:%Y%m%d-%H%M%S}-{millisecond:03d}-{program}.jsonl", header, started)
    for begun, seconds, reports in readings:
        log.put("reading", begun, seconds, *in_columns(reports))
    if not reads_all_at_once:
        print("The log of the motors gets only positions and volts: the other values can't be read fast enough here.", flush=True)
    return WatchedBus(bus, log, reads_all_at_once)


def watched(bus, calibration: dict):
    try:
        return start_log(bus, calibration)
    except Exception as error:
        print(f"The log of the motors can't be written: {error}.", flush=True)
        return bus


def tell_the_log(bus, kind: str, *values) -> None:
    if isinstance(bus, WatchedBus):
        bus.log.note(kind, time.perf_counter(), *values)


def keep_a_copy(bus, path: pathlib.Path) -> None:
    if not isinstance(bus, WatchedBus):
        return
    begun, copy = time.perf_counter(), bus.log.path.with_name(f"{bus.log.path.stem}-{path.name}")
    try:
        shutil.copyfile(path, copy)
    except OSError as error:
        bus.note_failed(begun, f"copy of {path}", error)
    else:
        bus.log.note("copy", begun, copy.name, str(path))


class LoggedStream:
    def __init__(self, stream, log: MotorLog) -> None:
        self.stream, self.log = stream, log

    def __getattr__(self, name: str):
        return getattr(self.stream, name)

    def write(self, text: str) -> int:
        for line in text.splitlines():
            if line.strip() and not line.startswith(PROGRESS):
                self.log.note("said", time.perf_counter(), line)
        return self.stream.write(text)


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
        late = [late_ms for late_ms in steps["late_ms"] if late_ms > 0]
        waited = sum(reason is not None for reason in steps["waits_for"])
        lines.append(f"{len(steps['doing'])} steps, {len(late)} came late, at most {max(late, default=0):.1f} ms; {waited} waited for a joint or the supply")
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
