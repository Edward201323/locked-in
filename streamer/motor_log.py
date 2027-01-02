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
MEANINGS = {
    "Present_Position": "ticks, 4096 a turn, or degrees and for the gripper percent where the row says so",
    "Present_Voltage": "0.1 V",
    "Present_Temperature": "degrees Celsius",
    "Torque_Enable": "1 while the motor holds",
}
IN_DEGREES = "Present_Position in degrees, gripper in percent"
ROWS = {
    "goals": ["seconds", "took_ms", "ticks"],
    "step": [
        "seconds", "took_ms", "doing", "waits_for", "wanted", "recording_seconds", "late_ms", "jaw_shut_on_something", "jaw_held_gently", "stop_presses",
    ],
    "write": ["seconds", "took_ms", "register", "joint", "value"],
    "read": ["seconds", "took_ms", "register", "values"],
    "read_one": ["seconds", "took_ms", "register", "joint", "value"],
    "torque_on": ["seconds", "took_ms"],
    "torque_off": ["seconds", "took_ms", "joint"],
    "failed": ["seconds", "took_ms", "what", "error"],
    "said": ["seconds", "took_ms", "text"],
    "copy": ["seconds", "took_ms", "file", "copy_of"],
    "code": ["seconds", "took_ms", "commit", "changed_files"],
}
ABOUT_ROWS = {
    "every row": "begins with its kind; seconds is when it began, counted from began, and seconds + took_ms / 1000 is when the answer was in or the goals were out",
    "every list of six": "one value for each of joints, in that order",
    "goals": "what was sent to the motors, in ticks",
    "step": "one for each goals row, just after it: wanted is the goal before the jaw was made gentle, in ticks; late_ms is how long after its turn it was out, which has the time to read the motors in it, and the pause before it in the first step; above 16.7 it was a whole step late",
    "read": "what the program asked all motors and was told; while the motors are off, positions only if they changed or a second has passed",
    "read_one": "the same of one motor",
    "failed": "what the program asked or sent, and why it failed after all its tries",
    "said": "what the program printed until it let go of the motors: why it waited, stopped or started again, and what it noticed",
    "copy": "a file beside this one, as it was when the run began; scene.xml is the world of the recording, with the sizes in metres and densities in kg/m3 that were drawn there, which may be guesses",
    "code": "the version of this project, and its files that differ from it",
}
STILL_SECONDS = 1
STILL_DEGREES = 0.1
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
            with contextlib.suppress(OSError, ValueError):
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


def median(values: list[float]) -> float:
    return sorted(values)[len(values) // 2]


class WatchedBus:
    # It may not ask the motors for anything itself: in tests, each question of its own could hide a weak supply or make Ctrl-C fail.
    def __init__(self, bus, log: MotorLog) -> None:
        self.bus, self.log = bus, log
        self.joints = list(bus.motors)
        self.motors_are_on = False
        self.row_at, self.last_row = -math.inf, {}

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

    def note_failed(self, begun: float, what: str, error: Exception) -> None:
        self.log.note("failed", begun, what, f"{type(error).__name__}: {error}")

    def sync_read(self, register: str, motors: str | None = None, *, normalize: bool = True, num_retry: int = 0) -> dict:
        how = {"normalize": normalize, "num_retry": num_retry} | ({"motors": motors} if motors else {})
        begun = time.perf_counter()
        try:
            values = self.bus.sync_read(register, **how)
        except Exception as error:
            self.note_failed(begun, f"read {register}" + (f" {motors}" if motors else ""), error)
            raise
        what = IN_DEGREES if register == "Present_Position" and normalize else register
        if motors:
            self.log.note("read_one", begun, what, motors, values.get(motors))
        elif register != "Present_Position" or self.motors_are_on or self.tells_something_new(values):
            self.log.note("read", begun, what, [values.get(joint) for joint in self.joints])
        return values

    def tells_something_new(self, positions: dict) -> bool:
        now = time.perf_counter()
        has_moved = any(abs(position - self.last_row.get(joint, math.inf)) > STILL_DEGREES for joint, position in positions.items())
        if not has_moved and now - self.row_at < STILL_SECONDS:
            return False
        self.row_at, self.last_row = now, dict(positions)
        return True

    def sync_write(self, register: str, values: dict, *, normalize: bool = True, num_retry: int = 0) -> None:
        with self.noting("goals" if register == "Goal_Position" else f"write {register}", [values.get(joint) for joint in self.joints]):
            self.bus.sync_write(register, values, normalize=normalize, num_retry=num_retry)

    def write(self, register: str, joint: str, value, *, normalize: bool = True, num_retry: int = 0) -> None:
        with self.noting("write", register, joint, value):
            self.bus.write(register, joint, value, normalize=normalize, num_retry=num_retry)

    def enable_torque(self, *args, **more) -> None:
        with self.noting("torque_on"):
            self.bus.enable_torque(*args, **more)
        self.motors_are_on = True

    def disable_torque(self, motors: str | None = None, **more) -> None:
        self.motors_are_on = False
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
        "registers": MEANINGS,
        "calibration": calibration,
        "joint_zeros_degrees": zeros_now(),
    }
    log = MotorLog(folder / f"{now:%Y%m%d-%H%M%S}-{millisecond:03d}-{program}.jsonl", header, started)
    return WatchedBus(bus, log)


def watched(bus, calibration: dict):
    try:
        return start_log(bus, calibration)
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
    return dict(zip(header["rows"][kind], map(list, zip(*(row[1:] for row in rows if row[0] == kind)))))


def summary(path: pathlib.Path) -> str:
    header, rows = read_log(path)
    lines = [in_one_line(path, header, rows)]
    read = {what: [row for row in rows if row[0] == "read" and row[3] == what] for what in ("Present_Position", IN_DEGREES, "Present_Voltage")}
    positions = read["Present_Position"] or read[IN_DEGREES]
    if positions:
        gaps = [later[1] - earlier[1] for earlier, later in zip(positions, positions[1:])] or [0]
        took = [row[2] for row in positions]
        lines += [
            f"{len(positions)} looks at all positions, usually {median(gaps) * 1000:.1f} ms apart, at most {max(gaps) * 1000:.1f} ms",
            f"One took {median(took):.2f} ms, at most {max(took):.2f} ms",
        ]
    steps = columns_of(header, rows, "step")
    if steps:
        late = [late_ms for late_ms in steps["late_ms"][1:] if late_ms > MILLISECONDS_OF_A_STEP]
        waited = sum(reason is not None for reason in steps["waits_for"])
        lines.append(f"{len(steps['doing'])} steps, {len(late)} a whole step late, at most {max(late, default=0):.1f} ms; {waited} waited for a joint or the supply")
    if positions:
        in_ticks = bool(read["Present_Position"])
        lines.append(f"{'':15}{'ticks' if in_ticks else 'degrees':>15}{'volts':>7}")
        for number, joint in enumerate(header["joints"]):
            places = [row[4][number] for row in positions]
            volts = [row[4][number] for row in read["Present_Voltage"]]
            low, high = (f"{place:.0f}" for place in (min(places), max(places)))
            lines.append(f"{joint:15}{low + ' to ' + high:>15}" + (f"{min(volts) / 10:>7.1f}" if volts else ""))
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
