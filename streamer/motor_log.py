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
from collections.abc import Callable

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
    "step": "one for each goals row, just after it: waits_for is the joint or the supply that the recording waits for; wanted is the goal before the jaw was made gentle, in ticks; late_ms is how long after its turn it was out, which has the time to read the motors in it, and the pause before it in the first step; above 16.7 it was a whole step late",
    "read": "what the program asked all motors and was told; while the motors are off, positions only if they changed or a second has passed",
    "read_one": "the same of one motor",
    "failed": "which call of the program failed after all its tries, with what it was given, and why",
    "said": "what the program printed until it let go of the motors: why it waited, stopped or started again, and what it noticed",
    "copy": "a file beside this one, as it was when the run began; scene.xml is the world of the recording, with the sizes in metres and densities in kg/m3 that were drawn there, which may be guesses",
    "code": "the version of this project, and its files that differ from it",
}
STILL_SECONDS = 1
CLOSING_SECONDS = 0.5
MOST_ROWS_WAITING = 20_000
MILLISECONDS_OF_A_STEP = 1000 / 60
MOST_CHANGED_FILES = 50
LEAST_FREE_BYTES = 10**9
MOST_BYTES = 500 * 10**6
SECONDS_FOR_GIT = 1
PROGRESS = ("SUPPLY ", "AT ")
ONE_RUN_FOR_TESTING_IN = 4
COPY_OF = "copy of "


class MotorLog:
    # Whoever calls it may be driving the arm, so it touches no file there and raises nothing: that could delay Ctrl-C or leave the motors on.
    def __init__(self, path: pathlib.Path, header: dict, started: float) -> None:
        self.path, self.header, self.started = path, header, started
        self.error, self.complaints = None, []
        self.rows = queue.SimpleQueue()
        self.writer = threading.Thread(target=self.write, daemon=True)
        self.writer.start()
        self.asking_git = threading.Thread(target=self.try_to, args=(self.note_version_of_this_project,), daemon=True)
        self.asking_git.start()

    def try_to(self, note: Callable, *values, **more) -> None:
        if self.error is not None:
            return
        try:
            note(*values, **more)
        except Exception as error:
            self.error = error

    def row(self, kind: str, begun: float, *values) -> tuple:
        return kind, round(begun - self.started, 6), round((time.perf_counter() - begun) * 1000, 3), *values

    def note(self, kind: str, begun: float, *values) -> None:
        if self.rows.qsize() >= MOST_ROWS_WAITING:
            raise TimeoutError("the disk is too slow")
        self.rows.put(self.row(kind, begun, *values))

    def note_version_of_this_project(self) -> None:
        begun = time.perf_counter()
        self.note("code", begun, *version_of_this_project())

    def keep_a_copy(self, path: pathlib.Path, may_be_missing: bool) -> None:
        self.rows.put(lambda: self.copied(path, may_be_missing))

    def copied(self, path: pathlib.Path, may_be_missing: bool) -> tuple | None:
        begun, copy = time.perf_counter(), self.path.with_name(f"{self.path.stem}-{path.name}")
        try:
            shutil.copyfile(path, copy)
        except OSError as error:
            if may_be_missing and isinstance(error, FileNotFoundError):
                return None
            self.complaints.append(f"has no copy of {path.name}: {error}")
            return self.row("failed", begun, f"{COPY_OF}{path}", f"{type(error).__name__}: {error}")
        return self.row("copy", begun, copy.name, str(path))

    def write(self) -> None:
        self.try_to(self.write_rows)

    def write_rows(self) -> None:
        folder = self.path.parent
        folder.mkdir(parents=True, exist_ok=True)
        with contextlib.suppress(FileExistsError), (folder / ".gitignore").open("x") as ignored:
            ignored.write("*\n")
        if shutil.disk_usage(folder).free < LEAST_FREE_BYTES:
            raise OSError("less than 1 GB is free")
        with self.path.open("x", encoding="utf8") as file:
            header = self.header | {"lerobot": version_of("lerobot"), "joint_zeros_degrees": zeros_now()}
            file.write(json.dumps(header) + "\n")
            file.flush()
            written = 0
            for row in iter(self.rows.get, None):
                row = row() if callable(row) else row
                if row is None:
                    continue
                line = json.dumps(row, separators=(",", ":")) + "\n"
                written += len(line)
                if written > MOST_BYTES:
                    raise OSError(f"it has reached {MOST_BYTES // 10**6} MB")
                file.write(line)
                if self.rows.empty():
                    file.flush()

    def close(self) -> None:
        try:
            self.finish()
        except Exception as error:
            self.error = self.error or error
        with contextlib.suppress(Exception):
            if self.error:
                print(f"The log of the motors ended early: {self.error}.", flush=True)
            for complaint in self.complaints:
                print(f"The log of the motors {complaint}.", flush=True)

    def finish(self) -> None:
        self.asking_git.join(CLOSING_SECONDS)
        self.rows.put(None)
        self.writer.join(CLOSING_SECONDS)
        if self.writer.is_alive():
            raise TimeoutError("the disk is too slow")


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

    def pass_on(self, note: Callable, call: Callable, *given, **more):
        begun = time.perf_counter()
        try:
            answer = call(*given, **more)
        except Exception as error:
            self.log.try_to(self.note_failed, begun, error, call, given, more)
            raise
        self.log.try_to(note, begun, answer, *given, **more)
        return answer

    def note_failed(self, begun: float, error: Exception, call: Callable, given: tuple, more: dict) -> None:
        words = [call.__name__, *map(str, given), *(f"{name}={value}" for name, value in more.items())]
        self.log.note("failed", begun, " ".join(words), f"{type(error).__name__}: {error}")

    def sync_read(self, *what, **how) -> dict:
        return self.pass_on(self.note_read, self.bus.sync_read, *what, **how)

    def note_read(self, begun: float, values: dict, register: str, motors=None, *, normalize: bool = True, **_) -> None:
        what = IN_DEGREES if register == "Present_Position" and normalize else register
        if len(values) < len(self.joints):
            for joint, value in values.items():
                self.log.note("read_one", begun, what, joint, value)
        elif register != "Present_Position" or self.motors_are_on or self.tells_something_new(values):
            self.log.note("read", begun, what, [values[joint] for joint in self.joints])

    def tells_something_new(self, positions: dict) -> bool:
        now = time.perf_counter()
        if positions == self.last_row and now - self.row_at < STILL_SECONDS:
            return False
        self.row_at, self.last_row = now, dict(positions)
        return True

    def sync_write(self, *what, **how) -> None:
        return self.pass_on(self.note_writes, self.bus.sync_write, *what, **how)

    def note_writes(self, begun: float, _, register: str, values: dict, **__) -> None:
        if register == "Goal_Position":
            self.log.note("goals", begun, [values.get(joint) for joint in self.joints])
            return
        for joint, value in values.items():
            self.log.note("write", begun, register, joint, value)

    def write(self, *what, **how) -> None:
        return self.pass_on(self.note_write, self.bus.write, *what, **how)

    def note_write(self, begun: float, _, register: str, joint: str, value, **__) -> None:
        self.log.note("write", begun, register, joint, value)

    def enable_torque(self, *motors, **how) -> None:
        self.pass_on(self.note_torque_on, self.bus.enable_torque, *motors, **how)
        self.motors_are_on = True

    def note_torque_on(self, begun: float, *_, **__) -> None:
        self.log.note("torque_on", begun)

    def disable_torque(self, *motors, **how) -> None:
        self.motors_are_on = False
        self.pass_on(self.note_torque_off, self.bus.disable_torque, *motors, **how)

    def note_torque_off(self, begun: float, _, motors=None, **__) -> None:
        self.log.note("torque_off", begun, motors)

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
        "joints": list(bus.motors),
        "rows": ROWS,
        "about_rows": ABOUT_ROWS,
        "registers": MEANINGS,
        "calibration": calibration,
    }
    folder = pathlib.Path(os.environ.get("SO101_MOTOR_LOGS") or LOGS) / pathlib.Path(port).name
    return WatchedBus(bus, MotorLog(folder / f"{now:%Y%m%d-%H%M%S}-{millisecond:03d}-{program}.jsonl", header, started))


def watched(bus, calibration: dict):
    try:
        return start_log(bus, calibration)
    except Exception as error:
        with contextlib.suppress(Exception):
            print(f"The log of the motors ended early: {error}.", flush=True)
        return bus


def tell_the_log(bus, kind: str, *values) -> None:
    if isinstance(bus, WatchedBus):
        bus.log.try_to(bus.log.note, kind, time.perf_counter(), *values)


def keep_a_copy(bus, path: pathlib.Path, may_be_missing: bool = False) -> None:
    if isinstance(bus, WatchedBus):
        bus.log.try_to(bus.log.keep_a_copy, path, may_be_missing)


class LoggedStream:
    def __init__(self, stream, log: MotorLog) -> None:
        self.stream, self.log = stream, log

    def __getattr__(self, name: str):
        return getattr(self.stream, name)

    def write(self, text: str) -> int:
        written = self.stream.write(text)
        self.log.try_to(self.note_lines, text)
        return written

    def note_lines(self, text: str) -> None:
        for line in text.splitlines():
            if line.strip() and not line.startswith(PROGRESS):
                self.log.note("said", time.perf_counter(), line)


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
    fails = [row for row in rows if row[0] == "failed" and not row[3].startswith(COPY_OF)]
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
        for path in logs:
            try:
                print(in_one_line(path, *read_log(path)))
            except ValueError as error:
                print(f"{path.name}: can't be read: {error}")
    else:
        print(summary(logs[-1]))


if __name__ == "__main__":
    main()
