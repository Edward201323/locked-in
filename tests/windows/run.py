import collections
import concurrent.futures
import contextlib
import ctypes
import dataclasses
import importlib.util
import io
import json
import msvcrt
import os
import pathlib
import re
import shutil
import stat
import subprocess
import sys
import tarfile
import tempfile
import threading
import time
import zipfile

import needs_the_mac

USAGE = """Builds a branch without a window and runs those of its tests that need no Mac. Ends with what passed and what the Mac mini still has to run.

  python tests/windows/run.py BRANCH                 every group
  python tests/windows/run.py BRANCH layout grab     only these groups
  python tests/windows/run.py FOLDER                 a folder as it is, also what isn't committed yet
"""
HERE = pathlib.Path(__file__).resolve().parent
RUNS = pathlib.Path(os.environ.get("SO101_RUNS", HERE.parents[2] / "msi-runs")).resolve()
TOOLS = pathlib.Path(os.environ.get("SO101_TOOLS", pathlib.Path.home() / "OneDrive/Documents/Claude Remote/tools")).resolve()
# The python.exe of a venv starts another one, which takes longer and forgets its priority.
PYTHON = pathlib.Path(re.search(r"^home = (.+)$", (TOOLS / "venv/pyvenv.cfg").read_text(encoding="utf8"), re.M)[1]) / "python.exe"
# Windows takes about 4 ms to open each module, and a test gives a script one second to start and play. In one file they are twice as fast.
MODULES = RUNS / "python_modules.zip"
PACKAGES_IN_IT = ["collections", "ctypes", "encodings", "importlib", "json", "pathlib", "re"]
PYTHON_PATH = f"{HERE / 'pretend_python'};{MODULES};{TOOLS / 'venv/Lib/site-packages'}"
CMAKE = TOOLS / "venv/Lib/site-packages/cmake/data/bin/cmake.exe"
NINJA = TOOLS / "venv/Scripts/ninja.exe"
SCENARIOS_AT_ONCE, PROGRAMS_AT_ONCE = 48, 10
# Tests that hold the simulator's clock against the real one fail when a program of the computer slows them down.
PRIORITY = {
    "scenario": subprocess.ABOVE_NORMAL_PRIORITY_CLASS, "script": subprocess.HIGH_PRIORITY_CLASS, "program": subprocess.NORMAL_PRIORITY_CLASS,
}
PYTHON_SETTINGS = {
    # With one thread for each core of the computer, numpy asks for 800 MB in every Python.
    "PYTHONPATH": PYTHON_PATH, "PYTHONUTF8": "1", "PYTHONDONTWRITEBYTECODE": "1", "OPENBLAS_NUM_THREADS": "1",
}
LONGEST_SECONDS = 1500
# A program that gets no memory ends at once, and its tests count as failed.
LEAST_FREE_BYTES, SECONDS_BETWEEN_STARTS = 3 * 2 ** 30, 0.05
running_now = set()
one_starts_at_a_time = threading.Lock()
# These measure real time themselves, and fail beside the others.
TIMED = ["physics: pieces", "menu: command_line", "menu: played_from_command_line", "menu: live_arm", "menu: record_by_hand", "unit tests: session", "path tracer: stopping"]
ON_A_PRETEND_CLOCK = ["tap the table", "way home"]
PARTS_OF_PROGRAMS = {"unit tests": "unit_tests.cpp", "physics": "physics_tests.cpp"}
SAID_AT_THE_END = {"forward kinematics": "kinematics agree to within", "inverse kinematics": "when other starting shapes are tried"}


@dataclasses.dataclass
class Job:
    group: str
    name: str
    command: list
    kind: str
    first_port: int = 0
    runs_first: bool = False
    seconds: float = 0
    code: int = 0
    said: str = ""
    passed: int = 0
    failed: list = dataclasses.field(default_factory=list)
    needs: list = dataclasses.field(default_factory=list)

    @property
    def key(self) -> str: return f"{self.group}: {self.name}" if self.name else self.group

    @property
    def file(self) -> str: return re.sub(r"[^\w-]+", "_", self.key)


def git(*words, **options):
    return subprocess.run(["git", "-C", str(HERE.parents[1]), "-c", "core.autocrlf=false", *words], capture_output=True, **options)


def files_of(what: str) -> tuple[str, dict[str, bytes]]:
    folder = pathlib.Path(what)
    if folder.is_dir():
        told = subprocess.run(
            ["git", "-C", str(folder), "ls-files", "-z", "--cached", "--others", "--exclude-standard"], capture_output=True, text=True, encoding="utf8",
        )
        if told.returncode: sys.exit(f"Git cannot list the files of {folder}:\n{told.stderr}")
        listed = told.stdout.split("\0")
        texts = {name: (folder / name).read_bytes() for name in listed if name and (folder / name).is_file()}
        return f"the folder {folder.resolve()} as it is", {
            name: text if b"\0" in text else text.replace(b"\r\n", b"\n") for name, text in texts.items()
        }
    for name in (what, f"origin/{what}"):
        found = git("rev-parse", "--verify", "--quiet", f"{name}^{{commit}}", text=True).stdout.strip()
        if found: break
    else:
        sys.exit(f"There is no branch, commit or folder called {what}. A branch from GitHub needs `git fetch` first.")
    archive = git("archive", "--format=tar", found, check=True).stdout
    with tarfile.open(fileobj=io.BytesIO(archive)) as tar:
        return f"{name} at {found[:7]}", {m.name: tar.extractfile(m).read() for m in tar if m.isfile()}


def changed_but_not_run_here(files: dict[str, bytes]) -> list[str]:
    changed = []
    for name in needs_the_mac.REPLACED:
        on_main = git("show", f"origin/main:{name}")
        if files.get(name) != (on_main.stdout if on_main.returncode == 0 else None): changed.append(name)
    return changed


def put_files(files: dict[str, bytes], tree: pathlib.Path) -> None:
    build = tree / "simulator" / "build"
    for path in sorted(tree.rglob("*"), reverse=True):
        if path == build or build in path.parents: continue
        if path.is_file() and path.relative_to(tree).as_posix() not in files: path.unlink()
    for name, text in files.items():
        path = tree / name
        if path.exists() and path.read_bytes() == text: continue
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(text)


def pack_modules() -> None:
    if MODULES.exists() and MODULES.stat().st_mtime > PYTHON.stat().st_mtime: return
    unfinished = MODULES.with_suffix(".new")
    with zipfile.PyZipFile(unfinished, "w") as packed:
        for folder in (PYTHON.parent / "Lib", *(PYTHON.parent / "Lib" / name for name in PACKAGES_IN_IT)): packed.writepy(str(folder))
    unfinished.replace(MODULES)


class LimitsOfJob(ctypes.Structure):
    _fields_ = [("times", ctypes.c_int64 * 2), ("flags", ctypes.c_uint32), ("rest", ctypes.c_uint64 * 15)]


# Without this, a test that fails or a run that is stopped leaves programs behind that hold ports and files.
def end_everything_with_this() -> int:
    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel.CreateJobObjectW.restype = kernel.GetCurrentProcess.restype = ctypes.c_void_p
    kernel.SetInformationJobObject.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_uint32]
    kernel.AssignProcessToJobObject.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
    extended_limits, kill_on_close = 9, 0x2000
    job = kernel.CreateJobObjectW(None, None)
    limits = LimitsOfJob(flags=kill_on_close)
    if not (job and kernel.SetInformationJobObject(job, extended_limits, ctypes.byref(limits), ctypes.sizeof(limits))
            and kernel.AssignProcessToJobObject(job, kernel.GetCurrentProcess())):
        raise ctypes.WinError(ctypes.get_last_error())
    return job


def build(run: pathlib.Path) -> pathlib.Path:
    tree, code = run / "tree", run / "code"
    made = tree / "simulator" / "build"
    steps = [
        [PYTHON, HERE / "prepare_code.py", tree / "simulator", code],
        [CMAKE, "-S", HERE, "-B", made, "-G", "Ninja", f"-DCMAKE_MAKE_PROGRAM={NINJA.as_posix()}", "-DCMAKE_CXX_COMPILER=clang++",
         f"-DTINYXML2={(TOOLS / 'tinyxml2').as_posix()}", f"-DCODE={code.as_posix()}", f"-DTREE={tree.as_posix()}",
         f"-DPRETEND_GL={(run / 'pretend_gl.cpp').as_posix()}", f"-DSO101_PYTHON={PYTHON.as_posix()}",
         f"-DPYTHON_PATH={PYTHON_PATH.replace(';', '|')}".replace("\\", "/")],
        [NINJA, "-C", made, "-j", "28"],
    ]
    for step in steps:
        done = subprocess.run([str(word) for word in step], capture_output=True, text=True, errors="replace")
        (run / "build.txt").write_text(done.stdout + done.stderr, encoding="utf8")
        if done.returncode:
            wrong = [line for line in (done.stdout + done.stderr).splitlines() if "error" in line.lower() or "no longer has" in line]
            sys.exit("It does not build:\n" + "\n".join(wrong[:20]) + f"\nAll of it is in {run / 'build.txt'}")
    # The tests look for a program without .exe. Windows starts the one with .exe all the same.
    shutil.copyfile(made / "simulator.exe", made / "simulator")
    return made


def load(path: pathlib.Path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def scenarios_of(tests: pathlib.Path) -> dict[str, dict[str, list[str]]]:
    suites = [file.stem for file in sorted(tests.glob("test_*.py")) if "SCENARIOS" in file.read_text(encoding="utf8")]
    told = subprocess.run([PYTHON, HERE / "run_scenario.py", "--list", tests, *suites], capture_output=True, text=True, encoding="utf8",
                          env={**os.environ, **PYTHON_SETTINGS}, stdin=subprocess.DEVNULL)
    if told.returncode: sys.exit(f"The scenarios cannot be listed:\n{told.stderr}")
    return json.loads(told.stdout.splitlines()[-1])


def parts_of(source: pathlib.Path) -> list[str]:
    listed = re.search(r"\b(?:suites|parts)\b[^;{(]*\{(.*?)\n\s*\};", source.read_text(encoding="utf8"), re.S)
    names = re.findall(r'\{\s*"([^"]+)"\s*,', listed[1]) if listed else []
    if not names: sys.exit(f"{source} no longer lists its parts the way this script reads them.")
    words = []
    for name in sorted(names, key=len):
        if not any(word in name for word in words): words.append(name)
    return words


def parts_of_path_tracer(simulator: pathlib.Path) -> list[str]:
    built_from = re.search(r"add_executable\(pathtracer_tests\s([^)]*)\)", (simulator / "CMakeLists.txt").read_text(encoding="utf8"))
    parts = {"cpu: "}
    for file in re.findall(r"tests/\w+\.cpp", built_from[1]):
        for name in re.findall(r'\btest\(\s*"([^"]+)"', (simulator / file).read_text(encoding="utf8")):
            first, colon, _ = name.partition(": ")
            parts.add(first + colon)
    return sorted(parts - {f"{name}: " for name, _ in needs_the_mac.PARTS["path tracer"]})


def jobs_of(group: str, commands: list, scenarios: dict, tree: pathlib.Path, made: pathlib.Path, out: pathlib.Path) -> list[Job]:
    tests = tree / "simulator" / "tests"
    if group in PARTS_OF_PROGRAMS:
        program = made / (pathlib.Path(commands[0][0]).name + ".exe")
        jobs = [Job(group, part, [program, part], "program") for part in parts_of(tests / PARTS_OF_PROGRAMS[group])]
        return jobs
    if group == "path tracer":
        return [Job(group, part.strip(": "), [made / "pathtracer_tests.exe", part], "program") for part in parts_of_path_tracer(tree / "simulator")]
    jobs = []
    for command in commands:
        if pathlib.Path(command[0]).stem == "simulator":
            jobs.append(Job(group, "", [made / "simulator.exe", *command[1:]], "script"))
            continue
        script = pathlib.Path(command[1])
        listed = scenarios.get(script.stem, {"SCENARIOS": [], "ALONE": []})
        names = [name for name in listed["SCENARIOS"]
                 if not {"--alone", "--shared"} & {*command[2:]} or (name in listed["ALONE"]) == ("--alone" in command[2:])]
        if not names: jobs.append(Job(group, "", [PYTHON, *command[1:]], "script"))
        for name in names:
            job = Job(group, name, [], "scenario")
            job.command = [PYTHON, HERE / "run_scenario.py", script.parent, script.stem, name, out / f"{job.file}.json"]
            jobs.append(job)
    return jobs


class Memory(ctypes.Structure):
    _fields_ = [("size", ctypes.c_ulong), ("load", ctypes.c_ulong)] + [(name, ctypes.c_ulonglong) for name in (
        "physical", "physical_free", "allowed", "allowed_free", "virtual", "virtual_free", "extended_free")]


def wait_for_memory() -> None:
    now = Memory(size=ctypes.sizeof(Memory))
    with one_starts_at_a_time:
        while running_now and ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(now)) and now.allowed_free < LEAST_FREE_BYTES:
            time.sleep(0.5)
        time.sleep(SECONDS_BETWEEN_STARTS)


def remove_write_protected(remove, path: str, _: OSError) -> None:
    with contextlib.suppress(OSError):
        os.chmod(path, stat.S_IWRITE)
        remove(path)


def run_job(job: Job, out: pathlib.Path) -> Job:
    environment = {
        **os.environ, **PYTHON_SETTINGS, "SO101_TRASH": str(out / "trash" / job.file), "SO101_FIRST_PORT": str(job.first_port),
    }
    priority = PRIORITY["script" if job.runs_first else job.kind]
    # Windows starts what a program of high priority starts with a normal one.
    if job.kind != "program": environment["SO101_PRIORITY"] = str(priority)
    # Windows gives the number of an ended program to a new one, which would then find the files of the old one.
    own_folder = tempfile.mkdtemp(prefix="so101-run-") if job.kind == "program" else ""
    if own_folder: environment.update(TEMP=own_folder, TMP=own_folder)
    wait_for_memory()
    running_now.add(job.key)
    began = time.perf_counter()
    said, complained = out / f"{job.file}.txt", out / f"{job.file}.errors.txt"
    # Into files and not pipes: what a failed test leaves running would hold a pipe open, and this would wait for it.
    with said.open("wb") as to, complained.open("wb") as errors_to:
        try:
            job.code = subprocess.run([str(word) for word in job.command], stdout=to, stderr=errors_to, env=environment,
                                      stdin=subprocess.DEVNULL, timeout=LONGEST_SECONDS, creationflags=priority).returncode
            late = ""
        except subprocess.TimeoutExpired:
            job.code, late = 1, f"\nstopped after {LONGEST_SECONDS} s"
    job.said = "".join(file.read_text(encoding="utf8", errors="replace") for file in (said, complained)) + late
    job.seconds = time.perf_counter() - began
    running_now.discard(job.key)
    if own_folder: shutil.rmtree(own_folder, onexc=remove_write_protected)
    said.write_text(job.said, encoding="utf8")
    understand(job, out)
    return job


def understand(job: Job, out: pathlib.Path) -> None:
    report = out / f"{job.file}.json"
    if job.kind == "scenario":
        if not report.exists():
            job.failed = [("it ran to its end", job.said.strip()[-600:] or "it said nothing")]
            return
        told = json.loads(report.read_text(encoding="utf8"))
        job.needs = told["needs_a_mac"]
        job.passed = sum(ok for _, ok, _ in told["checks"])
        job.failed = [(what, seen) for what, ok, seen in told["checks"] if not ok]
        if not told["checks"]: job.failed = [("it checks something", "no check ran")]
        elif job.code != bool(job.failed): job.failed.append(("it ends as it should", f"it ended with {job.code}"))
        return
    if job.kind == "program":
        job.passed = len(re.findall(r"^ok    ", job.said, re.M))
        details = collections.defaultdict(list)
        lines = 0
        for name, line in re.findall(r"^FAIL    (.+?): (line \d+.*)$", job.said, re.M):
            details[name].append(line)
            lines += 1
        job.failed = [(name, "\n".join(details[name]) or "no line says why") for name in re.findall(r"^FAIL  (\S.*?) \(\d+ checks", job.said, re.M)]
        ended = re.search(r"^(\d+) tests, \d+ checks, (\d+) failed", job.said, re.M)
        if not ended or not int(ended[1]) or int(ended[1]) != job.passed + len(job.failed):
            job.failed.append(("it ran to its end", job.said.strip()[-300:]))
        elif int(ended[2]) != lines or job.code != bool(lines):
            job.failed.append(("it says what failed", f"{ended[2]} checks failed, {lines} of them are named, and it ended with {job.code}"))
        return
    job.failed = [(line, "") for line in re.findall(r"^FAIL +(.+)$", job.said, re.M)]
    was_cut_short = not job.code and SAID_AT_THE_END.get(job.group, "passed") not in job.said
    if was_cut_short or (job.code and not job.failed): job.failed.append(("it ran to its end", job.said.strip()[-600:] or "it said nothing"))
    job.passed = len(re.findall(r"^ok  ", job.said, re.M)) or not job.failed


def excuse(job: Job, what: str, seen: str) -> str:
    for part, why in needs_the_mac.CHECKS.get(job.key, {}).items():
        if part not in what: continue
        if isinstance(why, str): return why
        why, only = why
        lines = (seen or what).splitlines()
        expected = [each if isinstance(each, tuple) else (each, len(lines)) for each in only]
        found = [[line for line in lines if re.search(pattern, line)] for pattern, _ in expected]
        too_many = any(len(those) > most for those, (_, most) in zip(found, expected))
        if not too_many and all(any(line in those for those in found) for line in lines): return why
    return ""


def take_turn():
    RUNS.mkdir(parents=True, exist_ok=True)
    door = open(RUNS / "turn.lock", "a+")
    said = False
    while True:
        try:
            door.seek(0)
            msvcrt.locking(door.fileno(), msvcrt.LK_NBLCK, 1)
            return door
        except OSError:
            if not said: print("Another branch is being tested. This one waits for its turn.", flush=True)
            said = True
            time.sleep(2)


def longest_first(jobs: list[Job], times: dict) -> list[Job]:
    return sorted(jobs, key=lambda job: -times.get(job.key, 60))


def report(jobs: list[Job], not_run: dict[str, str], skipped: list[Job], changed: list[str], source: str, seconds: float, out: pathlib.Path) -> int:
    groups = list(dict.fromkeys(job.group for job in [*jobs, *skipped]))
    broken, excused_unneeded, for_the_mac = [], [], collections.defaultdict(list)
    for job in skipped: for_the_mac[job.group].append((job.name, [needs_the_mac.SCENARIOS[job.key]]))
    print(f"\n{'group':20s} {'parts':>5s} {'passed':>7s} {'failed':>7s} {'Mac':>5s}")
    for group in groups:
        mine = [job for job in jobs if job.group == group]
        real = 0
        for job in mine:
            ran_through = all(excuse(job, *failed) for failed in job.failed)
            reasons = {needs_the_mac.WHY[need] for need in job.needs}
            if group == "alone": reasons.add(needs_the_mac.WHY["speed"])
            for what, seen in job.failed:
                why = excuse(job, what, seen)
                if why: reasons.add(why)
                else:
                    broken.append((job, what, seen))
                    real += 1
            for part in needs_the_mac.CHECKS.get(job.key, {}):
                if ran_through and not any(part in what for what, _ in job.failed): excused_unneeded.append(f"{job.key}: {part}")
            if reasons: for_the_mac[group].append((job.name, sorted(reasons)))
        if group in needs_the_mac.PARTS: for_the_mac[group] += needs_the_mac.PARTS[group]
        print(f"{group:20s} {len(mine):5d} {sum(job.passed for job in mine):7d} {real:7d} {len(for_the_mac[group]):5d}")

    if broken:
        print("\nFAILED HERE")
        for job, what, seen in broken:
            print(f"  {job.key}: {what}\n      saw: {' '.join(seen.split())[:400]}")
    if excused_unneeded:
        print("\nPassed, though needs_the_mac.py says that they can't here (take them out if it stays so):")
        for line in excused_unneeded: print(f"  {line}")
    print("\nPASSED HERE, and needs no Mac")
    whole = [group for group in groups if not for_the_mac[group] and not any(job.group == group for job, _, _ in broken)]
    print("  " + (", ".join(whole) or "no group as a whole"))
    print("\nSTILL TO RUN ON THE MAC MINI")
    for group, why in not_run.items(): print(f"  {group} (all of it): {why}")
    for group in groups:
        for name, reasons in for_the_mac[group]: print(f"  {group}, {name or 'all of it'}: {'; '.join(reasons)}")
    for name in changed: print(f"  {needs_the_mac.REPLACED[name]}: this branch changes {name}, which never runs on Windows")
    print(f"\n{source}: {len(jobs)} parts of {len(groups)} groups in {seconds:.0f} s. What each said is in {out}")
    print(f"{len(broken)} checks FAILED here." if broken else "Nothing failed that can be judged here.")
    return 1 if broken else 0


def main() -> int:
    sys.stdout.reconfigure(encoding="utf8", errors="replace")
    if len(sys.argv) < 2 or sys.argv[1].startswith("-"): sys.exit(USAGE)
    what, *wanted = sys.argv[1:]
    turn = take_turn()
    end_everything_with_this()
    began = time.perf_counter()
    source, files = files_of(what)
    name = pathlib.Path(what).resolve().name if pathlib.Path(what).is_dir() else what
    run = RUNS / re.sub(r"[^\w.-]+", "-", name)
    if pathlib.Path(what).is_dir() and RUNS.resolve() in pathlib.Path(what).resolve().parents:
        sys.exit(f"{what} lies in {RUNS}, where this command deletes files. Move it elsewhere.")
    mark = run / "made-by-run.py.txt"
    if run.exists() and not mark.exists(): sys.exit(f"{run} is there already and isn't from this command, which would delete what is in it. Move it away.")
    run.mkdir(exist_ok=True)
    mark.write_text("tests/windows/run.py deletes and replaces what is in this folder.\n", encoding="utf8")
    pack_modules()
    put_files(files, run / "tree")
    print(f"Building {source}", flush=True)
    # What a branch writes to a relative path must not land in the folder this was started in.
    os.chdir(run / "tree")
    made = build(run)
    print(f"Built in {time.perf_counter() - began:.0f} s", flush=True)

    out = run / "out"
    shutil.rmtree(out, ignore_errors=True)
    out.mkdir(parents=True)
    suites = dict(load(run / "tree" / "tests" / "run_tests.py").SUITES)
    unknown = [group for group in wanted if group not in suites]
    if unknown: sys.exit(f"No group is called {', '.join(unknown)}. They are: {', '.join(suites)}")
    suites = {group: commands for group, commands in suites.items() if not wanted or group in wanted}
    scenarios = scenarios_of(run / "tree" / "simulator")
    not_run = {group: needs_the_mac.GROUPS[group] for group in suites if group in needs_the_mac.GROUPS}
    jobs = [job for group, commands in suites.items() if group not in not_run for job in jobs_of(group, commands, scenarios, run / "tree", made, out)]
    skipped = [job for job in jobs if job.key in needs_the_mac.SCENARIOS]
    jobs = [job for job in jobs if job.key not in needs_the_mac.SCENARIOS]

    for number, job in enumerate(jobs): job.first_port, job.runs_first = 20000 + 20 * number, job.key in TIMED or (job.kind == "script" and job.key not in ON_A_PRETEND_CLOCK)

    memory = RUNS / "seconds.json"
    times = json.loads(memory.read_text()) if memory.exists() else {}
    number = 0
    # The scripts are timed from the start of their Python, and that takes too long beside the others.
    for first in (True, False):
        with (concurrent.futures.ThreadPoolExecutor(SCENARIOS_AT_ONCE) as scenarios,
              concurrent.futures.ThreadPoolExecutor(PROGRAMS_AT_ONCE) as others):
            now = longest_first([job for job in jobs if job.runs_first == first], times)
            running = [(scenarios if job.kind == "scenario" else others).submit(run_job, job, out) for job in now]
            for done in concurrent.futures.as_completed(running):
                number += 1
                job = done.result()
                times[job.key] = job.seconds
                mark = "ok  " if all(excuse(job, *failed) for failed in job.failed) else "FAIL"
                print(f"[{number}/{len(jobs)}] {mark} {job.seconds:5.0f} s  {job.key}", flush=True)
    memory.write_text(json.dumps(times, indent=1))
    code = report(jobs, not_run, skipped, changed_but_not_run_here(files), source, time.perf_counter() - began, out)
    turn.close()
    return code


if __name__ == "__main__":
    sys.exit(main())
