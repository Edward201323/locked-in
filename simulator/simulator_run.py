import concurrent.futures
import contextlib
import itertools
import os
import pathlib
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import traceback

from menu_steps import JOINT_NAMES

HERE = pathlib.Path(__file__).resolve().parent
STREAMER = HERE.parent / "streamer"
SIMULATOR = HERE / "build" / "simulator"
sys.path.insert(0, str(STREAMER))
import play_on_arm  # noqa: E402
import stream_angles  # noqa: E402
import test_play_on_arm  # noqa: E402

REST_POSE = play_on_arm.to_angles(play_on_arm.rest_pose(test_play_on_arm.CAL), test_play_on_arm.CAL)
PAN, LIFT, ELBOW, WRIST, ROLL, GRIPPER = range(6)
STUDIO_STYLE = ["--style", "studio"]
os.environ["SO101_HIDDEN"] = "1"
STAND_IN_SCRIPTS = {
    "stream_angles.py": """
import sys
sys.path.insert(0, {streamer!r})
import stream_angles as S
import test_record_armed as R
S.open_bus = lambda port, handshake=False: (R.PretendBus(), {{"pretend": True}})
S.find_port = lambda: "pretend arm"
sys.exit(S.main())
""",
    "record.py": """
import argparse, pathlib, sys
sys.path.insert(0, {streamer!r})
import test_record_armed as R
parser = argparse.ArgumentParser()
parser.add_argument("name")
parser.add_argument("--udp-port", type=int)
parser.add_argument("--armed", action="store_true")
args = parser.parse_args()
path = pathlib.Path(__file__).resolve().parent / "recordings" / (args.name.removesuffix(".txt") + ".txt")
sys.exit(R.recorder(str(path), args.udp_port, args.armed))
""",
    "record_sliders.py": """
import pathlib, runpy, sys
sys.path[0] = {streamer!r}
import stream_angles
stream_angles.RECORDINGS = pathlib.Path(__file__).resolve().parent / "recordings"
runpy.run_path({streamer!r} + "/record_sliders.py", run_name="__main__")
""",
    "play_on_arm.py": """
import argparse, pathlib, sys, time
sys.path.insert(0, {streamer!r})
import play_on_arm as P
import test_play_on_arm as T
from stream_angles import load_session

class Now:
    start = time.perf_counter()
    @property
    def t(self): return time.perf_counter() - self.start
    def sleep(self, seconds): time.sleep(seconds)

class SaggingBus(T.FakeBus):
    def sync_read(self, name, normalize=True, num_retry=0):
        reading = super().sync_read(name, normalize, num_retry)
        if name == "Present_Voltage" and 3 < self.clock.t < 5:
            return dict.fromkeys(reading, 41)
        return reading

parser = argparse.ArgumentParser()
parser.add_argument("session")
parser.add_argument("--udp-port", type=int)
parser.add_argument("--from-anywhere", action="store_true")
args = parser.parse_args()
sys.stdout, sys.stderr = P.NeverFailingOutput(sys.stdout), P.NeverFailingOutput(sys.stderr)
P.REPORT_PROGRESS = True
P.RECORDINGS = pathlib.Path(__file__).resolve().parent / "recordings"
samples = load_session(P.recording_file(args.session))
print("Recording: " + args.session)
sys.exit(P.play(SaggingBus(Now(), T.REST), T.CAL, samples, 1, args.udp_port, args.from_anywhere))
""",
    "rehearse.py": """
import runpy, sys
sys.path[0] = {streamer!r}
runpy.run_path({streamer!r} + "/rehearse.py", run_name="__main__")
""",
    "would_stop.py": """
import runpy, sys
sys.path[0] = {streamer!r}
runpy.run_path({streamer!r} + "/would_stop.py", run_name="__main__")
""",
    "drive_arm.py": """
import argparse, sys, time
sys.path.insert(0, {streamer!r})
import play_on_arm as P
import drive_arm as D
import test_play_on_arm as T

class Now:
    start = time.perf_counter()
    @property
    def t(self): return time.perf_counter() - self.start
    def sleep(self, seconds): time.sleep(seconds)

parser = argparse.ArgumentParser()
parser.add_argument("--udp-port", type=int)
args = parser.parse_args()
sys.stdout, sys.stderr = D.NeverFailingOutput(sys.stdout), D.NeverFailingOutput(sys.stderr)
P.REPORT_PROGRESS = True
sys.exit(D.drive(T.FakeBus(Now(), T.REST), T.CAL, D.Goals(), args.udp_port))
""",
}


def write_recording(path: pathlib.Path, samples) -> None:
    lines = ["# so101-angles v1", "# made up for simulator/test_menu.py"]
    lines += [stream_angles.format_sample(n, t, values) + " 0.000" for n, (t, values) in enumerate(samples)]
    path.write_text("\n".join(lines) + "\n")


class TemporaryDisk:
    def __init__(self, folder: pathlib.Path):
        self.image, self.place = folder / "disk.dmg", folder / "disk"

    def __enter__(self):
        self.place.mkdir()
        subprocess.run([
            "hdiutil", "create", "-size", "24m", "-fs", "APFS", "-volname", "so101 test", str(self.image), "-quiet",
        ], check=True)
        subprocess.run(
            ["hdiutil", "attach", str(self.image), "-nobrowse", "-mountpoint", str(self.place), "-quiet"],
            check=True,
        )
        return self

    def __exit__(self, *_):
        for _ in range(10):
            if subprocess.run(["hdiutil", "detach", str(self.place), "-quiet"]).returncode == 0: return
            time.sleep(0.5)
        subprocess.run(["hdiutil", "detach", str(self.place), "-force", "-quiet"])

    def trash(self) -> pathlib.Path:
        return self.place / ".Trashes" / str(os.getuid())

    def in_trash(self) -> list[str]:
        if not self.trash().exists(): return []
        return sorted(path.name for path in self.trash().iterdir() if path.name != ".DS_Store")


def wave_samples(seconds: float = 8.0):
    return test_play_on_arm.recording(test_play_on_arm.REST, seconds=seconds, come_back=True)


def make_folder(root: pathlib.Path, name: str, recordings: dict) -> pathlib.Path:
    folder = root / name
    (folder / "streamer" / "recordings").mkdir(parents=True)
    (folder / "states").mkdir()
    for script, body in STAND_IN_SCRIPTS.items():
        target = folder / "streamer" / script
        target.write_text(f"#!{sys.executable}\n" + body.format(streamer=str(STREAMER)))
        target.chmod(0o755)
    for age, (recording, samples) in enumerate(reversed(list(recordings.items()))):
        path = folder / "streamer" / "recordings" / f"{recording}.txt"
        write_recording(path, samples)
        written = time.time() - 100 * (age + 1)
        os.utime(path, (written, written))
    return folder


def move_recordings_to_world(folder: pathlib.Path, world: str) -> None:
    (folder / "streamer" / "recordings").rename(folder / "scenes" / world / "recordings")


class Run:
    def __init__(self, folder, done, seconds):
        self.folder, self.seconds = folder, seconds
        self.out, self.err, self.code = done.stdout, done.stderr, done.returncode
        self.states = {}
        for file in (folder / "states").glob("*.txt"):
            self.states[file.stem] = dict(line.split("=", 1) for line in file.read_text().splitlines() if "=" in line)

    def __getitem__(self, name):
        return self.states[name]

    def recordings(self) -> list[str]:
        return sorted(p.stem for p in (self.folder / "streamer" / "recordings").glob("*.txt"))


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


ARM_IS_SENT_OFF_BY = (*(f"slide {joint} " for joint in JOINT_NAMES), "click-on Back to rest", "dragball ")
NOTHING_TO_WAIT_FOR_AFTER = (
    "wait-for chosen_moving 0", "wait-for source None", "wait-for motors_on 0", "click-on Reset",
    "click-on Do not save", "click-on SO-101", "dragball 0 0",
)
ARM_ON_SCREEN_STANDS = {"chosen_moving": "0", "motors_on": "0", "source": "None", "with_real_arm": "0"}
SECONDS_OF_A_WAIT_FOR_THE_ARM = 1


def looks_that_trust_a_fixed_wait(steps: list[str], states: dict) -> list[str]:
    found, sent_off_by, longest_wait = [], "", 0
    for step in steps:
        verb, _, rest = step.partition(" ")
        if step.startswith(NOTHING_TO_WAIT_FOR_AFTER): sent_off_by = ""
        elif step.startswith(ARM_IS_SENT_OFF_BY): sent_off_by, longest_wait = step, 0
        elif verb == "wait": longest_wait = max(longest_wait, float(rest))
        elif verb == "state" and sent_off_by and longest_wait >= SECONDS_OF_A_WAIT_FOR_THE_ARM:
            if ARM_ON_SCREEN_STANDS.items() <= states.get(rest, {}).items():
                found.append(f"'state {rest}' comes a fixed 'wait {longest_wait:g}' after '{sent_off_by}'")
    return found


STARTS_AN_ARM_SCRIPT = ("click-on Follow live arm", "click-on Record by hand", "click-on Switch the motors on", "--play", "--live")
ANSWERS_OF_AN_ARM_SCRIPT = (
    "wait-for arm_script_sends 1", "wait-for have_ranges 1", "wait-for rec_live 1", "wait-for play_total ",
    "wait-for supply_now ",
)
ENDS_AN_ARM_SCRIPT = ("wait-for source None", "wait-for motors_on 0", "click-on Stop", "click-on Cancel")
LONGEST_WAIT_FOR_AN_UNANSWERED_SCRIPT = 1


def waits_that_trust_an_arm_script_to_be_quick(steps: list[str], states: dict) -> list[str]:
    found, started_by, waited = [], "", 0.0
    for step in steps:
        verb, _, rest = step.partition(" ")
        if step.startswith(STARTS_AN_ARM_SCRIPT): started_by, waited = step, 0.0
        elif step.startswith(ANSWERS_OF_AN_ARM_SCRIPT) and not step.partition("wait-for ")[2].split()[1] == "0": started_by = ""
        elif verb == "wait": waited += float(rest)
        elif started_by and (verb == "state" or step.startswith(ENDS_AN_ARM_SCRIPT)):
            was_refused = verb == "state" and states.get(rest, {}).get("source") == "None"
            if waited >= LONGEST_WAIT_FOR_AN_UNANSWERED_SCRIPT and not was_refused:
                found.append(f"'{step}' comes a fixed wait of {waited:g} s after '{started_by}'")
            if verb != "state" or was_refused or found: started_by = ""
    return found


def simulate(folder: pathlib.Path, port: int, steps: list[str], args=(), timeout: float = 120, environment: dict = {}) -> Run:
    script = []
    for step in steps:
        verb, _, rest = step.partition(" ")
        if verb == "state":
            step = f"state {folder / 'states' / (rest + '.txt')}"
        elif verb == "shot":
            step = f"shot {folder / (rest + '.png')}"
        script.append(step)
    command = [
        str(SIMULATOR), "--port", str(port), "--streamer", str(folder / "streamer"),
        "--screenshots", str(folder / "shots"), "--videos", str(folder / "videos"),
    ]
    if script:
        command += ["--do", "; ".join(script)]
    started = time.perf_counter()
    done = subprocess.run(command + [str(a) for a in args], capture_output=True, text=True, timeout=timeout, env={**os.environ, **environment})
    run = Run(folder, done, time.perf_counter() - started)
    not_home = folder / "streamer" / "not home in time.txt"
    if not_home.exists(): raise AssertionError(f"the pretend arm did not come back to rest: {not_home.read_text()}")
    trusting = looks_that_trust_a_fixed_wait(steps, run.states)
    if trusting:
        raise AssertionError(
            f"{'; '.join(trusting)}. With late pictures the arm would not be there yet. Wait for it with "
            "*WAIT_UNTIL_ARM_ARRIVES from menu_steps.py, and after that as long as you like."
        )
    begun_by_itself = [each for each in args if each in ("--play", "--live")]
    hasty = waits_that_trust_an_arm_script_to_be_quick([*begun_by_itself, *steps], run.states)
    if hasty and run.code == 0:
        raise AssertionError(
            f"{'; '.join(hasty)}. On a busy computer the arm's script takes longer to begin. Wait for it with "
            "WAIT_FOR_ARM_SCRIPT or WAIT_FOR_ARM_SLIDERS from menu_steps.py, and after that as long as you like."
        )
    return run


class Checks:
    def __init__(self, scenario: str):
        self.scenario, self.results = scenario, []

    def __call__(self, what: str, ok: bool, seen="") -> bool:
        self.results.append((what, bool(ok), str(seen)))
        return bool(ok)

    def equal(self, what: str, got, wanted) -> bool:
        return self(what, got == wanted, got)

    def near(self, what: str, got: float, wanted: float, within: float) -> bool:
        return self(what, abs(got - wanted) <= within, f"{got:.4g}, wanted {wanted:.4g} within {within:g}")

    def ran_clean(self, run: Run) -> None:
        self(
            "the simulator finished without a failed step",
            run.code == 0,
            f"exit {run.code}: {run.err.strip()[-300:]}",
        )


def rest_of_pretend_servos() -> list[float]:
    return play_on_arm.to_angles(test_play_on_arm.REST, test_play_on_arm.CAL)


STL_HEADER_BYTES, STL_BYTES_PER_TRIANGLE = 84, 50


def write_stl(path: pathlib.Path, triangles, count=None, times=1) -> None:
    head = (
        b"made by test_menu.py".ljust(STL_HEADER_BYTES - 4)
        + struct.pack("<I", len(triangles) * times if count is None else count)
    )
    path.write_bytes(
        head
        + times * b"".join(
            struct.pack("<12fH", 0, 0, 0, *(v for corner in triangle for v in corner), 0)
            for triangle in triangles
        )
    )


def chosen_scenarios(scenarios) -> list:
    if not SIMULATOR.exists():
        sys.exit(
            f"No simulator at {SIMULATOR}. Build it first: cmake -S simulator -B simulator/build && cmake --build "
            "simulator/build"
        )
    words = [word for word in sys.argv[1:] if not word.startswith("-")]
    wanted = [s for s in scenarios if not words or any(word in s.__name__ for word in words)]
    if not wanted:
        sys.exit("No scenario of that name. They are: " + ", ".join(s.__name__ for s in scenarios))
    return wanted


def only_alone_or_only_shared(wanted: list, alone: tuple) -> list:
    if "--alone" in sys.argv or "--shared" in sys.argv:
        wanted = [s for s in wanted if (s in alone) == ("--alone" in sys.argv)]
    if not wanted:
        sys.exit(
            "None of these scenarios "
            + ("needs the Mac to itself." if "--alone" in sys.argv else "can share the Mac: they need --alone.")
        )
    return wanted


def run_scenario(scenario, root: pathlib.Path) -> Checks:
    checks = Checks(scenario.__name__)
    try:
        scenario(checks, root, free_port())
    except (Exception, SystemExit):
        raised = traceback.format_exc().strip().split("\n")
        checks("the scenario ran to its end", False, f"{raised[-1]} | {raised[-3].strip()}")
    return checks


def print_results(checks: Checks, took: str = "") -> int:
    failed = sum(not ok for _, ok, _ in checks.results)
    print(
        f"\n{checks.scenario}: {len(checks.results) - failed} of {len(checks.results)} checks passed{took}",
        flush=True,
    )
    for what, ok, seen in checks.results:
        if not ok or "-v" in sys.argv:
            print(f"  {'ok  ' if ok else 'FAIL'}  {what}" + (f"\n        saw: {seen}" if seen and not ok else ""))
    return failed


def wait_until_nothing_uses(root: pathlib.Path) -> None:
    deadline = time.time() + 45
    while time.time() < deadline:
        listed = subprocess.run(["ps", "-axo", "command"], capture_output=True, text=True).stdout
        if str(root) not in listed:
            break
        time.sleep(1)


def run_in_turns(turns: list, suite: str) -> int:
    root = pathlib.Path(tempfile.mkdtemp(prefix=f"so101-{suite}-test-"))
    started = time.perf_counter()
    print(
        f"Running {sum(map(len, turns))} scenarios, up to four at a time"
        + (". Leave their windows alone." if "--show" in sys.argv else ", with no windows.")
    )
    finished = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        for turn in turns: finished += pool.map(lambda scenario: run_scenario(scenario, root), turn)

    failed = sum(print_results(checks) for checks in finished)
    total = sum(len(checks.results) for checks in finished)
    wait_until_nothing_uses(root)
    took = lambda: f"{time.perf_counter() - started:.0f} s"
    if failed:
        print(f"\n{failed} of {total} checks FAILED in {took()}. What each scenario wrote is kept in {root}")
        return 1
    shutil.rmtree(root, ignore_errors=True)
    print(f"\nAll {total} {suite} checks passed in {took()}.")
    return 0


@contextlib.contextmanager
def streaming(port, values, until: pathlib.Path | None = None):
    over = threading.Event()

    def send():
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            for seq in itertools.count():
                if over.wait(0.01) or (until and until.exists()):
                    return
                sock.sendto(stream_angles.format_sample(seq, time.time(), values).encode(), ("127.0.0.1", port))

    thread = threading.Thread(target=send)
    thread.start()
    try:
        yield
    finally:
        over.set()
        thread.join()
