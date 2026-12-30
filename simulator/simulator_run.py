import concurrent.futures
import os
import pathlib
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time
import traceback

HERE = pathlib.Path(__file__).resolve().parent
STREAMER = HERE.parent / "streamer"
SIMULATOR = HERE / "build" / "simulator"
sys.path.insert(0, str(STREAMER))
import play_on_arm  # noqa: E402
import stream_angles  # noqa: E402
import test_play_on_arm  # noqa: E402

REST = play_on_arm.to_angles(play_on_arm.rest_pose(test_play_on_arm.CAL), test_play_on_arm.CAL)
PAN, LIFT, ELBOW, WRIST, ROLL, GRIPPER = range(6)
STUDIO = ["--style", "studio"]
if "--show" not in sys.argv:
    os.environ["SO101_HIDDEN"] = "1"  # no window, so nothing takes the keyboard from whoever is working
STAND_INS = {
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
sys.stdout, sys.stderr = P.Quiet(sys.stdout), P.Quiet(sys.stderr)
P.LIVE = True
P.RECORDINGS = pathlib.Path(__file__).resolve().parent / "recordings"
samples = load_session(P.recording_file(args.session))
print("Recording: " + args.session)
sys.exit(P.play(SaggingBus(Now(), T.REST), T.CAL, samples, 1, args.udp_port, args.from_anywhere))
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
sys.stdout, sys.stderr = D.Quiet(sys.stdout), D.Quiet(sys.stderr)
P.LIVE = True
sys.exit(D.drive(T.FakeBus(Now(), T.REST), T.CAL, D.Goals(), args.udp_port))
""",
}


def write_recording(path: pathlib.Path, samples) -> None:
    lines = ["# so101-angles v1", "# made up for simulator/test_menu.py"]
    lines += [stream_angles.format_sample(n, t, values) + " 0.000" for n, (t, values) in enumerate(samples)]
    path.write_text("\n".join(lines) + "\n")


class OwnDisk:
    """A small disk in a file, so that what is moved to the Trash goes to that of this disk."""

    def __init__(self, folder: pathlib.Path):
        self.image, self.place = folder / "disk.dmg", folder / "disk"

    def __enter__(self):
        self.place.mkdir()
        subprocess.run(["hdiutil", "create", "-size", "24m", "-fs", "APFS", "-volname", "so101 test", str(self.image), "-quiet"], check=True)
        subprocess.run(["hdiutil", "attach", str(self.image), "-nobrowse", "-mountpoint", str(self.place), "-quiet"], check=True)
        return self

    def __exit__(self, *_):
        for _ in range(10):
            if subprocess.run(["hdiutil", "detach", str(self.place), "-quiet"]).returncode == 0: return
            time.sleep(0.5)
        subprocess.run(["hdiutil", "detach", str(self.place), "-force", "-quiet"])

    def trash(self) -> pathlib.Path:
        return self.place / ".Trashes" / str(os.getuid())

    def in_trash(self) -> list[str]:
        return sorted(path.name for path in self.trash().iterdir() if path.name != ".DS_Store") if self.trash().exists() else []


def wave(seconds: float = 8.0):
    """A recording that leaves rest, moves every joint and comes back: what the tests play."""
    return test_play_on_arm.recording(test_play_on_arm.REST, seconds=seconds, come_back=True)


def make_folder(root: pathlib.Path, name: str, recordings: dict) -> pathlib.Path:
    """A scenario's folder: stand-in scripts and its own recordings, oldest first in `recordings`."""
    folder = root / name
    (folder / "streamer" / "recordings").mkdir(parents=True)
    (folder / "states").mkdir()
    for script, body in STAND_INS.items():
        target = folder / "streamer" / script
        target.write_text(f"#!{sys.executable}\n" + body.format(streamer=str(STREAMER)))
        target.chmod(0o755)
    for age, (recording, samples) in enumerate(reversed(list(recordings.items()))):
        path = folder / "streamer" / "recordings" / f"{recording}.txt"
        write_recording(path, samples)
        written = time.time() - 100 * (age + 1)
        os.utime(path, (written, written))
    return folder


def give_recordings_to(folder: pathlib.Path, world: str) -> None:
    """A world that is saved has its recordings in its own folder."""
    (folder / "streamer" / "recordings").rename(folder / "scenes" / world / "recordings")


class Run:
    def __init__(self, folder, done, seconds):
        self.folder, self.out, self.err, self.code, self.seconds = folder, done.stdout, done.stderr, done.returncode, seconds
        self.states = {}
        for file in (folder / "states").glob("*.txt"):
            self.states[file.stem] = dict(line.split("=", 1) for line in file.read_text().splitlines() if "=" in line)

    def __getitem__(self, name):
        return self.states[name]

    def recordings(self) -> list[str]:
        return sorted(p.stem for p in (self.folder / "streamer" / "recordings").glob("*.txt"))


def free_port() -> int:
    """A UDP port that nobody listens on, so that tests can run side by side."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def simulate(folder: pathlib.Path, port: int, steps: list[str], args=(), timeout: float = 120) -> Run:
    """Run the simulator through `steps`. "state NAME" and "shot NAME" are given this folder's paths."""
    script = []
    for step in steps:
        verb, _, rest = step.partition(" ")
        if verb == "state":
            step = f"state {folder / 'states' / (rest + '.txt')}"
        elif verb == "shot":
            step = f"shot {folder / (rest + '.png')}"
        script.append(step)
    command = [str(SIMULATOR), "--port", str(port), "--streamer", str(folder / "streamer"), "--screenshots", str(folder / "shots"),
               "--videos", str(folder / "videos")]
    if script:
        command += ["--do", "; ".join(script)]
    started = time.perf_counter()
    done = subprocess.run(command + [str(a) for a in args], capture_output=True, text=True, timeout=timeout)
    return Run(folder, done, time.perf_counter() - started)


class Checks:
    """The checks one scenario makes: each is a name, whether it held, and what was seen."""

    def __init__(self, scenario: str):
        self.scenario, self.results = scenario, []

    def __call__(self, what: str, ok: bool, seen="") -> bool:
        self.results.append((what, bool(ok), str(seen)))
        return bool(ok)

    def near(self, what: str, got: float, wanted: float, within: float) -> bool:
        return self(what, abs(got - wanted) <= within, f"{got:.4g}, wanted {wanted:.4g} within {within:g}")

    def ran_clean(self, run: Run) -> None:
        self("the simulator finished without a failed step", run.code == 0, f"exit {run.code}: {run.err.strip()[-300:]}")


def A_rest_of_servos() -> list[float]:
    """Where the simulated servos rest, in a sample's units (a few ticks from the pretend arm's rest)."""
    return play_on_arm.to_angles(test_play_on_arm.REST, test_play_on_arm.CAL)


def write_stl(path: pathlib.Path, triangles, count=None, times=1) -> None:
    """A binary STL file, with all of the triangles in it `times` over. It may say that it has another number of them than it has."""
    head = b"made by test_menu.py".ljust(80) + struct.pack("<I", len(triangles) * times if count is None else count)
    path.write_bytes(head + times * b"".join(struct.pack("<12fH", 0, 0, 0, *(v for corner in triangle for v in corner), 0) for triangle in triangles))


def named_in_the_command(scenarios) -> list:
    """Those whose names contain a word of the command line, or all."""
    if not SIMULATOR.exists():
        sys.exit(f"No simulator at {SIMULATOR}. Build it first: cmake -S simulator -B simulator/build && cmake --build simulator/build")
    words = [word for word in sys.argv[1:] if not word.startswith("-")]
    wanted = [s for s in scenarios if not words or any(word in s.__name__ for word in words)]
    if not wanted:
        sys.exit("No scenario of that name. They are: " + ", ".join(s.__name__ for s in scenarios))
    return wanted


def for_this_turn(wanted: list, alone: tuple) -> list:
    """With --alone those that need the Mac to themselves, with --shared the others: see tests/turn.sh. Without either all of them."""
    if "--alone" in sys.argv or "--shared" in sys.argv:
        wanted = [s for s in wanted if (s in alone) == ("--alone" in sys.argv)]
    if not wanted:
        sys.exit("None of these scenarios " + ("needs the Mac to itself." if "--alone" in sys.argv else "can share the Mac: they need --alone."))
    return wanted


def run_in_turns(turns: list, suite: str) -> int:
    """Runs the scenarios of each turn, up to four at a time, and says what each of them found."""
    root = pathlib.Path(tempfile.mkdtemp(prefix=f"so101-{suite}-test-"))
    started = time.perf_counter()

    def run(scenario):
        checks = Checks(scenario.__name__)
        try:
            scenario(checks, root, free_port())
        except (Exception, SystemExit):
            checks("the scenario ran to its end", False, traceback.format_exc().strip().split("\n")[-1] + " | " + traceback.format_exc().strip().split("\n")[-3].strip())
        return checks

    print(f"Running {sum(map(len, turns))} scenarios, up to four at a time" + (". Leave their windows alone." if "--show" in sys.argv else ", with no windows."))
    finished = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        for turn in turns: finished += pool.map(run, turn)

    failed = total = 0
    for checks in finished:
        bad = [r for r in checks.results if not r[1]]
        total += len(checks.results)
        failed += len(bad)
        print(f"\n{checks.scenario}: {len(checks.results) - len(bad)} of {len(checks.results)} checks passed")
        for what, ok, seen in checks.results:
            if not ok or "-v" in sys.argv:
                print(f"  {'ok  ' if ok else 'FAIL'}  {what}" + (f"\n        saw: {seen}" if seen and not ok else ""))

    deadline = time.time() + 45
    while time.time() < deadline:
        listed = subprocess.run(["ps", "-axo", "command"], capture_output=True, text=True).stdout
        if str(root) not in listed:
            break
        time.sleep(1)
    if failed:
        print(f"\n{failed} of {total} checks FAILED in {time.perf_counter() - started:.0f} s. What each scenario wrote is kept in {root}")
        return 1
    shutil.rmtree(root, ignore_errors=True)
    print(f"\nAll {total} {suite} checks passed in {time.perf_counter() - started:.0f} s.")
    return 0
