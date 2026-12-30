#!/usr/bin/env python3
"""Check the simulator's menu from end to end. Needs no arm; takes about three and a half minutes.

    python simulator/test_menu.py            # everything
    python simulator/test_menu.py playback   # only the scenarios whose name contains "playback"
    python simulator/test_menu.py --show     # with the windows on screen
    python simulator/test_menu.py -v         # list every check, not only the ones that fail

Each scenario starts the real simulator with `--do`, a list of steps that work
the menu by its labels ("click-on Play", "slide Elbow 0.3", "key space"), and
has it write what the menu shows and holds to a file at chosen moments
("state NAME"). The checks are made on those files, on what the simulator
prints, and on the files it leaves behind.

Nothing here touches the real arm or the project's own recordings. Every
scenario gets a folder of its own, holding recordings made up for it and
stand-ins for the scripts in streamer/. The stand-ins run the real code of
those scripts (the recorder, the replay, play() and drive()) against pretend
servos, so the motors' side of the menu is exercised too.

The simulators run without a window to see, so you can go on working. With --show
their windows open and close as they run; leave them alone then.
"""

import colorsys
import concurrent.futures
import contextlib
import itertools
import math
import os
import pathlib
import re
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import traceback
import zlib

HERE = pathlib.Path(__file__).resolve().parent
STREAMER = HERE.parent / "streamer"
SIMULATOR = HERE / "build" / "simulator"
sys.path.insert(0, str(STREAMER))
import play_on_arm as P  # noqa: E402
import stream_angles as A  # noqa: E402
import test_play_on_arm as T  # noqa: E402

REST = P.to_angles(P.rest_pose(T.CAL), T.CAL)
PAN, LIFT, ELBOW, WRIST, ROLL, GRIPPER = range(6)
STYLES = "Traced|Studio"
LIGHTS = "Studio|Daylight|Desk lamp"
GRID = "10 cm grid (G)"
# What each page of the menu holds when nothing is going on, and what stands in the sections of an arm's Properties.
SERVOS = "Shoulder pan|Shoulder lift|Elbow|Wrist flex|Wrist roll|Gripper"
ARM = "Hold still|Sliders|Recording|" + SERVOS + "|Grab a thing|Back to rest|Wrist view (5)"
RECORDING_GIVEN = "Hold still|Sliders|Recording|RECORDINGS|Loop|Grab a thing|Back to rest|Wrist view (5)"
REAL_ARM = "Follow live arm|Record by hand|Move the real arm"
WITH_A_RECORDING = "Replay|Run again|Save as video|Rename|Delete recording"
NO_RECORDINGS = "Recordings of this world|" + WITH_A_RECORDING
SECTIONS = ("Touches", "Move", "Appearance", "Opening", "Weight", "Transform", "Real arm", "Recordings of this world", "Lamp")
VIEW = "View|Camera|Home (1)|Front (2)|Side (3)|Top (4)|Wrist (5)|Style|" + STYLES + "|Light|" + LIGHTS + "|Save|Picture (P)|Video (V)|Show touches"
PHYSICS_BAR = "Reset|Play physics|Physics|Speed|Gravity like on|Record the world"
RAIL = "Home|Toolbox|World|View|Keys|Hide menu"
HOME = PHYSICS_BAR + "|Select|Move|Scale|Rotate|+ Box|Undo|Save|Explorer|Workspace|SO-101|table|Properties|" + NO_RECORDINGS
READ = "wait-for scene_busy 0 20"  # files are read and written beside the window
SCENE_NAME, PART_NAME, SEARCH, TOOLBOX_SEARCH = "focus 200", "focus 201", "focus 202", "focus 203"  # the text boxes
PICK_ARM = ["click-on View", "click-on Home", "click-on Workspace", "click-on SO-101"]  # From any page: a click on the one that is open hides the menu, and one on a robot that is picked opens it.
OPEN_REAL_ARM = [*PICK_ARM, "click-on Real arm", "wait 0.1"]
SWITCH_ON = [*OPEN_REAL_ARM, "tick Move the real arm", "slide Elbow 0.45", "wait 0.1", "click-on Switch the motors on", "wait 0.2"]
BOX = ["click-on + Box", "key enter"]


def menu_width(window: int = 1280) -> int:
    """How much of a window that many points wide the menu takes, with its rail."""
    return 72 + min(358, max(300, window // 2 - 72))


LOOKED_AT = (0.07, 0.0, 0.12)
# The simulator starts in the traced style, and so do the scenarios about what one sees at the start. The others use Studio: they run four at
# a time on one graphics chip. The traced view has tests of its own, in test_traced.py.
STUDIO = ["--style", "studio"]
THERE = "wait-for gliding 0 3"  # the camera takes half a second to a view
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
    lines += [A.format_sample(n, t, values) + " 0.000" for n, (t, values) in enumerate(samples)]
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
    return T.recording(T.REST, seconds=seconds, come_back=True)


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


def numbers(state: dict, key: str) -> list[float]:
    return [float(word) for word in state[key].split()]


def number(state: dict, key: str) -> float:
    return float(state[key])


def between(before: dict, after: dict, key: str = "time") -> float:
    """How far a number got from one state to the next. A busy Mac takes the steps later than asked, never sooner, so what is said about a speed
    is held against the time that passed and not against the one the steps ask for."""
    return number(after, key) - number(before, key)


def controls(state: dict) -> list[str]:
    return state["controls"].split("|") if state["controls"] else []


class TextNow:
    """Something written on screen: what it says, and the part of the window it takes, in points."""

    def __init__(self, text: str):
        left, top, right, bottom, self.words = text.split(" ", 4)
        self.left, self.top, self.right, self.bottom = float(left), float(top), float(right), float(bottom)

    def __repr__(self): return f"{self.words!r} at {self.left:.0f}..{self.right:.0f}, {self.top:.0f}..{self.bottom:.0f}"

    def touches(self, other) -> bool:
        return min(self.right, other.right) - max(self.left, other.left) > 0.5 and min(self.bottom, other.bottom) - max(self.top, other.top) > 0.5


def texts(state: dict) -> list:
    """What is written in the menu and its rail. Over the 3D view the words have shadows, which are texts as well."""
    beside = number(state, "view_width") if state["menu_open"] == "1" else numbers(state, "window")[0] - 72
    return [text for text in (TextNow(words) for words in state["texts"].split("|") if words) if text.left >= beside]


def says(state: dict, words: str) -> bool:
    return any(text.words == words for text in texts(state))


def is_tidy(c, what: str, state: dict) -> None:
    """No text runs into another one or out of the window."""
    written, (wide, high) = texts(state), numbers(state, "window")
    touching = [(a, b) for i, a in enumerate(written) for b in written[i + 1:] if a.touches(b)]
    c(f"{what}: no text touches another", len(written) > 5 and not touching, touching[:3])
    outside = [text for text in written if text.right > wide - 1 or text.bottom > high]
    c(f"{what}: ... or runs out of the window", not outside, outside[:3])


def menu(page: str = "") -> str:
    """What there is to press with a page of the menu open: what is on the page, then the rail of icons beside it."""
    return page + "|" + RAIL if page else RAIL


def stop_words(state: dict) -> list[str]:
    """The buttons that stop something."""
    return [label for label in controls(state) if label.startswith("Stop")]


def in_section(state: dict, name: str) -> list[str]:
    """What there is to press in one section of what is picked. Nothing if the section is folded, or not there."""
    shown = controls(state)
    shown = shown[shown.index("Properties") + 1:]
    shown = shown[:shown.index("Home")]  # the rail
    if name not in shown: return []
    return list(itertools.takewhile(lambda label: label not in SECTIONS, shown[shown.index(name) + 1:]))


def says_in_view(state: dict, words: str) -> bool:
    return any(TextNow(text).words == words for text in state["texts"].split("|") if text)


def plays(name: str) -> list[str]:
    """Gives a recording to the arm that is picked."""
    return ["click-on Recording", f"click-on {name}", "wait 0.1"]


def plays_on_arm(name: str = "wave", again: bool = False) -> list[str]:
    """Plays a recording on the (pretend) real arm. The section with the box is folded at first, and stays open from then on."""
    return [*(PICK_ARM if again else OPEN_REAL_ARM), "tick Move the real arm", *plays(name), "click-on Play physics", "click-on Switch the motors on and play"]


def degrees(radians: float) -> float:
    return math.degrees(radians)


def png_size(path: pathlib.Path) -> tuple[int, int]:
    data = path.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n" and data[12:16] == b"IHDR", f"{path} is not a PNG"
    return struct.unpack(">II", data[16:24])


def png_pixels(path: pathlib.Path) -> tuple[int, int, list[bytes]]:
    """A picture the simulator saved, as its width, its height and its rows of RGB bytes, top row first."""
    data = path.read_bytes()
    width, height = png_size(path)
    packed, at = b"", 8
    while at < len(data):
        (length,), kind = struct.unpack(">I", data[at:at + 4]), data[at + 4:at + 8]
        if kind == b"IDAT":
            packed += data[at + 8:at + 8 + length]
        at += 12 + length
    raw = zlib.decompress(packed)
    row = 1 + 3 * width
    assert len(raw) == row * height and all(raw[y * row] == 0 for y in range(height)), f"{path} is not a plain RGB picture"
    return width, height, [raw[y * row + 1:(y + 1) * row] for y in range(height)]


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


VIEWS = {"home": (-55, 17, 125), "front": (0, 12, 180), "side": (-90, 12, 90), "top": (-90, 89, 90)}  # azimuth, elevation, heading


def looks_from(c, state, view, what):
    azimuth, elevation, heading = VIEWS[view]
    a, e = math.radians(azimuth), math.radians(elevation)
    eye = [LOOKED_AT[0] + math.cos(e) * math.cos(a), LOOKED_AT[1] + math.cos(e) * math.sin(a), LOOKED_AT[2] + math.sin(e)]
    got = numbers(state, "eye")
    c(f"{what}: the camera is a metre from the arm, where that view puts it",
      max(abs(g - w) for g, w in zip(got, eye)) < 1e-6, f"eye {got}, wanted {[round(v, 4) for v in eye]}")
    turned = (number(state, "heading_deg") - heading + 180) % 360 - 180
    c(f"{what}: it faces the arm", abs(turned) < 1e-6 and abs(number(state, "pitch_deg") + elevation) < 1e-6,
      f"heading {state['heading_deg']}, pitch {state['pitch_deg']}")


def circling(state) -> tuple[float, float, float]:
    """How far round the arm the camera is and how far above it, in degrees, and how far away."""
    x, y, z = (a - b for a, b in zip(numbers(state, "eye"), LOOKED_AT))
    return degrees(math.atan2(y, x)), degrees(math.atan2(z, math.hypot(x, y))), math.hypot(x, y, z)


def idle_views_pictures(c, root, port):
    """The menu's pages with nothing running; the fixed views; saving pictures; the frame log."""
    folder = make_folder(root, "idle", {"older": wave(4), "newer": wave(8)})
    log = folder / "frames.csv"
    run = simulate(folder, port, [
        "state idle",
        "key 2", THERE, "state front", "key 3", THERE, "state side", "key 4", THERE, "state top", "key 1", THERE, "state home",
        "click-on View", "state view_page", "click-on Front (2)", THERE, "state front_button", "click-on Top (4)", THERE, "state top_button",
        "click-on Side (3)", THERE, "state side_button", "click-on Home (1)", THERE, "state home_button",
        "key p", "wait 0.4", "state after_p",
        "key P", "wait 0.4", "state after_shift_p",
        "click-on Picture (P)", "wait 0.4", "state after_button",
        "click-on World", "state world_page", "click-on Keys", "state keys_page", *PICK_ARM, "wait 0.1", "state arm_picked", "click-on Real arm", "wait 0.1", "state real_arm_open",
        "shot whole", "wait 0.3", "click-on Workspace", "click-on View",
        *(step for n in (4, 3, 2, 5, 1) for step in (f"key keypad-{n}", THERE, f"state keypad_{n}")), "key 5", "wait 0.1", "state wrist",
        "key 4", THERE, "state before_r", "key r", "wait 0.8", "state after_r", "quit",
    ], ["--frame-log", log])
    c.ran_clean(run)
    idle = run["idle"]
    branch = subprocess.run(["git", "-C", str(HERE), "branch", "--show-current"], capture_output=True, text=True).stdout.strip()
    c("the title says which branch this is", idle["branch"] == (branch or f"{HERE.parent.name} (copy)"), idle["branch"])
    c("starts on the main page with nothing running", (idle["page"], idle["source"]) == ("Main", "None"), (idle["page"], idle["source"]))
    c("nothing is said to arrive or to be wrong", (idle["pinned"], idle["status_is_warning"]) == ("", "0"), (idle["pinned"], idle["status"]))
    c("the chip over the view says Idle", idle["following"] == "Idle", idle["following"])
    c("it opens on Home", idle["shown"] == "Home", idle["shown"])
    c("Home has exactly its controls, with the recordings of this world", idle["controls"] == menu(HOME.replace(NO_RECORDINGS, "Recordings of this world|newer|older|" + WITH_A_RECORDING)), idle["controls"])
    arm = run["arm_picked"]
    c("with the arm picked its Move section has exactly its controls", in_section(arm, "Move") == ARM.split("|"), in_section(arm, "Move"))
    c("... the section of the real arm is folded", in_section(arm, "Real arm") == [], in_section(arm, "Real arm"))
    c("... and has exactly its own once it is open", in_section(run["real_arm_open"], "Real arm") == REAL_ARM.split("|"), in_section(run["real_arm_open"], "Real arm"))
    c("... and the view's", run["view_page"]["controls"] == menu(PHYSICS_BAR + "|" + VIEW), run["view_page"]["controls"])
    c("... and the world's", run["world_page"]["controls"].startswith(PHYSICS_BAR + "|World|Save|New|Your worlds|"), run["world_page"]["controls"])
    c("the keys' page is only to be read, and closed", run["keys_page"]["controls"] == menu("Keys|Close"), run["keys_page"]["controls"])
    listed = [entry.split(":") for entry in idle["recordings"].split("|")]
    c("recordings are listed newest first", [name for name, _ in listed] == ["newer", "older"], idle["recordings"])
    c.near("the list knows how long the newer one lasts", float(listed[0][1]), 8 - 1 / 120, 0.02)
    c.near("... and the older one", float(listed[1][1]), 4 - 1 / 120, 0.02)
    c("the sliders, Play and Record leave the real arm alone until one ticks it",
      (idle["edit_real_arm"], idle["with_real_arm"], idle["record_real_arm"]) == ("0", "0", "0"),
      (idle["edit_real_arm"], idle["with_real_arm"], idle["record_real_arm"]))
    c("no ball is shown with nothing picked", idle["ik_shown"] == "0", idle["ik_shown"])

    for name, key in (("home", "1"), ("front", "2"), ("side", "3"), ("top", "4")):
        looks_from(c, run[name], name, key)
    for key, button in (("home", "home_button"), ("front", "front_button"), ("side", "side_button"), ("top", "top_button")):
        c(f"the {key} button does what its key does", run[key]["eye"] == run[button]["eye"] and run[key]["pitch_deg"] == run[button]["pitch_deg"],
          run[button]["eye"])
    for n, name in enumerate(("home", "front", "side", "top"), 1):
        c(f"{n} on the number pad does so too", run[f"keypad_{n}"]["eye"] == run[name]["eye"] and run[f"keypad_{n}"]["pitch_deg"] == run[name]["pitch_deg"], run[f"keypad_{n}"]["eye"])
    c("5 looks from the wrist, on the number pad too", (run["wrist"]["from_wrist"], run["keypad_5"]["from_wrist"]) == ("1", "1"), (run["wrist"]["from_wrist"], run["keypad_5"]["from_wrist"]))
    c("R does nothing without a new object", run["after_r"]["eye"] == run["before_r"]["eye"] == run["top"]["eye"] and run["after_r"]["shown"] == "View", (run["before_r"]["eye"], run["after_r"]["eye"]))
    listed_keys = [text.words for text in texts(run["keys_page"])]
    for key, what in (("1 to 5", "Home, front, side, top, wrist"), ("R", "Turn a thing before you put it down"), ("G", "10 cm grid on what is picked"), ("Esc", "Let go, or say no. It never")):
        c(f"the list of keys says what {key} does", key in listed_keys and listed_keys[listed_keys.index(key) + 1].startswith(what), listed_keys)
    c("... and nothing of quitting", not any(re.search(r"[Qq]uit", words) for words in listed_keys), listed_keys)
    c("the home view is where the camera started", run["home"]["eye"] == idle["eye"], run["home"]["eye"])

    width, height = (int(v) for v in idle["window"].split())
    whole = png_size(folder / "whole.png")
    scale = whole[0] // width
    c("a picture of the whole window is the window's size", whole == (width * scale, height * scale), whole)
    shots = sorted((folder / "shots").glob("*.png"))
    c("P, Shift-P and the button saved three pictures", len(shots) == 3, [p.name for p in shots])
    sizes = sorted(png_size(p) for p in shots)
    view = ((width - menu_width(width)) * scale, height * scale)
    c("two are of the 3D view alone and one is of the whole window", sizes == sorted([view, view, whole]), sizes)
    c("each picture is named by date and time", all(p.name.startswith("so101-20") for p in shots), [p.name for p in shots])
    for name in ("after_p", "after_shift_p", "after_button"):
        c(f"{name}: the picture's name shows over the view", run[name]["toast"].startswith("Saved screenshots/so101-"), run[name]["toast"])

    rows = [line.split(",") for line in log.read_text().splitlines()]
    c("the frame log has its seven columns", rows[0] == ["t_s", "frame_ms", "work_ms", "sample_seq", "sample_age_ms", "traced", "traced_width"], rows[0])
    frames = [[float(v) if v else None for v in row] for row in rows[1:]]
    drawn = int(run.out.split("Drew ")[1].split(" frames")[0])
    c("it has a line for every frame but the last", len(frames) == drawn - 1, f"{len(frames)} lines, {drawn} frames")
    c("its times go forwards", all(b[0] > a[0] for a, b in zip(frames, frames[1:])), "")
    c("a frame's start plus its length is the next frame's start",
      all(abs(a[0] + a[1] / 1000 - b[0]) < 2e-4 for a, b in zip(frames, frames[1:])), "")
    c("the program's own work is never longer than the frame", all(0 <= f[2] <= f[1] + 0.01 for f in frames),
      max(f[2] - f[1] for f in frames))
    c("no sample is logged when none arrived", all(f[3] is None and f[4] is None for f in frames), "")
    c("frame times are summed up on exit", "Frame time: median" in run.out and "95th percentile" in run.out, run.out[-300:])


def gliding(c, root, port):
    """The camera on its way from one view to another: half a second, round the arm, until somebody takes over."""
    folder = make_folder(root, "gliding", {"wave": wave(4)})
    run = simulate(folder, port, [
        "click-on View", "state start", "key 2", "state to_front", "wait 0.05", "state front", "key 3", "state to_side", THERE, "state side", "key 1", THERE,
        # what takes over does so where the camera is by then: half the way along
        "key 4", "wheel 300 300 1", "state scrolled", "wait 0.6", "state scrolled_later", "key 1", THERE,
        "key 3", "drag 300 300 400 300", "state dragging", "wait 1.5", "state dragged", "key 1", THERE,
        "key 2", "hold w 0.3", "wait 0.6", "state walked", "key 1", THERE,
        "key 4", "key 2", "state turned_off", THERE, "state then_front", "key 1", THERE,
        "key 4", "key 4", "wait 0.1", "state asked_twice",
        "click-on Front (2)", "state button_to_front", "quit",
    ], STUDIO)
    c.ran_clean(run)
    c("a view's key lets the camera go there, and does not put it there", run["to_front"]["gliding"] == "1" and run["start"]["gliding"] == "0", run["to_front"]["gliding"])
    # Looked at 0.25 and 0.55 s after the key. A busy Mac may be late with either, but that does not make it look longer than it is.
    c("it takes about half a second", run["front"]["gliding"] == "0", f"still on its way {number(run['front'], 'time') - number(run['start'], 'time') - 0.25:.2f} s after the key")
    looks_from(c, run["front"], "front", "it arrives")
    for name, first, last in (("to_front", -55, 0), ("to_side", 0, -90), ("button_to_front", -90, 0)):
        around, above, away = circling(run[name])
        c(f"{name}: a quarter of a second later it is on its way", min(first, last) + 5 < around < max(first, last) - 5, f"at {around:.0f} degrees, from {first} to {last}")
        c(f"{name}: ... round the arm and not through it", 0.98 < away < 1.02 and above > 11, f"{away:.3f} m away, {above:.0f} degrees up")
    c("the button glides as the key does", run["button_to_front"]["gliding"] == "1", run["button_to_front"]["gliding"])

    scrolled, later = run["scrolled"], run["scrolled_later"]
    c("scrolling over the view stops it where it is", scrolled["gliding"] == "0" and scrolled["eye"] == later["eye"] and scrolled["pitch_deg"] == later["pitch_deg"], later["eye"])
    c("... half the way up", 25 < circling(later)[1] < 80, f"{circling(later)[1]:.0f} degrees up")
    dragging, dragged = run["dragging"], run["dragged"]
    c("dragging takes over at once", dragging["gliding"] == "0" and dragging["eye"] == dragged["eye"] and -85 < circling(dragged)[0] < -60, dragged["eye"])
    turned = (number(dragged, "heading_deg") - circling(dragged)[0]) % 360 - 180  # from facing the arm, as it did on the way
    c.near("... and turns the view from where it looked by then, and nothing else does", turned, -100 * 0.2, 0.5)
    around, above, away = circling(run["walked"])
    c("a movement key takes over at once", run["walked"]["gliding"] == "0" and -50 < around < -5, f"at {around:.0f} degrees")
    c.near("... and walks from there, half a metre a second", away, 1 - 0.3 * 0.5, 0.06)
    # Had it gone up first it would be at 50 degrees by now, and had it begun again from home at 15.
    c("another view chosen on the way is gone to from there", run["turned_off"]["gliding"] == "1" and 22 < circling(run["turned_off"])[1] < 44, f"{circling(run['turned_off'])[1]:.0f} degrees up")
    looks_from(c, run["then_front"], "front", "... and arrived at")
    c("asking twice for the same view does not begin afresh", run["asked_twice"]["gliding"] == "0", run["asked_twice"]["gliding"])
    looks_from(c, run["asked_twice"], "top", "... it is there in the time of one")

    # Two keys within one frame, or from one to the next: the camera is asked to go back before it has moved at all.
    run = simulate(folder, port, ["wait 0.5", "key 1", "wait 0.8", "state end", "quit"], STUDIO + ["--press", "3"])
    c.ran_clean(run)
    looks_from(c, run["end"], "home", "sent away and back at once, it stays")

    # After a flick on a trackpad the wheel goes on turning for a second. It is not turned by somebody who wants to take over from a glide
    # that began only then; one that starts to turn during the glide is.
    run = simulate(folder, port, ["key 2", THERE, "wheel 300 200 -0.3 0.9", "key 3", "state old", THERE, "state old_there", "wait 1", "key 2", "wheel 300 200 -0.3 0.3", "state new", "wait 0.6", "state new_later", "quit"], STUDIO)
    c.ran_clean(run)
    old, new, later = run["old"], run["new"], run["new_later"]
    c("the rest of an earlier flick does not stop a glide", old["gliding"] == "1" and -85 < circling(old)[0] < -5, (old["gliding"], f"at {circling(old)[0]:.0f} degrees"))
    looks_from(c, run["old_there"], "side", "... it arrives")
    c("a flick that begins on the way does", new["gliding"] == "0" and new["eye"] == later["eye"], (new["gliding"], new["eye"], later["eye"]))
    c("... half the way along", -80 < circling(later)[0] < -10, f"at {circling(later)[0]:.0f} degrees")

    # In the crook of the arm, straight away from the middle would be through it.
    run = simulate(folder, port, ["wait 0.5", "key 2", "state leaving", THERE, "state gone", "quit"], STUDIO + ["--pose", 0, 0, 0, 0, 0, 0.3, "--camera", 0.18, 0.01, 0.18, 1, 0, 0.18, 38])
    c.ran_clean(run)
    around, above, _ = circling(run["leaving"])  # 5 and 29 degrees where it begins, and 0 and 12 where it is going
    c("from the crook of the arm the camera does not leave straight through it", run["leaving"]["gliding"] == "1" and not (-1 < around < 6 and 11 < above < 30), f"at {around:.0f} degrees, {above:.0f} up")
    looks_from(c, run["gone"], "front", "... and arrives all the same")


def camera_faster_with_shift(c, root, port):
    """Shift, either one, doubles how fast the keys move the camera, at once when it goes down and until it comes up. It does nothing by itself or while one types."""
    folder = make_folder(root, "shift", {})
    timed = lambda name, seconds=0.8: [f"state {name}", f"wait {seconds}", f"state {name}_end"]
    run = simulate(folder, port, [
        "wait 0.3", *(step for key in ("d", "a", "right", "left") for step in (f"hold {key} 7", "wait 0.2", *timed(f"{key}_before"), f"hold {'shift' if key in 'da' else 'right-shift'} 2", *timed(f"{key}_with"), "wait 1.2", *timed(f"{key}_after"), "wait 2")),
        "hold shift 2", "wait 0.2", *timed("alone"), "key P", "wait 1.5",
        "hold shift 3", "click-on World", SCENE_NAME, "wait 0.1", "hold d 2", "wait 0.1", *timed("typing"), "click-on Keys", "wait 0.1", "state keys", "quit"], STUDIO)
    c.ran_clean(run)
    def speed(name):
        start, end = run[name], run[name + "_end"]
        return math.dist(numbers(start, "eye"), numbers(end, "eye")) / between(start, end)
    for key in ("d", "a", "right", "left"):
        c.near(f"{key}: the camera moves half a metre a second", speed(f"{key}_before"), 0.5, 0.04)
        c.near(f"{key}: with Shift held, a metre", speed(f"{key}_with"), 1.0, 0.08)
        c.near(f"{key}: ... and half a metre again after that", speed(f"{key}_after"), 0.5, 0.04)
    c("Shift alone moves nothing", speed("alone") == 0, speed("alone"))
    (wide, high), shots = numbers(run["alone"], "window"), [png_size(p) for p in (folder / "shots").glob("*.png")]
    c("Shift P still saves the whole window", len(shots) == 1 and shots[0][0] / shots[0][1] == wide / high, shots)
    c("while a name is typed nothing moves the camera", run["typing"]["editing"] == "1" and speed("typing") == 0, speed("typing"))
    c("the Keys page tells of it", says(run["keys"], "W A S D") and says(run["keys"], "Move the camera, faster with Shift"), texts(run["keys"]))
    is_tidy(c, "the Keys page", run["keys"])


def links(state: dict, key: str = "arm_pose") -> dict:
    """Where every link of the arm is at that pose, worked out without the simulator."""
    import check_fk
    *turns, gripper = numbers(state, key)
    return check_fk.expected([degrees(turn) for turn in turns] + [gripper])


def on_gripper(state: dict, traced: str = "") -> list:
    """The camera in the axes of gripper_link: its place in metres, the way it looks, and up in its picture. With "traced_", that of the
    traced picture, on the gripper as that picture has it."""
    import numpy as np
    eye, gripper = Eye(state, traced), links(state, "traced_joints" if traced else "arm_pose")["gripper_link"]
    return [gripper[:3, :3].T @ (np.array(eye.at) / 100 - gripper[:3, 3])] + [gripper[:3, :3].T @ np.array(way) for way in (eye.forward, eye.up)]


def wrist_view(c, root, port):
    """The camera on the wrist: where the arm has it, what it sees, and what leads back to the free view."""
    import numpy as np
    import check_fk

    def is_on_wrist(state, what):
        at, ahead, up = on_gripper(state)
        first = on_gripper(poses["reaching"])
        c(f"{what}: the picture is from the wrist", state["from_wrist"] == "1", state["from_wrist"])
        c(f"{what}: the camera sits where it sat on the gripper, and is turned as it was", max(np.abs(a - b).max() for a, b in zip((at, ahead, up), first)) < 1e-6, (at.round(6), ahead.round(6), up.round(6)))
        tips = np.array([-0.0079, -0.000218121, -0.0981274])  # gripper_frame_link in gripper_link, from the arm's description
        c(f"{what}: it looks at the point between the fingertips", np.linalg.norm(np.cross(tips - at, ahead)) < 1e-4 and (tips - at) @ ahead > 0.05, (tips - at).round(6))  # within a tenth of a millimetre

    def is_free(state, what, like=None):
        c(f"{what}: the picture is from the free view, and upright", state["from_wrist"] == "0" and abs(number(state, "roll_deg")) < 1e-9, (state["from_wrist"], state["roll_deg"]))
        if like: c(f"{what}: ... from where it was", close_to(numbers(state, "eye"), numbers(like, "eye")) and abs(number(state, "pitch_deg") - number(like, "pitch_deg")) < 1e-6, (state["eye"], like["eye"]))

    folder = make_folder(root, "wrist", {"wave": wave(8)})
    shapes = {"reaching": "0 0 0 70 0 0.35", "rolled": "0 0 0 70 45 0.35", "folded": "10 -60 70 60 90 0.1", "aside": "-60 20 -30 20 -120 0.2"}
    run = simulate(folder, port, [
        "click-on View", "drag 300 300 400 330", "wait 1.4", "state free", "key 5", *(step for name, pose in shapes.items() for step in (f"pose {pose}", f"state {name}")),
        # What leads back.
        "drag 300 300 300 300", "wait 1.4", "state clicked", "drag 300 300 360 300", "wait 1.4", "state dragged", "click-on Wrist (5)", "state button", "shot button", "hold w 0.3", "wait 0.5", "state walked",
        "key 5", "key 2", THERE, "state front", "key 5", "click-on Top (4)", THERE, "state top", "key 1", THERE, "state home",
        # A scene saved from the wrist, and opened from there.
        "drag 300 300 380 280", "wait 1.4", "state before_saving", "key 5", *save_as("from the wrist"), "state saved", "key 1", THERE, "key 5", *open_world("from the wrist"), THERE, "state opened",
        # What moves the arm moves the camera.
        "key 5", *PICK_ARM, *plays("wave"), "untick Physics", "key space", "wait 1", *(f"state playing{n}" for n in range(5)), "key space", "click-on Reset",
        "click-on Sliders", "wait 0.2", "state sliders", "slide Wrist roll 0.8", "slide Elbow 0.6", "wait 0.3", "state sliding", "wait 1", "state slid", "key 1", THERE, "state ball_again",
        "quit"], STUDIO)
    c.ran_clean(run)
    poses = {name: run[name] for name in shapes}
    at = on_gripper(poses["reaching"])[0]
    c("the camera sits at the gripper's wrist end, beside it", abs(at[2]) < 0.03 and 0.04 < np.hypot(at[0], at[1]) < 0.09, at.round(4))
    for name, state in poses.items(): is_on_wrist(state, name)
    # Between these two only the wrist has rolled.
    axis = links(poses["reaching"])["gripper_link"][:3, 2]
    level, rolled = (np.array(Eye(poses[name]).up) for name in ("reaching", "rolled"))
    level, rolled = (up - axis * (up @ axis) for up in (level, rolled))
    turned = degrees(math.atan2(np.cross(level, rolled) @ axis, level @ rolled))
    c.near("the wrist rolls by 45 degrees, and so does the picture", turned, 45, 1e-4)
    # The farthest point of the moving jaw, with the gripper closed, in the axes of gripper_link.
    closed = check_fk.expected([0, 0, 0, 0, 0, 0])
    tip_on_jaw = np.linalg.inv(closed["moving_jaw_so101_v1_link"]) @ closed["gripper_link"] @ [-0.0026, -0.0001, -0.1026, 1]
    for name in ("rolled", "aside"):
        state, there = run[name], links(run[name])
        for finger, tip in (("fixed", there["gripper_link"] @ [-0.0104, 0, -0.1030, 1]), ("moving", there["moving_jaw_so101_v1_link"] @ tip_on_jaw)):
            x, y = Eye(state).on_screen(100 * tip[:3])
            c(f"{name}: the tip of the {finger} finger is in the picture", 0 < x < number(state, "view_width") and 0 < y < numbers(state, "window")[1], (round(x), round(y)))

    free = run["free"]
    is_on_wrist(run["clicked"], "after a click in the view")
    is_free(run["dragged"], "after a drag", free)
    c.near("... and the drag turns it on from there", (number(run["dragged"], "heading_deg") - number(free, "heading_deg") + 180) % 360 - 180, -60 * 0.2, 0.5)
    is_on_wrist(run["button"], "the button")
    c("... which is lit in the menu", lit_choices(folder / "button.png", run["button"], ["Front", "Wrist"]) == ["Wrist"], lit_choices(folder / "button.png", run["button"], ["Front", "Wrist"]))
    is_free(run["walked"], "after W")
    steps = np.array(numbers(run["walked"], "eye")) - numbers(run["dragged"], "eye")
    c("... half a metre a second on from where it was", 0.09 < steps @ np.array(Eye(run["dragged"]).forward) < 0.21 and np.linalg.norm(np.cross(steps, Eye(run["dragged"]).forward)) < 1e-6, steps.round(4))
    for name in ("front", "top", "home"):
        is_free(run[name], f"after another view is chosen, {name}")
        looks_from(c, run[name], name, name)
    is_on_wrist(run["saved"], "when the scene is saved")
    is_free(run["opened"], "a scene saved from the wrist, opened", run["before_saving"])
    for name in [f"playing{n}" for n in range(5)] + ["sliding", "slid"]: is_on_wrist(run[name], name)
    c("the arm moved between the looks", len({run[name]["arm_pose"] for name in (*(f"playing{n}" for n in range(5)), "sliders", "sliding", "slid")}) == 8, "")
    c("the ball that the mouse drags is not in the wrist's way, and comes back with the free view", (run["slid"]["ik_shown"], run["ball_again"]["ik_shown"]) == ("0", "1"), (run["slid"]["ik_shown"], run["ball_again"]["ik_shown"]))

    run = simulate(folder, port, ["wait 0.4", *open_world("from the wrist"), THERE, "state opened", *OPEN_REAL_ARM, "key 5", "click-on Follow live arm", "wait 2.4", "state live", "quit"], STUDIO)
    c.ran_clean(run)
    is_free(run["opened"], "opened in a new run of the program")
    is_on_wrist(run["live"], "following the (pretend) arm")

    for size in ((1280, 800), (700, 480)):
        run = simulate(folder, port, ["wait 0.3", "click-on View", "wait 0.1", "state row", "quit"], STUDIO + ["--size", *size])
        words = [text.words for text in texts(run["row"])]
        row = words[words.index("Camera") + 1:words.index("Style")]
        c(f"{size[0]} x {size[1]}: no choice of the camera is cut off", row == ["Home", "1", "Front", "2", "Side", "3", "Top", "4", "Wrist", "5"], row)

    run = simulate(folder, port, ["wait 0.3", *BOX, *typed("Part X", "26"), *typed("Part Y", "-5"), f"pose {shapes['rolled']}", "key 5", "state box_seen", "dragpart box-1 40 0", "wait 1.4", "state box_dragged", "quit"], STUDIO)
    c.ran_clean(run)
    is_free(run["box_dragged"], "after a drag that begins on a box")
    c("... which moves the box no more than the arm", run["box_dragged"]["parts"] == run["box_seen"]["parts"], (run["box_seen"]["parts"], run["box_dragged"]["parts"]))

    # Is a box in the pictures where the camera of the state must see it? Between "reaching" and "rolled" the same box changes its place.
    box, wide = (0.26, -0.05), 4  # its place in metres and its sides in centimetres
    for style in ("studio", "traced"):
        run = simulate(folder, port, [step for name in ("reaching", "rolled") for step in (f"pose {shapes[name]}", "key 5", "wait 0.2", *(["wait-for traced done 30"] if style == "traced" else []), f"state {name}", f"shot {style}-{name}")] + ["wait 0.3", "quit"],
                       ["--style", style, "--object", "box", *box, "--hide-menu", "--size", 640, 400])
        c.ran_clean(run)
        for name in ("reaching", "rolled"):
            state = run[name]
            width, height, rows = png_pixels(folder / f"{style}-{name}.png")
            scale, view = height / 400, int(number(state, "view_width"))
            red = [(x, y) for y in range(400) for x in range(view) if not (x < 110 and y > 290) for r, g, b in [rows[int(y * scale)][3 * int(x * scale):3 * int(x * scale) + 3]] if r > 60 and r > 2.5 * max(g, b)]  # Its lit top too: with the oak below it that is less red than its edges.
            corners = [Eye(state).on_screen([100 * box[0] + sx * wide / 2, 100 * box[1] + sy * wide / 2, top_of(state) + up]) for sx in (-1, 1) for sy in (-1, 1) for up in (0, wide)]
            edges = lambda points: [pick(p[k] for p in points) for k in (0, 1) for pick in (min, max)]
            c(f"{style}, {name}: the box is drawn where the wrist's camera sees it", red and close_to(edges(red), edges(corners), 6), (edges(red) if red else "no red", [round(v) for v in edges(corners)]))


def real_arm_is_off_at_first(c, root, port):
    """The box that moves the real arm, here a pretend one, is not ticked at a start, also if it was on before. Until then Play and the sliders ask nothing and switch no motors on."""
    folder = make_folder(root, "off-at-first", {"wave": wave(8)})
    ticks = lambda state: (state["edit_real_arm"], state["with_real_arm"])
    ticked = simulate(folder, port, [*OPEN_REAL_ARM, "tick Move the real arm", "wait 0.1", "state ticked", "quit"], STUDIO)
    c.ran_clean(ticked)
    c("the box can be ticked", ticks(ticked["ticked"]) == ("1", "1"), ticks(ticked["ticked"]))
    run = simulate(folder, port, [
        "state start", *PICK_ARM, "wait 0.1", "slide Elbow 0.4", "wait 0.4", "state sliders", *plays("wave"),
        "click-on Play physics", "wait 0.5", "state button", "click-on Reset", "wait 0.1", "key space", "wait 0.5", "state space", "click-on Reset", "wait 0.1",
        "click-on Real arm", "wait 0.1", "untick Move the real arm", "untick Move the real arm", "state still_off", "tick Move the real arm", "tick Move the real arm", "state still_on", "untick Move the real arm", "state off_again", "quit"], STUDIO)
    c.ran_clean(run)
    c("at the next start it is off", ticks(run["start"]) == ("0", "0"), ticks(run["start"]))
    for name in ("sliders", "button", "space"):
        c(f"{name}: on screen only, and nothing is asked", (run[name]["source"], run[name]["motors_on"], run[name]["page"]) == ("None", "0", "Main") and "[arm]" not in run.out, (run[name]["source"], run[name]["page"]))
    c("... though the arm on screen moves", run["sliders"]["chosen_pose"] != run["start"]["chosen_pose"] and all(run[name]["jobs_going"] == "1" for name in ("button", "space")), [run[name]["jobs_going"] for name in ("button", "space")])
    c("the steps tick and untick don't turn a box over that is so already", [run[name]["with_real_arm"] for name in ("still_off", "still_on", "off_again")] == ["0", "1", "0"], [run[name]["with_real_arm"] for name in ("still_off", "still_on", "off_again")])
    stuck = simulate(folder, port, [*PICK_ARM, *plays("wave"), "click-on Real arm", "click-on Play physics", "wait 0.5", "untick Move the real arm", "wait 0.1", "tick Move the real arm", "wait 0.1", "state stuck", "quit"], STUDIO)
    c("... and fail if it cannot be changed", stuck.code == 3 and stuck.err.count("Move the real arm") == 1 and stuck["stuck"]["with_real_arm"] == "0", (stuck.code, stuck.err[-200:]))


def pose_in(samples, seconds: float) -> list[float]:
    """Where a recording has the arm at that moment."""
    first = samples[0][0]
    return min(samples, key=lambda sample: abs(sample[0] - first - seconds))[1]


def playback_on_screen(c, root, port):
    """A recording that the arm on screen plays: Play, Pause, the speed, the bar for its time, Loop, Reset, and how it ends. Without physics, so that it is where the recording has it."""
    moves = wave(20)
    folder = make_folder(root, "playback", {"other": wave(4), "wave": moves})
    whole = 20 - 1 / 120
    speed = lambda name: ["click-on Speed", f"click-on {name}"]
    run = simulate(folder, port, [
        *PICK_ARM, "wait 0.1", "state before", *plays("wave"), "state given", "click-on Undo", "wait 0.1", "state not_given", *plays("wave"), "untick Physics",
        "click-on Real arm", "wait 0.1", "tick Move the real arm", "state ticked", "untick Move the real arm", "click-on Real arm", "wait 0.1", "state unticked",
        *speed("2×"), "click-on Loop", "wait 0.1", "state settings", *speed("1×"), "click-on Loop", "wait 0.1", "state set_back",
        "key space", "wait 1.6", "state playing",
        "wait 0.8", "click-on Hold still", "wait 0.1", "state changed", "click-on Undo", "wait 0.1", "state changed_back", "key space", "wait 1.6",
        "key space", "wait 0.6", "state paused", "wait 0.6", "state still_paused",
        "seek 0.5", "wait 0.4", "state sought_paused",
        "click-on Play physics", "wait 0.6", "state resumed",
        *speed("2×"), "wait 0.4", "state fast_from", "wait 1.0", "state fast_to",
        *speed("¼×"), "wait 0.4", "state slow_from", "wait 1.0", "state slow_to",
        *speed("1×"), "seek 0.9", "wait 0.4", "state sought",
        "click-on Loop", "wait 2.2", "state looped",
        "click-on Loop", "seek 0.97", "wait 1.6", "state ended",
        "click-on Play physics", "wait 0.8", "state again", "click-on View", "wait 0.1", "state elsewhere",
        "click-on Reset", "wait 0.3", "state stopped", "wait 0.3", "quit",
    ], STUDIO)
    c.ran_clean(run)
    at, total = (lambda state: number(state, "jobs_at")), (lambda state: number(state, "jobs_total"))
    given = run["given"]
    c("a click on a recording in the arm's Properties gives it to the arm", (run["before"]["jobs"], given["jobs"]) == ("SO-101:hold_still:", "SO-101:recording:wave"), (run["before"]["jobs"], given["jobs"]))
    c("... which the Explorer says", says(given, "wave") and says(run["before"], "Holds still"), texts(given))
    c("... in place of the sliders", in_section(given, "Move") == RECORDING_GIVEN.replace("|RECORDINGS|", "|wave|other|").split("|"), in_section(given, "Move"))
    c("... and which is a step to undo", run["not_given"]["jobs"] == run["before"]["jobs"], run["not_given"]["jobs"])
    c("... with the real arm not ticked", given["with_real_arm"] == "0", given["with_real_arm"])
    c("ticked or not, there is the same to press", run["ticked"]["with_real_arm"] == "1" and in_section(run["ticked"], "Move") == in_section(run["unticked"], "Move"), in_section(run["ticked"], "Move"))
    c("speed and loop can be set before playing", (run["settings"]["time_speed"], run["settings"]["loops"], run["set_back"]["time_speed"], run["set_back"]["loops"]) == ("2", "SO-101", "1", ""),
      (run["settings"]["time_speed"], run["settings"]["loops"]))

    playing = run["playing"]
    c("Space plays it on screen", (playing["jobs_going"], playing["source"], playing["physics"]) == ("1", "None", "off"), (playing["jobs_going"], playing["source"], playing["physics"]))
    c("the chip says so, with the time", playing["following"].startswith("Playing 1."), playing["following"])
    c("while it plays one can pause it, and there is its time in the scene", "Pause physics" in controls(playing) and "Play physics" not in controls(playing) and says_in_view(playing, "0:19"), playing["controls"])
    c.near("it knows how long the recording is", total(playing), whole, 0.02)
    ago = between(run["set_back"], playing) - 0.05
    c("about a second and a half in, it is about that far through", 0.9 < at(playing) <= ago + 0.05, f"at {at(playing)} s, {ago:.2f} s after the key")
    c("the arm on screen has left rest", max(abs(a - b) for a, b in zip(numbers(playing, "chosen_pose"), REST)) > 0.05, playing["chosen_pose"])
    for name in ("playing", "paused", "sought_paused", "sought"):
        apart = max(abs(a - b) for a, b in zip(numbers(run[name], "chosen_pose"), pose_in(moves, at(run[name]))))
        c(f"{name}: the arm is where the recording has it by then", apart < math.radians(1.5), degrees(apart))
    c("what the arm does can be changed while it plays: that resets it first", (run["changed"]["jobs"], run["changed"]["jobs_on"]) == ("SO-101:hold_still:", "0") and close_to(numbers(run["changed"], "chosen_pose"), REST, 1e-3), (run["changed"]["jobs"], run["changed"]["jobs_on"]))
    c("... and is one step to undo", run["changed_back"]["jobs"] == given["jobs"], run["changed_back"]["jobs"])

    paused, still = run["paused"], run["still_paused"]
    c("Space pauses", paused["jobs_going"] == "0" and paused["following"].startswith("Paused "), (paused["jobs_going"], paused["following"]))
    c("the button becomes Play", "Play physics" in controls(paused) and "Pause physics" not in controls(paused), paused["controls"])
    c("paused, it stays where it is", (paused["jobs_at"], paused["chosen_pose"]) == (still["jobs_at"], still["chosen_pose"]), (paused["jobs_at"], still["jobs_at"]))
    sought = run["sought_paused"]
    c.near("dragging the bar while paused moves to that place", at(sought), 0.5 * whole, 0.15)
    c("... and shows that pose, and goes no further", sought["jobs_going"] == "0" and sought["chosen_pose"] != still["chosen_pose"], sought["jobs_going"])
    ago, moved = between(sought, run["resumed"]), between(sought, run["resumed"], "jobs_at")
    c("Play carries on from there", run["resumed"]["jobs_going"] == "1" and 0.2 < moved < ago + 0.05, f"{moved:.2f} s further, {ago:.2f} s after the click")
    for speed_now, first, last, low, high in ((2, "fast_from", "fast_to", 1.6, 2.4), (0.25, "slow_from", "slow_to", 0.18, 0.32)):
        moved, took = between(run[first], run[last], "jobs_at"), between(run[first], run[last])
        c(f"at {speed_now}x it covers about {speed_now} seconds a second", low < moved / took < high, f"{moved:.2f} s of recording in {took:.2f} s, which is {moved / took:.2f}")
    ago, moved = between(run["slow_to"], run["sought"]), at(run["sought"]) - 0.9 * whole
    c("dragging the bar while playing jumps there", 0.05 < moved < ago + 0.05, f"{moved:.2f} s past the place, {ago:.2f} s after the drag")
    looped = run["looped"]
    c("with Loop on it starts again after the end", looped["jobs_going"] == "1" and at(looped) < 3, looped["jobs_at"])
    ended = run["ended"]
    c("without Loop it ends by itself", ended["jobs_going"] == "0" and abs(at(ended) - whole) < 0.02, (ended["jobs_going"], ended["jobs_at"]))
    c("... with the arm on screen where the recording ends, at rest", max(abs(a - b) for a, b in zip(numbers(ended, "chosen_pose"), moves[-1][1])) < 0.01, ended["chosen_pose"])
    c("... and Play again in place of Pause", "Play physics" in controls(ended), ended["controls"])
    c("Play plays it again, from its start", run["again"]["jobs_going"] == "1" and at(run["again"]) < 2, (run["again"]["jobs_going"], run["again"]["jobs_at"]))
    c("it goes on on another page, where one can stop it as well", run["elsewhere"]["jobs_going"] == "1" and {"Pause physics", "Reset"} <= set(controls(run["elsewhere"])), run["elsewhere"]["controls"])
    c("Reset stops it, with the arm where it stood", run["stopped"]["jobs_on"] == "0" and close_to(numbers(run["stopped"], "chosen_pose"), numbers(run["before"], "chosen_pose"), 1e-9), run["stopped"]["chosen_pose"])


def played_from_command_line(c, root, port):
    """A recording that --play plays at once is played by its script. The same bar pauses it and moves in it, and the frame log names each sample that was drawn."""
    folder = make_folder(root, "played", {"wave": wave(20)})
    whole = 20 - 1 / 120
    log = folder / "frames.csv"
    run = simulate(folder, port, [
        "wait-for source Recording 10", "state begun", "wait 1.6", "state playing", "wait 0.8", "state later", "key space", "wait 0.6", "state paused", "wait 0.6", "state still_paused", "seek 0.5", "wait 0.4", "state sought_paused",
        "click-on Play physics", "wait 0.6", "state resumed", "seek 0.9", "wait 0.4", "state sought", "seek 0.97", "wait 1.6", "state ended", "quit"], STUDIO + ["--play", "wave", "--frame-log", log])
    c.ran_clean(run)
    playing = run["playing"]
    c("the message box and the chip say so", playing["pinned"] == "Playing wave on screen only." and playing["following"] == "Playing wave", (playing["pinned"], playing["following"]))
    c("samples arrive at the recorded rate", 100 < number(run["later"], "samples_per_second") < 135, run["later"]["samples_per_second"])
    c("none are lost", playing["samples_lost"] == "0" and playing["samples_malformed"] == "0", playing["samples_lost"])
    paused, still = run["paused"], run["still_paused"]
    c("Space pauses", paused["play_paused"] == "1" and paused["pinned"] == "Paused wave on screen only." and paused["following"] == "Paused wave", (paused["play_paused"], paused["pinned"]))
    c("paused, it stays where it is, and no samples arrive", (paused["play_at"], paused["samples_received"]) == (still["play_at"], still["samples_received"]), (paused["play_at"], still["play_at"]))
    sought = run["sought_paused"]
    c.near("dragging the bar while paused moves to that place", number(sought, "play_at"), 0.5 * whole, 0.15)
    c("... and shows that pose, with one sample", int(sought["samples_received"]) == int(still["samples_received"]) + 1, (still["samples_received"], sought["samples_received"]))
    c("Play carries on from there", run["resumed"]["play_paused"] == "0" and 0.2 < between(sought, run["resumed"], "play_at") < between(sought, run["resumed"]) + 0.05, run["resumed"]["play_at"])
    c("dragging the bar while playing jumps there", 0.05 < number(run["sought"], "play_at") - 0.9 * whole < between(run["resumed"], run["sought"]) + 0.05, run["sought"]["play_at"])
    ended = run["ended"]
    c("it ends by itself, saying so", ended["source"] == "None" and ended["status"] == "Finished wave. The arm is back at rest." and ended["status_is_warning"] == "0", (ended["source"], ended["status"]))
    c("... with the arm on screen back where the recording began, at rest", max(abs(a - b) for a, b in zip(numbers(ended, "last_sample"), A_rest_of_servos())) < 0.01, ended["last_sample"])
    frames = [line.split(",") for line in log.read_text().splitlines()[1:]]
    drawn_samples = [(int(row[3]), float(row[4])) for row in frames if row[3]]
    c("the frame log names the sample each frame drew", len(drawn_samples) > 200, len(drawn_samples))
    c("... and its age, a few milliseconds", all(0 <= age < 60 for _, age in drawn_samples), max(age for _, age in drawn_samples))
    c("the age of samples is summed up on exit", "Sample age when a frame picked it up" in run.out, run.out[-300:])


def rename_and_delete(c, root, port):
    """The name box: renaming, the editing keys, the names it refuses; deleting with the button and with the keys."""
    (root / "names").mkdir()
    with OwnDisk(root / "names") as disk:
        renamed_and_deleted(c, make_folder(disk.place, "names", {"gone": wave(4), "beta": wave(4), "alpha": wave(4)}), port)
        c("what was deleted is in the Trash", disk.in_trash() == ["delta.txt", "gone.txt"], disk.in_trash())


def renamed_and_deleted(c, folder, port):
    run = simulate(folder, port, [
        "wait 0.2", "click-on alpha", "click-on Rename", "state renaming",
        "type gamma", "key enter", "wait 0.4", "state renamed",
        "click-on Rename", "type beta", "key enter", "state taken", "click-on Cancel", "state cancelled",
        "click-on Rename", "type <", "key enter", "state empty", "click-on Cancel",
        "click-on Rename", "type zzz", "state typing", "key esc", "state escaped",
        "click-on Rename", "type abc{{Z", "state selected_typed", "type <", "type bc[Q", "state inserted",
        "type ^a/b!c d-e_f", "state filtered",
        "type ^abcdefghijklmnopqrstuvwxyz0123", "state capped",
        "type ^delta", "click-on Save name", "wait 0.4", "state saved_by_button",
        "key delete", "state asks", "key esc", "state kept",
        "click-on Delete recording", "state asks_again", "click-on Cancel", "state kept_again",
        "key delete", "key enter", "wait 0.4", "state deleted",
        "click-on gone", "click-on Delete recording", "click-on Delete", "wait 0.4", "state deleted_by_button",
        "quit",
    ], STUDIO)
    c.ran_clean(run)
    renaming = run["renaming"]
    c("Rename gives the name box the keyboard", renaming["editing"] == "1", renaming["editing"])
    c("... with Save name and Cancel under it", {"Save name", "Cancel"} <= set(in_section(renaming, "Recordings of this world")), renaming["controls"])
    renamed = run["renamed"]
    c("Rename selects the whole name, so typing replaces it, and Enter saves", renamed["chosen"] == "gamma", renamed["chosen"])
    c("... and says so", renamed["status"] == "Renamed alpha to gamma.", renamed["status"])
    c("... and the list has the new name", "gamma:" in renamed["recordings"] and "alpha:" not in renamed["recordings"], renamed["recordings"])
    c("... and the name box is gone", "Save name" not in controls(renamed), renamed["controls"])
    taken = run["taken"]
    c("a name that is taken is refused, in amber",
      taken["status"] == "There is already a recording called beta. Pick another name." and taken["status_is_warning"] == "1", taken["status"])
    c("... and nothing is renamed", taken["chosen"] == "gamma", taken["chosen"])
    c("Cancel leaves the old name", run["cancelled"]["chosen"] == "gamma" and "Save name" not in controls(run["cancelled"]), run["cancelled"]["chosen"])
    c("an empty name is refused", run["empty"]["status"] == "A recording needs a name." and run["empty"]["status_is_warning"] == "1", run["empty"]["status"])
    c("while a name is typed it is in the box", (run["typing"]["name_typed"], run["typing"]["editing"]) == ("zzz", "1"),
      (run["typing"]["name_typed"], run["typing"]["editing"]))
    c("Esc leaves the old name and the box, and does not quit", (run["escaped"]["chosen"], run["escaped"]["editing"]) == ("gamma", "0"),
      (run["escaped"]["chosen"], run["escaped"]["editing"]))
    c("typing over a selection made with Shift and the arrow replaces it", run["selected_typed"]["name_typed"] == "aZ", run["selected_typed"]["name_typed"])
    c("Backspace, then typing in the middle after an arrow key", run["inserted"]["name_typed"] == "abQc", run["inserted"]["name_typed"])
    c("only letters, digits, spaces, - and _ go in", run["filtered"]["name_typed"] == "abc d-e_f", run["filtered"]["name_typed"])
    c("a name stops at 22 characters", run["capped"]["name_typed"] == "abcdefghijklmnopqrstuv", run["capped"]["name_typed"])
    c("Save name saves as Enter does", run["saved_by_button"]["chosen"] == "delta" and run["saved_by_button"]["status"] == "Renamed gamma to delta.",
      run["saved_by_button"]["status"])

    asks = run["asks"]
    c("the Delete key asks first, in amber",
      asks["page"] == "ConfirmDelete" and asks["status"] == "Delete the recording delta? It goes into the Trash, so you can get it back." and asks["status_is_warning"] == "1",
      (asks["page"], asks["status"]))
    c("the question offers Delete and Cancel", asks["controls"] == menu("Delete|Cancel"), asks["controls"])
    c("Esc keeps the recording, and does not quit", run["kept"]["page"] == "Main" and "delta:" in run["kept"]["recordings"], (run["kept"]["page"], run["kept"]["recordings"]))
    c("the Delete button asks too", run["asks_again"]["page"] == "ConfirmDelete", run["asks_again"]["page"])
    c("Cancel keeps the recording", run["kept_again"]["page"] == "Main" and "delta:" in run["kept_again"]["recordings"], run["kept_again"]["recordings"])
    deleted = run["deleted"]
    c("Enter deletes it and goes back to the list", (deleted["page"], deleted["status"]) == ("Main", "Deleted delta."), (deleted["page"], deleted["status"]))
    c("... and it is gone from the list", "delta:" not in deleted["recordings"], deleted["recordings"])
    by_button = run["deleted_by_button"]
    c("the two Delete buttons delete as well", by_button["status"] == "Deleted gone." and by_button["recordings"].split(":")[0] == "beta", by_button["recordings"])
    c("on disk: one renamed twice and deleted, one deleted, one untouched", run.recordings() == ["beta"], run.recordings())


def long_list(c, root, port):
    """More recordings than fit: the list shows three and scrolls, on Home and in the Properties of the arm."""
    names = [f"r{n:02d}" for n in range(1, 18)]
    folder = make_folder(root, "list", {name: wave(4) for name in names})
    look = lambda where: [f"state top{where}", "scroll -3", f"state down_three{where}", "scroll -50", f"state bottom{where}", "scroll 1", f"state up_one{where}", "scroll 50", f"state top_again{where}", "scroll -50", "click-on r01", "wait 0.1", f"state picked{where}"]
    run = simulate(folder, port, ["wait 0.2", *look(""), *PICK_ARM, "click-on Recording", "wait 0.1", *look("_of_arm"), "quit"], STUDIO)
    c.ran_clean(run)

    def shown(state):
        return [label for label in controls(state) if label.startswith("r") and label[1:].isdigit()]

    c("all seventeen are known", run["top"]["recordings"].count("|") == 16, run["top"]["recordings"])
    for where, what in (("", "on Home"), ("_of_arm", "for the arm")):
        c(f"{what}: three show, the newest first", shown(run["top" + where]) == names[:-4:-1], shown(run["top" + where]))
        c(f"{what}: scrolling down three shows the next three", shown(run["down_three" + where]) == names[-4:-7:-1] and run["down_three" + where]["first_shown"] == "3", shown(run["down_three" + where]))
        c(f"{what}: it does not scroll past the end", shown(run["bottom" + where]) == names[2::-1], shown(run["bottom" + where]))
        c(f"{what}: scrolling up one comes back by one", run["up_one" + where]["first_shown"] == "13", run["up_one" + where]["first_shown"])
        c(f"{what}: it does not scroll past the top", run["top_again" + where]["first_shown"] == "0", run["top_again" + where]["first_shown"])
    c("a recording scrolled into view can be picked", run["picked"]["chosen"] == "r01", run["picked"]["chosen"])
    c("... and given to the arm", run["picked_of_arm"]["jobs"] == "SO-101:recording:r01", run["picked_of_arm"]["jobs"])


def record_by_hand(c, root, port):
    """A new recording from the (pretend) real arm, moved by hand: the countdown, REC, stopping, cancelling. It takes the next free name."""
    folder = make_folder(root, "by_hand", {"wave": wave(4)})
    recordings = folder / "streamer" / "recordings"
    run = simulate(folder, port, [
        *OPEN_REAL_ARM, "state section",
        "click-on Record by hand", "wait 0.6", "state counting", "wait 1.2", "state counting_on", "wait 1.9", "state live",
        "wait 1.5", "state live_on", "key space", "wait 0.9", "state saved",
        "click-on Record by hand", "wait 0.8", "state second", "click-on Cancel", "wait 0.8", "state cancelled",
        "click-on Record by hand", "wait 0.8", "state counting_again", "key esc", "wait 0.8", "state escaped",
        "click-on Record by hand", "wait 4.5", "click-on Stop and save (Space)", "wait 0.9", "state saved_by_button",
        "quit",
    ], STUDIO)
    c.ran_clean(run)
    counting = run["counting"]
    ago = between(run["section"], counting) - 0.05
    c("Record by hand begins a count from three", 3 - ago - 0.05 < number(counting, "countdown_left") < 2.5, f"{counting['countdown_left']} s left, {ago:.2f} s after the click")
    c("the message box counts with it, and says the name it takes",
      counting["status"] == "Recording take-01 starts in 3. Get your hands on the arm; nothing is saved until the count reaches zero.", counting["status"])
    c("the chip says it is getting ready", counting["following"] == "Getting ready: take-01", counting["following"])
    c("the only thing to start or stop is Cancel, and the bar is away", controls(counting)[0] == "Cancel" and not set(PHYSICS_BAR.split("|")) & set(controls(counting)), counting["controls"])
    c("it does not count as recording yet", counting["rec_live"] == "0", counting["rec_live"])
    on = run["counting_on"]
    c("during the count the screen already follows the arm", int(on["samples_received"]) > 60 and number(on, "samples_per_second") > 80,
      (on["samples_received"], on["samples_per_second"]))
    live = run["live"]
    c("at zero it is recording", live["rec_live"] == "1" and live["countdown_left"] == "0", (live["rec_live"], live["countdown_left"]))
    c("the chip and the message box say so", live["following"] == "Recording take-01" and live["status"].startswith("Recording take-01, 0:0"),
      (live["following"], live["status"]))
    c("the only thing to start or stop is Stop and save", controls(live)[0] == "Stop and save (Space)" and stop_words(live) == ["Stop and save (Space)"], live["controls"])
    c.near("the clock runs", between(live, run["live_on"], "rec_seconds"), between(live, run["live_on"]), 0.001)
    saved = run["saved"]
    c("Space stops it", saved["source"] == "None", saved["source"])
    c("the message box says it stopped and what was saved", saved["status"].startswith("Recording stopped. Saved take-01, 0:0") and saved["status"].endswith(" long."),
      saved["status"])
    c("... and so does the view, for a moment", saved["toast"].startswith("Stopped: saved take-01 (0:0"), saved["toast"])
    c("the new recording heads the list", saved["recordings"].startswith("take-01:"), saved["recordings"])
    length = float(saved["recordings"].split("|")[0].split(":")[1])
    zero = number(live, "time") - number(live, "rec_seconds")
    soonest, latest = number(run["live_on"], "time") + 0.25 - zero, number(saved, "time") - 1.15 - zero  # Space came between the steps before and after it
    c("it is as long as the time from zero to Space", soonest - 0.35 < length < latest + 0.3, f"{length:.2f} s, and Space {soonest:.2f} to {latest:.2f} s after zero")
    samples = A_samples(recordings / "take-01.txt")
    c("the file's samples are numbered from 0", [seq for seq, _ in samples] == list(range(len(samples))), len(samples))
    c("... at the recorder's hundred a second", abs(len(samples) / max(length, 0.1) - 100) < 8, f"{len(samples)} samples in {length:.2f} s")
    c("nothing from the three seconds of the count is in it", length < number(saved, "time") - number(counting, "time") - 2.0,
      f"{length:.2f} s long; {number(saved, 'time') - number(counting, 'time'):.2f} s from the start of the count to after the stop")

    c("the next one takes the next free name", run["second"]["following"] == "Getting ready: take-02", run["second"]["following"])
    cancelled = run["cancelled"]
    c("Cancel during the count stops it", (cancelled["source"], cancelled["countdown_left"]) == ("None", "0"), (cancelled["source"], cancelled["countdown_left"]))
    c("... saying nothing was recorded", cancelled["status"] == "Cancelled. Nothing was recorded." and cancelled["status_is_warning"] == "0", cancelled["status"])
    c("it can be started again", number(run["counting_again"], "countdown_left") > 1.5 and run["counting_again"]["source"] == "Record",
      run["counting_again"]["countdown_left"])
    escaped = run["escaped"]
    c("Esc during the count calls it off, and does not quit", (escaped["source"], escaped["status"]) == ("None", "Cancelled. Nothing was recorded."),
      (escaped["source"], escaped["status"]))
    by_button = run["saved_by_button"]
    c("the Stop and save button stops it as Space does", by_button["status"].startswith("Recording stopped. Saved take-02, 0:0"), by_button["status"])
    c("on disk: the two that were stopped, and neither that was called off", run.recordings() == ["take-01", "take-02", "wave"], run.recordings())


def A_samples(path: pathlib.Path) -> list[tuple[int, float]]:
    if not path.exists():
        return []
    rows = [line.split() for line in path.read_text().splitlines() if line and not line.startswith("#")]
    return [(int(row[0]), float(row[1])) for row in rows]


def record_with_sliders(c, root, port):
    """Record, then drag the sliders and the ball, with no arm and without physics: the table, back to rest, and a file that the real arm could play."""
    folder = make_folder(root, "by_sliders", {"wave": wave(4)})
    run = simulate(folder, port, [
        *PICK_ARM, "wait 0.1", "untick Physics", "click-on Sliders", "wait 0.1", "state ready", "click-on Record the world", "wait 0.6", "state live",
        "slide Elbow 0.3", "wait 2.5", "state elbow_moving", "wait 4", "state elbow_there",
        "slide Gripper 1", "slide Wrist roll 0.3", "wait 8", "state two_more",
        "dragball -40 -110", "wait 0.8", "state dragging", "wait 4", "state dragged",
        "dragball 80 600", "wait 7.5", "state pushed_down",
        "click-on Back to rest", "wait 13", "state rested", "key space", "wait 0.6", "state saved",
        "quit",
    ], STUDIO, timeout=150)
    c.ran_clean(run)
    live = run["live"]
    c("Record begins at once, with the next free name", live["world_is_recorded"] == "take-01" and live["following"] == "Recording take-01", (live["world_is_recorded"], live["following"]))
    c("... with the sliders and the ball, and the real arm left alone", (live["source"], live["have_ranges"], live["ik_shown"], live["motors_on"]) == ("None", "1", "1", "0"),
      (live["source"], live["have_ranges"], live["ik_shown"], live["motors_on"]))
    c("... and Stop and save in the place of Play", "Stop and save the world" in controls(live) and "Play physics" not in controls(live), live["controls"])
    c("the arm on screen starts at rest", max(abs(a - b) for a, b in zip(numbers(live, "led_pose"), REST)) < 1e-4, live["led_pose"])
    c("the ball sits at the gripper", number(live, "ik_miss") == 0, live["ik_miss"])
    low, high = numbers(live, "slider_low"), numbers(live, "slider_high")
    wanted = low[ELBOW] + 0.3 * (high[ELBOW] - low[ELBOW])
    moving, there = run["elbow_moving"], run["elbow_there"]
    c.near("a slider sets the pose asked for", numbers(moving, "slider_goal")[ELBOW], wanted, 1e-6)
    gone = degrees(abs(numbers(moving, "led_pose")[ELBOW] - REST[ELBOW]))
    took = between(live, moving)
    farthest = 40 * took - 40 ** 2 / (2 * 60)  # it gathers speed at 60 degrees a second each second
    c("the arm heads there at no more than 40 degrees a second", 60 < gone < farthest + 1, f"{gone:.1f} degrees in {took:.2f} s, in which it can go {farthest:.1f}")
    c.near("... and arrives", numbers(there, "led_pose")[ELBOW], wanted, 1e-6)
    c("only the elbow moved", all(abs(numbers(there, "led_pose")[k] - numbers(live, "led_pose")[k]) < 1e-9 for k in (PAN, LIFT, WRIST, ROLL, GRIPPER)), there["led_pose"])
    more = numbers(run["two_more"], "led_pose")
    c.near("two sliders moved together both arrive: the gripper", more[GRIPPER], high[GRIPPER], 1e-6)
    c.near("... and the wrist roll", more[ROLL], low[ROLL] + 0.3 * (high[ROLL] - low[ROLL]), 1e-6)
    dragging, dragged = run["dragging"], run["dragged"]
    c("the ball can be picked up and dragged", dragging["ik_grabbed"] == "1", dragging["ik_grabbed"])
    c("letting go lets go", dragged["ik_grabbed"] == "0", dragged["ik_grabbed"])
    turned = [degrees(abs(a - b)) for a, b in zip(numbers(dragged, "slider_goal"), numbers(run["two_more"], "slider_goal"))]
    c("dragging the ball changes the sliders of the joints the solver turns", sum(1 for k in (PAN, LIFT, ELBOW, WRIST) if turned[k] > 1) >= 2, [round(v) for v in turned])
    c("... and leaves the wrist roll and the gripper alone", turned[ROLL] < 1e-6 and turned[GRIPPER] < 1e-6, turned[4:])
    c("the arm ends up at the pose the solver found", max(abs(a - b) for a, b in zip(numbers(dragged, "led_pose"), numbers(dragged, "slider_goal"))) < 1e-6,
      dragged["led_pose"])
    for name in ("live", "elbow_moving", "elbow_there", "two_more", "dragging", "dragged", "pushed_down"):
        c(f"{name}: the arm on screen is not in the table", number(run[name], "arm_depth") <= 2e-4, f"{number(run[name], 'arm_depth') * 1000:.2f} mm")
        c(f"{name}: ... nor in itself", number(run[name], "self_depth") <= 0, f"{number(run[name], 'self_depth') * 1000:.2f} mm")
    c("Back to rest takes it there", max(abs(a - b) for a, b in zip(numbers(run["rested"], "led_pose"), REST)) < 1e-3, run["rested"]["led_pose"])
    saved = run["saved"]
    c("Space stops it, and what was saved is said", saved["world_is_recorded"] == "" and re.fullmatch(r"Saved take-01, 0:\d\d long\.", saved["status"]), saved["status"])
    c("... and it is the one that is chosen on Home", saved["chosen"] == "take-01", saved["chosen"])

    path = folder / "streamer" / "recordings" / "take-01.txt"
    timed_poses = A.load_session(path)
    poses = [values for _, values in timed_poses]
    c("the file starts at rest", max(abs(a - b) for a, b in zip(poses[0], REST)) < 1e-4, poses[0])
    c("the file ends at rest", max(abs(a - b) for a, b in zip(poses[-1], REST)) < 1e-3, poses[-1])
    c("play_on_arm.py would accept where it starts", P.at_rest(P.to_ticks(poses[0], T.CAL), T.CAL), "")
    c("there is a sample every 10 ms", all(abs(b - a - 0.01) < 1e-4 for (a, _), (b, _) in zip(timed_poses, timed_poses[1:])), len(timed_poses))
    turns = [[*map(degrees, pose[:5]), 122 * pose[5]] for pose in poses]
    steps = [[abs(b - a) for a, b in zip(before, after)] for before, after in zip(turns, turns[1:])]
    a_picture = 40 / 30  # the pictures come unevenly, so a stretch can hold the way of one more
    ahead = [0.0] * 6
    furthest_ahead = 0.0
    for step in steps:
        ahead = [max(0, before) + way - 0.4 for before, way in zip(ahead, step)]
        furthest_ahead = max(furthest_ahead, *ahead)
    c("in no stretch, short or long, does a joint turn more than 40 degrees a second allow", furthest_ahead <= a_picture, f"{furthest_ahead:.2f} degrees more")
    c("... and none jumps from one sample to the next", max(map(max, steps)) <= 0.85, f"{max(map(max, steps)):.3f} degrees")
    c("the gripper opened all the way", abs(max(pose[GRIPPER] for pose in poses) - 1) < 0.01, max(pose[GRIPPER] for pose in poses))
    furthest = max(degrees(abs(pose[k] - REST[k])) for pose in poses for k in range(5))
    c("it holds real motion", furthest > 60, f"{furthest:.0f} degrees from rest at most")
    checked = subprocess.run([str(SIMULATOR), "--check-table", str(path)], capture_output=True, text=True)
    c("the whole file keeps the arm out of the table", checked.returncode == 0 and "stays clear of the table" in checked.stdout, checked.stdout.strip().split(": ")[-1])
    checked = subprocess.run([str(SIMULATOR), "--check-self", str(path)], capture_output=True, text=True)
    c("... and out of itself", checked.returncode == 0 and "stays clear of itself" in checked.stdout, checked.stdout.strip().split(": ")[-1])

    run = simulate(folder, port, [*PICK_ARM, "click-on Recording", "click-on take-01", "wait 0.1", "click-on Real arm", "wait 0.1", "tick Move the real arm", "click-on Play physics", "wait 0.1", "state asked", "click-on Switch the motors on and play", "wait 5", "state playing",
                                  "click-on Stop: back to rest", "wait-for motors_on 0 30", "wait 0.2", "state stopped", "quit"], STUDIO)
    c.ran_clean(run)
    c("the (pretend) real arm can play it, after the question", (run["asked"]["page"], run["asked"]["motors_on"]) == ("ConfirmArmPlayback", "0") and (run["playing"]["source"], run["playing"]["motors_on"]) == ("ArmPlayback", "1"), (run["asked"]["page"], run["playing"]["source"], run["playing"]["status"]))
    c("... and moves", max(abs(a - b) for a, b in zip(numbers(run["playing"], "last_sample"), A_rest_of_servos())) > 0.05, run["playing"]["last_sample"])


def fold_home(c, root, port):
    """Back to rest from where the straight way there jams against the base, and a window that is closed while the world is recorded."""
    folder = make_folder(root, "fold_home", {"wave": wave(4)})
    # An elbow that has little way left to go and a wrist that has a lot: the gripper would be down before it had turned.
    turned = ["slide Elbow 0.7", "wait 3.2", "slide Wrist roll 0", "wait 5"]
    again = ["slide Elbow 0.5", "wait 4", "slide Wrist roll 0.2", "wait 4"]
    record, save, rest = "click-on Record the world", ["click-on Stop and save the world", "wait 0.5"], "click-on Back to rest"
    run = simulate(folder, port, [
        *PICK_ARM, "untick Physics", record, "wait 0.3", *turned, "state turned", rest, "wait 0.3", "state folding", "wait 11", "state folded", *save, "state saved",
        *PICK_ARM, record, "wait 0.3", *again, "state again", rest, "wait 11", "state folded_again", *save, "state saved_again",
        *BOX, *PICK_ARM, record, "wait 0.3", "slide Elbow 0.6", "wait 3.2", "slide Wrist roll 0.2", "wait 3", "state still_recorded", "close", "wait 0.5", "state asked", "click-on Quit without saving", "wait 20",
    ], STUDIO, timeout=150)
    c.ran_clean(run)
    c("the wrist is far from where it rests", degrees(abs(numbers(run["turned"], "led_pose")[ROLL] - REST[ROLL])) > 150, run["turned"]["led_pose"])
    c("on the way back the chip over the view is not telling anyone that something is in the way", not run["folding"]["toast"], run["folding"]["toast"])
    for name, saved in (("folded", "saved"), ("folded_again", "saved_again")):
        c(f"{name}: the arm on screen is back at rest", max(abs(a - b) for a, b in zip(numbers(run[name], "led_pose"), REST)) < 1e-4, run[name]["led_pose"])
        c(f"{saved}: it is saved, with nothing to add", re.fullmatch(r"Saved take-0\d, 0:\d\d long\.", run[saved]["status"]), run[saved]["status"])
    c("closing the window in the middle of a recording asks about the world", "Quit without saving" in controls(run["asked"]) and run["asked"]["scene_unsaved"] == "1", run["asked"]["controls"])
    c("... while it is still recorded", run["still_recorded"]["world_is_recorded"] == "take-03", run["still_recorded"]["world_is_recorded"])
    last = numbers(run["still_recorded"], "led_pose")
    kept = [values for _, values in A.load_session(folder / "streamer" / "recordings" / "take-03.txt")]
    c("... to the end", abs(last[ROLL] - REST[ROLL]) > 0.5 and abs(last[ELBOW] - REST[ELBOW]) > 0.1 and min(max(abs(a - b) for a, b in zip(one, last)) for one in kept) < 0.01, (last, kept[-1]))
    c("... and then quits", run.code == 0 and run.seconds < 78, f"exit {run.code} after {run.seconds:.0f} s")
    c("all three were saved", run.recordings() == ["take-01", "take-02", "take-03", "wave"], run.recordings())
    for take in run.recordings()[:-1]:
        path = folder / "streamer" / "recordings" / f"{take}.txt"
        poses = [values for _, values in A.load_session(path)]
        if take != "take-03": c(f"{take} ends at rest", max(abs(a - b) for a, b in zip(poses[-1], REST)) < 1e-3, poses[-1])
        for option, what in (("--check-table", "the table"), ("--check-self", "itself")):
            checked = subprocess.run([str(SIMULATOR), option, str(path)], capture_output=True, text=True)
            c(f"{take} keeps the arm out of {what}, all the way home", checked.returncode == 0, checked.stdout.strip().split(": ")[-1])


def pose_on_screen(c, root, port):
    """The sliders and the ball of the arm on screen, which work at once: the table, the arm itself, and back to rest."""
    # With fewer than 30 pictures a second the arm on screen takes longer than on a clock, so the waits leave half as much again.
    folder = make_folder(root, "pose", {"wave": wave(4)})
    run = simulate(folder, port, [
        "wait 0.3", "click-on SO-101", "wait 0.1", "state on",
        "slide Shoulder lift 0.9", "wait 0.25", "state refused_at_once", "wait 0.7", "state refused",
        "slide Elbow 0.25", "wait 7.5", "state opened", "slide Shoulder lift 0.45", "wait 5", "state lifted",
        "slide Elbow 1", "wait-for toast The arm is in its own way 10", "state folded_at_once", "wait 3.3", "state folded", "slide Elbow 0.25", "wait 6", "state reopened",
        "slide Shoulder pan 0.2", "slide Wrist flex 0.6", "wait 5", "state panned",
        "dragball 50 -40", "wait 4.5", "state followed",
        "dragball 0 900", "wait 0.7", "state down_dragging", "wait 6.5", "state down",
        "dragball -1300 -1300", "wait 0.6", "state far_dragging", "wait 5", "state far_let_go",
        "click-on Back to rest", "wait 0.3", "state finishing", "wait 13", "state done",
        "quit",
    ], STUDIO)
    c.ran_clean(run)
    on = run["on"]
    c("the sliders are there as soon as the arm is picked, with no question", (on["source"], on["page"], on["motors_on"], on["have_ranges"]) == ("None", "Main", "0", "1"), (on["source"], on["page"], on["have_ranges"]))
    c("... and the real arm is not touched", all(state["motors_on"] == "0" and state["with_real_arm"] == "0" for state in run.states.values()) and "[arm]" not in run.out, "")
    c("the section has the six sliders, Grab, Back to rest and the view from the wrist", in_section(on, "Move") == ARM.split("|"), in_section(on, "Move"))
    c("the arm on screen is at rest and the ball at its gripper", max(abs(a - b) for a, b in zip(numbers(on, "led_pose"), REST)) < 1e-4 and on["ik_shown"] == "1", on["led_pose"])
    c("the arm at rest is just clear of the table", -0.01 < number(on, "arm_depth") <= 0, f"{number(on, 'arm_depth') * 1000:.2f} mm")
    c("... and counts as clear of itself, whatever the model shows there", -0.01 < number(on, "self_depth") <= -0.0015, f"{number(on, 'self_depth') * 1000:.2f} mm")

    refused = run["refused"]
    c("the table says no, over the view", run["refused_at_once"]["toast"] == "The table is in the way", run["refused_at_once"]["toast"])
    c("the shoulder barely moves", degrees(abs(numbers(refused, "led_pose")[LIFT] - REST[LIFT])) < 3, degrees(numbers(refused, "led_pose")[LIFT] - REST[LIFT]))
    c("its slider goes back to where the joint is", abs(numbers(refused, "slider_goal")[LIFT] - numbers(refused, "led_pose")[LIFT]) < 1e-9,
      (refused["slider_goal"], refused["led_pose"]))
    low, high = numbers(on, "slider_low"), numbers(on, "slider_high")
    c.near("with the elbow opened first", numbers(run["opened"], "led_pose")[ELBOW], low[ELBOW] + 0.25 * (high[ELBOW] - low[ELBOW]), 1e-6)
    c.near("... the shoulder is free to lift", numbers(run["lifted"], "led_pose")[LIFT], low[LIFT] + 0.45 * (high[LIFT] - low[LIFT]), 1e-6)
    folded = run["folded"]
    c("the arm says no to going into itself, over the view", run["folded_at_once"]["toast"] == "The arm is in its own way", run["folded_at_once"]["toast"])
    c("the elbow stops part of the way, short of where its slider was put",
      math.radians(40) < numbers(folded, "led_pose")[ELBOW] < high[ELBOW] - math.radians(10), degrees(numbers(folded, "led_pose")[ELBOW]))
    c("... with the gripper up against the base and not in it", -0.004 < number(folded, "self_depth") <= -0.001, f"{number(folded, 'self_depth') * 1000:.2f} mm")
    c("its slider goes back to where the joint is", abs(numbers(folded, "slider_goal")[ELBOW] - numbers(folded, "led_pose")[ELBOW]) < 1e-9,
      (folded["slider_goal"], folded["led_pose"]))
    c("only the elbow moved", all(abs(numbers(folded, "led_pose")[k] - numbers(run["lifted"], "led_pose")[k]) < 1e-9 for k in (PAN, LIFT, WRIST, ROLL, GRIPPER)), folded["led_pose"])
    c.near("... and it opens again freely", numbers(run["reopened"], "led_pose")[ELBOW], low[ELBOW] + 0.25 * (high[ELBOW] - low[ELBOW]), 1e-6)
    panned = numbers(run["panned"], "led_pose")
    c.near("the shoulder pan follows its slider", panned[PAN], low[PAN] + 0.2 * (high[PAN] - low[PAN]), 1e-6)
    c.near("... and the wrist its own", panned[WRIST], low[WRIST] + 0.6 * (high[WRIST] - low[WRIST]), 1e-6)

    followed = run["followed"]
    c("the gripper follows a ball dragged a little way", number(followed, "ik_miss") == 0 and followed["slider_goal"] != run["panned"]["slider_goal"], followed["slider_goal"])
    c("... the arm on screen arriving at the solver's pose", max(abs(a - b) for a, b in zip(numbers(followed, "led_pose"), numbers(followed, "slider_goal"))) < 1e-6, "")
    down = run["down"]
    # The pretend hand lets go 1.3 s after it took the ball. Both looks at it are well before that, as a busy Mac may be late with them.
    c("dragged far below the table, the ball stops on it", numbers(run["down_dragging"], "ik_target")[2] < 0.03, run["down_dragging"]["ik_target"])
    c("... and the arm stops at the table instead of going through", number(down, "arm_depth") <= 2e-4, f"{number(down, 'arm_depth') * 1000:.2f} mm")
    far = run["far_dragging"]
    c("dragged far out of reach, the ball is held and the gripper is short of it", far["ik_grabbed"] == "1" and number(far, "ik_miss") > 0.05,
      f"{number(far, 'ik_miss') * 100:.1f} cm short")
    let_go = run["far_let_go"]
    c("let go there, the ball goes back to the gripper", (let_go["ik_grabbed"], number(let_go, "ik_miss")) == ("0", 0.0), (let_go["ik_grabbed"], let_go["ik_miss"]))
    c("every joint stayed inside its slider's range throughout",
      all(l - 1e-9 <= v <= h + 1e-9 for name in run.states for v, l, h in zip(numbers(run[name], "led_pose"), low, high)), "")
    for name in ("refused", "opened", "lifted", "folded_at_once", "folded", "reopened", "panned", "followed", "down_dragging", "down", "far_dragging", "far_let_go"):
        c(f"{name}: the arm on screen is not in the table", number(run[name], "arm_depth") <= 2e-4, f"{number(run[name], 'arm_depth') * 1000:.2f} mm")
        c(f"{name}: ... nor in itself", number(run[name], "self_depth") <= 0, f"{number(run[name], 'self_depth') * 1000:.2f} mm")
    c("Back to rest sends it there", run["finishing"]["chosen_moving"] == "1", run["finishing"]["chosen_moving"])
    done = run["done"]
    c("... where it arrives", done["chosen_moving"] == "0" and max(abs(a - b) for a, b in zip(numbers(done, "led_pose"), REST)) < 1e-3, (done["chosen_moving"], done["led_pose"]))
    c("nothing was recorded", run.recordings() == ["wave"], run.recordings())


def drive_the_arm(c, root, port):
    """The sliders with the real arm ticked, on simulated servos: the question at the first touch, the sliders, the ball, and Stop."""
    folder = make_folder(root, "drive", {"wave": wave(4)})
    run = simulate(folder, port, [
        *OPEN_REAL_ARM, "tick Move the real arm", "wait 0.1", "state ticked", "slide Elbow 0.3", "wait 0.1", "state asks", "key esc", "state escaped",
        "slide Elbow 0.3", "wait 0.1", "key enter", "key space", "state keys_do_not_answer", "click-on Cancel", "state cancelled",
        "dragball -40 -110", "wait 1.6", "state asks_for_ball", "click-on Cancel", "wait 0.1", "state ball_cancelled",
        "slide Elbow 0.3", "wait 0.1", "click-on Switch the motors on", "wait 2.0", "state on",
        "slide Elbow 0.3", "wait 1.0", "state moving", "wait 3.5", "state there",
        "dragball -40 -110", "wait 4.5", "state dragged",
        "click-on Stop: back to rest", "wait 0.3", "state asked", "wait 12", "state done",
        "quit",
    ], STUDIO, timeout=150)
    c.ran_clean(run)
    asks = run["asks"]
    c("ticked, the first touch of a slider asks", (asks["page"], asks["source"]) == ("ConfirmEdit", "None"), (asks["page"], asks["source"]))
    c("... and so does that of the ball", (run["asks_for_ball"]["page"], run["asks_for_ball"]["source"]) == ("ConfirmEdit", "None"), (run["asks_for_ball"]["page"], run["asks_for_ball"]["source"]))
    c("... with a warning in amber that the motors come on", asks["status"].startswith("This switches the real arm's motors on") and asks["status_is_warning"] == "1",
      asks["status"])
    c("... and two answers", asks["controls"] == menu("Cancel|Switch the motors on"), asks["controls"])
    c("Esc says no, and does not quit", (run["escaped"]["page"], run["escaped"]["source"]) == ("Main", "None"), run["escaped"]["page"])
    c("Enter and Space do not say yes: only the click does", (run["keys_do_not_answer"]["page"], run["keys_do_not_answer"]["source"]) == ("ConfirmEdit", "None"),
      (run["keys_do_not_answer"]["page"], run["keys_do_not_answer"]["source"]))
    c("Cancel says no", (run["cancelled"]["page"], run["cancelled"]["source"]) == ("Main", "None"), run["cancelled"]["page"])
    before = ("ticked", "asks", "escaped", "keys_do_not_answer", "cancelled", "asks_for_ball", "ball_cancelled")
    c("until then neither arm has moved, nor its sliders", len({run[name][key] for name in before for key in ("chosen_pose",)}) == 1 and len({run[name]["slider_goal"] for name in before}) == 1 and all(run[name]["motors_on"] == "0" for name in before), [run[name]["chosen_pose"] for name in before])
    on = run["on"]
    c("the click switches the motors on", (on["source"], on["motors_on"]) == ("Edit", "1"), (on["source"], on["motors_on"]))
    c("... and the arm begins from where it stands", max(abs(a - b) for a, b in zip(numbers(on, "last_sample"), A_rest_of_servos())) < math.radians(1.5) and max(abs(a - b) for a, b in zip(numbers(on, "slider_goal"), numbers(on, "last_sample"))) < math.radians(1.5), (on["last_sample"], on["slider_goal"]))
    c("it is said that the arm follows them", on["status"] == "The real arm follows the sliders." and on["following"] == "Real arm moves", (on["status"], on["following"]))
    c("the supply voltage is shown, now and at its lowest", number(on, "supply_now") == 4.6 and number(on, "supply_lowest") == 4.6, (on["supply_now"], on["supply_lowest"]))
    c("the page has the sliders and, before all else, the way to stop the arm", controls(on)[0] == "Stop: back to rest" and in_section(on, "Move") == ARM.split("|") and stop_words(on) == ["Stop: back to rest"], on["controls"])
    c("the ball is at the gripper", on["ik_shown"] == "1" and number(on, "ik_miss") == 0, on["ik_shown"])
    c("what the script says is also printed for the terminal", "[arm] Motors on. The arm follows the sliders." in run.out, "")
    c("... but not the twice-a-second voltage", "[arm] SUPPLY" not in run.out, "")
    low, high = numbers(on, "slider_low"), numbers(on, "slider_high")
    wanted = low[ELBOW] + 0.3 * (high[ELBOW] - low[ELBOW])
    moving, there = run["moving"], run["there"]
    gone = degrees(abs(numbers(moving, "last_sample")[ELBOW] - numbers(on, "last_sample")[ELBOW]))
    took = between(on, moving)
    c("a slider drives the arm's joint at no more than 40 degrees a second", 15 < gone < 40 * took + 3, f"{gone:.1f} degrees in {took:.2f} s")
    c.near("... to where the slider says", numbers(there, "last_sample")[ELBOW], wanted, math.radians(1.5))
    dragged = run["dragged"]
    turned = [degrees(abs(a - b)) for a, b in zip(numbers(dragged, "slider_goal"), numbers(there, "slider_goal"))]
    c("dragging the ball changes the sliders", sum(1 for k in (PAN, LIFT, ELBOW, WRIST) if turned[k] > 1) >= 2, [round(v) for v in turned])
    c("... and the arm goes to the pose they show", max(abs(a - b) for a, b in zip(numbers(dragged, "last_sample")[:4], numbers(dragged, "slider_goal")[:4])) < math.radians(2),
      (dragged["last_sample"], dragged["slider_goal"]))
    c("... so the gripper ends on the ball", number(dragged, "ik_miss") == 0, dragged["ik_miss"])
    asked = run["asked"]
    c("Stop asks the script to take the arm back to rest", (asked["asked_to_finish"], asked["status"]) == ("1", "Going back to rest...") and "Stop: back to rest" not in controls(asked),
      (asked["asked_to_finish"], asked["status"], asked["controls"]))
    c("the ball is put away while it does", asked["ik_shown"] == "0", asked["ik_shown"])
    done = run["done"]
    c("it ends with the arm at rest and the motors off, said plainly",
      done["source"] == "None" and done["status"].startswith("The arm is back at rest and its motors are off. Supply voltage: 4.9 V before starting, 4.6 V at its lowest"),
      done["status"])
    c("... and not as a warning", done["status_is_warning"] == "0", done["status_is_warning"])
    c("the arm on screen is where rest is", max(abs(a - b) for a, b in zip(numbers(done, "last_sample"), A_rest_of_servos())) < math.radians(1), done["last_sample"])
    c("the script finished cleanly", "[arm] Back at rest." in run.out and "[arm] finished with exit code 0" in run.out, run.out[-400:])


def A_rest_of_servos() -> list[float]:
    """Where the simulated servos rest, in a sample's units (a few ticks from the pretend arm's rest)."""
    return P.to_angles(T.REST, T.CAL)


def close_while_driving(c, root, port):
    """Closing the window while the motors are on: the arm is folded away first, then the simulator quits."""
    folder = make_folder(root, "close", {"wave": wave(4)})
    run = simulate(folder, port, [
        *SWITCH_ON, "wait 2.0", "slide Elbow 0.5", "wait 2.0", "state away", "close", "wait 0.5", "state closing",
    ], STUDIO, timeout=60)
    c.ran_clean(run)
    c("the arm had been moved away from rest", degrees(abs(numbers(run["away"], "last_sample")[ELBOW] - A_rest_of_servos()[ELBOW])) > 40, run["away"]["last_sample"])
    closing = run["closing"]
    c("the window stays open while the arm goes back", closing["source"] == "Edit" and closing["asked_to_finish"] == "1", (closing["source"], closing["asked_to_finish"]))
    c("... saying what it is doing", closing["status"] == "Going back to rest, then quitting. Close the window again to quit now.", closing["status"])
    c("the arm got back to rest before the simulator quit", "[arm] Back at rest." in run.out and "[arm] finished with exit code 0" in run.out, run.out[-400:])
    c("then it quit by itself", run.code == 0 and run.seconds < 40, f"exit {run.code} after {run.seconds:.0f} s")


def play_on_the_arm(c, root, port):
    """A recording played on the (simulated) real arm, stopped early with Space."""
    folder = make_folder(root, "arm_stop", {"wave": wave(8)})
    run = simulate(folder, port, [
        *OPEN_REAL_ARM, "tick Move the real arm", *plays("wave"), "key space", "state asks", "key space", "key enter", "state still_asks", "click-on Cancel", "state cancelled",
        "click-on Play physics", "key esc", "state escaped",
        "click-on Play physics", "click-on Switch the motors on and play", "wait 2.5", "state playing", "wait 3.3", "state after_dip",
        "key space", "wait 0.4", "state stopping", "wait 12", "state stopped",
        "quit",
    ], STUDIO, timeout=150)
    c.ran_clean(run)
    asks = run["asks"]
    c("Space, with the real arm ticked and a recording given to it, asks first", (asks["page"], asks["source"]) == ("ConfirmArmPlayback", "None"), (asks["page"], asks["source"]))
    c("... with the warning in amber", asks["status"].startswith("This switches the real arm's motors on") and asks["status_is_warning"] == "1", asks["status"])
    c("... and two answers", asks["controls"] == menu("Cancel|Switch the motors on and play"), asks["controls"])
    c("Space and Enter do not say yes", (run["still_asks"]["page"], run["still_asks"]["source"]) == ("ConfirmArmPlayback", "None"), run["still_asks"]["page"])
    c("Cancel goes back to the arm", (run["cancelled"]["page"], run["cancelled"]["source"], run["cancelled"]["picked"]) == ("Main", "None", "SO-101"), run["cancelled"]["page"])
    c("Esc does too", (run["escaped"]["page"], run["escaped"]["source"]) == ("Main", "None"), run["escaped"]["page"])
    playing = run["playing"]
    c("the click plays it on the arm", (playing["source"], playing["motors_on"], playing["following"]) == ("ArmPlayback", "1", "Playing wave on the arm"),
      (playing["source"], playing["following"]))
    c("... and on screen nothing else plays", (playing["jobs_on"], playing["physics"]) == ("0", "off"), (playing["jobs_on"], playing["physics"]))
    c("the only thing to start or stop is Stop", controls(playing)[0] == "Stop: back to rest" and stop_words(playing) == ["Stop: back to rest"], playing["controls"])
    c.near("the script says how long the recording is", number(playing, "play_total"), 7.99, 0.02)
    ago = between(run["escaped"], playing) - 0.05
    c("... and how far through it is", 0.8 < number(playing, "play_at") < ago - 0.15, f"at {playing['play_at']} s, {ago:.2f} s after the click")
    c("the supply voltage is shown", number(playing, "supply_now") == 4.6, playing["supply_now"])
    c("the screen shows the arm moving", max(abs(a - b) for a, b in zip(numbers(playing, "last_sample"), A_rest_of_servos())) > 0.05, playing["last_sample"])
    c("no ball is shown while a recording plays", playing["ik_shown"] == "0", playing["ik_shown"])
    dip = run["after_dip"]
    c("a dip in the supply is caught as the lowest reading", number(dip, "supply_lowest") == 4.1, dip["supply_lowest"])
    c("... and the reading recovers", number(dip, "supply_now") == 4.6, dip["supply_now"])
    stopping = run["stopping"]
    c("Space sends the arm back to rest", stopping["asked_to_finish"] == "1" and "Stop: back to rest" not in controls(stopping), (stopping["asked_to_finish"], stopping["controls"]))
    stopped = run["stopped"]
    c("it ends saying it stopped early, with the arm at rest and the motors off",
      stopped["source"] == "None" and stopped["status"].startswith("Stopped early. The arm is back at rest and its motors are off. Supply voltage: 4.9 V before starting, 4.1 V"),
      stopped["status"])
    c("... which is not a warning", stopped["status_is_warning"] == "0", stopped["status_is_warning"])
    c("the arm on screen is at rest", max(abs(a - b) for a, b in zip(numbers(stopped, "last_sample"), A_rest_of_servos())) < math.radians(1), stopped["last_sample"])
    c("the script went back to rest", "[arm] Stopping early." in run.out and "[arm] Back at rest." in run.out, run.out[-500:])


def play_on_the_arm_to_the_end(c, root, port):
    """A recording played on the (simulated) real arm all the way through, and stopped with the button on a second go."""
    folder = make_folder(root, "arm_whole", {"wave": wave(5)})
    run = simulate(folder, port, [
        *plays_on_arm(), "wait 3.0", "state playing", "wait 8", "state played",
        *plays_on_arm(again=True), "wait 2.5", "click-on Stop: back to rest", "wait 10", "state stopped",
        "quit",
    ], STUDIO, timeout=150)
    c.ran_clean(run)
    c.near("it plays", number(run["playing"], "play_total"), 4.99, 0.02)
    played = run["played"]
    c("it ends by itself, saying it played and that the arm is at rest with its motors off",
      played["source"] == "None" and played["status"].startswith("Played wave. The arm is back at rest and its motors are off. Supply voltage:"), played["status"])
    c("... which is not a warning", played["status_is_warning"] == "0", played["status_is_warning"])
    c("the arm is still picked, and there is Play again", (played["page"], played["picked"]) == ("Main", "SO-101") and "Play physics" in controls(played), played["controls"])
    c("the script finished cleanly", "[arm] finished with exit code 0" in run.out, run.out[-300:])
    c("the Stop button stops it early, back at rest", run["stopped"]["status"].startswith("Stopped early. The arm is back at rest and its motors are off."), run["stopped"]["status"])


def live_arm(c, root, port):
    """Live arm, on pretend servos; and what is said when the arm cannot be read."""
    folder = make_folder(root, "live", {"wave": wave(4)})
    run = simulate(folder, port, [
        *OPEN_REAL_ARM, "click-on Follow live arm", "wait 0.3", "state connecting", "wait 2.4", "state live", "wait 1.0", "state live_on",
        "click-on World", "wait 0.1", "state live_on_world", "click-on Home", "click-on Stop following", "wait 0.3", "state stopped", "quit",
    ], STUDIO)
    c.ran_clean(run)
    c("Live arm starts at once", run["connecting"]["source"] == "Live", run["connecting"]["source"])
    live = run["live"]
    c("samples arrive at about 120 a second", 95 < number(live, "samples_per_second") < 130, live["samples_per_second"])
    c("the message box says so", live["pinned"].startswith("Live: following the real arm, 1") and live["pinned"].endswith(" samples a second."), live["pinned"])
    c("the chip says Live arm", live["following"] == "Live arm", live["following"])
    c("none are lost", live["samples_lost"] == "0" and live["samples_malformed"] == "0", (live["samples_lost"], live["samples_malformed"]))
    c("a sample is a few milliseconds old when it is drawn", 0 <= number(live, "latency_ms") < 40, live["latency_ms"])
    c("the page offers to stop following", "Stop following" in controls(live), live["controls"])
    elsewhere = run["live_on_world"]
    c("... and so does every other page, with what the arm does", "Stop following" in controls(elsewhere) and elsewhere["pinned"].startswith("Live: following the real arm, 1"), (elsewhere["pinned"], elsewhere["controls"]))
    c("the arm on screen moves with the arm", numbers(live, "last_sample")[ELBOW] != numbers(run["live_on"], "last_sample")[ELBOW], live["last_sample"])
    c("... and shows what the servos say", abs(numbers(live, "last_sample")[GRIPPER] - 0.5) < 1e-6, live["last_sample"])
    c("Stop stops it", run["stopped"]["source"] == "None", run["stopped"]["source"])

    broken = make_folder(root, "live_no_arm", {"wave": wave(4)})
    script = broken / "streamer" / "stream_angles.py"
    script.write_text(f"#!{sys.executable}\nimport sys\nsys.exit(\"No USB serial port found. Is the arm's controller board plugged in?\")\n")
    run = simulate(broken, port, [*OPEN_REAL_ARM, "click-on Follow live arm", "wait 1.5", "state failed", "quit"], STUDIO)
    c.ran_clean(run)
    failed = run["failed"]
    c("with no arm, Live arm stops and gives the script's reason, in amber",
      (failed["source"], failed["status"], failed["status_is_warning"]) == ("None", "Live stopped: No USB serial port found. Is the arm's controller board plugged in?", "1"),
      (failed["source"], failed["status"]))
    run = simulate(broken, port, ["wait 2", "state play_failed", "quit"], STUDIO + ["--play", "wave"])
    c.ran_clean(run)
    c("a playback that fails gives its reason too",
      run["play_failed"]["status"].startswith("Could not play wave: No USB serial port found") and run["play_failed"]["status_is_warning"] == "1", run["play_failed"]["status"])

    script.unlink()
    run = simulate(broken, port, [*OPEN_REAL_ARM, "click-on Follow live arm", "wait 1.0", "state missing", "quit"], STUDIO)
    c.ran_clean(run)
    c("a script that is not there is reported, in amber, and nothing runs", run["missing"]["source"] == "None" and run["missing"]["status_is_warning"] == "1",
      run["missing"]["status"])


@contextlib.contextmanager
def streaming(port, values):
    """Somebody who sends the simulator the same sample a hundred times a second, as stream_angles.py does."""
    over = threading.Event()

    def send():
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            for seq in itertools.count():
                if over.wait(0.01):
                    return
                sock.sendto(A.format_sample(seq, time.time(), values).encode(), ("127.0.0.1", port))

    thread = threading.Thread(target=send)
    thread.start()
    try:
        yield
    finally:
        over.set()
        thread.join()


def command_line(c, root, port):
    """The options: starting with a source, a fixed pose, where the camera starts, and the ways of failing."""
    folder = make_folder(root, "options", {"wave": wave(4)})
    run = simulate(folder, port, ["wait-for source Recording 10", "wait 1.5", "state s", "quit"], ["--play", "wave"])
    c.ran_clean(run)
    c("--play NAME starts playing it at once", (run["s"]["source"], run["s"]["playing"]) == ("Recording", "wave") and number(run["s"], "play_at") > 0.5,
      (run["s"]["source"], run["s"]["play_at"]))
    run = simulate(folder, port, ["wait 2.5", "state s", "quit"], ["--live"])
    c.ran_clean(run)
    c("--live starts following the arm at once", run["s"]["source"] == "Live" and number(run["s"], "samples_per_second") > 90, (run["s"]["source"], run["s"]["samples_per_second"]))

    run = simulate(folder, port, ["wait 0.3", "state s", "key 3", THERE, "key p", "wait 0.4", "state side", "wheel 300 300 1", "wait 0.3", "key 2", THERE, "state front", "key esc", "wait 0.5", "state escaped", "quit"],
                   ["--pose", 10, -20, 30, 40, 50, 0.5])
    c("--pose holds that pose, and Esc does not close it", run.code == 0 and "escaped" in run.states, f"exit {run.code}: {run.err[-200:]}")
    wanted = [math.radians(v) for v in (10, -20, 30, 40, 50)] + [0.5]
    c("... the pose given, in degrees", max(abs(a - b) for a, b in zip(numbers(run["s"], "last_sample"), wanted)) < 1e-9, run["s"]["last_sample"])
    c("... with no menu", run["s"]["controls"] == "", run["s"]["controls"])
    looks_from(c, run["side"], "side", "... the view keys still working")
    looks_from(c, run["front"], "front", "... also after a turn of the wheel, which has nothing to scroll there")
    shots = list((folder / "shots").glob("*.png"))
    width, height = (int(v) for v in run["s"]["window"].split())
    size = png_size(shots[0]) if len(shots) == 1 else (0, 0)
    c("... and P saving the view, which is then the whole window", size[0] >= width and size[0] * height == size[1] * width, [png_size(p) for p in shots])

    run = simulate(folder, port, ["state s", "quit"], STUDIO + ["--view", 30, 20])
    a, e = math.radians(30), math.radians(20)
    eye = [LOOKED_AT[0] + math.cos(e) * math.cos(a), LOOKED_AT[1] + math.cos(e) * math.sin(a), LOOKED_AT[2] + math.sin(e)]
    c("--view puts the camera that far round and above", max(abs(g - w) for g, w in zip(numbers(run["s"], "eye"), eye)) < 1e-9, run["s"]["eye"])
    run = simulate(folder, port, ["state s", "key 2", THERE, "key 1", THERE, "state reset", "quit"], STUDIO + ["--camera", 1, 0, 0.5, 0, 0, 0.1, 45])
    c("--camera puts it exactly", numbers(run["s"], "eye") == [1, 0, 0.5], run["s"]["eye"])
    c("... looking at the point given", abs(abs(number(run["s"], "heading_deg")) - 180) < 1e-6 and abs(number(run["s"], "pitch_deg") + degrees(math.atan2(0.4, 1))) < 1e-6,
      (run["s"]["heading_deg"], run["s"]["pitch_deg"]))
    c("... and R comes back to it", run["reset"]["eye"] == run["s"]["eye"] and run["reset"]["pitch_deg"] == run["s"]["pitch_deg"], run["reset"]["eye"])

    picture = folder / "one.png"
    run = simulate(folder, port, ["key 2", "state s"], ["--size", 640, 400, "--after", 1.0, "--screenshot", picture])
    size = png_size(picture) if picture.exists() else (0, 0)
    c("--screenshot saves a picture of the window and quits", run.code == 0 and size[0] >= 640 and size[0] % 640 == 0 and size[0] * 400 == size[1] * 640, f"exit {run.code}, {size}")
    c("... after waiting as long as --after says", run.out.count("Saved") == 1 and float(run.out.split(" frames in ")[1].split(" s")[0]) >= 1.0, run.out[-200:])
    looks_from(c, run["s"], "front", "... with nobody to see the camera glide, a view's key puts it there at once")

    def middle(name, *more):
        path = folder / f"{name}.png"
        simulate(folder, port, [], STUDIO + ["--hide-menu", "--size", 640, 400, "--screenshot", path, *more])
        width, height, rows = png_pixels(path)
        return b"".join(row[3 * (width // 5):3 * (width * 4 // 5)] for row in rows[height // 5:height * 4 // 5])

    apart = lambda a, b: sum(abs(x - y) for x, y in zip(a[::7], b[::7])) / len(a[::7])
    nothing = middle("nothing")
    with streaming(port, [0.5, 0.0, 0.0, 1.0, 0.0, 0.5]):  # Stretched out, far from how it is folded before the first sample.
        at_once, later = middle("streamed"), middle("streamed_later", "--after", 0.8)
    c("--screenshot with samples arriving is of the pose they give, not of the arm before the first", apart(at_once, nothing) > 2, f"{apart(at_once, nothing):.2f} levels apart on average")
    c("... the same as after a while", apart(at_once, later) < 0.5, f"{apart(at_once, later):.2f} levels apart on average")

    run = simulate(folder, port, ["wait 0.5", "close"], STUDIO)
    c("closing the window quits", run.code == 0, f"exit {run.code}")
    c("the rates are printed on the way out", "Drew " in run.out and "Received 0 samples" in run.out, run.out[-200:])

    first = subprocess.Popen([str(SIMULATOR), "--port", str(port), "--streamer", str(folder / "streamer"), "--do", "wait 2.5; quit"],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.0)
    second = simulate(folder, port, ["quit"])
    first.wait(timeout=30)
    c("a second simulator on the same port refuses to start", second.code == 1 and "Is another simulator" in second.err, f"exit {second.code}: {second.err.strip()[-120:]}")

    done = subprocess.run([str(SIMULATOR), "--no-such-option"], capture_output=True, text=True)
    c("an option it does not know prints how to use it, as an error", done.returncode == 2 and done.stderr.startswith("Usage: simulator"), f"exit {done.returncode}")
    done = subprocess.run([str(SIMULATOR), "--help"], capture_output=True, text=True)
    c("--help prints the same on standard output", done.stdout.startswith("Usage: simulator") and "--do" in done.stdout and "--check-table" in done.stdout and "--check-self" in done.stdout, done.stdout[:40])
    done = subprocess.run([str(SIMULATOR), "--urdf", str(folder / "none.urdf")], capture_output=True, text=True)
    c("a robot description that is not there is an error", done.returncode == 1 and done.stderr.strip(), f"exit {done.returncode}: {done.stderr.strip()[:80]}")
    bad_map = folder / "map.txt"
    bad_map.write_text("shoulder_pan 1 0\n")
    done = subprocess.run([str(SIMULATOR), "--joint-map", str(bad_map)], capture_output=True, text=True)
    c("a joint map that misses a joint is an error", done.returncode == 1 and done.stderr.strip(), f"exit {done.returncode}: {done.stderr.strip()[:80]}")
    run = simulate(folder, port, ["wait 0.3", "click-on No such button", "wait 0.3", "quit"])
    c("a step that names nothing on screen fails the run", run.code == 3 and 'nothing on screen is labelled "No such button"' in run.err, f"exit {run.code}")
    run = simulate(folder, port, ["dance", "quit"])
    c("a step it does not know fails the run", run.code == 3 and 'could not do "dance' in run.err, f"exit {run.code}")


def rendering(c, root, port):
    """The picture itself, in Studio: that the arm, the table and the paper behind them are drawn, and drawn the same every time."""
    folder = make_folder(root, "rendering", {"wave": wave(4)})

    def picture(name, *pose, view=(-55, 17)):
        path = folder / f"{name}.png"
        done = subprocess.run([str(SIMULATOR), *STUDIO, "--size", "640", "400", "--pose", *[str(v) for v in pose], "--view", str(view[0]), str(view[1]), "--after", "0.3",
                               "--screenshot", str(path)], capture_output=True, text=True, timeout=60)
        assert done.returncode == 0, done.stderr
        return png_pixels(path)

    def differing(a, b, by=1):
        """Where two pictures of the same size differ: how many pixels, and the box they lie in. In Studio the lens spreads a little of all light
        over the whole picture, so when anything moves, spots far away can change by one level."""
        spots = [(x, y) for y, (row_a, row_b) in enumerate(zip(a[2], b[2])) if row_a != row_b
                 for x in range(a[0]) if any(abs(p - q) >= by for p, q in zip(row_a[3 * x:3 * x + 3], row_b[3 * x:3 * x + 3]))]
        if not spots:
            return 0, None
        return len(spots), (min(x for x, _ in spots), min(y for _, y in spots), max(x for x, _ in spots), max(y for _, y in spots))

    up = (0, 0, 0, 0, 0, 0.5)
    first, second = picture("first", *up), picture("second", *up)
    width, height, rows = first
    c("the same pose from the same place is drawn exactly the same, every pixel", differing(first, second)[0] == 0, differing(first, second))

    def pixel(x, y):
        row = rows[min(height - 1, int(y * height))]
        at = 3 * min(width - 1, int(x * width))
        return row[at], row[at + 1], row[at + 2]

    far, near = pixel(0.5, 0.02), pixel(0.5, 0.97)
    c("the top of the picture is the paper further back: grey, without a colour", 100 < min(far) and max(far) - min(far) < 8, far)
    c("the bottom is the table in front: lighter, and warm like wood", sum(near) > sum(far) + 60 and near[0] - near[2] > 40, near)
    colours = {pixel(x / 20, y / 20) for x in range(20) for y in range(20)}
    c("the picture is not one flat colour", len(colours) > 40, f"{len(colours)} different colours at 400 spots")
    middle = [pixel(0.3 + 0.4 * x / 80, 0.15 + 0.6 * y / 80) for x in range(80) for y in range(80)]
    white = sum(1 for r, g, b in middle if min(r, g, b) > 200)  # the paper there is 192 at most
    black = sum(1 for r, g, b in middle if max(r, g, b) < 45)
    c("the arm's white parts are drawn", white > 60, f"{white} of 6400 spots near the middle are white")
    c("... and its black servos", black > 10, f"{black} of 6400 spots near the middle are black")

    folded = picture("folded", 0, -94, 97, 79, 86, 0.13)
    count, box = differing(first, folded, 2)
    c("a different pose is a different picture", count > 0.01 * width * height, f"{count} pixels differ")
    c("... the same along the top and down the left, where only paper is", box is not None and box[0] > 0.05 * width and box[1] > 0.02 * height,
      f"the pixels that differ lie in {box} of {width} x {height}")
    grip = picture("grip", 0, 0, 0, 0, 0, 1.0)
    count, box = differing(first, grip, 2)
    c("opening the gripper changes only a small part of the picture", 0 < count < 0.02 * width * height, f"{count} pixels differ, in {box}")
    turned = picture("turned", 40, 0, 0, 0, 0, 0.5)
    c("so does turning the shoulder, more of it", differing(first, turned, 2)[0] > count, differing(first, turned, 2)[0])
    side = picture("side", *up, view=(-90, 12))
    c("the same pose from somewhere else is a different picture", differing(first, side, 2)[0] > 0.05 * width * height, differing(first, side, 2)[0])
    top = picture("top", *up, view=(-90, 89))
    width, height, rows = top
    def patch(left, across, top, down):
        """The middle one of many spots where the arm is not, and how much more red than blue there is, at least and at most."""
        spots = [pixel(left + across * x / 40, top + down * y / 40) for x in range(40) for y in range(40)]
        warmth = [p[0] - p[2] for p in spots]
        return sorted(sum(p) for p in spots)[len(spots) // 2], min(warmth), max(warmth)

    lit, shade, paper = patch(0.45, 0.25, 0.62, 0.1), patch(0.37, 0.035, 0.47, 0.06), patch(0.87, 0.1, 0.62, 0.1)
    c("seen from above, the table is all of warm wood, with lit parts and parts in the arm's shadow", lit[0] - shade[0] > 60 and min(lit[1], shade[1]) > 30, f"{lit} and {shade}")
    c("... and is lighter than the paper it stands on, which is grey", lit[0] - paper[0] > 40 and max(map(abs, paper[1:])) < 8, f"{lit} and {paper}")

    run = simulate(folder, port, ["shot menu", "wait 0.3", "quit"])
    c.ran_clean(run)
    width, height, rows = png_pixels(folder / "menu.png")
    points = max(1, width // 1280)
    page, rail = ([pixel(x, y) for x in across for y in (0.8, 0.9, 0.97)] for across in ((0.67, 0.8, 0.935), (0.95, 0.995)))
    c("the page of the menu is one flat dark colour", len(set(page)) == 1 and 20 < min(page[0]) and max(page[0]) < 60, page[0])
    c("... and the rail beside it another, a little darker", len(set(rail)) == 1 and 10 < min(rail[0]) and sum(rail[0]) < sum(page[0]), rail[0])
    c("the 3D view beside it is not", len({pixel(x / 30 * 0.65, y / 30) for x in range(30) for y in range(30)}) > 40, "")
    c("the picture is the whole window", (width, height) == (1280 * points, 800 * points), (width, height))


def styles(c, root, port):
    """The graphics styles: the picker, --style, and that nothing one style does shows in another or in the menu."""
    folder = make_folder(root, "styles", {"wave": wave(4)})
    names = [label.lower() for label in STYLES.split("|")]
    small = ["--size", 800, 500]
    settle = ["wait-for traced done 30", "wait 0.2"]
    steps = ["click-on View", "wait 0.4", "state start", *settle, "key p", "wait 0.4"]
    for label in STYLES.split("|")[1:] + STYLES.split("|"):
        steps += [f"click-on {label}", "wait 0.4", f"state {label.lower()}", *(settle if label == "Traced" else []), f"shot {label.lower()}", "wait 0.3", "key p", "wait 0.4"]
    run = simulate(folder, port, steps + ["quit"], small)
    c.ran_clean(run)
    c(f"it starts in the {names[0]} style", run["start"]["style"] == names[0], run["start"]["style"])
    for name in names:
        c(f"the picker switches to {name}", run[name]["style"] == name, run[name]["style"])
        c(f"... and {name} leaves the camera, the arm and the page alone",
          all(run[name][key] == run["start"][key] for key in ("eye", "heading_deg", "last_sample", "page", "controls")), "")
    shots = [p.read_bytes() for p in sorted((folder / "shots").glob("*.png"), key=lambda p: p.stat().st_mtime)]
    for n, name in enumerate(names):
        c(f"{name} draws the same picture after every other style has been used", len(shots) == 4 and shots[n] == shots[n + 2], len(shots))
    c("... and not that of the other", len(shots) == 4 and shots[0] != shots[1], len(shots))
    panels = {}
    for name in names:
        width, height, rows = png_pixels(folder / f"{name}.png")
        left = 3 * (width * (800 - menu_width(800)) // 800 + 2)
        panels[name] = [row[left:] for row in rows[:height * 146 // 500]]
    for name in names[1:]:
        c(f"the menu above the picker looks the same in {name}", panels[name] == panels[names[0]], "")

    for name in names:
        run = simulate(folder, port, ["wait 0.3", "state s", "quit"], small + ["--style", name])
        c(f"--style {name} starts in it", run.code == 0 and run["s"]["style"] == name, f"exit {run.code}: {run.err[-200:]}")
        first, again = folder / f"{name}-1.png", folder / f"{name}-2.png"
        for path in (first, again):
            simulate(folder, port, [], ["--size", 640, 400, "--style", name, "--pose", 20, -20, 30, 20, 0, 0.5, "--after", 0.6, "--screenshot", path])
        apart = [abs(a - b) for x, y in zip(png_pixels(first)[2][::7], png_pixels(again)[2][::7]) for a, b in zip(x[::5], y[::5])]
        c("... and draws a still arm the same every time, to the eye", sum(apart) < 0.5 * len(apart), f"{sum(apart) / len(apart):.2f} levels apart on average")
    run = simulate(folder, port, [], ["--style", "nonesuch"])
    c("--style with a name there is none of says which there are", run.code == 2 and all(name in run.err for name in names), f"exit {run.code}: {run.err[-200:]}")


def tabs(c, root, port):
    """The menu itself: its rail of icons, hiding and showing it, and what is still in reach while it is hidden."""
    folder = make_folder(root, "tabs", {"wave": wave(8), "older": wave(4)})
    whole, beside = 1208, 1280 - menu_width()  # how much of a window 1280 points wide the 3D view gets, with the menu hidden and showing
    run = simulate(folder, port, [
        "wait 0.3", "state start", "key p", "wait 0.4", "key tab", "wait 0.2", "state hidden", "key p", "wait 0.4",
        "click-on Show menu", "wait 0.1", "state shown_again", "click-on Hide menu", "wait 0.1", "state hidden_again",
        "click-on View", "wait 0.1", "state by_icon", "click-on View", "wait 0.1", "state same_icon", "key tab", "wait 0.1",
        # hidden while a name is being typed
        "click-on World", SCENE_NAME, "wait 0.1", "type ^lap", "wait 0.1", "state typing",
        "click-on Hide menu", "wait 0.1", "state hidden_while_typing", "key tab",
        # a recording that is picked: with the menu hidden Delete does nothing
        "click-on Home", "click-on wave", "wait 0.1", "key tab", "key delete", "wait 0.2", "state no_delete", "key tab", "click-on View", "key delete", "wait 0.2", "state no_delete_elsewhere",
        # what the arm plays: with the menu hidden Space still plays and pauses it
        "click-on Home", "click-on SO-101", *plays("wave"), "untick Physics", "key tab", "key space", "wait 0.8", "state played_hidden", "key space", "wait 0.2", "state paused_hidden", "key tab", "click-on Reset", "wait 0.2", "state reset",
        *OPEN_REAL_ARM, "tick Move the real arm", "key tab", "key space", "wait 0.2", "state asked_hidden", "click-on Cancel", "key tab", "wait 0.1", "untick Move the real arm",
        # the ball where the mouse is with the menu showing and hidden
        "click-on Sliders", "wait 0.1", "state posing", "dragball 60 -90", "wait 1.6", "state dropped",
        "click-on View", "wait 0.1", "state posing_view", "click-on Home", "wait 0.1", "state posing_home", "dragball -60 60", "wait 1.6", "state dropped_again", "quit",
    ], STUDIO)
    c.ran_clean(run)
    is_open = lambda state: state["menu_open"] == "1"
    start, hidden = run["start"], run["hidden"]
    c("it starts with the menu showing, on Home", is_open(start) and start["shown"] == "Home", (start["menu_open"], start["shown"]))
    c("the 3D view is the part of the window beside it", number(start, "view_width") == beside, start["view_width"])
    c("Tab hides the page, and the view takes its place", not is_open(hidden) and number(hidden, "view_width") == whole, (hidden["menu_open"], hidden["view_width"]))
    c("... leaving the rail, with the button that brings it back", hidden["controls"] == RAIL.replace("Hide", "Show"), hidden["controls"])
    c("... which it does", is_open(run["shown_again"]) and number(run["shown_again"], "view_width") == beside, run["shown_again"]["view_width"])
    c("Hide menu hides it as Tab does", not is_open(run["hidden_again"]), run["hidden_again"]["menu_open"])
    c("an icon opens its page when the menu is hidden", is_open(run["by_icon"]) and run["by_icon"]["controls"] == menu(PHYSICS_BAR + "|" + VIEW), run["by_icon"]["controls"])
    c("... and hides it again when it is the one showing", not is_open(run["same_icon"]), run["same_icon"]["menu_open"])
    shots = [png_size(p) for p in sorted((folder / "shots").glob("*.png"))]
    scale = shots[0][1] // 800 if shots else 1
    c("P saves the view alone, whatever its size", shots == [(beside * scale, 800 * scale), (whole * scale, 800 * scale)], shots)
    c("hiding the menu takes the keyboard away from its name box", (run["typing"]["editing"], run["hidden_while_typing"]["editing"]) == ("1", "0"),
      (run["typing"]["editing"], run["hidden_while_typing"]["editing"]))

    for name in ("no_delete", "no_delete_elsewhere"):
        c(f"{name}: Delete does nothing to a recording that is out of sight", run[name]["page"] == "Main" and run[name]["chosen"] == "wave" and "wave" in run.recordings(), (run[name]["page"], run[name]["chosen"]))
    played = run["played_hidden"]
    c("Space plays with the menu hidden", (played["jobs_going"], played["menu_open"]) == ("1", "0"), (played["jobs_going"], played["menu_open"]))
    c("... and pauses", (run["paused_hidden"]["jobs_going"], run["paused_hidden"]["jobs_on"]) == ("0", "1"), (run["paused_hidden"]["jobs_going"], run["paused_hidden"]["jobs_on"]))
    c("... and Reset ends it", run["reset"]["jobs_on"] == "0", run["reset"]["jobs_on"])
    asked = run["asked_hidden"]
    c("the question about the motors is still asked, and not answered for you",
      (asked["page"], asked["motors_on"]) == ("ConfirmArmPlayback", "0") and {"Switch the motors on and play", "Cancel"} <= set(controls(asked)), asked["controls"])

    posing = run["posing"]
    moved = lambda after, before: max(abs(a - b) for a, b in zip(numbers(run[after], "ik_target"), numbers(run[before], "ik_target")))
    c("the arm on Home has its sliders", (posing["source"], posing["shown"]) == ("None", "Home") and set(ARM.split("|")) <= set(controls(posing)), posing["controls"])
    c("... and the ball can be dragged", posing["ik_shown"] == "1" and moved("dropped", "posing") > 0.03, moved("dropped", "posing"))
    c("on the view's page there are neither sliders nor the ball", run["posing_view"]["controls"] == menu(PHYSICS_BAR + "|" + VIEW) and run["posing_view"]["ik_shown"] == "0", run["posing_view"]["controls"])
    c("... and back on Home both, for the same arm", (run["posing_home"]["ik_shown"], run["posing_home"]["picked"]) == ("1", "SO-101") and moved("dropped_again", "posing_home") > 0.03, moved("dropped_again", "posing_home"))

    # Real motors, or here pretend ones: with the menu hidden the arm can still be stopped.
    folder = make_folder(root, "tabs-motors", {"wave": wave(8)})
    run = simulate(folder, port, [
        *plays_on_arm(), "wait 2.5", "key tab", "wait 0.2", "state playing",
        "click-on Stop: back to rest", "wait 0.3", "state stopping", "wait 10", "state stopped", "quit"], STUDIO)
    c.ran_clean(run)
    playing = run["playing"]
    c("with the motors on and the menu hidden, the way to stop the arm is on screen",
      (playing["motors_on"], playing["menu_open"]) == ("1", "0") and "Stop: back to rest" in controls(playing), playing["controls"])
    c("... and it sends the arm back to rest", run["stopping"]["asked_to_finish"] == "1" and run["stopped"]["motors_on"] == "0", run["stopped"]["status"])

    # The mouse: over the menu it is the menu's; where the page was, once that is hidden, it turns the camera.
    folder = make_folder(root, "tabs-mouse", {"wave": wave(4)})
    run = simulate(folder, port, [
        "wait 0.3", "state start", "drag 1000 780 1100 740", "wait 1.6", "state over_menu", "click 1244 238", "wait 0.1", "state other", "click 1244 238", "wait 0.1", "state hidden",
        "drag 1000 500 1100 540", "wait 1.6", "state over_view", "click 1244 777", "wait 0.1", "state shown", "quit"], STUDIO)
    c.ran_clean(run)
    c("dragging over the menu does not turn the camera", run["over_menu"]["heading_deg"] == run["start"]["heading_deg"], run["over_menu"]["heading_deg"])
    c("clicking an icon goes to its page", (run["other"]["shown"], run["other"]["menu_open"]) == ("View", "1"), run["other"]["shown"])
    c("... and clicking it again hides the page", not is_open(run["hidden"]), run["hidden"]["menu_open"])
    c("dragging where the page was then turns the camera", run["over_view"]["heading_deg"] != run["start"]["heading_deg"], run["over_view"]["heading_deg"])
    c("the button at the bottom brings the page back", (run["shown"]["shown"], run["shown"]["menu_open"]) == ("View", "1"), run["shown"]["shown"])

    # A window too low for what is on the page: it scrolls, and what is pinned above it stays.
    run = simulate(folder, port, [*OPEN_REAL_ARM, "click-on Follow live arm", "click-on View", "wait-for source Live 5", "wait 3", "shot top", "wait 0.2", "wheel 700 270 -6", "wait 0.2", "shot down", "wait 0.2", "wheel 700 270 50", "wait 0.2", "shot up", "wait 0.2",
                                  "wheel 200 200 -6", "wait 0.2", "shot elsewhere", "wait 0.2", "state pinned", "quit"], STUDIO + ["--size", 800, 280])
    c.ran_clean(run)
    shots = {}
    for name in ("top", "down", "up", "elsewhere"):
        width, height, rows = png_pixels(folder / f"{name}.png")
        left = 3 * (width * (800 - menu_width(800)) // 800 + 2)
        shots[name] = [row[left:] for row in rows]
    message = next(text for text in texts(run["pinned"]) if text.words.startswith("Live"))
    button = next(text for text in texts(run["pinned"]) if text.words == "Stop following")
    pinned = height * int(button.bottom + 8) // 280
    without_rate = height * int(message.bottom + 2) // 280
    c("in a low window the wheel scrolls the menu", shots["down"][pinned:] != shots["top"][pinned:], "")
    c("... all but what is pinned above the page: the message and its Stop button", shots["down"][without_rate:pinned] == shots["top"][without_rate:pinned], "")
    c("... and back, no further than the top", shots["up"][pinned:] == shots["top"][pinned:], "")
    c("... and not when the mouse is over the view", shots["elsewhere"][pinned:] == shots["top"][pinned:], "")

    run = simulate(folder, port, ["wait 0.3", "state s", "quit"], STUDIO + ["--hide-menu"])
    c("--hide-menu starts with it hidden", run.code == 0 and run["s"]["menu_open"] == "0", f"exit {run.code}: {run.err[-200:]}")
    run = simulate(folder, port, ["wait 2.5", "state s", "quit"], STUDIO + ["--press", "|"])
    c("--press | presses Tab", run.code == 0 and run["s"]["menu_open"] == "0", f"exit {run.code}: {run.err[-200:]}")


def pages(c, root, port):
    """Every page in a big and in a small window: its words have room, and there is one bar to play with on all of them."""
    long_name = "a recording's long name"[:22]
    folder = make_folder(root, "pages", {"wave": wave(8), long_name: wave(4)})
    names = RAIL.split("|")[1:-1]
    for size in ((1280, 800), (900, 600)):
        run = simulate(folder, port, [
            "wait 0.3", "state Home", *(step for name in names for step in (f"click-on {name}", "wait 0.1", f"state {name}")),
            "click-on Home", f"click-on {long_name}", "wait 0.1", "state recording", "click-on Rename", "wait 0.1", "state renaming", "key esc", "click-on Delete recording", "wait 0.1", "state deleting", "click-on Cancel",
            "click-on Speed", "wait 0.1", "state speeds", "click-on Speed", "click-on Gravity like on", "wait 0.1", "state gravities", "click-on Gravity like on",
            *OPEN_REAL_ARM, "state arm", *plays(long_name), "state plays", "untick Physics", "click-on Play physics", "wait 0.6", "state playing", "click-on World", "wait 0.1", "state playing_world", "click-on Reset", "wait 0.1", "state stopped",
            "click-on Home", "tick Move the real arm", "click-on Play physics", "wait 0.1", "state asked", "click-on Cancel", "untick Move the real arm",
            *BOX, "wait 0.1", "state box", "click-on More", "wait 0.1", "state more", "quit"], STUDIO + ["--size", *size])
        c.ran_clean(run)
        for name, state in run.states.items(): is_tidy(c, f"{size[0]} x {size[1]}, {name}", state)
        c(f"{size[0]} x {size[1]}: the 3D view has at least half of the window", number(run["Home"], "view_width") >= size[0] / 2, run["Home"]["view_width"])
    with_bar = [name for name in ["Home", *names] if set(PHYSICS_BAR.split("|")) <= set(controls(run[name]))]
    c("the bar for playing is on every page but the one for the keys", with_bar == ["Home", "Toolbox", "World", "View"], with_bar)
    c("... in the same place on each", len({tuple((text.words, text.left, text.top) for text in texts(run[name])[:5]) for name in with_bar}) == 1, "")
    c("Play stands once, also for a recording", all(controls(run[name]).count("Play physics") == 1 and "Play" not in controls(run[name]) for name in (*with_bar, "recording", "plays")), "")
    world = run["playing_world"]
    c("on every page one sees what plays, and stops it", world["jobs_going"] == "1" and {"Pause physics", "Reset"} <= set(controls(world)), (world["jobs_going"], world["controls"]))
    c("... and nothing plays once it is stopped", (run["stopped"]["jobs_on"], run["stopped"]["pinned"]) == ("0", ""), (run["stopped"]["jobs_on"], run["stopped"]["pinned"]))


def stop_keys(c, root, port):
    """Space and Esc send the real arm, here a pretend one, back to rest from every page of the menu, and the window stays open, also
    if a recording drives it or the sliders do, and when Esc is pressed again on the way."""
    folder = make_folder(root, "stop-keys", {"wave": wave(8)})
    motors = lambda state: (state["shown"], state["motors_on"], state["asked_to_finish"])

    def press_on(page: str, key: str) -> list[str]:
        go = [] if page == "Home" else [f"click-on {page}", "wait 0.1"]
        return ["click-on Play physics", "click-on Switch the motors on and play", "wait 1.5", *go, f"state {page}_before", f"key {key}", "wait 0.1", f"state {page}"]

    begin, at_rest = [*OPEN_REAL_ARM, "tick Move the real arm", *plays("wave")], ["wait-for motors_on 0 20", "wait 0.2", "click-on View", "click-on Home"]
    pages_there = ("Home", "Toolbox", "World", "View", "Keys")
    for key in ("space", "esc"):
        run = simulate(folder, port, [*begin, *(step for page in pages_there for step in (*press_on(page, key), *at_rest)), "state still_here", "quit"], STUDIO, timeout=240)
        c.ran_clean(run)
        c(f"{key}: the window is still open after the last one", run.states.get("still_here", {}).get("motors_on") == "0" and run.out.count("[arm] Back at rest.") == len(pages_there), run.out[-200:])
        for page in pages_there:
            before, after = run[page + "_before"], run[page]
            c(f"{key} on {page} sends the arm back to rest", motors(before) == (page, "1", "0") and after["asked_to_finish"] == "1", (motors(before), motors(after)))
    drive = ["click-on Sliders", "slide Elbow 0.4", "wait 0.1", "click-on Switch the motors on", "wait-for have_ranges 1 5", "slide Elbow 0.4", "wait 0.8"]
    places = {**{page: [f"click-on {page}"] for page in ("Toolbox", "World", "View", "Keys")}, "Home": [], "hidden": ["key tab"]}
    run = simulate(folder, port, [*OPEN_REAL_ARM, "tick Move the real arm", *(step for name, go in places.items() for step in (*drive, *go, "wait 0.1", f"state {name}_before", "key esc", "wait 0.1", f"state {name}", "key esc", "wait 0.1", f"state {name}_again", "wait-for motors_on 0 20", "wait 0.2", *(go if name == "hidden" else ["click-on View", "click-on Home"]), "click-on SO-101")),
                                  "state still_here", "quit"], STUDIO, timeout=240)
    c.ran_clean(run)
    asks = lambda state: (state["source"], state["motors_on"], state["asked_to_finish"])
    for name in places:
        seen = [asks(run[state]) for state in (f"{name}_before", name, f"{name}_again")]
        c(f"sliders, {name}: Esc sends the arm back to rest, and the window stays open", seen == [("Edit", "1", "0"), ("Edit", "1", "1"), ("Edit", "1", "1")], seen)
    c("sliders: it got there each time", run.out.count("[arm] Back at rest.") == len(places) and run["still_here"]["motors_on"] == "0", run.out[-200:])


def esc_never_closes(c, root, port):
    """With nothing to let go of Esc does nothing: on no page, with the menu hidden, and while the arm on screen or a recording is at work."""
    folder = make_folder(root, "esc", {"wave": wave(20)})
    names = RAIL.split("|")[:-2]
    twice = lambda name: ["key esc", "key esc", "wait 0.1", f"state {name}"]
    run = simulate(folder, port, [
        "wait 0.3", *(step for name in names[1:] + names[:1] for step in (f"click-on {name}", "wait 0.1", *twice(name))), "click-on Keys", "wait 0.1", "state keys_open", *twice("keys_away"), "key tab", *twice("hidden"), "key tab",
        *BOX, "wait 0.1", "state picked", *twice("let_go"),
        *OPEN_REAL_ARM, "click-on Follow live arm", "wait-for source Live 5", *twice("live"), "click-on Stop following", "wait-for source None 5",
        *PICK_ARM, *plays("wave"), "untick Physics", "click-on Play physics", "wait 0.3", *twice("recording"), "click-on Reset", "wait 0.1", *twice("page"), "quit"], STUDIO)
    c.ran_clean(run)
    for name in names: c(f"{name}: it stays open, on that page", run.states.get(name, {}).get("shown") == name, run.states.get(name, {}).get("shown"))
    c("Esc puts the keys away, and the page before them is back", (run["keys_open"]["shown"], run["keys_away"]["shown"]) == ("Keys", "Home"), (run["keys_open"]["shown"], run["keys_away"]["shown"]))
    c("with the menu hidden too", run["hidden"]["menu_open"] == "0", run["hidden"]["menu_open"])
    c("what is picked is let go, and stays", run["picked"]["picked"] == "box-1" and run["let_go"]["picked"] == "" and "box-1" in parts(run["let_go"]), (run["picked"]["picked"], run["let_go"]["picked"]))
    for name, source, going in (("live", "Live", "0"), ("recording", "None", "1"), ("page", "None", "0")):
        c(f"{name}: goes on as it was", (run[name]["source"], run[name]["jobs_going"]) == (source, going), (run[name]["source"], run[name]["jobs_going"]))


def select_lets_go(c, root, port):
    """Select lets go of what is picked, whichever tool was in hand, also if it was Select itself. A click picks it again, and nothing of the world is changed."""
    folder = make_folder(root, "select", {})
    tools = ("Move", "Scale", "Rotate", "Select")
    run = simulate(folder, port, [
        "wait 0.3", *BOX, "wait 0.1", "state built",
        *(step for tool in tools for step in (f"click-on {tool}", "click-on box-1", "wait 0.1", f"state {tool}_picked", "click-on Select", "wait 0.1", f"state {tool}_let_go")),
        "dragpart box-1 0 0", "wait 1.6", "state clicked", "click-on Move", "wait 0.1", "state kept",
        "click-on Play physics", "wait 0.2", "click-on Select", "wait 0.1", "state playing", "click-on Reset", "wait 0.1", "click-on SO-101", "wait 0.1", "state arm", "click-on Select", "wait 0.1", "state arm_let_go", "quit"], STUDIO)
    c.ran_clean(run)
    for tool in tools:
        before, after = run[f"{tool}_picked"], run[f"{tool}_let_go"]
        c(f"from {tool}: what was picked is let go", (before["tool"], before["picked"], after["tool"], after["picked"]) == (tool.lower(), "box-1", "select", ""), (before["tool"], before["picked"], after["tool"], after["picked"]))
        c(f"from {tool}: ... and the world is as it was", all(after[key] == run["built"][key] for key in ("parts", "undo_steps")), after["parts"])
    c("a click in the view picks it again", run["clicked"]["picked"] == "box-1", run["clicked"]["picked"])
    c("another tool keeps it", (run["kept"]["tool"], run["kept"]["picked"]) == ("move", "box-1"), (run["kept"]["tool"], run["kept"]["picked"]))
    c("the arm is let go as well", (run["arm"]["picked"], run["arm_let_go"]["picked"]) == ("SO-101", ""), (run["arm"]["picked"], run["arm_let_go"]["picked"]))
    c("so it is while physics plays", (run["playing"]["physics"], run["playing"]["picked"]) == ("playing", ""), (run["playing"]["physics"], run["playing"]["picked"]))


def dock_says_branch(c, root, port):
    """Started by its second name, the program is called after its branch in the Dock, and works as by its first one."""
    folder = make_folder(root, "dock", {})
    names = list((SIMULATOR.parent / "named").iterdir())
    if not c("the build gave it one second name", len(names) == 1 and names[0].samefile(SIMULATOR), names): return
    program = subprocess.Popen([str(names[0]), "--port", str(port), "--streamer", str(folder / "streamer"), "--do", f"wait 0.3; state {folder / 'states' / 'started.txt'}; wait 60; quit", *STUDIO], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        said, until = "", time.time() + 20
        while time.time() < until and not ('"' in said and (folder / "states" / "started.txt").exists()):
            time.sleep(0.3)
            said = subprocess.run(["lsappinfo", "info", "-only", "name", str(program.pid)], capture_output=True, text=True).stdout
    finally:
        program.kill()
        program.wait()
    state = dict(line.split("=", 1) for line in (folder / "states" / "started.txt").read_text().splitlines() if "=" in line)
    name = re.match(r'(?:"LSDisplayName"=)?"([^"]*)"', said.strip())
    c("macOS calls it as the title does", name and name[1] == state["branch"].replace("/", "-"), (said, state["branch"]))


def stop_before_sliders(c, root, port):
    """From the click that switches the motors on there is a button that stops the arm, here a pretend one: also while it is being connected to, or folds itself first."""
    unfolded = "[T.REST[0], T.REST[1] + 1900, T.REST[2] - 1900, *T.REST[3:]]"
    changes = {"slow to connect": ("import argparse, sys, time\n", "import argparse, sys, time\ntime.sleep(6)\n"), "not folded": ("T.FakeBus(Now(), T.REST)", f"T.FakeBus(Now(), {unfolded})")}
    switch_on = ["slide Elbow 0.4", "wait 0.1", "click-on Switch the motors on", "wait 0.3"]
    for name, (usual, changed) in changes.items():
        folder = make_folder(root, name.replace(" ", "-"), {})
        script = folder / "streamer" / "drive_arm.py"
        assert usual in script.read_text()
        script.write_text(script.read_text().replace(usual, changed))
        run = simulate(folder, port, [
            *OPEN_REAL_ARM, "tick Move the real arm", *switch_on, "state Home", "click-on World", "wait 0.1", "state World", "key tab", "wait 0.1", "state hidden", "click-on Stop: back to rest", "wait 0.1", "state pressed", "wait-for motors_on 0 40", "wait 0.1", "state at_rest", "key tab",
            *PICK_ARM, *switch_on, "wait-for have_ranges 1 40", "wait 0.1", "state sliders", "click-on Stop: back to rest", "wait 0.1", "state stopped", "wait-for motors_on 0 40", "quit"], STUDIO, timeout=150)
        c.ran_clean(run)
        for where in ("Home", "World", "hidden"):
            state = run[where]
            c(f"{name}, {where}: the arm can be stopped before there are sliders", (state["motors_on"], state["have_ranges"]) == ("1", "0") and "Stop: back to rest" in controls(state), (state["have_ranges"], state["controls"]))
        c(f"{name}: the button sends the arm to rest", run["pressed"]["asked_to_finish"] == "1" and "Stop: back to rest" not in controls(run["pressed"]), (run["pressed"]["asked_to_finish"], run["pressed"]["controls"]))
        c(f"{name}: ... where it arrives", run["at_rest"]["status"].startswith("The arm is back at rest and its motors are off."), run["at_rest"]["status"])
        c(f"{name}: once there are sliders the button is the same, and stands above them", controls(run["sliders"])[0] == "Stop: back to rest" and "Elbow" in controls(run["sliders"]), run["sliders"]["controls"])
        c(f"{name}: ... and works", run["stopped"]["asked_to_finish"] == "1", run["stopped"]["asked_to_finish"])


def one_stop(c, root, port):
    """While the real arm, here a pretend one, can be stopped, one thing says Stop and it does that, before all else. The bar under it is for the other arms. While
    it is asked about the motors the bar is away."""
    folder = make_folder(root, "one-stop", {"wave": wave(20)})
    bar, pages_with_bar = set(PHYSICS_BAR.split("|")), ("Home", "Toolbox", "World", "View")
    look = lambda when: [step for page in pages_with_bar for step in (f"click-on {page}", "wait 0.1", f"state {when}, {page}")]
    stops = lambda state: [text.words for text in texts(state) if re.match(r"Stop\b", text.words)]
    said = {"while it is asked about the motors": [], "while the arm plays": ["Stop: back to rest"]}
    asked, on_arm = said
    on_screen, live = "while a recording plays on screen", "while it follows the arm"
    run = simulate(folder, port, [
        "wait 0.3", *OPEN_REAL_ARM, "tick Move the real arm", *plays("wave"), "click-on Keys", *look("at first"), "click-on Home", "click-on Play physics", "click-on Keys", *look(asked), "click-on Switch the motors on and play", "wait 1.5", "click-on Keys", *look(on_arm),
        "click-on Stop: back to rest", "wait 0.1", "state returning", "wait-for motors_on 0 30", "wait 0.1", "click-on Keys", *look("with the arm at rest"),
        *PICK_ARM, "untick Move the real arm", "untick Physics", "click-on Keys", *look("before it plays"), "click-on Play physics", "wait 0.5", "click-on Keys", *look(on_screen), "click-on Reset", "wait 0.1", "click-on Keys", *look("with the recording stopped"),
        *PICK_ARM, "click-on Follow live arm", "wait 0.5", "click-on Keys", *look(live), "click-on Stop following", "quit"], STUDIO)
    c.ran_clean(run)
    for when, words in said.items():
        for page in pages_with_bar:
            state = run[f"{when}, {page}"]
            c(f"{page} {when}: the bar is {'away' if when == asked else 'under it'}", not bar & set(controls(state)) if when == asked else controls(state)[0] == "Stop: back to rest" and bar <= set(controls(state)), state["controls"])
            c(f"{page} {when}: ... and Space is said to do nothing else", "Space" not in [text.words for text in texts(state)], [text.words for text in texts(state)][:12])
            c(f"{page} {when}: ... and says Stop {len(words)} times", stops(state) == words, stops(state))
    c("on its way to rest nothing says Stop any more", run["returning"]["motors_on"] == "1" and not stop_words(run["returning"]), run["returning"]["controls"])
    for page in pages_with_bar:
        plays_now, follows = run[f"{on_screen}, {page}"], run[f"{live}, {page}"]
        c(f"{page} {on_screen}: the bar pauses and resets it, and nothing else does", {"Pause physics", "Reset"} <= set(controls(plays_now)) and not stops(plays_now), (plays_now["controls"], stops(plays_now)))
        c(f"{page} {live}: one thing says Stop", stops(follows) == ["Stop following"], stops(follows))
    placed = lambda state: [(text.words, text.left, text.top) for text in texts(state)]
    for before, when in (("at first", "with the arm at rest"), ("before it plays", "with the recording stopped")):
        for page in pages_with_bar:
            state = run[f"{when}, {page}"]
            c(f"{page} {when}: the bar is back in its place", bar <= set(controls(state)) and placed(state) == placed(run[f"{before}, {page}"]), texts(state)[:6])

    with streaming(port, REST):
        run = simulate(folder, port, ["wait 2.6", "state outside", "quit"], STUDIO)
    c.ran_clean(run)
    c("a streamer from outside the window cannot be stopped here, so the bar stays", run["outside"]["pinned"].startswith("Receiving ") and bar <= set(controls(run["outside"])), (run["outside"]["pinned"], run["outside"]["controls"]))


def table_grid(c, root, port):
    """The grid on the table: its box, the G key and --grid, in both styles, and that it stays on the table. Other things have one too: see test_grid.py."""
    folder = make_folder(root, "table_grid", {"wave": wave(4)})
    on = lambda state: state["table_grid"] == "1"
    run = simulate(folder, port, [
        "click-on View", "wait 0.3", "state start", "key g", "state key_on", "key g", "state key_off",
        "click-on Home", "click-on table", "wait 0.1", f"click-on {GRID}", "state switch_on", "click-on View", "wait 0.1", "shot studio", "wait 0.2",
        "click-on Traced", "wait 0.3", "state traced", "shot traced", "wait 0.2", "key g", "state traced_key", "click-on Home", f"click-on {GRID}", "state traced_switch", "click-on View",
        "click-on Studio", "wait 0.3", "state back", "click-on Home", f"click-on {GRID}", "state switch_off",
        "click-on World", "wait 0.2", SCENE_NAME, "wait 0.2", "type g", "wait 0.1", "key g", "wait 0.1", "state typing", "quit",
    ], STUDIO)
    c.ran_clean(run)
    c("the grid is off to begin with", not on(run["start"]), run["start"]["table_grid"])
    c("G switches it on", on(run["key_on"]), run["key_on"]["table_grid"])
    c("... and off again", not on(run["key_off"]), run["key_off"]["table_grid"])
    c("its box in Properties does the same", on(run["switch_on"]) and not on(run["switch_off"]), (run["switch_on"]["table_grid"], run["switch_off"]["table_grid"]))
    c("traced keeps it, and has the same page", on(run["traced"]) and controls(run["traced"]) == controls(run["start"]), run["traced"]["controls"])
    c("... where G and the box do what they do in studio", not on(run["traced_key"]) and on(run["traced_switch"]), (run["traced_key"]["table_grid"], run["traced_switch"]["table_grid"]))
    c("the grid is still there back in studio", on(run["back"]), run["back"]["table_grid"])
    c("a g typed into a name is only a letter", not on(run["typing"]) and run["typing"]["editing"] == "1" and any(text.words == "g" for text in texts(run["typing"])),
      (run["typing"]["table_grid"], texts(run["typing"])))
    menus = []
    for name in ("studio", "traced"):
        width, height, rows = png_pixels(folder / f"{name}.png")
        left = 3 * (width * (1280 - menu_width()) // 1280 + 2)
        menus.append([row[left:] for row in rows[height * 290 // 800:]])
    c("everything below the styles is in the same place in both", menus[0] == menus[1], "")

    run = simulate(folder, port, ["wait 0.3", "state s", "quit"], STUDIO + ["--grid"])
    c("--grid starts with it on", run.code == 0 and on(run["s"]), f"exit {run.code}: {run.err[-200:]}")
    run = simulate(folder, port, ["wait 2.5", "state s", "quit"], STUDIO + ["--press", "g"])
    c("--press g presses it", run.code == 0 and on(run["s"]), f"exit {run.code}: {run.err[-200:]}")

    for style, size in (("studio", (1280, 800)), ("traced", (640, 400))):
        def picture(name, *more):
            path = folder / f"{style}-{name}.png"
            simulate(folder, port, [], ["--style", style, "--size", *size, "--pose", 0, -100, 95, 70, 0, 0.05, "--view", 0, 89, "--after", 0.4, "--screenshot", path, *more])
            return png_pixels(path)

        width, height, plain = picture("plain")
        grid = picture("grid", "--grid")[2]
        changed = [(x, y) for y, (a, b) in enumerate(zip(plain, grid)) if a != b for x in range(width) if sum(a[3 * x:3 * x + 3]) - sum(b[3 * x:3 * x + 3]) > 24]  # Dark on the light oak.
        c(f"{style}: the grid shows in the picture, as thin lines", 0.0005 < len(changed) / (width * height) < 0.03, f"{len(changed)} of {width * height} pixels darker")
        across = sorted({x for x in range(width) if sum(1 for spot in changed if spot[0] == x) > 0.15 * height})
        lines = [x for i, x in enumerate(across) if not i or x > across[i - 1] + 2]
        apart = [b - a for a, b in zip(lines, lines[1:])]
        c(f"{style}: thirteen lines run away from the base, 60 cm to either side, evenly spaced and one through its middle",
          len(lines) == 13 and abs(lines[6] - width / 2) <= 3 and max(apart) - min(apart) <= 3, f"at {lines} of {width}")
        c(f"{style}: ... all on the table", all(y > 0.285 * height for _, y in changed), min(y for _, y in changed) / height)


def light(c, root, port):
    """The presets of the light: each is one click, the first comes back as it was, and a world keeps the one it was saved in."""
    folder = make_folder(root, "light", {})
    presets = LIGHTS.split("|")
    pick = lambda name: f"click-on Light: {name}"  # "Studio" alone is the style, which stands above it
    look = lambda name: ["wait 0.2", f"state {name}", f"shot {name}", "wait 0.3"]
    run = simulate(folder, port, ["click-on View", "wait 0.4", *look("start"), *(step for name in presets[1:] for step in (pick(name), *look(name))), pick(presets[0]), *look("back"), "quit"], STUDIO)
    c.ran_clean(run)
    c("it starts in the Studio light", run["start"]["light"] == "Studio", run["start"]["light"])
    c("the presets stand under a heading of their own", says(run["start"], "Light"), run["start"]["texts"])
    view = {}
    for name in ("start", *presets[1:], "back"):
        width, height, rows = png_pixels(folder / f"{name}.png")
        across = 3 * int(width * number(run[name], "view_width") / numbers(run[name], "window")[0])
        view[name] = [row[:across] for row in rows[height * 50 // 800:]]  # below the frame rate
    apart = lambda a, b: sum(sum(abs(p - q) for p, q in zip(one[::7], two[::7])) for one, two in zip(view[a][::7], view[b][::7])) / sum(len(row[::7]) for row in view[a][::7])
    for name in presets[1:]:
        c(f"one click picks {name}", run[name]["light"] == name, run[name]["light"])
        c(f"... which is the one that is lit in the menu", set(lit_choices(folder / f"{name}.png", run[name], presets[1:])) == {name}, lit_choices(folder / f"{name}.png", run[name], presets[1:]))
        c(f"... and the picture is another one", apart("start", name) > 5, f"{apart('start', name):.1f} levels apart on average")
        c(f"... of the same arm, from the same place, in the same style", all(run[name][key] == run["start"][key] for key in ("eye", "heading_deg", "last_sample", "page", "controls", "style")), "")
    c("Daylight and Desk lamp are not the same", apart(*presets[1:]) > 5, f"{apart(*presets[1:]):.1f} levels apart on average")
    differing = sum(one != two for one, two in zip(view["start"], view["back"]))
    c("back in the Studio light every pixel is as it was", run["back"]["light"] == "Studio" and differing == 0, f"{differing} rows differ")

    run = simulate(folder, port, [
        "wait 0.3", "click-on View", pick("Desk lamp"), "state picked", "click-on Home", *BOX, *save_as("dim"), "state saved", "click-on View", pick("Daylight"), "wait 0.1", "state changed",
        *open_world("dim"), "state opened", *NEW, "state new", "quit"], STUDIO)
    c.ran_clean(run)
    c("another light is nothing to save or to undo", (run["picked"]["scene_unsaved"], run["picked"]["undo_steps"]) == ("0", "0") and (run["changed"]["scene_unsaved"], run["changed"]["undo_steps"]) == ("0", run["saved"]["undo_steps"]), (run["picked"]["scene_unsaved"], run["changed"]["scene_unsaved"]))
    c("a world says in which light it was saved", 'light="Desk lamp"' in (folder / "scenes" / "dim" / "scene.xml").read_text(), "")
    c("... so opened it is seen in that", (run["changed"]["light"], run["opened"]["scene"], run["opened"]["light"]) == ("Daylight", "dim", "Desk lamp"), (run["opened"]["scene"], run["opened"]["light"]))
    c("... and a new one in the light that is on", run["new"]["light"] == "Desk lamp", run["new"]["light"])

    for name in presets:
        run = simulate(folder, port, ["wait 0.3", "state s", "quit"], STUDIO + ["--light", name])
        c(f"--light {name!r} starts in it", run.code == 0 and run["s"]["light"] == name, f"exit {run.code}: {run.err[-200:]}")
    run = simulate(folder, port, [], ["--light", "Candle"])
    c("--light with a name there is none of says which there are", run.code == 2 and all(name in run.err for name in presets), f"exit {run.code}: {run.err[-200:]}")


def video(c, root, port):
    """Recording a video of the window: V and the button, the file it leaves, and what happens to one left running."""
    folder = make_folder(root, "video", {"wave": wave(8)})
    videos = folder / "videos"
    run = simulate(folder, port, [
        *PICK_ARM, *plays("wave"), "untick Physics", "click-on Play physics", "click-on View", "wait 0.5", "state before",
        "key v", "wait 0.5", "state filming", "wait 2.5", "state filming_on", "key v", "wait 0.6", "state saved",
        "click-on Video (V)", "wait 1.5", "state filming_again", "click-on Stop video (V)", "wait 0.6", "state saved_again",
        "key v", "wait 1.0", "quit",
    ], STUDIO)
    c.ran_clean(run)
    c("no video is being recorded to begin with", run["before"]["filming"] == "0" and "Video (V)" in controls(run["before"]), run["before"]["filming"])
    filming = run["filming"]
    c("V starts one", filming["filming"] == "1", filming["filming"])
    c("the button becomes Stop video", "Stop video (V)" in controls(filming) and "Video (V)" not in controls(filming), filming["controls"])
    took = number(run["filming_on"], "time") - number(filming, "time")
    pictures = int(run["filming_on"]["video_pictures"]) - int(filming["video_pictures"])
    c("it takes pictures at up to sixty a second", 30 * took < pictures <= 62 * took, f"{pictures} pictures in {took:.2f} s")
    c("the simulator keeps its frame rate while recording", number(run["filming_on"], "fps") > 50, run["filming_on"]["fps"])
    saved = run["saved"]
    c("V again stops it", saved["filming"] == "0" and "Video (V)" in controls(saved), saved["filming"])
    # V came twice, each time between the steps before and after it.
    shortest = between(run["before"], run["filming_on"]) + 0.25 - (between(run["before"], filming) - 0.75)
    longest = between(run["before"], saved) - 0.85 - 0.25
    lengths = [f".mp4 (0:{second:02d})" for second in range(int(shortest - 0.3), int(longest + 0.05) + 1)]
    c("the view says what was saved and how long it is", saved["toast"].startswith("Saved videos/so101-20") and saved["toast"].endswith(tuple(lengths)), (saved["toast"], f"{shortest:.2f} to {longest:.2f} s"))
    c("the button starts one too", run["filming_again"]["filming"] == "1", run["filming_again"]["filming"])
    c("... and stops it", run["saved_again"]["filming"] == "0" and run["saved_again"]["toast"].startswith("Saved videos/"), run["saved_again"]["toast"])
    files = sorted(videos.glob("*.mp4"))
    c("three videos were saved, the last when the simulator quit", len(files) == 3 and "the simulator was closed" in run.out, [f.name for f in files])
    width, height = (int(v) for v in run["before"]["window"].split())
    for file in files:
        data = file.read_bytes()
        c(f"{file.name} is an MPEG-4 file with its index written", data[4:8] == b"ftyp" and b"moov" in data and b"avc1" in data, f"{len(data)} bytes")
    probe = shutil.which("ffprobe")
    if probe and files:
        said = subprocess.run([probe, "-v", "error", "-show_entries", "stream=codec_name,width,height,nb_frames:format=duration", "-of", "default=nw=1", str(files[0])],
                              capture_output=True, text=True).stdout
        facts = dict(line.split("=") for line in said.strip().split("\n") if "=" in line)
        c("it is H.264", facts.get("codec_name") == "h264", facts)
        c("the size of the window, in whole pixels", int(facts["width"]) % width == 0 and int(facts["width"]) * height == int(facts["height"]) * width, facts)
        c("as long as it was recorded for", shortest - 0.3 < float(facts["duration"]) < longest + 0.05, f"{facts['duration']} s, recorded for {shortest:.2f} to {longest:.2f} s")
        c("with every picture taken in it", abs(int(facts["nb_frames"]) - int(saved["video_pictures"])) <= 1, (facts["nb_frames"], saved["video_pictures"]))


def tools(c, root, port):
    """The checks the simulator makes without a window: a recording against the table and against the arm itself, and the solver."""
    folder = make_folder(root, "tools", {"wave": wave(4)})
    demo = STREAMER / "recordings" / "demo.txt"
    if demo.exists():
        done = subprocess.run([str(SIMULATOR), "--check-table", "demo"], capture_output=True, text=True)
        c("--check-table finds the demonstration clear of the table", done.returncode == 0 and "stays clear of the table in all" in done.stdout, done.stdout.strip().split(": ")[-1])
    through = folder / "through.txt"
    samples = []
    for n in range(240):
        pose = list(REST)
        pose[LIFT] = REST[LIFT] + math.radians(60) * n / 239
        samples.append((1000 + n / 120, pose))
    write_recording(through, samples)
    done = subprocess.run([str(SIMULATOR), "--check-table", str(through)], capture_output=True, text=True)
    said = done.stdout.strip().split(": ")[-1]
    c("--check-table finds one that goes through it", done.returncode == 1 and "is in the table in" in said and "deepest" in said, said)
    deepest = float(said.split("deepest ")[1].split(" mm")[0])
    c("... and by a believable amount", 5 < deepest < 300, f"{deepest} mm")
    done = subprocess.run([str(SIMULATOR), "--check-table", "no such recording"], capture_output=True, text=True)
    c("--check-table on a recording that is not there is an error", done.returncode == 1 and "No recording at" in done.stderr, done.stderr.strip()[:80])
    empty = folder / "empty.txt"
    empty.write_text("# so101-angles v1\n")
    done = subprocess.run([str(SIMULATOR), "--check-table", str(empty)], capture_output=True, text=True)
    c("... and so is one with no samples", done.returncode == 1 and "has no samples" in done.stderr, done.stderr.strip()[-40:])

    if demo.exists():
        done = subprocess.run([str(SIMULATOR), "--check-self", "demo"], capture_output=True, text=True)
        c("--check-self finds the demonstration clear of itself", done.returncode == 0 and "stays clear of itself in all" in done.stdout, done.stdout.strip().split(": ")[-1])
    folding = folder / "folding.txt"
    opened = list(REST)
    opened[LIFT], opened[ELBOW] = math.radians(-9.5), math.radians(-48.7)
    samples = [(1000 + n / 120, [a + (b - a) * n / 239 for a, b in zip(REST, opened)]) for n in range(240)]
    for n in range(240):
        pose = list(opened)
        pose[ELBOW] = opened[ELBOW] + (math.radians(97) - opened[ELBOW]) * n / 239
        samples.append((1002 + n / 120, pose))
    write_recording(folding, samples)
    done = subprocess.run([str(SIMULATOR), "--check-self", str(folding)], capture_output=True, text=True)
    said = done.stdout.strip().split(": ")[-1]
    c("--check-self finds one that goes into itself", done.returncode == 1 and "is in itself in" in said and "deepest" in said, said)
    c("... and says which two parts", "base_link" in said and "gripper_link" in said, said)
    deepest = float(said.split("deepest ")[1].split(" mm")[0])
    c("... and by a believable amount", 3 < deepest < 40, f"{deepest} mm")
    done = subprocess.run([str(SIMULATOR), "--check-table", str(folding)], capture_output=True, text=True)
    c("... though it never touches the table", done.returncode == 0 and "stays clear of the table" in done.stdout, done.stdout.strip().split(": ")[-1])
    done = subprocess.run([str(SIMULATOR), "--check-self", "no such recording"], capture_output=True, text=True)
    c("--check-self on a recording that is not there is an error", done.returncode == 1 and "No recording at" in done.stderr, done.stderr.strip()[:80])

    done = subprocess.run([str(SIMULATOR), "--check-ik", "400"], capture_output=True, text=True)
    c("--check-ik passes its own bar", done.returncode == 0, done.stdout.strip()[-200:])
    followed = float(done.stdout.split("all the way in ")[1].split("(")[1].split("%")[0])
    anywhere = float(done.stdout.split("and in ")[1].split("(")[1].split("%")[0])
    c("the solver follows a moving target in at least nine cases in ten", followed >= 90, f"{followed}%")
    c("... and reaches a far-off one nearly always once other starting shapes are tried", anywhere >= 98, f"{anywhere}%")
    c("... never leaving a joint outside its limits", "No joint ever left its limits." in done.stdout, "")
    again = subprocess.run([str(SIMULATOR), "--check-ik", "400"], capture_output=True, text=True)
    c("the check gives the same answer every time", again.stdout == done.stdout, "")

    done = subprocess.run([str(SIMULATOR), "--dump-fk", "--pose", "0", "0", "0", "0", "0", "0"], capture_output=True, text=True)
    lines = done.stdout.strip().split("\n")
    c("--dump-fk prints a name and a 4 by 4 matrix for each of the eight links", done.returncode == 0 and len(lines) == 8 * 5, len(lines))
    c("... with the base at the origin", lines[0] == "base_link" and [float(v) for v in lines[1].split()] == [1, 0, 0, 0], lines[:2])


class PartNow:
    """One part as the state file has it, in centimetres and degrees."""

    def __init__(self, text: str):
        name, shape, size, place, turns, color, middle, flags = text.split(":")
        self.name, self.shape = name, shape
        self.size, self.place, self.turns, self.color, self.middle = ([float(v) for v in words.split()] for words in (size, place, turns, color, middle))
        self.follows_arm, self.is_plain = "follows" in flags, "plain" in flags

    def __eq__(self, other): return vars(self) == vars(other)
    def __repr__(self): return str(vars(self))


def things(state: dict) -> dict:
    return {part.name: part for part in (PartNow(text) for text in state["parts"].split("|") if text)}


class MaterialNow:
    """What one part is made of as the state file has it. Its mass is in kilograms."""

    def __init__(self, text: str):
        self.name, self.material, values, mass, anchored = text.split(":")
        self.friction, self.bounce, self.density = (float(v) for v in values.split())
        self.mass, self.is_anchored = float(mass), anchored == "1"

    def __repr__(self): return str(vars(self))


def materials(state: dict) -> dict:
    return {part.name: part for part in (MaterialNow(text) for text in state["materials"].split("|") if text)}


def parts(state: dict) -> dict:
    """The things that were added to those a new scene has."""
    return {name: part for name, part in things(state).items() if name not in ("SO-101", "table")}


def table_of(state: dict, name: str = "table") -> list[float]:
    """How wide, deep and high it is, and its place."""
    table = things(state)[name]
    return table.size + table.place[:2]


def top_of(state: dict, name: str = "table") -> float:
    """The height of a table's top in the room, whose zero is where the arm stands at first."""
    table = things(state)[name]
    return number(state, "floor_cm") + table.place[2] + table.size[2]


def close_to(got, wanted, within=1e-6) -> bool:
    return len(got) == len(wanted) and max(abs(g - w) for g, w in zip(got, wanted)) <= within


OPEN, NEW = ["click-on World"], ["click-on World", "click-on New", "click-on Home"]
FIELD_OF_VIEW = 38  # degrees, from top to bottom
WRIST_FIELD_OF_VIEW = 60


def typed(field: str, text: str) -> list[str]:
    return [f"click-on {field}", f"type ^{text}", "key enter"]


def save_as(name: str) -> list[str]:
    """From Home, and back to it."""
    return ["click-on World", SCENE_NAME, "wait 0.1", f"type ^{name}", "click-on Save", "wait 0.1", READ, "click-on Home"]


def open_world(name: str) -> list[str]:
    """From Home, and back to it. For when nothing is asked about first."""
    return [*OPEN, "wait 0.1", f"click-on {name}", "click-on Open", "wait 0.1", READ, "click-on Home"]


def from_toolbox(*things: str) -> list[str]:
    """Enter puts what was picked on a free place. A click in the view puts it where the mouse is: see test_placing.py."""
    return ["click-on Toolbox", *(step for thing in things for step in (f"click-on {thing}", "key enter")), "click-on Home"]


def made_of(material: str) -> list[str]:
    return ["click-on Material", f"click-on {material}"]


def table_with(**fields) -> list[str]:
    """Picks the table and types these of its fields."""
    return ["click-on table", *(step for name, value in fields.items() for step in typed("Part " + (name.upper() if len(name) == 1 else name), str(value)))]


SMALL_TABLE = dict(x=0, width=14, depth=14, height=30)
SLAB = dict(width=52, depth=40, height=3, x=9)  # Low enough to have no legs, and small: a part beside it stands on a floor that is in the picture.


def build_parts(c, root, port):
    """The page where a scene is built: adding shapes, and moving, turning, resizing, colouring, naming, copying and deleting them."""
    folder = make_folder(root, "build-parts", {})
    run = simulate(folder, port, [
        "wait 0.3", "wait 0.1", "state empty", *table_with(**SLAB), *BOX, *from_toolbox("Ball", "Cylinder"), "state added",
        "click-on box-1", "state chosen", *typed("Part Y", "-17"), *typed("Part width", "12"), *typed("Part height", "2.5"), "state resized",
        "click-on Keep proportions", *typed("Part width", "6"), "state in_proportion",
        *typed("Part X", "3"), *typed("Part Y", "-15.5"), *typed("Part up", "7"), "state placed", *typed("Part X", "70"), "state in_the_air", "click-on Put down", "state on_floor", "click-on Undo", "click-on Undo",
        "click-on Turn about X", "type ^90", "key tab", "type ^20", "key tab", "type ^-45", "key enter", "state turned",
        "click-on Green", "state green", "click-on More colors", "slide Hue 0.5", "slide Strength 1", "slide Brightness 0", "state own_color",
        "click-on Copy", "state copied", "click-on Copy", "state copied_again", "key delete", "state deleted", "key cmd-z", "state undone",
        PART_NAME, "wait 0.1", "type ^left wall", "key enter", "state named",
        # numbers that cannot be
        "click-on Part width", "type ^900", "state too_wide", "type ^-", "state no_number", "key esc", "state left_alone",
        # the mouse in the view
        "click-on ball-1", "dragpart ball-1 -120 -30", "wait 1.6", "state dragged", "key cmd-z", "state dragged_back",
        "drag 60 400 60 400", "wait 1.6", "state clicked_beside", "dragpart cylinder-1 0 0", "wait 1.6", "state clicked_part",
        "drag 60 400 160 400", "wait 1.6", "state camera_turned",
        "click-on View", "key delete", "state elsewhere", "dragpart ball-1 60 0", "wait 1.6", "state dragged_elsewhere", "quit",
    ], STUDIO)
    c.ran_clean(run)
    empty, added = run["empty"], run["added"]
    c("the page begins with the arm and the table, and nothing else", empty["controls"] == menu(HOME) and list(things(empty)) == ["SO-101", "table"], empty["controls"])
    c("a new scene has nothing to save or undo", (empty["scene_unsaved"], empty["undo_steps"], empty["scene"]) == ("0", "0", ""), empty["scene_unsaved"])
    now = parts(added)
    c("+ Box and the Toolbox add their shapes", [(p.name, p.shape) for p in now.values()] == [("box-1", "box"), ("ball-1", "ball"), ("cylinder-1", "cylinder")], added["parts"])
    c("... each in a colour and a place of its own", len({tuple(p.color) for p in now.values()}) == 3 and len({tuple(p.place) for p in now.values()}) == 3, added["parts"])
    top = top_of(added)
    c("... standing on the table", all(close_to([p.middle[2]], [top + p.size[2] / 2], 1e-4) for p in now.values()), added["parts"])
    c("the newest is the one picked, with its own fields", added["picked"] == "cylinder-1" and {"Copy", "Delete", "Part width", "Turn about Z", "Material", "More colors", "Mass"} <= set(controls(added)), added["controls"])
    c("clicking a part in the list picks it", run["chosen"]["picked"] == "box-1", run["chosen"]["picked"])

    box = lambda name, part="box-1": parts(run[name])[part]
    c("a size is typed in for each side", close_to(box("resized").size, [12, 4, 2.5]), box("resized").size)
    c("... and the part still stands on the table", close_to([box("resized").middle[2]], [top + 1.25], 1e-4), box("resized").middle)
    c("with proportions kept the other sides follow", close_to(box("in_proportion").size, [6, 2, 1.25]), box("in_proportion").size)
    c("a place is typed in", close_to(box("placed").place, [3, -15.5, 7]) and close_to([box("placed").middle[2]], [top + 4 + 0.625], 1e-4), box("placed").middle)
    c("beside the table it stays as high", close_to(box("in_the_air").place, [70, -15.5, 7]) and run["in_the_air"]["picked_hangs"] == "1", box("in_the_air").place)
    c("... and Put down puts it on the floor", close_to([box("on_floor").middle[2]], [top - 3 + 0.625], 1e-3) and run["on_floor"]["picked_hangs"] == "0", box("on_floor").middle)
    c("turns are typed in, and Tab goes to the next", close_to(box("turned").turns, [90, 20, -45]), box("turned").turns)
    c("... and its lowest point stays where it was", box("turned").middle[2] > top + 4 + 0.625, box("turned").middle)
    c("a swatch colours it", box("green").color != box("turned").color, box("green").color)
    c("... and the sliders do", close_to(box("own_color").color, [0.5, 1, 0], 0.02), box("own_color").color)

    copy = box("copied", "box-2")
    c("Copy makes one just like it, beside it", (copy.size, copy.turns, copy.color, copy.shape) == (lambda b: (b.size, b.turns, b.color, b.shape))(box("copied")) and copy.place != box("copied").place, copy)
    c("... and picks it", run["copied"]["picked"] == "box-2" and run["copied_again"]["picked"] == "box-3", run["copied_again"]["picked"])
    c("Delete takes the picked one away", "box-3" not in parts(run["deleted"]) and len(parts(run["deleted"])) == 4, run["deleted"]["parts"])
    c("... and Cmd-Z brings it back as it was", run["undone"]["parts"] == run["copied_again"]["parts"] and run["undone"]["picked"] == "box-3", run["undone"]["parts"])
    c("a part can be named", "left wall" in parts(run["named"]) and run["named"]["picked"] == "left wall", run["named"]["parts"])

    c("a size that cannot be is not taken, and the limits are said", (run["too_wide"]["status"], run["too_wide"]["status_is_warning"]) == ("Part width can be 0.48 to 100.", "1")
      and run["too_wide"]["parts"] == run["named"]["parts"], run["too_wide"]["status"])
    c("... nor is what is no number", run["no_number"]["parts"] == run["named"]["parts"], run["no_number"]["status"])
    c("Esc leaves the field as it was", run["left_alone"]["parts"] == run["named"]["parts"] and run["left_alone"]["editing"] == "0", run["left_alone"]["parts"])

    before, after = box("left_alone", "ball-1"), box("dragged", "ball-1")
    c("a part is dragged with the mouse, and stays on the table", after.place != before.place and after.place[2] == 3 and close_to([after.middle[2]], [before.middle[2]], 1e-6), (before.place, after.place))
    heading, eye = math.radians(number(run["dragged"], "heading_deg")), numbers(run["dragged"], "eye")
    moved = [after.middle[i] - before.middle[i] for i in range(2)]
    to_the_right = moved[0] * math.sin(heading) - moved[1] * math.cos(heading)
    ahead = [after.middle[i] - 100 * eye[i] for i in range(3)]
    pitch = math.radians(number(run["dragged"], "pitch_deg"))
    depth = (ahead[0] * math.cos(heading) + ahead[1] * math.sin(heading)) * math.cos(pitch) + ahead[2] * math.sin(pitch)
    c("... as far to the left as the mouse went", abs(to_the_right / (-120 * depth * 2 * math.tan(math.radians(FIELD_OF_VIEW / 2)) / 800) - 1) < 0.1, (moved, to_the_right, depth))
    c("... which is one step to undo", run["dragged_back"]["parts"] == run["left_alone"]["parts"], run["dragged_back"]["parts"])
    c("... and does not turn the camera", run["dragged"]["heading_deg"] == run["left_alone"]["heading_deg"], run["dragged"]["heading_deg"])
    c("a click beside the parts picks none", run["clicked_beside"]["picked"] == "", run["clicked_beside"]["picked"])
    c("a click on a part picks it, and leaves it where it is", run["clicked_part"]["picked"] == "cylinder-1" and run["clicked_part"]["parts"] == run["dragged_back"]["parts"], run["clicked_part"]["picked"])
    c("dragging beside the parts turns the camera, and the part stays picked", run["camera_turned"]["heading_deg"] != run["clicked_part"]["heading_deg"] and run["camera_turned"]["picked"] == "cylinder-1",
      (run["camera_turned"]["heading_deg"], run["camera_turned"]["picked"]))
    c("on another page neither Delete nor the mouse changes a part", run["elsewhere"]["parts"] == run["dragged_elsewhere"]["parts"] == run["dragged_back"]["parts"], run["dragged_elsewhere"]["parts"])


def home_tools(c, root, port):
    """The four tools in the 3D view: what a click and a drag do with each, and Esc in the middle of a drag."""
    folder = make_folder(root, "home-tools", {})
    drag = lambda across, name: [f"dragpart box-1 {across} 0", "wait 1.6", f"state {name}"]
    picking = [step for tool in ("Select", "Scale", "Rotate") for step in ("key 1", THERE, "click-on Workspace", f"click-on {tool}", *drag(0, tool + "_clicked"), "click-on Workspace", *drag(90, tool + "_dragged"))]
    run = simulate(folder, port, [
        "wait 0.3", "state start", *BOX, *typed("Part X", "28"), "state built", *picking,
        "key 1", THERE, "click-on Move", "click-on Workspace", *drag(90, "moved"), "click-on Undo", "state moved_back",
        "dragpart box-1 90 0", "wait 0.6", "state dragging", "key esc", "wait 0.1", "state given_up", "wait 1.4", "state let_go",
        "click-on Toolbox", *drag(60, "dragged_on_toolbox"), *drag(0, "clicked_on_toolbox"), "quit"], STUDIO)
    c.ran_clean(run)
    built = run["built"]
    c("Move is the tool to begin with", run["start"]["tool"] == "move", run["start"]["tool"])
    for tool in ("Select", "Scale", "Rotate"):
        clicked, dragged = run[tool + "_clicked"], run[tool + "_dragged"]
        c(f"{tool}: a click on a part picks it", (clicked["tool"], clicked["picked"]) == (tool.lower(), "box-1") and clicked["heading_deg"] == built["heading_deg"], (clicked["tool"], clicked["picked"]))
        c(f"{tool}: a drag over a part turns the camera, and picks nothing", dragged["heading_deg"] != clicked["heading_deg"] and dragged["picked"] == "", (dragged["heading_deg"], dragged["picked"]))
        c(f"{tool}: ... and the part stays where it is", clicked["parts"] == dragged["parts"] == built["parts"], dragged["parts"])
    moved = run["moved"]
    c("Move: a drag takes the part along and picks it, and the camera stays", moved["parts"] != built["parts"] and moved["picked"] == "box-1" and moved["heading_deg"] == built["heading_deg"], (moved["parts"], moved["picked"]))
    c("... in one step to undo", run["moved_back"]["parts"] == built["parts"], run["moved_back"]["parts"])
    c("Esc in the middle of a drag puts the part back", run["dragging"]["parts"] != built["parts"] and run["given_up"]["parts"] == built["parts"] and run["given_up"]["undo_steps"] == run["moved_back"]["undo_steps"], run["given_up"]["parts"])
    c("... and what is left of the drag moves neither it nor the camera", (run["let_go"]["parts"], run["let_go"]["heading_deg"]) == (built["parts"], built["heading_deg"]), run["let_go"]["heading_deg"])
    c("parts are dragged with the Toolbox open too, and it stays open", run["dragged_on_toolbox"]["parts"] != built["parts"] and run["dragged_on_toolbox"]["shown"] == "Toolbox", run["dragged_on_toolbox"]["shown"])
    c("... and a click on one shows it on Home", (run["clicked_on_toolbox"]["shown"], run["clicked_on_toolbox"]["picked"]) == ("Home", "box-1"), run["clicked_on_toolbox"]["shown"])


def handles(state: dict) -> dict:
    """Where the handles of the tool are on screen. "+x" is on the side towards the part's x, "x@90" is a place on the ring of the turn about x."""
    named = (words.split() for words in state["handles"].split("|") if words)
    return {name: (float(x), float(y)) for name, x, y in named}


def plus(a, b, times=1): return [x + times * y for x, y in zip(a, b)]
def along(a, b): return sum(x * y for x, y in zip(a, b))
def across(a, b): return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


class Eye:
    """The camera of a state, to work out by itself where a point of the room is on screen. Lengths are in centimetres."""

    def __init__(self, state: dict, traced: str = ""):
        heading, pitch, roll = (math.radians(number(state, f"{traced}{turn}_deg")) for turn in ("heading", "pitch", "roll"))
        self.at = [100 * v for v in numbers(state, f"{traced}eye")]
        self.forward = [math.cos(pitch) * math.cos(heading), math.cos(pitch) * math.sin(heading), math.sin(pitch)]
        level_right = [math.sin(heading), -math.cos(heading), 0]
        level_up = across(level_right, self.forward)
        self.right = plus([v * math.cos(roll) for v in level_right], level_up, math.sin(roll))
        self.up = plus([v * math.cos(roll) for v in level_up], level_right, -math.sin(roll))
        self.width, self.height = number(state, "view_width"), numbers(state, "window")[1]
        self.points_per_slope = self.height / 2 / math.tan(math.radians((WRIST_FIELD_OF_VIEW if state["from_wrist"] == "1" else FIELD_OF_VIEW) / 2))

    def on_screen(self, point) -> list[float]:
        way = plus(point, self.at, -1)
        each = self.points_per_slope / along(way, self.forward)
        return [self.width / 2 + along(way, self.right) * each, self.height / 2 - along(way, self.up) * each]

    def ray(self, spot) -> list[float]:
        slopes = (spot[0] - self.width / 2) / self.points_per_slope, (self.height / 2 - spot[1]) / self.points_per_slope
        return plus(plus(self.forward, self.right, slopes[0]), self.up, slopes[1])


def turned_axes(turns) -> list:
    """The axes of a part in the room, after its turns about the room's x, then y, then z."""
    (cx, sx), (cy, sy), (cz, sz) = ((math.cos(math.radians(t)), math.sin(math.radians(t))) for t in turns)
    return [[cz * cy, sz * cy, -sy], [cz * sy * sx - sz * cx, sz * sy * sx + cz * cx, cy * sx], [cz * sy * cx + sz * sx, sz * sy * cx - cz * sx, cy * cx]]


def pull_side(state: dict, name: str, handle: str, longer: float, carries_arm=False) -> tuple[float, float]:
    """How far across the screen a handle has to be dragged, straight away from its side, to make a box that many centimetres longer there. The bottom of
    the box stays where it is, and its middle over the same spot. If it carries the arm, its top stays instead. Then it must not be turned."""
    part, eye, axis, end = things(state)[name], Eye(state), "xyz".index(handle[1]), 1 if handle[0] == "+" else -1
    axes = turned_axes(part.turns)
    out = [end * v for v in axes[axis]]
    side = plus(part.middle, out, part.size[axis] / 2)
    away = longer / 2 * (1 + out[2] * abs(out[2]) * (-1 if carries_arm else 1))
    pressed = handles(state)[handle]
    beyond = min((n / 100 for n in range(-3000, 3000)), key=lambda cm: math.dist(eye.on_screen(plus(side, out, cm)), pressed))
    begin, to = eye.on_screen(plus(side, out, beyond)), eye.on_screen(plus(side, out, beyond + away))
    return to[0] - begin[0], to[1] - begin[1]


def degrees_between(state: dict, name: str, axis: int, begin, to) -> float:
    """How far a point of a ring goes round when it is dragged from one spot of the screen to another."""
    part, eye = things(state)[name], Eye(state)
    about = [turned_axes([0, part.turns[1], part.turns[2]])[0], turned_axes([0, 0, part.turns[2]])[1], [0, 0, 1]][axis]
    at = []
    for spot in (begin, to):
        ray = eye.ray(spot)
        far = along(plus(part.middle, eye.at, -1), about) / along(ray, about)
        at.append(plus(plus(eye.at, ray, far), part.middle, -1))
    return math.degrees(math.atan2(along(across(at[0], at[1]), about), along(at[0], at[1])))


FROM_SIDES = {"home": ["key 1", THERE], "front": ["key 2", THERE], "side": ["key 3", THERE], "top": ["key 4", THERE], "turned": ["key 1", THERE, "drag 400 90 365 110", "wait 1.6"]}


def scaling(c, root, port):
    """The Scale tool: a handle on each side of the picked part, that takes its side along with the mouse."""
    folder = make_folder(root, "scaling", {})
    boxes = {"upright": [*BOX, *typed("Part X", "14"), *typed("Part Y", "-14"), *typed("Part width", "5"), *typed("Part depth", "4"), *typed("Part height", "3")],
             "turned": [*BOX, *typed("Part X", "14"), *typed("Part Y", "-14"), *typed("Part up", "4"), *typed("Turn about X", "20"), *typed("Turn about Y", "-35"), *typed("Turn about Z", "50")]}
    for size, how in (((1280, 800), "upright"), ((900, 600), "turned")):
        build = boxes[how]
        what = f"{size[0]} x {size[1]}, {how}"
        shown = [step for view, go in FROM_SIDES.items() for step in (*go, f"state {view}")]
        look = simulate(folder, port, ["wait 0.3", *table_with(**SLAB), *build, "click-on Scale", *shown, "quit"], STUDIO + ["--size", *size])
        c.ran_clean(look)
        tries = [(view, handle, (1, -1)[n % 2]) for view in FROM_SIDES for n, handle in enumerate(handles(look[view]))]
        c(f"{what}: each number has a handle from all sides together, and at least two of them from every one",
          {handle[1] for _, handle, _ in tries} == set("xyz") and all(len({handle[1] for handle in handles(look[view])}) >= 2 for view in FROM_SIDES), tries)
        steps, last = [], None
        for view, handle, longer in tries:
            right, down = pull_side(look[view], "box-1", handle, longer)
            steps += [*(FROM_SIDES[view] if view != last else []), f"draghandle {handle} {right:.2f} {down:.2f}", "wait 1.6", f"state {view}{handle}{longer}", "click-on Undo", f"state {view}{handle}{longer}_undone"]
            last = view
        run = simulate(folder, port, ["wait 0.3", *table_with(**SLAB), *build, "click-on Scale", *steps, "quit"], STUDIO + ["--size", *size], timeout=300)
        c.ran_clean(run)
        for view, handle, longer in tries:
            before, after, undone = look[view], run[f"{view}{handle}{longer}"], run[f"{view}{handle}{longer}_undone"]
            was, now, axis = parts(before)["box-1"], parts(after)["box-1"], "xyz".index(handle[1])
            wanted = [side + (longer if i == axis else 0) for i, side in enumerate(was.size)]
            c(f"{what}, {view}: {handle} makes that side {longer} cm longer, as far as the mouse goes, and no other", close_to(now.size, wanted, 0.11), (was.size, now.size))
            c(f"{what}, {view}: {handle} leaves the part where it stands", close_to(now.place + now.turns, was.place + was.turns, 1e-6), (was.place, now.place))
            c(f"{what}, {view}: {handle} does not turn the camera", close_to([number(after, k) for k in ("heading_deg", "pitch_deg")], [number(before, k) for k in ("heading_deg", "pitch_deg")], 1e-4), after["heading_deg"])
            c(f"{what}, {view}: one Undo takes back the drag of {handle}", undone["parts"] == before["parts"] and number(after, "undo_steps") == number(undone, "undo_steps") + 1, undone["parts"])


def scaling_under_arm(c, root, port):
    """What gets higher with the arm on it goes down with the floor, for the arm stays where it is. So it is its bottom that follows the mouse, and not its top."""
    folder = make_folder(root, "scaling-under-arm", {})
    longer = {"table": 4, "table lower": -1, "table deeper": 1, "box under the arm": 2, "second table": 4, "box": 3}
    grips = {"table": "-z", "table lower": "-z", "table deeper": "+y", "box under the arm": "-z", "second table": "+z", "box": "+z"}
    names = {"box under the arm": "box-2", "second table": "table-2", "box": "box-1"}
    under_arm = ["click-on SO-101", *typed("Part up", "12"), *BOX, *typed("Part X", "0"), *typed("Part Y", "0"), *typed("Part width", "16"), *typed("Part depth", "16"), "click-on SO-101", "click-on Put down", "click-on box-2"]
    picks = {"table": ["click-on table"], "table lower": [], "table deeper": [], "second table": [*from_toolbox("Table"), *typed("Part height", "3"), *typed("Part width", "14"), *typed("Part depth", "14"), *typed("Part Y", "34"), *typed("Part X", "9")], "box": ["click-on box-1"], "box under the arm": under_arm}
    for size in ((1280, 800), (900, 600)):
        def steps(pulls: dict) -> list[str]:
            each = [step for name, pick in picks.items() for step in (*pick, "wait 0.2", f"state {name}", *(pulls[name] if pulls else []))]
            return ["wait 0.3", *table_with(**SLAB), *BOX, *typed("Part X", "20"), *typed("Part Y", "-14"), "click-on Scale", *each, "quit"]

        look = simulate(folder, port, steps({}), STUDIO + ["--size", *size])
        c.ran_clean(look)
        pulls = {}
        for name, handle in grips.items():
            right, down = pull_side(look[name], names.get(name, "table"), handle, longer[name], handle == "-z")
            pulls[name] = [f"draghandle {handle} {right:.2f} {down:.2f}", "wait 0.7", f"state {name}_held", "wait 0.9", f"state {name}_after", "click-on Undo", "wait 0.2", f"state {name}_undone",
                           f"draghandle {handle} {right:.2f} {down:.2f}", "wait 0.7", "key esc", "wait 0.9", f"state {name}_given_up"]
        run = simulate(folder, port, steps(pulls), STUDIO + ["--size", *size])
        c.ran_clean(run)
        for name, handle in grips.items():
            what, part = f"{size[0]} x {size[1]}, {name}", names.get(name, "table")
            before, held, after, undone = run[name], run[name + "_held"], run[name + "_after"], run[name + "_undone"]
            was, now, spots = things(before), things(after), handles(before)
            carries_arm, axis = handle == "-z" or name == "table deeper", "xyz".index(handle[1])
            c(f"{what}: the handle for its height is {'below' if carries_arm else 'on top'}, and only there", {spot for spot in spots if spot[1] == "z"} == {"-z" if carries_arm else "+z"}, before["handles"])
            wanted = [side + (longer[name] if i == axis else 0) for i, side in enumerate(was[part].size)]
            c(f"{what}: {handle} makes it {longer[name]} cm longer there, as far as the mouse goes, and nowhere else", close_to(now[part].size, wanted, 0.11), (was[part].size, now[part].size))
            right, down = pull_side(before, part, handle, longer[name], handle == "-z")
            there = plus(spots[handle], (right, down))
            c(f"{what}: the handle is where the mouse went", math.dist(handles(after)[handle], there) < 3, (handles(after)[handle], there))
            c(f"{what}: while it is held no other handle is there", list(handles(held)) == [handle], held["handles"])
            done = (things(held)[part].size[axis] - was[part].size[axis]) / longer[name]
            c(f"{what}: ... and it goes along with the side", 0.2 < done < 0.95 and math.dist(handles(held)[handle], plus(spots[handle], (right * done, down * done))) < 3, (done, handles(held)[handle], spots[handle], there))
            c(f"{what}: the arm stays where it is on the screen", close_to(now["SO-101"].middle, was["SO-101"].middle) and after["eye"] == before["eye"], (was["SO-101"].middle, now["SO-101"].middle))
            goes_down = longer[name] if handle == "-z" else 0
            c(f"{what}: ... and the floor {'goes the other way' if goes_down else 'stays too'}", abs(number(before, "floor_cm") - number(after, "floor_cm") - goes_down) < 0.11, (before["floor_cm"], after["floor_cm"]))
            c(f"{what}: ... and what stands on it is not inside it", not after["inside_each_other"], after["inside_each_other"])
            c(f"{what}: one Undo brings the size and the floor back", (undone["parts"], undone["floor_cm"]) == (before["parts"], before["floor_cm"]) and number(after, "undo_steps") == number(undone, "undo_steps") + 1, (undone["parts"], undone["floor_cm"]))
            given_up = run[name + "_given_up"]
            c(f"{what}: Esc in the middle of a drag does so too", all(given_up[key] == undone[key] for key in ("parts", "floor_cm", "undo_steps")), (given_up["parts"], given_up["floor_cm"], given_up["undo_steps"], undone["undo_steps"]))


def turning(c, root, port):
    """The Rotate tool: three rings around the picked part, one for each number of its rotation."""
    folder = make_folder(root, "turning", {})
    place = [*BOX, *typed("Part X", "14"), *typed("Part Y", "-14"), *typed("Part up", "6"), *typed("Part width", "5")]
    boxes = {"upright": place, "turned": [*place, *typed("Turn about X", "20"), *typed("Turn about Y", "-35"), *typed("Turn about Z", "50")]}
    kLeastFacing = 0.25
    for size, how in (((1280, 800), "upright"), ((900, 600), "turned")):
        build = boxes[how]
        what = f"{size[0]} x {size[1]}, {how}"
        shown = [step for view, go in FROM_SIDES.items() for step in (*go, f"state {view}")]
        look = simulate(folder, port, ["wait 0.3", *table_with(**SLAB), *build, "click-on Rotate", *shown, "quit"], STUDIO + ["--size", *size])
        c.ran_clean(look)
        tries = []
        for view in FROM_SIDES:
            spots = handles(look[view])
            for axis in "xyz":
                there = [int(name[2:]) for name in spots if name[0] == axis]
                c(f"{what}, {view}: the ring about {axis} can be grabbed", len(there) >= 4, there)
                part, eye = parts(look[view])["box-1"], Eye(look[view])
                about = [turned_axes([0, part.turns[1], part.turns[2]])[0], turned_axes([0, 0, part.turns[2]])[1], [0, 0, 1]]["xyz".index(axis)]
                to_part = plus(part.middle, eye.at, -1)
                if abs(along(to_part, about)) / math.hypot(*to_part) < kLeastFacing: continue  # Seen from its edge. That has checks of its own.
                pairs = [(a, b) for a in there for b in ((a + 45) % 360, (a - 90) % 360) if b in there]
                tries += [(view, axis, *pairs[len(pairs) // 2])] if pairs else []
        c(f"{what}: all three rings are tried", {axis for _, axis, _, _ in tries} == set("xyz"), tries)
        steps, last = [], None
        for view, axis, a, b in tries:
            begin, to = handles(look[view])[f"{axis}@{a}"], handles(look[view])[f"{axis}@{b}"]
            steps += [*(FROM_SIDES[view] if view != last else []), f"draghandle {axis}@{a} {to[0] - begin[0]:.2f} {to[1] - begin[1]:.2f}", "wait 1.6", f"state {view}{axis}{a}", "click-on Undo", f"state {view}{axis}{a}_undone"]
            last = view
        run = simulate(folder, port, ["wait 0.3", *table_with(**SLAB), *build, "click-on Rotate", *steps, "quit"], STUDIO + ["--size", *size], timeout=300)
        c.ran_clean(run)
        for view, axis, a, b in tries:
            before, after, undone = look[view], run[f"{view}{axis}{a}"], run[f"{view}{axis}{a}_undone"]
            was, now, i = parts(before)["box-1"], parts(after)["box-1"], "xyz".index(axis)
            begin, to = handles(before)[f"{axis}@{a}"], handles(before)[f"{axis}@{b}"]
            turned = degrees_between(before, "box-1", i, begin, to)
            wanted = [degrees + (turned if k == i else 0) for k, degrees in enumerate(was.turns)]
            c(f"{what}, {view}: the ring about {axis} turns by {turned:.0f} degrees with the mouse, and changes no other number", abs(turned) > 40 and close_to(now.turns, wanted, 1.1), (was.turns, now.turns))
            c(f"{what}, {view}: ... about the middle, with the lowest point as high as before", close_to(now.place + now.size, was.place + was.size, 1e-6), (was.place, now.place))
            c(f"{what}, {view}: ... and not the camera", close_to([number(after, k) for k in ("heading_deg", "pitch_deg")], [number(before, k) for k in ("heading_deg", "pitch_deg")], 1e-4), after["heading_deg"])
            c(f"{what}, {view}: ... in one step to undo", undone["parts"] == before["parts"] and number(after, "undo_steps") == number(undone, "undo_steps") + 1, undone["parts"])


def handles_in_use(c, root, port):
    """What stops the handles of Scale and Rotate, when there are none, and parts for which they are hard to place."""
    folder = make_folder(root, "handles", {"wave": wave(8)})
    at = lambda x, y: [*typed("Part X", str(x)), *typed("Part Y", str(y))]
    size = lambda *sides: [step for field, side in zip(("Part width", "Part depth", "Part height"), sides) for step in typed(field, str(side))]
    from_top = ["key 4", THERE]
    run = simulate(folder, port, [
        "wait 0.3", *BOX, *at(14, -14), "click-on Select", "click-on box-1", "wait 0.1", "state select", "click-on Rotate", "wait 0.1", "state rotate", "click-on Scale", "wait 0.1", "state scale", "dragpart box-1 90 0", "wait 1.6", "state beside_handles",
        *from_top, *size(6, 4, 2), "click-on Keep proportions", "state apart", "draghandle +x 60 0", "wait 1.6", "state together", "click-on Undo", "state together_undone",
        "draghandle +x 60 0", "wait 0.4", "state pulling", "key esc", "wait 0.1", "state given_up", "wait 1.4", "state let_go",
        "click-on Rotate", "draghandle z@0 -30 -60", "wait 0.4", "state swinging", "key esc", "wait 0.1", "state given_up_turn", "wait 1.4",
        "draghandle y@0 40 0", "wait 1.6", "state edge_y", "click-on Undo", "draghandle x@90 0 40", "wait 1.6", "state edge_x", "click-on Undo",
        *typed("Turn about Z", "350"), "draghandle z@0 -30 -60", "wait 1.6", "state past_a_turn",
        "key delete", *BOX, *at(14, -14), *BOX, *at(20, -14), "click-on box-1", "click-on Scale", "draghandle +x 200 0", "wait 1.6", "state stopped",
        "click-on Undo", *size(7.6), "click-on Rotate", "draghandle z@0 -15 -46", "wait 1.6", "state stopped_turn",
        "click-on Undo", *typed("Turn about Z", "355"), "draghandle z@0 -15 -46", "wait 1.6", "state stopped_past_a_turn", "quit"], STUDIO)
    c.ran_clean(run)
    box = lambda name: parts(run[name])["box-1"]
    camera = lambda name: (run[name]["heading_deg"], run[name]["pitch_deg"])
    c("with Select there are no handles", handles(run["select"]) == {} and "Dragging turns the camera" in run["select"]["status"], (run["select"]["handles"], run["select"]["status"]))
    c("Scale has handles, and says what they do", set(handles(run["scale"])) >= {"+x", "+y", "+z"} and "Drag a handle of box-1" in run["scale"]["status"], (run["scale"]["handles"], run["scale"]["status"]))
    c("... but none on the side the part stands on, for that stays where it is", "-z" not in handles(run["scale"]), run["scale"]["handles"])
    c("a drag on the part, but not on a handle, turns the camera", camera("beside_handles") != camera("scale") and box("beside_handles") == box("scale"), (camera("scale"), camera("beside_handles")))
    c("Rotate has rings, and says what they do", {name[0] for name in handles(run["rotate"])} == set("xyz") and "Drag a ring around box-1" in run["rotate"]["status"], run["rotate"]["status"])
    was, now = box("apart").size, box("together").size
    c("with Keep proportions all the sides go along", now[0] > was[0] + 1 and close_to([n / w for n, w in zip(now, was)], [now[0] / was[0]] * 3, 1e-6), (was, now))
    c("... and one Undo brings all of them back", box("together_undone").size == was, run["together_undone"]["parts"])
    c("Esc in the middle of a drag puts the size back", box("pulling").size != was and box("given_up").size == was and box("let_go").size == was, (box("pulling").size, box("given_up").size))
    c("... and what is left of the drag does not turn the camera", camera("let_go") == camera("apart"), camera("let_go"))
    c("... and the turn too", box("swinging").turns != [0, 0, 0] and box("given_up_turn").turns == [0, 0, 0], (box("swinging").turns, box("given_up_turn").turns))
    c("a ring seen from its edge turns the way the mouse goes along it", box("edge_y").turns[1] > 15 and box("edge_y").turns[::2] == [0, 0] and box("edge_x").turns[0] > 15 and box("edge_x").turns[1:] == [0, 0], (box("edge_y").turns, box("edge_x").turns))
    c("a turn past 360 degrees goes on from 0", 5 < box("past_a_turn").turns[2] < 100 and box("past_a_turn").turns[:2] == [0, 0], box("past_a_turn").turns)
    c("a side stops where another part begins", 7.5 < box("stopped").size[0] < 8.01 and "in the way" in run["stopped"]["status"] and not run["stopped"]["inside_each_other"], (box("stopped").size, run["stopped"]["status"]))
    c("... and so does a turn", 2 < box("stopped_turn").turns[2] < 12 and not run["stopped_turn"]["inside_each_other"], (box("stopped_turn").turns, run["stopped_turn"]["status"]))
    c("... on the way past 360 degrees too", 2 < box("stopped_past_a_turn").turns[2] < 12 and not run["stopped_past_a_turn"]["inside_each_other"], box("stopped_past_a_turn").turns)

    write_stl(folder / "flat.stl", [((0, 0, 0), (60, 0, 0), (60, 40, 0)), ((0, 0, 0), (60, 40, 0), (0, 40, 0))])
    both = lambda name: ["click-on Scale", "wait 0.1", f"state {name}_scale", "click-on Rotate", "wait 0.1", f"state {name}_rotate"]
    for window in ((1280, 800), (900, 600)):
        run = simulate(folder, port, [
            "wait 0.3", *BOX, *at(14, -14), *size(0.1, 0.1, 0.1), *both("tiny"), *from_top, *both("tiny_top"), "key 2", THERE, *both("tiny_front"), "key 1", THERE, "click-on Scale", "draghandle +z 0 -40", "wait 1.6", "state tiny_grown",
            *size(4, 4, 4), "click-on Rotate", *typed("Turn about Y", "90"), *both("same_axis"), f"drop {folder / 'flat.stl'}", "wait 0.1", READ, *both("flat"),
            "click-on SO-101", *both("robot"), "click-on Rotate", "draghandle z@0 60 -60", "wait 1.6", "state robot_turned", "click-on Undo", *table_with(width=150, depth=100, height=3), *both("large"), "quit"], STUDIO + ["--size", *window])
        c.ran_clean(run)
        what = f"{window[0]} x {window[1]}"
        for name in ("tiny_scale", "tiny_top_scale", "tiny_front_scale", "large_scale"):
            spots, wide = handles(run[name]), number(run[name], "view_width")
            nearest = min(math.dist(a, b) for i, a in enumerate(spots.values()) for b in list(spots.values())[i + 1:])
            c(f"{what}, {name}: no handle lies on another one", len(spots) >= 4 and nearest >= 20, (nearest, spots))
            c(f"{what}, {name}: all of them are in the view", all(10 < x < wide - 10 and 10 < y < window[1] - 10 for x, y in spots.values()), spots)
        for name in ("tiny_rotate", "tiny_top_rotate", "tiny_front_rotate", "same_axis_rotate", "robot_rotate", "large_rotate"):
            count = {axis: sum(spot[0] == axis for spot in handles(run[name])) for axis in "xyz"}
            c(f"{what}, {name}: each ring can be grabbed", min(count.values()) >= 4, count)
        c(f"{what}: a tiny part grows with the mouse", parts(run["tiny_grown"])["box-1"].size[2] > 1, parts(run["tiny_grown"])["box-1"].size)
        c(f"{what}: a flat side has no handle, and the others have", {name[1] for name in handles(run["flat_scale"])} == set("xy"), run["flat_scale"]["handles"])
        c(f"{what}: an SO-101 has none, and it is said why", handles(run["robot_scale"]) == {} and "has one size" in run["robot_scale"]["status"], (run["robot_scale"]["handles"], run["robot_scale"]["status"]))
        turned = things(run["robot_turned"])["SO-101"].turns
        c(f"{what}: but it can be turned", abs(turned[2]) > 5 and turned[:2] == [0, 0], turned)

    run = simulate(folder, port, [
        "wait 0.3", *BOX, *at(14, -14), *plays_on_arm(), "wait 2",
        "click-on table", *both("locked"), "click-on SO-101", *both("locked_robot"), "click-on box-1", "click-on Scale", "draghandle +z 0 -40", "wait 0.4", "state pulling", "key esc", "wait 0.1", "state escape", "wait 1", "state after", "wait-for motors_on 0 15", "quit"], STUDIO)
    c.ran_clean(run)
    c("the table and the robot have no handles while the arm is at work", all(handles(run[name]) == {} for name in ("locked_scale", "locked_rotate", "locked_robot_scale", "locked_robot_rotate")), run["locked_scale"]["handles"])
    c("Esc in the middle of a drag stops the arm first", (run["pulling"]["motors_on"], run["pulling"]["asked_to_finish"], run["escape"]["asked_to_finish"]) == ("1", "0", "1") and parts(run["escape"])["box-1"].size[2] >= parts(run["pulling"])["box-1"].size[2] > 4, (run["escape"]["asked_to_finish"], run["escape"]["parts"]))

    typed_then_pressed = lambda up, handle, name: ["click-on Part up", f"type ^{up}", f"draghandle {handle}", "wait 0.4", "key esc", "wait 0.1", f"state {name}", "wait 1.2"]
    run = simulate(folder, port, ["wait 0.3", *table_with(**SLAB), *BOX, *at(14, -14), "state before", "click-on Scale", *typed_then_pressed(3.5, "+x 0 0", "scale"), "click-on Rotate", *typed_then_pressed(4, "z@0 0 0", "rotate"), "quit"], STUDIO)
    c.ran_clean(run)
    for i, (name, up) in enumerate({"scale": 3.5, "rotate": 4}.items()):
        steps = number(run[name], "undo_steps") - number(run["before"], "undo_steps")
        c(f"{name}: Esc while a handle is pressed keeps the number that was typed before", parts(run[name])["box-1"].place[2] == up and steps == i + 1 and run[name]["picked"] == "box-1", (parts(run[name])["box-1"].place, steps, run[name]["picked"]))


def tree(state: dict) -> list[str]:
    """The rows of the Explorer that are in sight."""
    on_page = controls(state)
    return [label for label in on_page[on_page.index("Explorer") + 1:on_page.index("Properties")] if label != "Save"]


JOINTS = SERVOS.split("|")


def explorer(c, root, port):
    """The Explorer: the scene as a tree, with the joints of each robot, and a search. Below it are the properties of what is picked."""
    folder = make_folder(root, "explorer", {})
    whole_tree = ["wheel 1000 330 -40", "wait 0.2"]
    run = simulate(folder, port, [
        "wait 0.3", "state start", "click-on SO-101", "state robot", "click-on SO-101", "state robot_open", *whole_tree, "state robot_open_end", "click-on Elbow", "state joint", "key delete", "state joint_after_delete", "click-on SO-101", "state robot_again", "click-on SO-101", "wait 0.1", "state folded",
        *from_toolbox("Ball", "SO-101"), "click-on Workspace", "click-on SO-101-2", "click-on SO-101-2", "click-on Elbow of SO-101-2", *whole_tree, "state other_joint", "click-on SO-101-2", "click-on SO-101-2",
        SEARCH, "wait 0.1", "type ^BA", "state found", "click-on ball-1", "state found_picked", SEARCH, "wait 0.1", "type ^elb", "state joints_found", "type ^no such thing", "state none", "key esc", "state cleared",
        "click-on Transform", "state section_folded", "click-on Transform", "click-on Anchor", "state anchored", "click-on Undo", "state unanchored", "quit"], STUDIO)
    c.ran_clean(run)
    start, robot, joint = run["start"], run["robot"], run["joint"]
    c("the tree begins with the scene, the robot and the table", tree(start) == ["Workspace", "SO-101", "table"], tree(start))
    c("... and says what the table is and what the robot does", says(start, "Holds still") and says(start, "Table"), texts(start))
    c("nothing is picked, so below it are the recordings of the world", in_section(start, "Recordings of this world") == WITH_A_RECORDING.split("|") and "Transform" not in controls(start), start["controls"])
    c("a click on a robot picks it", robot["picked"] == "SO-101" and tree(robot) == ["Workspace", "SO-101", "table"], tree(robot))
    c("... another one opens it", run["robot_open"]["picked"] == "SO-101" and tree(run["robot_open"])[:2] + tree(run["robot_open_end"])[-4:] == ["Workspace", "SO-101", *JOINTS[-3:], "table"], (tree(run["robot_open"]), tree(run["robot_open_end"])))
    c("... and it shows its own properties", {"Move", *JOINTS, "Appearance", "Plain", "Transform", "Part X", "Turn about Z", "Real arm"} <= set(controls(robot)) and not {"Part width", "Material", "Mass in grams", "Weight"} & set(controls(robot)), robot["controls"])
    c("a joint shows its angle", joint["picked"] == "SO-101" and "Elbow" in in_section(joint, "Move") and any(re.fullmatch(r"-?\d+°", text.words) for text in texts(joint)), joint["controls"])
    c("Delete does not take the robot away when a joint is picked", "SO-101" in things(run["joint_after_delete"]) and "cannot" not in run["joint_after_delete"]["status"], run["joint_after_delete"]["status"])
    c("a click on the robot goes back to all of it", "Delete" in controls(run["robot_again"]) and "Delete" not in controls(joint), run["robot_again"]["controls"])
    c("... and another one folds it", tree(run["folded"]) == ["Workspace", "SO-101", "table"], tree(run["folded"]))
    c("each robot has joints of its own", run["other_joint"]["picked"] == "SO-101-2" and "Elbow of SO-101-2" in tree(run["other_joint"]) and "Elbow" not in tree(run["other_joint"]), tree(run["other_joint"]))
    c("the search finds by a part of the name, in capitals or not", tree(run["found"]) == ["ball-1"], tree(run["found"]))
    c("... and what it finds can be picked", run["found_picked"]["picked"] == "ball-1", run["found_picked"]["picked"])
    c("it finds the joints of robots that are not open, and says whose they are", tree(run["joints_found"]) == ["Elbow", "Elbow of SO-101-2"] and says(run["joints_found"], "SO-101-2"), tree(run["joints_found"]))
    c("where there is nothing it says so", tree(run["none"]) == [] and says(run["none"], "Nothing by that name."), tree(run["none"]))
    c("Esc empties the search", tree(run["cleared"]) == ["Workspace", "SO-101", "table", "ball-1", "SO-101-2"], tree(run["cleared"]))
    c("a section folds, and the others stay", "Part X" not in controls(run["section_folded"]) and {"Transform", "Material", "Weight"} <= set(controls(run["section_folded"])), run["section_folded"]["controls"])
    c("... and opens again", "Part X" in controls(run["anchored"]), run["anchored"]["controls"])
    ball = lambda name: materials(run[name])["ball-1"].is_anchored
    c("Anchor holds a part where it is, and the button becomes Unanchor", ball("anchored") and "Unanchor" in controls(run["anchored"]), run["anchored"]["controls"])
    c("... and undo lets go of it", not ball("unanchored") and "Anchor" in controls(run["unanchored"]), run["unanchored"]["controls"])


def tiles(state: dict) -> list[str]:
    """What the Toolbox offers."""
    shown = controls(state)
    offered = shown[len(PHYSICS_BAR.split("|")):shown.index("Home")]
    return [label for label in offered if label not in ("Shapes", "Containers", "Things that open", "Controls", "Things")]


def toolbox(c, root, port):
    """The Toolbox: a tile for each thing that can be added, and a search."""
    folder = make_folder(root, "toolbox", {})
    shapes, containers, others = ["Box", "Ball", "Cylinder"], ["Cup", "Bin"], ["Table", "SO-101", "STL file"]
    openables, settable = ["Box with lid", "Cabinet with door", "Cabinet with drawer"], ["Push button", "Switch", "Knob"]
    added = {"Box": "box-1", "Ball": "ball-1", "Cylinder": "cylinder-1", "Cup": "cup-1", "Bin": "bin-1", "Box with lid": "box-with-lid-1", "Cabinet with door": "door-cabinet-1", "Cabinet with drawer": "drawer-cabinet-1", "Push button": "button-1", "Switch": "switch-1", "Knob": "knob-1",
             "Table": "table-2", "SO-101": "SO-101-2"}
    look = lambda words, name: [TOOLBOX_SEARCH, "wait 0.1", f"type ^{words}", f"state {name}"]
    for size, wheel in (((1280, 800), "wheel 1000"), ((900, 600), "wheel 640")):
        run = simulate(folder, port, [
            "wait 0.3", "click-on Toolbox", "wait 0.1", "state start", f"{wheel} 400 -40", "wait 0.2", "state start_end", f"{wheel} 400 40", "wait 0.2", *(step for tile in added for step in (f"click-on {tile}", "key enter", "wait 0.1", f"state {added[tile]}")), "key cmd-z", "state undone",
            "click-on Home", "state home", f"{wheel} 330 40", "wait 0.2", "state home_top", f"{wheel} 330 -5", "wait 0.2", "state home_middle", "click-on Toolbox", *look(" bA ", "ball"), "click-on Ball", "key enter", "wait 0.1", "state another_ball", *look("l", "l"), *look("so-1", "robot"), *look("no such thing", "none"),
            "click-on Home", "click-on Toolbox", "wait 0.1", "state none_later", TOOLBOX_SEARCH, "key esc", "state escaped", *look("cyl", "cylinder"), *look("<", "emptied"), "quit"], STUDIO + ["--size", *size])
        c.ran_clean(run)
        what = f"{size[0]} x {size[1]}"
        start = run["start"]
        c(f"{what}: shapes come first, then containers, then what opens, then what can be set, then things", tiles(start) == shapes + containers + openables + settable + others and all(says(start, heading) or says(run["start_end"], heading) for heading in ("Shapes", "Containers", "Things that open", "Controls", "Things")), start["controls"])
        steps = [number(start, "undo_steps")] + [number(run[name], "undo_steps") for name in added.values()]
        c(f"{what}: each tile is one undo step", [b - a for a, b in zip(steps, steps[1:])] == [1] * len(added), steps)
        for before, name in zip([None, *added.values()], added.values()):
            now = run[name]
            c(f"{what}: the tile adds {name}, and picks it", set(things(now)) - set(things(run[before] if before else start)) == {name} and now["picked"] == name and now["shown"] == "Toolbox", (now["parts"], now["picked"]))
            c(f"{what}: ... and says so", now["toast"] == f"Added {name}.", now["toast"])
        c(f"{what}: each gets a free place", not run["SO-101-2"]["inside_each_other"], run["SO-101-2"]["inside_each_other"])
        c(f"{what}: the last one is undone from here", set(things(run["undone"])) == set(things(run["table-2"])), run["undone"]["parts"])
        c(f"{what}: Home shows the others", {"box-1", "ball-1", "cylinder-1", "cup-1", "bin-1", "table-2", *(added[name] for name in openables + settable)} <= {row for state in ("home", "home_top", "home_middle") for row in tree(run[state])}, [tree(run[state]) for state in ("home", "home_top", "home_middle")])
        c(f"{what}: the search finds a part of the name, in capitals or not and with spaces around it", tiles(run["ball"]) == ["Ball"] and says(run["ball"], "Shapes"), run["ball"]["controls"])
        c(f"{what}: ... and hides a heading with nothing under it", not says(run["ball"], "Containers") and not says(run["ball"], "Things"), texts(run["ball"]))
        c(f"{what}: what it finds can be added", run["another_ball"]["picked"] == "ball-2" and tiles(run["another_ball"]) == ["Ball"], run["another_ball"]["picked"])
        c(f"{what}: it finds in several groups", tiles(run["l"]) == ["Ball", "Cylinder", "Box with lid", "Table", "STL file"], run["l"]["controls"])
        c(f"{what}: ... and in the last alone", tiles(run["robot"]) == ["SO-101"] and not says(run["robot"], "Shapes"), run["robot"]["controls"])
        for name in ("none", "none_later"):
            c(f"{what}, {name}: where there is nothing it says so", tiles(run[name]) == [] and says(run[name], "Nothing by that name.") and not says(run[name], "Shapes"), texts(run[name]))
        for name in ("escaped", "emptied"):
            c(f"{what}, {name}: all of them are back", tiles(run[name]) == shapes + containers + openables + settable + others and says(run[name], "Search the Toolbox"), run[name]["controls"])
        for name, state in run.states.items(): is_tidy(c, f"{what}, {name}", state)


GRAVITY = {"Space": 0, "Moon": 1.6, "Earth": 9.8, "Jupiter": 24.8}


def lit_choices(picture: pathlib.Path, state: dict, labels) -> list[str]:
    """Which of these choices of the menu have the lighter back of the one that is on."""
    width, _, rows = png_pixels(picture)
    scale = width / numbers(state, "window")[0]
    lit = []
    play = next((text for text in texts(state) if text.words == "Play"), None)
    for text in texts(state):
        if text.words not in labels or play and abs(text.top - play.top) < 10: continue
        x, y = int((text.left - 5) * scale), int((text.top + text.bottom) / 2 * scale)
        if sum(rows[y][3 * x:3 * x + 3]) > 3 * 0x2A: lit.append(text.words)
    return lit


def world(c, root, port):
    """Gravity and the speed of time stand beside Play. Gravity is saved with the scene. The speed of time is saved too, but is no change to save."""
    folder = make_folder(root, "world", {})
    others = ["2×", "½×", "¼×"]
    gravities, speeds = "click-on Gravity like on", "click-on Speed"
    for size in ((1280, 800), (900, 600)):
        look = lambda name: ["wait 0.1", f"shot {name}", "wait 0.2", f"state {name}"]
        run = simulate(folder, port, [
            "wait 0.3", "click-on World", speeds, "wait 0.1", "state page_top", speeds, gravities, *look("start"),
            *(step for place in GRAVITY for step in (f"click-on {place}", "wait 0.1", f"state {place}_closed", gravities, *look(place))), "slide Gravity 0.5", *look("half"), "slide Gravity 0", "state least", "slide Gravity 1", "state most", gravities,
            "key cmd-z", "state undone_1", "key cmd-z", "state undone_2", "key cmd-z", "state undone_3", *(step for label in others for step in (speeds, f"click-on {label}")), "wait 0.2", "state others", "quit"], STUDIO + ["--size", *size])
        c.ran_clean(run)
        what = f"{size[0]} x {size[1]}"
        gravity = lambda name: number(run[name], "gravity")
        shows = lambda name, metres: sum(text.words == f"{metres:.1f} m/s²" for text in texts(run[name])) == (2 if metres in GRAVITY.values() else 1)
        c(f"{what}: a scene begins with the gravity of the Earth", gravity("start") == 9.8 and shows("start", 9.8) and run["start"]["scene_unsaved"] == "0", run["start"]["gravity"])
        c(f"{what}: ... and shows that", lit_choices(folder / "start.png", run["start"], GRAVITY) == ["Earth"], lit_choices(folder / "start.png", run["start"], GRAVITY))
        for place, metres in GRAVITY.items():
            c(f"{what}: {place} has its gravity", gravity(place) == metres and shows(place, metres), run[place]["gravity"])
            c(f"{what}: ... and is the one that is lit", lit_choices(folder / f"{place}.png", run[place], GRAVITY) == [place], lit_choices(folder / f"{place}.png", run[place], GRAVITY))
            c(f"{what}: ... and stands beside Play once the list is closed", says(run[f"{place}_closed"], place) and "Gravity" not in controls(run[f"{place}_closed"]), texts(run[f"{place}_closed"])[:6])
        c(f"{what}: another gravity makes it a scene to save", run["Moon"]["scene_unsaved"] == "1", run["Moon"]["scene_unsaved"])
        c(f"{what}: the slider goes from 0 to 25 in steps of 0.1", (gravity("least"), gravity("most")) == (0, 25) and abs(gravity("half") - 12.5) < 0.6 and close_to([gravity("half") * 10], [round(gravity("half") * 10)], 1e-6), [gravity(name) for name in ("least", "half", "most")])
        c(f"{what}: with a gravity that no place has, none is lit", lit_choices(folder / "half.png", run["half"], GRAVITY) == [], lit_choices(folder / "half.png", run["half"], GRAVITY))
        c(f"{what}: each drag of the slider is one step to undo", [gravity(f"undone_{n}") for n in (1, 2, 3)] == [0, gravity("half"), 24.8], [gravity(f"undone_{n}") for n in (1, 2, 3)])
        c(f"{what}: the speed of time can be picked, and there is no graph", set(others) <= set(controls(run["page_top"])) and not {"Graph", "Height"} & set(controls(run["page_top"])) and not says(run["start"], "Not ready yet"), texts(run["start"]))
        same = [key for key in run["undone_3"] if key in ("page", "shown", "parts", "gravity", "undo_steps", "controls", "source", "status")]
        c(f"{what}: the speed of time changes nothing in the scene", all(run["others"][key] == run["undone_3"][key] for key in same) and len(same) >= 7, {key: run["others"][key] for key in same if run["others"][key] != run["undone_3"][key]})
        c(f"{what}: time goes at its usual speed until another is picked", (run["start"]["time_speed"], run["others"]["time_speed"]) == ("1", "0.25"), (run["start"]["time_speed"], run["others"]["time_speed"]))
        c(f"{what}: ... and the one that is picked stands beside Play", says(run["start"], "Speed 1×") and says(run["others"], "Speed ¼×"), texts(run["others"])[:6])
        for name, state in run.states.items(): is_tidy(c, f"{what}, {name}", state)

    run = simulate(folder, port, [
        "wait 0.3", gravities, "click-on Moon", *save_as("on the moon"), "state saved", gravities, "click-on Jupiter", "click-on Toolbox", "key cmd-z", "state undone_on_toolbox",
        "click-on World", gravities, "click-on Jupiter", "click-on Home", "click-on Undo", "state undone_on_home", *NEW, "state new", *open_world("on the moon"), "wait 0.1", "state opened", "quit"], STUDIO)
    c.ran_clean(run)
    c("the scene is saved with its gravity", run["saved"]["scene_unsaved"] == "0" and 'gravity="1.6' in (folder / "scenes" / "on the moon" / "scene.xml").read_text(), run["saved"]["scene_unsaved"])
    c("Undo on the Toolbox takes back the gravity", number(run["undone_on_toolbox"], "gravity") == 1.6 and run["undone_on_toolbox"]["shown"] == "Toolbox", run["undone_on_toolbox"]["gravity"])
    c("... and the button on Home does", number(run["undone_on_home"], "gravity") == 1.6 and run["undone_on_home"]["scene_unsaved"] == "0", run["undone_on_home"]["gravity"])
    c("a new scene has the gravity of the Earth", number(run["new"], "gravity") == 9.8, run["new"]["gravity"])
    c("... and the saved one has its own again", number(run["opened"], "gravity") == 1.6 and says(run["opened"], "Moon") and run["opened"]["scene_unsaved"] == "0", run["opened"]["gravity"])


def home_many_parts(c, root, port):
    """A scene with as many parts as there can be, all with long names: the tree scrolls, by itself too, and every word has room."""
    folder = make_folder(root, "home-many", {})
    run = simulate(folder, port, ["wait 0.3", *table_with(**SLAB), *BOX, "click-on Save", "wait 0.1", READ, "state saved", "quit"], STUDIO)
    c.ran_clean(run)
    saved = (folder / "scenes" / "world-01" / "scene.xml").read_text()
    box = re.search(r'<part name="box-1".*?/>', saved, re.S).group(0)
    names = [f"Wide wooden workbench block number {n:03d}" for n in range(1, 119)]
    at = lambda n: (f"{-0.6 + 0.05 * (n % 12):.3f}", f"{0.3 + 0.05 * (n // 12):.3f}")
    placed = lambda n, name: re.sub(r' up="[^"]*"', ' up="0"', re.sub(r' y="[^"]*"', f' y="{at(n)[1]}"', re.sub(r' x="[^"]*"', f' x="{at(n)[0]}"', box.replace("box-1", name))))
    (folder / "scenes" / "many").mkdir()
    (folder / "scenes" / "many" / "scene.xml").write_text(saved.replace(box, "\n".join(placed(n, name) for n, name in enumerate(names))))
    for size, over_tree in (((1280, 800), "1000 400"), ((900, 600), "640 400")):
        run = simulate(folder, port, [
            "wait 0.3", *open_world("many"), "wait 0.2", "state top", f"wheel {over_tree} -20", "wait 0.2", "state middle", f"wheel {over_tree} -400", "wait 0.2", "state bottom",
            f"click-on {names[-1]}", "state last_picked", f"wheel {over_tree} 400", "wait 0.2", "state top_again", "click-on Copy", "state full", "key delete", "click-on Undo", "wait 0.2", "state scrolled_by_itself",
            SEARCH, "wait 0.1", "type ^number 07", "state found", "click-on More", f"wheel {over_tree.split()[0]} 130 -400", "wait 0.2", "state page_end", "quit"], STUDIO + ["--size", *size])
        c.ran_clean(run)
        what = f"{size[0]} x {size[1]}"
        c(f"{what}: all 120 are there", len(things(run["top"])) == 120 and not run["top"]["inside_each_other"], (len(things(run["top"])), run["top"]["status"]))
        c(f"{what}: the tree shows the first of them", tree(run["top"])[:4] == ["Workspace", "SO-101", "table", names[0]], tree(run["top"]))
        c(f"{what}: the wheel over the tree goes on through them", tree(run["middle"]) and set(tree(run["middle"])) <= set(names) and names[0] not in tree(run["middle"]), tree(run["middle"]))
        c(f"{what}: ... to the last one", tree(run["bottom"])[-1] == names[-1], tree(run["bottom"]))
        again = tree(run["top_again"])
        c(f"{what}: ... and back", len(again) >= 4 and again == tree(run["top"])[:len(again)], again)
        heads = [[text.top for text in texts(run[name]) if text.words == "Explorer"] for name in ("top", "middle", "bottom")]
        c(f"{what}: ... while the page stays", heads[0] and heads[0] == heads[1] == heads[2], heads)
        c(f"{what}: no more than 120 can be added", len(things(run["full"])) == 120 and "120 parts at most" in run["full"]["status"], run["full"]["status"])
        c(f"{what}: a part that is picked elsewhere comes into sight", run["scrolled_by_itself"]["picked"] == names[-1] and names[-1] in tree(run["scrolled_by_itself"]), tree(run["scrolled_by_itself"]))
        c(f"{what}: the search finds those with 07 in their number, and shows them from the first", len(tree(run["found"])) >= 5 and tree(run["found"]) == names[69:69 + len(tree(run["found"]))], tree(run["found"]))
        c(f"{what}: a long name ends in dots", any(text.words.startswith("Wide wooden") and text.words.endswith("...") for text in texts(run["top"])), "")
        c(f"{what}: the page can be scrolled down to the last property", says(run["page_end"], "Anchored") and "Density" in controls(run["page_end"]), texts(run["page_end"])[-6:])
        for name, state in run.states.items(): is_tidy(c, f"{what}, {name}", state)


def home_tidy(c, root, port):
    """Everything that Home can show, in a big and in a small window: no word is cut off, and all of it can be scrolled to."""
    folder = make_folder(root, "home-tidy", {"wave": wave(4), "lap": wave(4)})
    for size, over_page in (((1280, 800), "1000 130"), ((900, 600), "640 130")):
        end = lambda name: [f"wheel {over_page} -400", "wait 0.2", f"state {name}_end", f"wheel {over_page} 400", "wait 0.2"]
        run = simulate(folder, port, [
            "wait 0.3", "state scene", *end("scene"), *BOX, "state box", *end("box"), "click-on More", "click-on More colors", "click-on Material", "state box_open", *end("box_open"), "key esc",
            "click-on table", "wait 0.1", "state table", *end("table"), "click-on SO-101", "state robot", *end("robot"), "click-on Real arm", "wait 0.1", "state real_arm", *end("real_arm"), *plays("wave"), "state plays", *end("plays"), "click-on Grab a thing", "wait 0.1", "state grab_list",
            "click-on SO-101", "click-on Wrist flex", "state joint", *end("joint"),
            "click-on World", "wait 0.1", "state choosing", "quit"], STUDIO + ["--size", *size])
        c.ran_clean(run)
        what = f"{size[0]} x {size[1]}"
        for name, state in run.states.items(): is_tidy(c, f"{what}, {name}", state)
        for name, last in {"scene": "Delete", "box": "Anchored", "box_open": "Anchored", "table": "Anchored", "real_arm": "Move the real arm"}.items():
            c(f"{what}, {name}: the end of the page can be reached", says(run[name + "_end"], last), texts(run[name + "_end"])[-4:])


def build_colors(c, root, port):
    """A part looks the colour that is picked for it."""
    folder = make_folder(root, "build-colors", {})
    names = ["Red", "Orange", "Yellow", "Green", "Blue", "Purple", "White", "Black"]
    on_the_top = (575, 528)
    steps = ["wait 0.5", *BOX, *typed("Part X", "20"), *typed("Part Y", "0"), *typed("Part width", "9"), *typed("Part depth", "9")]
    for name in names: steps += [f"click-on {name}", "wait 0.2", f"state {name}", f"shot {name}", "wait 0.1"]
    run = simulate(folder, port, [*steps, "quit"], STUDIO)
    c.ran_clean(run)
    for name in names:
        width, _, rows = png_pixels(folder / f"{name}.png")
        x, y = (at * width // 1280 for at in on_the_top)
        seen, picked = rows[y][3 * x:3 * x + 3], [255 * v for v in colorsys.hsv_to_rgb(*parts(run[name])["box-1"].color)]
        c(f"{name}: lit from above it is that colour, near enough", max(abs(a - b) for a, b in zip(seen, picked)) < 50, (tuple(seen), picked))


def build_materials(c, root, port):
    """What a part is made of: its numbers, its mass and its look, undo, saving, and that nothing else is in the way of a change."""
    folder = make_folder(root, "build-materials", {"wave": wave(20)})
    whole = lambda name: ["wait 0.3", "wait-for traced done 60", f"state {name}", f"shot {name}", "wait 0.2"]
    run = simulate(folder, port, [
        "wait 0.3", *BOX, "click-on More", "wheel 1000 600 -400", *whole("plastic"), *made_of("Rubber"), *whole("rubber"), "slide Friction 0.6", "wait 1", "state smoother",
        "click-on Undo", "click-on Undo", *whole("undone"),
        *made_of("Metal"), *typed("Part width", "8"), "state bigger", "slide Friction 0.6", "state by_hand", *made_of("Ice"), "click-on Save", READ, "state saved", *NEW, "state new",
        *open_world("world-01"), "state opened", "quit"])
    c.ran_clean(run)
    now = lambda name, part="box-1": materials(run[name])[part]
    plastic, rubber, bigger = now("plastic"), now("rubber"), now("bigger")
    c("a new part is of plastic, and is not anchored", (plastic.material, plastic.friction, plastic.bounce, plastic.density, plastic.is_anchored) == ("Plastic", 0.4, 0.3, 620, False), plastic)
    c.near("... and weighs what 4 x 4 x 4 cm of it do", plastic.mass, 0.03968, 1e-7)
    c("the table is of oak, and is anchored, but the robot is not", now("plastic", "table").material == "Oak" and now("plastic", "table").is_anchored and not now("plastic", "SO-101").is_anchored, run["plastic"]["materials"])
    c("rubber has its own friction and bounce", (rubber.material, rubber.friction, rubber.bounce) == ("Rubber", 0.9, 0.75), rubber)
    c.near("... and weighs more", rubber.mass, 0.0704, 1e-7)
    scene = {}
    for name in ("plastic", "rubber", "undone"):
        width, height, rows = png_pixels(folder / f"{name}.png")
        scene[name] = [row[:3 * (width * 840 // 1280)] for row in rows[height * 50 // 800:height * 690 // 800]]  # between the chips and the message over the view
    c("it looks different, so the picture is traced anew", int(run["rubber"]["traces_started"]) > int(run["plastic"]["traces_started"]) and scene["rubber"] != scene["plastic"], run["rubber"]["traces_started"])
    c("with another friction it does not, so the picture stays", now("smoother").friction == 0.6 and run["smoother"]["traces_started"] == run["rubber"]["traces_started"] and run["smoother"]["traced"] == "done", run["smoother"]["traces_started"])
    c("undo brings the plastic back", run["undone"]["materials"] == run["plastic"]["materials"], run["undone"]["materials"])
    # Every pixel, because both pictures are of one run. Between runs a finished picture differs in up to 84 pixels by 1 of 255.
    c("... and the picture it had", scene["undone"] == scene["plastic"], "another picture")
    c.near("a bigger part weighs more", bigger.mass, 1.0048, 1e-6)
    c("the menu shows the material and the mass", says(run["plastic"], "Plastic") and says(run["plastic"], "39.68 g") and says(run["rubber"], "Rubber") and says(run["rubber"], "0.90") and says(run["rubber"], "70.4 g") and says(run["bigger"], "1004.8 g"), texts(run["bigger"]))
    by_hand = now("by_hand")
    c("a number of one's own makes it Custom, and changes nothing else", by_hand.material == "Custom" and says(run["by_hand"], "Custom") and (by_hand.friction, by_hand.bounce, by_hand.density) == (0.6, 0.5, 7850), by_hand)
    c("a scene is opened with the materials it was saved with", now("saved").material == "Ice" and run["opened"]["materials"] == run["saved"]["materials"] and "box-1" not in materials(run["new"]), run["opened"]["materials"])

    # Two boxes in each other, and a table that the arm is at work on: neither can be moved deeper or at all, but both can be of anything.
    crossed = folder / "scenes" / "crossed"
    shutil.copytree(folder / "scenes" / "world-01", crossed)
    text = (crossed / "scene.xml").read_text()
    box = re.search(r'<part name="box-1".*?/>', text, re.S).group(0)
    (crossed / "scene.xml").write_text(text.replace(box, box + box.replace("box-1", "box-2")))
    run = simulate(folder, port, [
        *open_world("crossed"), "click-on box-2", "wait 0.2", *made_of("Wood"), "state overlapping",
        *plays_on_arm(), "wait 2.5", "click-on table", *made_of("Metal"), "state at_work",
        "click-on Stop: back to rest", "wait-for motors_on 0 20", "quit"], STUDIO)
    c.ran_clean(run)
    c("a part inside another one can be of another material", run["overlapping"]["inside_each_other"] == "box-1+box-2" and now("overlapping", "box-2").material == "Wood", run["overlapping"]["materials"])
    c("... and so can the table while the arm is at work", run["at_work"]["motors_on"] == "1" and now("at_work", "table").material == "Metal", run["at_work"]["status"])


def build_table(c, root, port):
    """The table's size and place, and that the arm is kept out of the table as it is set."""
    folder = make_folder(root, "build-table", {"wave": wave(8)})
    table = lambda name: table_of(run[name])
    run = simulate(folder, port, [
        "wait 0.3", "state start", *table_with(width=80, depth=60, height=20, x=12, y=-5), "state typed",
        *typed("Part width", "60"), "wait 0.3", "shot square", "wait 0.2", "click-on Undo", "state before_square",
        "click-on Part depth", "type ^5", "state too_small", "key esc", "click-on Part X", "type ^95", "state away_from_arm", "key esc", "state as_before",
        *NEW, "click-on Do not save", "state new", "key cmd-z", "state undone", "quit",
    ], STUDIO)
    c.ran_clean(run)
    c("the table is today's to begin with", close_to(table("start"), [60, 140, 73, 20, 0]), table("start"))
    c("its size and place are typed in", close_to(table("typed"), [80, 60, 20, 12, -5]), table("typed"))
    width, height, rows = png_pixels(folder / "square.png")
    black = sum(1 for row in rows for x in range(0, 3 * (width * 840 // 1280), 3) if row[x:x + 3] == b"\0\0\0")
    c("a square table leaves no black holes in the picture", black == 0, f"{black} black pixels")
    c("its top stays under the arm, which goes up with it", close_to([top_of(run["typed"])], [top_of(run["start"])]) and close_to(things(run["typed"])["SO-101"].place, [0, 0, 20]), (top_of(run["typed"]), things(run["typed"])["SO-101"].place))
    c("a table too small to be one is not taken", run["too_small"]["status"] == "Part depth can be 6 to 200." and close_to(table("too_small"), table("typed")), run["too_small"]["status"])
    c("moved out from under the arm, only the table moves", close_to(table("away_from_arm"), [80, 60, 20, 95, -5]) and things(run["away_from_arm"])["SO-101"] == things(run["typed"])["SO-101"], run["away_from_arm"]["parts"])
    c("Esc leaves it as it was", close_to(table("as_before"), table("typed")), table("as_before"))
    c("New brings back today's table", close_to(table("new"), table("start")), table("new"))
    c("... and undo the other", close_to(table("undone"), table("typed")), table("undone"))

    # The gripper goes down where a small table has nothing under it, and the same slider stops at the top of a big one.
    lower_it = [*PICK_ARM, "wait 0.2", "slide Elbow 0.5", "wait 2.5", "slide Shoulder lift 0.9", "wait 3.5"]
    small = table_with(**SMALL_TABLE)
    run = simulate(folder, port, [
        *small, "state small", *lower_it, "state lowered",
        # now a bigger table would be where the arm is
        "click-on table", "state building_meanwhile", "click-on Part width", "type ^90", "state in_the_way", "key enter", "state still_small", *typed("Part height", "25"), "state lower_table",
        *PICK_ARM, "slide Shoulder lift 0.3", "wait 3.5", "click-on table", *typed("Part width", "90"), "state now_bigger",
        *PICK_ARM, "slide Shoulder lift 0.9", "wait 3.5", "state stopped_by_bigger", "click-on Back to rest", "wait 0.3", "click-on table", "click-on Part width", "type ^70", "state going_to_rest", "key esc", "wait 12", "state at_rest", "quit",
    ], STUDIO)
    c.ran_clean(run)
    below = lambda name: numbers(run[name], "ik_target")[2] * 100 - top_of(run[name])
    c("beside a small table the gripper goes down below its top", below("lowered") < -3, f"{below('lowered'):.1f} cm")
    for name in ("lowered", "lower_table", "now_bigger", "stopped_by_bigger", "going_to_rest", "at_rest"):
        c(f"{name}: the arm is in no part of the table", number(run[name], "arm_depth") <= 2e-4, f"{number(run[name], 'arm_depth') * 1000:.2f} mm")
    c("the sliders and the table are on one page", (run["lowered"]["shown"], run["building_meanwhile"]["shown"], run["building_meanwhile"]["picked"]) == ("Home", "Home", "table"), run["building_meanwhile"]["shown"])
    c("a table where the arm is now is not taken, and that is said", run["in_the_way"]["status"] == "table does not fit there: SO-101 is in the way." and run["in_the_way"]["status_is_warning"] == "1"
      and close_to(table("still_small"), table("small")), (run["in_the_way"]["status"], table("still_small")))
    c("... but one that is clear of it is", close_to(table("lower_table"), [14, 14, 25, 0, 0]), table("lower_table"))
    c("with the arm out of the way the bigger one is", close_to(table("now_bigger")[:1], [90]), table("now_bigger"))
    c("... and stops the arm where the small one did not", below("stopped_by_bigger") > -0.5, f"{below('stopped_by_bigger'):.1f} cm")


def build_while_moving(c, root, port):
    """A table that is made wider just while the arm goes down beside it: whether it is taken or not, the arm does not end up in it."""
    folder = make_folder(root, "build-moving", {})
    small = table_with(**SMALL_TABLE)
    moments = {"early": 0.7, "midway": 1.0, "late": 1.3}
    steps = [*small, *PICK_ARM, "wait 0.2", "slide Elbow 0.5", "wait 2.5"]
    for name, seconds in moments.items():
        steps += ["slide Shoulder lift 0.9", f"wait {seconds}", "click-on table", *typed("Part width", "60"), f"state {name}", "wait 2.5", f"state {name}_settled",
                  *typed("Part width", "14"), *PICK_ARM, "slide Shoulder lift 0.3", "wait 2.5"]
    run = simulate(folder, port, [*steps, "quit"], STUDIO)
    c.ran_clean(run)
    for name in moments:
        settled = run[name + "_settled"]
        c(f"{name}: the arm is in no part of the table", number(settled, "arm_depth") <= 2e-4, (settled["arm_depth"], table_of(run[name]), run[name]["status"]))


def build_with_motors(c, root, port):
    """The table while the motors are on, or here pretend ones: the arm's way was checked against the table there was."""
    folder = make_folder(root, "build-motors", {"wave": wave(20)})
    table = lambda name: table_of(run[name])
    run = simulate(folder, port, [
        *plays_on_arm(), "wait 2.5", "state playing",
        "click-on table", "click-on Part width", "type ^70", "dragpart table 60 0", "wait 1.6", "click-on Delete", "click-on SO-101", "click-on Part X", "type ^5", "dragpart SO-101 60 0", "wait 1.6", "state refused",
        *BOX, "state added", *NEW, "state other_scene", "click-on Stop: back to rest", "wait 10", "state stopped", *table_with(width=70), "state free_again", "quit"], STUDIO)
    c.ran_clean(run)
    c("with the motors on the way to stop the arm is on Home too", run["playing"]["motors_on"] == "1" and "Stop: back to rest" in controls(run["playing"]), run["playing"]["controls"])
    c("... and the table and the arm stay as they are", run["refused"]["parts"] == run["playing"]["parts"], run["refused"]["parts"])
    c("... which is said", run["refused"]["status"] == "The tables and the robot stay as they are while the arm is at work.", run["refused"]["status"])
    c("... while parts can be added", "box-1" in parts(run["added"]), run["added"]["parts"])
    c("... but no other scene is opened or begun", run["other_scene"]["parts"] == run["added"]["parts"] and "Do not save" not in controls(run["other_scene"]), run["other_scene"]["controls"])
    c("afterwards it can be changed again", run["stopped"]["motors_on"] == "0" and close_to(table("free_again")[:1], [70]), table("free_again"))


def build_stop_keys(c, root, port):
    """The keys that stop the real arm, here a pretend one, do so while something is typed on Home too. And what went wrong with it is said there."""
    folder = make_folder(root, "build-stop", {"wave": wave(8)})
    begun = ["click-on Switch the motors on and play", "wait 2"]
    first, again = [*plays_on_arm(), "wait 2"], ["click-on View", "click-on Home", "click-on Play physics", *begun]
    run = simulate(folder, port, [
        *first, *BOX, "click-on Part width", "state typing", "key space", "state space", "wait-for motors_on 0 20",
        *again, *BOX, PART_NAME, "wait 0.1", "key esc", "state escape", "wait-for motors_on 0 20", "state after_escape",
        *(step for page, field in (("Home", [SEARCH]), ("Toolbox", ["click-on Toolbox", TOOLBOX_SEARCH])) for key in ("space", "esc") for step in (
            *again, *field, "wait 0.1", "type ^ta", f"state searching_{page}_{key}", f"key {key}", f"state {key}_in_{page}", "wait-for motors_on 0 20")), "quit"], STUDIO, timeout=180)
    c.ran_clean(run)
    for page, key in ((page, key) for page in ("Home", "Toolbox") for key in ("space", "esc")):
        before, after = run[f"searching_{page}_{key}"], run[f"{key}_in_{page}"]
        c(f"{key} stops the arm while something is typed in the search of {page}", before["shown"] == page and (before["editing"], before["motors_on"], before["asked_to_finish"], after["asked_to_finish"]) == ("1", "1", "0", "1"), (before["editing"], after["asked_to_finish"]))
    c("a field has the focus while the arm moves", (run["typing"]["editing"], run["typing"]["motors_on"], run["typing"]["asked_to_finish"]) == ("1", "1", "0"), run["typing"]["editing"])
    c("Space sends the arm back to rest all the same", run["space"]["asked_to_finish"] == "1", run["space"]["asked_to_finish"])
    c("... and so does Esc", run["escape"]["asked_to_finish"] == "1", run["escape"]["asked_to_finish"])
    c("... without closing the program", "after_escape" in run.states and "box-2" in parts(run["after_escape"]), list(run.states))

    fails = folder / "streamer" / "play_on_arm.py"
    fails.write_text(f"#!{sys.executable}\nimport sys, time\ntime.sleep(4)\nprint('Joint elbow_flex did not answer.', file=sys.stderr)\nsys.exit(1)\n")
    run = simulate(folder, port, [*first, *BOX, "state running", "wait-for motors_on 0 20", "wait 0.2", "state failed", *from_toolbox("Ball"), "state went_on", "quit"], STUDIO)
    c("that the arm did not get back to rest is said on Home", run["running"]["motors_on"] == "1" and "NOT get back to rest" in run["failed"]["status"] and run["failed"]["status_is_warning"] == "1", run["failed"]["status"])
    c("... for as long as the page has nothing newer to say", "NOT get back to rest" in run["went_on"]["status"], run["went_on"]["status"])


def build_and_recordings(c, root, port):
    """A recording that goes into the table that is set: it is said while it plays, and before the motors are switched on."""
    folder = make_folder(root, "build-recordings", {"low": wave(8)})
    small = table_with(**SMALL_TABLE)
    lower_it = [*PICK_ARM, "wait-for have_ranges 1 10", "slide Elbow 0.5", "wait 2.5", "slide Shoulder lift 0.9", "wait 7"]
    run = simulate(folder, port, [*small, *lower_it, "state lowered", "quit"], STUDIO)
    c.ran_clean(run)
    low, goal = numbers(run["lowered"], "chosen_pose"), numbers(run["lowered"], "slider_goal")
    c("the arm got down to where the sliders sent it", max(abs(at - to) for at, to in zip(low, goal)) < 0.02, (low, goal))
    write_recording(folder / "streamer" / "recordings" / "low.txt", [(n / 100, low) for n in range(1500)])
    run = simulate(folder, port, [
        *small, *OPEN_REAL_ARM, "tick Move the real arm", *plays("low"), "click-on Play physics", "wait 0.1", "state asked_small", "click-on Cancel",
        "click-on table", *typed("Part width", "60"), *typed("Part depth", "60"), *PICK_ARM, "click-on Play physics", "wait 0.1", "state asked_wide", "click-on Cancel",
        "untick Move the real arm", "untick Physics", "click-on Play physics", "wait 2.5", "state plays_wide", "click-on World", "wait 0.1", "state on_world", "click-on Reset", "click-on Home",
        *small, "click-on Play physics", "wait 2.5", "state plays_small", "quit"], STUDIO)
    c.ran_clean(run)
    c("beside a small table a low recording asks as ever", run["asked_small"]["status"].startswith("This switches the real arm's motors on"), run["asked_small"]["status"])
    c("with a wide table the question says that the arm goes into it", re.match(r"In this recording the arm goes \d+\.\d cm into the table of this world\. This switches", run["asked_wide"]["status"]), run["asked_wide"]["status"])
    said = r"Here the arm is \d+\.\d cm inside the table of this world\."
    c("... and so does the status while it plays on screen", re.match(said, run["plays_wide"]["status"]) and run["plays_wide"]["status_is_warning"] == "1", run["plays_wide"]["status"])
    c("... on World as well", re.match(said, run["on_world"]["status"]), run["on_world"]["status"])
    c("... until the table is small again", run["plays_small"]["jobs_going"] == "1" and "inside the table" not in run["plays_small"]["status"], (run["plays_small"]["status"], table_of(run["plays_small"])))


def build_fields(c, root, port):
    """Fields with the mouse, and what is typed stays with the part it was typed for."""
    folder = make_folder(root, "build-fields", {})
    write_stl(folder / "sheet.stl", [tuple((x * 200, y * 100, z * 0.01) for x, y, z in triangle) for triangle in wedge(1, 1, 1)])
    write_stl(folder / "slow.stl", wedge(), times=40000)
    look = simulate(folder, port, ["wait 0.3", "click-on table", "click-on Appearance", "wait 0.1", "state look", "quit"], STUDIO)
    c.ran_clean(look)
    written = texts(look["look"])
    line = next(text for text in written if text.words == "Size")
    width = next(text for text in written if text.words == "60" and text.left > line.right and abs(text.top - line.top) < 6)
    width_field = (round((width.left + width.right) / 2), round((width.top + width.bottom) / 2))
    run = simulate(folder, port, [
        "wait 0.3", "click-on table", "click-on Appearance", "wait 0.1", f"drag {width_field[0]} {width_field[1]} {width_field[0] + 40} {width_field[1]}", "wait 1.6", "state dragged_number",
        f"click {width_field[0]} {width_field[1]}", "wait 0.2", "state clicked_number", "type ^70", "key enter", "state typed_number",
        *BOX, PART_NAME, "wait 0.1", "type ^left wall", *from_toolbox("Ball"), "wait 0.1", "state other_picked",
        PART_NAME, "wait 0.1", "type ^moon", "click-on Undo", "wait 0.1", "state undone", PART_NAME, "wait 0.1", "type ^moon", "key esc", "wait 0.1", "state escaped",
        "click-on Part X", "click-on left wall", "wait 0.1", "state row_picked", "click-on Part X", "dragpart ball-1 0 0", "wait 1.6", "state picked_in_view",
        "type ^3", "key esc", "wait 0.1", "state typed_nowhere", "dragpart ball-1 0 0", "wait 1.6", "key delete", "state deleted", "click-on Undo", "wait 0.1",
        "dragpart ball-1 60 0", "wait 0.3", f"drop {folder / 'slow.stl'}", "wait 1.6", READ, "wait 0.1", "state dragged_while_reading",
        f"drop {folder / 'sheet.stl'}", "wait 0.1", READ, "state sheet", *typed("Part height", "0.5"), "state sheet_height", "click-on Keep proportions", *typed("Part height", "0.5"), "state sheet_thicker", "quit",
    ], STUDIO)
    c.ran_clean(run)
    table = lambda name: table_of(run[name])
    c("dragging a number sideways changes it by a millimetre a point", close_to(table("dragged_number"), [64, 140, 73, 20, 0], 0.11) and table("dragged_number")[0] > 63, table("dragged_number"))
    c("... in one step to undo", run["dragged_number"]["undo_steps"] == "1", run["dragged_number"]["undo_steps"])
    c("a click on it begins typing", run["clicked_number"]["editing"] == "1" and close_to(table("clicked_number"), table("dragged_number")) and close_to(table("typed_number")[:1], [70]), table("typed_number"))
    c("the name typed for one part stays with it when another is picked", list(parts(run["other_picked"])) == ["left wall", "ball-1"], run["other_picked"]["parts"])
    c("Undo takes a typed name back at once", list(parts(run["undone"])) == ["left wall", "ball-1"], run["undone"]["parts"])
    c("... and so does Esc", list(parts(run["escaped"])) == ["left wall", "ball-1"], run["escaped"]["parts"])
    c("picking another part ends what is typed", (run["row_picked"]["picked"], run["row_picked"]["editing"]) == ("left wall", "0"), (run["row_picked"]["picked"], run["row_picked"]["editing"]))
    c("... in the view too", (run["picked_in_view"]["picked"], run["picked_in_view"]["editing"]) == ("ball-1", "0"), (run["picked_in_view"]["picked"], run["picked_in_view"]["editing"]))
    c("... and changes neither", run["typed_nowhere"]["parts"] == run["escaped"]["parts"], run["typed_nowhere"]["parts"])
    c("then Delete takes the part away", list(parts(run["deleted"])) == ["left wall"], run["deleted"]["parts"])
    late = parts(run["dragged_while_reading"])
    c("a file that is ready while a part is dragged stays where it is put", "slow" in late and close_to(late["slow"].place[:2], [round(v) for v in late["slow"].place[:2]]), run["dragged_while_reading"]["parts"])
    c("... and the part that is dragged goes with the mouse", late["ball-1"].place != parts(run["escaped"])["ball-1"].place, late["ball-1"].place)
    sheet = lambda name: parts(run[name])["sheet"].size
    c("a sheet too thin to keep its proportions at another height stays as it is", close_to(sheet("sheet_height"), sheet("sheet")) and sheet("sheet")[2] > 0, sheet("sheet_height"))
    c("... and without them can be made thicker", close_to(sheet("sheet_thicker"), [20, 10, 0.5], 1e-4), sheet("sheet_thicker"))

    # What is typed is a step of its own, also when the next thing begins before Enter.
    esc = lambda name: ["key esc", "wait 0.1", f"state {name}", "wait 1.2"]
    run = simulate(folder, port, [
        "wait 0.3", *table_with(**SLAB), "click-on Move", *BOX, *typed("Part X", "28"), "state before",
        PART_NAME, "wait 0.1", "type ^kept", "dragpart kept 0 0", "wait 0.4", *esc("name_kept"), "click-on Part up", "type ^3.5", "dragpart kept 60 0", "wait 0.5", "state dragged", *esc("up_kept"),
        "click-on Part up", "type ^4", "liftpart 0", "wait 0.4", *esc("up_kept_again"), "click-on Turn about Y", "type ^4", "type ^0", "key tab", "type ^45", "key enter", "state turned", "click-on Undo", "wait 0.1", "state turned_back", "quit"], STUDIO)
    c.ran_clean(run)
    steps = lambda name: number(run[name], "undo_steps") - number(run["before"], "undo_steps")
    kept = lambda name: parts(run[name])["kept"]
    c("Esc while the part is pressed keeps the name that was typed", list(parts(run["name_kept"])) == ["kept"] and steps("name_kept") == 1 and run["name_kept"]["picked"] == "kept", (run["name_kept"]["parts"], steps("name_kept")))
    c("Esc in a drag gives up the drag, and keeps the number that was typed", kept("dragged").place[0] > 29 and close_to(kept("up_kept").place, [28, -12, 3.5]) and steps("up_kept") == 2, (kept("dragged").place, kept("up_kept").place, steps("up_kept")))
    c("... and so it is with the arrow that lifts it", close_to(kept("up_kept_again").place, [28, -12, 4]) and steps("up_kept_again") == 3 and run["up_kept_again"]["picked"] == "kept", (kept("up_kept_again").place, steps("up_kept_again")))
    c("a number typed and typed back is no step to undo", kept("turned").turns == [0, 0, 45] and steps("turned") == 4, (kept("turned").turns, steps("turned")))
    c("... so one Undo takes back what was typed after it", kept("turned_back").turns == [0, 0, 0] and steps("turned_back") == 3, (kept("turned_back").turns, steps("turned_back")))


def write_stl(path: pathlib.Path, triangles, count=None, times=1) -> None:
    """A binary STL file, with all of the triangles in it `times` over. It may say that it has another number of them than it has."""
    head = b"made by test_menu.py".ljust(80) + struct.pack("<I", len(triangles) * times if count is None else count)
    path.write_bytes(head + times * b"".join(struct.pack("<12fH", 0, 0, 0, *(v for corner in triangle for v in corner), 0) for triangle in triangles))


def wedge(long=60, wide=30, high=20):
    a, b, c, d, e, f = (0, 0, 0), (long, 0, 0), (long, wide, 0), (0, wide, 0), (0, 0, high), (0, wide, high)
    return [(a, c, b), (a, d, c), (a, b, e), (d, f, c), (a, e, f), (a, f, d), (b, c, f), (b, f, e)]


def longest_frame_ms(log: pathlib.Path) -> float:
    """After the first second, in which the window opens. It says something only of a program that has the graphics chip to itself. The first part that a
    new build of the program ever draws takes 250 ms, as the Mac translates the shaders for it then."""
    rows = [line.split(",") for line in log.read_text().splitlines()[1:]]
    return max(float(row[1]) for row in rows if float(row[0]) > 1)


def build_files(c, root, port):
    """STL files: good ones become parts, and what is wrong with the others is said while the program goes on."""
    folder = make_folder(root, "build-files", {})
    stls = folder / "stls"
    stls.mkdir()
    write_stl(stls / "wedge.stl", wedge())
    write_stl(stls / "huge.stl", [], count=40_000_000)
    os.truncate(stls / "huge.stl", 84 + 50 * 40_000_000)  # two gigabytes that take no room on the disk
    write_stl(stls / "cut-short.stl", wedge(), count=9)
    (stls / "empty.stl").touch()
    (stls / "letter.stl").write_text("Dear reader, this is not a mesh. " * 9)
    write_stl(stls / "damaged.stl", [((float("nan"), 0, 0), (1, 0, 0), (0, 1, 0))])
    bad = {"huge": "huge.stl is too big: it has 40,000,000 triangles, and a part can have 1,000,000 at most. Make it simpler in a 3D program first.",
           "cut-short": "cut-short.stl is cut short: it should have 9 triangles, but only 8 are there.", "empty": "empty.stl is empty.",
           "letter": "letter.stl is not an STL file, or it is damaged.", "damaged": "damaged.stl is damaged: some of its corners are not numbers.", "gone": "gone.stl is not there any more."}
    log = folder / "frames.csv"
    dropped = [step for name in bad for step in (f"drop {stls / (name + '.stl')}", "wait 0.1", READ, f"state {name}")]
    run = simulate(folder, port, [
        "wait 1", f"drop {stls / 'wedge.stl'}", "wait 0.1", READ, "state wedge", *dropped, f"drop {stls / 'wedge.stl'}", "wait 0.1", READ, "state again",
        "click-on View", f"drop {stls / 'wedge.stl'}", "wait 0.1", READ, "state elsewhere", "quit"], STUDIO + ["--frame-log", log])
    c.ran_clean(run)
    part = parts(run["wedge"]).get("wedge")
    c("a dropped STL file becomes a part, in millimetres", part and part.shape == "stl" and close_to(part.size, [6, 3, 2], 1e-4) and run["wedge"]["status"] == "Added wedge.", (run["wedge"]["status"], part))
    c("... on the table and picked", part and close_to([part.middle[2]], [top_of(run["wedge"]) + 1], 1e-4) and run["wedge"]["picked"] == "wedge", part)
    for name, words in bad.items():
        c(f"{name}: what is wrong is said", (run[name]["status"], run[name]["status_is_warning"]) == (words, "1"), run[name]["status"])
        c(f"{name}: ... and the scene is as it was", run[name]["parts"] == run["wedge"]["parts"], run[name]["parts"])
    c("afterwards a good file is taken as before", list(parts(run["again"])) == ["wedge", "wedge-2"], run["again"]["parts"])
    c("a file dropped on another page is added too, and Home opens", len(parts(run["elsewhere"])) == 3 and run["elsewhere"]["shown"] == "Home", (run["elsewhere"]["shown"], run["elsewhere"]["parts"]))
    c("the window never waits for a file", longest_frame_ms(log) < 400, f"{longest_frame_ms(log):.0f} ms in one frame")


def ring(outer=30, inner=15, high=60, sides=48):
    """A flat ring with its hole along z."""
    rim = lambda i, radius, z: (radius * math.cos(2 * math.pi * i / sides), radius * math.sin(2 * math.pi * i / sides), z)
    triangles = []
    for i in range(sides):
        for a, b, d, e in (((outer, 0), (outer, high), (0, 1), (1, 1)), ((inner, high), (inner, 0), (0, 1), (1, 1)), ((inner, high), (outer, high), (0, 1), (1, 1)), ((outer, 0), (inner, 0), (0, 1), (1, 1))):
            corners = rim(i, *a), rim(i + 1, *a), rim(i + 1, *b), rim(i, *b)
            triangles += [(corners[0], corners[1], corners[2]), (corners[0], corners[2], corners[3])]
    return triangles


def nothing_overlaps(c, run, but=()):
    seen = {name: state["inside_each_other"] for name, state in run.states.items() if name not in but and state["inside_each_other"]}
    c("nothing is ever inside anything else", not seen, seen)


def build_touching(c, root, port):
    """Parts stop at each other, slide along each other and stand on each other. What does not fit is refused, with the reason."""
    folder = make_folder(root, "build-touching", {})
    write_stl(folder / "ring.stl", ring())
    drag = lambda part, across, down: [f"dragpart {part} {across} {down}", "wait 1.6"]
    run = simulate(folder, port, [
        "wait 0.3", *table_with(**SLAB), *BOX, *typed("Part X", "22"), *BOX, *typed("Part X", "30"), *typed("Part Y", "-8"), *typed("Part width", "2"), *typed("Part depth", "16"), *typed("Part height", "8"), "state wall",
        *drag("box-1", 200, 0), "state against", *drag("box-1", 60, 0), "state still_against", "click-on Undo", "click-on Undo", "state back", "click-on box-2", *typed("Part height", "4"), "click-on box-1",
        # on top of the wall, and what stands on something goes with it
        "liftpart 90", "wait 1.6", "state lifted", *typed("Part X", "30"), *typed("Part Y", "-8"), "click-on Put down", "state on_wall", "liftpart -150", "wait 1.6", "state pushed_down",
        "click-on box-2", *typed("Part height", "7"), "state higher_wall", *typed("Part height", "3"), "state lower_wall", "click-on Undo", "click-on Undo", "state wall_undone",
        # what does not fit
        "click-on box-1", *typed("Part X", "20"), *typed("Part up", "3"), "state beside", "click-on Part X", "type ^29", "state into_wall", "key enter", "state still_beside",
        *typed("Part X", "26.9"), "state near", "click-on Turn about Z", "type ^45", "state no_turn", "key esc", "click-on Part width", "type ^5", "state no_size", "key esc", "click-on Copy", "state copied",
        "key delete", "click-on box-2", "key delete", "click-on box-1", "key delete", "state cleared",
        # a thin part goes through a ring
        f"drop {folder / 'ring.stl'}", "wait 0.1", READ, *typed("Part X", "22"), *typed("Part Y", "-8"), *from_toolbox("Cylinder"), *typed("Part width", "2.5"), *typed("Part depth", "2.5"), *typed("Part up", "20"),
        *typed("Part X", "22"), *typed("Part Y", "-8"), "click-on Put down", "state in_ring", *drag("cylinder-1", 150, 0), "state held_by_ring",
        *typed("Part up", "20"), *typed("Part width", "4"), *typed("Part depth", "4"), "click-on Put down", "state on_ring", "quit",
    ], STUDIO)
    c.ran_clean(run)
    nothing_overlaps(c, run)
    box = lambda name, part="box-1": parts(run[name])[part]
    c("a box that is dragged against a high wall stops at it", close_to([box("against").place[0]], [30 - 1 - 2], 0.01), box("against").place)
    c("... and slides along it", box("against").place[1] > box("wall").place[1] + 2, (box("wall").place, box("against").place))
    c("... for as long as it is dragged", close_to([box("still_against").place[0]], [27], 0.01) and box("still_against").place[1] > box("against").place[1] + 1, box("still_against").place)
    c("... and each drag is one step to undo", run["back"]["parts"] == run["wall"]["parts"], run["back"]["parts"])
    c("the arrow up lifts a part", box("lifted").place[2] > 8 and close_to(box("lifted").place[:2], box("back").place[:2]) and run["lifted"]["picked_hangs"] == "1", box("lifted").place)
    c("it can be put on top of another", close_to(box("on_wall").place, [30, -8, 7], 0.01) and run["on_wall"]["picked_hangs"] == "0", box("on_wall").place)
    c("... and cannot be pushed down into it", close_to(box("pushed_down").place, box("on_wall").place, 0.01), box("pushed_down").place)
    c("what stands on a part goes up with it", close_to([box("higher_wall").place[2]], [10], 0.01), box("higher_wall").place)
    c("... and down", close_to([box("lower_wall").place[2]], [6], 0.01), box("lower_wall").place)
    c("... and undo brings both back", run["wall_undone"]["parts"] == run["pushed_down"]["parts"], run["wall_undone"]["parts"])
    in_the_way = "box-1 does not fit there: box-2 is in the way."
    for name, what in (("into_wall", "a place"), ("no_turn", "a turn"), ("no_size", "a size")):
        c(f"{what} that does not fit is refused, and why is said", (run[name]["status"], run[name]["status_is_warning"]) == (in_the_way, "1"), run[name]["status"])
    c("... and the part stays as it was", run["still_beside"]["parts"] == run["beside"]["parts"] and run["no_turn"]["parts"] == run["no_size"]["parts"] == run["near"]["parts"], (run["still_beside"]["parts"], run["no_size"]["parts"]))
    c("a copy finds a free place", len(parts(run["copied"])) == 3, run["copied"]["parts"])
    c("a thin part goes through the hole of a ring onto the table", close_to(box("in_ring", "cylinder-1").place, [22, -8, 3], 0.01), box("in_ring", "cylinder-1").place)
    moved = math.dist(box("held_by_ring", "cylinder-1").place[:2], [22, -8])
    c("... where it can only move as far as the hole is wide", 0.1 < moved < 0.3, moved)
    c("... and one that is too thick stays on top of it", close_to([box("on_ring", "cylinder-1").place[2]], [9], 0.06), box("on_ring", "cylinder-1").place)


def build_tables(c, root, port):
    """Tables are parts like the others, and the arm is kept out of each of them."""
    folder = make_folder(root, "build-tables", {})
    run = simulate(folder, port, [
        "wait 0.3", "state start", "dragpart table 60 -20", "wait 1.6", "state dragged", "click-on Undo", "state dragged_back",
        "click-on table", *typed("Turn about Z", "30"), "state turned", "click-on Blue", "state blue", "click-on Plain", "state plain", "click-on Undo", "click-on Undo", "click-on Undo", "state plain_again",
        *from_toolbox("Table"), "state added", *typed("Part up", "20"), "state raised", "click-on Copy", "state copied", "key delete", "state one_less", "click-on table", "key delete", "state without", *BOX, "state box",
        "click-on Undo", "click-on Undo", "state with_it", "quit",
    ], STUDIO)
    c.ran_clean(run)
    nothing_overlaps(c, run)
    start = things(run["start"])
    now = lambda name, thing="table": things(run[name])[thing]
    c("the table is dragged with the mouse", now("dragged").place != start["table"].place and run["dragged"]["picked"] == "table", now("dragged").place)
    c("... and nothing else moves", now("dragged", "SO-101") == start["SO-101"], now("dragged", "SO-101"))
    c("... in one step to undo", run["dragged_back"]["parts"] == run["start"]["parts"], run["dragged_back"]["parts"])
    c("it can be turned", close_to(now("turned").turns, [0, 0, 30]) and now("turned", "SO-101") == start["SO-101"], now("turned").turns)
    c("... painted, and made plain again", start["table"].is_plain and not now("blue").is_plain and now("plain").is_plain, [now(name).is_plain for name in ("start", "blue", "plain")])
    c("... and undo takes each of it back", run["plain_again"]["parts"] == run["start"]["parts"], run["plain_again"]["parts"])
    c("the Toolbox adds another on the floor beside it", list(parts(run["added"])) == ["table-2"] and now("added", "table-2").place[2] == 0 and now("added", "table-2").is_plain, run["added"]["parts"])
    c("... that can hang on a wall", now("raised", "table-2").place[2] == 20, now("raised", "table-2").place)
    c("it can be copied and deleted", list(parts(run["copied"])) == ["table-2", "table-3"] and list(parts(run["one_less"])) == ["table-2"], run["copied"]["parts"])
    c("... also the one that the arm stands on", "table" not in things(run["without"]) and now("without", "SO-101") == start["SO-101"], run["without"]["parts"])
    c("then a new part goes on the table that is left", now("box", "box-1").place[2] == 93, now("box", "box-1").place)
    c("... and undo brings the table back", run["with_it"]["parts"] == run["one_less"]["parts"], run["with_it"]["parts"])


def build_tables_stop_arm(c, root, port):
    """The arm goes down beside a small table until another one is in its way, also when that one stands turned or hangs in the air."""
    folder = make_folder(root, "build-tables-stop-arm", {})
    lower_it = [*PICK_ARM, "wait 0.2", "slide Elbow 0.5", "wait 2.5", "slide Shoulder lift 0.9", "wait 6"]
    for how, change in {"beside the first": [], "turned": typed("Turn about Z", "15"), "in the air": [*typed("Part height", "3"), *typed("Part up", "24")]}.items():
        run = simulate(folder, port, [*table_with(**SMALL_TABLE), *from_toolbox("Table"), *typed("Part width", "30"), *typed("Part depth", "60"), *typed("Part height", "27"),
                                      *typed("Part X", "24"), *typed("Part Y", "0"), *change, "state set", *lower_it, "state lowered", "shot lowered", "wait 0.2", "quit"], STUDIO)
        c.ran_clean(run)
        state = run["lowered"]
        over = numbers(state, "ik_target")[2] * 100 - top_of(state, "table-2")
        c(f"a second table {how}: it is where it was put", close_to(table_of(state, "table-2")[3:], [24, 0]), table_of(state, "table-2"))
        c("... and the arm stops at its top", -0.5 < over < 6 and number(state, "arm_depth") <= 2e-4, f"{over:.1f} cm over it, {number(state, 'arm_depth') * 1000:.2f} mm in it")


def build_robots(c, root, port):
    """The Toolbox adds a whole robot that stands still. The one that is there can be moved too, and stays the one that follows the arm."""
    folder = make_folder(root, "build-robots", {})
    run = simulate(folder, port, [
        "wait 0.3", "state start", *from_toolbox("SO-101"), "state added", *typed("Part X", "-60"), *typed("Part Y", "20"), *typed("Turn about Z", "40"), "state placed",
        "click-on Copy", "state copied", "key delete", "state deleted", "key cmd-z", "state undone", "key delete", "dragpart SO-101-2 -20 30", "wait 1.6", "state dragged",
        "click-on SO-101", "key delete", "state arm_deleted", "key cmd-z", "state arm_undone", "dragpart SO-101 40 40", "wait 1.6", "state arm_dragged", "click-on Undo", *typed("Turn about Z", "90"), *typed("Part X", "12"), "state arm_placed", "click-on Copy", "state arm_copied", "quit",
    ], STUDIO)
    c.ran_clean(run)
    nothing_overlaps(c, run)
    now = lambda name, thing="SO-101-2": things(run[name])[thing]
    of = lambda name: [thing for thing, part in things(run[name]).items() if part.shape == "so101"]
    c("the Toolbox adds a whole robot", of("added") == ["SO-101", "SO-101-2"] and run["added"]["picked"] == "SO-101-2", run["added"]["parts"])
    c("... that does not follow the arm", now("added", "SO-101").follows_arm and not now("added").follows_arm, run["added"]["parts"])
    c("... and has a color, but no size and no material to change", not {"Part width", "Material"} & set(controls(run["added"])) and {"Red", "Plain", "Part X", "Turn about Z", "Copy", "Delete"} <= set(controls(run["added"])), run["added"]["controls"])
    c("it can be moved and turned", close_to(now("placed").place[:2], [-60, 20]) and close_to(now("placed").turns, [0, 0, 40]), now("placed"))
    c("... copied, deleted and brought back", of("copied") == of("undone") == ["SO-101", "SO-101-2", "SO-101-3"] and of("deleted") == ["SO-101", "SO-101-2"] and run["undone"]["parts"] == run["copied"]["parts"], run["undone"]["parts"])
    c("... and dragged", now("dragged").place[:2] != now("deleted").place[:2], now("dragged").place)
    c("the robot that follows the arm can be deleted too, and what then does is said", of("arm_deleted") == ["SO-101-2"] and run["arm_deleted"]["status"].startswith("Deleted SO-101. The next one that you add follows the arm."), run["arm_deleted"]["status"])
    c("... and it is brought back", run["arm_undone"]["parts"] == run["dragged"]["parts"], run["arm_undone"]["parts"])
    c("... but dragged", now("arm_dragged", "SO-101").place[:2] != [0, 0] and now("arm_dragged", "table") == now("start", "table"), now("arm_dragged", "SO-101").place)
    c("... and turned", close_to(now("arm_placed", "SO-101").place[:2], [12, 0]) and close_to(now("arm_placed", "SO-101").turns, [0, 0, 90]), now("arm_placed", "SO-101"))
    c("a copy of it stands still too", [part.follows_arm for part in things(run["arm_copied"]).values() if part.shape == "so101"].count(True) == 1 and len(of("arm_copied")) == 3, run["arm_copied"]["parts"])

    # The sliders move the one robot and not the other, and its gripper is where the moved robot has it.
    sliders = ["slide Shoulder pan 0.4", "wait 2", "slide Elbow 0.4", "wait 2.5"]
    plain = simulate(folder, port, [*PICK_ARM, *sliders, "state posed", "quit"], STUDIO)
    run = simulate(folder, port, [
        *table_with(width=120, depth=80), "click-on SO-101", *typed("Turn about Z", "90"), *typed("Part X", "15"), *from_toolbox("SO-101"), *typed("Part X", "-35"), *typed("Part Y", "0"),
        "click-on SO-101", "key 3", THERE, "key 2", THERE, "wait 0.5", "shot before", "wait 0.2", *sliders, "state posed", "shot after", "wait 0.2", "dragball 0 -60", "wait 3", "state ball_dragged", "quit"], STUDIO)
    c.ran_clean(plain)
    c.ran_clean(run)
    x, y, z = numbers(plain["posed"], "ik_target")
    c("the gripper of a robot that was moved and turned is there too", close_to(numbers(run["posed"], "ik_target"), [0.15 - y, x, z], 0.002), (numbers(run["posed"], "ik_target"), [0.15 - y, x, z]))
    c("... and follows the ball that is dragged", numbers(run["ball_dragged"], "ik_target")[2] > z + 0.01 and number(run["ball_dragged"], "ik_miss") < 0.002, (numbers(run["ball_dragged"], "ik_target"), run["ball_dragged"]["ik_miss"]))
    c("the sliders move the arm, and no part of the scene", run["posed"]["parts"].split("|")[2] == run["ball_dragged"]["parts"].split("|")[2] and number(run["posed"], "arm_depth") <= 2e-4, run["posed"]["parts"])


def followers(state: dict) -> list[str]:
    return [name for name, part in things(state).items() if part.follows_arm]


DELETE_ARM = [*PICK_ARM, "click-on Delete", "wait 0.1"]


def build_without_arm(c, root, port):
    """The robot that follows the arm is deleted, brought back by Undo, and replaced by the next one from the Toolbox. One that stands still never begins to follow."""
    folder = make_folder(root, "build-without-arm", {})
    run = simulate(folder, port, [
        "wait 0.3", "state start", *DELETE_ARM, "state deleted", "click-on Undo", "state undone", "key delete", "state by_key", "click-on table", "click-on Delete", "wait 0.2", "state empty", "key cmd-z", "key cmd-z", "wait 0.2", "state back",
        *DELETE_ARM, *from_toolbox("SO-101"), "state again", *table_with(**SLAB), *from_toolbox("SO-101"), "state second", *DELETE_ARM, "state one_still", "click-on SO-101-2", "click-on Copy", "state copied", *from_toolbox("SO-101"), "state follows_again",
        # The sliders move the new one.
        *PICK_ARM, "slide Shoulder pan 0.4", "wait 2", "state moved",
        *DELETE_ARM, "state taken", *from_toolbox("SO-101"), "wait 0.2", "state elsewhere",
        "quit"], STUDIO)
    c.ran_clean(run)
    nothing_overlaps(c, run)
    start = run["start"]
    c("Delete takes it away, and the table stays", list(things(run["deleted"])) == ["table"] and things(run["deleted"])["table"] == things(start)["table"], run["deleted"]["parts"])
    c("Undo brings it back as it was", run["undone"]["parts"] == start["parts"] and run["undone"]["picked"] == "SO-101", run["undone"]["parts"])
    c("the Delete key does the same", list(things(run["by_key"])) == ["table"], run["by_key"]["parts"])
    c("an empty floor is a scene", run["empty"]["parts"] == "" and run["empty"]["status_is_warning"] == "0", (run["empty"]["parts"], run["empty"]["status"]))
    c("... from which all comes back", run["back"]["parts"] == start["parts"], run["back"]["parts"])
    again = things(run["again"])["SO-101"]
    c("the next one from the Toolbox follows the arm, has its name and stands where it stood at the start", followers(run["again"]) == ["SO-101"] and vars(again) == vars(things(start)["SO-101"]), again)
    c("... and one more stands still", followers(run["second"]) == ["SO-101"] and "SO-101-2" in things(run["second"]), run["second"]["parts"])
    c("without the arm that one goes on standing still", "SO-101-2" in things(run["one_still"]) and followers(run["one_still"]) == [], run["one_still"]["parts"])
    c("... and so does a copy of it", len(things(run["copied"])) == 3 and followers(run["copied"]) == [], run["copied"]["parts"])
    c("... and the next one from the Toolbox follows", followers(run["follows_again"]) == ["SO-101"], run["follows_again"]["parts"])
    c("the sliders move it", abs(numbers(run["moved"], "chosen_pose")[PAN]) > 0.1 and (run["moved"]["ik_shown"], run["moved"]["chosen_arm"]) == ("1", "SO-101"), (run["moved"]["chosen_pose"], run["moved"]["ik_shown"]))
    c("... and not the others", {name: part for name, part in things(run["moved"]).items()} == things(run["follows_again"]), run["moved"]["parts"])
    c("the copy has taken its place", any(part.place[:2] == [0, 0] for part in things(run["taken"]).values()), run["taken"]["parts"])
    c("... so the next one stands somewhere else", followers(run["elsewhere"]) == ["SO-101"] and math.hypot(*things(run["elsewhere"])["SO-101"].place[:2]) > 5, things(run["elsewhere"])["SO-101"])

    run = simulate(folder, port, ["wait 0.3", *DELETE_ARM, "click-on table", "click-on Delete", *from_toolbox("SO-101"), "wait 0.2", "state on_floor", "click-on Delete", *BOX, PART_NAME, "wait 0.1", "type ^SO-101", "key enter", *from_toolbox("SO-101"), "state name_taken", "quit"], STUDIO)
    c.ran_clean(run)
    nothing_overlaps(c, run)
    c("on an empty floor it stands in the same place, on the floor", followers(run["on_floor"]) == ["SO-101"] and things(run["on_floor"])["SO-101"].place == [0, 0, 0] and run["on_floor"]["picked_hangs"] == "0", run["on_floor"]["parts"])
    c("if its name is taken it gets a number", followers(run["name_taken"]) == ["SO-101-2"] and "SO-101" in things(run["name_taken"]), run["name_taken"]["parts"])


NO_ARM = "There is no SO-101 here that follows the arm. "


def pages_without_arm(c, root, port):
    """Without the arm Home says so, and has a button that adds it. What needs the arm is not there. The recordings can still be read, renamed and deleted."""
    says_so = lambda state: any(text.words.startswith(NO_ARM[:30]) for text in texts(state))
    for size in ((1280, 800), (900, 600)):
        what = f"{size[0]} x {size[1]}"
        (root / f"no-arm-{size[0]}").mkdir()
        with OwnDisk(root / f"no-arm-{size[0]}") as disk:
            folder = make_folder(disk.place, "no-arm", {"wave": wave(8), "other": wave(4)})
            run = simulate(folder, port, [
                "wait 0.3", "state start", *OPEN_REAL_ARM, "state arm_there", *DELETE_ARM, "state home", "click-on View", "click-on Home", "click-on Add SO-101", "wait 0.1", "state added",
                *DELETE_ARM, "untick Physics", "click-on Play physics", "wait 0.2", "state pressed", "key space", "wait 0.2", "state pressed_space", "click-on wave", "wait 0.1", "state wave",
                "click-on Rename", "wait 0.1", "type ^my wave", "key enter", "wait 0.3", "state renamed", "click-on Delete recording", "wait 0.1", "state asked", "click-on Delete", "wait 0.3", "state deleted", "quit"], STUDIO + ["--size", *size])
            c.ran_clean(run)
            home = run["home"]
            c(f"{what}: with the arm nothing of this is said", not says_so(run["start"]) and "Add SO-101" not in controls(run["start"]) and set(REAL_ARM.split("|")) <= set(controls(run["arm_there"])), run["start"]["controls"])
            c(f"{what}: Home says that it is not there", says_so(home) and "Add SO-101" in controls(home), home["texts"])
            c(f"{what}: ... shows no servos, and nothing that needs the real arm", not set((SERVOS + "|" + REAL_ARM).split("|")) & set(controls(home)) and home["ik_shown"] == "0", home["controls"])
            c(f"{what}: ... and has the list of recordings", {"wave", "other"} <= set(controls(home)), home["controls"])
            c(f"{what}: one button adds it", followers(run["added"]) == ["SO-101"] and run["added"]["shown"] == "Home" and not says_so(run["added"]) and "Shoulder pan" in controls(run["added"]), run["added"]["controls"])
            c(f"{what}: ... which is said", run["added"]["toast"] == "Added SO-101.", run["added"]["toast"])
            c(f"{what}: nothing plays a recording", all((run[name]["source"], run[name]["jobs_on"]) == ("None", "0") for name in ("pressed", "pressed_space")), [(run[name]["source"], run[name]["jobs_on"]) for name in ("pressed", "pressed_space")])
            c(f"{what}: ... which Play and Space are told", all("no arm here has one" in run[name]["status"] for name in ("pressed", "pressed_space")), run["pressed_space"]["status"])
            c(f"{what}: a recording can be looked at", run["wave"]["chosen"] == "wave" and says_so(run["wave"]) and says(run["wave"], "1 arm    0:07"), run["wave"]["texts"])
            c(f"{what}: it can be renamed", run["renamed"]["chosen"] == "my wave" and run["renamed"]["recordings"].count("my wave") == 1, (run["renamed"]["chosen"], run["renamed"]["recordings"]))
            c(f"{what}: ... and deleted", run["asked"]["page"] == "ConfirmDelete" and run.recordings() == ["other"] and disk.in_trash() == ["my wave.txt"], (run["asked"]["page"], run.recordings(), disk.in_trash()))
            for name in ("home", "wave", "renamed", "deleted"): is_tidy(c, f"{what}: {name}", run[name])

            run = simulate(folder, port, ["wait 0.3", *OPEN_REAL_ARM, "tick Move the real arm", "wait 0.1", "state ticked", *DELETE_ARM, "wait 0.1", "state without", "click-on Undo", "wait 0.1", "state back", "quit"], STUDIO + ["--size", *size])
            c.ran_clean(run)
            c(f"{what}: with the arm goes the leave to move the real one, and does not come back by itself", [run[name]["with_real_arm"] for name in ("ticked", "without", "back")] == ["1", "0", "0"], [run[name]["with_real_arm"] for name in ("ticked", "without", "back")])

    # There is no room for it.
    folder = make_folder(root, "no-room", {})
    simulate(folder, port, ["wait 0.3", *from_toolbox("SO-101"), *DELETE_ARM, *save_as("one"), "wait 0.1", "quit"], STUDIO)
    scene = (folder / "scenes" / "one" / "scene.xml").read_text()
    still = re.search(r'<part name="SO-101-2".*?/>', scene, re.S).group(0)
    (folder / "scenes" / "six").mkdir()
    (folder / "scenes" / "six" / "scene.xml").write_text(scene.replace(still, "".join(re.sub(r' x="[^"]*"', f' x="{0.5 + n / 2}"', still.replace("SO-101-2", f"SO-101-{n + 2}")) for n in range(-3, 3))))
    run = simulate(folder, port, ["wait 0.3", *open_world("six"), "wait 0.1", "state six_still", "click-on Add SO-101", "wait 0.1", "state refused", "quit"], STUDIO)
    c.ran_clean(run)
    c("with six that stand still it cannot be added, and Home says why", len(things(run["six_still"])) == 7 and followers(run["refused"]) == [] and run["refused"]["status"] == "A world can have 6 robots at most.", (run["refused"]["parts"], run["refused"]["status"]))


def build_arm_in_use(c, root, port):
    """While the real arm is in use, here a pretend one, nothing takes its place in the world away: not Delete, not a scene without it, not Undo. The words say what to press first, and that is there to press."""
    uses = {  # how it begins, until when, what to press first, what the words say of it, and what is tried
        # The countdown takes three seconds, too short for all of them.
        **{f"about to be recorded ({how})": ([*OPEN_REAL_ARM, "click-on Record by hand"], "wait 0.1", "Cancel", "Press \"Cancel\" first.", (how,)) for how in ("button", "key", "undo")},
        "followed": ([*OPEN_REAL_ARM, "click-on Follow live arm"], "wait-for source Live 5", "Stop following", "Press \"Stop following\" first."),
        "recorded by hand": ([*OPEN_REAL_ARM, "click-on Record by hand"], "wait-for rec_live 1 10", "Stop and save (Space)", "Press \"Stop and save\" first.", ("key", "undo", "open")),
    }
    stays_while_in_use(c, root, port, uses)


def arm_on_screen_may_go(c, root, port):
    """What only the arm on screen does ends when its world is changed: the change is made, from the start of what was played."""
    folder = make_folder(root, "on-screen-may-go", {"wave": wave(30)})
    begin = {"plays": [*PICK_ARM, *plays("wave"), "untick Physics", "click-on Play physics", "wait 0.8"], "sliders": [*PICK_ARM, "slide Elbow 0.2", "wait 0.4"], "rest": [*PICK_ARM, "slide Elbow 0.2", "wait 3", "click-on Back to rest", "wait 0.2"]}
    for name, steps in begin.items():
        run = simulate(folder, port, ["wait 0.3", *steps, "state used", *PICK_ARM, "key delete", "wait 0.2", "state gone", "click-on Undo", "wait 0.2", "state back", "quit"], STUDIO)
        c.ran_clean(run)
        c(f"{name}: the arm is at work on screen, and the real one is not", (run["used"]["jobs_going"] == "1" or run["used"]["chosen_moving"] == "1") and run["used"]["motors_on"] == "0", (run["used"]["jobs_going"], run["used"]["chosen_moving"]))
        c(f"{name}: it can be deleted at once, and nothing goes on without it", followers(run["gone"]) == [] and (run["gone"]["jobs_on"], run["gone"]["source"]) == ("0", "None"), (run["gone"]["parts"], run["gone"]["jobs_on"], run["gone"]["status"]))
        c(f"{name}: ... and one Undo brings it back", followers(run["back"]) == ["SO-101"] and run["back"]["jobs"] == run["used"]["jobs"], (run["back"]["parts"], run["back"]["jobs"]))
    run = simulate(folder, port, ["wait 0.3", *PICK_ARM, "click-on Record the world", "wait 0.6", "state used", "key delete", "wait 0.1", "state by_key", "click-on Undo", "wait 0.1", "state by_undo", "click-on Stop and save the world", "wait 0.6", *PICK_ARM, "key delete", "wait 0.1", "state gone", "quit"], STUDIO)
    c.ran_clean(run)
    for name in ("by_key", "by_undo"):
        c(f"recorded, {name}: it stays", run[name]["parts"] == run["used"]["parts"] and "Stop and save the world" in controls(run[name]), run[name]["parts"])
    c("... and what to press is said", run["by_key"]["status"] == "While a recording is made, the world cannot be changed. Press \"Stop and save\" first.", run["by_key"]["status"])
    c("... afterwards it can be deleted", followers(run["gone"]) == [], run["gone"]["parts"])


def stays_while_in_use(c, root, port, uses: dict):
    tries = {
        "button": ["click-on SO-101", "click-on Delete"], "key": ["click-on SO-101", "key delete"], "undo": ["click-on Undo"],
        "open": [*OPEN, "wait 0.1", "click-on no arm", "click-on Open", "click-on Do not save", "wait 0.1", READ, "click-on Home"],
    }
    for n, (use, (begin, until, press, words, *tried)) in enumerate(uses.items()):
        folder = make_folder(root, f"in-use-{n}", {"wave": wave(30)})
        tried = tried[0] if tried else tuple(tries)
        is_recording = "recorded" in use
        steps = {**tries, "open": [*OPEN, "wait 0.1", "click-on no arm", "click-on Open", "wait 0.1", "click-on Home"]} if is_recording else tries
        if "click-on wave" in begin: steps = {**steps, "undo": ["click-on Undo"] * 2}
        returns = use in ("driven", "played on")
        run = simulate(folder, port, [
            # The last step to undo is the one that added the arm.
            "wait 0.3", *DELETE_ARM, *save_as("no arm"), *from_toolbox("SO-101"), "state before", *begin, until, "state used",
            *(step for how in tried for step in (*steps[how], "wait 0.1", f"state {how}")), "state still_used", f"click-on {press}", "wait 0.1",
            *(["click-on SO-101", "key delete", "wait 0.1", "state returning", "wait-for source None 40"] if returns else []), "wait 0.2", *DELETE_ARM, "state deleted", "quit"], STUDIO, timeout=150)
        c.ran_clean(run)
        c(f"while it is {use}, Home has \"{press}\"", press in controls(run["used"]), run["used"]["controls"])
        for how in tried:
            c(f"{use}, {how}: it stays", run[how]["parts"] == run["before"]["parts"], run[how]["parts"])
            if how == "open" and is_recording:
                c(f"{use}, {how}: ... and nothing is asked, as the recording belongs to this world", "Do not save" not in controls(run[how]) and press in controls(run[how]), run[how]["controls"])
                continue
            c(f"{use}, {how}: ... and what to press is said", run[how]["status"] == f"SO-101 is in use, so it has to stay. {words}" and run[how]["status_is_warning"] == "1", run[how]["status"])
        same = [(run[name]["source"], run[name]["motors_on"], run[name]["countdown_left"] != "0") for name in ("used", "still_used")]
        c(f"{use}: ... and nothing of its run is changed", same[0] == same[1], same)
        if returns:
            c(f"{use}: on its way back to rest it stays as well", followers(run["returning"]) == ["SO-101"] and run["returning"]["status"].endswith("It is going back to rest. Wait until it is there."), run["returning"]["status"])
        c(f"{use}: afterwards it can be deleted", followers(run["deleted"]) == [], run["deleted"]["parts"])


def view_without_arm(c, root, port):
    """Home, Front, Side and Top look at the same place without the arm. From its wrist nobody can look then, and who did glides to Home."""
    folder = make_folder(root, "view-without-arm", {})
    views = {"home": "key 1", "front": "key 2", "side": "key 3", "top": "key 4"}
    look = lambda when: [step for name, key in views.items() for step in (key, THERE, f"state {name}_{when}")]
    why = "This world has no SO-101 to look from. Add one first."
    run = simulate(folder, port, [
        "wait 0.3", *look("at_start"), *DELETE_ARM, *look("gone_at_start"), "key cmd-z", "click-on SO-101", *typed("Turn about Z", "90"), *typed("Part X", "12"), *look("moved"), *DELETE_ARM, *look("gone"),
        "key 5", "wait 0.1", "state wrist_key", "click-on View", "wait 0.1", "state view", "click-on Wrist (5)", "wait 0.3", "state wrist_button", "shot wrist_button", "click-on Home", "key cmd-z",
        "key 1", THERE, "state home", "drag 300 300 420 330", "wait 1.4", "key 5", "wait 0.2", "state on_wrist", "key delete", "state at_once", THERE, "state glided", "key cmd-z", "wait 0.2", "state undone", "quit"], STUDIO)
    c.ran_clean(run)
    camera = lambda name: [*numbers(run[name], "eye"), number(run[name], "heading_deg"), number(run[name], "pitch_deg")]
    for name in views:
        c(f"{name}: without the arm it is the same view", camera(f"{name}_gone_at_start") == camera(f"{name}_at_start"), (camera(f"{name}_at_start"), camera(f"{name}_gone_at_start")))
        c(f"{name}: ... also after the arm had been moved", camera(f"{name}_gone") == camera(f"{name}_moved") != camera(f"{name}_at_start"), (camera(f"{name}_moved"), camera(f"{name}_gone")))
    c("the key for the wrist does nothing, and says why", run["wrist_key"]["from_wrist"] == "0" and run["wrist_key"]["toast"] == why and camera("wrist_key") == camera("top_gone"), (run["wrist_key"]["from_wrist"], run["wrist_key"]["toast"]))
    c("... and so does its button", run["wrist_button"]["from_wrist"] == "0" and run["wrist_button"]["toast"] == why, (run["wrist_button"]["from_wrist"], run["wrist_button"]["toast"]))
    c("the View page says it without being asked", why in " ".join(text.words for text in texts(run["view"])), run["view"]["texts"])
    is_tidy(c, "the View page", run["view"])
    c("from the wrist, deleting the arm leads to the free view", run["on_wrist"]["from_wrist"] == "1" and run["at_once"]["from_wrist"] == "0", (run["on_wrist"]["from_wrist"], run["at_once"]["from_wrist"]))
    c("... which glides", run["at_once"]["gliding"] == "1", run["at_once"]["gliding"])
    c("... to Home", close_to(camera("glided"), camera("home"), 1e-6), (camera("glided"), camera("home")))
    c("Undo brings the arm back, and leaves the camera there", followers(run["undone"]) == ["SO-101"] and run["undone"]["from_wrist"] == "0" and close_to(camera("undone"), camera("home"), 1e-6), camera("undone"))


def build_saved_without_arm(c, root, port):
    """A scene without the arm is saved and opens again. A new one has the arm and the table. Of two that follow the arm none is opened."""
    folder = make_folder(root, "saved-without-arm", {})
    run = simulate(folder, port, [
        "wait 0.3", "state start", *BOX, *from_toolbox("SO-101"), *DELETE_ARM, *save_as("no arm"), "state saved", *NEW, "wait 0.1", "state new", *open_world("no arm"), "wait 0.2", "state opened", "click-on Undo", "state undone",
        *open_world("no arm"), "click-on table", "click-on Delete", "click-on SO-101-2", "click-on Delete", "click-on box-1", "click-on Delete", *save_as("empty"), "wait 0.1", "state emptied", *NEW, *open_world("empty"), "wait 0.2", "state empty_opened", "quit"], STUDIO)
    c.ran_clean(run)
    scene = (folder / "scenes" / "no arm" / "scene.xml").read_text()
    c("it is saved without the arm", run["saved"]["scene_unsaved"] == "0" and 'follows_arm="true"' not in scene and scene.count("follows_arm") == 1, scene[-400:])
    c("a new scene begins with the arm and the table", run["new"]["parts"] == run["start"]["parts"], run["new"]["parts"])
    c("it opens as it was", run["opened"]["parts"] == run["saved"]["parts"] and run["opened"]["scene_unsaved"] == "0", run["opened"]["parts"])
    c("... with nobody that follows the arm", followers(run["opened"]) == [] and "SO-101-2" in things(run["opened"]), run["opened"]["parts"])
    c("... and Undo brings back the arm that was there before", run["undone"]["parts"] == run["new"]["parts"], run["undone"]["parts"])
    c("an empty floor is saved and opened as well", run["emptied"]["parts"] == run["empty_opened"]["parts"] == "" and run["empty_opened"]["scene"] == "empty", (run["empty_opened"]["scene"], run["empty_opened"]["parts"]))

    two = folder / "scenes" / "two arms"
    two.mkdir()
    still = re.search(r'<part name="SO-101-2".*?/>', scene, re.S).group(0)
    follows = re.sub(r'follows_arm="false" joints="[^"]*"', 'follows_arm="true"', still)
    (two / "scene.xml").write_text(scene.replace(still, follows + follows.replace("SO-101-2", "SO-101-3")))
    run = simulate(folder, port, ["wait 0.3", "state start", *open_world("two arms"), "wait 0.1", "state refused", "quit"], STUDIO)
    c.ran_clean(run)
    c("one with two that follow the arm is not opened, and that is said", run["refused"]["parts"] == run["start"]["parts"] and "more than one of its robots follows the arm" in run["refused"]["status"], run["refused"]["status"])


def build_objects(c, root, port):
    """Several STL files are one object, or separate parts."""
    folder = make_folder(root, "build-objects", {})
    block = lambda low, high: [tuple(tuple(high[i] if corner >> i & 1 else low[i] for i in range(3)) for corner in face)
                               for face in ((0, 6, 4), (0, 2, 6), (1, 5, 7), (1, 7, 3), (0, 5, 1), (0, 4, 5), (2, 3, 7), (2, 7, 6), (0, 1, 3), (0, 3, 2), (4, 7, 5), (4, 6, 7))]
    names = {"shelf-left": block((0, 0, 0), (5, 60, 120)), "shelf-right": block((95, 0, 0), (100, 60, 120)), "shelf-top": block((0, 0, 120), (100, 60, 125))}
    for name, triangles in names.items(): write_stl(folder / f"{name}.stl", triangles)
    together = "drop " + "|".join(str(folder / f"{name}.stl") for name in names)
    run = simulate(folder, port, [
        "wait 0.3", "pose 0 0 0 0 0 0", together, "wait 0.1", "state asked", "click-on Cancel", "state cancelled", together, "wait 0.1", "key esc", "state escaped",
        together, "wait 0.1", "click-on One object", "wait 0.1", READ, "state one", *BOX, *typed("Part width", "3"), *typed("Part depth", "3"), *typed("Part up", "30"), "state box",
        "click-on shelf", *typed("Part X", "20"), *typed("Part Y", "-10"), "click-on box-1", *typed("Part up", "3"), *typed("Part Y", "-18"), *typed("Part X", "20"), *typed("Part Y", "-10"), "state in_shelf",
        *[f"click-on Undo"] * 10, "click-on Undo", "state undone", together, "wait 0.1", "click-on Separate parts", "wait 0.1", READ, "state separate", "click-on Undo", "state none", "quit",
    ], STUDIO)
    c.ran_clean(run)
    nothing_overlaps(c, run)
    c("several files at once: it asks what they are", run["asked"]["files_asked_about"] == "3" and {"One object", "Separate parts", "Cancel"} <= set(controls(run["asked"])) and "+ Box" not in controls(run["asked"]), run["asked"]["controls"])
    c("Cancel and Esc add nothing", all(parts(run[name]) == {} and "+ Box" in controls(run[name]) for name in ("cancelled", "escaped")), run["escaped"]["controls"])
    one = parts(run["one"])
    c("as one object they keep the positions they have to each other", list(one) == ["shelf"] and close_to(one["shelf"].size, [10, 6, 12.5], 1e-4), run["one"]["parts"])
    c("... and what is between them stays free", close_to(parts(run["in_shelf"])["box-1"].place, [20, -10, 3], 0.01), run["in_shelf"]["parts"])
    c("... and it is one step to undo", "shelf" not in things(run["undone"]), run["undone"]["parts"])
    c("as separate parts each has its own place", {name: part.size for name, part in parts(run["separate"]).items()} and list(parts(run["separate"])) == list(names), run["separate"]["parts"])
    c("... and that is one step to undo as well", parts(run["none"]) == {}, run["none"]["parts"])


def build_overlaps(c, root, port):
    """Things that are inside each other already, in a scene from before or because the arm moved, are marked and can be dragged apart. Nothing jumps."""
    folder = make_folder(root, "build-overlaps", {})
    old = lambda name, shape, x, y, lift: (f'<part name="{name}" shape="{shape}" width="0.04" depth="0.04" height="0.04" keep_proportions="false" x="{x}" y="{y}" lift="{lift}" '
                                           'turn_x="0" turn_y="0" turn_z="0" hue="0.3" strength="0.7" brightness="0.8"/>')
    scene = folder / "scenes" / "from before"
    scene.mkdir(parents=True)
    (scene / "scene.xml").write_text('<scene version="1"><table width="0.6" depth="0.5" height="0.05" x="0.09" y="0"/><view x="0.55" y="-0.65" z="0.36" heading="125" pitch="-25" table_grid="false"/>'
                                     + old("one", "box", 0.25, -0.1, 0) + old("two", "box", 0.27, -0.08, 0) + old("three", "ball", 0.2, -0.17, 0) + old("low", "box", 0.5, 0.1, 0) + old("held", "cylinder", 0, 0, 0.02) + "</scene>")
    open_it = [*open_world("from before"), "wait 0.2"]
    run = simulate(folder, port, [
        "wait 0.3", *open_it, "state opened", "wheel 1000 330 -40", "wait 0.2", "state opened_end", "wheel 1000 330 40", "wait 0.5", "state later", "click-on two", "state picked", "dragpart two -30 -10", "wait 1.6", "state deeper", "click-on Undo",
        "dragpart two 80 0", "wait 1.6", "state apart", "dragpart held 10 70", "wait 1.6", "state all_apart", "click-on Save", "wait 0.1", READ, *NEW, *open_it, "state again",
        # the arm moves into a part
        *NEW, *table_with(**SLAB), *BOX, *typed("Part up", "24"), *typed("Part X", "38"), *typed("Part Y", "0"), "state before_pose", "pose 0 32 -20 0 0 0.3", "wait 0.8", "state hit",
        "dragpart box-1 0 90", "wait 1.6", "state out", "quit"], STUDIO)
    c.ran_clean(run)
    opened = run["opened"]
    c("a scene from before opens as it was", {name: part.place for name, part in things(opened).items()} == {"SO-101": [0, 0, 5], "table": [9, 0, 0], "one": [25, -10, 5], "two": [27, -8, 5], "three": [20, -17, 5],
                                                                                                           "low": [50, 10, 0], "held": [0, 0, 7]}, opened["parts"])
    c("... with what is inside each other marked", opened["inside_each_other"] == "SO-101+held|one+two", opened["inside_each_other"])
    marked = {name for state in (opened, run["opened_end"]) for name in tree(state) for row in texts(state) if row.words == name
              for text in texts(state) if text.words == "overlaps" and abs(text.top - row.top) < 6}
    c("... in the tree as well", marked == {"SO-101", "held", "one", "two"}, marked)
    c("... and nothing jumps", run["later"]["parts"] == run["picked"]["parts"] == opened["parts"], run["later"]["parts"])
    overlaps = "SO-101 and held are inside each other. Drag one of them out. One more pair overlaps."
    c("... and it is said", run["picked"]["status"] == "Opened from before. " + overlaps and run["picked"]["status_is_warning"] == "1", run["picked"]["status"])
    way_out = lambda name: min(4 - abs(a - b) for a, b in zip(things(run[name])["one"].place[:2], things(run[name])["two"].place[:2]))
    c("they cannot be dragged deeper into each other", way_out("deeper") <= way_out("opened") + 0.01, (way_out("opened"), way_out("deeper")))
    c("... but apart", run["apart"]["inside_each_other"] == "SO-101+held" and run["all_apart"]["inside_each_other"] == "", (run["apart"]["inside_each_other"], run["all_apart"]["inside_each_other"]))
    c("saved again, it opens the same", run["again"]["parts"] == run["all_apart"]["parts"] and run["again"]["scene"] == "from before", run["again"]["parts"])
    c("a part that the arm moves into is marked, and stays where it is", run["before_pose"]["inside_each_other"] == "" and run["hit"]["inside_each_other"] == "SO-101+box-1" and run["hit"]["parts"] == run["before_pose"]["parts"], (run["hit"]["inside_each_other"], run["hit"]["parts"]))
    c("... and can be dragged out", run["out"]["inside_each_other"] == "", run["out"]["inside_each_other"])


def build_limits(c, root, port):
    """A scene holds three million triangles, copies too. What is over that is refused, and the program goes on."""
    folder = make_folder(root, "build-limits", {})
    small = wedge(1.5, 1.5, 1.5)
    field = [tuple((x + 2 * column, y + 2 * row, z) for x, y, z in triangle) for row in range(30) for column in range(30) for triangle in small]
    write_stl(folder / "big.stl", field, times=125)  # 900,000 triangles
    write_stl(folder / "stacked.stl", wedge(), times=112_500)  # as many, all of them in one place, which is the most work to draw
    big, copy, log = f"drop {folder / 'big.stl'}", "click-on Copy", folder / "frames.csv"
    run = simulate(folder, port, ["wait 1", f"drop {folder / 'stacked.stl'}", "wait 0.1", READ, "wait 1", "state stacked", "click-on Delete",
                                  big, "wait 0.1", READ, copy, copy, "state three", copy, "state fourth_copy", big, "wait 0.1", READ, "state fourth_file",
                                  *BOX, "state box", "click-on Undo", "click-on Undo", copy, "state room_again", "quit"], STUDIO + ["--frame-log", log])
    c.ran_clean(run)
    c("a file of triangles that all lie in one place becomes a part", list(parts(run["stacked"])) == ["stacked"], run["stacked"]["parts"])
    three = parts(run["three"])
    c("a big file fits three times", len(three) == 3 and run["three"]["status_is_warning"] == "0", run["three"]["parts"])
    c("a fourth copy is refused, and why is said", len(parts(run["fourth_copy"])) == 3 and run["fourth_copy"]["status"].startswith("Another big") and "too big together" in run["fourth_copy"]["status"], run["fourth_copy"]["status"])
    c("... and so is the file once more", len(parts(run["fourth_file"])) == 3 and run["fourth_file"]["status"] == "big does not fit: the STL parts in this world are too big together.", run["fourth_file"]["status"])
    c("a shape still fits", len(parts(run["box"])) == 4, run["box"]["parts"])
    c("with one taken away there is room for a copy again", len(parts(run["room_again"])) == 3 and run["room_again"]["status_is_warning"] == "0", (run["room_again"]["parts"], run["room_again"]["status"]))
    c("the window does not stand still for any of it", longest_frame_ms(log) < 400, f"{longest_frame_ms(log):.0f} ms in one frame")


def build_scenes(c, root, port):
    """Saving a scene and opening it again: the same parts and the same picture. What is not saved is not lost by accident."""
    folder = make_folder(root, "build-scenes", {})
    write_stl(folder / "wedge.stl", wedge())
    of_scene = ("parts", "floor_cm", "eye", "heading_deg", "pitch_deg", "table_grid", "grids")
    seen = lambda state: [state[key] for key in of_scene]
    build = [*table_with(width=75, depth=40, height=9, x=15), *from_toolbox("Table"), *(step for field, value in (("height", 3), ("width", 52), ("depth", 40)) for step in typed(f"Part {field}", str(value))), *typed("Turn about Z", "20"), "click-on Orange", *from_toolbox("SO-101"), *typed("Turn about Z", "-15"), *BOX, *typed("Part width", "7.77"), *typed("Turn about Z", "33"), "click-on Purple",
             *from_toolbox("Ball", "Cylinder"), *typed("Turn about X", "90"), f"drop {folder / 'wedge.stl'}", "wait 0.1", READ, *typed("Turn about Y", "-25"), "click-on Copy"]
    run = simulate(folder, port, [
        "wait 0.3", *build, "key g", "drag 60 400 130 380", "wait 1.6", "drag 60 400 60 400", "wait 1.6", "state built", "shot built",
        *save_as("my bench"), "state saved", *BOX, "state changed", "click-on Undo", "state changed_back",
        *NEW, "state new", "key 1", THERE, *OPEN, "wait 0.1", "state choosing", "click-on Home", *open_world("my bench"), THERE, "state opened", "wait 0.3", "shot opened",
        *NEW, *from_toolbox("Ball"), "click-on World", SCENE_NAME, "wait 0.1", "type ^my bench", "click-on Save", "state name_taken", "click-on Home", "click-on Undo", "click-on Undo", "state undone_to_opened", "quit"], STUDIO)
    c.ran_clean(run)
    built, saved, opened = run["built"], run["saved"], run["opened"]
    c("what was built is not saved yet", (built["scene_unsaved"], built["scene"]) == ("1", ""), built["scene_unsaved"])
    c("Save saves it under the name typed", (saved["scene_unsaved"], saved["scene"], saved["status"]) == ("0", "my bench", "Saved my bench."), saved["status"])
    files = sorted(p.name for p in (folder / "scenes" / "my bench").iterdir())
    c("... with the STL file in it once, though two parts have it", len(files) == 2 and files[1] == "scene.xml" and files[0].endswith(".stl"), files)
    c("a change makes it unsaved, and undoing that saved again", (run["changed"]["scene_unsaved"], run["changed_back"]["scene_unsaved"]) == ("1", "0"), run["changed_back"]["scene_unsaved"])
    c("New leaves only the arm and the table", list(things(run["new"])) == ["SO-101", "table"] and run["new"]["scene"] == "", run["new"]["parts"])
    c("Open lists the scenes there are", "my bench" in controls(run["choosing"]), run["choosing"]["controls"])
    c("opened, every part, table and robot, the grid and the view are as they were saved", seen(opened) == seen(built), list(zip(seen(opened), seen(built))))
    c("... and it is known as saved", (opened["scene"], opened["scene_unsaved"], opened["status"]) == ("my bench", "0", "Opened my bench."), opened["status"])
    width, height, first = png_pixels(folder / "built.png")
    second = png_pixels(folder / "opened.png")[2]
    view = 3 * (width * 840 // 1280)
    rows = slice(height * 50 // 800, height * 690 // 800)  # between the chips and the message over the view
    differing = sum(1 for a, b in zip(first[rows], second[rows]) for x in range(0, view, 3) if max(abs(p - q) for p, q in zip(a[x:x + 3], b[x:x + 3])) > 2)
    c("... and the picture is the same", differing == 0, f"{differing} pixels differ")
    taken = run["name_taken"]
    c("another scene is not written over", taken["status"].startswith("There is already a world called my bench.") and taken["scene_unsaved"] == "1", taken["status"])
    c("undo goes back to the scene that was open", run["undone_to_opened"]["parts"] == opened["parts"] and run["undone_to_opened"]["scene"] == "my bench", run["undone_to_opened"]["scene"])

    # In another run of the program, in both styles, and scenes with something wrong.
    scenes = folder / "scenes"
    text = (scenes / "my bench" / "scene.xml").read_text()
    for name, broken in {"cut": text[:400], "newer": text.replace('version="3"', 'version="7"'), "no file": text.replace(files[0], "lost.stl"), "wrong": text.replace('hue="0.', 'hue="-0.')}.items():
        (scenes / name).mkdir()
        (scenes / name / "scene.xml").write_text(broken)
    words = {"cut": "its scene.xml is damaged.", "newer": "it was saved by a newer version of the simulator.", "no file": "lost.stl is not there any more.", "wrong": "is missing or wrong."}
    for style in ("studio", "traced"):
        opened_anew = ["wait 0.5", *open_world("my bench"), THERE, "state opened"]
        tries = [step for name in words for step in (*open_world(name), f"state {name}")]
        run = simulate(folder, port, opened_anew + (tries if style == "studio" else ["wait-for traced done 20"]) + ["state end", "quit"], ["--style", style])
        c.ran_clean(run)
        c(f"{style}: opened in a new run of the program it is the same", seen(run["opened"]) == seen(built), list(zip(seen(run["opened"]), seen(built))))
        if style == "traced":
            continue
        for name, why in words.items():
            said = run[name]
            c(f"a scene that is broken ({name}) is not opened, and the reason is said", said["status"].startswith(f"Could not open {name}: ") and said["status"].endswith(why) and said["status_is_warning"] == "1", said["status"])
            c(f"... and the scene that was open stays ({name})", said["parts"] == run["opened"]["parts"] and said["scene"] == "my bench", said["scene"])

    # What counts as saved is what the file holds.
    run = simulate(folder, port, ["wait 0.4", *open_world("my bench"), "state opened", *open_world("my bench"), "state again", "click-on Undo", "wait 0.1", "state undone", *NEW,
                                  *BOX, *typed("Part X", "24.8"), *save_as("one box"), "quit"], STUDIO)
    c.ran_clean(run)
    c("opening the scene that is open is one step", number(run["again"], "undo_steps") == number(run["opened"], "undo_steps") + 1, run["again"]["undo_steps"])
    undone = run["undone"]
    c("... and after its Undo the scene still counts as saved", (undone["scene"], undone["scene_unsaved"], undone["undo_steps"], undone["parts"]) == ("my bench", "0", run["opened"]["undo_steps"], run["opened"]["parts"]), (undone["scene_unsaved"], undone["undo_steps"]))

    file = scenes / "one box" / "scene.xml"
    x, width = 0.2477409103746701, 0.0412345678901
    assert all(metres * 100 / 100 != metres for metres in (x, width))
    before, box = file.read_text().split('<part name="box-1"')
    for side, metres in {"x": x, "width": width}.items():
        box = re.sub(rf'\b{side}="[^"]*"', f'{side}="{metres!r}"', box, count=1)
    file.write_text(f'{before}<part name="box-1"{box}')
    esc = lambda field, name: [f"click-on {field}", "type ^20", "state typing", "key esc", "wait 0.1", f"state {name}"]
    run = simulate(folder, port, ["wait 0.4", *open_world("one box"), "click-on box-1", "state opened", *esc("Part X", "place"), *esc("Part width", "size"), "quit"], STUDIO)
    c.ran_clean(run)
    c("typing a number makes the scene unsaved", run["typing"]["scene_unsaved"] == "1", run["typing"]["scene_unsaved"])
    for name in ("place", "size"):
        now = run[name]
        c(f"Esc puts the {name} back to the last digit: the scene is saved as before, with nothing more to undo", (now["scene_unsaved"], now["undo_steps"], now["parts"]) == ("0", run["opened"]["undo_steps"], run["opened"]["parts"]), (now["scene_unsaved"], now["undo_steps"], now["parts"]))


def build_leaving(c, root, port):
    """New and Open ask about a scene that is not saved. Undo after saving under another name does not go back to the other scene's file."""
    folder = make_folder(root, "build-leaving", {})
    scene = lambda name: (folder / "scenes" / name / "scene.xml").read_text()
    run = simulate(folder, port, ["wait 0.3", *BOX, *save_as("first"), *from_toolbox("Ball"), *save_as("second"), "state second", "click-on Undo", "state undone",
                                  *from_toolbox("Cylinder"), "click-on Save", "wait 0.1", READ, "state saved_again", "quit"], STUDIO)
    c.ran_clean(run)
    c("undo after saving under another name keeps that name", (run["undone"]["scene"], run["undone"]["scene_unsaved"], list(parts(run["undone"]))) == ("second", "1", ["box-1"]), run["undone"]["scene"])
    c("... so that the next Save goes there", run["saved_again"]["status"] == "Saved second." and "cylinder-1" in scene("second"), run["saved_again"]["status"])
    c("... and leaves the first scene alone", "box-1" in scene("first") and "cylinder-1" not in scene("first") and "ball-1" not in scene("first"), scene("first"))

    (folder / "scenes" / "half").mkdir()  # what a save that failed leaves behind
    (folder / "scenes" / "half" / "wedge.stl").touch()
    run = simulate(folder, port, ["wait 0.3", *BOX, *OPEN, "wait 0.1", "state choosing", "click-on Home", *save_as("half"), "state saved_half", "quit"], STUDIO)
    c("a folder without a scene in it is not offered to open", "half" not in controls(run["choosing"]) and "first" in controls(run["choosing"]), run["choosing"]["controls"])
    c("... and its name can still be used", run["saved_half"]["status"] == "Saved half." and "box-1" in scene("half"), run["saved_half"]["status"])

    open_first = [*OPEN, "wait 0.1", "click-on first", "click-on Open"]
    run = simulate(folder, port, ["wait 0.3", *from_toolbox("Ball"), *NEW, "state asked_new", "click-on Cancel", "state cancelled", *NEW, "key esc", "state escaped",
                                  *open_first, "state asked_open", "click-on Do not save", "wait 0.1", READ, "state opened", "click-on Home", "click-on Undo", "state undone",
                                  *open_first, "click-on Save it first", "wait 0.1", READ, "wait 0.1", READ, "state saved_and_opened", "click-on Home", *NEW, "state new", "quit"], STUDIO)
    c.ran_clean(run)
    c("New asks first when something is not saved", {"Save it first", "Do not save", "Cancel"} <= set(controls(run["asked_new"])) and "ball-1" in parts(run["asked_new"]) and "start a new one?" in run["asked_new"]["status"], run["asked_new"]["status"])
    c("... Cancel and Esc go on", all("ball-1" in parts(run[name]) and "+ Box" in controls(run[name]) for name in ("cancelled", "escaped")), run["escaped"]["controls"])
    c("Open asks too", "open first?" in run["asked_open"]["status"], run["asked_open"]["status"])
    c("... without saving it opens the other one", list(parts(run["opened"])) == ["box-1"] and run["opened"]["scene"] == "first", run["opened"]["parts"])
    c("... and undo still brings the unsaved one back", list(parts(run["undone"])) == ["ball-1"] and run["undone"]["scene"] == "", (run["undone"]["parts"], run["undone"]["scene"]))
    c("... and saving first does both", run["saved_and_opened"]["scene"] == "first" and "ball-1" in scene("world-01"), run["saved_and_opened"]["scene"])
    c("with nothing unsaved New does not ask", parts(run["new"]) == {} and run["new"]["scene"] == "", run["new"]["parts"])


def leaving_with_motors(c, root, port):
    """While the arm is at work, here a pretend one, no scene in the list can be opened. So no question takes the place of the button that stops the arm."""
    folder = make_folder(root, "leaving-motors", {"wave": wave(20)})
    first, again = [*plays_on_arm(), "wait 1.5"], [*PICK_ARM, "tick Move the real arm", *plays("wave"), "key cmd-s", "wait 0.1", READ, "click-on Play physics", "click-on Switch the motors on and play", "wait 1.5"]
    run = simulate(folder, port, ["wait 0.3", *BOX, *save_as("one"), *from_toolbox("Ball"), *save_as("two"), *BOX, *first, "click-on World", "wait 0.1", "click-on one", "state list",
                                  "click-on Open", "wait 0.2", "state pressed", "key esc", "wait 0.1", "state escaped", "wait-for motors_on 0 30", "wait 0.1", "click-on Open", "wait 0.1", "state asked", "click-on Do not save", "wait 0.1", READ, "state opened",
                                  *again, "click-on World", "wait 0.1", "click-on two", "click-on Open", "wait 0.3", "state all_saved", "click-on Home", "wait 0.1", "state back", "click-on Stop: back to rest", "wait-for motors_on 0 30", "wait 0.1",
                                  *open_world("two"), "state opened_two", "quit"], STUDIO)
    c.ran_clean(run)
    can_be_stopped = lambda name: (run[name]["motors_on"], run[name]["asked_to_finish"]) == ("1", "0") and "Stop: back to rest" in controls(run[name])
    c("the list of scenes is up while the arm plays", can_be_stopped("list") and "one" in controls(run["list"]), run["list"]["controls"])
    c("a click on a scene asks nothing then, and the button that stops the arm stays", can_be_stopped("pressed") and "Do not save" not in controls(run["pressed"]), run["pressed"]["controls"])
    c("... and nothing is opened", (run["pressed"]["scene"], run["pressed"]["parts"]) == ("two", run["list"]["parts"]), run["pressed"]["scene"])
    c("... and Esc sends the arm to rest", run["escaped"]["asked_to_finish"] == "1", run["escaped"]["asked_to_finish"])
    c("with the arm at rest the same click asks", "Do not save" in controls(run["asked"]) and "open one?" in run["asked"]["status"], run["asked"]["status"])
    c("... and opens the scene", run["opened"]["scene"] == "one" and list(parts(run["opened"])) == ["box-1"], (run["opened"]["scene"], run["opened"]["parts"]))
    c("a scene that is all saved is not swapped either while the arm plays", can_be_stopped("all_saved") and (run["all_saved"]["scene"], run["all_saved"]["parts"]) == ("one", run["opened"]["parts"]), run["all_saved"]["scene"])
    c("... but one can go back from the list", can_be_stopped("back") and "+ Box" in controls(run["back"]), run["back"]["controls"])
    c("... and with the arm at rest it is", run["opened_two"]["scene"] == "two", run["opened_two"]["scene"])

    write_recording(folder / "streamer" / "recordings" / "wave.txt", wave(20))  # The first one is in the worlds now.
    run = simulate(folder, port, ["wait 0.3", *BOX, *plays_on_arm(), "wait 3", "close", "wait 0.1", "close", "wait 0.1", "state asked",
                                  "click-on Quit without saving", "wait 5", "state still_there"], STUDIO)
    asked = run["asked"]
    c("closing the window twice asks about the scene, but by then the arm was told to go to rest", (asked["motors_on"], asked["asked_to_finish"]) == ("1", "1") and "Quit without saving" in controls(asked), (asked["asked_to_finish"], asked["controls"]))
    c("... and it can still be quit at once", run.code == 0 and "still_there" not in run.states, (run.code, list(run.states)))


def build_quit(c, root, port):
    """Closing the program with something unsaved asks first."""
    folder = make_folder(root, "build-quit", {})
    scenes = folder / "scenes"
    run = simulate(folder, port, ["wait 0.3", *BOX, "click-on View", "close", "wait 0.2", "state asked", "click-on Cancel", "wait 0.2", "state stayed", "click-on SO-101", "close", "wait 0.2", "state asked_on_arm", "click-on Cancel", "close", "wait 0.2",
                                  "click-on Save and quit", "wait 5", "state still_there"], STUDIO)
    c("closing the window asks, whatever page is open", {"Save and quit", "Quit without saving", "Cancel"} <= set(controls(run["asked"])), run["asked"]["controls"])
    c("... with nothing else to press on that page", not {"Shoulder pan", "Play physics", "+ Box"} & set(controls(run["asked_on_arm"])) and "Save and quit" in controls(run["asked_on_arm"]), run["asked_on_arm"]["controls"])
    c("Cancel goes on", "Save and quit" not in controls(run["stayed"]) and "box-1" in parts(run["stayed"]), run["stayed"]["controls"])
    c("Save and quit does both", run.code == 0 and "still_there" not in run.states and [p.name for p in scenes.iterdir()] == ["world-01"], (run.code, list(run.states)))
    run = simulate(folder, port, ["wait 0.3", *BOX, "close", "wait 0.2", "click-on Quit without saving", "wait 5", "state after"], STUDIO)
    c("Quit without saving only quits", run.code == 0 and "after" not in run.states and [p.name for p in scenes.iterdir()] == ["world-01"], (run.code, list(run.states)))
    run = simulate(folder, port, ["wait 0.3", *BOX, "click-on Undo", "close", "wait 5", "state after"], STUDIO)
    c("with nothing unsaved it quits at once", run.code == 0 and "after" not in run.states, (run.code, list(run.states)))


SCENARIOS = [
    tabs, pages, stop_keys, esc_never_closes, select_lets_go, dock_says_branch, stop_before_sliders, one_stop, home_tools, scaling, scaling_under_arm, turning, handles_in_use, explorer, toolbox, world, home_many_parts, home_tidy, build_parts, build_colors, build_materials, build_table, build_while_moving, build_with_motors, build_stop_keys, build_and_recordings, build_fields, build_touching, build_tables, build_tables_stop_arm, build_robots, build_without_arm, pages_without_arm, build_arm_in_use, view_without_arm, build_saved_without_arm, build_objects, build_overlaps, build_files, build_limits, build_scenes, build_leaving, leaving_with_motors, build_quit, fold_home, idle_views_pictures, gliding, wrist_view, real_arm_is_off_at_first, playback_on_screen, rename_and_delete, long_list, record_by_hand, record_with_sliders, pose_on_screen,
    drive_the_arm, close_while_driving, play_on_the_arm, play_on_the_arm_to_the_end, live_arm, command_line, rendering, styles, table_grid, light, video,
    tools,
    camera_faster_with_shift, played_from_command_line, arm_on_screen_may_go,
]
# All of them share one graphics chip, so they are run in turns. First those that trace, together: beside them a window in Studio gets 15 to 27
# frames a second, and under 30 the pretend arm falls behind the clock. Then all that are in Studio throughout, four at a time.
TRACING = (idle_views_pictures, command_line, build_materials)
# And at last, each by itself: two that look how long a file holds up the window, one that holds the window to its frame rate, one that looks at the camera in the
# middle of half a second's movement, and those that compare pictures pixel by pixel. With three others drawing, Studio's own picture comes out a level off in a few pixels now and then.
ALONE = (build_files, build_limits, video, gliding, rendering, styles, table_grid, light, build_scenes)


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


def main() -> int:
    wanted = for_this_turn(named_in_the_command(SCENARIOS), ALONE)
    turns = [[s for s in wanted if s in TRACING], [s for s in wanted if s not in TRACING + ALONE], *([s] for s in wanted if s in ALONE)]
    return run_in_turns(turns, "menu")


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


if __name__ == "__main__":
    sys.exit(main())
