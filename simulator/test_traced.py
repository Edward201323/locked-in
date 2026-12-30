#!/usr/bin/env python3
"""Try to break the traced view, the style the simulator starts in. Needs no arm; about three minutes.

    python simulator/test_traced.py            # everything
    python simulator/test_traced.py close      # only the scenarios whose name contains "close"
    python simulator/test_traced.py -v         # list every check, and how long each scenario takes

Works like test_menu.py, and borrows its folders, stand-in scripts and --do runner. The rule behind most checks: a
traced picture on screen is of exactly the pose, camera, size and grid that the window shows now, or `state` says that
it is not. It tells what the picture is of (the traced_ lines) next to how things are now, and the frame log tells which
picture was on screen in each frame.
"""

import contextlib
import os
import pathlib
import signal
import subprocess
import sys
import tempfile
import time
import traceback

from camera import VIEWS, circling, looks_from, on_gripper
from menu_state import number, numbers
from menu_steps import DELETE_ARM, LIGHTS, OPEN_REAL_ARM, SWITCH_ON, THERE, open_world, plays, save_as
from pictures import png_pixels
from simulator_run import Checks, ROLL, SIMULATOR, STUDIO, free_port, make_folder, simulate, wave

os.environ["SO101_HIDDEN"] = "1"
DONE = "wait-for traced done 60"
QUICK = ["--trace-samples", 24]  # for the scenarios that have to see a picture finished, but not how good it is
NAMED = [f"traced_{key}" for key in ("moment", "samples", "ms", "eye", "heading_deg", "pitch_deg", "roll_deg", "joints", "grid", "light", "size")]
# Things that move are to be seen moving. With the chip to itself the traced view shows 56 pictures a second here, in small windows. When others
# keep the chip busy it is fewer, and that is no mistake. But as many as a film has it must be: the tracer before this one made 14 to 21.
FEWEST = 24


class Missing(Exception):
    """`state` does not say it."""


def of(state: dict, key: str) -> str:
    if key not in state: raise Missing(key)
    return state[key]


ON_SCREEN = [*OPEN_REAL_ARM, "untick Move the real arm", "click-on Real arm", *plays("wave"), "untick Physics"]


def apart(state: dict, a: str, b: str) -> float:
    return max(abs(x - y) for x, y in zip(numbers(state, a), numbers(state, b)))


def honest(check, state: dict, when: str, moving=False) -> None:
    """No picture of another pose, camera, size, grid or light is shown as if it were this one."""
    phase = of(state, "traced")
    if phase in ("off", "waiting", "failed"):
        check(f"{when}: with Studio on screen, no traced picture is named", not any(of(state, key) for key in NAMED), {key: state[key] for key in NAMED})
        return
    late = int(of(state, "traces_started")) - int(state["traced_moment"])
    seen = {key: state[key] for key in ("traced", "traced_eye", "eye", "traced_heading_deg", "heading_deg", "traced_joints", "arm_pose", "traced_grid", "table_grid", "traced_light", "light")} | {"late": late}
    if phase == "moving" and late > 0:
        # Then it may be behind, but not by much.
        check(f"{when}: the picture is only just behind what moves", moving and apart(state, "traced_joints", "arm_pose") < 0.25, seen)
        return
    # The arm may have moved on by a frame or two, and a real one trembles.
    fits = apart(state, "traced_eye", "eye") < 1e-6 and apart(state, "traced_heading_deg", "heading_deg") < 1e-6 and apart(state, "traced_pitch_deg", "pitch_deg") < 1e-6 \
        and apart(state, "traced_roll_deg", "roll_deg") < 1e-6 and apart(state, "traced_joints", "arm_pose") < (0.25 if moving else 0.004) and (state["traced_grid"], state["traced_light"]) == (state["table_grid"], state["light"])
    check(f"{when}: the picture is of what the window shows", late == 0 and fits, seen)
    ms = float(state["traced_ms"])
    check(f"{when}: the time it took makes sense", 0 < ms < 90000, f"{ms} ms")


def finished(check, state: dict, when: str) -> None:
    """The last picture there will be of this view: in all its pixels, and it fits."""
    check(f"{when}: the picture is finished", of(state, "traced") == "done", state["traced"])
    honest(check, state, when)
    if state["traced_size"]:
        across, down = numbers(state, "traced_size")
        view, high = float(state["view_width"]), float(state["window"].split()[1])
        check(f"{when}: ... with a pixel for each of the view's", across / view == down / high and across % view == 0, f"{across:.0f} x {down:.0f} for a view of {view:.0f} x {high:.0f}")


class Frames:
    """The frame log: when each frame began, how long it lasted, which traced picture it showed and how wide that was."""

    def __init__(self, path: pathlib.Path):
        rows = [line.split(",") for line in path.read_text().splitlines()[1:]]
        self.rows = [(float(row[0]), float(row[1]), int(row[5]) if row[5] else 0, int(row[6]) if row[6] else 0) for row in rows]

    def between(self, first: float, last: float) -> list:
        return [row for row in self.rows if first <= row[0] <= last]

    def longest(self, first: float, last: float = 1e9) -> float:
        return max(row[1] for row in self.between(first, last))

    def changes(self, first: float, last: float) -> float:
        """How many times a second another traced picture came on screen."""
        shown = [row[2] for row in self.between(first, last)]
        return sum(b != a and b > 0 for a, b in zip(shown, shown[1:])) / (last - first)


@contextlib.contextmanager
def environment(**values):
    before = {key: os.environ.get(key) for key in values}
    os.environ.update(values)
    try:
        yield
    finally:
        for key, value in before.items():
            os.environ.pop(key) if value is None else os.environ.update({key: value})


class Look:
    """The 3D view in a picture of the whole window, or a picture of the view alone."""

    def __init__(self, path: pathlib.Path, state: dict = None):
        self.width, self.height, self.rows = png_pixels(path)
        self.scale = 1
        if state:
            across = float(state["window"].split()[0])
            self.scale = self.width / across
            self.width = round(float(state["view_width"]) * self.scale)

    def at(self, x: float, y: float) -> tuple:
        """The colour at a point of the window, from the 3 x 3 pixels there."""
        px, py = round(x * self.scale), round(y * self.scale)
        spots = [self.rows[py + dy][3 * (px + dx):3 * (px + dx) + 3] for dx in (-1, 0, 1) for dy in (-1, 0, 1)]
        return tuple(sum(spot[k] for spot in spots) / 9 for k in range(3))

    def middle(self) -> list:
        """Rows of the part where nothing is drawn over the picture: below the chips, above the axes."""
        return [self.rows[y][30 * 3:(self.width - 30) * 3] for y in range(self.height // 5, self.height * 6 // 10, 5)]


def differ(a: Look, b: Look) -> float:
    """How far two pictures are from each other, in levels, on average over their middles."""
    pairs = [(p, q) for one, two in zip(a.middle(), b.middle()) for p, q in zip(one[::7], two[::7])]
    return sum(abs(p - q) for p, q in pairs) / len(pairs)


def rows_apart(a: Look, b: Look) -> float:
    """The part of the rows that are not the same, pixel by pixel."""
    pairs = list(zip(a.middle(), b.middle()))
    return sum(one != two for one, two in pairs) / len(pairs)


def saved(folder: pathlib.Path) -> list:
    return sorted((folder / "shots").glob("*.png"), key=lambda path: path.stat().st_mtime)


def start(check, root, port):
    """The first seconds: Studio until there is a picture, then the traced one, better and better until it is clean. Nothing waits for it."""
    folder = make_folder(root, "start", {})
    run = simulate(folder, port, ["state at_once", DONE, "state done", "shot traced", "wait 0.3", "key p", "wait 0.4", "click-on View", "click-on Studio", "wait 0.4", "state studio", "shot studio",
                                    "wait 0.3", "quit"], ["--size", 640, 400, "--frame-log", folder / "frames.csv"])
    check.ran_clean(run)
    first, done = run["at_once"], run["done"]
    check("it starts in the traced style, and half a second later that is at work", first["style"] == "traced" and of(first, "traced") != "off" and int(of(first, "traces_started")) > 0,
      (first["style"], first["traced"], first["traces_started"]))
    honest(check, first, "after half a second"), finished(check, done, "a little later")
    check("Studio has no traced picture", of(run["studio"], "traced") == "off", run["studio"]["traced"])
    honest(check, run["studio"], "in Studio")

    frames = Frames(folder / "frames.csv")
    shown = [row for row in frames.rows if row[2]]
    check("the frame log says from when on there is a traced picture", shown and frames.rows[0][2] == 0 and shown[0][0] < float(done["time"]), shown[0] if shown else "never")
    check("... of ever newer moments", all(b[2] >= a[2] for a, b in zip(shown, shown[1:])), "")
    last = frames.between(0, float(done["time"]))[-1]
    check("... and at the end the finished one, in its full width", last[2:] == (int(done["traced_moment"]), int(done["traced_size"].split()[0])), (last, done["traced_moment"], done["traced_size"]))
    # Far more than it takes, so that a busy computer does not matter: a window that waits for the whole picture is what this is for.
    check("getting ready does not hold the window up for a second", frames.longest(0.4, float(first["time"])) < 1000, f"{frames.longest(0.4, float(first['time'])):.0f} ms")
    check("while it traces the window does not stand still", frames.longest(float(first["time"]) + 0.1) < 500, f"{frames.longest(float(first['time']) + 0.1):.0f} ms")

    traced, studio = Look(folder / "traced.png", done), Look(folder / "studio.png", run["studio"])
    check("the picture on screen is not Studio's", rows_apart(traced, studio) > 0.9, f"{rows_apart(traced, studio):.0%} of the rows differ")
    check("... but one of the same thing from the same place", differ(traced, studio) < 25, f"{differ(traced, studio):.1f} levels apart on average")
    check("P saves what the view shows", len(saved(folder)) == 1 and rows_apart(Look(saved(folder)[0]), traced) == 0, len(saved(folder)))


def switching(check, root, port):
    """From Traced to Studio and back, at every stage of the tracer's work and with things changed in between."""
    folder = make_folder(root, "switching", {})
    to_and_fro = [step for n in range(4) for step in ("click-on Studio", f"state studio{n}", "click-on Traced", *([f"wait {0.1 * n:.1f}"] if n else []), f"state traced{n}")]
    run = simulate(folder, port, ["click-on View", *to_and_fro, DONE, "state done", "click-on Studio", "state left", "wait 0.6", "state resting", "click-on Traced", "state back",
                                    "click-on Studio", "key 2", THERE, "click-on Traced", "state moved", DONE, "state moved_done",
                                    "click-on Studio", "key g", "click-on Traced", "state grid", "click-on Studio", "key g", "pose 20 -20 30 40 0 0.5", "click-on Traced", "state posed", DONE,
                                    "state posed_done", "quit"], ["--size", 800, 500, "--frame-log", folder / "frames.csv", *QUICK])
    check.ran_clean(run)
    for n in range(4):
        check(f"switch {n}: Studio at once, and then Traced", (run[f"studio{n}"]["style"], run[f"traced{n}"]["style"]) == ("studio", "traced"), (run[f"studio{n}"]["style"], run[f"traced{n}"]["style"]))
        honest(check, run[f"studio{n}"], f"switch {n}, in Studio"), honest(check, run[f"traced{n}"], f"switch {n}, in Traced")
    finished(check, run["done"], "after all that")
    check("in Studio the tracer rests", run["left"]["traces_started"] == run["resting"]["traces_started"] == run["done"]["traces_started"], (run["done"]["traces_started"], run["resting"]["traces_started"]))
    check("... and the finished picture is there again at once when nothing has changed", run["back"]["traced"] == "done", run["back"]["traced"])
    for name in ("back", "moved", "grid", "posed"): honest(check, run[name], name)
    for name in ("moved_done", "posed_done"): finished(check, run[name], name)
    looks_from(check, run["moved_done"], "front", "a view chosen in Studio holds in Traced")
    longest = Frames(folder / "frames.csv").longest(float(run["studio0"]["time"]) - 0.2)
    check("no switch holds the window up", longest < 500, f"{longest:.0f} ms")


def while_the_view_moves(check, root, port):
    """Dragged, walked with a key and gliding to another view: the traced picture itself goes along, and in the end it is of where the camera came to rest."""
    folder = make_folder(root, "view", {})
    run = simulate(folder, port, [DONE, "state before", "drag 300 200 440 190", *[f"state drag{n}" for n in range(4)], "wait 0.6", DONE, "state dragged",
                                    "hold d 0.6", "state walking", "wait 0.6", DONE, "state walked", "key 4", "state gliding", THERE, DONE, "state top",
                                    "key 2", "drag 300 200 330 200", "state taken", "wait 1.4", DONE, "state taken_done", "quit"],
                     ["--size", 640, 400, "--hide-menu", "--frame-log", folder / "frames.csv", *QUICK])
    check.ran_clean(run)
    frames = Frames(folder / "frames.csv")
    turned = lambda name, key="heading_deg": (float(run["before"]["heading_deg"]) - float(of(run[name], key))) % 360  # to the right, from where it began
    for n in range(4):
        name = f"drag{n}"
        honest(check, run[name], name, True)
        if run[name]["traced_heading_deg"]:
            check(f"{name}: the picture is of a view the camera had on its way, not long ago", -1e-6 <= turned(name, "traced_heading_deg") <= turned(name) + 1e-6 and turned(name) - turned(name, "traced_heading_deg") < 14,
              f"turned by {turned(name):.1f} degrees, the picture is of {turned(name, 'traced_heading_deg'):.1f}")
    pictures = [turned(f"drag{n}", "traced_heading_deg") for n in range(4) if run[f"drag{n}"]["traced_heading_deg"]]
    check("... each time of another", len(pictures) == 4 and all(b > a + 1 for a, b in zip(pictures, pictures[1:])), pictures)
    # Each began a quarter of a second or more after the look before it and before the look after it. In the time from the latest it can have begun
    # to the soonest it can have ended it was under way for certain.
    for name, before, after, lasted in (("dragged", "before", "drag0", 1.2), ("walked", "dragged", "walking", 0.6), ("gliding to Top", "walked", "gliding", 0.5)):
        many = frames.changes(float(run[after]["time"]) - 0.25, float(run[before]["time"]) + 0.25 + lasted)
        check(f"while the view is {name}, the traced picture keeps changing", many >= FEWEST, f"{many:.0f} pictures a second")
    for name in ("dragged", "walked", "top", "taken_done"): finished(check, run[name], name)
    check("walking takes the camera along", apart({"a": run["walked"]["traced_eye"], "b": run["dragged"]["traced_eye"]}, "a", "b") > 0.1, run["walked"]["traced_eye"])
    check("the camera glides in the traced view too", run["gliding"]["gliding"] == "1" and 20 < circling(run["gliding"])[1] < 85, run["gliding"]["gliding"])
    honest(check, run["gliding"], "gliding", True), looks_from(check, run["top"], "top", "and arrives")
    check("dragging takes over from the glide", run["taken"]["gliding"] == "0" and run["taken"]["eye"] == run["taken_done"]["eye"] and 15 < circling(run["taken"])[1] < 85, run["taken"]["eye"])
    longest = frames.longest(float(run["before"]["time"]))
    check("the window does not stand still meanwhile", longest < 500, f"{longest:.0f} ms")


def what_is_on_screen(check, root, port):
    """The pose jumps, and pictures of the window are held against what `state` says the picture on screen is of: told by the pixels, it is that pose."""
    folder = make_folder(root, "screen", {})
    poses = {"up": "0 0 0 0 0 0.5", "folded": "0 -94 97 79 86 0.13", "turned": "50 10 20 30 0 0.5"}
    names = list(poses)
    known = [step for name in names for step in (f"pose {poses[name]}", DONE, f"state known_{name}", f"shot known_{name}", "wait 0.2")]
    jumps = [step for n in range(9) for step in (f"wait {0.07 * n:.2f}", f"pose {poses[names[n % 3]]}", f"state before{n}", f"shot jump{n}", f"state after{n}")]
    run = simulate(folder, port, [*known, *jumps, "quit"], ["--size", 520, 320, "--hide-menu", *QUICK])
    check.ran_clean(run)
    pictures = {name: Look(folder / f"known_{name}.png", run[f"known_{name}"]) for name in names}
    for name in names: finished(check, run[f"known_{name}"], f"known_{name}")
    judged, wrong = 0, []
    for n in range(9):
        before, after = run[f"before{n}"], run[f"after{n}"]
        honest(check, after, f"jump {n}")
        # Only if the same one was there before and after is it known which one is in the picture taken between.
        if not of(before, "traced_moment") or before["traced_moment"] != after["traced_moment"]: continue
        judged += 1
        said = min(names, key=lambda name: max(abs(a - b) for a, b in zip(numbers(before, "traced_joints"), numbers(run[f"known_{name}"], "traced_joints"))))
        look = Look(folder / f"jump{n}.png", before)
        seen = min(names, key=lambda name: differ(look, pictures[name]))
        if said != seen: wrong.append(f"jump{n}.png shows {seen}, and the state says {said}")
    check("the picture on screen is of the pose that the state says", judged >= 5 and not wrong, f"{judged} of 9 could be judged. {'; '.join(wrong)}")


def while_the_arm_moves(check, root, port):
    """A recording plays, is paused and goes on; and the live arm, from pretend servos."""
    folder = make_folder(root, "moves", {"wave": wave(12)})
    run = simulate(folder, port, [*ON_SCREEN, "key space", "wait 1.5", *[f"state moving{n}" for n in range(8)], "key space", "wait 0.5",
                                    DONE, "state paused", "key space", "wait 1", "state resumed", "wait 0.5", "state live", "quit"],
                     ["--size", 520, 320, "--frame-log", folder / "frames.csv", *QUICK])
    check.ran_clean(run)
    for n in range(8): honest(check, run[f"moving{n}"], f"moving, look {n}", True)
    finished(check, run["paused"], "paused"), honest(check, run["resumed"], "moving again", True)
    at = [number(run[name], "jobs_at") for name in ("moving0", "moving7", "paused", "resumed", "live")]
    check("the recording went on, but for the pause", at == sorted(at) and at[4] - at[3] > 0.4 and number(run["live"], "jobs_going") == 1, at)
    frames = Frames(folder / "frames.csv")
    many = frames.changes(float(run["moving0"]["time"]), float(run["moving7"]["time"]))
    check("while a recording plays the traced picture keeps changing", many >= FEWEST, f"{many:.0f} pictures a second")
    longest = frames.longest(float(run["moving0"]["time"]))
    check("... and the window does not stand still", longest < 500, f"{longest:.0f} ms")

    folder = make_folder(root, "live", {})
    run = simulate(folder, port, [*OPEN_REAL_ARM, "click-on Follow live arm", "wait 2.4", "state live", "wait 0.3", "state live_on", "click-on Stop following", "wait 0.3", DONE, "state stopped", "quit"], ["--size", 520, 320, *QUICK])
    check.ran_clean(run)
    live = run["live"]
    check("the live arm is followed", live["source"] == "Live" and 95 < float(live["samples_per_second"]) < 130 and live["samples_lost"] == "0", (live["source"], live["samples_per_second"], live["samples_lost"]))
    check("... by the traced picture", of(live, "traced") == "moving" and int(run["live_on"]["traced_moment"] or 0) > int(live["traced_moment"] or 0) > 0, (live["traced"], live["traced_moment"], run["live_on"]["traced_moment"]))
    honest(check, live, "live", True), finished(check, run["stopped"], "stopped")


def from_the_wrist(check, root, port):
    """The camera on the wrist: each traced picture has it where the arm of the same picture holds it, while a recording plays and after."""
    folder = make_folder(root, "wrist", {"wave": wave(12)})
    run = simulate(folder, port, ["key 5", DONE, "state still", *ON_SCREEN, "key space", "wait 1.5", *[f"state moving{n}" for n in range(8)], "key space", "wait 0.5",
                                    DONE, "state paused", "quit"], ["--size", 520, 320, *QUICK])
    check.ran_clean(run)
    wanted = [v for part in on_gripper(run["still"], "traced_") for v in part]
    for name in [f"moving{n}" for n in range(8)] + ["paused"]:
        got = [v for part in on_gripper(run[name], "traced_") for v in part]
        check(f"{name}: the camera of the picture is on the wrist of its arm", max(abs(a - b) for a, b in zip(got, wanted)) < 1e-6, [round(v, 5) for v in got])
        honest(check, run[name], name, name != "paused")
    finished(check, run["still"], "still"), finished(check, run["paused"], "paused")
    check("the wrist rolled by a good deal in between", abs(numbers(run["moving7"], "traced_joints")[ROLL] - numbers(run["still"], "traced_joints")[ROLL]) > 0.2, run["moving7"]["traced_joints"])


def while_the_motors_are_on(check, root, port):
    """With the (pretend) motors on, a freeze would leave the arm without its driver. The goals and the picture must keep their pace."""
    folder = make_folder(root, "motors", {})
    run = simulate(folder, port, [*SWITCH_ON, "wait 2.5", "state driving", "dragball -40 -80", "state pressed", "wait 2", "state on",
                                    "close", "wait 20"], ["--size", 900, 600, "--frame-log", folder / "frames.csv"])
    longest = Frames(folder / "frames.csv").longest(float(run["driving"]["time"]))
    check("no frame takes longer than a second with the motors on", longest < 1000, f"{longest:.0f} ms")
    check("the motors were on, and stay on", (run["driving"]["motors_on"], run["on"]["motors_on"]) == ("1", "1"), (run["driving"]["motors_on"], run["on"]["motors_on"]))
    check("the ball drives the arm", run["on"]["slider_goal"] != run["driving"]["slider_goal"] and float(run["on"]["ik_miss"]) == 0, run["on"]["slider_goal"])
    check("closing the window still folds the arm home first", run.code == 0 and run.seconds > 6, f"exit {run.code} after {run.seconds:.1f} s")
    for name in ("driving", "pressed", "on"): honest(check, run[name], f"with the motors on, {name}", True)


def target(check, root, port):
    """The gripper's ball, which is drawn over the traced picture: where it belongs, lighter while it is held, and no new picture for its sake."""
    folder = make_folder(root, "target", {})
    size, opened = ["--size", 900, 600, *QUICK], [*OPEN_REAL_ARM, "untick Move the real arm", "click-on Real arm", "wait 1.5"]
    at = simulate(folder, port, [*opened, "state found", "quit"], STUDIO + size)["found"]["ik_ball_at"]
    run = simulate(folder, port, [*opened, DONE, "state shown", "shot shown", *[f"wheel {at} 0"] * 3, "state hovered", "dragball 0 0", "state held", "shot held", "wait 1.2", "state let_go",
                                    "dragball 60 -90", "wait 0.4", "state dragging", "wait 3", DONE, "state dragged", "shot dragged", "wait 0.3", "quit"], size)
    check.ran_clean(run)
    check("the ball is at the same place in both styles", run["shown"]["ik_ball_at"] == at, (run["shown"]["ik_ball_at"], at))
    colours = {name: Look(folder / f"{name}.png", run[name]).at(*numbers(run[name], "ik_ball_at")) for name in ("shown", "held", "dragged")}
    orange = lambda rgb: rgb[0] > 150 and rgb[0] > rgb[1] + 50 and rgb[1] > rgb[2] + 25
    for name in ("shown", "dragged"): check(f"{name}: there is an orange ball there", orange(colours[name]), [round(v) for v in colours[name]])
    check("it lights up while it is held", run["held"]["ik_grabbed"] == "1" and colours["held"][1] > colours["shown"][1] + 20, ([round(v) for v in colours["shown"]], [round(v) for v in colours["held"]]))
    asked = [run[name]["traces_started"] for name in ("shown", "hovered", "held", "let_go")]
    check("neither the mouse over it nor holding it still asks for a new picture", len(set(asked)) == 1 and run["let_go"]["traced"] == "done", asked)
    honest(check, run["dragging"], "dragging", True), finished(check, run["dragged"], "dragged")
    moved = max(abs(a - b) for a, b in zip(numbers(run["dragged"], "ik_target"), numbers(run["shown"], "ik_target")))
    check("dragging it moves the arm, as in Studio", moved > 0.03 and float(run["dragged"]["ik_miss"]) == 0, f"{moved:.3f} m")


def words_over_the_picture(check, root, port):
    """What the window writes and draws over the view is over the traced one as over Studio's: chips, readings, playback bar, axes."""
    folder = make_folder(root, "words", {"wave": wave(12)})
    both = [DONE, "wait 0.3", "state traced", "shot traced", "wait 0.2", "click-on Studio", "wait 0.4", "state studio", "shot studio", "wait 0.2"]
    alone = ["key p", "wait 0.4", "click-on Traced", "wait 0.4", "key p", "wait 0.4"]  # these pictures are without anything drawn over the view
    run = simulate(folder, port, [*ON_SCREEN, "key space", "wait 2.2", "key space", "wait 1.2", "click-on View",
                                    *both, *alone, *OPEN_REAL_ARM, "click-on Follow live arm", "wait 2.2", "key 4", THERE, "wait 0.4", "state live", "shot live", "quit"], ["--size", 900, 500, *QUICK])
    check.ran_clean(run)
    check("the picture is traced", (run["traced"]["traced"], run["studio"]["traced"]) == ("done", "off"), run["traced"]["traced"])
    over = {}
    for name, bare in zip(("studio", "traced"), saved(folder)):
        whole, view = Look(folder / f"{name}.png", run[name]), Look(bare)
        wide, high, scale = view.width / whole.scale, view.height / whole.scale, whole.scale
        # Points of the window: left, top, right, bottom.
        places = {"the chips": (0, 0, wide * 0.6, 40), "the frame rate": (wide - 90, 8, wide, 30), "the playback bar": (120, high - 46, wide - 120, high - 12), "the axes": (0, high - 110, 110, high)}
        for what, (left, top, right, bottom) in places.items():
            over[name, what] = sum(max(abs(a - b) for a, b in zip(whole.rows[y][3 * x:3 * x + 3], view.rows[y][3 * x:3 * x + 3])) > 8
                                   for y in range(round(top * scale), round(bottom * scale), 2) for x in range(round(left * scale), min(round(right * scale), view.width), 2))
    for what in places:
        here, there = over["traced", what], over["studio", what]
        # The number of frames is another one from second to second. The rest is the same to the pixel, but for spots where it has the colour of what is behind it.
        check(f"{what}: drawn over the traced picture as over Studio's", there > 40 and abs(here - there) < (0.5 if what == "the frame rate" else 0.1) * there, f"{here} spots, and {there} in Studio")
    live = run["live"]
    looks = {name: Look(folder / f"{name}.png", run[name]) for name in ("live", "traced")}
    def white_square_points(name, top, bottom):
        look, right = looks[name], number(run[name], "view_width") - 14
        return sum(min(look.rows[y][3 * x:3 * x + 3]) > 215 for y in range(round(top * look.scale), round(bottom * look.scale)) for x in range(round((right - 96) * look.scale), round(right * look.scale))) / look.scale ** 2
    for what, top, bottom in (("number", 29, 45), ("age", 46, 62)):
        there, before = white_square_points("live", top, bottom), white_square_points("traced", top, bottom)
        check(f"while samples arrive their {what} stands there as well", there > 40 and before < 5 and float(live["samples_per_second"]) > 0, f"{there:.0f} square points are white, and {before:.0f} while none arrive")


def close_in_the_middle(check, root, port):
    """The window's red button, `quit` and a signal soon after the start, while pictures come one after the other and while one gets better: gone soon, without a crash."""
    for n, (how, wait) in enumerate((("close", None), ("close", 0.05), ("close", 0.6), ("quit", 0.05), ("quit", 0.6))):
        folder = make_folder(root, f"{how}{n}", {})
        when = f"{how} {'half a second after the start' if wait is None else f'{wait} s after a view was asked for'}"
        run = simulate(folder, port, [*([] if wait is None else ["wait 0.5", "key 4", f"wait {wait}"]), "state last", *(["wait 0"] if wait is None else []), how, "wait 20"])
        took = time.time() - (folder / "states" / "last.txt").stat().st_mtime
        check(f"{when}: it was at work", of(run["last"], "traced") in ("waiting", "moving", "refining"), run["last"]["traced"])
        check(f"{when}: a clean exit", run.code == 0 and "error" not in run.err.lower(), f"exit {run.code}: {run.err[-200:]}")
        check(f"{when}: gone within three seconds", took < 3, f"{took:.2f} s")
    folder = make_folder(root, "signal", {})
    began = subprocess.Popen([str(SIMULATOR), "--port", str(port), "--streamer", str(folder / "streamer"), "--do", "; ".join(["drag 300 300 800 300", "wait 1.2"] * 8)],
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    time.sleep(2.5)
    check("still at work when the signal comes", began.poll() is None, began.returncode)
    began.send_signal(signal.SIGTERM)
    sent = time.time()
    began.communicate(timeout=10)
    check("ended by a signal: gone within three seconds", time.time() - sent < 3, f"{time.time() - sent:.2f} s")


def sizes(check, root, port):
    """Resized while it traces and after; the menu hidden; tiny; put away and brought back."""
    folder = make_folder(root, "sizes", {})
    run = simulate(folder, port, ["resize 900 600", "wait 0.3", "state smaller", DONE, "state smaller_done", "resize 1200 750", "state bigger", "shot bigger", DONE, "state bigger_done",
                                    "key tab", "wait 0.3", "state no_menu", DONE, "state no_menu_done", "key tab", "state menu", "resize 400 300", DONE, "state tiny_done",
                                    "minimize", "wait 0.6", "state away", "wait 0.6", "state still_away", "restore", "wait 0.6", DONE, "state restored_done", "quit"], QUICK)
    check.ran_clean(run)
    for name, state in run.states.items():
        finished(check, state, name) if name.endswith("_done") else honest(check, state, name)
    look = Look(folder / "bigger.png", run["bigger"])
    dark = sum(sum(row[x:x + 3]) < 60 for row in look.middle() for x in range(0, len(row) - 3, 60))
    check("a new size does not leave part of the view black", dark < 0.05 * sum(len(row) // 60 for row in look.middle()), f"{dark} black spots")
    away = run["away"]
    check("while the window is put away no picture is begun", away["traces_started"] == run["still_away"]["traces_started"] and of(away, "traced") == "waiting", (away["traced"], away["traces_started"], run["still_away"]["traces_started"]))

    folder = make_folder(root, "put_away", {})  # one that takes many seconds, so that it is under way for certain
    run = simulate(folder, port, ["wait-for traced refining 20", "state before", "minimize", "wait 0.6", "state away", "wait 0.6", "state still_away", "restore", "wait-for traced refining 20", "state back", "quit"],
                     ["--trace-samples", 100000])
    check.ran_clean(run)
    before, away, still_away, back = (run[name] for name in ("before", "away", "still_away", "back"))
    check("put away in the middle of a picture it rests", of(before, "traced") == "refining" and of(away, "traced") == of(still_away, "traced") == "waiting", (before["traced"], away["traced"], still_away["traced"]))
    check("... without beginning another", before["traces_started"] == away["traces_started"] == still_away["traces_started"], (before["traces_started"], away["traces_started"], still_away["traces_started"]))
    check("... and brought back it begins that picture again", int(back["traces_started"]) == int(still_away["traces_started"]) + 1, (still_away["traces_started"], back["traces_started"]))


def grid(check, root, port):
    """The table's grid under a finished picture: a new one with it, and one without it again."""
    folder = make_folder(root, "grid", {})
    run = simulate(folder, port, [DONE, "state first", "shot without", "key g", "state grid", DONE, "state grid_done", "shot with", "key g", DONE, "state gone_done", "shot gone", "wait 0.3", "quit"],
                     ["--size", 520, 320, "--hide-menu"])
    check.ran_clean(run)
    honest(check, run["grid"], "grid")
    for name in ("first", "grid_done", "gone_done"): finished(check, run[name], name)
    check("each time another picture", len({run[name]["traced_moment"] for name in ("first", "grid_done", "gone_done")}) == 3 and run["grid_done"]["traced_grid"] == "1", run["grid_done"]["traced_grid"])
    look = {name: Look(folder / f"{name}.png", run["first"]) for name in ("without", "with", "gone")}
    wide, high = look["with"].width, look["with"].height
    table = lambda name: [row[3 * (wide // 5):3 * (wide * 5 // 6)] for row in look[name].rows[high * 55 // 100:high * 95 // 100]]
    lines = lambda name: sum(a - b > 8 for one, two in zip(table("without"), table(name)) for a, b in zip(one[::3], two[::3]))
    check("the lines are in the picture", 0.002 < lines("with") / (wide * high) < 0.02, f"{lines('with')} of {wide * high} pixels are darker")  # Dark lines, as the top is light.
    check("... and gone again", lines("gone") == 0, f"{lines('gone')} pixels are darker")


def light(check, root, port):
    """Another light in the middle of a picture and after it: the traced view and Studio follow the same choice, and the first light comes back as it was."""
    folder = make_folder(root, "light", {})
    presets = LIGHTS.split("|")
    pick = lambda name: f"click-on Light: {name}"
    steps = ["click-on View", DONE, "state start_done", "shot traced-start"]
    for name in presets[1:]:
        steps += [pick(name), f"state {name}", "wait 0.3", f"state {name}_refining", DONE, f"state {name}_done", f"shot traced-{name}", "wait 0.2", "click-on Studio", "wait 0.3", f"shot studio-{name}", "wait 0.2", "click-on Traced", DONE]
    steps += [pick(presets[0]), "state back", DONE, "state back_done", "shot traced-back", "wait 0.2", "click-on Studio", "wait 0.3", f"shot studio-{presets[0]}", "wait 0.2", "quit"]
    run = simulate(folder, port, steps, ["--size", 800, 500, *QUICK])
    check.ran_clean(run)
    for name, state in run.states.items(): finished(check, state, name) if name.endswith("_done") else honest(check, state, name)
    check("each light is the one that was picked", [run[f"{name}_done"]["traced_light"] for name in ("start", *presets[1:], "back")] == [*presets, presets[0]], [run[f"{name}_done"]["traced_light"] for name in ("start", *presets[1:], "back")])
    look = {name: Look(folder / f"{name}.png", run["start_done"]) for name in ("traced-start", "traced-back", *(f"traced-{name}" for name in presets[1:]), *(f"studio-{name}" for name in presets))}
    check("back in the first light the finished picture is as it was", rows_apart(look["traced-start"], look["traced-back"]) == 0, f"{rows_apart(look['traced-start'], look['traced-back']):.0%} of the rows differ")
    for name in presets:
        traced = look["traced-start" if name == presets[0] else f"traced-{name}"]
        far = {other: differ(traced, look[f"studio-{other}"]) for other in presets}
        check(f"{name}: of Studio's pictures the one in the same light is the nearest", min(far, key=far.get) == name, {other: f"{levels:.1f} levels" for other, levels in far.items()})


def pictures_and_films(check, root, port):
    """Pictures and a film saved while it traces, and --screenshot, which waits for the finished picture."""
    folder = make_folder(root, "at_once", {})
    size = ["--size", 640, 400, "--hide-menu"]
    run = simulate(folder, port, ["key 2", "key v", "wait 0.5", "key P", "wait 1", "key v", "wait 0.6", "state filmed", DONE, "state done", "shot whole", "key p", "wait 0.4", "quit"], size)
    check.ran_clean(run)
    finished(check, run["done"], "after a film")
    films = list((folder / "videos").glob("*.mp4"))
    check("the pictures and the film are there", len(saved(folder)) == 2 and len(films) == 1 and films[0].stat().st_size > 20000, (len(saved(folder)), [f.stat().st_size for f in films]))
    whole = Look(folder / "whole.png", run["done"])
    check("P saves the traced picture that the view shows", rows_apart(Look(saved(folder)[-1]), whole) == 0, "")
    again = simulate(folder, port, [], [*size, "--view", *VIEWS["front"][:2], "--screenshot", folder / "waited.png"])
    check("--screenshot is that same finished picture, to the eye", again.code == 0 and differ(Look(folder / "waited.png", run["done"]), whole) < 0.05,
      f"exit {again.code}, {differ(Look(folder / 'waited.png', run['done']), whole):.2f} levels apart on average")


def work_the_chip_loses(check, root, port):
    """The graphics chip can give up on a piece of work, when another program hangs it. Light it never found must not be missing from the picture."""
    folder = make_folder(root, "lost", {})

    def trace(name, fails):
        picture = folder / f"{name}.png"
        env = {k: v for k, v in os.environ.items() if k != "SO101_FAIL_METAL"} | ({"SO101_FAIL_METAL": fails} if fails else {})
        done = subprocess.run([str(SIMULATOR), "--size", "160", "100", "--traced", str(picture), "--trace-samples", "32", "--trace-raw", "--trace-threads", "6"],
                              capture_output=True, text=True, env=env, timeout=120)
        check(f"{name}: there is a picture", done.returncode == 0 and picture.exists(), done.stderr[-200:])
        wide, high, rows = png_pixels(picture)
        return done.stdout + done.stderr, (wide, high), rows

    # A screen that is plugged in or out between two pictures can change how many pixels a point has. Then they are taken again.
    for attempt in range(3):
        plain, size, right = trace("nothing_lost", "")
        if "metal:" not in plain: return  # no such chip here: the processor does it all
        # The first piece is to take in the shapes. The third is one of the samples, after others that are kept.
        said, one_size, again = trace("one_piece_lost", "3")
        last, all_size, other = trace("all_lost", "3+")
        if size == one_size == all_size: break
    same = size == one_size == all_size
    check("all three pictures have the same size", same, f"{size}, {one_size} and {all_size} pixels: did a screen come or go? Their values are NOT compared")
    check("one lost piece: the chip does it again", "metal:" in said, said[-200:])
    # The work is cut up by the clock, so sums may be rounded in another order. Light that is missing would show in thousands of pixels.
    far = [abs(a - b) for one, two in zip(right, again) for a, b in zip(one, two) if a != b]
    if same: check("... and the picture is the same", len(far) < 200 and max(far, default=0) <= 3, f"{len(far)} values differ, by up to {max(far, default=0)}")
    check("a chip that keeps giving up: the processor takes over, and it says so", "cpu:" in last and "processor instead" in last, last[-200:])
    far = [abs(a - b) for one, two in zip(right, other) for a, b in zip(one, two)]
    if same: check("... and the picture is as good", sum(far) / len(far) < 0.5, f"{sum(far) / len(far):.2f} levels off on average")


def without_the_chip(check, root, port):
    """A Mac that cannot trace, a chip that gives up for good, and one that comes round: live Studio with a note why, for as long as it has to be."""
    folder = make_folder(root, "without", {})
    size = ["--size", 800, 500]
    steps = ["pose 0 0 0 0 0 0", "click-on View", "wait 1", "state failed", "shot failed", "pose 60 -20 30 40 0 0.5", "wait 0.3", "state moved", "shot moved", "pose 0 0 0 0 0 0", "click-on Studio", "wait 0.4",
             "state studio", "shot studio", "click-on Traced", "wait 0.4", "state again", "quit"]
    with environment(SO101_NO_METAL="1"):
        run = simulate(folder, port, steps, size)
        still = simulate(folder, port, [], [*size, "--screenshot", folder / "still.png"])
    check.ran_clean(run)
    failed = run["failed"]
    check("no chip: the state says that it cannot be traced, and why", of(failed, "traced") == "failed" and "SO101_NO_METAL" in of(failed, "traced_trouble"), (failed["traced"], failed["traced_trouble"]))
    for name in ("failed", "moved", "again"): honest(check, run[name], name)
    check("... in Traced alone", of(run["studio"], "traced") == "off" and not run["studio"]["traced_trouble"] and run["again"]["traced"] == "failed", (run["studio"]["traced"], run["again"]["traced"]))
    look, studio = Look(folder / "failed.png", failed), Look(folder / "studio.png", run["studio"])
    wide = float(failed["view_width"])
    spots = [(x / look.scale, y / look.scale) for y in range(0, look.height, 2) for x in range(0, look.width, 2) if look.rows[y][3 * x:3 * x + 3] != studio.rows[y][3 * x:3 * x + 3]]
    note = [(x, y) for x, y in spots if wide - 281 < x < wide - 9 and 69 < y < 160]
    others = [(x, y) for x, y in spots if (x, y) not in set(note) and y > 40]  # above that is the frame rate
    check("... what is on screen is Studio's own picture, pixel by pixel", len(others) == 0, f"{len(others)} spots differ outside the note, the first at {others[:1]}")
    check("... with a note over it", len(note) > 1000, f"{len(note)} spots of the note")
    check("... and it is live", differ(Look(folder / "moved.png", run["moved"]), look) > 1, f"{differ(Look(folder / 'moved.png', run['moved']), look):.1f} levels after the arm has moved")
    check("--screenshot saves Studio's picture then, and says so", still.code == 0 and (folder / "still.png").exists() and "What was drawn is the Studio style. It could not be traced" in still.out, still.out[-200:])

    folder = make_folder(root, "gives_up", {})
    with environment(SO101_FAIL_METAL="60+"):
        # It is found out with the next change of the view: a picture that there is already stays there.
        run = simulate(folder, port, ["wait-for traced refining 20", "key 2", "wait-for traced failed 20", "state failed", "wait 2.2", "key 3", THERE, "wait 0.3", "state later", "quit"],
                         [*size, "--frame-log", folder / "frames.csv"])
    check.ran_clean(run)
    for name in ("failed", "later"):
        check(f"a chip that gives up for good, {name}: the state says so", of(run[name], "traced") == "failed" and "gave up" in of(run[name], "traced_trouble"), (run[name]["traced"], run[name]["traced_trouble"]))
        honest(check, run[name], name)
    check("... it had worked before", any(row[2] for row in Frames(folder / "frames.csv").rows), "")
    longest = Frames(folder / "frames.csv").longest(0.4)
    check("... and trying again does not hold the window up", longest < 500, f"{longest:.0f} ms")

    # The first picture and the first try to take it again are lost, and the next try, two seconds later, is not. Nothing in the view changes meanwhile.
    folder = make_folder(root, "comes_round", {})
    with environment(SO101_FAIL_METAL="2-16"):
        run = simulate(folder, port, ["wait-for traced failed 20", "state failed", "wait-for traced done 30", "state done", "quit"], [*size, *QUICK])
    check("a chip that comes round, with nobody touching anything: the traced picture comes back by itself", run.code == 0 and "done" in run.states and run["done"]["traced"] == "done", f"exit {run.code}: {run.err.strip()[-200:]}")
    if "done" in run.states: honest(check, run["done"], "a chip that comes round"), check("... without the note", not run["done"]["traced_trouble"], run["done"]["traced_trouble"])

    folder = make_folder(root, "never_refined", {})
    with environment(SO101_FAIL_METAL="r1+"):
        run = simulate(folder, port, ["wait-for traced refining 20", "state early", "wait 2.6", "state tried_again", "key 2", "state on_the_way", THERE, "wait 0.5", "state elsewhere", "wait 2.6", "state elsewhere_later", "quit"],
                         [*size, "--frame-log", folder / "frames.csv"])
    check.ran_clean(run)
    for name, state in run.states.items(): honest(check, state, f"a chip that cannot refine, {name}", moving=name == "on_the_way")
    check("a chip that cannot refine: that is no trouble", all(of(s, "traced") in ("moving", "refining") and not s["traced_trouble"] for s in run.states.values()), [(name, s["traced"], s["traced_trouble"]) for name, s in run.states.items()])
    frames = [row[2] for row in Frames(folder / "frames.csv").rows]
    first = next((n for n, picture in enumerate(frames) if picture), len(frames))
    check("... the traced preview stays on screen, and Studio is never seen again", len(frames) - first > 100 and all(frames[first:]), f"{frames[first:].count(0)} of {len(frames) - first} frames without it")
    # With --screenshot nobody is there who could see the preview and quit. After a second try the best there is has to do.
    began = time.time()
    try:
        with environment(SO101_FAIL_METAL="r1+"):
            best = simulate(folder, port, [], [*size, "--screenshot", folder / "best.png"], timeout=20)
        code, said = best.code, best.err
    except subprocess.TimeoutExpired:
        code, said = "none, it had to be stopped", ""
    took = time.time() - began
    check("... --screenshot ends all the same within a few seconds, with a picture", code == 0 and took < 10 and (folder / "best.png").exists(), f"exit {code} after {took:.1f} s")
    check("... and says that it is not the finished one", "gave up on the finished picture" in said, said[-200:])
    if (folder / "best.png").exists():
        from_studio = differ(Look(folder / "best.png", failed), Look(root / "without" / "still.png", failed))
        check("... it is a traced one, not Studio's", from_studio > 3, f"{from_studio:.1f} levels from Studio's on average")


def without_the_arm(check, root, port):
    """Once the arm is deleted nothing of it is in the picture, in either style: no shadow, no reflection, no ghost. Pixel by pixel it is the picture of the same scene opened in another run, where the arm stood in another pose before: what is left of it would be elsewhere there. An empty floor has a picture as well."""
    folder = make_folder(root, "no-arm", {})
    size, bare = ["--size", 800, 500], ["key tab", "wait 0.3"]
    both = lambda name: [DONE, f"state {name}", f"shot traced-{name}", "wait 0.2", "click-on View", "click-on Studio", "key tab", "wait 0.6", f"shot studio-{name}", "wait 0.2", "key tab", "click-on Traced", "click-on Home"]
    run = simulate(folder, port, [
        *bare, *both("arm"), *DELETE_ARM, *bare, "wait 1", "state at_once", *both("deleted"), *save_as("no arm"), "click-on table", "click-on Delete", *bare, *both("floor"), *save_as("floor"), "key cmd-z", "wait 0.1", "key cmd-z", "wait 0.2", "key esc", *bare, *both("back"), "quit"], size)
    check.ran_clean(run)
    again = simulate(folder, port, ["pose 45 -70 60 30 40 0.9", DONE, "state posed", "shot traced-posed", *(step for name, scene in (("deleted", "no arm"), ("floor", "floor")) for step in (*open_world(scene), THERE, *bare, *both(f"opened-{name}"))), "quit"], size)
    check.ran_clean(again)
    state = {**run.states, **again.states}
    for name in ("arm", "deleted", "floor", "back", "opened-deleted", "opened-floor"): finished(check, state[name], name)
    check("the arm stands elsewhere in the other run", differ(Look(folder / "traced-arm.png", state["arm"]), Look(folder / "traced-posed.png", state["posed"])) > 2, "")
    look = {f"{style}-{name}": Look(folder / f"{style}-{name}.png", state["arm"]) for style in ("traced", "studio") for name in ("arm", "deleted", "floor", "back", "opened-deleted", "opened-floor")}
    for style in ("traced", "studio"):
        apart = lambda a, b: rows_apart(look[f"{style}-{a}"], look[f"{style}-{b}"])
        check(f"{style}: the arm was in the picture, and is gone", differ(look[f"{style}-arm"], look[f"{style}-deleted"]) > 2, differ(look[f"{style}-arm"], look[f"{style}-deleted"]))
        for name in ("deleted", "floor"):
            check(f"{style}, {name}: the picture is the same as where the arm stood elsewhere before", apart(name, f"opened-{name}") == 0, f"{apart(name, f'opened-{name}'):.0%} of the rows differ")
        check(f"{style}: Undo brings back the picture with it", apart("arm", "back") == 0, f"{apart('arm', 'back'):.0%} of the rows differ")
        steps = [max(abs(a - b) for a, b in zip(row[:-3], row[3:])) for row in look[f"{style}-floor"].middle()]
        check(f"{style}: on the empty floor nothing has an edge", max(steps) < 12, f"{max(steps)} levels from one pixel to the next")


def odd_starts(check, root, port):
    """The smallest window, no menu, a fixed pose, a grid and things beside the arm from the first frame on, and the options for the finished picture."""
    folder = make_folder(root, "odd", {})
    run = simulate(folder, port, [DONE, "state small", "quit"], ["--size", 400, 300, *QUICK])
    check.ran_clean(run), finished(check, run["small"], "in the smallest window")
    run = simulate(folder, port, ["state first", DONE, "state hidden", "quit"], ["--size", 520, 320, "--hide-menu", "--grid", "--object", "ball", 0.25, 0.1, "--trace-samples", 40])
    check.ran_clean(run), honest(check, run["first"], "with the menu hidden, at first"), finished(check, run["hidden"], "with the menu hidden")
    check("--trace-samples holds for the finished picture", float(run["hidden"]["traced_samples"]) == 40, run["hidden"]["traced_samples"])
    check("--grid is in the first one", run["hidden"]["traced_grid"] == "1", run["hidden"]["traced_grid"])
    run = simulate(folder, port, [DONE, "state posed", "key 2", THERE, DONE, "state front", "key esc", "wait 0.5", "state escaped", "quit"], ["--size", 520, 320, "--pose", 10, -20, 30, 40, 50, 0.5, *QUICK])
    check("a fixed pose is traced, and Esc does not close it", run.code == 0 and "escaped" in run.states, f"exit {run.code}: {run.err[-100:]}")
    finished(check, run["posed"], "a fixed pose"), finished(check, run["front"], "a fixed pose from the front")
    looks_from(check, run["front"], "front", "its view keys work")


SCENARIOS = [start, switching, while_the_view_moves, what_is_on_screen, while_the_arm_moves, from_the_wrist, while_the_motors_are_on, target, words_over_the_picture, close_in_the_middle, sizes, grid, light,
             pictures_and_films, work_the_chip_loses, without_the_chip, without_the_arm, odd_starts]


def main() -> int:
    if not SIMULATOR.exists():
        sys.exit(f"No simulator at {SIMULATOR}. Build it first: cmake -S simulator -B simulator/build && cmake --build simulator/build")
    words = [word for word in sys.argv[1:] if not word.startswith("-")]
    wanted = [s for s in SCENARIOS if not words or any(word in s.__name__ for word in words)]
    if not wanted:
        sys.exit("No scenario of that name. They are: " + ", ".join(s.__name__ for s in SCENARIOS))
    root = pathlib.Path(tempfile.mkdtemp(prefix="so101-traced-test-"))
    started = time.perf_counter()

    failed = total = 0
    for scenario in wanted:  # one after the other: they share one graphics chip with whoever sits at the computer
        began = time.perf_counter()
        checks = Checks(scenario.__name__)
        try:
            scenario(checks, root, free_port())
        except Missing as missing:
            checks(f"`state` has the line {missing}=", False, "it is not there")
        except Exception:
            checks("the scenario ran to its end", False, " | ".join(traceback.format_exc().strip().split("\n")[-3:]))
        bad = [r for r in checks.results if not r[1]]
        total, failed = total + len(checks.results), failed + len(bad)
        print(f"\n{checks.scenario}: {len(checks.results) - len(bad)} of {len(checks.results)} checks passed" + (f", {time.perf_counter() - began:.0f} s" if "-v" in sys.argv else ""), flush=True)
        for what, ok, seen in checks.results:
            if not ok or "-v" in sys.argv: print(f"  {'ok  ' if ok else 'FAIL'}  {what}" + (f"\n        saw: {seen}" if seen and not ok else ""))
    if failed:
        print(f"\n{failed} of {total} checks FAILED in {time.perf_counter() - started:.0f} s. What was written is in {root}")
        return 1
    shutil.rmtree(root, ignore_errors=True)
    print(f"\nAll {total} checks of the traced view passed in {time.perf_counter() - started:.0f} s.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
