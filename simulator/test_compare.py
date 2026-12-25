#!/usr/bin/env python3
"""Try to break the Compare button. Needs no arm; about a minute and a half.

    python simulator/test_compare.py            # everything
    python simulator/test_compare.py close      # only the scenarios whose name contains "close"
    python simulator/test_compare.py -v         # list every check

Works like test_menu.py, and borrows its folders, stand-in scripts and --do runner. The rule behind most checks: a
traced picture on screen belongs to exactly the pose, camera, size and grid that the window shows now, or it says that
it does not. `state` tells what the picture was traced for (the traced_ lines) next to how things are now.
"""
import os
import pathlib
import signal
import subprocess
import sys
import tempfile
import time
import traceback

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_menu as M  # noqa: E402

os.environ["SO101_HIDDEN"] = "1"
LABEL = "Compare"
FIRST_PORT = 18470
OPEN = [f"click-on {LABEL}"]
STUDIO = ["--style", "studio"]
SMALL = ["--size", 520, 320]  # where the size does not matter, and for the few that wait until the picture is clean
READY = "wait-for compare done 90"
SWEPT = "wait 1.6"  # until the line has gone across the arm and come to rest


class Missing(Exception):
    """`state` does not say it yet."""


def of(state: dict, key: str) -> str:
    if key not in state: raise Missing(key)
    return state[key]


def honest(c, state: dict, when: str, moving=False) -> None:
    """No picture of another pose, camera or size is shown as if it were this one."""
    phase = of(state, "compare")
    if phase == "off": return
    far = lambda a, b: max(abs(x - y) for x, y in zip(M.numbers(state, a), M.numbers(state, b)))
    # The arm may have moved on by a frame or two, and a real one trembles.
    fits = far("traced_eye", "eye") < 1e-6 and far("traced_heading_deg", "heading_deg") < 1e-6 and far("traced_pitch_deg", "pitch_deg") < 1e-6 \
        and far("traced_joints", "last_sample") < (0.25 if moving else 0.004)
    c(f"{when}: both sides are of what the window shows", fits, {k: state[k] for k in ("traced_eye", "eye", "traced_joints", "last_sample")})
    # A real picture is begun a tenth of a second after things keep still. One that is there earlier was begun before, for another view.
    ms = float(state["compare_ms"])
    c(f"{when}: the render time makes sense", ms >= 0, f"{ms} ms")


def at_rest(c, state: dict, when: str) -> None:
    c(f"{when}: every trace that was started has finished or was cancelled",
      int(of(state, "traces_started")) == int(state["traces_finished"]) + int(state["traces_cancelled"]),
      (state["traces_started"], state["traces_finished"], state["traces_cancelled"]))


def press(c, root, port):
    """One press: something at once, a clean picture later, both sides there; Esc goes back without quitting."""
    folder = M.make_folder(root, "press", {})
    run = M.simulate(folder, port, [*OPEN, "state at_once", READY, SWEPT, "state done", "shot both", "key esc", "state left", "wait 0.3", "shot studio",
                                    f"click-on {LABEL}", READY, "state again", "key esc", "quit"], STUDIO + SMALL + ["--frame-log", folder / "frames.csv"], timeout=400)
    c.ran_clean(run)
    c("a quarter of a second after the press it is at work", of(run["at_once"], "compare") in ("tracing", "refining", "done"), run["at_once"].get("compare"))
    for name in ("at_once", "done", "again"): honest(c, run[name], name)
    c("the render time on screen is about what it took", 0 < float(of(run["done"], "compare_ms")) < 90000, run["done"].get("compare_ms"))
    c("Esc goes back to the live picture and does not quit", of(run["left"], "compare") == "off", run["left"].get("compare"))
    at_rest(c, run["left"], "after Esc")
    # Left of the divider is Studio itself, pixel by pixel; right of it is not.
    width, height, both = M.png_pixels(folder / "both.png")
    _, _, studio = M.png_pixels(folder / "studio.png")
    middle = int(float(of(run["done"], "compare_divider")) * float(run["done"]["view_width"]) * width / float(run["done"]["window"].split()[0]))
    rows = range(height // 5, height * 6 // 10, 5)  # above the axes and the bar with Close, which are drawn over the picture
    left = sum(both[y][30 * 3:(middle - 40) * 3] != studio[y][30 * 3:(middle - 40) * 3] for y in rows)
    c("left of the divider is Studio's own picture", left <= len(rows) * 0.02, f"{left} of {len(rows)} rows differ")
    right = sum(both[y][(middle + 40) * 3:(middle + 200) * 3] != studio[y][(middle + 40) * 3:(middle + 200) * 3] for y in rows)
    c("right of it is another", right > len(rows) * 0.9, f"{right} of {len(rows)} rows differ")
    frames = [[float(v or 0) for v in line.split(",")] for line in (folder / "frames.csv").read_text().splitlines()[1:]]
    first = max(f[1] for f in frames if 0.4 < f[0] < float(run["at_once"]["time"]))
    later = max(f[1] for f in frames if f[0] > float(run["at_once"]["time"]) + 0.1)
    # Far more than it takes, so that a busy computer does not matter: a window that waits for the whole picture is what this is for.
    c("the first press does not hold the window up for a second", first < 1000, f"{first:.0f} ms")
    c("while it traces the window does not stand still", later < 500, f"{later:.0f} ms")


def press_twice(c, root, port):
    """Twice at once, ten times in a row, and with the other buttons in between."""
    folder = M.make_folder(root, "twice", {})
    run = M.simulate(folder, port, [*OPEN, f"click-on {LABEL}", "state twice", "wait 1", "state after_twice", *[f"click-on {LABEL}"] * 9, "wait 1", "state after_many",
                                    "click-on View", "click-on Front (1)", "click-on Top (3)", "wait 1", "state top",
                                    "key esc", "wait 0.3", "state end", "quit"], STUDIO + SMALL)
    c.ran_clean(run)
    for name in ("twice", "after_twice", "after_many", "top"): honest(c, run[name], name)
    for name in ("after_twice", "after_many"):
        c(f"{name}: at most one trace is at work", int(of(run[name], "traces_started")) - int(run[name]["traces_finished"]) - int(run[name]["traces_cancelled"]) <= 1, "")


def while_the_arm_moves(c, root, port):
    """Pressed while a recording plays, paused, sought, and after it ended."""
    folder = M.make_folder(root, "moves", {"wave": M.wave(12)})
    looks = [step for n in range(8) for step in (f"state moving{n}",)]
    run = M.simulate(folder, port, ["click-on Recordings", "click-on wave", "click-on Move the real arm", "key space", "wait 1.5", *OPEN, *looks, "key space", "wait 0.5",
                                    READY, "state paused", "key space", "wait 1", "state resumed", "key esc", "wait 0.5", "state live", "quit"], STUDIO + SMALL, timeout=150)
    c.ran_clean(run)
    for n in range(8): honest(c, run[f"moving{n}"], f"moving, look {n}", True)
    honest(c, run["paused"], "paused"), honest(c, run["resumed"], "moving again", True)
    c("the samples kept coming", int(run["live"]["samples_received"]) > 200 and run["live"]["samples_lost"] == "0", (run["live"]["samples_received"], run["live"]["samples_lost"]))


def while_the_motors_are_on(c, root, port):
    """With the (pretend) motors on, a freeze would leave the arm without its driver. The goals and the picture must keep their pace."""
    folder = M.make_folder(root, "motors", {})
    run = M.simulate(folder, port, ["click-on Edit servos / move gripper", "click-on Switch the motors on", "wait 2.5", "state driving", *OPEN, "state pressed", "wait 2", "state on",
                                    "close", "wait 20"], STUDIO + ["--frame-log", folder / "frames.csv"])
    frames = [[float(v or 0) for v in line.split(",")] for line in (folder / "frames.csv").read_text().splitlines()[1:]]
    late = [f for f in frames if f[0] > float(run["driving"]["time"])]
    c("no frame takes longer than a second with the motors on", max(f[1] for f in late) < 1000, f"{max(f[1] for f in late):.0f} ms")
    c("the motors were on, and stay on", (run["driving"]["motors_on"], run["on"]["motors_on"]) == ("1", "1"), (run["driving"]["motors_on"], run["on"]["motors_on"]))
    c("closing the window still folds the arm home first", run.code == 0 and run.seconds > 6, f"exit {run.code} after {run.seconds:.1f} s")
    honest(c, run["on"], "with the motors on")


def close_in_the_middle(c, root, port):
    """The window's red button, `quit`, Esc and a signal while it traces: gone soon, without a crash."""
    for n, (how, wait) in enumerate((("close", 0.05), ("close", 0.6), ("quit", 0.05), ("quit", 0.6))):
        folder = M.make_folder(root, f"{how}{n}", {})
        run = M.simulate(folder, port, [*OPEN, f"wait {wait}", "state last", how, "wait 20"], STUDIO)
        took = time.time() - (folder / "states" / "last.txt").stat().st_mtime
        c(f"{how} {wait} s after the press: a clean exit", run.code == 0 and "error" not in run.err.lower(), f"exit {run.code}: {run.err[-200:]}")
        c(f"{how} {wait} s after the press: gone within three seconds", took < 3, f"{took:.2f} s")
    folder = M.make_folder(root, "signal", {})
    began = subprocess.Popen([str(M.SIMULATOR), "--port", str(port), "--streamer", str(folder / "streamer"), *STUDIO, "--do", "; ".join([*OPEN, "wait 20"])],
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    time.sleep(2.5)
    began.send_signal(signal.SIGTERM)
    sent = time.time()
    began.communicate(timeout=10)
    c("ended by a signal: gone within three seconds", time.time() - sent < 3, f"{time.time() - sent:.2f} s")


def sizes(c, root, port):
    """Resized while it traces and after; the menu hidden; tiny and huge; minimised."""
    folder = M.make_folder(root, "sizes", {})
    run = M.simulate(folder, port, [*OPEN, "resize 900 600", "wait 0.3", "state smaller", READY, "state smaller_done", "resize 1500 900", "state bigger",
                                    READY, "state bigger_done", "shot bigger", "key tab", "wait 0.3", "state no_menu", READY, "state no_menu_done",
                                    "resize 400 300", READY, "state tiny", "minimize", "wait 0.6", "restore", "wait 0.6", "state restored", "key esc", "quit"], STUDIO)
    c.ran_clean(run)
    for name, state in run.states.items():
        honest(c, state, name)
        if of(state, "compare") != "off":
            window, view = [float(v) for v in state["window"].split()], float(state["view_width"])
            across, down = M.numbers(state, "traced_size")
            c(f"{name}: traced at the view's own size", abs(across / down - view / window[1]) < 0.01, f"{across} x {down} for a view of {view} x {window[1]}")


def camera_and_grid(c, root, port):
    """The camera and the table's grid changed under a finished picture, with keys, by walking and by turning."""
    folder = M.make_folder(root, "camera", {})
    run = M.simulate(folder, port, [*OPEN, READY, "state first", "key 1", "state front", "key g", "state grid", READY, "state grid_done",
                                    "key 3", "key r", "key 2", READY, "state side", "key esc", "quit"], STUDIO)
    c.ran_clean(run)
    for name, state in run.states.items(): honest(c, state, name)


def divider(c, root, port):
    """Dragged across and out of the window. It must not turn the camera, and stay reachable."""
    folder = M.make_folder(root, "divider", {})
    first = M.simulate(folder, port, [*OPEN, READY, SWEPT, "state first", "quit"], STUDIO)
    x, wide = float(of(first["first"], "compare_divider")) * float(first["first"]["view_width"]), float(first["first"]["view_width"])
    run = M.simulate(folder, port, [*OPEN, READY, SWEPT, "state before", f"drag {x} 400 200 400", "wait 1.5", "state left", f"drag 200 300 -50 300", "wait 1.5", "state out_left",
                                    "drag 1 300 5000 300", "wait 1.5", "state out_right", f"drag {wide - 1} 300 {wide / 2} 300", "wait 1.5", "state back", "wheel 300 300 8", "wait 0.3", "state zoomed", "key esc", "state off",
                                    *OPEN, READY, SWEPT, f"drag {wide * 0.8} 500 {wide * 0.8 + 60} 500", "wait 0.5", "state turned", "quit"], STUDIO)
    c.ran_clean(run)
    for name, place in (("left", 200 / wide), ("out_left", 0), ("out_right", 1), ("back", 0.5)):
        c.near(f"{name}: the divider is where it was dragged", float(of(run[name], "compare_divider")), place, 0.02)
        c(f"{name}: the camera has not moved", (run[name]["eye"], run[name]["heading_deg"]) == (run["before"]["eye"], run["before"]["heading_deg"]), run[name]["heading_deg"])
    honest(c, run["zoomed"], "zoomed")
    c("leaving puts the camera back where it was", run["off"]["eye"] == run["before"]["eye"], run["off"]["eye"])
    c("dragging beside the line turns the camera", run["turned"]["heading_deg"] != run["off"]["heading_deg"], run["turned"]["heading_deg"])
    honest(c, run["turned"], "turned")


def pictures_and_films(c, root, port):
    """A picture and a film saved while it traces."""
    folder = M.make_folder(root, "at_once", {})
    run = M.simulate(folder, port, [*OPEN, "key v", "wait 0.5", "key P", "wait 1", "key v", "wait 0.6", READY, "state done", "key p", "wait 0.4", "key esc", "quit"], STUDIO)
    c.ran_clean(run)
    honest(c, run["done"], "with a film running")
    c("the pictures and the film are there", len(list((folder / "shots").glob("*"))) >= 2 and len(list((folder / "videos").glob("*.mp4"))) == 1, "")


def work_the_chip_loses(c, root, port):
    """The graphics chip can give up on a piece of work, when another program hangs it. Light it never found must not be missing from the picture."""
    folder = M.make_folder(root, "lost", {})

    def trace(name, fails):
        picture = folder / f"{name}.png"
        env = {k: v for k, v in os.environ.items() if k != "SO101_FAIL_METAL"} | ({"SO101_FAIL_METAL": fails} if fails else {})
        done = subprocess.run([str(M.SIMULATOR), *STUDIO, "--size", "160", "100", "--traced", str(picture), "--trace-samples", "32", "--trace-raw", "--trace-threads", "6"],
                              capture_output=True, text=True, env=env, timeout=120)
        c(f"{name}: there is a picture", done.returncode == 0 and picture.exists(), done.stderr[-200:])
        wide, high, rows = M.png_pixels(picture)
        return done.stdout + done.stderr, (wide, high), rows

    # A screen that is plugged in or out between two pictures can change how many pixels a point has. Then they are taken again.
    for attempt in range(3):
        plain, size, right = trace("nothing_lost", "")
        if "metal:" not in plain: return  # no such chip here: the processor does it all
        said, one_size, again = trace("one_piece_lost", "2")
        last, all_size, other = trace("all_lost", "2+")
        if size == one_size == all_size: break
    same = size == one_size == all_size
    c("all three pictures have the same size", same, f"{size}, {one_size} and {all_size} pixels: did a screen come or go? Their values are NOT compared")
    c("one lost piece: the chip does it again", "metal:" in said, said[-200:])
    # The work is cut up by the clock, so sums may be rounded in another order. Light that is missing would show in thousands of pixels.
    far = [abs(a - b) for one, two in zip(right, again) for a, b in zip(one, two) if a != b]
    if same: c("... and the picture is the same", len(far) < 200 and max(far, default=0) <= 3, f"{len(far)} values differ, by up to {max(far, default=0)}")
    c("a chip that keeps giving up: the processor takes over, and it says so", "cpu:" in last and "processor instead" in last, last[-200:])
    far = [abs(a - b) for one, two in zip(right, other) for a, b in zip(one, two)]
    if same: c("... and the picture is as good", sum(far) / len(far) < 0.5, f"{sum(far) / len(far):.2f} levels off on average")


def odd_starts(c, root, port):
    """Pressed on the very first frame, in the smallest window, without a menu, and for a fixed pose."""
    folder = M.make_folder(root, "odd", {})
    run = M.simulate(folder, port, [*OPEN, READY, "state small", "quit"], STUDIO + ["--size", 400, 300])
    c.ran_clean(run), honest(c, run["small"], "in the smallest window")
    run = M.simulate(folder, port, [*OPEN, READY, "state hidden", "quit"], STUDIO + SMALL + ["--hide-menu"])
    c.ran_clean(run), honest(c, run["hidden"], "with the menu hidden")
    done = M.simulate(folder, port, [f"click-on {LABEL}", "wait 0.5", "quit"], STUDIO + ["--pose", 0, 0, 0, 0, 0, 0])
    c("a fixed pose has no menu, and nothing breaks", done.code in (0, 3), f"exit {done.code}: {done.err[-100:]}")


SCENARIOS = [press, press_twice, while_the_arm_moves, while_the_motors_are_on, close_in_the_middle, sizes, camera_and_grid, divider, pictures_and_films, work_the_chip_loses, odd_starts]


def main() -> int:
    words = [word for word in sys.argv[1:] if not word.startswith("-")]
    wanted = [s for s in SCENARIOS if not words or any(word in s.__name__ for word in words)]
    root = pathlib.Path(tempfile.mkdtemp(prefix="so101-compare-test-"))
    started = time.perf_counter()

    def run(job):
        index, scenario = job
        checks = M.Checks(scenario.__name__)
        try:
            scenario(checks, root, FIRST_PORT + index)
        except Missing as missing:
            checks(f"`state` has the line {missing}=", False, "not there yet")
        except Exception:
            checks("the scenario ran to its end", False, traceback.format_exc().strip().split("\n")[-1])
        return checks

    finished = []
    for job in enumerate(wanted):  # one after the other: they share one graphics chip with whoever sits at the computer
        began = time.perf_counter()
        finished.append(run(job))
        if "-v" in sys.argv: print(f"{job[1].__name__}: {time.perf_counter() - began:.0f} s", flush=True)
    failed = total = 0
    for checks in finished:
        bad = [r for r in checks.results if not r[1]]
        total, failed = total + len(checks.results), failed + len(bad)
        print(f"\n{checks.scenario}: {len(checks.results) - len(bad)} of {len(checks.results)} checks passed")
        for what, ok, seen in checks.results:
            if not ok or "-v" in sys.argv: print(f"  {'ok  ' if ok else 'FAIL'}  {what}" + (f"\n        saw: {seen}" if seen and not ok else ""))
    print(f"\n{failed} of {total} checks FAILED. What was written is in {root}" if failed else f"\nAll {total} checks of the Compare button passed in {time.perf_counter() - started:.0f} s.")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
