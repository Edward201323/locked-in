#!/usr/bin/env python3
"""Build the simulator and run every test in the project. No arm needed; takes about nine minutes.

    python tests/run_tests.py              # everything
    python tests/run_tests.py menu "traced view"    # the build and only these, by the names below
    python tests/run_tests.py --no-menu    # skip the parts that run the simulator itself (about three minutes)

Nothing here touches the real arm, the serial port or the project's own
recordings. The motors' scripts are run against simulated servos.

What runs, in order:

    build                 cmake, for the simulator and its unit tests
    unit tests            simulator/build/simulator_tests: the loaders, the mathematics, forward and inverse
                          kinematics, the arm against itself and the table, the gliding camera, the socket, the PNG
                          writer, the shapes, the child process, parts from files and saved scenes
    path tracer           simulator/build/pathtracer_tests: rays, materials, light and pictures against exact answers, on the
                          processor and on the graphics chip
    physics               simulator/build/physics_tests: falling, bouncing, sliding, rolling, stacks, rest, pushing, saved states
    forward kinematics    simulator/check_fk.py: against the same chain worked out in NumPy and SciPy
    inverse kinematics    simulator --check-ik: random targets, followed and jumped to
    stream_angles         streamer/test_stream_angles.py: the sample format, replay, listen, the recorder's file
    replay controls       streamer/test_replay_controls.py: pause, resume, speed, loop, seek
    armed recording       streamer/test_record_armed.py: nothing is saved before "go"
    slider recording      streamer/test_record_sliders.py: the pretend arm's speed limits, range and return to rest
    play on the arm       streamer/test_play_on_arm.py: twenty cases on simulated servos
    drive the arm         streamer/test_drive_arm.py: seventeen cases on simulated servos
    calibration           streamer/test_calibrate.py: a pretend hand calibrates pretend servos, stops early and mixes up the arms
    demonstration         streamer/test_demo.py: the recording that comes with the project
    menu                  simulator/test_menu.py: the menu, in the real simulator, but for what the suite alone has
    layout                simulator/test_layout.py: what was wished for the menu's layout: four pages, sliders at once, Keep, the buttons at the picked thing
    worlds                simulator/test_worlds.py: worlds saved, opened, copied, renamed and deleted in the real simulator
    default worlds        simulator/test_default_worlds.py: those that come with the program, opened, played, saved as one's own and handled by the arm
    traced view           simulator/test_traced.py: that it shows what the window should show, whatever one does while it traces
    play physics          simulator/test_play.py: physics in the real simulator, played, paused and reset, with parts of every kind, but for what the suite alone has
    arm physics           simulator/test_play_arm.py: the arm with its motors in that physics, and that the real one is sent the same with it on and off
    loose arms            simulator/test_play_loose.py: SO-101s that nobody anchored: they stand, tip over, and are shown where they lie
    things that open      simulator/test_openables.py: a box with a lid, a cabinet with a door and one with a drawer, added, changed, saved, and opened by the arm
    controls              simulator/test_controls.py: a push button, a switch and a knob, added, changed, saved, used by the arm, recorded and shown again
    real grip             simulator/test_real_grip.py: the gripper on screen holds things while it follows the real arm, here a pretend one, which closes on air
    touches               simulator/test_touches.py: where things touch and how hard they press, drawn over the picture and said in the menu
    color and mass        simulator/test_color_and_mass.py: the color of each SO-101 and the mass of each thing, set in Properties, saved, and seen or felt
    placing               simulator/test_placing.py: a new thing shows where it would stand, a dragged one climbs onto low things, and arrows slide it along one line
    desk lamp             simulator/test_lamp.py: moving the desk lamp, and the shadows and highlights that follow it in both looks
    grid                  simulator/test_grid.py: the 10 cm grid that each thing can have, in both looks, from the wrist and in old worlds
    several arms          simulator/test_arms.py: SO-101s that each play a recording or go by the sliders, one after the other seen from its wrist, and that only one reaches the real arm
    turns                 tests/test_turn.py: that two jobs run at once, and a measurement alone
    alone                 simulator/test_menu.py --alone and simulator/test_play.py --alone: the scenarios that fail now and then when another program draws or is busy.
                          Started in a shared place of tests/turn.sh, this script keeps it and the path tracer for the end, and waits for both places
"""

import os
import pathlib
import subprocess
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parent.parent
SIM = ROOT / "simulator"
BUILD = SIM / "build"
PYTHON = sys.executable


def main() -> int:
    suites = [
        ("build", [["cmake", "-S", str(SIM), "-B", str(BUILD)], ["cmake", "--build", str(BUILD)]]),
        ("unit tests", [[str(BUILD / "simulator_tests")]]),
        ("path tracer", [[str(BUILD / "pathtracer_tests")]]),
        ("physics", [[str(BUILD / "physics_tests")]]),
        ("forward kinematics", [[PYTHON, str(SIM / "check_fk.py")]]),
        ("inverse kinematics", [[str(BUILD / "simulator"), "--check-ik", "1000"]]),
        ("stream_angles", [[PYTHON, str(ROOT / "streamer" / "test_stream_angles.py")]]),
        ("replay controls", [[PYTHON, str(ROOT / "streamer" / "test_replay_controls.py")]]),
        ("armed recording", [[PYTHON, str(ROOT / "streamer" / "test_record_armed.py")]]),
        ("slider recording", [[PYTHON, str(ROOT / "streamer" / "test_record_sliders.py")]]),
        ("play on the arm", [[PYTHON, str(ROOT / "streamer" / "test_play_on_arm.py")]]),
        ("drive the arm", [[PYTHON, str(ROOT / "streamer" / "test_drive_arm.py")]]),
        ("calibration", [[PYTHON, str(ROOT / "streamer" / "test_calibrate.py")]]),
        ("demonstration", [[PYTHON, str(ROOT / "streamer" / "test_demo.py")]]),
        ("menu", [[PYTHON, str(SIM / "test_menu.py"), "--shared"]]),
        ("layout", [[PYTHON, str(SIM / "test_layout.py")]]),
        ("worlds", [[PYTHON, str(SIM / "test_worlds.py")]]),
        ("default worlds", [[PYTHON, str(SIM / "test_default_worlds.py")]]),
        ("traced view", [[PYTHON, str(SIM / "test_traced.py")]]),
        ("play physics", [[PYTHON, str(SIM / "test_play.py"), "--shared"]]),
        ("arm physics", [[PYTHON, str(SIM / "test_play_arm.py")]]),
        ("loose arms", [[PYTHON, str(SIM / "test_play_loose.py")]]),
        ("things that open", [[PYTHON, str(SIM / "test_openables.py")]]),
        ("controls", [[PYTHON, str(SIM / "test_controls.py")]]),
        ("real grip", [[PYTHON, str(SIM / "test_real_grip.py")]]),
        ("touches", [[PYTHON, str(SIM / "test_touches.py")]]),
        ("color and mass", [[PYTHON, str(SIM / "test_color_and_mass.py")]]),
        ("placing", [[PYTHON, str(SIM / "test_placing.py")]]),
        ("desk lamp", [[PYTHON, str(SIM / "test_lamp.py")]]),
        ("grid", [[PYTHON, str(SIM / "test_grid.py")]]),
        ("several arms", [[PYTHON, str(SIM / "test_arms.py")]]),
        ("grab", [[PYTHON, str(SIM / "test_grab.py")]]),
        ("recordings", [[PYTHON, str(SIM / "test_recordings.py")]]),
        ("turns", [[PYTHON, str(ROOT / "tests" / "test_turn.py")]]),
        ("alone", [[PYTHON, str(SIM / "test_menu.py"), "--alone"], [PYTHON, str(SIM / "test_play.py"), "--alone"]]),
    ]
    names = [word for word in sys.argv[1:] if word != "--no-menu"]
    unknown = [name for name in names if name not in dict(suites)]
    if unknown:
        sys.exit(f"No suite is called {', '.join(unknown)}. They are: " + ", ".join(name for name, _ in suites))
    if names:
        suites = [suite for suite in suites if suite[0] in ("build", *names)]
    if "--no-menu" in sys.argv:
        suites = [suite for suite in suites if suite[0] not in ("menu", "layout", "worlds", "default worlds", "traced view", "play physics", "arm physics", "loose arms", "things that open", "controls", "touches", "color and mass", "several arms", "grab", "recordings", "alone")]
    # The path tracer's tests keep the chip so busy that the arm in the menu's tests comes late, and the moving picture, which they test, is coarser beside others.
    for_later = [name for name, _ in suites if name in ("path tracer", "alone")] if os.environ.get("SO101_HAS_TURN") == "shared" else []
    suites = [suite for suite in suites if suite[0] not in for_later]

    failed = []
    began = time.perf_counter()
    for name, commands in suites:
        started = time.perf_counter()
        print(f"{name:20s} ", end="", flush=True)
        said, code, printed = "", 0, ""
        for command in commands:
            done = subprocess.run(command, capture_output=True, text=True, cwd=ROOT)
            said, code, printed = done.stdout + done.stderr, done.returncode, done.stdout
            if code:
                break
        lines = [line for line in said.strip().split("\n") if line.strip()]
        summary = [line for line in printed.strip().split("\n") if line.strip()]
        last = summary[-1].strip() if summary else ""
        print(f"{'ok  ' if code == 0 else 'FAIL'} {time.perf_counter() - started:5.1f} s  {last[:110]}")
        if code:
            failed.append(name)
            told = [line for n, line in enumerate(lines) if n >= len(lines) - 25 or "FAIL" in line or "FAIL" in lines[max(n - 1, 0)]]
            print("    " + "\n    ".join(told))
            if name == "build":
                break

    took = time.perf_counter() - began
    if failed:
        print(f"\nFAILED: {', '.join(failed)}. {took:.0f} s." + (f" Not run: {', '.join(for_later)}." if for_later else ""))
        return 1
    print(f"\nEverything passed: {len(suites)} suites in {took:.0f} s.")
    if for_later:
        print(f"Now what needs the Mac to itself: {', '.join(for_later)}. It waits until nothing else runs.", flush=True)
        os.closerange(7, 9)  # gives back the place that turn.sh took, so as not to wait for itself
        del os.environ["SO101_HAS_TURN"]
        turn = str(ROOT / "tests" / "turn.sh")
        os.execv(turn, [turn, "--alone", PYTHON, str(pathlib.Path(__file__).resolve()), *for_later])
    return 0


if __name__ == "__main__":
    sys.exit(main())
