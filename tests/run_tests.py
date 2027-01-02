#!/usr/bin/env python3

import os
import pathlib
import subprocess
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parent.parent
SIM = ROOT / "simulator"
BUILD = SIM / "build"
PYTHON = sys.executable
SUITES = [
    ("build", [
        ["cmake", "-S", str(SIM), "-B", str(BUILD)], ["cmake", "--build", str(BUILD)],
        [str(BUILD / "pathtracer_tests"), "shaders compile"],
    ]),
    ("unit tests", [[str(BUILD / "simulator_tests")]]),
    ("path tracer", [[str(BUILD / "pathtracer_tests")]]),
    ("physics", [[str(BUILD / "physics_tests")]]),
    ("forward kinematics", [[PYTHON, str(SIM / "check_fk.py")]]),
    ("inverse kinematics", [[str(BUILD / "simulator"), "--check-ik", "1000"]]),
    ("stream_angles", [[PYTHON, str(ROOT / "streamer" / "test_stream_angles.py")]]),
    ("joint zeros", [[PYTHON, str(ROOT / "streamer" / "test_joint_zeros.py")]]),
    ("finding the zeros", [[PYTHON, str(SIM / "test_find_zeros.py")]]),
    ("replay controls", [[PYTHON, str(ROOT / "streamer" / "test_replay_controls.py")]]),
    ("armed recording", [[PYTHON, str(ROOT / "streamer" / "test_record_armed.py")]]),
    ("slider recording", [[PYTHON, str(ROOT / "streamer" / "test_record_sliders.py")]]),
    ("play on the arm", [[PYTHON, str(ROOT / "streamer" / "test_play_on_arm.py")]]),
    ("rehearse for the arm", [[PYTHON, str(ROOT / "streamer" / "test_rehearse.py")]]),
    ("would the arm stop", [[PYTHON, str(ROOT / "streamer" / "test_would_stop.py")]]),
    ("tap the table", [[PYTHON, str(ROOT / "streamer" / "test_tap_table.py")]]),
    ("drive the arm", [[PYTHON, str(ROOT / "streamer" / "test_drive_arm.py")]]),
    ("a motor lets go", [[PYTHON, str(ROOT / "streamer" / "test_motors_let_go.py")]]),
    ("way home", [[PYTHON, str(ROOT / "streamer" / "test_way_home.py")]]),
    ("jaw holds", [[PYTHON, str(ROOT / "streamer" / "test_jaw_holds.py")]]),
    ("calibration", [[PYTHON, str(ROOT / "streamer" / "test_calibrate.py")]]),
    ("demonstration", [[PYTHON, str(ROOT / "streamer" / "test_demo.py")]]),
    ("menu", [[PYTHON, str(SIM / "test_menu.py"), "--shared"]]),
    ("layout", [[PYTHON, str(SIM / "test_layout.py")]]),
    ("settings", [[PYTHON, str(SIM / "test_settings.py")]]),
    ("worlds", [[PYTHON, str(SIM / "test_worlds.py")]]),
    ("default worlds", [[PYTHON, str(SIM / "test_default_worlds.py")]]),
    ("traced view", [[PYTHON, str(SIM / "test_traced.py")]]),
    ("lens blur", [[PYTHON, str(SIM / "test_lens.py")]]),
    ("wrist camera", [[PYTHON, str(SIM / "test_wrist_camera.py")]]),
    ("play physics", [[PYTHON, str(SIM / "test_play.py"), "--shared"]]),
    ("arm physics", [[PYTHON, str(SIM / "test_play_arm.py")]]),
    ("loose arms", [[PYTHON, str(SIM / "test_play_loose.py")]]),
    ("things that open", [[PYTHON, str(SIM / "test_openables.py")]]),
    ("controls", [[PYTHON, str(SIM / "test_controls.py")]]),
    ("real grip", [[PYTHON, str(SIM / "test_real_grip.py")]]),
    ("real arm stop", [[PYTHON, str(SIM / "test_real_arm_stop.py")]]),
    ("wrong worlds", [[PYTHON, str(SIM / "test_wrong_worlds.py")]]),
    ("touches", [[PYTHON, str(SIM / "test_touches.py")]]),
    ("color and mass", [[PYTHON, str(SIM / "test_color_and_mass.py")]]),
    ("placing", [[PYTHON, str(SIM / "test_placing.py")]]),
    ("desk lamp", [[PYTHON, str(SIM / "test_lamp.py")]]),
    ("grid", [[PYTHON, str(SIM / "test_grid.py")]]),
    ("cables", [[PYTHON, str(SIM / "test_cables.py")]]),
    ("several arms", [[PYTHON, str(SIM / "test_arms.py")]]),
    ("grab", [[PYTHON, str(SIM / "test_grab.py")]]),
    ("drawing", [[PYTHON, str(SIM / "test_drawing.py")]]),
    ("letting go", [[PYTHON, str(SIM / "test_letting_go.py")]]),
    ("recordings", [[PYTHON, str(SIM / "test_recordings.py")]]),
    ("map", [[PYTHON, str(ROOT / "tests" / "test_map.py")]]),
    ("short texts", [[PYTHON, str(ROOT / "tests" / "test_short_texts.py")]]),
    ("waits", [[PYTHON, str(ROOT / "tests" / "test_waits.py")]]),
    ("turns", [[PYTHON, str(ROOT / "tests" / "test_turn.py")]]),
    ("speed of touching", [[str(BUILD / "simulator_tests"), "--speed"]]),
    ("alone", [[PYTHON, str(SIM / "test_menu.py"), "--alone"], [PYTHON, str(SIM / "test_play.py"), "--alone"]]),
]
SKIPPED_WITH_NO_MENU = (
    "settings",
    "menu", "layout", "worlds", "default worlds", "traced view", "lens blur", "wrist camera", "play physics", "arm physics",
    "loose arms", "things that open", "controls", "real arm stop", "wrong worlds", "touches", "color and mass", "several arms", "grab",
    "drawing", "letting go", "recordings", "alone",
)
NEED_THE_MAC_ALONE = ("path tracer", "speed of touching", "alone")


def run_until_one_fails(commands: list[list[str]]) -> tuple[int, str, str]:
    for command in commands:
        done = subprocess.run(command, capture_output=True, text=True, cwd=ROOT)
        if done.returncode:
            break
    return done.returncode, done.stdout + done.stderr, done.stdout


def filled_lines(text: str) -> list[str]:
    return [line for line in text.strip().split("\n") if line.strip()]


def last_line(printed: str) -> str:
    lines = filled_lines(printed)
    return lines[-1].strip() if lines else ""


def lines_about_the_failure(said: str) -> list[str]:
    lines = filled_lines(said)
    return [
        line
        for n, line in enumerate(lines)
        if n >= len(lines) - 25 or "FAIL" in line or "FAIL" in lines[max(n - 1, 0)]
    ]


def main() -> int:
    names = [word for word in sys.argv[1:] if word != "--no-menu"]
    unknown = [name for name in names if name not in dict(SUITES)]
    if unknown:
        sys.exit(f"No suite is called {', '.join(unknown)}. They are: " + ", ".join(name for name, _ in SUITES))
    suites = SUITES
    if names:
        suites = [suite for suite in suites if suite[0] in ("build", *names)]
    if "--no-menu" in sys.argv:
        suites = [suite for suite in suites if suite[0] not in SKIPPED_WITH_NO_MENU]
    has_a_shared_place = os.environ.get("SO101_HAS_TURN") == "shared"
    for_later = [name for name, _ in suites if name in NEED_THE_MAC_ALONE] if has_a_shared_place else []
    suites = [suite for suite in suites if suite[0] not in for_later]

    failed = []
    began = time.perf_counter()
    for name, commands in suites:
        started = time.perf_counter()
        print(f"{name:20s} ", end="", flush=True)
        code, said, printed = run_until_one_fails(commands)
        print(f"{'ok  ' if code == 0 else 'FAIL'} {time.perf_counter() - started:5.1f} s  {last_line(printed)[:110]}")
        if code:
            failed.append(name)
            print("    " + "\n    ".join(lines_about_the_failure(said)))
            if name == "build":
                break

    took = time.perf_counter() - began
    if failed:
        not_run = f" Not run: {', '.join(for_later)}." if for_later else ""
        print(f"\nFAILED: {', '.join(failed)}. {took:.0f} s.{not_run}")
        return 1
    print(f"\nEverything passed: {len(suites)} suites in {took:.0f} s.")
    if for_later:
        print(f"Now what needs the Mac to itself: {', '.join(for_later)}. It waits until nothing else runs.", flush=True)
        # Without giving back the place that turn.sh took (files 7 and 8), it would wait for itself for ever.
        os.closerange(7, 9)
        del os.environ["SO101_HAS_TURN"]
        turn = str(ROOT / "tests" / "turn.sh")
        os.execv(turn, [turn, "--alone", PYTHON, str(pathlib.Path(__file__).resolve()), *for_later])
    return 0


if __name__ == "__main__":
    sys.exit(main())
