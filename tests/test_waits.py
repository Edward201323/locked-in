#!/usr/bin/env python3

import pathlib
import subprocess
import sys
import tempfile
import unittest.mock

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / "simulator"))
from menu_steps import SWITCH_MOTORS_ON, WAIT_FOR_ARM_SCRIPT, WAIT_UNTIL_ARM_ARRIVES, play_on_real_arm
import simulator_run
from simulator_run import (
    looks_that_trust_a_fixed_wait, make_folder, simulate, waits_that_trust_an_arm_script_to_be_quick,
)

STANDS = {"chosen_moving": "0", "motors_on": "0", "source": "None", "with_real_arm": "0"}
ON_ITS_WAY = {**STANDS, "chosen_moving": "1"}
LED_FOR_REAL = {**STANDS, "motors_on": "1", "source": "DriveArm", "with_real_arm": "1"}
ONLY_ASKS = {**STANDS, "with_real_arm": "1"}
SLIDE = "slide Shoulder pan 0.6"
MISTAKES = {
    "a slider": ([SLIDE, "wait 3", "state end"], STANDS),
    "a slider, and a stopped recording": (
        [SLIDE, "wait 3", "click-on Stop and save the world", "wait 0.4", "state end"], STANDS,
    ),
    "the ball": (["dragball 60 -90", "wait 1.6", "state end"], STANDS),
    "Back to rest": (["click-on Back to rest", "wait 0.3", "state folding", "wait 11", "state end"], STANDS),
    "a wait for something else": ([SLIDE, "wait 5", "wait-for scene_busy 0 20", "state end"], STANDS),
    "a second slider after the first was waited for": (
        [SLIDE, *WAIT_UNTIL_ARM_ARRIVES, "slide Elbow 0.5", "wait 2.5", "state end"], STANDS,
    ),
}
RIGHT = {
    "waits until the arm is there": ([SLIDE, *WAIT_UNTIL_ARM_ARRIVES, "state end"], STANDS),
    "... and then some more": ([SLIDE, *WAIT_UNTIL_ARM_ARRIVES, "wait 5", "state end"], STANDS),
    "looks on the way": ([SLIDE, "wait 1.2", "state end"], ON_ITS_WAY),
    "looks at once": ([SLIDE, "wait 0.1", "state end"], STANDS),
    "a slider of something else": (["slide Gravity 0.5", "wait 3", "state end"], STANDS),
    "the real arm is led": ([SLIDE, "wait 3", "state end"], LED_FOR_REAL),
    "the slider only asks about the motors": ([SLIDE, "wait 1.6", "state end"], ONLY_ASKS),
    "another arm was chosen": ([SLIDE, "click-on SO-101-2", "wait 2", "state end"], STANDS),
    "a click on the ball moves nothing": (["dragball 0 0", "wait 1.2", "state end"], STANDS),
    "the arm was put back": ([SLIDE, "click-on Reset", "wait 3", "state end"], STANDS),
}
FOLLOW, MOTORS = "click-on Follow live arm", "click-on Switch the motors on"
HASTY = {
    "one long wait": [FOLLOW, "wait 2.4", "state end"],
    "many short waits": [FOLLOW, *["wait 0.2", "state end"] * 5],
    "other steps before the state": [MOTORS, "wait 2", "slide Elbow 0.5", "wait 0.1", "state end"],
    "no state before it is stopped": [MOTORS, "wait 2", "click-on Stop: back to rest", "wait-for source None 30"],
    "a wait for what is so before the script answers": [MOTORS, "wait-for supply_now 0 20", "wait 2", "state end"],
    "Escape, which stops no playing": [*play_on_real_arm()[:-1], "click-on Home", "key esc", "wait 1.2", "state end"],
    "a wait for what the simulator does at once": [FOLLOW, "wait-for source Live 5", "wait 1.5", "state end"],
    "a recording by hand": ["click-on Record by hand", "wait 4.5", "click-on Stop and save (Space)"],
    "only the first script was waited for": [
        *play_on_real_arm(), "click-on Stop: back to rest", "wait-for source None 30", FOLLOW, "wait 2", "state end",
    ],
}
PATIENT = {
    "waits for the script": [FOLLOW, WAIT_FOR_ARM_SCRIPT, "wait 2.4", "state end"],
    "switches the motors on with the usual steps": [*SWITCH_MOTORS_ON, "wait 2.4", "state end"],
    "plays on the arm with the usual steps": [*play_on_real_arm(), "wait 2.4", "state end"],
    "waits for the recording": ["click-on Record by hand", "wait 0.6", "wait-for rec_live 1 20", "wait 2", "state end"],
    "looks before the script begins": [FOLLOW, "wait 0.3", "state end"],
    "the script was refused": [MOTORS, "wait 1.5", "state refused", "wait 2", "state end"],
    "the script was stopped": [FOLLOW, "wait 0.3", "click-on Stop following", "wait 2", "state end"],
}


def stops_a_test(steps: list[str], end: dict, args=()) -> str:
    with tempfile.TemporaryDirectory() as root:
        folder = make_folder(pathlib.Path(root), "world", {})

        def pretend_simulator(command, **_):
            (folder / "states" / "end.txt").write_text("\n".join(f"{key}={value}" for key, value in end.items()))
            return subprocess.CompletedProcess(command, 0, "", "")

        with unittest.mock.patch.object(simulator_run.subprocess, "run", pretend_simulator):
            try: simulate(folder, 0, steps, args)
            except AssertionError as error: return str(error)
    return ""


def main() -> None:
    for what, (steps, end) in MISTAKES.items():
        found = looks_that_trust_a_fixed_wait(steps, {"folding": ON_ITS_WAY, "end": end})
        assert len(found) == 1 and "'state end'" in found[0], f"{what}: a fixed wait was not found: {found}"
    for what, (steps, end) in RIGHT.items():
        found = looks_that_trust_a_fixed_wait(steps, {"end": end})
        assert not found, f"{what}: that is right, but it was found: {found}"
    assert "WAIT_UNTIL_ARM_ARRIVES" in stops_a_test(*MISTAKES["a slider"]), "a test with a fixed wait was not stopped"
    assert not stops_a_test(*RIGHT["waits until the arm is there"]), "a right test was stopped"
    for what, steps in HASTY.items():
        found = waits_that_trust_an_arm_script_to_be_quick(steps, {"end": LED_FOR_REAL})
        assert len(found) == 1, f"{what}: a fixed wait for the arm's script was not found: {found}"
        assert "WAIT_FOR_ARM_SCRIPT" in stops_a_test(steps, LED_FOR_REAL), f"{what}: that test was not stopped"
    for what, steps in PATIENT.items():
        found = waits_that_trust_an_arm_script_to_be_quick(steps, {"refused": STANDS, "end": LED_FOR_REAL})
        assert not found, f"{what}: that is right, but it was found: {found}"
    for option in ("--play", "--live"):
        assert option in stops_a_test(["wait 2.5", "state end"], LED_FOR_REAL, [option, "wave"]), f"{option}: that test was not stopped"
        assert not stops_a_test([WAIT_FOR_ARM_SCRIPT, "wait 2.5", "state end"], LED_FOR_REAL, [option, "wave"]), f"{option}: a right test was stopped"
    print(f"All {len(MISTAKES) + len(RIGHT) + len(HASTY) + len(PATIENT) + 6} waits checks passed.")


if __name__ == "__main__":
    main()
