#!/usr/bin/env python3
import argparse
import contextlib
import dataclasses
import functools
import io
import itertools
import json
import signal
import sys
from collections.abc import Callable

import play_on_arm
from stream_angles import CALIBRATION_FILE, JOINTS, REFERENCE_CALIBRATION, format_sample, was_calibrated

WHAT_TALKS_TO_MOTORS = ("lerobot", "serial", "scservo_sdk")
ANSWERS = {"Operating_Mode": play_on_arm.POSITION_MODE, "Present_Voltage": 50, "Torque_Enable": 1}
AGAIN = "again"
TheWayHome = play_on_arm.WayHome


class ClockThatNeverWaits:
    now = 0.0

    def perf_counter(self) -> float:
        return self.now

    time = perf_counter

    def sleep(self, seconds: float) -> None:
        self.now += seconds


class NoNetwork:
    AF_INET = SOCK_DGRAM = None

    def socket(self, family, kind):
        raise OSError("A rehearsal sends nothing.")


class NoSignals:
    SIGINT = signal.SIGINT

    def signal(self, number, handler) -> None:
        pass

    def getsignal(self, number) -> None:
        pass


def obedient_jaw(now: float, goal: int) -> int:
    return goal


class JawOnAThing:
    def __init__(self, width: int, can_take_it_until: float) -> None:
        self.width, self.can_take_it_until = width, can_take_it_until
        self.is_around_it = False

    def __call__(self, now: float, goal: int) -> int:
        if goal > self.width:
            self.is_around_it = now < self.can_take_it_until
        return max(goal, self.width) if self.is_around_it else goal


class ArmThatObeysAtOnce:
    def __init__(self, clock: ClockThatNeverWaits, start: list[int], jaw_at: Callable[[float, int], int], tell: Callable[[float, list[int]], None]) -> None:
        self.clock, self.jaw_at, self.tell = clock, jaw_at, tell
        self.goal = dict(zip(JOINTS, start))
        tell(-1 / play_on_arm.CONTROL_HZ, start)

    def sync_read(self, register: str, **_) -> dict[str, int]:
        if register != "Present_Position":
            return dict.fromkeys(JOINTS, ANSWERS[register])
        return {**self.goal, "gripper": self.jaw_at(self.clock.now, self.goal["gripper"])}

    def write(self, register: str, joint: str, value: int, **_) -> None:
        self.goal[joint] = value

    def sync_write(self, register: str, values: dict[str, int], **_) -> None:
        self.goal = dict(values)
        self.tell(self.clock.now, [values[joint] for joint in JOINTS])

    def enable_torque(self, **_) -> None:
        pass

    def disable_torque(self, joint: str, **_) -> None:
        pass

    def disconnect(self, **_) -> None:
        pass


def calibration_of_the_real_arm() -> dict:
    saved = json.loads(CALIBRATION_FILE.read_text()) if CALIBRATION_FILE.is_file() else REFERENCE_CALIBRATION
    return saved if was_calibrated(saved) else REFERENCE_CALIBRATION


def ticks_at(pose: list[float], calibration: dict) -> list[int]:
    at_zero, at_one = (play_on_arm.to_angles([ticks] * len(JOINTS), calibration) for ticks in (0, 1))
    return [round((value - zero) / (one - zero)) for value, zero, one in zip(pose, at_zero, at_one)]


def ticks_within_its_ends(pose: list[float], calibration: dict) -> list[int]:
    return [
        min(max(ticks, calibration[joint]["range_min"]), calibration[joint]["range_max"])
        for joint, ticks in zip(JOINTS, ticks_at(pose, calibration))
    ]


class DoesNotPlay(Exception):
    pass


class StartsAgain(BaseException):
    pass


def play_without_the_real_arm(recording: str, arm: ArmThatObeysAtOnce, calibration: dict, errors=None, **instead) -> None:
    # Without this, a later change in how play_on_arm.py opens the motors could let a rehearsal move the real arm.
    sys.modules.update(dict.fromkeys(WHAT_TALKS_TO_MOTORS))
    play_on_arm.time, play_on_arm.socket, play_on_arm.signal = arm.clock, NoNetwork(), NoSignals()
    play_on_arm.input = lambda prompt="": ""
    play_on_arm.open_bus = lambda port, handshake: (arm, calibration)
    sys.argv = ["play_on_arm.py", recording, "--from-anywhere", "--port", "none"]
    the_real_ones = {name: getattr(play_on_arm, name) for name in instead}
    said = io.StringIO()
    vars(play_on_arm).update(instead)
    try:
        with contextlib.redirect_stdout(said), contextlib.redirect_stderr(errors or said):
            failed = play_on_arm.main()
    finally:
        vars(play_on_arm).update(the_real_ones)
    if failed:
        raise DoesNotPlay(said.getvalue())


@dataclasses.dataclass
class Rehearsal:
    recording: str
    pose: list[float]
    calibration: dict
    way_home_begins: float = 0
    jaw_then: int = 0

    def jaw_ticks(self, jaw: float) -> int:
        return ticks_within_its_ends([*self.pose[:-1], jaw], self.calibration)[play_on_arm.JAW]

    def line(self, number: int, seconds: float, ticks: list[int]) -> str:
        return format_sample(number, seconds, play_on_arm.to_angles(ticks, self.calibration))

    def note_the_way_home(self, arm: ArmThatObeysAtOnce, *args, **options) -> TheWayHome:
        self.way_home_begins, self.jaw_then = arm.clock.now, arm.goal["gripper"]
        return TheWayHome(*args, **options)

    def play(self, jaw_at: Callable[[float, int], int], tell: Callable[[float, list[int]], None], errors) -> None:
        arm = ArmThatObeysAtOnce(ClockThatNeverWaits(), ticks_within_its_ends(self.pose, self.calibration), jaw_at, tell)
        play_without_the_real_arm(self.recording, arm, self.calibration, errors, WayHome=functools.partial(self.note_the_way_home, arm))

    def moves(self, jaw_at: Callable[[float, int], int] = obedient_jaw) -> list[tuple[float, list[int]]]:
        moves = []
        self.play(jaw_at, lambda seconds, ticks: moves.append((seconds, ticks)), None)
        return moves

    def may_hold_something(self, moves: list[tuple[float, list[int]]]) -> bool:
        a_little_wider = JawOnAThing(self.jaw_then + 2 * play_on_arm.JAW_MOVED_TICKS, self.way_home_begins)
        try:
            return self.moves(a_little_wider) != moves
        except DoesNotPlay:
            return True


class TellsTheScreen(io.TextIOBase):
    def __init__(self, screen) -> None:
        self.screen, self.begun = screen, ""

    def write(self, text: str) -> int:
        *lines, self.begun = (self.begun + text).split("\n")
        for line in filter(None, lines):
            print(f"# says {line}", file=self.screen)
        return len(text)


class JawOnScreen:
    def __init__(self, rehearsal: Rehearsal, known: list[tuple[float, int]], screen) -> None:
        self.rehearsal, self.known, self.screen = rehearsal, iter(known), screen
        self.seconds, self.jaw = -1.0, 0

    def __call__(self, now: float, goal: int) -> int:
        while self.seconds < now - 1e-4:
            self.seconds, self.jaw = next(self.known, None) or (now, self.ask(now))
        return self.jaw

    def ask(self, now: float) -> int:
        print(f"# asks {now:.6f}", file=self.screen, flush=True)
        answer = heard()
        if answer == AGAIN:
            raise StartsAgain
        return self.rehearsal.jaw_ticks(float(answer))


def heard() -> str:
    line = sys.stdin.readline()
    if not line:
        sys.exit()
    return line.strip()


def play_with_the_jaw_on_screen(rehearsal: Rehearsal, told_before: str) -> None:
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    screen = sys.stdout
    print("# ready", flush=True)
    is_again = heard() == AGAIN
    while is_again:
        with open(told_before) as file:
            known = [(float(seconds), rehearsal.jaw_ticks(float(jaw))) for seconds, jaw in map(str.split, file)]
        numbers = itertools.count()

        def tell(seconds: float, ticks: list[int]) -> None:
            print(rehearsal.line(next(numbers), seconds, ticks), file=screen)

        try:
            with contextlib.suppress(DoesNotPlay):
                rehearsal.play(JawOnScreen(rehearsal, known, screen), tell, TellsTheScreen(screen))
            print("# ends", flush=True)
            is_again = heard() == AGAIN
        except StartsAgain:
            pass


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run play_on_arm.py on an arm that isn't there, and print every pose it would send the real one, in the format of a recording."
    )
    parser.add_argument("recording")
    parser.add_argument("pose", nargs=len(JOINTS), type=float, help="where the arm stands before: five angles in radians, then the gripper from 0 to 1")
    parser.add_argument(
        "--screen",
        metavar="FILE",
        help=f'after that, play it once more for each line "{AGAIN}", asking how far the gripper on screen is open; FILE has the answers known before, each with its second',
    )
    args = parser.parse_args()
    rehearsal = Rehearsal(args.recording, args.pose, calibration_of_the_real_arm())
    try:
        moves = rehearsal.moves()
    except DoesNotPlay as why:
        sys.exit(str(why))
    print("# so101-angles v1")
    for number, (seconds, ticks) in enumerate(moves):
        print(rehearsal.line(number, seconds, ticks))
    if rehearsal.may_hold_something(moves):
        print("# may_hold_something")
    if args.screen:
        play_with_the_jaw_on_screen(rehearsal, args.screen)


if __name__ == "__main__":
    main()
