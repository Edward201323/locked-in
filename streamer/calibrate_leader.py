#!/usr/bin/env python3
"""Calibrate the SO-101: move every joint from end to end by hand, in any order, press Enter, type y.

    streamer/calibrate_leader.py

The motors are off all the time: nothing here moves the arm. A motor counts
from 0 to 4095 and then starts over, so each joint is followed across that jump
and its ends are taken from the way it went. A table shows how far each joint
has turned, next to how far it should: as far as the model's joint turns, or as
far as it turned at the last calibration if that was more.

The turning wrist has no ends, so it keeps the zero that it has. Only an arm
whose motors do not hold its saved calibration needs a new one: both fingertips
are held on the table, side by side with the moving finger on the left. Seen from
the base, the model's wrist_roll joint is then at LEVEL degrees, and the zero is
put where simulator/joint_map.txt draws it so.

Nothing is saved until "y" at the end. Then the old file is kept as a copy with
its date, the homing offsets and limits are written into the servos, and
LeRobot's own calibration file is written. If a servo does not take them, all
get their old offsets and limits back and the file stays as it was. Stopped before that, the
calibration in both is as it was, and the motors stay off.

The leader and the follower each have a file. An arm whose motors hold neither
is asked about, and an answer that its joints contradict is not believed.
"""

import argparse
import json
import math
import os
import pathlib
import select
import shutil
import signal
import sys
import termios
import textwrap
import time

import play_on_arm as P
import stream_angles as S
from stream_angles import JOINTS, MEASURED_WITH, TURN

FILES = {
    "leader": S.CALIBRATION,
    "follower": pathlib.Path.home() / ".cache/huggingface/lerobot/calibration/robots/so_follower/my_follower_arm.json",
}
JOINT_MAP = pathlib.Path(__file__).resolve().parent.parent / "simulator" / "joint_map.txt"
NAMES = {
    "shoulder_pan": "Base",
    "shoulder_lift": "Shoulder",
    "elbow_flex": "Elbow",
    "wrist_flex": "Wrist up and down",
    "wrist_roll": "Wrist turning",
    "gripper": "Gripper",
}
MODEL_TURNS = {"shoulder_pan": 220, "shoulder_lift": 200, "elbow_flex": 194, "wrist_flex": 190, "gripper": 110}
LEVEL = 92.8
CLEARLY_SHORT = 4
ELSEWHERE = 8
TOO_FAR = 40
UNSEEN_SECONDS = 0.2
GIVE_UP_SECONDS = 5
SHOW_SECONDS = 0.1
RETRIES = 3
DEGREE = TURN / 360
MIDDLE = 2047.5


class NotSaved(Exception):
    """Why the calibration ended without saving anything."""


class Track:
    """Follows one joint by its motor's counts, across the jump from 4095 to 0 and back."""

    def __init__(self, count: int) -> None:
        self.count = self.start = self.at = self.least = self.most = count

    def see(self, count: int) -> bool:
        """Take in a new count. False if it is too far from the last one to say which way the joint went."""
        step = (count - self.count + TURN // 2) % TURN - TURN // 2
        self.at += step
        self.count = count
        self.least, self.most = min(self.least, self.at), max(self.most, self.at)
        return abs(step) <= TURN // 4

    @property
    def turned(self) -> float:
        return (self.most - self.least) / DEGREE


def typed(seconds: float | None = 0) -> str | None:
    """The line that was typed, or None if none came within `seconds`."""
    if not select.select([sys.stdin], [], [], seconds)[0]:
        return None
    line = os.read(sys.stdin.fileno(), 4096)
    if not line:
        raise EOFError
    return line.decode(errors="replace").removesuffix("\n").lower()


def ask(question: str) -> str:
    """Print a question and wait for the answer. What was typed before it was asked does not count."""
    if sys.stdin.isatty():
        termios.tcflush(sys.stdin, termios.TCIFLUSH)
    print(question, end=" ", flush=True)
    return typed(None)


def read(bus, name: str = "Present_Position") -> dict[str, int]:
    return {joint: int(value) for joint, value in bus.sync_read(name, normalize=False, num_retry=RETRIES).items()}


def saved_files() -> dict[str, dict]:
    """The calibration of each arm that has one. A file that cannot be read counts as none, and is still kept as a copy."""
    saved = {}
    for arm, file in FILES.items():
        try:
            calibration = {joint: json.loads(file.read_text())[joint] for joint in JOINTS}
            if all(isinstance(calibration[joint][value], int) for joint in JOINTS for value in ("homing_offset", "range_min", "range_max")):
                saved[arm] = calibration
        except (OSError, ValueError, KeyError, TypeError):
            pass
    return saved


def which_arm(stored: dict, saved: dict[str, dict]) -> tuple[str, bool]:
    """Which arm is plugged in, and whether its motors hold its saved calibration. If they hold neither arm's, it is asked."""
    for arm, calibration in saved.items():
        if S.was_calibrated(stored) and calibration == stored:
            return arm, True
    while True:
        answer = ask("Which arm is this? Type l for the leader or f for the follower, then press Enter:").strip()
        if answer in ("l", "leader", "f", "follower"):
            return "leader" if answer.startswith("l") else "follower", False


def goals_for(last: dict | None) -> dict[str, float]:
    """How many degrees each joint with ends should turn: as the model's does, or as it did last time if that was more and it can."""
    before = {joint: (last[joint]["range_max"] - last[joint]["range_min"]) / DEGREE if last else 0 for joint in MODEL_TURNS}
    return {joint: before[joint] if turns < before[joint] <= turns + TOO_FAR else turns for joint, turns in MODEL_TURNS.items()}


def table(tracks: dict[str, Track], goals: dict[str, float]) -> list[str]:
    """How far each joint has gone, in degrees from where it was at the start."""
    lines = [f"  {'Joint':<18}{'min':>6}{'max':>6}{'turned':>9}{'of':>6}"]
    for joint, goal in goals.items():
        track = tracks[joint]
        low, high = ((end - track.start) / DEGREE for end in (track.least, track.most))
        state = "done" if goal - track.turned <= CLEARLY_SHORT else f"{goal - track.turned:.0f} to go"
        lines.append(f"  {NAMES[joint]:<18}{low:>6.0f}{high:>6.0f}{track.turned:>9.0f}{goal:>6.0f}   {state}")
    return lines


class Screen:
    """Draws the same few lines over and over in one place. Where that is not possible it draws them only when asked to, or after Enter."""

    def __init__(self) -> None:
        self.drawn, self.drawn_at = 0, -math.inf

    def show(self, lines: list[str], entered: bool = False, now: bool = False) -> None:
        moment = time.perf_counter()
        if not (entered or now) and (not sys.stdout.isatty() or moment - self.drawn_at < SHOW_SECONDS):
            return
        start, end, up, clear = "", "\n", "", ""
        if sys.stdout.isatty():
            width = shutil.get_terminal_size().columns - 1
            lines = [row for line in lines for row in textwrap.wrap(line, width)]
            start, end = "\r", "\033[K\n"
            up = f"\033[{self.drawn + entered}A" if self.drawn else ""
            clear = "\033[J" if entered or len(lines) < self.drawn else ""
            if len(lines) == self.drawn and not entered:
                up, clear = "\0337" + up, "\0338"
        sys.stdout.write(up + "".join(start + line + end for line in lines) + clear)
        sys.stdout.flush()
        self.drawn, self.drawn_at = len(lines), moment


def follow_joints(
    bus, goals: dict[str, float], tracks: dict[str, Track], screen: Screen, say: str = "Press Enter when every joint is done."
) -> None:
    """Follow the joints in `tracks` while they are moved by hand, until Enter is pressed and they have gone far enough.

    A joint that stops clearly short is named first, and a second Enter takes it as it is. One that went less than half
    its way is not taken. If the arm does not answer for a while, a joint may have gone round unseen, so all start over.
    So they do if one seems to have turned further than it can, or more than 90 degrees between two readings.
    """
    hardly, warned, news = [], [], True
    heard = time.perf_counter()
    while True:
        try:
            counts = read(bus)
        except ConnectionError:
            if time.perf_counter() - heard > GIVE_UP_SECONDS:
                raise
            continue
        now = time.perf_counter()
        unseen, heard = bool(tracks) and now - heard > UNSEEN_SECONDS, now
        for joint in goals:
            unseen |= not tracks.setdefault(joint, Track(counts[joint])).see(counts[joint])
        if unseen or any(tracks[joint].turned > turns + TOO_FAR for joint, turns in MODEL_TURNS.items()):
            say, hardly, warned, news = "The arm was not read right for a moment. Move every joint from end to end again, then press Enter.", [], [], True
            tracks.clear()
            continue
        short = [joint for joint, goal in goals.items() if goal - tracks[joint].turned > CLEARLY_SHORT]
        entered = typed() is not None
        if entered:
            hardly = [joint for joint in short if tracks[joint].turned < goals[joint] / 2]
            if not hardly and set(short) <= set(warned):
                screen.show(table(tracks, goals), entered)
                return
            warned = [] if hardly else short
        hardly, warned = ([joint for joint in named if joint in short] for named in (hardly, warned))
        names = ", ".join(NAMES[joint] for joint in hardly or warned)
        if hardly:
            now_say = f"Not moved far enough yet: {names}. Move from end to end, then press Enter."
        elif warned:
            now_say = f"Stopped short: {names}. Move further, or press Enter again to take it as it is."
        else:
            now_say = say if short else "Every joint is done. Press Enter."
        screen.show(table(tracks, goals) + [now_say], entered, news)
        news = False


def calibrated(least: float, most: float, offset: int) -> dict:
    """A joint's homing offset and limits, from its ends as counted with the homing offset `offset`.

    Its middle goes where the jump is farthest. The one offset that a servo cannot store, 2048, is passed by.
    """
    shift = round((least + most) / 2 - MIDDLE)
    if (shift + offset) % TURN == TURN // 2:
        shift += 1
    return {
        "homing_offset": (shift + offset + TURN // 2) % TURN - TURN // 2,
        "range_min": least - shift,
        "range_max": most - shift,
    }


def with_ends(tracks: dict[str, Track], stored: dict) -> dict:
    """The new calibration of every joint that has ends."""
    return {
        joint: {
            "id": stored[joint]["id"],
            "drive_mode": 0,
            **calibrated(tracks[joint].least, tracks[joint].most, stored[joint]["homing_offset"]),
        }
        for joint in MODEL_TURNS
    }


def not_the_leaders(calibration: dict) -> list[str]:
    """The joints that end elsewhere than the leader's: with both ends moved the same way."""
    elsewhere = []
    for joint in MODEL_TURNS:
        first, now = MEASURED_WITH[joint], calibration[joint]
        more = S.moved_by(first, now)
        ends = [(now[end] - first[end] - more) / DEGREE for end in ("range_min", "range_max")]
        if min(ends) > ELSEWHERE or max(ends) < -ELSEWHERE:
            elsewhere.append(joint)
    return elsewhere


def check_which_arm(arm: str, calibration: dict) -> None:
    """Raise NotSaved if the joints say that this is not the arm it was said to be."""
    elsewhere = not_the_leaders(calibration)
    if arm == "leader" and elsewhere:
        names = ", ".join(NAMES[joint] for joint in elsewhere)
        raise NotSaved(
            f"This does not look like the leader arm. These joints end elsewhere than the leader's: {names}."
            " Either it is the other arm, or a motor was taken off and put back."
        )
    if arm == "follower" and not elsewhere:
        raise NotSaved("This looks like the leader arm, not the follower: its joints end where the leader's do.")


def reaches_rest(calibration: dict) -> bool:
    """Whether the lowest pose that the leader can be sent to still counts as rest. The arm is let go there."""
    calibration = calibration | {"wrist_roll": MEASURED_WITH["wrist_roll"]}
    return P.at_rest(P.rest_pose(calibration), calibration)


def level_shift() -> float:
    """How many degrees the streamer's wrist_roll is from its zero when the fingertips lie side by side on the table."""
    for line in JOINT_MAP.read_text().splitlines():
        fields = line.split()
        if fields[:1] == ["wrist_roll"]:
            return (LEVEL - float(fields[2])) / float(fields[1])
    raise NotSaved(f"There is no wrist_roll in {JOINT_MAP}.")


def hold_level(bus, stored: dict) -> dict:
    """Have the gripper held level once, and return the calibration of the turning wrist that follows from it."""
    print(
        "\nNow the turning wrist. Open the gripper about three fingers wide and point it to the front, a little down."
        "\nPut both fingertips on the table, side by side. Seen from the base, the moving finger is on the left."
    )
    ask("Hold it still and press Enter:")
    zero = read(bus)["wrist_roll"] - level_shift() * (TURN - 1) / 360
    joint = calibrated(zero - MIDDLE, zero + MIDDLE, stored["wrist_roll"]["homing_offset"])
    return {"id": stored["wrist_roll"]["id"], "drive_mode": 0, **joint, "range_min": 0, "range_max": TURN - 1}


def write(bus, joint: str, values: dict) -> None:
    """Write a joint's homing offset and limits into its servo and check that it holds them."""
    registers = {
        "Operating_Mode": 0,
        "Homing_Offset": values["homing_offset"],
        "Min_Position_Limit": values["range_min"],
        "Max_Position_Limit": values["range_max"],
    }
    for register, value in registers.items():
        bus.write(register, joint, value, normalize=False, num_retry=RETRIES)
    if any(bus.read(register, joint, normalize=False, num_retry=RETRIES) != value for register, value in registers.items()):
        raise RuntimeError(f"{NAMES[joint]} does not hold its new numbers")


def check_counts(before: dict[str, int], after: dict[str, int], stored: dict, calibration: dict) -> None:
    """Raise RuntimeError unless each servo counts as much more or less as its new homing offset says, with the arm held still."""
    for joint in JOINTS:
        more = stored[joint]["homing_offset"] - calibration[joint]["homing_offset"]
        off = (after[joint] - before[joint] - more + TURN // 2) % TURN - TURN // 2
        if abs(off) > ELSEWHERE * DEGREE:
            raise RuntimeError(f"{NAMES[joint]} is {abs(off) / DEGREE:.0f} degrees off with the new numbers, or it was moved meanwhile")


def keep_copy(file: pathlib.Path) -> pathlib.Path:
    """Copy a calibration file to one with the date it was made in its name. A copy that is there is never replaced."""
    made = time.localtime(file.stat().st_mtime)
    number = 1
    while True:
        copy = file.with_name(f"{file.stem}-{time.strftime('%Y-%m-%d', made)}{f'-{number}' if number > 1 else ''}.json")
        if not copy.exists():
            copy.write_bytes(file.read_bytes())
            return copy
        if copy.read_bytes() == file.read_bytes():
            return copy
        number += 1


def save(bus, calibration: dict, stored: dict, file: pathlib.Path) -> pathlib.Path | None:
    """Save the calibration in the servos and in LeRobot's file, or leave both with the old one and raise NotSaved.

    Returns the copy of the old file, if there was one.
    """
    old_handlers = {number: signal.signal(number, signal.SIG_IGN) for number in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM)}
    try:
        file.parent.mkdir(parents=True, exist_ok=True)
        copy = keep_copy(file) if file.exists() else None
        bus.disable_torque(num_retry=RETRIES)
        before = read(bus)
        bus.configure_motors()
        for joint in JOINTS:
            write(bus, joint, calibration[joint])
        check_counts(before, read(bus), stored, calibration)
        unfinished = file.with_suffix(".unfinished")
        unfinished.write_text(json.dumps(calibration, indent=4))
        unfinished.replace(file)
        return copy
    except Exception as error:
        lost = []
        for joint in JOINTS:
            try:
                write(bus, joint, stored[joint])
            except Exception:
                lost.append(NAMES[joint])
        if lost:
            raise NotSaved(
                f"Saving failed: {error}. These motors may not have their old calibration back: {', '.join(lost)}."
                " Check power and cables, then run this again before you use the arm."
            ) from error
        raise NotSaved(f"Saving failed: {error}. The motors have their old calibration back.") from error
    finally:
        for number, handler in old_handlers.items():
            signal.signal(number, handler)


def calibrate(bus) -> None:
    stored = S.stored_in_motors(bus)
    saved = saved_files()
    arm, known = which_arm(stored, saved)
    if any(read(bus, "Torque_Enable").values()):
        if ask("The motors are holding the arm. Hold it with your hand, then press Enter to switch them off. They stay off. To stop here instead, type n:"):
            raise NotSaved("Stopped. The motors still hold the arm.")
        bus.disable_torque(num_retry=RETRIES)

    print(
        f"The motors of the {arm} arm are off. Move every joint by hand from one end to the other, in any order."
        f"\nThe turning wrist {'needs nothing' if known else 'comes last'}.\n"
    )
    goals, tracks, screen = goals_for(saved.get(arm)), {}, Screen()
    follow_joints(bus, goals, tracks, screen)
    if arm == "leader" and not reaches_rest(with_ends(tracks, stored)):
        follow_joints(bus, goals, tracks, screen, "The arm was not folded all the way down. Fold it once, shoulder back and elbow closed, then press Enter.")
    calibration = with_ends(tracks, stored)
    check_which_arm(arm, calibration)
    if arm == "leader" and not reaches_rest(calibration):
        raise NotSaved("The arm was not folded all the way down, but it has to go there to rest.")
    calibration["wrist_roll"] = stored["wrist_roll"] if known else hold_level(bus, stored)
    calibration = {joint: calibration[joint] for joint in JOINTS}

    if ask(f"\nSave this for the {arm} arm? Keep it still, type y and press Enter:").strip() not in ("y", "yes"):
        raise NotSaved("Stopped.")
    copy = save(bus, calibration, stored, FILES[arm])
    print("Saved." + (f" The old calibration is kept as {copy.name}." if copy else ""))


def main() -> int:
    parser = argparse.ArgumentParser(description="Calibrate the SO-101 by moving its joints from end to end by hand.")
    parser.add_argument("--port", help="serial port of the arm (default: auto-detect)")
    args = parser.parse_args()
    try:
        bus = S.connect(args.port or S.find_port(), handshake=True)
    except (OSError, RuntimeError) as error:
        sys.exit(f"Could not reach all six motors: {error}\nCheck power and cables, and that nothing else is using the arm.")
    try:
        calibrate(bus)
        return 0
    except NotSaved as why:
        print(f"\n{why} Nothing was saved.")
    except (KeyboardInterrupt, EOFError):
        print("\nStopped. Nothing was saved: the calibration is as it was.")
    except (OSError, RuntimeError) as error:
        print(f"\nThe arm stopped answering: {error}\nNothing was saved. Check power and cables, then run this again.")
    finally:
        try:
            bus.disconnect(disable_torque=False)
        except Exception:
            pass
    return 1


if __name__ == "__main__":
    sys.exit(main())
