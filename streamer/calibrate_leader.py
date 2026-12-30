#!/usr/bin/env python3
import argparse
import contextlib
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

import stream_angles
from play_on_arm import at_rest, rest_pose
from stream_angles import JOINTS, LAST_TICK, LEROBOT_TICKS_PER_TURN, REFERENCE_CALIBRATION, TICKS_PER_TURN, tick_shift, was_calibrated

FILES = {
    "leader": stream_angles.CALIBRATION_FILE,
    "follower": pathlib.Path.home() / ".cache/huggingface/lerobot/calibration/robots/so_follower/my_follower_arm.json",
}
JOINT_MAP = pathlib.Path(__file__).resolve().parent.parent / "simulator" / "joint_map.txt"
JOINT_NAMES = {
    "shoulder_pan": "Base",
    "shoulder_lift": "Shoulder",
    "elbow_flex": "Elbow",
    "wrist_flex": "Wrist up and down",
    "wrist_roll": "Wrist turning",
    "gripper": "Gripper",
}
MODEL_TURNS = {"shoulder_pan": 220, "shoulder_lift": 200, "elbow_flex": 194, "wrist_flex": 190, "gripper": 110}
WRIST_ROLL_WHEN_LEVEL_DEGREES = 92.8
SHORT_DEGREES = 4
OTHER_PLACE_DEGREES = 8
IMPOSSIBLE_EXTRA_DEGREES = 40
UNSEEN_SECONDS = 0.2
MAX_SILENT_SECONDS = 5
SHOW_SECONDS = 0.1
PACKET_RETRIES = 3
TICKS_PER_DEGREE = TICKS_PER_TURN / 360
MIDDLE_TICK = LAST_TICK / 2
UNSTORABLE_OFFSET = TICKS_PER_TURN // 2


class NotSaved(Exception):
    pass


def shortest_way(ticks: int) -> int:
    half_turn = TICKS_PER_TURN // 2
    return (ticks + half_turn) % TICKS_PER_TURN - half_turn


class Track:
    def __init__(self, count: int) -> None:
        self.last_count = self.start = self.position = self.least = self.most = count

    def see(self, count: int) -> bool:
        step = shortest_way(count - self.last_count)
        self.position += step
        self.last_count = count
        self.least, self.most = min(self.least, self.position), max(self.most, self.position)
        return abs(step) <= TICKS_PER_TURN // 4

    @property
    def turned(self) -> float:
        return (self.most - self.least) / TICKS_PER_DEGREE


def typed(seconds: float | None = 0) -> str | None:
    if not select.select([sys.stdin], [], [], seconds)[0]:
        return None
    line = os.read(sys.stdin.fileno(), 4096)
    if not line:
        raise EOFError
    return line.decode(errors="replace").removesuffix("\n").lower()


def ask(question: str) -> str:
    # Else an Enter pressed too early would answer an unread question, such as the one that lets the arm drop.
    if sys.stdin.isatty():
        termios.tcflush(sys.stdin, termios.TCIFLUSH)
    print(question, end=" ", flush=True)
    return typed(None)


def read_servos(bus, name: str = "Present_Position") -> dict[str, int]:
    return {joint: int(value) for joint, value in bus.sync_read(name, normalize=False, num_retry=PACKET_RETRIES).items()}


def read_saved_calibrations() -> dict[str, dict]:
    saved = {}
    for arm, file in FILES.items():
        try:
            calibration = {joint: json.loads(file.read_text())[joint] for joint in JOINTS}
            if all(isinstance(calibration[joint][value], int) for joint in JOINTS for value in ("homing_offset", "range_min", "range_max")):
                saved[arm] = calibration
        except (OSError, ValueError, KeyError, TypeError):
            pass
    return saved


def identify_arm(stored: dict, saved: dict[str, dict]) -> tuple[str, bool]:
    for arm, calibration in saved.items():
        if was_calibrated(stored) and calibration == stored:
            return arm, True
    while True:
        answer = ask("Which arm is this? Type l for the leader or f for the follower, then press Enter:").strip()
        if answer in ("l", "leader", "f", "follower"):
            return "leader" if answer.startswith("l") else "follower", False


def degrees_to_turn(last: dict | None) -> dict[str, float]:
    if not last:
        return dict(MODEL_TURNS)
    degrees = {}
    for joint, model_turns in MODEL_TURNS.items():
        last_turned = (last[joint]["range_max"] - last[joint]["range_min"]) / TICKS_PER_DEGREE
        went_further = model_turns < last_turned <= model_turns + IMPOSSIBLE_EXTRA_DEGREES
        degrees[joint] = last_turned if went_further else model_turns
    return degrees


def progress_table(tracks: dict[str, Track], goals: dict[str, float]) -> list[str]:
    lines = [f"  {'Joint':<18}{'min':>6}{'max':>6}{'turned':>9}{'of':>6}"]
    for joint, degrees in goals.items():
        track = tracks[joint]
        low, high = ((end - track.start) / TICKS_PER_DEGREE for end in (track.least, track.most))
        state = "done" if degrees - track.turned <= SHORT_DEGREES else f"{degrees - track.turned:.0f} to go"
        lines.append(f"  {JOINT_NAMES[joint]:<18}{low:>6.0f}{high:>6.0f}{track.turned:>9.0f}{degrees:>6.0f}   {state}")
    return lines


class Screen:
    def __init__(self) -> None:
        self.rows_drawn, self.drawn_at = 0, -math.inf

    def show(self, lines: list[str], enter_pressed: bool = False, force: bool = False) -> None:
        now = time.perf_counter()
        if not (enter_pressed or force) and (not sys.stdout.isatty() or now - self.drawn_at < SHOW_SECONDS):
            return
        row_start, row_end, up, clear = "", "\n", "", ""
        if sys.stdout.isatty():
            width = shutil.get_terminal_size().columns - 1
            lines = [row for line in lines for row in textwrap.wrap(line, width)]
            row_start, row_end = "\r", "\033[K\n"
            up = f"\033[{self.rows_drawn + enter_pressed}A" if self.rows_drawn else ""
            clear = "\033[J" if enter_pressed or len(lines) < self.rows_drawn else ""
            if len(lines) == self.rows_drawn and not enter_pressed:
                up, clear = "\0337" + up, "\0338"
        sys.stdout.write(up + "".join(row_start + line + row_end for line in lines) + clear)
        sys.stdout.flush()
        self.rows_drawn, self.drawn_at = len(lines), now


def follow_joints(
    bus, goals: dict[str, float], tracks: dict[str, Track], screen: Screen, instruction: str = "Press Enter when every joint is done."
) -> None:
    barely_moved = []
    stopped_short = []
    redraw_now = True
    answered_at = time.perf_counter()
    while True:
        try:
            counts = read_servos(bus)
        except ConnectionError:
            if time.perf_counter() - answered_at > MAX_SILENT_SECONDS:
                raise
            continue
        now = time.perf_counter()
        may_have_missed_a_turn = bool(tracks) and now - answered_at > UNSEEN_SECONDS
        answered_at = now
        for joint in goals:
            track = tracks.setdefault(joint, Track(counts[joint]))
            if not track.see(counts[joint]):
                may_have_missed_a_turn = True
        turned_too_far = any(tracks[joint].turned > turns + IMPOSSIBLE_EXTRA_DEGREES for joint, turns in MODEL_TURNS.items())
        if may_have_missed_a_turn or turned_too_far:
            instruction = "The arm was not read right for a moment. Move every joint from end to end again, then press Enter."
            barely_moved = []
            stopped_short = []
            redraw_now = True
            tracks.clear()
            continue
        short = [joint for joint, goal in goals.items() if goal - tracks[joint].turned > SHORT_DEGREES]
        enter_pressed = typed() is not None
        if enter_pressed:
            barely_moved = [joint for joint in short if tracks[joint].turned < goals[joint] / 2]
            accepted_as_it_is = set(short) <= set(stopped_short)
            if not barely_moved and accepted_as_it_is:
                screen.show(progress_table(tracks, goals), enter_pressed)
                return
            stopped_short = [] if barely_moved else short
        barely_moved = [joint for joint in barely_moved if joint in short]
        stopped_short = [joint for joint in stopped_short if joint in short]
        names = ", ".join(JOINT_NAMES[joint] for joint in barely_moved or stopped_short)
        if barely_moved:
            message = f"Not moved far enough yet: {names}. Move from end to end, then press Enter."
        elif stopped_short:
            message = f"Stopped short: {names}. Move further, or press Enter again to take it as it is."
        else:
            message = instruction if short else "Every joint is done. Press Enter."
        screen.show(progress_table(tracks, goals) + [message], enter_pressed, redraw_now)
        redraw_now = False


def calibrated(least: float, most: float, offset: int) -> dict:
    shift = round((least + most) / 2 - MIDDLE_TICK)
    if (shift + offset) % TICKS_PER_TURN == UNSTORABLE_OFFSET:
        shift += 1
    return {
        "homing_offset": shortest_way(shift + offset),
        "range_min": least - shift,
        "range_max": most - shift,
    }


def calibration_from_ends(tracks: dict[str, Track], stored: dict) -> dict:
    return {
        joint: {
            "id": stored[joint]["id"],
            "drive_mode": 0,
            **calibrated(tracks[joint].least, tracks[joint].most, stored[joint]["homing_offset"]),
        }
        for joint in MODEL_TURNS
    }


def joints_unlike_the_leaders(calibration: dict) -> list[str]:
    unlike = []
    for joint in MODEL_TURNS:
        leader, calibrated_joint = REFERENCE_CALIBRATION[joint], calibration[joint]
        shift = tick_shift(leader, calibrated_joint)
        end_differences = [(calibrated_joint[end] - leader[end] - shift) / TICKS_PER_DEGREE for end in ("range_min", "range_max")]
        if min(end_differences) > OTHER_PLACE_DEGREES or max(end_differences) < -OTHER_PLACE_DEGREES:
            unlike.append(joint)
    return unlike


def check_which_arm(arm: str, calibration: dict) -> None:
    unlike = joints_unlike_the_leaders(calibration)
    if arm == "leader" and unlike:
        names = ", ".join(JOINT_NAMES[joint] for joint in unlike)
        raise NotSaved(
            f"This does not look like the leader arm. These joints end elsewhere than the leader's: {names}."
            " Either it is the other arm, or a motor was taken off and put back."
        )
    if arm == "follower" and not unlike:
        raise NotSaved("This looks like the leader arm, not the follower: its joints end where the leader's do.")


def reaches_rest(calibration: dict) -> bool:
    calibration = calibration | {"wrist_roll": REFERENCE_CALIBRATION["wrist_roll"]}
    return at_rest(rest_pose(calibration), calibration)


def level_shift() -> float:
    for line in JOINT_MAP.read_text().splitlines():
        fields = line.split()
        if fields[:1] == ["wrist_roll"]:
            return (WRIST_ROLL_WHEN_LEVEL_DEGREES - float(fields[2])) / float(fields[1])
    raise NotSaved(f"There is no wrist_roll in {JOINT_MAP}.")


def calibrate_wrist_roll(bus, stored: dict) -> dict:
    print(
        "\nNow the turning wrist. Open the gripper about three fingers wide and point it to the front, a little down."
        "\nPut both fingertips on the table, side by side. Seen from the base, the moving finger is on the left."
    )
    ask("Hold it still and press Enter:")
    zero_tick = read_servos(bus)["wrist_roll"] - level_shift() * LEROBOT_TICKS_PER_TURN / 360
    joint = calibrated(zero_tick - MIDDLE_TICK, zero_tick + MIDDLE_TICK, stored["wrist_roll"]["homing_offset"])
    return {"id": stored["wrist_roll"]["id"], "drive_mode": 0, **joint, "range_min": 0, "range_max": LAST_TICK}


def write_servo(bus, joint: str, values: dict) -> None:
    registers = {
        "Operating_Mode": 0,
        "Homing_Offset": values["homing_offset"],
        "Min_Position_Limit": values["range_min"],
        "Max_Position_Limit": values["range_max"],
    }
    for register, value in registers.items():
        bus.write(register, joint, value, normalize=False, num_retry=PACKET_RETRIES)
    if any(bus.read(register, joint, normalize=False, num_retry=PACKET_RETRIES) != value for register, value in registers.items()):
        raise RuntimeError(f"{JOINT_NAMES[joint]} does not hold its new numbers")


def check_positions_shifted(before: dict[str, int], after: dict[str, int], stored: dict, calibration: dict) -> None:
    for joint in JOINTS:
        expected_shift = stored[joint]["homing_offset"] - calibration[joint]["homing_offset"]
        error = shortest_way(after[joint] - before[joint] - expected_shift)
        if abs(error) > OTHER_PLACE_DEGREES * TICKS_PER_DEGREE:
            raise RuntimeError(f"{JOINT_NAMES[joint]} is {abs(error) / TICKS_PER_DEGREE:.0f} degrees off with the new numbers, or it was moved meanwhile")


def back_up(file: pathlib.Path) -> pathlib.Path:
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


@contextlib.contextmanager
def signals_ignored():
    signals = (signal.SIGINT, signal.SIGHUP, signal.SIGTERM)
    old_handlers = {number: signal.signal(number, signal.SIG_IGN) for number in signals}
    try:
        yield
    finally:
        for number, handler in old_handlers.items():
            signal.signal(number, handler)


def restore_servos(bus, stored: dict) -> list[str]:
    not_restored = []
    for joint in JOINTS:
        try:
            write_servo(bus, joint, stored[joint])
        except Exception:
            not_restored.append(JOINT_NAMES[joint])
    return not_restored


@signals_ignored()
def save_calibration(bus, calibration: dict, stored: dict, file: pathlib.Path) -> pathlib.Path | None:
    try:
        file.parent.mkdir(parents=True, exist_ok=True)
        copy = back_up(file) if file.exists() else None
        bus.disable_torque(num_retry=PACKET_RETRIES)
        before = read_servos(bus)
        bus.configure_motors()
        for joint in JOINTS:
            write_servo(bus, joint, calibration[joint])
        check_positions_shifted(before, read_servos(bus), stored, calibration)
        unfinished = file.with_suffix(".unfinished")
        unfinished.write_text(json.dumps(calibration, indent=4))
        unfinished.replace(file)
        return copy
    except Exception as error:
        not_restored = restore_servos(bus, stored)
        if not_restored:
            raise NotSaved(
                f"Saving failed: {error}. These motors may not have their old calibration back: {', '.join(not_restored)}."
                " Check power and cables, then run this again before you use the arm."
            ) from error
        raise NotSaved(f"Saving failed: {error}. The motors have their old calibration back.") from error


def calibrate(bus) -> None:
    stored = stream_angles.read_stored_calibration(bus)
    saved = read_saved_calibrations()
    arm, known = identify_arm(stored, saved)
    if any(read_servos(bus, "Torque_Enable").values()):
        if ask("The motors are holding the arm. Hold it with your hand, then press Enter to switch them off. They stay off. To stop here instead, type n:"):
            raise NotSaved("Stopped. The motors still hold the arm.")
        bus.disable_torque(num_retry=PACKET_RETRIES)

    print(
        f"The motors of the {arm} arm are off. Move every joint by hand from one end to the other, in any order."
        f"\nThe turning wrist {'needs nothing' if known else 'comes last'}.\n"
    )
    goals, tracks, screen = degrees_to_turn(saved.get(arm)), {}, Screen()
    follow_joints(bus, goals, tracks, screen)
    if arm == "leader" and not reaches_rest(calibration_from_ends(tracks, stored)):
        follow_joints(bus, goals, tracks, screen, "The arm was not folded all the way down. Fold it once, shoulder back and elbow closed, then press Enter.")
    calibration = calibration_from_ends(tracks, stored)
    check_which_arm(arm, calibration)
    if arm == "leader" and not reaches_rest(calibration):
        raise NotSaved("The arm was not folded all the way down, but it has to go there to rest.")
    calibration["wrist_roll"] = stored["wrist_roll"] if known else calibrate_wrist_roll(bus, stored)
    calibration = {joint: calibration[joint] for joint in JOINTS}

    if ask(f"\nSave this for the {arm} arm? Keep it still, type y and press Enter:").strip() not in ("y", "yes"):
        raise NotSaved("Stopped.")
    copy = save_calibration(bus, calibration, stored, FILES[arm])
    print("Saved." + (f" The old calibration is kept as {copy.name}." if copy else ""))


def main() -> int:
    parser = argparse.ArgumentParser(description="Calibrate the SO-101 by moving its joints from end to end by hand.")
    parser.add_argument("--port", help="serial port of the arm (default: auto-detect)")
    args = parser.parse_args()
    try:
        bus = stream_angles.connect(args.port or stream_angles.find_port(), handshake=True)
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
