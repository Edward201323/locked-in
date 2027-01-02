#!/usr/bin/env python3

import contextlib
import io
import json
import math
import os
import pathlib
import random
import re
import sys
import tempfile
import time
import unittest.mock
import xml.etree.ElementTree as ET

from lerobot.motors import MotorCalibration
from lerobot.motors.encoding_utils import decode_sign_magnitude, encode_sign_magnitude
from lerobot.motors.feetech import FeetechMotorsBus
from lerobot.motors.feetech.tables import STS_SMS_SERIES_CONTROL_TABLE

HERE = pathlib.Path(__file__).resolve().parent
SIMULATOR = HERE.parent / "simulator"
sys.path[:0] = [str(HERE), str(SIMULATOR)]
import calibrate_leader  # noqa: E402
import check_fk  # noqa: E402
import stream_angles  # noqa: E402

REGISTERS = {address: name for name, (address, _) in STS_SMS_SERIES_CONTROL_TABLE.items()}
CALIBRATION_BEFORE = stream_angles.REFERENCE_CALIBRATION
COUNTS_PER_DEGREE = 4096 / 360
NINE_DEGREES_FURTHER = round(9 * COUNTS_PER_DEGREE)
FACTORY_SETTINGS = {
    joint: {**CALIBRATION_BEFORE[joint], "homing_offset": 0, "range_min": 0, "range_max": 4095}
    for joint in stream_angles.JOINTS
}
GRIPPER_LEVEL_AT = (
    CALIBRATION_BEFORE["wrist_roll"]["homing_offset"]
    + 2047.5
    + (calibrate_leader.WRIST_ROLL_WHEN_LEVEL_DEGREES - 15) * 4095 / 360
    + 7 * COUNTS_PER_DEGREE
)
failures = 0


def check(what: str, ok: bool, seen="") -> None:
    global failures
    failures += not ok
    seen = " | ".join(str(seen).strip().split("\n"))
    print(f"{'ok  ' if ok else 'FAIL'}  {what}" + (f": {seen}" if seen != "" else ""))


def ends_of_leader() -> dict[str, list[int]]:
    ends = {
        j: [CALIBRATION_BEFORE[j]["homing_offset"] + CALIBRATION_BEFORE[j][end] for end in ("range_min", "range_max")]
        for j in calibrate_leader.MODEL_TURNS
    }
    ends["shoulder_lift"][1] += NINE_DEGREES_FURTHER
    return ends


def ends_of_follower() -> dict[str, list[int]]:
    return {
        j: [low + away, high + away]
        for away, (j, (low, high)) in zip((700, -1300, 1900, 500, -900), ends_of_leader().items())
    }


class PretendArm:
    def __init__(self, stored: dict, ends: dict[str, list[int]], torque: int = 0) -> None:
        self.ends = ends
        self.counts_without_jump = {
            joint: sum(ends[joint]) / 2 if joint in ends else GRIPPER_LEVEL_AT + 300
            for joint in stream_angles.JOINTS
        }
        self.registers = {number: {"Torque_Enable": torque, "Operating_Mode": 0, "Phase": 0} for number in range(1, 7)}
        for joint in stored.values():
            self.registers[joint["id"]] |= {
                "Homing_Offset": encode_sign_magnitude(joint["homing_offset"], 11),
                "Min_Position_Limit": joint["range_min"],
                "Max_Position_Limit": joint["range_max"],
            }
        self.written, self.fail_at, self.wrong_way = [], None, False
        self.silent_until = 0

    def tell(self, address: int, number: int) -> int:
        name = REGISTERS[address]
        if name != "Present_Position":
            return self.registers[number].get(name, 0)
        offset = decode_sign_magnitude(self.registers[number]["Homing_Offset"], 11)
        return round(
            self.counts_without_jump[stream_angles.JOINTS[number - 1]]
            + (offset if self.wrong_way else -offset)
        ) % 4096

    def take(self, address: int, number: int, value: int) -> None:
        self.written.append((REGISTERS[address], number, value))
        if self.fail_at is not None and len(self.written) == self.fail_at:
            raise ConnectionError("There is no status packet!")
        self.registers[number][REGISTERS[address]] = value

    def holds(self) -> dict:
        return {number: dict(registers) for number, registers in self.registers.items()}


PRETEND_ARM = None


def pretend(name: str):
    def sync_read(bus, address, length, numbers, **more):
        if time.perf_counter() < PRETEND_ARM.silent_until:
            raise ConnectionError("There is no status packet!")
        return {number: PRETEND_ARM.tell(address, number) for number in numbers}, 0

    def connect(bus, handshake=True):
        bus.port_handler.is_open = True

    def disconnect(bus, disable_torque=True):
        if disable_torque:
            bus.disable_torque()
        bus.port_handler.is_open = False

    return {
        "_sync_read": sync_read,
        "_read": lambda bus, address, length, number, **more: (PRETEND_ARM.tell(address, number), 0, 0),
        "_write": lambda bus, address, length, number, value, **more: PRETEND_ARM.take(address, number, value),
        "connect": connect,
        "disconnect": disconnect,
    }[name]


for method in ("_sync_read", "_read", "_write", "connect", "disconnect"):
    setattr(FeetechMotorsBus, method, pretend(method))
stream_angles.find_port = lambda: "pretend arm"


class Hand:
    COUNTS_PER_READING = 400

    def __init__(self, steps: list) -> None:
        self.steps = list(steps)

    def move(self, joint: str, to: float, fastest: float) -> bool:
        if joint in PRETEND_ARM.ends:
            to = min(max(to, PRETEND_ARM.ends[joint][0]), PRETEND_ARM.ends[joint][1])
        PRETEND_ARM.counts_without_jump[joint] += min(
            max(to - PRETEND_ARM.counts_without_jump[joint], -fastest),
            fastest,
        )
        return PRETEND_ARM.counts_without_jump[joint] == to

    def typed(self, seconds=0):
        while self.steps:
            step = self.steps[0]
            if isinstance(step, tuple):
                if self.move(*step, self.COUNTS_PER_READING if seconds == 0 else math.inf):
                    self.steps.pop(0)
                if seconds == 0:
                    return None
                continue
            self.steps.pop(0)
            if isinstance(step, str):
                return step
            step()
            if seconds == 0:
                return None
        raise AssertionError("the hand has nothing left to do, but the program waits for it")


class Terminal(io.StringIO):
    COLUMNS = 80

    def __init__(self) -> None:
        super().__init__()
        self.rows, self.row, self.column = [""], 0, 0
        self.kept = (0, 0)

    def isatty(self) -> bool:
        return True

    def write(self, text: str) -> int:
        for part in re.findall(r"\033\[\d*[A-Z]|\033[78]|.", text, re.DOTALL):
            if part == "\n":
                self.row, self.column = self.row + 1, 0
            elif part == "\r":
                self.column = 0
            elif part == "\0337":
                self.kept = self.row, self.column
            elif part == "\0338":
                self.row, self.column = self.kept
            elif part == "\033[K":
                self.rows[self.row] = self.rows[self.row][: self.column]
            elif part == "\033[J":
                self.rows[self.row :] = [self.rows[self.row][: self.column]]
            elif part.startswith("\033") and part.endswith("A"):
                self.row = max(self.row - int(part[2:-1]), 0)
            elif part.startswith("\033"):
                raise AssertionError(f"this terminal does not know {part!r}")
            else:
                if self.column == self.COLUMNS:
                    self.row, self.column = self.row + 1, 0
                self.rows += [""] * (self.row + 1 - len(self.rows))
                row = self.rows[self.row].ljust(self.column)
                self.rows[self.row] = row[: self.column] + part + row[self.column + 1 :]
                self.column += 1
            self.rows += [""] * (self.row + 1 - len(self.rows))
        return super().write(text)

    def seen(self) -> str:
        return " ".join(" ".join(self.rows).split())


def move_to_both_ends(joints=tuple(calibrate_leader.MODEL_TURNS)) -> list:
    return [(joint, end) for joint in joints for end in (-math.inf, math.inf)]


def moves_to_level_pose(ends: dict[str, list[int]]) -> list:
    low, high = ends["gripper"]
    return [
        ("gripper", low + 0.25 * (high - low)),
        ("shoulder_lift", sum(ends["shoulder_lift"]) / 2 + 45 * COUNTS_PER_DEGREE),
        ("elbow_flex", sum(ends["elbow_flex"]) / 2 - 60 * COUNTS_PER_DEGREE),
        ("wrist_flex", sum(ends["wrist_flex"]) / 2 + 55 * COUNTS_PER_DEGREE),
        ("wrist_roll", GRIPPER_LEVEL_AT),
    ]


def calibrate(stored: dict, ends: dict, steps: list, files: dict[str, dict], torque: int = 0, prepare=None, said=None):
    global PRETEND_ARM
    PRETEND_ARM = PretendArm(stored, ends, torque)
    before = PRETEND_ARM.holds()
    if prepare:
        prepare(PRETEND_ARM)
    with tempfile.TemporaryDirectory() as folder:
        calibrate_leader.FILES = {
            arm: pathlib.Path(folder) / arm / f"my_{arm}_arm.json"
            for arm in ("leader", "follower")
        }
        for arm, calibration in files.items():
            calibrate_leader.FILES[arm].parent.mkdir()
            calibrate_leader.FILES[arm].write_text(
                calibration
                if isinstance(calibration, str)
                else json.dumps(calibration, indent=4)
            )
            fifth_of_december = time.mktime((2026, 12, 5, 18, 35, 12, 0, 0, -1))
            os.utime(calibrate_leader.FILES[arm], (fifth_of_december, fifth_of_december))
        said, hand = said or io.StringIO(), Hand(steps)

        def typed(seconds=0):
            line = hand.typed(seconds)
            if line is not None and said.isatty():
                said.write(line + "\n")
            return line

        size = os.terminal_size((Terminal.COLUMNS, 24))
        with (
            unittest.mock.patch.object(calibrate_leader, "typed", typed),
            unittest.mock.patch.object(calibrate_leader, "SHOW_SECONDS", 0),
            unittest.mock.patch("shutil.get_terminal_size", lambda *_: size),
            contextlib.redirect_stdout(said),
        ):
            code = calibrate_leader.main()
        after = {
            str(path.relative_to(folder)): path.read_text()
            for path in sorted(pathlib.Path(folder).rglob("*.json"))
        }
        assert not list(pathlib.Path(folder).rglob("*.unfinished")), "left half a file behind"
    return code, said.getvalue(), PRETEND_ARM, before, after


def ends_in_motor_counts(calibration: dict) -> dict[str, list[int]]:
    return {
        j: [calibration[j]["homing_offset"] + calibration[j][end] for end in ("range_min", "range_max")]
        for j in calibrate_leader.MODEL_TURNS
    }


def has_ends(calibration: dict, ends: dict[str, list[int]]) -> bool:
    found = ends_in_motor_counts(calibration)
    return all((a - b) % 4096 in (0, 1, 4095) for j in ends for a, b in zip(found[j], ends[j]))


def sent_to_simulator(calibration: dict, at: dict[str, float]) -> list[float]:
    global PRETEND_ARM
    PRETEND_ARM = PretendArm(calibration, ends_of_leader())
    PRETEND_ARM.counts_without_jump = dict(at)
    with tempfile.TemporaryDirectory() as folder:
        stream_angles.CALIBRATION_FILE = pathlib.Path(folder) / "my_leader_arm.json"
        stream_angles.CALIBRATION_FILE.write_text(json.dumps(calibration))
        bus, _ = stream_angles.open_bus("pretend arm")
    reading = bus.sync_read("Present_Position")
    return [reading[joint] for joint in stream_angles.JOINTS]


def open_arm(stored: dict, file: dict, drive: bool):
    global PRETEND_ARM
    PRETEND_ARM = PretendArm(stored, ends_of_leader())
    with tempfile.TemporaryDirectory() as folder:
        stream_angles.CALIBRATION_FILE = pathlib.Path(folder) / "my_leader_arm.json"
        stream_angles.CALIBRATION_FILE.write_text(json.dumps(file))
        try:
            stream_angles.open_bus("pretend arm", handshake=drive)
            return True, "", PRETEND_ARM.written
        except SystemExit as stop:
            return False, str(stop.code), PRETEND_ARM.written


def press_ctrl_c():
    raise KeyboardInterrupt


def stop_short_of_folded(ends: dict[str, list[int]], by: float) -> list:
    return [("shoulder_lift", ends["shoulder_lift"][0] + by * COUNTS_PER_DEGREE), ("shoulder_lift", math.inf)]


def check_the_leader(ends, whole):
    code, said, arm, before, files = calibrate(CALIBRATION_BEFORE, ends, whole, {"leader": CALIBRATION_BEFORE})
    new = json.loads(files["leader/my_leader_arm.json"])
    check(
        "the leader is known by what its motors hold, and nothing is asked but to save",
        code == 0 and "Save this for the leader arm?" in said and "Which arm" not in said and "table" not in said,
        said if code else "",
    )
    check(
        "the file has every joint's true ends, also the shoulder's better one",
        has_ends(new, ends),
        ends_in_motor_counts(new),
    )
    check(
        "... in LeRobot's format",
        (
            all(
                MotorCalibration(**new[j]) and all(type(v) is int for v in new[j].values())
                for j in stream_angles.JOINTS
            )
            and list(new) == list(stream_angles.JOINTS)
            and files["leader/my_leader_arm.json"] == json.dumps(new, indent=4)
        ),
    )
    bus = stream_angles.connect("pretend arm", True, new)
    bus.calibration = {joint: MotorCalibration(**new[joint]) for joint in stream_angles.JOINTS}
    check("LeRobot itself finds the arm calibrated: the motors hold what the file says", bus.is_calibrated)
    check("the turning wrist stays as it was", new["wrist_roll"] == CALIBRATION_BEFORE["wrist_roll"])
    check(
        "the old file is kept with its date",
        json.loads(files["leader/my_leader_arm-2026-12-05.json"]) == CALIBRATION_BEFORE and len(files) == 2,
        list(files),
    )
    check(
        "the motors are off",
        (
            all(registers["Torque_Enable"] == 0 for registers in arm.registers.values())
            and not any(
                name in ("Goal_Position", "Goal_Velocity") or name == "Torque_Enable" and value
                for name, _, value in arm.written
            )
        ),
    )
    check(
        "it shows each joint's min, max and how far it turned",
        all(word in said for word in ("min", "max", "turned", "Shoulder", "done")),
    )
    return new


def check_that_the_same_numbers_are_sent(ends, new):
    spin = random.Random(5)
    apart = []
    for _ in range(200):
        at = {
            j: spin.uniform(
                *ends_in_motor_counts(CALIBRATION_BEFORE)[j]
            ) if j in ends else GRIPPER_LEVEL_AT + spin.uniform(-900, 900)
            for j in stream_angles.JOINTS
        }
        apart += [abs(a - b) for a, b in zip(sent_to_simulator(CALIBRATION_BEFORE, at), sent_to_simulator(new, at))]
    check(
        "the same pose of the arm is sent as the same numbers as before",
        max(apart) < 0.05,
        f"at most {max(apart):.4f} apart",
    )
    return spin


def check_against_the_model():
    links = check_fk.link_poses([0, 10, 20, -10, calibrate_leader.level_shift(), 0.25])
    side, hinge = links["gripper_link"][:3, 0], links["moving_jaw_so101_v1_link"][:3, 2]
    check(
        "held level, the model's moving finger opens level with the table",
        abs(side[2]) < 0.002 and abs(side @ hinge) < 1e-6,
        f"{math.degrees(math.asin(side[2])):.3f} degrees off",
    )
    check("... and to the left, seen from the base", side[1] > 0.99)
    urdf = {
        j.get("name"): j.find("limit")
        for j in ET.parse(SIMULATOR / "model" / "so101_new_calib.urdf").getroot().iter("joint")
        if j.find("limit") is not None
    }
    turns = {
        j: math.degrees(float(urdf[j].get("upper")) - float(urdf[j].get("lower")))
        for j in calibrate_leader.MODEL_TURNS
    }
    check(
        "the joints are to turn as far as the model's do",
        all(abs(turns[j] - calibrate_leader.MODEL_TURNS[j]) < 0.5 for j in turns),
        turns,
    )


def check_an_arm_with_factory_settings(ends, leveled):
    code, said, arm, _, files = calibrate(FACTORY_SETTINGS, ends, ["x", " l", *leveled], {})
    fresh = json.loads(files["leader/my_leader_arm.json"])
    jumps = [j for j in ends if ends[j][0] // 4096 != ends[j][1] // 4096]
    check(
        "joints are followed across the jump from 4095 to 0",
        code == 0 and jumps and has_ends(fresh, ends),
        f"{jumps} cross it",
    )
    check(
        "motors that hold no known calibration: it asks which arm it is, until it is told",
        said.count("Which arm is this?") == 2,
    )
    check(
        "... and the gripper is held level once, which is then sent as what the model needs for level",
        (
            said.count("table") == 1
            and (fresh["wrist_roll"]["range_min"], fresh["wrist_roll"]["range_max"]) == (0, 4095)
            and abs(sent_to_simulator(fresh, arm.counts_without_jump)[4] - calibrate_leader.level_shift()) < 0.1
        ),
    )


def check_that_no_joint_counts_over_the_jump(spin):
    wrong = []
    for _ in range(3000):
        low, offset = spin.randrange(4096), spin.randrange(-2047, 2048)
        turned = spin.randrange(500, 2600)
        track = calibrate_leader.Track((low - offset) % 4096)
        for step in [*range(0, turned, 300), turned]:
            track.see((low + step - offset) % 4096)
        found = calibrate_leader.calibrated(track.least, track.most, offset)
        counts = [(low + step - found["homing_offset"]) % 4096 for step in (0, turned)]
        is_as_calibrated = counts == [found["range_min"], found["range_max"]]
        offset_fits_register = abs(found["homing_offset"]) <= 2047
        stays_clear_of_jump = 0 < counts[0] < counts[1] < 4095
        if not (is_as_calibrated and offset_fits_register and stays_clear_of_jump):
            wrong.append((low, offset, turned, found))
    check(
        "3000 joints that begin anywhere: the servo counts from min to max and never over the jump",
        not wrong,
        wrong[:2],
    )


def check_joints_that_stop_short(ends, whole):
    short = [
        ("shoulder_lift", ends["shoulder_lift"][0]),
        ("shoulder_lift", ends["shoulder_lift"][0] + 185 * COUNTS_PER_DEGREE),
    ]
    others = move_to_both_ends([j for j in ends if j != "shoulder_lift"])
    code, said, _, _, files = calibrate(
        CALIBRATION_BEFORE,
        ends,
        [*others, *short, "", ("shoulder_lift", math.inf), "", "y"],
        {"leader": CALIBRATION_BEFORE},
    )
    check(
        "a joint that stops short is named, and can go on",
        (
            code == 0
            and "Stopped short: Shoulder." in said
            and has_ends(json.loads(files["leader/my_leader_arm.json"]), ends)
        ),
    )
    code, said, _, _, files = calibrate(
        CALIBRATION_BEFORE,
        ends,
        [*others, *short, "", "", "y"],
        {"leader": CALIBRATION_BEFORE},
    )
    turned = ends_in_motor_counts(json.loads(files["leader/my_leader_arm.json"]))["shoulder_lift"]
    check(
        "... or be taken as it is with a second Enter",
        code == 0 and abs(turned[1] - turned[0] - 185 * COUNTS_PER_DEGREE) < 2 and "15 to go" in said,
        turned,
    )
    code, said, _, _, files = calibrate(CALIBRATION_BEFORE, ends, [
        *others, "", "", *move_to_both_ends(["shoulder_lift"]), *whole[len(move_to_both_ends()):],
    ], {"leader": CALIBRATION_BEFORE})
    check(
        "one that was not moved is not taken, however often",
        (
            code == 0
            and said.count("Not moved far enough yet: Shoulder.") == 2
            and has_ends(json.loads(files["leader/my_leader_arm.json"]), ends)
        ),
    )
    return others, short


def check_readings_that_are_lost_or_wrong(ends, whole, leveled):
    def silence():
        PRETEND_ARM.silent_until = time.perf_counter() + calibrate_leader.UNSEEN_SECONDS + 0.2

    code, said, _, _, files = calibrate(
        CALIBRATION_BEFORE,
        ends,
        [*move_to_both_ends(), silence, "", *whole],
        {"leader": CALIBRATION_BEFORE},
    )
    check(
        "if the arm does not answer for a while, all joints start over",
        code == 0 and said.count("Not moved far enough yet: Base, Shoulder, Elbow, Wrist up and down, Gripper.") == 1,
        said[-300:] if code else "",
    )

    def jump():
        PRETEND_ARM.counts_without_jump["shoulder_pan"] -= 1200

    def misread():
        right = PRETEND_ARM.tell

        def wrong_once(address, number):
            told = right(address, number)
            if number != 1 or REGISTERS[address] != "Present_Position":
                return told
            PRETEND_ARM.tell = right
            PRETEND_ARM.counts_without_jump["shoulder_pan"] += 20
            return (told + 1033) % 4096

        PRETEND_ARM.tell = wrong_once

    near_the_end = [("shoulder_pan", ends["shoulder_pan"][1] - 700), misread, lambda: None]
    code, said, _, _, files = calibrate(
        CALIBRATION_BEFORE,
        ends,
        [*near_the_end, *whole],
        {"leader": CALIBRATION_BEFORE},
    )
    check(
        "a position that was read wrong once is not taken for a joint's end",
        code == 0 and has_ends(json.loads(files["leader/my_leader_arm.json"]), ends),
        said[-300:] if code else "",
    )
    code, said, _, _, files = calibrate(
        CALIBRATION_BEFORE,
        ends,
        [*move_to_both_ends(), jump, "", *whole],
        {"leader": CALIBRATION_BEFORE},
    )
    check(
        "a joint that is more than 90 degrees away at the next reading could have gone either way: all start over",
        (
            code == 0
            and said.count("Not moved far enough yet: Base, Shoulder, Elbow, Wrist up and down, Gripper.") == 1
            and has_ends(json.loads(files["leader/my_leader_arm.json"]), ends)
        ),
        said[-300:] if code else "",
    )
    code, said, _, _, files = calibrate(FACTORY_SETTINGS, ends, ["l", *leveled], {"leader": FACTORY_SETTINGS})
    check(
        "a file with the motors' factory settings makes no known arm: it is asked which it is, and the gripper is "
        "held level",
        (
            code == 0
            and said.count("Which arm is this?") == 1
            and said.count("table") == 1
            and has_ends(json.loads(files["leader/my_leader_arm.json"]), ends)
        ),
        said[-300:] if code else "",
    )


def check_a_range_without_the_rest_pose(ends, others):
    code, said, _, _, files = calibrate(CALIBRATION_BEFORE, ends, [
        *others, *stop_short_of_folded(ends, 12), "", "", ("shoulder_lift", -math.inf), "", "y",
    ], {"leader": CALIBRATION_BEFORE})
    check(
        "a range without the rest pose is not taken",
        code == 0 and has_ends(json.loads(files["leader/my_leader_arm.json"]), ends),
        said[-400:] if code else "",
    )
    code, said, arm, _, files = calibrate(
        CALIBRATION_BEFORE,
        ends,
        [*others, *stop_short_of_folded(ends, 7), "", "", "", "", "y"],
        {"leader": CALIBRATION_BEFORE},
    )
    check(
        "... however often one presses Enter",
        code == 1 and "folded all the way down, but it has to go there" in said and not arm.written,
        said.strip().split("\n")[-1],
    )


def check_the_table_in_a_terminal(ends, short, others):
    screen, views = Terminal(), []

    def view():
        views.append(screen.seen())

    wait = lambda: None
    slowly = [lambda: screen.write("a"), wait, lambda: screen.write("b"), wait]
    barely = ("wrist_flex", ends["wrist_flex"][0] + 60 * COUNTS_PER_DEGREE)
    but_two = move_to_both_ends([j for j in ends if j not in ("shoulder_lift", "wrist_flex")])
    steps = [
        *but_two,
        *short,
        *slowly,
        view,
        barely,
        "",
        wait,
        view,
        *move_to_both_ends(["wrist_flex"]),
        wait,
        view,
        "",
        wait,
        view,
        ("shoulder_lift", math.inf),
        wait,
        view,
        "",
        view,
        "y",
    ]
    code, _, _, _, files = calibrate(CALIBRATION_BEFORE, ends, steps, {"leader": CALIBRATION_BEFORE}, said=screen)
    slow, blamed, moved, stopped, done, _ = views
    check(
        "in a terminal the table stays one table, also under a line too long for a row",
        code == 0 and all(seen.count("Joint min max") == 1 for seen in [*views, screen.seen()]),
        [seen.count("Joint min max") for seen in views],
    )
    check(
        "... what is typed slowly under it stays to be seen",
        slow.endswith("Press Enter when every joint is done. ab"),
        slow[-60:],
    )
    check(
        "... a joint is blamed until it is done, and no longer",
        (
            "Not moved far enough yet: Wrist up and down." in blamed
            and "Not moved" not in moved
            and "Press Enter when every joint is done." in moved
        ),
        moved[-120:],
    )
    check(
        "... then the one that is still short, until it is done",
        (
            stopped.endswith("Stopped short: Shoulder. Move further, or press Enter again to take it as it is.")
            and done.endswith("Every joint is done. Press Enter.")
        ),
        done[-120:],
    )
    check(
        "... and the last question stands under the table alone",
        re.search(r"Gripper [-\d ]+ done Save this for the leader arm\?", screen.seen()) is not None,
        screen.seen()[-160:],
    )

    screen, views = Terminal(), []
    steps = [
        *others,
        *stop_short_of_folded(ends, 7),
        "",
        wait,
        view,
        "",
        wait,
        view,
        ("shoulder_lift", -math.inf),
        wait,
        view,
        "",
        "y",
    ]
    code, _, _, _, files = calibrate(CALIBRATION_BEFORE, ends, steps, {"leader": CALIBRATION_BEFORE}, said=screen)
    check(
        "an arm that is taken short but was not folded all the way is asked to be, until it is",
        (
            code == 0
            and "Stopped short: Shoulder." in views[0]
            and "Fold it once" in views[1]
            and "Stopped short" not in views[1]
            and all(seen.count("Joint min max") == 1 for seen in views)
            and views[2].endswith("Every joint is done. Press Enter.")
        ),
        [seen[-90:] for seen in views],
    )


def check_an_end_three_degrees_early(ends):
    nearly = [("elbow_flex", -math.inf), ("elbow_flex", ends["elbow_flex"][1] - 3 * COUNTS_PER_DEGREE)]
    code, said, _, _, _ = calibrate(CALIBRATION_BEFORE, ends, [
        *move_to_both_ends([j for j in ends if j != "elbow_flex"]), *nearly, "", "y",
    ], {"leader": CALIBRATION_BEFORE})
    check(
        "... but one that ends 3 degrees earlier than last time is",
        code == 0 and "folded" not in said,
        said[-300:] if code else "",
    )


def check_old_files_that_are_spoiled(ends, leveled):
    for what, text in (
        ("cut off", json.dumps(CALIBRATION_BEFORE)[:200]),
        ("empty", ""),
        (
            "without the elbow",
            json.dumps({j: CALIBRATION_BEFORE[j] for j in stream_angles.JOINTS if j != "elbow_flex"}),
        ),
    ):
        code, said, _, _, files = calibrate(CALIBRATION_BEFORE, ends, ["l", *leveled], {"leader": text})
        check(
            f"an old file that is {what} stops nothing, and is kept",
            (
                code == 0
                and has_ends(json.loads(files["leader/my_leader_arm.json"]), ends)
                and files["leader/my_leader_arm-2026-12-05.json"] == text
            ),
            said[-300:] if code else "",
        )


def check_stopping_before_the_end(others, ends):
    for what, steps in (
        ("Ctrl-C while the joints are moved", [*others, press_ctrl_c]),
        ("Ctrl-C at the last question", [*move_to_both_ends(), "", press_ctrl_c]),
        ("anything but y at the last question", [*move_to_both_ends(), "", ""]),
    ):
        code, said, arm, before, files = calibrate(CALIBRATION_BEFORE, ends, steps, {"leader": CALIBRATION_BEFORE})
        check(
            f"{what}: nothing is written, the arm and the file are as before",
            (
                code == 1
                and not arm.written
                and arm.holds() == before
                and list(files) == ["leader/my_leader_arm.json"]
                and json.loads(files["leader/my_leader_arm.json"]) == CALIBRATION_BEFORE
                and "Nothing was saved" in said
            ),
            said.strip().split("\n")[-1],
        )


def check_the_follower(ends, whole):
    others_ends = ends_of_follower()
    code, said, arm, before, files = calibrate(
        FACTORY_SETTINGS,
        others_ends,
        ["l", *move_to_both_ends(), "", "y"],
        {"leader": CALIBRATION_BEFORE},
    )
    check(
        "the follower, said to be the leader: its joints say otherwise, and nothing is written",
        (
            code == 1
            and "does not look like the leader" in said
            and not arm.written
            and json.loads(files["leader/my_leader_arm.json"]) == CALIBRATION_BEFORE
        ),
        said.strip().split("\n")[-1],
    )
    code, said, arm, before, files = calibrate(
        FACTORY_SETTINGS,
        ends,
        ["f", *move_to_both_ends(), "", "y"],
        {"leader": CALIBRATION_BEFORE},
    )
    check(
        "the leader, said to be the follower: the same",
        code == 1 and "looks like the leader" in said and not arm.written and len(files) == 1,
        said.strip().split("\n")[-1],
    )
    code, said, arm, before, files = calibrate(FACTORY_SETTINGS, others_ends, [
        "f", *move_to_both_ends(), "", *moves_to_level_pose(others_ends), "", "y",
    ], {"leader": CALIBRATION_BEFORE})
    follower = json.loads(files.get("follower/my_follower_arm.json", "{}"))
    check(
        "the follower gets a file of its own, and the leader's stays",
        (
            code == 0
            and has_ends(follower, others_ends)
            and json.loads(files["leader/my_leader_arm.json"]) == CALIBRATION_BEFORE
            and len(files) == 2
        ),
        list(files),
    )
    code, said, arm, before, files = calibrate(
        follower,
        others_ends,
        whole,
        {"leader": CALIBRATION_BEFORE, "follower": follower},
    )
    check(
        "next time it is known",
        (
            code == 0
            and "Save this for the follower arm?" in said
            and "Which arm" not in said
            and json.loads(files["leader/my_leader_arm.json"]) == CALIBRATION_BEFORE
        ),
    )
    return follower


def check_servos_that_fail_at_a_write(ends, whole, leveled):
    writes = len(calibrate(CALIBRATION_BEFORE, ends, whole, {"leader": CALIBRATION_BEFORE})[2].written)
    kept = ("Homing_Offset", "Min_Position_Limit", "Max_Position_Limit", "Operating_Mode", "Torque_Enable")
    spoiled = []
    for fail_at in range(1, writes + 1):
        code, said, arm, before, files = calibrate(
            CALIBRATION_BEFORE,
            ends,
            whole,
            {"leader": CALIBRATION_BEFORE},
            prepare=lambda arm: setattr(arm, "fail_at", fail_at),
        )
        same = all(arm.registers[n][name] == before[n][name] for n in before for name in kept)
        if code != 1 or not same or json.loads(
            files["leader/my_leader_arm.json"]
        ) != CALIBRATION_BEFORE or "The motors have their old calibration back" not in said:
            spoiled.append((fail_at, code, same, said.strip().split("\n")[-1]))
    check(
        f"a servo that does not answer at any one of the {writes} writes: all get their old values back, and the "
        "file stays",
        not spoiled,
        spoiled[:2],
    )
    code, said, arm, before, files = calibrate(
        FACTORY_SETTINGS,
        ends,
        ["l", *leveled],
        {"leader": CALIBRATION_BEFORE},
        prepare=lambda arm: setattr(arm, "wrong_way", True),
    )
    check(
        "servos that count otherwise than expected with the new numbers get their old ones back",
        (
            code == 1
            and "degrees off with the new numbers" in said
            and "The motors have their old calibration back" in said
            and all(arm.registers[n][name] == before[n][name] for n in before for name in kept)
            and json.loads(files["leader/my_leader_arm.json"]) == CALIBRATION_BEFORE
        ),
        said.strip().split("\n")[-1],
    )


def check_motors_that_hold_the_arm(ends, whole, others):
    asked = []

    def look():
        asked.append(
            (list(PRETEND_ARM.written), [registers["Torque_Enable"] for registers in PRETEND_ARM.registers.values()])
        )

    code, said, arm, before, files = calibrate(
        CALIBRATION_BEFORE,
        ends,
        [look, "", look, *whole],
        {"leader": CALIBRATION_BEFORE},
        torque=1,
    )
    check(
        "motors that hold the arm still hold it while the warning waits for Enter, and are switched off right after it",
        (
            code == 0
            and "Hold it with your hand" in said
            and asked[0] == ([], [1] * 6)
            and asked[1][1] == [0] * 6
            and {name for name, _, _ in asked[1][0]} == {"Torque_Enable", "Lock"}
            and asked[1][0][0][0] == "Torque_Enable"
        ),
        asked,
    )
    code, said, arm, before, files = calibrate(
        CALIBRATION_BEFORE,
        ends,
        [press_ctrl_c],
        {"leader": CALIBRATION_BEFORE},
        torque=1,
    )
    check(
        "Ctrl-C at that warning: the motors go on holding the arm",
        (
            code == 1
            and "Hold it with your hand" in said
            and not arm.written
            and arm.holds() == before
            and all(registers["Torque_Enable"] == 1 for registers in arm.registers.values())
        ),
        said.strip().split("\n")[-1],
    )

    for what, answer in (("n", "n"), ("y", "y"), ("a space", " "), ("a tab", "\t")):
        code, said, arm, before, files = calibrate(
            CALIBRATION_BEFORE,
            ends,
            [answer],
            {"leader": CALIBRATION_BEFORE},
            torque=1,
        )
        check(
            f"{what} at that warning lets nothing go, and says so",
            (
                code == 1
                and said.endswith("\nStopped. The motors still hold the arm. Nothing was saved.\n")
                and not arm.written
                and arm.holds() == before
            ),
            said.strip().split("\n")[-1],
        )
    keys = {b"\n": "", b" \n": " ", b"\t\n": "\t", b" ": " ", b"N\n": "n"}
    told = {}
    for pressed in keys:
        out, into = os.pipe()
        os.write(into, pressed)
        os.close(into)
        with os.fdopen(out) as pipe, unittest.mock.patch.object(sys, "stdin", pipe):
            told[pressed] = calibrate_leader.typed(None)
    check("only Enter alone is read as an empty answer", told == keys, told)
    code, said, arm, before, files = calibrate(
        CALIBRATION_BEFORE,
        ends,
        ["", *others, press_ctrl_c],
        {"leader": CALIBRATION_BEFORE},
        torque=1,
    )
    check(
        "Ctrl-C after it: the motors are off, and nothing says that the arm is as before",
        (
            code == 1
            and all(registers["Torque_Enable"] == 0 for registers in arm.registers.values())
            and "They stay off." in said
            and said.endswith("\nStopped. Nothing was saved: the calibration is as it was.\n")
            and json.loads(files["leader/my_leader_arm.json"]) == CALIBRATION_BEFORE
        ),
        said.strip().split("\n")[-1],
    )


def check_which_arm_may_be_driven(follower):
    works, said, written = open_arm(CALIBRATION_BEFORE, CALIBRATION_BEFORE, drive=True)
    check("the calibrated arm may be driven", works and not written, said)
    works, said, written = open_arm(follower, CALIBRATION_BEFORE, drive=True)
    check(
        "another arm is not, and one sentence says why",
        not works and not written and said.count(".") == 2 and "The arm was not moved" in said,
        said,
    )
    works, said, written = open_arm(FACTORY_SETTINGS, FACTORY_SETTINGS, drive=True)
    check(
        "nor one with factory settings, even if the file has them too",
        not works and not written and "never calibrated" in said,
        said,
    )
    for register in ("homing_offset", "range_min", "range_max"):
        works, _, _ = open_arm({
            **CALIBRATION_BEFORE,
            "elbow_flex": {
                **CALIBRATION_BEFORE["elbow_flex"],
                register: CALIBRATION_BEFORE["elbow_flex"][register] + 1,
            },
        }, CALIBRATION_BEFORE, drive=True)
        check(f"... nor one with a single other {register}", not works)
    works, said, written = open_arm(follower, CALIBRATION_BEFORE, drive=False)
    check("reading an arm writes nothing to it", works and not written)


def main() -> int:
    ends = ends_of_leader()
    whole = [*move_to_both_ends(), "", "y"]
    leveled = [*move_to_both_ends(), "", *moves_to_level_pose(ends), "", "y "]

    new = check_the_leader(ends, whole)
    spin = check_that_the_same_numbers_are_sent(ends, new)
    check_against_the_model()
    check_an_arm_with_factory_settings(ends, leveled)
    check_that_no_joint_counts_over_the_jump(spin)
    others, short = check_joints_that_stop_short(ends, whole)
    check_readings_that_are_lost_or_wrong(ends, whole, leveled)
    check_a_range_without_the_rest_pose(ends, others)
    check_the_table_in_a_terminal(ends, short, others)
    check_an_end_three_degrees_early(ends)
    check_old_files_that_are_spoiled(ends, leveled)
    check_stopping_before_the_end(others, ends)
    follower = check_the_follower(ends, whole)
    check_servos_that_fail_at_a_write(ends, whole, leveled)
    check_motors_that_hold_the_arm(ends, whole, others)
    check_which_arm_may_be_driven(follower)
    if failures:
        print(f"\n{failures} checks FAILED.")
        return 1
    print("\nAll calibration checks passed.")
    return 0


if __name__ == "__main__":
    with unittest.mock.patch.object(stream_angles, "watched", lambda bus, _: bus):
        sys.exit(main())
