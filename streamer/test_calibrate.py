#!/usr/bin/env python3
"""Check calibrate_leader.py, and that an arm is only driven with its own calibration. No arm needed; takes a few seconds.

    python streamer/test_calibrate.py

LeRobot's own code talks to six pretend servos here, register by register. A
pretend hand moves the joints, stops where they end, and types the answers.
"""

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
import calibrate_leader as C  # noqa: E402
import check_fk  # noqa: E402
import stream_angles as S  # noqa: E402

REGISTERS = {address: name for name, (address, _) in STS_SMS_SERIES_CONTROL_TABLE.items()}
OLD = S.MEASURED_WITH
DEGREE = 4096 / 360
MORE = round(9 * DEGREE)
FRESH = {joint: {**OLD[joint], "homing_offset": 0, "range_min": 0, "range_max": 4095} for joint in S.JOINTS}
LEVEL_AT = OLD["wrist_roll"]["homing_offset"] + 2047.5 + (C.LEVEL - 15) * 4095 / 360 + 7 * DEGREE
failures = 0


def check(what: str, ok: bool, seen="") -> None:
    global failures
    failures += not ok
    seen = " | ".join(str(seen).strip().split("\n"))
    print(f"{'ok  ' if ok else 'FAIL'}  {what}" + (f": {seen}" if seen != "" else ""))


def leaders_ends() -> dict[str, list[int]]:
    """Where the leader's joints really end, in encoder counts of the motor itself: the shoulder goes 9 degrees further than on 5 December."""
    ends = {j: [OLD[j]["homing_offset"] + OLD[j][end] for end in ("range_min", "range_max")] for j in C.MODEL_TURNS}
    ends["shoulder_lift"][1] += MORE
    return ends


def followers_ends() -> dict[str, list[int]]:
    return {j: [low + away, high + away] for away, (j, (low, high)) in zip((700, -1300, 1900, 500, -900), leaders_ends().items())}


class PretendArm:
    """Six servos' registers. `at` is where each joint is, in counts that do not start over; a servo tells it less its offset, 0 to 4095."""

    def __init__(self, stored: dict, ends: dict[str, list[int]], torque: int = 0) -> None:
        self.ends = ends
        self.at = {joint: sum(ends[joint]) / 2 if joint in ends else LEVEL_AT + 300 for joint in S.JOINTS}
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
        return round(self.at[S.JOINTS[number - 1]] + (offset if self.wrong_way else -offset)) % 4096

    def take(self, address: int, number: int, value: int) -> None:
        self.written.append((REGISTERS[address], number, value))
        if self.fail_at is not None and len(self.written) == self.fail_at:
            raise ConnectionError("There is no status packet!")
        self.registers[number][REGISTERS[address]] = value

    def holds(self) -> dict:
        return {number: dict(registers) for number, registers in self.registers.items()}


ARM = None


def pretend(name: str):
    def sync_read(bus, address, length, numbers, **more):
        if time.perf_counter() < ARM.silent_until:
            raise ConnectionError("There is no status packet!")
        return {number: ARM.tell(address, number) for number in numbers}, 0

    def connect(bus, handshake=True):
        bus.port_handler.is_open = True

    def disconnect(bus, disable_torque=True):
        if disable_torque:
            bus.disable_torque()
        bus.port_handler.is_open = False

    return {
        "_sync_read": sync_read,
        "_read": lambda bus, address, length, number, **more: (ARM.tell(address, number), 0, 0),
        "_write": lambda bus, address, length, number, value, **more: ARM.take(address, number, value),
        "connect": connect,
        "disconnect": disconnect,
    }[name]


for method in ("_sync_read", "_read", "_write", "connect", "disconnect"):
    setattr(FeetechMotorsBus, method, pretend(method))
S.find_port = lambda: "pretend arm"


class Hand:
    """Moves the arm and types. A step is (joint, where to in counts) or a line to type; a function is called."""

    FASTEST = 400

    def __init__(self, steps: list) -> None:
        self.steps = list(steps)

    def move(self, joint: str, to: float, fastest: float) -> bool:
        if joint in ARM.ends:
            to = min(max(to, ARM.ends[joint][0]), ARM.ends[joint][1])
        ARM.at[joint] += min(max(to - ARM.at[joint], -fastest), fastest)
        return ARM.at[joint] == to

    def typed(self, seconds=0):
        while self.steps:
            step = self.steps[0]
            if isinstance(step, tuple):
                if self.move(*step, self.FASTEST if seconds == 0 else math.inf):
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
    """A terminal 80 columns wide. Shows what a person would see: long lines run on in the next row, and redrawn ones cover the old."""

    WIDE = 80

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
                if self.column == self.WIDE:
                    self.row, self.column = self.row + 1, 0
                self.rows += [""] * (self.row + 1 - len(self.rows))
                row = self.rows[self.row].ljust(self.column)
                self.rows[self.row] = row[: self.column] + part + row[self.column + 1 :]
                self.column += 1
            self.rows += [""] * (self.row + 1 - len(self.rows))
        return super().write(text)

    def seen(self) -> str:
        return " ".join(" ".join(self.rows).split())


def everything(joints=tuple(C.MODEL_TURNS)) -> list:
    return [(joint, end) for joint in joints for end in (-math.inf, math.inf)]


def level(ends: dict[str, list[int]]) -> list:
    """The moves to the pose that is asked for: opened three fingers wide, pointing down a little, turned level."""
    low, high = ends["gripper"]
    return [
        ("gripper", low + 0.25 * (high - low)),
        ("shoulder_lift", sum(ends["shoulder_lift"]) / 2 + 45 * DEGREE),
        ("elbow_flex", sum(ends["elbow_flex"]) / 2 - 60 * DEGREE),
        ("wrist_flex", sum(ends["wrist_flex"]) / 2 + 55 * DEGREE),
        ("wrist_roll", LEVEL_AT),
    ]


def run(stored: dict, ends: dict, steps: list, files: dict[str, dict], torque: int = 0, prepare=None, said=None):
    """Calibrate a pretend arm. Returns the exit code, what was said, the arm, its registers before, and the files after."""
    global ARM
    ARM = PretendArm(stored, ends, torque)
    before = ARM.holds()
    if prepare:
        prepare(ARM)
    with tempfile.TemporaryDirectory() as folder:
        C.FILES = {arm: pathlib.Path(folder) / arm / f"my_{arm}_arm.json" for arm in ("leader", "follower")}
        for arm, calibration in files.items():
            C.FILES[arm].parent.mkdir()
            C.FILES[arm].write_text(calibration if isinstance(calibration, str) else json.dumps(calibration, indent=4))
            made = time.mktime((2026, 12, 5, 18, 35, 12, 0, 0, -1))
            os.utime(C.FILES[arm], (made, made))
        said, hand = said or io.StringIO(), Hand(steps)

        def typed(seconds=0):
            line = hand.typed(seconds)
            if line is not None and said.isatty():
                said.write(line + "\n")
            return line

        size = os.terminal_size((Terminal.WIDE, 24))
        with unittest.mock.patch.object(C, "typed", typed), unittest.mock.patch.object(C, "SHOW_SECONDS", 0), \
                unittest.mock.patch("shutil.get_terminal_size", lambda *_: size), contextlib.redirect_stdout(said):
            code = C.main()
        after = {str(path.relative_to(folder)): path.read_text() for path in sorted(pathlib.Path(folder).rglob("*.json"))}
        assert not list(pathlib.Path(folder).rglob("*.unfinished")), "left half a file behind"
    return code, said.getvalue(), ARM, before, after


def real_ends(calibration: dict) -> dict[str, list[int]]:
    """A calibration's ends in counts of the motors themselves."""
    return {j: [calibration[j]["homing_offset"] + calibration[j][end] for end in ("range_min", "range_max")] for j in C.MODEL_TURNS}


def same_ends(calibration: dict, ends: dict[str, list[int]]) -> bool:
    found = real_ends(calibration)
    return all((a - b) % 4096 in (0, 1, 4095) for j in ends for a, b in zip(found[j], ends[j]))


def streamed(calibration: dict, at: dict[str, float]) -> list[float]:
    """What the simulator is sent for a pose of the pretend arm, by open_bus and LeRobot's own arithmetic."""
    global ARM
    ARM = PretendArm(calibration, leaders_ends())
    ARM.at = dict(at)
    with tempfile.TemporaryDirectory() as folder:
        S.CALIBRATION = pathlib.Path(folder) / "my_leader_arm.json"
        S.CALIBRATION.write_text(json.dumps(calibration))
        bus, _ = S.open_bus("pretend arm")
    reading = bus.sync_read("Present_Position")
    return [reading[joint] for joint in S.JOINTS]


def opened(stored: dict, file: dict, drive: bool):
    """Whether open_bus gives an arm to be driven or read, what it says if not, and what it wrote."""
    global ARM
    ARM = PretendArm(stored, leaders_ends())
    with tempfile.TemporaryDirectory() as folder:
        S.CALIBRATION = pathlib.Path(folder) / "my_leader_arm.json"
        S.CALIBRATION.write_text(json.dumps(file))
        try:
            S.open_bus("pretend arm", handshake=drive)
            return True, "", ARM.written
        except SystemExit as stop:
            return False, str(stop.code), ARM.written


def main() -> int:
    ends = leaders_ends()
    whole = [*everything(), "", "y"]
    leveled = [*everything(), "", *level(ends), "", "y "]

    code, said, arm, before, files = run(OLD, ends, whole, {"leader": OLD})
    new = json.loads(files["leader/my_leader_arm.json"])
    check("the leader is known by what its motors hold, and nothing is asked but to save", code == 0 and "Save this for the leader arm?" in said and "Which arm" not in said and "table" not in said, said if code else "")
    check("the file has every joint's true ends, also the shoulder's better one", same_ends(new, ends), real_ends(new))
    check("... in LeRobot's format", all(MotorCalibration(**new[j]) and all(type(v) is int for v in new[j].values()) for j in S.JOINTS)
          and list(new) == list(S.JOINTS) and files["leader/my_leader_arm.json"] == json.dumps(new, indent=4))
    bus = S.connect("pretend arm", True, new)
    bus.calibration = {joint: MotorCalibration(**new[joint]) for joint in S.JOINTS}
    check("LeRobot itself finds the arm calibrated: the motors hold what the file says", bus.is_calibrated)
    check("the turning wrist stays as it was", new["wrist_roll"] == OLD["wrist_roll"])
    check("the old file is kept with its date", json.loads(files["leader/my_leader_arm-2026-12-05.json"]) == OLD and len(files) == 2, list(files))
    check("the motors are off", all(registers["Torque_Enable"] == 0 for registers in arm.registers.values())
          and not any(name in ("Goal_Position", "Goal_Velocity") or name == "Torque_Enable" and value for name, _, value in arm.written))
    check("it shows each joint's min, max and how far it turned", all(word in said for word in ("min", "max", "turned", "Shoulder", "done")))

    spin = random.Random(5)
    apart = []
    for _ in range(200):
        at = {j: spin.uniform(*real_ends(OLD)[j]) if j in ends else LEVEL_AT + spin.uniform(-900, 900) for j in S.JOINTS}
        apart += [abs(a - b) for a, b in zip(streamed(OLD, at), streamed(new, at))]
    check("the same pose of the arm is sent as the same numbers as before", max(apart) < 0.05, f"at most {max(apart):.4f} apart")

    links = check_fk.expected([0, 10, 20, -10, C.level_shift(), 0.25])
    side, hinge = links["gripper_link"][:3, 0], links["moving_jaw_so101_v1_link"][:3, 2]
    check("held level, the model's moving finger opens level with the table", abs(side[2]) < 0.002 and abs(side @ hinge) < 1e-6, f"{math.degrees(math.asin(side[2])):.3f} degrees off")
    check("... and to the left, seen from the base", side[1] > 0.99)
    urdf = {j.get("name"): j.find("limit") for j in ET.parse(SIMULATOR / "model" / "so101_new_calib.urdf").getroot().iter("joint") if j.find("limit") is not None}
    turns = {j: math.degrees(float(urdf[j].get("upper")) - float(urdf[j].get("lower"))) for j in C.MODEL_TURNS}
    check("the joints are to turn as far as the model's do", all(abs(turns[j] - C.MODEL_TURNS[j]) < 0.5 for j in turns), turns)

    code, said, arm, _, files = run(FRESH, ends, ["x", " l", *leveled], {})
    fresh = json.loads(files["leader/my_leader_arm.json"])
    jumps = [j for j in ends if ends[j][0] // 4096 != ends[j][1] // 4096]
    check("joints are followed across the jump from 4095 to 0", code == 0 and jumps and same_ends(fresh, ends), f"{jumps} cross it")
    check("motors that hold no known calibration: it asks which arm it is, until it is told", said.count("Which arm is this?") == 2)
    check("... and the gripper is held level once, which is then sent as what the model needs for level", said.count("table") == 1
          and (fresh["wrist_roll"]["range_min"], fresh["wrist_roll"]["range_max"]) == (0, 4095) and abs(streamed(fresh, arm.at)[4] - C.level_shift()) < 0.1)

    wrong = []
    for _ in range(3000):
        low, offset = spin.randrange(4096), spin.randrange(-2047, 2048)
        turned = spin.randrange(500, 2600)
        track = C.Track((low - offset) % 4096)
        for step in [*range(0, turned, 300), turned]:
            track.see((low + step - offset) % 4096)
        found = C.calibrated(track.least, track.most, offset)
        counts = [(low + step - found["homing_offset"]) % 4096 for step in (0, turned)]
        if counts != [found["range_min"], found["range_max"]] or abs(found["homing_offset"]) > 2047 or not 0 < counts[0] < counts[1] < 4095:
            wrong.append((low, offset, turned, found))
    check("3000 joints that begin anywhere: the servo counts from min to max and never over the jump", not wrong, wrong[:2])

    short = [("shoulder_lift", ends["shoulder_lift"][0]), ("shoulder_lift", ends["shoulder_lift"][0] + 185 * DEGREE)]
    others = everything([j for j in ends if j != "shoulder_lift"])
    code, said, _, _, files = run(OLD, ends, [*others, *short, "", ("shoulder_lift", math.inf), "", "y"], {"leader": OLD})
    check("a joint that stops short is named, and can go on", code == 0 and "Stopped short: Shoulder." in said and same_ends(json.loads(files["leader/my_leader_arm.json"]), ends))
    code, said, _, _, files = run(OLD, ends, [*others, *short, "", "", "y"], {"leader": OLD})
    turned = real_ends(json.loads(files["leader/my_leader_arm.json"]))["shoulder_lift"]
    check("... or be taken as it is with a second Enter", code == 0 and abs(turned[1] - turned[0] - 185 * DEGREE) < 2 and "15 to go" in said, turned)
    code, said, _, _, files = run(OLD, ends, [*others, "", "", *everything(["shoulder_lift"]), *whole[len(everything()):]], {"leader": OLD})
    check("one that was not moved is not taken, however often", code == 0 and said.count("Not moved far enough yet: Shoulder.") == 2 and same_ends(json.loads(files["leader/my_leader_arm.json"]), ends))

    def stop():
        raise KeyboardInterrupt

    def silence():
        ARM.silent_until = time.perf_counter() + C.UNSEEN_SECONDS + 0.2

    code, said, _, _, files = run(OLD, ends, [*everything(), silence, "", *whole], {"leader": OLD})
    check("if the arm does not answer for a while, all joints start over", code == 0 and said.count("Not moved far enough yet: Base, Shoulder, Elbow, Wrist up and down, Gripper.") == 1, said[-300:] if code else "")

    def jump():
        ARM.at["shoulder_pan"] -= 1200

    def misread():
        right = ARM.tell

        def wrong_once(address, number):
            told = right(address, number)
            if number != 1 or REGISTERS[address] != "Present_Position":
                return told
            ARM.tell = right
            ARM.at["shoulder_pan"] += 20
            return (told + 1033) % 4096

        ARM.tell = wrong_once

    near_the_end = [("shoulder_pan", ends["shoulder_pan"][1] - 700), misread, lambda: None]
    code, said, _, _, files = run(OLD, ends, [*near_the_end, *whole], {"leader": OLD})
    check("a position that was read wrong once is not taken for a joint's end", code == 0 and same_ends(json.loads(files["leader/my_leader_arm.json"]), ends), said[-300:] if code else "")
    code, said, _, _, files = run(OLD, ends, [*everything(), jump, "", *whole], {"leader": OLD})
    check("a joint that is more than 90 degrees away at the next reading could have gone either way: all start over", code == 0 and said.count("Not moved far enough yet: Base, Shoulder, Elbow, Wrist up and down, Gripper.") == 1
          and same_ends(json.loads(files["leader/my_leader_arm.json"]), ends), said[-300:] if code else "")
    code, said, _, _, files = run(FRESH, ends, ["l", *leveled], {"leader": FRESH})
    check("a file with the motors' factory settings makes no known arm: it is asked which it is, and the gripper is held level", code == 0 and said.count("Which arm is this?") == 1 and said.count("table") == 1
          and same_ends(json.loads(files["leader/my_leader_arm.json"]), ends), said[-300:] if code else "")

    def unfolded(by: float) -> list:
        return [("shoulder_lift", ends["shoulder_lift"][0] + by * DEGREE), ("shoulder_lift", math.inf)]

    code, said, _, _, files = run(OLD, ends, [*others, *unfolded(12), "", "", ("shoulder_lift", -math.inf), "", "y"], {"leader": OLD})
    check("a range without the rest pose is not taken", code == 0 and same_ends(json.loads(files["leader/my_leader_arm.json"]), ends), said[-400:] if code else "")
    code, said, arm, _, files = run(OLD, ends, [*others, *unfolded(7), "", "", "", "", "y"], {"leader": OLD})
    check("... however often one presses Enter", code == 1 and "folded all the way down, but it has to go there" in said and not arm.written, said.strip().split("\n")[-1])

    screen, views = Terminal(), []

    def view():
        views.append(screen.seen())

    wait = lambda: None
    slowly = [lambda: screen.write("a"), wait, lambda: screen.write("b"), wait]
    barely = ("wrist_flex", ends["wrist_flex"][0] + 60 * DEGREE)
    but_two = everything([j for j in ends if j not in ("shoulder_lift", "wrist_flex")])
    steps = [*but_two, *short, *slowly, view, barely, "", wait, view, *everything(["wrist_flex"]), wait, view, "", wait, view,
             ("shoulder_lift", math.inf), wait, view, "", view, "y"]
    code, _, _, _, files = run(OLD, ends, steps, {"leader": OLD}, said=screen)
    slow, blamed, moved, stopped, done, _ = views
    check("in a terminal the table stays one table, also under a line too long for a row", code == 0 and all(seen.count("Joint min max") == 1 for seen in [*views, screen.seen()]), [seen.count("Joint min max") for seen in views])
    check("... what is typed slowly under it stays to be seen", slow.endswith("Press Enter when every joint is done. ab"), slow[-60:])
    check("... a joint is blamed until it is done, and no longer", "Not moved far enough yet: Wrist up and down." in blamed and "Not moved" not in moved and "Press Enter when every joint is done." in moved, moved[-120:])
    check("... then the one that is still short, until it is done", stopped.endswith("Stopped short: Shoulder. Move further, or press Enter again to take it as it is.") and done.endswith("Every joint is done. Press Enter."), done[-120:])
    check("... and the last question stands under the table alone", re.search(r"Gripper [-\d ]+ done Save this for the leader arm\?", screen.seen()) is not None, screen.seen()[-160:])

    screen, views = Terminal(), []
    steps = [*others, *unfolded(7), "", wait, view, "", wait, view, ("shoulder_lift", -math.inf), wait, view, "", "y"]
    code, _, _, _, files = run(OLD, ends, steps, {"leader": OLD}, said=screen)
    check("an arm that is taken short but was not folded all the way is asked to be, until it is", code == 0 and "Stopped short: Shoulder." in views[0]
          and "Fold it once" in views[1] and "Stopped short" not in views[1] and all(seen.count("Joint min max") == 1 for seen in views) and views[2].endswith("Every joint is done. Press Enter."), [seen[-90:] for seen in views])

    nearly = [("elbow_flex", -math.inf), ("elbow_flex", ends["elbow_flex"][1] - 3 * DEGREE)]
    code, said, _, _, _ = run(OLD, ends, [*everything([j for j in ends if j != "elbow_flex"]), *nearly, "", "y"], {"leader": OLD})
    check("... but one that ends 3 degrees earlier than last time is", code == 0 and "folded" not in said, said[-300:] if code else "")

    for what, text in (("cut off", json.dumps(OLD)[:200]), ("empty", ""), ("without the elbow", json.dumps({j: OLD[j] for j in S.JOINTS if j != "elbow_flex"}))):
        code, said, _, _, files = run(OLD, ends, ["l", *leveled], {"leader": text})
        check(f"an old file that is {what} stops nothing, and is kept", code == 0 and same_ends(json.loads(files["leader/my_leader_arm.json"]), ends) and files["leader/my_leader_arm-2026-12-05.json"] == text, said[-300:] if code else "")

    for what, steps in (
        ("Ctrl-C while the joints are moved", [*others, stop]),
        ("Ctrl-C at the last question", [*everything(), "", stop]),
        ("anything but y at the last question", [*everything(), "", ""]),
    ):
        code, said, arm, before, files = run(OLD, ends, steps, {"leader": OLD})
        check(f"{what}: nothing is written, the arm and the file are as before",
              code == 1 and not arm.written and arm.holds() == before and list(files) == ["leader/my_leader_arm.json"] and json.loads(files["leader/my_leader_arm.json"]) == OLD
              and "Nothing was saved" in said, said.strip().split("\n")[-1])

    others_ends = followers_ends()
    code, said, arm, before, files = run(FRESH, others_ends, ["l", *everything(), "", "y"], {"leader": OLD})
    check("the follower, said to be the leader: its joints say otherwise, and nothing is written",
          code == 1 and "does not look like the leader" in said and not arm.written and json.loads(files["leader/my_leader_arm.json"]) == OLD, said.strip().split("\n")[-1])
    code, said, arm, before, files = run(FRESH, ends, ["f", *everything(), "", "y"], {"leader": OLD})
    check("the leader, said to be the follower: the same", code == 1 and "looks like the leader" in said and not arm.written and len(files) == 1, said.strip().split("\n")[-1])
    code, said, arm, before, files = run(FRESH, others_ends, ["f", *everything(), "", *level(others_ends), "", "y"], {"leader": OLD})
    follower = json.loads(files.get("follower/my_follower_arm.json", "{}"))
    check("the follower gets a file of its own, and the leader's stays", code == 0 and same_ends(follower, others_ends) and json.loads(files["leader/my_leader_arm.json"]) == OLD and len(files) == 2, list(files))
    code, said, arm, before, files = run(follower, others_ends, whole, {"leader": OLD, "follower": follower})
    check("next time it is known", code == 0 and "Save this for the follower arm?" in said and "Which arm" not in said and json.loads(files["leader/my_leader_arm.json"]) == OLD)

    writes = len(run(OLD, ends, whole, {"leader": OLD})[2].written)
    kept = ("Homing_Offset", "Min_Position_Limit", "Max_Position_Limit", "Operating_Mode", "Torque_Enable")
    spoiled = []
    for fail_at in range(1, writes + 1):
        code, said, arm, before, files = run(OLD, ends, whole, {"leader": OLD}, prepare=lambda arm: setattr(arm, "fail_at", fail_at))
        same = all(arm.registers[n][name] == before[n][name] for n in before for name in kept)
        if code != 1 or not same or json.loads(files["leader/my_leader_arm.json"]) != OLD or "The motors have their old calibration back" not in said:
            spoiled.append((fail_at, code, same, said.strip().split("\n")[-1]))
    check(f"a servo that does not answer at any one of the {writes} writes: all get their old values back, and the file stays", not spoiled, spoiled[:2])
    code, said, arm, before, files = run(FRESH, ends, ["l", *leveled], {"leader": OLD}, prepare=lambda arm: setattr(arm, "wrong_way", True))
    check("servos that count otherwise than expected with the new numbers get their old ones back", code == 1 and "degrees off with the new numbers" in said and "The motors have their old calibration back" in said
          and all(arm.registers[n][name] == before[n][name] for n in before for name in kept) and json.loads(files["leader/my_leader_arm.json"]) == OLD, said.strip().split("\n")[-1])

    asked = []

    def look():
        asked.append((list(ARM.written), [registers["Torque_Enable"] for registers in ARM.registers.values()]))

    code, said, arm, before, files = run(OLD, ends, [look, "", look, *whole], {"leader": OLD}, torque=1)
    check("motors that hold the arm still hold it while the warning waits for Enter, and are switched off right after it",
          code == 0 and "Hold it with your hand" in said and asked[0] == ([], [1] * 6) and asked[1][1] == [0] * 6
          and {name for name, _, _ in asked[1][0]} == {"Torque_Enable", "Lock"} and asked[1][0][0][0] == "Torque_Enable", asked)
    code, said, arm, before, files = run(OLD, ends, [stop], {"leader": OLD}, torque=1)
    check("Ctrl-C at that warning: the motors go on holding the arm", code == 1 and "Hold it with your hand" in said and not arm.written and arm.holds() == before
          and all(registers["Torque_Enable"] == 1 for registers in arm.registers.values()), said.strip().split("\n")[-1])

    for what, answer in (("n", "n"), ("y", "y"), ("a space", " "), ("a tab", "\t")):
        code, said, arm, before, files = run(OLD, ends, [answer], {"leader": OLD}, torque=1)
        check(f"{what} at that warning lets nothing go, and says so", code == 1 and said.endswith("\nStopped. The motors still hold the arm. Nothing was saved.\n") and not arm.written and arm.holds() == before, said.strip().split("\n")[-1])
    keys = {b"\n": "", b" \n": " ", b"\t\n": "\t", b" ": " ", b"N\n": "n"}
    told = {}
    for pressed in keys:
        out, into = os.pipe()
        os.write(into, pressed)
        os.close(into)
        with os.fdopen(out) as pipe, unittest.mock.patch.object(sys, "stdin", pipe):
            told[pressed] = C.typed(None)
    check("only Enter alone is read as an empty answer", told == keys, told)
    code, said, arm, before, files = run(OLD, ends, ["", *others, stop], {"leader": OLD}, torque=1)
    check("Ctrl-C after it: the motors are off, and nothing says that the arm is as before", code == 1 and all(registers["Torque_Enable"] == 0 for registers in arm.registers.values())
          and "They stay off." in said and said.endswith("\nStopped. Nothing was saved: the calibration is as it was.\n") and json.loads(files["leader/my_leader_arm.json"]) == OLD, said.strip().split("\n")[-1])

    works, said, written = opened(OLD, OLD, drive=True)
    check("the calibrated arm may be driven", works and not written, said)
    works, said, written = opened(follower, OLD, drive=True)
    check("another arm is not, and one sentence says why", not works and not written and said.count(".") == 2 and "The arm was not moved" in said, said)
    works, said, written = opened(FRESH, FRESH, drive=True)
    check("nor one with factory settings, even if the file has them too", not works and not written and "never calibrated" in said, said)
    for register in ("homing_offset", "range_min", "range_max"):
        works, _, _ = opened({**OLD, "elbow_flex": {**OLD["elbow_flex"], register: OLD["elbow_flex"][register] + 1}}, OLD, drive=True)
        check(f"... nor one with a single other {register}", not works)
    works, said, written = opened(follower, OLD, drive=False)
    check("reading an arm writes nothing to it", works and not written)

    if failures:
        print(f"\n{failures} checks FAILED.")
        return 1
    print("\nAll calibration checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
