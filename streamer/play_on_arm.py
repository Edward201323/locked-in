#!/usr/bin/env python3
import argparse
import bisect
import collections
import contextlib
import dataclasses
import datetime
import functools
import itertools
import json
import math
import pathlib
import signal
import socket
import sys
import time
from collections.abc import Callable

from joint_zeros import MARGIN_TICKS, HowItWasMade, zeros_now
from stream_angles import (
    HOST,
    JOINTS,
    LEROBOT_TICKS_PER_TURN,
    REFERENCE_CALIBRATION,
    PORT,
    RECORDINGS,
    REST,
    TICKS_PER_TURN,
    find_port,
    for_simulator,
    format_sample,
    load_session,
    open_bus,
    reference_ends,
    tick_shift,
)

TICKS_PER_DEGREE = TICKS_PER_TURN / 360
CONTROL_HZ = 60
PLAY_DEGREES_PER_SECOND = 120
GLIDE_DEGREES_PER_SECOND = 45
FOLD_DEGREES_PER_SECOND = 30
RETURN_DEGREES_PER_SECOND = 60
ARRIVE_DEGREES_PER_SECOND = 10
REST_TOLERANCE_TICKS = round(6 * TICKS_PER_DEGREE)
FAR_START_TICKS = round(15 * TICKS_PER_DEGREE)
SHORTCUT_TICKS = round(2 * TICKS_PER_DEGREE)
MAX_LAG_TICKS = round(15 * TICKS_PER_DEGREE)
MAX_LAG_STEPS = CONTROL_HZ // 4
CONTACT_SECONDS = 2
RELEASE_SECONDS = 3
HOLD_CHECK_SECONDS, ASK_AGAIN_SECONDS = 0.05, 10
CUTOFF_VOLTS = 4.0
POSITION_MODE = 0
PACKET_RETRIES = 3
MAX_DROPOUTS = 2
WAITING_LAG_TICKS = round(6 * TICKS_PER_DEGREE)
STALL_SECONDS = 1.5
WAITING_VOLTS = 4.2
MAX_SAG_WAIT_SECONDS = 1.0
RETURN_TRIES = 3
REST_MOTORS_SECONDS = 1.5
SETTLE_TICKS = 6
GENTLE_SQUEEZE_TICKS = WAITING_LAG_TICKS - SETTLE_TICKS
MAX_ARRIVAL_SECONDS = 3.0
MAKERS_ON_THE_ARM_ITSELF = {b"hand", b"sliders"}
JAW = JOINTS.index("gripper")
JAW_MOVED_TICKS = round(1.5 * TICKS_PER_DEGREE)
CAME_FREE_TICKS = TICKS_PER_DEGREE
JAW_SWEEP_TICKS = round(3 * TICKS_PER_DEGREE)
LET_GO_TICKS = round(6 * TICKS_PER_DEGREE)
JAW_CLOSES_AFTER = 0.5
PUT_BACK_TICKS = round(3 * TICKS_PER_DEGREE)
HOLD_STEPS = CONTROL_HZ // 6
HOLD_SHIFTS_TICKS = round(3 * TICKS_PER_DEGREE)
HOLDS_PER_CLOSING = 2
TORQUE_CHECK_STEPS = CONTROL_HZ // 4
BACK_OFF_METRES, RISE_METRES = 0.07, 0.05
BACK_OFF_METRES_PER_STEP = 0.0015
MOST_TICKS_TO_LIFT = round(10 * TICKS_PER_DEGREE)
SHOULDER_METRES, UPPER_ARM_METRES, FOREARM_METRES = 0.1194, 0.1160, 0.1350
GRIPPER_CORNERS_MILLIMETRES = (
    (60, -3, -12), (60, 12, 2), (66, 1, 28), (67, 23, -22), (67, 28, 19), (68, -35, 13),
    (68, -34, -15), (68, 30, -14), (69, -12, -24), (72, 10, 28), (86, 31, -17), (92, -13, -24),
    (94, 30, 16), (98, -35, 14), (104, -35, -12), (165, -11, 0),
)
JAW_CORNERS_FROM_ITS_HINGE_MILLIMETRES = (
    (-10, 2, 22), (-9, 3, -22), (-4, -9, 24), (-3, -9, -23), (0, 10, -23), (0, 10, 25),
    (6, -10, 25), (21, 5, -18), (59, -6, 7), (69, -14, -2), (74, -20, 8), (79, -25, 3),
)
JAW_HINGE_MILLIMETRES, JAW_SWING = (84.5, 20), math.radians(122.2)
UPPER_ARM_AT_ZERO, FOREARM_AT_ZERO, FINGERS_AT_ZERO = (math.radians(degrees) for degrees in (76, 2.2, 0))
ELBOW_WRIST_AND_HAND_CLEAR_METRES = 0.045, 0.050, 0.030
ROUNDING_METRES = 0.001
MOST_TICKS_PER_BACK_OFF_STEP = round(5 * TICKS_PER_DEGREE)
BENDING_JOINTS = ("shoulder_lift", "elbow_flex", "wrist_flex")
REPORT_PROGRESS = False


class Blocked(Exception):
    pass


class ServosRestarted(Exception):
    pass


def may_move_arm(path: pathlib.Path) -> bool:
    if not path.is_file():
        return True
    has_samples = has_world = False
    tied_arms, makers_of_arm, scene = set(), {}, []
    made_by_simulator = began_with_play = was_playing = False
    with path.open("rb") as file:
        for line in file:
            if line.strip() and not line.startswith(b"#"):
                has_samples = True
            made_by_simulator |= line.startswith(b"# made with the simulator:")
            if not line.startswith(b"#w "):
                continue
            has_world = True
            began_with_play |= line.startswith(b"#w begins 0 ")
            was_playing |= line.startswith(b"#w start 0 ")
            if line.startswith(b"#w scene "):
                scene.append(line[len(b"#w scene "):])
            match line.split():
                case [_, b"tied", step, arm] if step.isdigit() and arm.isdigit():
                    tied_arms.add(int(arm))
                case [_, b"made_by", step, arm, maker] if step.isdigit() and arm.isdigit():
                    makers_of_arm.setdefault(int(arm), set()).add(maker)
                case [_, b"tied" | b"made_by", *_]:
                    return False
    with path.open("rb") as file:
        how = HowItWasMade(file)
    if not how.is_readable:
        return False
    if not has_world:
        return True
    # Recordings from before the worlds noted who made a pose say "sliders" also where Grab had left the arm.
    if made_by_simulator:
        tags = b" " + b" ".join(b" ".join(scene).split())
        followers = [tag for tag in tags.split(b"<") if b' follows_arm="true"' in tag]
        if len(followers) != 1:
            return False
        is_posed = b' joints="' in followers[0]
        if b' joints_by="' not in followers[0] and (is_posed or (was_playing and not began_with_play)):
            return False
    if not has_samples or len(tied_arms) != 1:
        return False
    makers = makers_of_arm.get(*tied_arms, set())
    would_jump = len(makers) > 1 and not how.has_zeros_of_now()
    return bool(makers) and makers <= MAKERS_ON_THE_ARM_ITSELF and not would_jump


# Without this, printing to a simulator that has quit would fail and leave the motors on.
class NeverFailingOutput:
    def __init__(self, stream) -> None:
        self.stream = stream

    def write(self, text: str) -> int:
        try:
            return self.stream.write(text)
        except (OSError, ValueError):
            return len(text)

    def flush(self) -> None:
        try:
            self.stream.flush()
        except (OSError, ValueError):
            pass


class MotorLetGo(Exception):
    pass


class StopRequests:
    presses = 0

    def __call__(self, signum, frame) -> None:
        # Raising an exception here instead could cut a packet to the servos in half.
        self.presses += 1


def to_ticks(values: list[float], calibration: dict) -> list[int]:
    pose = []
    for joint, value in zip(JOINTS, values):
        low, high = reference_ends(joint, calibration)
        if joint == "gripper":
            ticks = low + value * (high - low)
        else:
            ticks = (low + high) / 2 + math.degrees(value) * LEROBOT_TICKS_PER_TURN / 360
        pose.append(ticks)
    return clamp_to_range(pose, calibration)


def clamp_to_range(pose: list[float], calibration: dict) -> list[int]:
    return [
        round(min(max(ticks, calibration[joint]["range_min"] + MARGIN_TICKS), calibration[joint]["range_max"] - MARGIN_TICKS))
        for joint, ticks in zip(JOINTS, pose)
    ]


def convert_ticks(pose: list[int], before: dict, now: dict) -> list[int]:
    return clamp_to_range([ticks + tick_shift(before[joint], now[joint]) for joint, ticks in zip(JOINTS, pose)], now)


def to_angles(ticks: list[int], calibration: dict) -> list[float]:
    values = []
    for joint, position in zip(JOINTS, ticks):
        low, high = reference_ends(joint, calibration)
        if joint == "gripper":
            values.append((position - low) / (high - low))
        else:
            values.append(math.radians((position - (low + high) / 2) * 360 / LEROBOT_TICKS_PER_TURN))
    return values


def step_toward(pose: list[int], target: list[int], max_step: int) -> list[int]:
    return [position + min(max(goal - position, -max_step), max_step) for position, goal in zip(pose, target)]


def step_for(degrees_per_second: float) -> int:
    return max(1, round(degrees_per_second * TICKS_PER_DEGREE / CONTROL_HZ))


def farthest(a: list[int], b: list[int]) -> int:
    return max(abs(x - y) for x, y in zip(a, b))


def farthest_off(measured: list[int], goal: list[int]) -> tuple[int, str]:
    return max((abs(position - target), joint) for position, target, joint in zip(measured, goal, JOINTS))


def glide_path(start: list[int], end: list[int], speed: float) -> list[list[int]]:
    seconds = farthest(start, end) / TICKS_PER_DEGREE * (math.pi / 2) / speed
    steps = max(1, math.ceil(seconds * CONTROL_HZ))
    path = []
    for step in range(1, steps + 1):
        eased = (1 - math.cos(math.pi * step / steps)) / 2
        path.append([round(a + (b - a) * eased) for a, b in zip(start, end)])
    return path


def build_track(home: list[int], targets: list[list[int]], offsets: list[float], speed: float) -> list[list[int]]:
    track = [home] + glide_path(home, targets[0], GLIDE_DEGREES_PER_SECOND)
    step = 0
    while True:
        recording_seconds = step / CONTROL_HZ * speed
        target = targets[max(0, bisect.bisect_right(offsets, recording_seconds) - 1)]
        track.append(step_toward(track[-1], target, step_for(PLAY_DEGREES_PER_SECOND)))
        if recording_seconds >= offsets[-1] and track[-1] == target:
            return track
        step += 1


def limits(calibration: dict) -> tuple[list[float], list[float]]:
    lows = to_angles([calibration[joint]["range_min"] + MARGIN_TICKS for joint in JOINTS], calibration)
    highs = to_angles([calibration[joint]["range_max"] - MARGIN_TICKS for joint in JOINTS], calibration)
    return lows, highs


def tell_the_sliders(lows: list[float], highs: list[float], pose: list[float]) -> None:
    print("RANGES " + " ".join(f"{low:.5f} {high:.5f}" for low, high in zip(lows, highs)), flush=True)
    print("POSE " + " ".join(f"{value:.5f}" for value in pose), flush=True)


class Driver:
    def __init__(self, bus, calibration: dict, udp_port: int = PORT) -> None:
        self.bus = bus
        self.calibration = calibration
        self.steps_behind = 0
        self.stop = None
        self.next_step = time.perf_counter()
        self.volts_before_start = self.lowest_volts = None
        self.simulator_address = (HOST, udp_port)
        self.seq = 0
        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.socket.setblocking(False)
        except OSError:
            self.socket = None

    def return_speed(self) -> float:
        return RETURN_DEGREES_PER_SECOND

    def read(self) -> list[int]:
        read_at = time.time()
        reading = self.bus.sync_read("Present_Position", normalize=False, num_retry=PACKET_RETRIES)
        ticks = [int(reading[name]) for name in JOINTS]
        self.send_to_simulator(read_at, ticks)
        return ticks

    def send_to_simulator(self, read_at: float, ticks: list[int]) -> None:
        if self.socket is None:
            return
        try:
            line = format_sample(self.seq, read_at, to_angles(ticks, self.calibration))
            self.socket.sendto(for_simulator(line), self.simulator_address)
        except OSError:
            pass
        self.seq += 1

    def read_volts(self) -> float:
        reading = self.bus.sync_read("Present_Voltage", normalize=False, num_retry=PACKET_RETRIES)
        volts = min(reading.values()) / 10
        self.lowest_volts = volts if self.lowest_volts is None else min(self.lowest_volts, volts)
        return volts

    def let_go_if_asked_twice(self) -> None:
        if self.stop and self.stop.presses >= 2:
            raise KeyboardInterrupt

    def wait_for_contact(self) -> None:
        # Send no goal here: a servo that has just restarted would jump to it.
        deadline = time.perf_counter() + CONTACT_SECONDS
        while True:
            self.let_go_if_asked_twice()
            try:
                torque = self.bus.sync_read("Torque_Enable", normalize=False, num_retry=PACKET_RETRIES)
                break
            except ConnectionError:
                if time.perf_counter() >= deadline:
                    torque = self.torque_of_each()
                    if all(on is None for on in torque.values()):
                        raise
                    break
                time.sleep(0.1)
        self.check_all_hold(torque)
        self.next_step = time.perf_counter()

    def torque_now(self) -> dict[str, int | None]:
        try:
            return self.bus.sync_read("Torque_Enable", normalize=False, num_retry=PACKET_RETRIES)
        except (OSError, RuntimeError):
            return self.torque_of_each()

    def read_one(self, name: str, joint: str) -> int:
        # bus.read fails on a motor that reports an alarm, and that may be the one that let go.
        return self.bus.sync_read(name, motors=joint, normalize=False, num_retry=PACKET_RETRIES)[joint]

    def torque_of_each(self) -> dict[str, int | None]:
        torque = dict.fromkeys(JOINTS)
        for joint in JOINTS:
            with contextlib.suppress(OSError, RuntimeError):
                torque[joint] = self.read_one("Torque_Enable", joint)
        return torque

    def check_all_hold(self, torque: dict[str, int | None]) -> None:
        if all(on == 0 for on in torque.values()):
            raise ServosRestarted
        if not all(torque.values()):
            raise MotorLetGo

    def send(self, pose: list[int], due: list[int] | None = None) -> None:
        self.bus.sync_write("Goal_Position", dict(zip(JOINTS, pose)), normalize=False, num_retry=PACKET_RETRIES)
        self.next_step += 1 / CONTROL_HZ
        delay = self.next_step - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
        else:
            self.next_step = time.perf_counter()
        lag, joint = farthest_off(self.read(), due or pose)
        self.read_volts()
        self.steps_behind = self.steps_behind + 1 if lag > MAX_LAG_TICKS else 0
        if self.steps_behind >= MAX_LAG_STEPS:
            self.steps_behind = 0
            raise Blocked(f"{joint} is {lag / TICKS_PER_DEGREE:.0f} degrees behind its goal")


def write_log_line(log, text: str) -> None:
    try:
        log.write(f"{datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]}  {text}\n")
        log.flush()
    except (OSError, ValueError):
        pass


@dataclasses.dataclass
class Grip:
    is_shut: bool = False
    has_shut: bool = False
    widest: int = 0
    squeeze: int = 0
    width: int = 0
    last_jaw: int = 0
    width_now: int = 0
    last_goal: int = 0
    while_shut: list[tuple[list[int], list[int]]] = dataclasses.field(default_factory=list)

    def follow(self, goal: list[int], measured: list[int]) -> None:
        twice_wider, twice_narrower = sorted((measured[JAW], self.last_jaw))
        self.last_jaw, self.last_goal, self.width_now = measured[JAW], goal[JAW], twice_narrower
        if self.is_shut and twice_wider > self.width + CAME_FREE_TICKS and goal[JAW] > self.width:
            self.is_shut, self.widest = False, goal[JAW]
        if not self.is_shut and goal[JAW] >= self.widest:
            self.widest, self.while_shut = goal[JAW], []
            return
        self.while_shut.append((goal, measured))
        if self.is_shut:
            self.squeeze, self.width = min(self.squeeze, goal[JAW]), min(self.width, twice_narrower)
        elif goal[JAW] < self.widest - JAW_MOVED_TICKS or twice_wider > goal[JAW] + SETTLE_TICKS:
            self.is_shut = self.has_shut = True
            self.squeeze, self.width = goal[JAW], twice_narrower
        elif self.has_shut and goal[JAW] <= twice_narrower <= self.width:
            self.is_shut = True

    def began_to_shut(self) -> bool:
        return not self.is_shut and self.last_goal < self.widest

    def taken_from(self) -> tuple[list[int], list[int]]:
        before_it_was_squeezed = list(itertools.takewhile(lambda place: place[0][JAW] > self.width, self.while_shut))
        return before_it_was_squeezed[-1] if before_it_was_squeezed else self.while_shut[0]


class JawOnThing:
    def __init__(self, jaw: int) -> None:
        self.latest = collections.deque(maxlen=HOLD_STEPS)
        self.pushes = collections.deque(maxlen=HOLD_STEPS)
        self.start_anew(jaw)

    def start_anew(self, jaw: int) -> None:
        self.holds = False
        self.holds_left = HOLDS_PER_CLOSING
        self.widest = self.narrowest = self.springs_back_to = self.held_at = jaw

    def follow(self, jaw: int, goal: int) -> None:
        self.latest.append(jaw)
        self.pushes.append(jaw - self.gentle_goal(goal))
        is_pressed = jaw - goal > GENTLE_SQUEEZE_TICKS
        if not is_pressed and jaw > self.narrowest + JAW_MOVED_TICKS:
            self.start_anew(min(jaw, goal))
        if is_pressed and not self.holds and self.holds_left and self.has_shut_on_something(jaw):
            self.holds, self.held_at = True, jaw
            self.holds_left -= 1
        if self.holds:
            self.check_it_stays(jaw)
        self.widest = max(self.widest, min(jaw, goal))
        if jaw < self.narrowest:
            self.narrowest = jaw
            self.springs_back_to = jaw + max(0, max(self.pushes) - GENTLE_SQUEEZE_TICKS)

    def closed_lately(self) -> int:
        return max(0, self.latest[0] - self.latest[-1] - SETTLE_TICKS)

    def gentle_goal(self, goal: int) -> int:
        return max(goal, self.latest[-1] - GENTLE_SQUEEZE_TICKS - self.closed_lately())

    def has_shut_on_something(self, jaw: int) -> bool:
        has_stopped = len(self.latest) == HOLD_STEPS and not self.closed_lately()
        return has_stopped and jaw <= self.springs_back_to + JAW_MOVED_TICKS and jaw < self.widest - JAW_MOVED_TICKS

    def check_it_stays(self, jaw: int) -> None:
        if abs(jaw - self.held_at) > HOLD_SHIFTS_TICKS:
            self.holds = False
            slipped_out = self.closed_lately() > SETTLE_TICKS
            if not slipped_out:
                self.holds_left = 0


class PatientDriver(Driver):
    def __init__(self, bus, calibration: dict, udp_port: int = PORT, log=None, patient: bool = True) -> None:
        super().__init__(bus, calibration, udp_port)
        self.log = log
        self.patient = patient
        self.steps_sent = self.steps_waited = 0
        self.measured = self.goal = self.told = self.volts = None
        self.way = None
        self.playback_place = None
        self.zeros = zeros_now()
        self.grip = Grip()
        self.stuck_opening = None
        self.jaw = None
        self.steps_since_torque_check = 0

    def read(self) -> list[int]:
        self.measured = super().read()
        return self.measured

    def read_volts(self) -> float:
        self.volts = super().read_volts()
        return self.volts

    def describe(self) -> str:
        return (
            f"goal {self.goal}  measured {self.measured}  supply {self.volts} V (lowest {self.lowest_volts} V)"
            f"  waited {self.steps_waited} steps for the arm or the supply"
        )

    def grip_gently(self, pose: list[int]) -> tuple[list[int], list[int]]:
        jaw = self.measured[JAW]
        self.jaw = self.jaw or JawOnThing(jaw)
        self.jaw.follow(jaw, pose[JAW])
        told = with_jaw(pose, self.jaw.gentle_goal(pose[JAW]))
        return told, with_jaw(pose, max(pose[JAW], jaw - GENTLE_SQUEEZE_TICKS)) if self.jaw.holds else pose

    def check_torque(self) -> None:
        self.steps_since_torque_check = 0
        self.check_all_hold(self.bus.sync_read("Torque_Enable", normalize=False, num_retry=PACKET_RETRIES))

    def hold_until_asked(self) -> None:
        self.stop_where_it_is()
        none_lost = [], []
        said, ask_again_at, have_moved = None, 0, set()
        presses_before = heard = self.stop.presses
        while True:
            torque = self.torque_now()
            if all(on == 0 for on in torque.values()):
                raise ServosRestarted
            limp, silent = lost = tuple([joint for joint in JOINTS if torque[joint] == state] for state in (0, None))
            self.leave_where_they_are(limp)
            have_moved.update(limp, silent)
            pressed_in_vain = lost != none_lost and self.stop.presses == presses_before + 1 > heard
            if lost != said or pressed_in_vain or time.perf_counter() >= ask_again_at:
                ask_for_a_hand(limp, silent, self.warmest())
                heard, ask_again_at = self.stop.presses, time.perf_counter() + ASK_AGAIN_SECONDS
                if said is None or (lost != said and lost == none_lost):
                    presses_before = heard
                said = lost
            presses = self.stop.presses - presses_before
            if presses >= 2:
                raise KeyboardInterrupt
            if presses and lost == none_lost:
                self.stop.presses = 1
                return self.go_on_from_here(have_moved)
            time.sleep(HOLD_CHECK_SECONDS)

    def go_on_from_here(self, have_moved: set[str]) -> None:
        here = self.read()
        if self.goal:
            self.goal = [now if joint in have_moved else goal for joint, now, goal in zip(JOINTS, here, self.goal)]

    def warmest(self) -> int | None:
        degrees = []
        for joint in JOINTS:
            with contextlib.suppress(Exception):
                degrees.append(self.read_one("Present_Temperature", joint))
        return max(degrees, default=None)

    def stop_where_it_is(self) -> None:
        for joint, told in zip(JOINTS, self.told or []):
            most = GENTLE_SQUEEZE_TICKS if joint == JOINTS[JAW] else WAITING_LAG_TICKS
            with contextlib.suppress(OSError, RuntimeError):
                here = self.read_one("Present_Position", joint)
                if abs(told - here) > most:
                    self.bus.write("Goal_Position", joint, min(max(told, here - most), here + most), normalize=False, num_retry=PACKET_RETRIES)

    def leave_where_they_are(self, limp: list[str]) -> None:
        # A motor that takes hold again turns to its last goal, so that must be where the joint has sagged to.
        for joint in limp:
            with contextlib.suppress(OSError, RuntimeError):
                here = self.read_one("Present_Position", joint)
                self.bus.write("Goal_Position", joint, here, normalize=False, num_retry=PACKET_RETRIES)

    def send_in_a_move(self, pose: list[int], may_hold: bool) -> list[int]:
        self.jaw = self.jaw if may_hold else None
        told, due = self.grip_gently(pose) if may_hold else (pose, pose)
        self.send_once(told, due)
        self.grip.follow(pose, self.measured)
        return due

    def send_once(self, pose: list[int], due: list[int] | None = None) -> None:
        self.let_go_if_asked_twice()
        self.told = pose
        super().send(pose, due)
        self.steps_sent += 1
        self.steps_since_torque_check += 1
        if self.steps_since_torque_check >= TORQUE_CHECK_STEPS:
            self.check_torque()
        if self.log and self.steps_sent % CONTROL_HZ == 0:
            write_log_line(self.log, self.describe())
        if REPORT_PROGRESS and self.steps_sent % (CONTROL_HZ // 2) == 0 and self.volts is not None:
            print(f"SUPPLY {self.volts:.1f} {self.lowest_volts:.1f}", flush=True)
            if self.playback_place:
                recording_seconds, duration = self.playback_place
                print(f"AT {recording_seconds:.2f} {duration:.2f}", flush=True)

    def send(self, pose: list[int], may_hold: bool = False) -> None:
        self.goal = pose
        pose = self.no_wider_than_it_gets(pose)
        try:
            due = self.send_in_a_move(pose, may_hold)
            steps_without_moving = steps_waited_for_supply = 0
            least_lag = math.inf
            while self.patient:
                lag, joint = farthest_off(self.measured, due)
                behind = lag > WAITING_LAG_TICKS
                supply_is_low = self.volts is not None and self.volts < WAITING_VOLTS
                wait_for_supply = supply_is_low and steps_waited_for_supply < MAX_SAG_WAIT_SECONDS * CONTROL_HZ
                if not behind and not wait_for_supply:
                    return
                if behind:
                    if lag < least_lag:
                        least_lag, steps_without_moving = lag, 0
                    else:
                        steps_without_moving += 1
                    if steps_without_moving >= STALL_SECONDS * CONTROL_HZ:
                        raise Blocked(f"{joint} has stopped {lag / TICKS_PER_DEGREE:.0f} degrees short of its goal")
                if wait_for_supply:
                    steps_waited_for_supply += 1
                self.steps_waited += 1
                due = self.send_in_a_move(pose, may_hold)
        except Exception as error:
            if self.stuck_opening is not None and isinstance(error, Blocked) and pose[JAW] - self.measured[JAW] > WAITING_LAG_TICKS:
                self.stuck_opening.append(self.measured[JAW] + SETTLE_TICKS)
            if self.log:
                write_log_line(self.log, f"FAILED with {type(error).__name__}: {error} | {self.describe()}")
            raise

    def no_wider_than_it_gets(self, pose: list[int]) -> list[int]:
        if not self.stuck_opening or len(self.stuck_opening) < 2:
            return pose
        return with_jaw(pose, min(pose[JAW], max(self.stuck_opening)))

    def rest_motors(self) -> list[int]:
        here = self.read()
        is_going_home = self.stuck_opening is not None
        if is_going_home and self.goal:
            here = with_jaw(here, min(here[JAW], max(self.goal[JAW], here[JAW] - GENTLE_SQUEEZE_TICKS)))
        for _ in range(round(REST_MOTORS_SECONDS * CONTROL_HZ)):
            self.send_once(here)
        return here

    def wait_for_arrival(self, pose: list[int]) -> None:
        pose = self.no_wider_than_it_gets(pose)
        for _ in range(round(MAX_ARRIVAL_SECONDS * CONTROL_HZ)):
            if farthest(self.measured, pose) <= SETTLE_TICKS:
                return
            self.send_once(pose)


def named(joints: list[str]) -> str:
    return " and ".join(filter(None, [", ".join(joints[:-1]), joints[-1]]))


def ask_for_a_hand(limp: list[str], silent: list[str], warmest: int | None) -> None:
    if not limp and not silent:
        print("All motors hold the arm again. Press Stop (Ctrl-C) once and it goes back to rest, twice and it lets go.", flush=True)
        return
    wrong = [f"{named(limp)} {'has' if len(limp) == 1 else 'have'} let go"] if limp else []
    wrong += [f"{named(silent)} {'does' if len(silent) == 1 else 'do'}n't answer"] if silent else []
    print(f"Stopped: {' and '.join(wrong)}. The other motors hold the arm where it is.", flush=True)
    warmth = "" if warmest is None else f" The warmest motor is at {warmest} degrees Celsius."
    print(f"Hold the arm with your hand, then press Stop (Ctrl-C) twice, and all motors let go.{warmth}", flush=True)


def hold_then_go_home(driver: PatientDriver, go_home: Callable[[], None]) -> None:
    while True:
        driver.hold_until_asked()
        print("Going back to rest...", flush=True)
        try:
            return go_home()
        except MotorLetGo:
            pass


def at_rest(pose: list[int], calibration: dict) -> bool:
    lift, elbow = JOINTS.index("shoulder_lift"), JOINTS.index("elbow_flex")
    return (
        pose[lift] - reference_ends("shoulder_lift", calibration)[0] <= REST_TOLERANCE_TICKS
        and reference_ends("elbow_flex", calibration)[1] - pose[elbow] <= REST_TOLERANCE_TICKS
    )


def rest_pose(calibration: dict) -> list[int]:
    return convert_ticks(to_ticks(REST, REFERENCE_CALIBRATION), REFERENCE_CALIBRATION, calibration)


def made_with(path: pathlib.Path) -> dict:
    with path.open() as file:
        for line in file:
            if not line.startswith("#"):
                break
            if line.startswith("# calibration: "):
                try:
                    calibration = json.loads(line.removeprefix("# calibration: "))
                except ValueError:
                    sys.exit(f"The calibration in the first lines of {path} cannot be read, so its poses are not known. The arm was not moved.")
                return calibration if set(JOINTS) <= set(calibration) else REFERENCE_CALIBRATION
    return REFERENCE_CALIBRATION


def on_this_arm(samples: list[tuple[float, list[float]]], before: dict, now: dict) -> list[tuple[float, list[float]]]:
    if before == now:
        return samples
    return [(sample_time, to_angles(convert_ticks(to_ticks(values, before), before, now), now)) for sample_time, values in samples]


def follow_patiently(driver: PatientDriver, path: list[list[int]], stop: StopRequests, move_name: str) -> tuple[int, Blocked | None]:
    sent = times_stuck = dropouts = 0
    has_to_rest = False
    while sent < len(path) - 1:
        if stop.presses >= 2:
            raise KeyboardInterrupt
        try:
            if has_to_rest:
                rested = driver.rest_motors()
                path[sent + 1 : sent + 1] = in_steps(rested, [path[sent]], step_for(ARRIVE_DEGREES_PER_SECOND))[1:]
                has_to_rest = False
            driver.send(path[sent + 1])
            sent += 1
        except ConnectionError:
            dropouts += 1
            if dropouts > MAX_DROPOUTS:
                raise
            driver.wait_for_contact()
        except Blocked as error:
            times_stuck += 1
            if times_stuck >= RETURN_TRIES:
                return sent, error
            print(f"Slow {move_name}: {error}. Resting the motors, then trying again...", flush=True)
            has_to_rest = True
    return sent, None


def fold_to_rest(driver: PatientDriver, start: list[int], calibration: dict, stop: StopRequests) -> list[int] | None:
    rest = rest_pose(calibration)
    path = [start] + glide_path(start, rest, FOLD_DEGREES_PER_SECOND)
    driver.way = path[::-1], len(path) - 1
    was_patient, driver.patient = driver.patient, True
    try:
        sent, error = follow_patiently(driver, path, stop, "folding to rest")
        if error:
            print(f"Could not fold the arm to rest: {error}. Putting it back where it was...", file=sys.stderr, flush=True)
            WayHome(driver, path, sent, stop).retrace(0)
            return None
        driver.wait_for_arrival(rest)
        return rest
    finally:
        driver.patient = was_patient


def side(value: int, reference: int) -> int:
    return (value > reference) - (value < reference)


def with_jaw(pose: list[int], jaw: int) -> list[int]:
    return [*pose[:JAW], jaw]


@dataclasses.dataclass
class Bends:
    upper_arm: float
    forearm: float
    fingers: float

    @classmethod
    def of(cls, pose: list[int], calibration: dict, zeros: dict[str, float]) -> "Bends":
        measured = to_angles(pose, calibration)
        lift, elbow, flex = (measured[JOINTS.index(joint)] + math.radians(zeros[joint]) for joint in BENDING_JOINTS)
        return cls(UPPER_ARM_AT_ZERO - lift, FOREARM_AT_ZERO - lift - elbow, FINGERS_AT_ZERO - lift - elbow - flex)

    def given_to(self, pose: list[int], calibration: dict, zeros: dict[str, float]) -> list[int] | None:
        lift = UPPER_ARM_AT_ZERO - self.upper_arm
        elbow = FOREARM_AT_ZERO - lift - self.forearm
        flex = FINGERS_AT_ZERO - lift - elbow - self.fingers
        wanted = to_angles(pose, calibration)
        for joint, bend in zip(BENDING_JOINTS, (lift, elbow, flex)):
            wanted[JOINTS.index(joint)] = bend - math.radians(zeros[joint])
        given = to_ticks(wanted, calibration)
        is_out_of_range = any(abs(a - b) > math.radians(0.2) for a, b in zip(to_angles(given, calibration)[:JAW], wanted))
        return None if is_out_of_range else with_jaw(given, pose[JAW])

    def wrist(self) -> tuple[float, float]:
        return (
            UPPER_ARM_METRES * math.cos(self.upper_arm) + FOREARM_METRES * math.cos(self.forearm),
            SHOULDER_METRES + UPPER_ARM_METRES * math.sin(self.upper_arm) + FOREARM_METRES * math.sin(self.forearm),
        )

    def fingers_point_up(self) -> bool:
        return math.sin(self.fingers) > 0.5

    def heights(self, roll: float, jaw: float) -> tuple[float, float, float]:
        _, wrist = self.wrist()
        elbow = SHOULDER_METRES + UPPER_ARM_METRES * math.sin(self.upper_arm)
        turn = jaw * JAW_SWING
        corners = list(GRIPPER_CORNERS_MILLIMETRES)
        for out, up, aside in JAW_CORNERS_FROM_ITS_HINGE_MILLIMETRES:
            ahead = JAW_HINGE_MILLIMETRES[0] + out * math.cos(turn) - up * math.sin(turn)
            corners.append((ahead, JAW_HINGE_MILLIMETRES[1] + out * math.sin(turn) + up * math.cos(turn), aside))
        level = math.cos(self.fingers)
        hand = min(
            ahead * math.sin(self.fingers) + level * (towards_jaw * math.cos(roll) + aside * math.sin(roll))
            for ahead, towards_jaw, aside in corners
        )
        return elbow, wrist, wrist + hand / 1000

    def with_wrist_at(self, out: float, up: float) -> "Bends | None":
        up -= SHOULDER_METRES
        reach = math.hypot(out, up)
        bend = (UPPER_ARM_METRES**2 + reach**2 - FOREARM_METRES**2) / (2 * UPPER_ARM_METRES * reach)
        if abs(bend) > 1:
            return None
        elbow_is_above = math.sin(self.upper_arm - self.forearm) >= 0
        upper_arm = math.atan2(up, out) + math.acos(bend) * (1 if elbow_is_above else -1)
        forearm = math.atan2(up - UPPER_ARM_METRES * math.sin(upper_arm), out - UPPER_ARM_METRES * math.cos(upper_arm))
        return Bends(upper_arm, forearm, self.fingers)


def heights_of(pose: list[int], calibration: dict, zeros: dict[str, float]) -> tuple[float, float, float]:
    *_, roll, jaw = to_angles(pose, calibration)
    return Bends.of(pose, calibration, zeros).heights(roll + math.radians(zeros["wrist_roll"]), jaw)


def too_low(pose: list[int], start: list[int], calibration: dict, zeros: dict[str, float]) -> bool:
    heights = zip(heights_of(pose, calibration, zeros), heights_of(start, calibration, zeros), ELBOW_WRIST_AND_HAND_CLEAR_METRES)
    return any(height < min(before, clear) - ROUNDING_METRES for height, before, clear in heights)


def dips_to_the_table(path: list[list[int]], calibration: dict, zeros: dict[str, float]) -> bool:
    for heights, clear in zip(zip(*(heights_of(pose, calibration, zeros) for pose in path)), ELBOW_WRIST_AND_HAND_CLEAR_METRES):
        highest_before = itertools.accumulate(heights, max)
        highest_after = reversed(list(itertools.accumulate(reversed(heights), max)))
        if any(height < min(clear, *peaks) - ROUNDING_METRES for height, *peaks in zip(heights, highest_before, highest_after)):
            return True
    return False


def backed_off(pose: list[int], calibration: dict, zeros: dict[str, float]) -> list[list[int]]:
    bends = Bends.of(pose, calibration, zeros)
    out, up = bends.wrist()
    away = -math.cos(bends.fingers), -math.sin(bends.fingers)
    rise = 0 if bends.fingers_point_up() else RISE_METRES
    path = [pose]
    for (along, upwards), metres in ((away, BACK_OFF_METRES), ((0, 1), rise)):
        for _ in range(round(metres / BACK_OFF_METRES_PER_STEP)):
            out, up = out + along * BACK_OFF_METRES_PER_STEP, up + upwards * BACK_OFF_METRES_PER_STEP
            moved = bends.with_wrist_at(out, up)
            reached = moved and moved.given_to(pose, calibration, zeros)
            if not reached or farthest(reached, path[-1]) > MOST_TICKS_PER_BACK_OFF_STEP or too_low(reached, pose, calibration, zeros):
                out, up = Bends.of(path[-1], calibration, zeros).wrist()
                break
            path.append(reached)
    return path[1:]


def in_steps(start: list[int], path: list[list[int]], max_step: int) -> list[list[int]]:
    steps = [start]
    for pose in path:
        while farthest(steps[-1], pose) > max_step:
            steps.append(step_toward(steps[-1], pose, max_step))
        steps.append(pose)
    return steps


def widest_clear(pose: list[int], jaw: int, start: list[int], calibration: dict, zeros: dict[str, float]) -> int:
    widest = pose[JAW]
    for wider in [*range(widest + JAW_SWEEP_TICKS, jaw, JAW_SWEEP_TICKS), jaw]:
        if too_low(with_jaw(pose, wider), start, calibration, zeros):
            break
        widest = max(widest, wider)
    return widest


def lifted(pose: list[int], start: list[int], calibration: dict, zeros: dict[str, float]) -> list[int]:
    if not too_low(pose, start, calibration, zeros):
        return pose
    high_enough = min(heights_of(start, calibration, zeros)[2], ELBOW_WRIST_AND_HAND_CLEAR_METRES[2]) + ROUNDING_METRES
    for ticks, *ways in itertools.product(range(4, MOST_TICKS_TO_LIFT, 4), *[(0, -1, 1)] * len(BENDING_JOINTS)):
        turns = dict(zip(BENDING_JOINTS, ways))
        turned = [tick + ticks * turns.get(joint, 0) for joint, tick in zip(JOINTS, pose)]
        is_in_reach = all(tick in (before, end) for before, tick, end in zip(pose, turned, clamp_to_range(turned, calibration)))
        if is_in_reach and not too_low(turned, start, calibration, zeros) and heights_of(turned, calibration, zeros)[2] >= high_enough:
            return turned
    return pose


class WayHome:
    def __init__(self, driver: PatientDriver, track: list[list[int]], sent: int, stop: StopRequests, straight: bool = False) -> None:
        self.driver, self.track, self.sent, self.stop = driver, track[: sent + 1], sent, stop
        self.home, self.straight = track[0], straight
        driver.stuck_opening = []
        self.taken_at = self.taken_from = self.opening = self.least_opening = None
        self.stages = [self.plan]

    def go(self) -> None:
        dropouts = times_stuck = 0
        while self.stages:
            try:
                self.stages[0]()
            except ConnectionError:
                dropouts += 1
                if dropouts > MAX_DROPOUTS:
                    raise
                self.driver.wait_for_contact()
                continue
            except Blocked as error:
                times_stuck += 1
                if times_stuck < RETURN_TRIES:
                    print(f"Slow getting back: {error}. Resting the motors, then trying again...", flush=True)
                    self.stages.insert(0, self.driver.rest_motors)
                    continue
                if self.stages[0] != self.put_back:
                    raise
                print(f"Could not put it back where it was taken: {error}. Letting go of it here...", file=sys.stderr, flush=True)
            if self.stages.pop(0) != self.driver.rest_motors:
                times_stuck = 0

    def plan(self) -> None:
        grip = self.driver.grip
        for _ in range(2):
            measured = self.driver.read()
            grip.follow(self.driver.goal or measured, measured)
        shut = to_ticks([0] * len(JOINTS), self.driver.calibration)[JAW]
        holds_something = grip.is_shut and grip.width > shut + JAW_MOVED_TICKS
        is_beside_rest = farthest(measured[:JAW], self.home[:JAW]) <= SHORTCUT_TICKS
        was_taken_elsewhere = grip.is_shut and farthest(grip.taken_from()[0][:JAW], self.home[:JAW]) > SHORTCUT_TICKS
        if is_beside_rest and not (was_taken_elsewhere and self.squeezes_something()):
            self.stages += [self.arrive]
        elif not grip.has_shut:
            if grip.began_to_shut():
                way = [self.back_off, self.go_straight] if self.straight else [self.open_up, self.retrace_with_the_jaw_open]
            else:
                way = [self.go_straight] if self.straight else [self.retrace_all]
            self.stages += [*way, self.arrive]
        elif holds_something or is_beside_rest:
            self.note_where_it_was_taken(grip)
            print("The gripper still holds something. Putting it back where it was taken...", flush=True)
            self.stages += [self.put_back, self.back_off, self.go_straight, self.arrive]
        else:
            self.stages += [self.back_off, self.go_straight, self.arrive]

    def squeezes_something(self) -> bool:
        jaw = self.driver.read()[JAW]
        time.sleep(0.1)
        return min(jaw, self.driver.read()[JAW]) > self.driver.goal[JAW] + SETTLE_TICKS

    def note_where_it_was_taken(self, grip: Grip) -> None:
        goal, self.taken_from = grip.taken_from()
        self.squeeze = max(grip.squeeze, grip.width_now - GENTLE_SQUEEZE_TICKS)
        open_places = [place for place in range(self.sent + 1) if self.track[place][JAW] > grip.width]
        self.taken_at = min(open_places or [0], key=lambda place: (farthest(self.track[place][:JAW], goal[:JAW]), -place))
        opening = self.track[self.taken_at][JAW]
        for place in range(self.taken_at, -1, -1):
            if self.track[place][JAW] < opening:
                break
            opening = self.track[place][JAW]
        self.opening, self.least_opening = max(opening, grip.width + LET_GO_TICKS), grip.width + JAW_MOVED_TICKS

    def start(self) -> list[int]:
        measured = self.driver.read()
        self.driver.steps_behind = 0
        goal = self.driver.goal or measured
        pose = [g if abs(g - m) <= WAITING_LAG_TICKS else m for g, m in zip(goal, measured)]
        squeezed = max(goal[JAW], measured[JAW] - GENTLE_SQUEEZE_TICKS)
        return with_jaw(pose, min(squeezed, max(pose[JAW], measured[JAW])))

    @contextlib.contextmanager
    def patiently(self):
        was_patient, self.driver.patient = self.driver.patient, True
        try:
            yield
        finally:
            self.driver.patient = was_patient

    def put_back(self) -> None:
        with self.patiently():
            pose = self.retrace(self.taken_at, lambda place: self.squeeze)
            for step in range(round(MAX_ARRIVAL_SECONDS * CONTROL_HZ)):
                places = list(zip(self.driver.measured, pose, self.taken_from))[:JAW]
                short = max(abs(here - min(max(here, min(goal, before)), max(goal, before))) for here, goal, before in places)
                if short <= PUT_BACK_TICKS and step >= CONTROL_HZ // 2:
                    return
                self.driver.send(pose)
            raise Blocked(f"the arm has stopped {short / TICKS_PER_DEGREE:.0f} degrees short of it")

    def retrace_all(self) -> None:
        self.retrace(0)

    def retrace_with_the_jaw_open(self) -> None:
        jaw, known = self.start()[JAW], (self.driver.calibration, self.driver.zeros)

        def jaw_at(place: int) -> int:
            there = with_jaw(self.track[place], min(self.track[place][JAW], jaw))
            return widest_clear(there, jaw, there, *known)

        self.retrace(0, jaw_at)

    def retrace(self, end: int, jaw_at: Callable[[int], int] | None = None) -> list[int]:
        driver, track = self.driver, self.track
        pose = self.start()
        measured = driver.measured
        jaw_at = jaw_at and functools.cache(jaw_at)
        if jaw_at:
            pose = with_jaw(pose, min(max(jaw_at(self.sent), min(pose[JAW], measured[JAW])), max(pose[JAW], measured[JAW])))
        passed = [place for place in range(end, self.sent) if farthest(track[place][:JAW], measured[:JAW]) <= SHORTCUT_TICKS]
        index = passed[0] if passed else self.sent
        blocked_goal = track[index]
        is_held = [abs(goal - position) > WAITING_LAG_TICKS for goal, position in zip(blocked_goal[:JAW], measured)]
        is_held.append(blocked_goal[JAW] - measured[JAW] > GENTLE_SQUEEZE_TICKS)

        def aim(place: int) -> list[int]:
            aims = [position if held else goal for goal, position, held in zip(track[place], measured, is_held)]
            return with_jaw(aims, jaw_at(place)) if jaw_at else aims

        def let_go_of_passed(place: int) -> None:
            for k, held in enumerate(is_held):
                low, high = sorted((measured[k], blocked_goal[k]))
                is_held[k] = held and place > end and low <= track[place][k] <= high

        let_go_of_passed(index)
        steps = 0
        while index > end or pose != aim(end):
            if self.stop.presses >= 2:
                raise KeyboardInterrupt
            steps += 1
            degrees_left = farthest(pose, aim(end)) / TICKS_PER_DEGREE
            ease_in = min(1, steps / (CONTROL_HZ / 2))
            max_step = step_for(min(driver.return_speed(), ARRIVE_DEGREES_PER_SECOND + 2 * degrees_left) * ease_in)
            while index > end and (pose == aim(index) or farthest(aim(index - 1), pose) <= max_step):
                index -= 1
                let_go_of_passed(index)
            self.sent = index
            pose = step_toward(pose, aim(index), max_step)
            driver.send(pose)
        return pose

    def open_up(self) -> None:
        pose = self.start()
        known = self.driver.calibration, self.driver.zeros
        end_of_jaw = to_ticks([1] * len(JOINTS), self.driver.calibration)[JAW]
        grip, measured = self.driver.grip, self.driver.measured[JAW]
        width, least = (measured, measured + JAW_MOVED_TICKS) if grip.began_to_shut() else (grip.width, self.least_opening or 0)
        opened = with_jaw(pose, min(end_of_jaw, max(pose[JAW], least)))
        start = with_jaw(pose, measured)
        opened = lifted(opened, start, *known)
        jaw = min(end_of_jaw, self.opening or max(opened[JAW], width + LET_GO_TICKS))
        wide_open = with_jaw(opened, widest_clear(opened, jaw, start, *known))
        self.back_away([with_jaw(opened, pose[JAW]), opened, wide_open])

    def back_off(self) -> None:
        self.open_up()
        self.back_away(backed_off(self.start(), self.driver.calibration, self.driver.zeros))

    def back_away(self, corners: list[list[int]]) -> None:
        error = self.follow(in_steps(self.start(), corners, step_for(FOLD_DEGREES_PER_SECOND)), "backing off")
        if error:
            print(f"Could not back off all the way: {error}.", file=sys.stderr, flush=True)

    def go_straight(self) -> None:
        pose = self.start()
        home = with_jaw(self.home, pose[JAW])
        leaning_back = [home[k] if joint == "shoulder_lift" else tick for k, (joint, tick) in enumerate(zip(JOINTS, pose))]
        for corners in ([home], [leaning_back, home]):
            path = [pose]
            for corner in corners:
                path += glide_path(path[-1], corner, FOLD_DEGREES_PER_SECOND)
            if not dips_to_the_table(path, self.driver.calibration, self.driver.zeros):
                break
        else:
            print("No way straight back to rest stays clear of the table. Going back the way it came instead...", flush=True)
            self.stages.insert(1, self.retrace_with_the_jaw_open)
            return
        for place in range(round(len(path) * JAW_CLOSES_AFTER), len(path)):
            path[place] = with_jaw(path[place], step_toward(path[place - 1], self.home, step_for(FOLD_DEGREES_PER_SECOND))[JAW])
        error = self.follow(path, "going back to rest")
        if error:
            print(f"Could not go straight back to rest: {error}. Going back the way it came instead...", file=sys.stderr, flush=True)
            self.stages.insert(1, self.retrace_with_the_jaw_open)
            return
        self.driver.wait_for_arrival(path[-1])

    def arrive(self) -> None:
        pose = self.start()
        error = self.follow(in_steps(pose, [self.home] * (CONTROL_HZ // 3), step_for(FOLD_DEGREES_PER_SECOND)), "closing the gripper")
        if error:
            raise error

    def follow(self, path: list[list[int]], move_name: str) -> Blocked | None:
        with self.patiently():
            sent, error = follow_patiently(self.driver, path, self.stop, move_name)
        self.track = [*self.track[: self.sent + 1], *path[: sent + 1]]
        self.sent = len(self.track) - 1
        return error


def release(bus) -> None:
    unconfirmed = list(JOINTS)
    deadline = time.perf_counter() + RELEASE_SECONDS
    while True:
        for joint in list(unconfirmed):
            try:
                bus.disable_torque(joint, num_retry=PACKET_RETRIES)
                unconfirmed.remove(joint)
            except Exception:
                pass
        if not unconfirmed or time.perf_counter() >= deadline:
            break
        time.sleep(0.2)
    try:
        bus.disconnect(disable_torque=False)
    except Exception:
        pass
    if unconfirmed:
        print(
            f"Could not confirm that torque is off on: {', '.join(unconfirmed)}.\n"
            "If the arm is stiff, unplug its power supply.",
            file=sys.stderr,
        )
    else:
        print("Torque is off; the arm is free to move by hand.")


def in_position_mode(bus) -> bool:
    modes = bus.sync_read("Operating_Mode", normalize=False, num_retry=PACKET_RETRIES)
    if all(mode == POSITION_MODE for mode in modes.values()):
        return True
    print("The servos are not in position mode. Run streamer/calibrate_leader.py first.", file=sys.stderr)
    return False


def switch_motors_on(bus, pose_now: list[int], stop: StopRequests) -> None:
    for joint, position in zip(JOINTS, pose_now):
        bus.write("Goal_Position", joint, position, normalize=False, num_retry=PACKET_RETRIES)
    signal.signal(signal.SIGINT, stop)
    bus.enable_torque(num_retry=PACKET_RETRIES)


def confirm_far_start(home: list[int], first_pose: list[int]) -> None:
    far_joints = {
        joint: (target - position) / TICKS_PER_DEGREE
        for joint, position, target in zip(JOINTS, home, first_pose)
        if abs(target - position) > FAR_START_TICKS
    }
    if not far_joints:
        return
    print("The recording starts with the arm in a different pose from the one it is in now:")
    for joint, degrees in far_joints.items():
        print(f"  {joint} has to turn {abs(degrees):.0f} degrees")
    print("The arm will move there slowly first. To avoid that, cancel and set those joints by hand.")
    input("Press Enter to go ahead, or Ctrl-C to cancel... ")


def play_track(driver: PatientDriver, track: list[list[int]], duration: float, speed: float, stop: StopRequests) -> tuple[int, bool]:
    steps_besides_recording = len(track) - 1 - math.ceil(duration / speed * CONTROL_HZ)
    sent = 0
    asked_to_stop = False
    try:
        for index in range(1, len(track)):
            if stop.presses:
                print("\nStopping early.")
                asked_to_stop = True
                break
            recording_seconds = max(index - steps_besides_recording, 0) / CONTROL_HZ * speed
            driver.playback_place = (min(recording_seconds, duration), duration)
            driver.send(track[index], may_hold=True)
            sent = index
            driver.way = track, sent
    except Blocked as error:
        print(f"\nStopped: {error}. Something may be in its way.", file=sys.stderr)
    except ConnectionError:
        print(f"\nStopped: the servos stopped answering {sent / CONTROL_HZ:.1f} s in.", file=sys.stderr)
        driver.wait_for_contact()
        print("They are answering again and still holding the arm.")
    driver.playback_place = None
    return sent, asked_to_stop


def supply_summary(driver: Driver) -> str:
    return (
        f"Supply voltage: {driver.volts_before_start:.1f} V before starting, {driver.lowest_volts:.1f} V at its"
        f" lowest reading (the servos cut out below {CUTOFF_VOLTS:.1f} V)."
    )


def play(
    bus,
    calibration: dict,
    samples: list[tuple[float, list[float]]],
    speed: float,
    udp_port: int = PORT,
    from_anywhere: bool = False,
) -> int:
    stop = StopRequests()
    old_handler = signal.getsignal(signal.SIGINT)
    motors_on = False
    driver = None
    try:
        if not in_position_mode(bus):
            return 1
        print("Fold the arm into its rest position, clear the space around it, and keep your hands off.")
        input("Press Enter to start (Ctrl-C sends it back to rest; Ctrl-C twice lets go at once)... ")

        driver = PatientDriver(bus, calibration, udp_port, patient=False)
        driver.stop = stop
        home = driver.read()
        driver.volts_before_start = driver.read_volts()
        is_folded = at_rest(home, calibration)
        if not is_folded and not from_anywhere:
            print(
                "The arm is not in its rest position, so there is nowhere safe to let go of it afterwards.\n"
                "Fold it all the way down (shoulder back, elbow closed) and run this again.",
                file=sys.stderr,
            )
            return 1
        driver.way = [home], 0
        try:
            if not is_folded:
                print("The arm is not folded at rest. Folding it there first, slowly...", flush=True)
                switch_motors_on(bus, home, stop)
                motors_on = True
                home = fold_to_rest(driver, home, calibration, stop)
                if home is None:
                    return 1

            started = samples[0][0]
            offsets = [sample_time - started for sample_time, _ in samples]
            targets = [to_ticks(values, calibration) for _, values in samples]
            duration = offsets[-1]
            track = build_track(home, targets, offsets, speed)
            confirm_far_start(home, targets[0])
            print(f"Playing {duration / speed:.1f} s of recording.")
            if not motors_on:
                switch_motors_on(bus, home, stop)
                motors_on = True

            sent, asked_to_stop = play_track(driver, track, duration, speed, stop)
            print("Going back to rest...")
            WayHome(driver, track, sent, stop, straight=asked_to_stop).go()
            print("Back at rest.")
            return 0 if sent == len(track) - 1 else 1
        except MotorLetGo:
            hold_then_go_home(driver, lambda: WayHome(driver, *driver.way, stop, straight=True).go())
            print("Back at rest.")
            return 1
    except KeyboardInterrupt:
        print("\nLetting go of the arm now." if motors_on else "\nCancelled; the arm was not moved.")
        return 1
    except EOFError:
        print("\nCancelled; letting go of the arm at rest." if motors_on else "\nCancelled; the arm was not moved.")
        return 1
    except ServosRestarted:
        print(
            "\nThe servos restarted in the middle of the move, which makes them let go of the arm.\n"
            "That is what a dip in their supply voltage does: the power supply could not deliver\n"
            "what the motors were drawing.",
            file=sys.stderr,
        )
        return 1
    except Blocked as error:
        print(f"\nCould not get back to rest: {error}. Letting go of the arm now.", file=sys.stderr)
        return 1
    except (ConnectionError, OSError):
        print("\nThe servos are not answering, so the arm cannot be driven back to rest.", file=sys.stderr)
        return 1
    finally:
        if driver and driver.lowest_volts is not None:
            print(supply_summary(driver))
        release(bus)
        signal.signal(signal.SIGINT, old_handler)


def recording_file(session: str | None) -> pathlib.Path:
    if session is None:
        recordings = sorted(RECORDINGS.glob("*.txt"), key=lambda path: path.stat().st_mtime)
        if not recordings:
            sys.exit(f"No recordings in {RECORDINGS}. Make one with streamer/record.py first.")
        return recordings[-1]
    path = pathlib.Path(session)
    return path if path.is_file() else RECORDINGS / f"{session.removesuffix('.txt')}.txt"


def main() -> int:
    parser = argparse.ArgumentParser(description="Play a recording back on the real SO-101 leader arm.")
    parser.add_argument("session", nargs="?", help="recording name or file (default: the newest one)")
    parser.add_argument("--speed", type=float, default=1, help="playback speed, at most 1 (default: 1)")
    parser.add_argument("--port", help="serial port of the arm (default: auto-detect)")
    parser.add_argument("--udp-port", type=int, default=PORT, help=f"UDP port on {HOST} the simulator listens on (default: {PORT})")
    parser.add_argument(
        "--from-anywhere",
        action="store_true",
        help="if the arm is not folded at rest, fold it there first instead of refusing to start",
    )
    args = parser.parse_args()
    if not 0 < args.speed <= 1:
        parser.error("--speed must be above 0 and at most 1")
    if not sys.stdout.isatty():
        global REPORT_PROGRESS
        sys.stdout, sys.stderr = NeverFailingOutput(sys.stdout), NeverFailingOutput(sys.stderr)
        REPORT_PROGRESS = True

    path = recording_file(args.session)
    if not may_move_arm(path):
        sys.exit(f"{path.stem} stays on the screen: it was not made on this arm by hand or with the sliders.")
    samples, before = load_session(path), made_with(path)
    print(f"Recording: {path}")

    try:
        bus, calibration = open_bus(args.port or find_port(), handshake=True)
    except (ConnectionError, RuntimeError) as error:
        sys.exit(f"Could not reach all six servos: {error}\nCheck power and cables, and that nothing else is using the arm.")
    samples = on_this_arm(samples, before, calibration)
    return play(bus, calibration, samples, args.speed, args.udp_port, args.from_anywhere)


if __name__ == "__main__":
    sys.exit(main())
