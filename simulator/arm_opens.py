import math
import pathlib
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE / "tests")]
import arm_torques  # noqa: E402
import check_fk  # noqa: E402

WALL_THICKNESS = 0.004
HANDLE_BAR_FROM_EDGE, HANDLE_BAR_FROM_FACE = 0.010, 0.030
TABLE_TOP_BELOW_ARM_ORIGIN = -0.0024
SHOULDER_X = 0.0388
BETWEEN_FINGERTIPS_IN_GRIPPER = np.array([-0.003, 0, -0.092])
FULL_TORQUE_LAG_DEGREES = 10
STALL_TORQUES_AT_4_87_VOLTS = [1.83, 2.51, 1.83, 1.23, 1.23]
LAG_SECONDS = [0.13, 0.15, 0.13, 0.12, 0.12]
GRIPPER_AROUND_BAR, GRIPPER_ON_BAR = 0.245, 0.0245
STOPS_BEFORE_HANDLE = 0.05
GAP_TO_FIXED_FINGER_WHILE_OPEN = 0.006
RAISED_LIFT_ELBOW_WRIST = (-50, 70, 30)
STEP_SECONDS = dict(go=1.6, reach=1.0, close=0.6, pull=2.0, let_go=0.4, back=0.8)
SAMPLES_PER_SECOND = 50
FIRST_SAMPLE_SECONDS = 1000

ROBOT = ET.parse(check_fk.URDF).getroot()
SCALES_AND_OFFSETS = [check_fk.joint_map()[joint] for joint in check_fk.JOINTS]


class Thing:
    def __init__(
        self, shape: str, size, at, turn: float, opens: float, tilts, roll: float, hinge: str = "right", pull: float = 0
    ):
        self.shape, self.size, self.hinge = shape, size, hinge
        self.middle = np.array([*at, TABLE_TOP_BELOW_ARM_ORIGIN + size[2] / 2])
        self.turn = Rotation.from_euler("z", turn, degrees=True)
        self.opens = opens
        self.finger_tilt_when_shut, self.finger_tilt_when_open = tilts
        self.first_guess_of_wrist_roll = roll
        self.pull_newtons = pull

    def handle_bar(self, opened: float) -> tuple:
        middle_of_bar, along_bar = self.handle_bar_in_own_axes(opened)
        return self.middle + self.turn.apply(middle_of_bar), self.turn.apply(along_bar)

    def handle_bar_in_own_axes(self, opened: float) -> tuple:
        width, depth, height = self.size
        if self.shape == "cabinet_with_drawer":
            return np.array([-width / 2 - HANDLE_BAR_FROM_FACE - opened, 0, 0]), np.array([0, 1, 0])
        if self.shape == "cabinet_with_door":
            handle_side = 1 if self.hinge == "right" else -1
            hinge = np.array([-width / 2 + WALL_THICKNESS, -handle_side * depth / 2, 0])
            bar_when_shut = np.array(
                [-width / 2 - HANDLE_BAR_FROM_FACE, handle_side * (depth / 2 - HANDLE_BAR_FROM_EDGE), 0]
            )
            swing = Rotation.from_euler("z", handle_side * opened, degrees=True)
            return hinge + swing.apply(bar_when_shut - hinge), np.array([0, 0, 1])
        hinge = np.array([width / 2, 0, height / 2 - WALL_THICKNESS])
        bar_when_shut = np.array([-width / 2 + HANDLE_BAR_FROM_EDGE, 0, height / 2 + HANDLE_BAR_FROM_FACE])
        swing = Rotation.from_euler("y", opened, degrees=True)
        return hinge + swing.apply(bar_when_shut - hinge), np.array([0, 1, 0])

    def direction_of_pull(self, share: float) -> np.ndarray:
        here = self.handle_bar(self.opens * share)[0]
        a_little_further = self.handle_bar(self.opens * share + self.opens * 1e-3)[0]
        return (a_little_further - here) / np.linalg.norm(a_little_further - here)


def where_handle_is(shape: str, size, handle_at, turn: float, hinge: str = "right") -> tuple:
    at_origin = Thing(shape, size, (0, 0), turn, opens=0, tilts=(0, 0), roll=0, hinge=hinge)
    handle_from_middle, _ = at_origin.handle_bar(0)
    return float(handle_at[0] - handle_from_middle[0]), float(handle_at[1] - handle_from_middle[1])


def fingertip_frame(pose) -> tuple:
    gripper = check_fk.link_poses([*pose, GRIPPER_AROUND_BAR])["gripper_link"]
    rotation = gripper[:3, :3]
    between_tips = gripper[:3, 3] + rotation @ BETWEEN_FINGERTIPS_IN_GRIPPER
    pointing, opening_direction = -gripper[:3, 2], gripper[:3, 0]
    return between_tips, pointing, opening_direction


def pose_at_handle(thing: Thing, opened: float, distance_before: float, gripper: float, first_guess) -> list[float]:
    gap_to_fixed_finger = (
        GAP_TO_FIXED_FINGER_WHILE_OPEN * (gripper - GRIPPER_ON_BAR) / (GRIPPER_AROUND_BAR - GRIPPER_ON_BAR)
    )
    bar, along_bar = thing.handle_bar(opened)
    share = opened / thing.opens
    tilt = math.radians(
        thing.finger_tilt_when_shut + (thing.finger_tilt_when_open - thing.finger_tilt_when_shut) * share
    )

    def errors(pose):
        between_tips, pointing, opening_direction = fingertip_frame(pose)
        distance = between_tips + opening_direction * gap_to_fixed_finger + pointing * distance_before - bar
        tilt_error = math.asin(max(-1, min(1, pointing[2]))) - tilt
        return [*(10 * distance), tilt_error, opening_direction @ along_bar]

    found = least_squares(errors, first_guess, x_scale=20, ftol=1e-10, xtol=1e-10)
    assert found.cost < 1e-9, (thing.shape, opened, distance_before, found.x, found.cost)
    return list(found.x)


def motor_goals(pose, gripper: float, force_by_fingers=None) -> list[float]:
    model_angles = [
        math.radians(offset + scale * value) for (scale, offset), value in zip(SCALES_AND_OFFSETS, [*pose, gripper])
    ]
    torques = arm_torques.torques_at(ROBOT, model_angles)[:5]
    if force_by_fingers is not None:
        tiny_turn = 1e-3
        for joint in range(5):
            turned = list(pose)
            turned[joint] += tiny_turn
            fingers_moved = fingertip_frame(turned)[0] - fingertip_frame(pose)[0]
            torques[joint] += force_by_fingers @ fingers_moved / math.radians(tiny_turn)
    goals = [
        value + FULL_TORQUE_LAG_DEGREES * torque / stall_torque
        for value, torque, stall_torque in zip(pose, torques, STALL_TORQUES_AT_4_87_VOLTS)
    ]
    return [*goals, gripper]


def pose_moved_by_hand(pose, gripper: float, _force_by_fingers=None) -> list[float]:
    shut_on_air = GRIPPER_AROUND_BAR * (gripper - GRIPPER_ON_BAR) / (GRIPPER_AROUND_BAR - GRIPPER_ON_BAR)
    return [*pose, shut_on_air]


def smooth(share: float) -> float:
    return share * share * (3 - 2 * share)


def between(a, b, share: float) -> list[float]:
    return [start + (end - start) * share for start, end in zip(a, b)]


def opening(things: list, rest: list[float], before: float = 0.5, *, by_hand: bool = False) -> tuple[list, list]:
    recorded_pose = pose_moved_by_hand if by_hand else motor_goals
    poses = [list(rest)] * round(before * SAMPLES_PER_SECOND)
    let_go_seconds = []

    def move(seconds, pose_at_share):
        steps = round(seconds * SAMPLES_PER_SECOND)
        poses.extend(pose_at_share(smooth(n / steps)) for n in range(1, steps + 1))

    for thing in things:
        begin = poses[-1]
        bar, _ = thing.handle_bar(0)
        pan_to_bar = -math.degrees(math.atan2(bar[1], bar[0] - SHOULDER_X))
        pose = pose_at_handle(
            thing, 0, STOPS_BEFORE_HANDLE, GRIPPER_AROUND_BAR, [pan_to_bar, 0, 20, 20, thing.first_guess_of_wrist_roll]
        )
        before_handle = recorded_pose(pose, GRIPPER_AROUND_BAR)
        raised_clear_of_opened_things = [
            (begin[0] + before_handle[0]) / 2, *RAISED_LIFT_ELBOW_WRIST, before_handle[4], GRIPPER_AROUND_BAR,
        ]
        move(STEP_SECONDS["go"] / 2, lambda share: between(begin, raised_clear_of_opened_things, share))
        move(STEP_SECONDS["go"] / 2, lambda share: between(raised_clear_of_opened_things, before_handle, share))

        def follow_handle(opened, distance_before, gripper, force_by_fingers=None):
            nonlocal pose
            pose = pose_at_handle(thing, opened, distance_before, gripper, pose)
            return recorded_pose(pose, gripper, force_by_fingers)

        def pull_open(share):
            force = thing.direction_of_pull(share) * thing.pull_newtons
            return follow_handle(thing.opens * share, 0, GRIPPER_ON_BAR, force)

        def close_gripper(share):
            return follow_handle(0, 0, GRIPPER_AROUND_BAR + (GRIPPER_ON_BAR - GRIPPER_AROUND_BAR) * share)

        def open_gripper(share):
            return follow_handle(thing.opens, 0, GRIPPER_ON_BAR + (GRIPPER_AROUND_BAR - GRIPPER_ON_BAR) * share)

        move(STEP_SECONDS["reach"], lambda share: follow_handle(0, STOPS_BEFORE_HANDLE * (1 - share), GRIPPER_AROUND_BAR))
        move(STEP_SECONDS["close"], close_gripper)
        move(STEP_SECONDS["pull"], pull_open)
        move(STEP_SECONDS["let_go"], open_gripper)
        let_go_seconds.append(len(poses) / SAMPLES_PER_SECOND)
        move(STEP_SECONDS["back"], lambda share: follow_handle(thing.opens, STOPS_BEFORE_HANDLE * share, GRIPPER_AROUND_BAR))

    return samples_of(poses, [0] * 5 if by_hand else LAG_SECONDS), let_go_seconds


def samples_of(poses: list, lead_seconds: list[float]) -> list:
    samples = []
    for n, pose in enumerate(poses):
        earlier, later = poses[max(n - 1, 0)], poses[min(n + 1, len(poses) - 1)]
        ahead_of_lag = [
            value + lead * (b - a) * SAMPLES_PER_SECOND / 2
            for value, a, b, lead in zip(pose, earlier, later, lead_seconds)
        ]
        seconds = FIRST_SAMPLE_SECONDS + n / SAMPLES_PER_SECOND
        samples.append((seconds, [*(math.radians(degrees) for degrees in ahead_of_lag), pose[5]]))
    return samples
