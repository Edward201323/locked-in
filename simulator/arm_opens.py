"""Recordings in which the SO-101 opens a box with a lid, a cabinet with a door or one with a drawer by its handle.

For test_openables.py and for the film. Nothing is asked of the program: where the handles are comes from the measures of the things, where the fingers are
from check_fk.py, and how far the arm's own weight pulls each joint down from tests/arm_torques.py. Lengths are in metres, and a pose is as in a recording:
degrees for the five joints of the arm, and 0 to 1 for the gripper.
"""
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

WALL = 0.004
BAR_FROM_EDGE, BAR_STANDS_OUT = 0.010, 0.030  # To the middle of the handle's bar.
TABLE_UNDER_ARM = -0.0024  # The top of the usual table, seen from the zero of the arm's own model.
SHOULDER = 0.0388  # Ahead of that zero.
BETWEEN_FINGERS = np.array([-0.003, 0, -0.092])  # In the gripper's axes: the bar's middle when the tips hold it.
FULL_DEGREES = 10  # So far behind its goal a motor does all it can,
STALLS_AT = [1.83, 2.51, 1.83, 1.23, 1.23]  # which is so many N m for each joint, at 4.87 V (src/arm_motors.h).
LAGS_BY = [0.13, 0.15, 0.13, 0.12, 0.12]  # Seconds that each comes late when it moves: 0.1 as it is damped, and the rest for its own speed.
OPEN, SHUT, BEFORE_HANDLE = 0.245, 0.0245, 0.05  # The gripper around the bar and on it, and how far back the arm waits.
CLEAR = 0.006  # Between the bar and where the finger that does not move will hold it, while the gripper is open.
RAISED = (-50, 70, 30)  # Shoulder lift, elbow and wrist flex.
SECONDS = dict(go=1.6, reach=1.0, close=0.6, pull=2.0, let_go=0.4, back=0.8)

ROBOT = ET.parse(check_fk.URDF).getroot()
MAP = [check_fk.joint_map()[joint] for joint in check_fk.JOINTS]


class Thing:
    """One that opens, standing on the table in front of the arm, and how the arm goes about it. Its turn is about z, in degrees."""

    def __init__(self, shape: str, size, at, turn: float, opens: float, tilts, roll: float, hinge: str = "right", pull: float = 0):
        self.shape, self.size, self.opens, self.tilts, self.roll, self.hinge, self.pull = shape, size, opens, tilts, roll, hinge, pull
        self.middle, self.turn = np.array([*at, TABLE_UNDER_ARM + size[2] / 2]), Rotation.from_euler("z", turn, degrees=True)

    def handle(self, opened: float) -> tuple:
        """The middle of its bar, and the way along the bar, when it is so far open: in metres or in degrees."""
        wide, deep, high = self.size
        if self.shape == "cabinet_with_drawer":
            at, along = np.array([-wide / 2 - BAR_STANDS_OUT - opened, 0, 0]), np.array([0, 1, 0])
        elif self.shape == "cabinet_with_door":
            side = 1 if self.hinge == "right" else -1
            pivot, shut = np.array([-wide / 2 + WALL, -side * deep / 2, 0]), np.array([-wide / 2 - BAR_STANDS_OUT, side * (deep / 2 - BAR_FROM_EDGE), 0])
            at, along = pivot + Rotation.from_euler("z", side * opened, degrees=True).apply(shut - pivot), np.array([0, 0, 1])
        else:
            pivot, shut = np.array([wide / 2, 0, high / 2 - WALL]), np.array([-wide / 2 + BAR_FROM_EDGE, 0, high / 2 + BAR_STANDS_OUT])
            at, along = pivot + Rotation.from_euler("y", opened, degrees=True).apply(shut - pivot), np.array([0, 1, 0])
        return self.middle + self.turn.apply(at), self.turn.apply(along)


def where_handle_is(shape: str, size, handle_at, turn: float, hinge: str = "right") -> tuple:
    """Where the middle of the thing is, seen from above, when its handle is there."""
    at, _ = Thing(shape, size, (0, 0), turn, 0, (0, 0), 0, hinge).handle(0)
    return float(handle_at[0] - at[0]), float(handle_at[1] - at[1])


def fingers(pose) -> tuple:
    """The place between the finger tips, the way they point, and the way they open."""
    link = check_fk.expected([*pose, OPEN])["gripper_link"]
    return link[:3, 3] + link[:3, :3] @ BETWEEN_FINGERS, -link[:3, 2], link[:3, 0]


def reaching(thing: Thing, opened: float, back: float, gripper: float, begin) -> list[float]:
    """The pose in which the bar is between the fingers and across them, or so far in front of them. Without what the arm sags."""
    clear = CLEAR * (gripper - SHUT) / (OPEN - SHUT)

    (bar, along), share = thing.handle(opened), opened / thing.opens
    tilt = math.radians(thing.tilts[0] + (thing.tilts[1] - thing.tilts[0]) * share)

    def off(pose):
        between, pointing, opening = fingers(pose)
        return [*(10 * (between + opening * clear + pointing * back - bar)), math.asin(max(-1, min(1, pointing[2]))) - tilt, opening @ along]
    found = least_squares(off, begin, x_scale=20, ftol=1e-10, xtol=1e-10)
    assert found.cost < 1e-9, (thing.shape, opened, back, found.x, found.cost)
    return list(found.x)


def with_sag(pose, gripper: float, pull=None) -> list[float]:
    """The goals with which the arm gets to that pose, in spite of its weight and of a thing that it pulls with so many newtons."""
    angles = [math.radians(offset + scale * value) for (scale, offset), value in zip(MAP, [*pose, gripper])]
    torques = arm_torques.torques_at(ROBOT, angles)[:5]
    if pull is not None:
        tiny = 1e-3
        for k in range(5):
            moved = list(pose)
            moved[k] += tiny
            torques[k] += pull @ (fingers(moved)[0] - fingers(pose)[0]) / math.radians(tiny)
    return [value + FULL_DEGREES * torque / most for value, torque, most in zip(pose, torques, STALLS_AT)] + [gripper]


def smooth(share: float) -> float: return share * share * (3 - 2 * share)


def opening(things: list, rest: list[float], before: float = 0.5, takes: dict = SECONDS, by_hand: bool = False) -> tuple[list, list]:
    """The samples of a recording that opens them one after the other, and for each the second at which it has let go. By hand they are the angles of
    the arm that is moved there, whose gripper shuts on air, and not goals for its motors."""
    aim = (lambda pose, gripper, pull=None: [*pose, OPEN * (gripper - SHUT) / (OPEN - SHUT)]) if by_hand else with_sag
    kRate = 50
    poses, let_go = [list(rest)] * round(before * kRate), []

    def go(seconds, pose_at):
        steps = round(seconds * kRate)
        poses.extend(pose_at(smooth(n / steps)) for n in range(1, steps + 1))

    for thing in things:
        (bar, _), begin = thing.handle(0), poses[-1]
        pan = -math.degrees(math.atan2(bar[1], bar[0] - SHOULDER))
        at = reaching(thing, 0, BEFORE_HANDLE, OPEN, [pan, 0, 20, 20, thing.roll])
        there = aim(at, OPEN)
        # Drawn in and up on the way, so as not to touch what it has opened before.
        raised = [(begin[0] + there[0]) / 2, *RAISED, there[4], OPEN]
        go(takes["go"] / 2, lambda share: [a + (b - a) * share for a, b in zip(begin, raised)])
        go(takes["go"] / 2, lambda share: [a + (b - a) * share for a, b in zip(raised, there)])

        def follow(opened, back, gripper, pull=None):
            nonlocal at
            at = reaching(thing, opened, back, gripper, at)
            return aim(at, gripper, pull)

        def pulled(share):
            here, further = thing.handle(thing.opens * share)[0], thing.handle(thing.opens * share + thing.opens * 1e-3)[0]
            way = (further - here) / np.linalg.norm(further - here)
            return follow(thing.opens * share, 0, SHUT, way * thing.pull)
        go(takes["reach"], lambda share: follow(0, BEFORE_HANDLE * (1 - share), OPEN))
        go(takes["close"], lambda share: follow(0, 0, OPEN + (SHUT - OPEN) * share))
        go(takes["pull"], pulled)
        go(takes["let_go"], lambda share: follow(thing.opens, 0, SHUT + (OPEN - SHUT) * share))
        let_go.append(len(poses) / kRate)
        go(takes["back"], lambda share: follow(thing.opens, BEFORE_HANDLE * share, OPEN))

    samples = []
    for n, pose in enumerate(poses):
        earlier, later = poses[max(n - 1, 0)], poses[min(n + 1, len(poses) - 1)]
        led = pose[:5] if by_hand else [value + lag * (b - a) * kRate / 2 for value, a, b, lag in zip(pose, earlier, later, LAGS_BY)]
        samples.append((1000 + n / kRate, [*(math.radians(turn) for turn in led), pose[5]]))
    return samples, let_go
