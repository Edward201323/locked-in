"""Recordings in which the SO-101 presses a push button, flips a switch and turns a knob.

For test_controls.py and for the film. As in arm_opens.py nothing is asked of the program. Lengths are in metres, turns in degrees, and a pose is as in a
recording: degrees for the five joints of the arm, and 0 to 1 for the gripper.
"""
import math

import numpy as np
from scipy.optimize import least_squares

import arm_opens as A
import check_fk

BASE_HIGH, BASE_AROUND = 0.020, 0.010
TIP, SIDE_OF_FINGER = np.array([-0.0095, -0.0009, -0.1045]), np.array([-0.0105, -0.0009, -0.1045])
SHUT_DEGREES, SQUEEZE_DEGREES, JAW_METRES_PER_DEGREE = -10, 8, 0.0018
ABOVE, HALF_FINGER = 0.03, 0.004
RATE = 50
RESISTANCE = {"button": 3.8, "switch": 1.84, "knob": 0.01}
USUAL = {"button": 0.022, "switch": 0.0175, "knob": 0.019}


class Control:
    """One on the table. `at` is the middle of its base, and its front looks along its own -x."""

    def __init__(self, kind: str, at, turn: float, size: float = None, resistance: float = None):
        self.kind, self.at, self.turn = kind, (float(at[0]), float(at[1])), float(turn)
        self.size, self.resistance = size or USUAL[kind], resistance or RESISTANCE[kind]

    @property
    def line(self) -> float:
        """The way from the arm's shoulder to it, in radians."""
        return math.atan2(self.at[1], self.at[0] - A.SHOULDER)

    @property
    def travel(self) -> float: return 0.0043 / 0.022 * self.size

    @property
    def high(self) -> float:
        """How far what moves stands out of the base."""
        return {"button": self.travel + 0.003, "switch": self.size, "knob": 0.75 * self.size}[self.kind]

    def in_room(self, x: float, y: float, above_base: float) -> np.ndarray:
        turn = math.radians(self.turn)
        return np.array([self.at[0] + x * math.cos(turn) - y * math.sin(turn), self.at[1] + x * math.sin(turn) + y * math.cos(turn), A.TABLE_UNDER_ARM + BASE_HIGH + above_base])


def spot(away: float, degrees: float, turned: float = 0) -> tuple:
    """A place so far from the arm's shoulder along a line that is turned to the left, and the turn of a thing there whose front looks at the arm, or beside it by so much."""
    line = math.radians(degrees)
    return (round(A.SHOULDER + away * math.cos(line), 3), round(away * math.sin(line), 3)), degrees + turned


def gripper_at(jaw_degrees: float) -> float:
    scale, offset = A.MAP[5]
    return (jaw_degrees - offset) / scale


def reaching(place, yaw: float, holds, line: float, begin) -> list[float]:
    """The pose with that point of the gripper there. The fingers point down, and open along `yaw`."""
    outward, across = np.array([math.cos(line), math.sin(line), 0]), np.array([-math.sin(yaw), math.cos(yaw), 0])

    def off(pose):
        link = check_fk.expected([*pose, 0])["gripper_link"]
        return [*(10 * (link[:3, 3] + link[:3, :3] @ holds - place)), link[:3, 2] @ outward, link[:3, 0] @ across]
    found = least_squares(off, begin, x_scale=20, ftol=1e-12, xtol=1e-12)
    assert found.cost < 1e-9, (place, yaw, found.x, found.cost)
    return list(found.x)


class Move:
    def __init__(self, to, yaw, holds, seconds, jaw=SHUT_DEGREES, force=(0, 0, 0)):
        self.to, self.yaw, self.holds, self.seconds, self.jaw, self.force = np.array(to), yaw, np.array(holds), seconds, jaw, np.array(force, dtype=float)


def press(one: Control) -> list:
    over, down = one.in_room(0, 0, one.high), np.array([0, 0, -1])
    bottom = over + down * (one.travel + 0.003)
    force = 1.6 * one.resistance * down
    return [Move(over - down * ABOVE, one.line, TIP, 1.6), Move(over - down * 0.004, one.line, TIP, 0.6), Move(bottom, one.line, TIP, 0.8, force=force),
            Move(bottom, one.line, TIP, 0.6, force=force), Move(over - down * ABOVE, one.line, TIP, 0.8)]


def flip(one: Control, on: bool = True) -> list:
    way, swing, radius = 1 if on else -1, math.radians(13), max(0.005, 0.3 * one.size) / 2
    deep = min(0.016, one.size - 0.0015)
    low, high, pivot = one.high - deep, one.high + 0.01, one.high - 1.25 * one.size
    lever = low + deep / 2 - pivot
    begins = -way * (math.sin(swing) * 1.25 * one.size + radius + HALF_FINGER + 0.006)
    ends = way * (math.sin(0.7 * swing) * lever - radius - HALF_FINGER)
    yaw = one.line + math.remainder(math.radians(one.turn) - one.line, 2 * math.pi) + math.pi / 2
    push = one.resistance * (one.in_room(way, 0, 0) - one.in_room(0, 0, 0))
    return [Move(one.in_room(begins, 0, high), yaw, SIDE_OF_FINGER, 1.6), Move(one.in_room(begins, 0, low), yaw, SIDE_OF_FINGER, 1), Move(one.in_room(begins, 0, low), yaw, SIDE_OF_FINGER, 0.3),
            Move(one.in_room(ends, 0, low), yaw, SIDE_OF_FINGER, 1.6, force=push), Move(one.in_room(ends, 0, low), yaw, SIDE_OF_FINGER, 0.6), Move(one.in_room(ends, 0, high), yaw, SIDE_OF_FINGER, 0.8)]


def turn(one: Control, degrees: float) -> list:
    """Clockwise from above."""
    radius, way = one.size / 2, -math.radians(degrees)
    begins, touching = one.line - way / 2, SHUT_DEGREES + 2 * radius / JAW_METRES_PER_DEGREE
    wide, tight = min(100, touching + 20), touching - SQUEEZE_DEGREES
    at = one.in_room(0, 0, 0.003)
    above, held = at + np.array([0, 0, ABOVE]), np.array([-0.0079 + radius, TIP[1], TIP[2]])
    loose = held + np.array([0.004, 0, 0])
    return [Move(above, begins, loose, 1.6, wide), Move(at, begins, loose, 0.8, wide), Move(at, begins, held, 0.8, tight), Move(at, begins, held, 0.3, tight), Move(at, begins + way, held, 1.6, tight),
            Move(at, begins + way, held, 0.2, tight), Move(at, begins + way, loose, 0.6, wide), Move(above, begins + way, loose, 0.8, wide)]


def using(jobs: list, rest: list[float], before: float = 0.5) -> tuple[list, list]:
    """The samples of a recording that goes from one thing to the next, and for each the seconds between which the arm is at it. A job is a thing and its moves."""
    poses, spans = [list(rest)] * round(before * RATE), []
    for one, moves in jobs:
        begin, last, pose = poses[-1], None, [-math.degrees(one.line), 0, 20, 70, 0]
        began = len(poses)
        for move in moves:
            steps = round(move.seconds * RATE)
            if last is None:
                pose = reaching(move.to, move.yaw, move.holds, one.line, pose)
                there = A.with_sag(pose, gripper_at(move.jaw))
                raised = [(begin[0] + there[0]) / 2, *A.RAISED, (begin[4] + there[4]) / 2, there[5]]
                for a, b in ((begin, raised), (raised, there)):
                    poses.extend([x + (y - x) * A.smooth(n / steps) for x, y in zip(a, b)] for n in range(1, steps + 1))
            else:
                for n in range(1, steps + 1):
                    share = A.smooth(n / steps)
                    mixed = lambda name: getattr(last, name) + (getattr(move, name) - getattr(last, name)) * share
                    pose = reaching(mixed("to"), mixed("yaw"), mixed("holds"), one.line, pose)
                    poses.append(A.with_sag(pose, gripper_at(mixed("jaw")), mixed("force")))
            last = move
        spans.append((began / RATE, len(poses) / RATE))
    samples = []
    for n, pose in enumerate(poses):
        earlier, later = poses[max(n - 1, 0)], poses[min(n + 1, len(poses) - 1)]
        led = [value + lag * (b - a) * RATE / 2 for value, a, b, lag in zip(pose, earlier, later, A.LAGS_BY)]
        samples.append((1000 + n / RATE, [*(math.radians(angle) for angle in led), pose[5]]))
    return samples, spans
