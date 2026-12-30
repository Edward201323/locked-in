import math

import numpy as np
from scipy.optimize import least_squares

import check_fk
from arm_opens import (
    LAG_SECONDS,
    RAISED_LIFT_ELBOW_WRIST,
    SAMPLES_PER_SECOND,
    SCALES_AND_OFFSETS,
    SHOULDER_X,
    TABLE_TOP_BELOW_ARM_ORIGIN,
    between,
    motor_goals,
    samples_of,
    smooth,
)

BASE_HEIGHT = 0.020
FINGERTIP_IN_GRIPPER = np.array([-0.0095, -0.0009, -0.1045])
FINGER_SIDE_IN_GRIPPER = np.array([-0.0105, -0.0009, -0.1045])
FIXED_FINGER_FACE_IN_GRIPPER_X = -0.0079
HALF_FINGER = 0.004
JAW_SHUT_DEGREES, JAW_SQUEEZE_DEGREES, JAW_WIDEST_USED_DEGREES = -10, 8, 100
JAW_METRES_PER_DEGREE = 0.0018
WAITS_ABOVE = 0.03
USUAL_RESISTANCE = {"button": 3.8, "switch": 1.84, "knob": 0.01}
USUAL_SIZE = {"button": 0.022, "switch": 0.0175, "knob": 0.019}
SWITCH_TILT = math.radians(13)
UP, DOWN = np.array([0, 0, 1]), np.array([0, 0, -1])


class Control:
    def __init__(self, kind: str, at, turn: float, size: float = None, resistance: float = None):
        self.kind, self.at, self.turn = kind, (float(at[0]), float(at[1])), float(turn)
        self.size = size or USUAL_SIZE[kind]
        self.resistance = resistance or USUAL_RESISTANCE[kind]

    @property
    def direction_from_shoulder(self) -> float:
        return math.atan2(self.at[1], self.at[0] - SHOULDER_X)

    @property
    def button_travel(self) -> float:
        return 0.0043 / 0.022 * self.size

    @property
    def height_above_base(self) -> float:
        return {"button": self.button_travel + 0.003, "switch": self.size, "knob": 0.75 * self.size}[self.kind]

    def in_room(self, x: float, y: float, above_base: float) -> np.ndarray:
        turn = math.radians(self.turn)
        return np.array([
            self.at[0] + x * math.cos(turn) - y * math.sin(turn),
            self.at[1] + x * math.sin(turn) + y * math.cos(turn),
            TABLE_TOP_BELOW_ARM_ORIGIN + BASE_HEIGHT + above_base,
        ])


def place_from_shoulder(distance_from_shoulder: float, degrees_to_left: float, turned_from_arm: float = 0) -> tuple:
    direction = math.radians(degrees_to_left)
    at = (
        round(SHOULDER_X + distance_from_shoulder * math.cos(direction), 3),
        round(distance_from_shoulder * math.sin(direction), 3),
    )
    return at, degrees_to_left + turned_from_arm


def gripper_at(jaw_degrees: float) -> float:
    scale, offset = SCALES_AND_OFFSETS[5]
    return (jaw_degrees - offset) / scale


def pose_pointing_down(
    place, fingers_open_along: float, point_in_gripper, direction: float, first_guess
) -> list[float]:
    outward = np.array([math.cos(direction), math.sin(direction), 0])
    across_opening = np.array([-math.sin(fingers_open_along), math.cos(fingers_open_along), 0])

    def errors(pose):
        gripper = check_fk.link_poses([*pose, 0])["gripper_link"]
        distance = gripper[:3, 3] + gripper[:3, :3] @ point_in_gripper - place
        return [*(10 * distance), gripper[:3, 2] @ outward, gripper[:3, 0] @ across_opening]

    found = least_squares(errors, first_guess, x_scale=20, ftol=1e-12, xtol=1e-12)
    assert found.cost < 1e-9, (place, fingers_open_along, found.x, found.cost)
    return list(found.x)


class Move:
    def __init__(
        self, to, fingers_open_along: float, point_in_gripper, seconds: float,
        jaw_degrees: float = JAW_SHUT_DEGREES, force=(0, 0, 0),
    ):
        self.to = np.array(to)
        self.fingers_open_along = fingers_open_along
        self.point_in_gripper = np.array(point_in_gripper)
        self.seconds = seconds
        self.jaw_degrees = jaw_degrees
        self.force = np.array(force, dtype=float)

    def on_the_way_from(self, previous: "Move", share: float) -> "Move":
        def mixed(name: str):
            start, end = getattr(previous, name), getattr(self, name)
            return start + (end - start) * share

        return Move(
            mixed("to"), mixed("fingers_open_along"), mixed("point_in_gripper"), self.seconds, mixed("jaw_degrees"),
            mixed("force"),
        )


def press(button: Control) -> list:
    top = button.in_room(0, 0, button.height_above_base)
    pressed = top + DOWN * (button.button_travel + 0.003)
    force = 1.6 * button.resistance * DOWN

    def tip_to(place, seconds, force=(0, 0, 0)):
        return Move(place, button.direction_from_shoulder, FINGERTIP_IN_GRIPPER, seconds, force=force)

    return [
        tip_to(top - DOWN * WAITS_ABOVE, 1.6),
        tip_to(top - DOWN * 0.004, 0.6),
        tip_to(pressed, 0.8, force),
        tip_to(pressed, 0.6, force),
        tip_to(top - DOWN * WAITS_ABOVE, 0.8),
    ]


def flip(switch: Control, on: bool = True) -> list:
    direction, lever_radius = 1 if on else -1, max(0.005, 0.3 * switch.size) / 2
    finger_reaches_down = min(0.016, switch.size - 0.0015)
    beside_lever, over_lever = switch.height_above_base - finger_reaches_down, switch.height_above_base + 0.01
    pivot = switch.height_above_base - 1.25 * switch.size
    finger_above_pivot = beside_lever + finger_reaches_down / 2 - pivot
    starts_at = -direction * (math.sin(SWITCH_TILT) * 1.25 * switch.size + lever_radius + HALF_FINGER + 0.006)
    ends_at = direction * (math.sin(0.7 * SWITCH_TILT) * finger_above_pivot - lever_radius - HALF_FINGER)

    arm_direction = switch.direction_from_shoulder
    turn_seen_from_arm = math.remainder(math.radians(switch.turn) - arm_direction, 2 * math.pi)
    fingers_open_along = arm_direction + turn_seen_from_arm + math.pi / 2
    push = switch.resistance * (switch.in_room(direction, 0, 0) - switch.in_room(0, 0, 0))

    def finger_to(x, height, seconds, force=(0, 0, 0)):
        return Move(switch.in_room(x, 0, height), fingers_open_along, FINGER_SIDE_IN_GRIPPER, seconds, force=force)

    return [
        finger_to(starts_at, over_lever, 1.6),
        finger_to(starts_at, beside_lever, 1),
        finger_to(starts_at, beside_lever, 0.3),
        finger_to(ends_at, beside_lever, 1.6, push),
        finger_to(ends_at, beside_lever, 0.6),
        finger_to(ends_at, over_lever, 0.8),
    ]


def turn(knob: Control, degrees_clockwise: float) -> list:
    radius, turn_radians = knob.size / 2, -math.radians(degrees_clockwise)
    begins = knob.direction_from_shoulder - turn_radians / 2
    ends = begins + turn_radians
    jaw_touching = JAW_SHUT_DEGREES + 2 * radius / JAW_METRES_PER_DEGREE
    wide, tight = min(JAW_WIDEST_USED_DEGREES, jaw_touching + 20), jaw_touching - JAW_SQUEEZE_DEGREES
    around_knob = knob.in_room(0, 0, 0.003)
    above_knob = around_knob + UP * WAITS_ABOVE
    held = np.array([FIXED_FINGER_FACE_IN_GRIPPER_X + radius, FINGERTIP_IN_GRIPPER[1], FINGERTIP_IN_GRIPPER[2]])
    loose = held + np.array([0.004, 0, 0])
    return [
        Move(above_knob, begins, loose, 1.6, wide),
        Move(around_knob, begins, loose, 0.8, wide),
        Move(around_knob, begins, held, 0.8, tight),
        Move(around_knob, begins, held, 0.3, tight),
        Move(around_knob, ends, held, 1.6, tight),
        Move(around_knob, ends, held, 0.2, tight),
        Move(around_knob, ends, loose, 0.6, wide),
        Move(above_knob, ends, loose, 0.8, wide),
    ]


def shares(seconds: float) -> list[float]:
    steps = round(seconds * SAMPLES_PER_SECOND)
    return [smooth(n / steps) for n in range(1, steps + 1)]


def recording_of(jobs: list, rest: list[float], before: float = 0.5) -> tuple[list, list]:
    poses, spans = [list(rest)] * round(before * SAMPLES_PER_SECOND), []

    def pose_for(control: Control, move: Move, first_guess) -> list[float]:
        return pose_pointing_down(
            move.to, move.fingers_open_along, move.point_in_gripper, control.direction_from_shoulder, first_guess
        )

    for control, (approach, *moves) in jobs:
        begin, began = poses[-1], len(poses)
        pose = pose_for(control, approach, [-math.degrees(control.direction_from_shoulder), 0, 20, 70, 0])
        above_control = motor_goals(pose, gripper_at(approach.jaw_degrees))
        raised = [
            (begin[0] + above_control[0]) / 2, *RAISED_LIFT_ELBOW_WRIST, (begin[4] + above_control[4]) / 2,
            above_control[5],
        ]
        for start, end in ((begin, raised), (raised, above_control)):
            poses.extend(between(start, end, share) for share in shares(approach.seconds))
        previous = approach
        for move in moves:
            for share in shares(move.seconds):
                now = move.on_the_way_from(previous, share)
                pose = pose_for(control, now, pose)
                poses.append(motor_goals(pose, gripper_at(now.jaw_degrees), now.force))
            previous = move
        spans.append((began / SAMPLES_PER_SECOND, len(poses) / SAMPLES_PER_SECOND))
    return samples_of(poses, LAG_SECONDS), spans
