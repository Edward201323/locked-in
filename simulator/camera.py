import math

from menu_state import largest_difference, number, numbers

VIEWS_LOOK_AT = (0.07, 0.0, 0.12)


def degrees(radians: float) -> float:
    return math.degrees(radians)


VIEW_ANGLES_DEGREES = {"home": (-55, 17, 125), "front": (0, 12, 180), "side": (-90, 12, 90), "top": (-90, 89, 90)}


def check_looks_from(check, state, view, what):
    azimuth, elevation, heading = VIEW_ANGLES_DEGREES[view]
    a, e = math.radians(azimuth), math.radians(elevation)
    eye = [
        VIEWS_LOOK_AT[0] + math.cos(e) * math.cos(a),
        VIEWS_LOOK_AT[1] + math.cos(e) * math.sin(a),
        VIEWS_LOOK_AT[2] + math.sin(e),
    ]
    got = numbers(state, "eye")
    check(
        f"{what}: the camera is a metre from the arm, where that view puts it",
        largest_difference(got, eye) < 1e-6,
        f"eye {got}, wanted {[round(v, 4) for v in eye]}",
    )
    turned = (number(state, "heading_deg") - heading + 180) % 360 - 180
    check(
        f"{what}: it faces the arm",
        abs(turned) < 1e-6 and abs(number(state, "pitch_deg") + elevation) < 1e-6,
        f"heading {state['heading_deg']}, pitch {state['pitch_deg']}",
    )


def place_around_arm(state) -> tuple[float, float, float]:
    x, y, z = (a - b for a, b in zip(numbers(state, "eye"), VIEWS_LOOK_AT))
    return degrees(math.atan2(y, x)), degrees(math.atan2(z, math.hypot(x, y))), math.hypot(x, y, z)


def link_poses(state: dict, key: str = "arm_pose") -> dict:
    import check_fk
    *turns, gripper = numbers(state, key)
    return check_fk.link_poses([degrees(turn) for turn in turns] + [gripper])


def camera_in_gripper_axes(state: dict, traced: str = "") -> list:
    import numpy as np
    eye, gripper = Eye(state, traced), link_poses(state, "traced_joints" if traced else "arm_pose")["gripper_link"]
    return (
        [gripper[:3, :3].T @ (np.array(eye.at) / 100 - gripper[:3, 3])]
        + [gripper[:3, :3].T @ np.array(way) for way in (eye.forward, eye.up)]
    )


def all_close(got, wanted, within=1e-6) -> bool:
    return len(got) == len(wanted) and largest_difference(got, wanted) <= within


FIELD_OF_VIEW_DEGREES = 38
WRIST_FIELD_OF_VIEW_DEGREES = 60


def add(a, b, times=1): return [x + times * y for x, y in zip(a, b)]


def dot(a, b): return sum(x * y for x, y in zip(a, b))


def cross(a, b): return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


class Eye:
    def __init__(self, state: dict, traced: str = ""):
        heading, pitch, roll = (
            math.radians(number(state, f"{traced}{turn}_deg"))
            for turn in ("heading", "pitch", "roll")
        )
        self.at = [100 * v for v in numbers(state, f"{traced}eye")]
        self.forward = [math.cos(pitch) * math.cos(heading), math.cos(pitch) * math.sin(heading), math.sin(pitch)]
        level_right = [math.sin(heading), -math.cos(heading), 0]
        level_up = cross(level_right, self.forward)
        self.right = add([v * math.cos(roll) for v in level_right], level_up, math.sin(roll))
        self.up = add([v * math.cos(roll) for v in level_up], level_right, -math.sin(roll))
        self.width, self.height = number(state, "view_width"), numbers(state, "window")[1]
        field_of_view = WRIST_FIELD_OF_VIEW_DEGREES if state["from_wrist"] == "1" else FIELD_OF_VIEW_DEGREES
        self.points_per_slope = self.height / 2 / math.tan(math.radians(field_of_view / 2))

    def on_screen(self, point) -> list[float]:
        way = add(point, self.at, -1)
        each = self.points_per_slope / dot(way, self.forward)
        return [self.width / 2 + dot(way, self.right) * each, self.height / 2 - dot(way, self.up) * each]

    def ray(self, spot) -> list[float]:
        slopes = (spot[0] - self.width / 2) / self.points_per_slope, (self.height / 2 - spot[1]) / self.points_per_slope
        return add(add(self.forward, self.right, slopes[0]), self.up, slopes[1])


def turned_axes(turns) -> list:
    (cx, sx), (cy, sy), (cz, sz) = ((math.cos(math.radians(t)), math.sin(math.radians(t))) for t in turns)
    return [
        [cz * cy, sz * cy, -sy],
        [cz * sy * sx - sz * cx, sz * sy * sx + cz * cx, cy * sx],
        [cz * sy * cx + sz * sx, sz * sy * cx - cz * sx, cy * cx],
    ]
