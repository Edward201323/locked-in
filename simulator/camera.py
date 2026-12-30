import math

from menu_state import number, numbers

LOOKED_AT = (0.07, 0.0, 0.12)


def degrees(radians: float) -> float:
    return math.degrees(radians)


VIEWS = {"home": (-55, 17, 125), "front": (0, 12, 180), "side": (-90, 12, 90), "top": (-90, 89, 90)}  # azimuth, elevation, heading


def looks_from(check, state, view, what):
    azimuth, elevation, heading = VIEWS[view]
    a, e = math.radians(azimuth), math.radians(elevation)
    eye = [LOOKED_AT[0] + math.cos(e) * math.cos(a), LOOKED_AT[1] + math.cos(e) * math.sin(a), LOOKED_AT[2] + math.sin(e)]
    got = numbers(state, "eye")
    check(f"{what}: the camera is a metre from the arm, where that view puts it",
      max(abs(g - w) for g, w in zip(got, eye)) < 1e-6, f"eye {got}, wanted {[round(v, 4) for v in eye]}")
    turned = (number(state, "heading_deg") - heading + 180) % 360 - 180
    check(f"{what}: it faces the arm", abs(turned) < 1e-6 and abs(number(state, "pitch_deg") + elevation) < 1e-6,
      f"heading {state['heading_deg']}, pitch {state['pitch_deg']}")


def circling(state) -> tuple[float, float, float]:
    """How far round the arm the camera is and how far above it, in degrees, and how far away."""
    x, y, z = (a - b for a, b in zip(numbers(state, "eye"), LOOKED_AT))
    return degrees(math.atan2(y, x)), degrees(math.atan2(z, math.hypot(x, y))), math.hypot(x, y, z)


def links(state: dict, key: str = "arm_pose") -> dict:
    """Where every link of the arm is at that pose, worked out without the simulator."""
    import check_fk
    *turns, gripper = numbers(state, key)
    return check_fk.expected([degrees(turn) for turn in turns] + [gripper])


def on_gripper(state: dict, traced: str = "") -> list:
    """The camera in the axes of gripper_link: its place in metres, the way it looks, and up in its picture. With "traced_", that of the
    traced picture, on the gripper as that picture has it."""
    import numpy as np
    eye, gripper = Eye(state, traced), links(state, "traced_joints" if traced else "arm_pose")["gripper_link"]
    return [gripper[:3, :3].T @ (np.array(eye.at) / 100 - gripper[:3, 3])] + [gripper[:3, :3].T @ np.array(way) for way in (eye.forward, eye.up)]


def close_to(got, wanted, within=1e-6) -> bool:
    return len(got) == len(wanted) and max(abs(g - w) for g, w in zip(got, wanted)) <= within


FIELD_OF_VIEW = 38  # degrees, from top to bottom
WRIST_FIELD_OF_VIEW = 60


def plus(a, b, times=1): return [x + times * y for x, y in zip(a, b)]


def along(a, b): return sum(x * y for x, y in zip(a, b))


def across(a, b): return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


class Eye:
    """The camera of a state, to work out by itself where a point of the room is on screen. Lengths are in centimetres."""

    def __init__(self, state: dict, traced: str = ""):
        heading, pitch, roll = (math.radians(number(state, f"{traced}{turn}_deg")) for turn in ("heading", "pitch", "roll"))
        self.at = [100 * v for v in numbers(state, f"{traced}eye")]
        self.forward = [math.cos(pitch) * math.cos(heading), math.cos(pitch) * math.sin(heading), math.sin(pitch)]
        level_right = [math.sin(heading), -math.cos(heading), 0]
        level_up = across(level_right, self.forward)
        self.right = plus([v * math.cos(roll) for v in level_right], level_up, math.sin(roll))
        self.up = plus([v * math.cos(roll) for v in level_up], level_right, -math.sin(roll))
        self.width, self.height = number(state, "view_width"), numbers(state, "window")[1]
        self.points_per_slope = self.height / 2 / math.tan(math.radians((WRIST_FIELD_OF_VIEW if state["from_wrist"] == "1" else FIELD_OF_VIEW) / 2))

    def on_screen(self, point) -> list[float]:
        way = plus(point, self.at, -1)
        each = self.points_per_slope / along(way, self.forward)
        return [self.width / 2 + along(way, self.right) * each, self.height / 2 - along(way, self.up) * each]

    def ray(self, spot) -> list[float]:
        slopes = (spot[0] - self.width / 2) / self.points_per_slope, (self.height / 2 - spot[1]) / self.points_per_slope
        return plus(plus(self.forward, self.right, slopes[0]), self.up, slopes[1])


def turned_axes(turns) -> list:
    """The axes of a part in the room, after its turns about the room's x, then y, then z."""
    (cx, sx), (cy, sy), (cz, sz) = ((math.cos(math.radians(t)), math.sin(math.radians(t))) for t in turns)
    return [[cz * cy, sz * cy, -sy], [cz * sy * sx - sz * cx, sz * sy * sx + cz * cx, cy * sx], [cz * sy * cx + sz * sx, sz * sy * cx - cz * sx, cy * cx]]
