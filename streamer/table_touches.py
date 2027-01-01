#!/usr/bin/env python3
import dataclasses
import pathlib
import struct
import xml.etree.ElementTree as ET

import numpy as np

from stream_angles import JOINTS

SIMULATOR = pathlib.Path(__file__).resolve().parent.parent / "simulator"
URDF = SIMULATOR / "model" / "so101_new_calib.urdf"
JOINT_MAP = SIMULATOR / "joint_map.txt"
TIP = "gripper_frame_link"
TOUCHING_LINKS = ("gripper_link", "moving_jaw_so101_v1_link")
LIFT, ELBOW, FLEX, ROLL = (JOINTS.index(name) for name in ("shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"))
FOUND = ("shoulder_lift", "elbow_flex", "wrist_flex")
MOST_DEGREES = {"shoulder_lift": 98, "elbow_flex": 80, "wrist_flex": 96}

ROLL_UNSURE, TILT_UNSURE, HEIGHT_UNSURE = 15.0, 0.5, 1.0
TOUCH_MM = 1.2


def numbers(text: str) -> np.ndarray:
    return np.array([float(word) for word in text.split()])


def turn_of(rpy: np.ndarray) -> np.ndarray:
    (cr, cp, cy), (sr, sp, sy) = np.cos(rpy), np.sin(rpy)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def turns_about(axis: np.ndarray, degrees: np.ndarray) -> np.ndarray:
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    radians = np.radians(degrees)[:, None, None]
    return np.eye(3) + np.sin(radians) * cross + (1 - np.cos(radians)) * (cross @ cross)


def outermost(points: np.ndarray, directions: int = 3000) -> np.ndarray:
    random = np.random.default_rng(1).normal(size=(directions, 3))
    return points[np.unique(np.concatenate([(points @ part.T).argmax(0) for part in np.array_split(random, 20)]))]


class ArmShape:
    def __init__(self) -> None:
        root = ET.parse(URDF).getroot()
        self.joint_above = {}
        for joint in root.findall("joint"):
            origin, axis = joint.find("origin"), joint.find("axis")
            self.joint_above[joint.find("child").get("link")] = (
                JOINTS.index(joint.get("name")) if joint.get("type") == "revolute" else None,
                joint.find("parent").get("link"),
                1000 * numbers(origin.get("xyz")),
                turn_of(numbers(origin.get("rpy"))),
                numbers(axis.get("xyz")) if axis is not None else None,
            )
        links = {link.get("name"): link for link in root.findall("link")}
        self.touching = {name: outermost(self.corners(links[name])) for name in TOUCHING_LINKS}
        self.foot = self.corners(links["base_link"])[:, 2].min()

    @staticmethod
    def corners(link) -> np.ndarray:
        points = []
        for visual in link.findall("visual"):
            data = (URDF.parent / visual.find("geometry/mesh").get("filename")).read_bytes()
            count = struct.unpack("<I", data[80:84])[0]
            triangle = np.dtype([("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("rest", "<u2")])
            mesh = np.frombuffer(data, triangle, count, 84)["corners"].reshape(-1, 3)
            origin = visual.find("origin")
            points.append(mesh @ turn_of(numbers(origin.get("rpy"))).T + numbers(origin.get("xyz")))
        return 1000 * np.unique(np.concatenate(points).round(4), axis=0)

    def places(self, links: tuple[str, ...], poses: np.ndarray) -> list[tuple[np.ndarray, np.ndarray]]:
        known = {}

        def place(link: str) -> tuple[np.ndarray, np.ndarray]:
            if link not in self.joint_above:
                return np.zeros((len(poses), 3)), np.broadcast_to(np.eye(3), (len(poses), 3, 3))
            if link not in known:
                joint, parent, origin, turn, axis = self.joint_above[link]
                at, turned = place(parent)
                at, turned = at + turned @ origin, turned @ turn
                known[link] = at, turned if joint is None else turned @ turns_about(axis, poses[:, joint])
            return known[link]

        return [place(link) for link in links]

    def lowest_points(self, poses: np.ndarray) -> np.ndarray:
        poses = np.atleast_2d(poses)
        lowest = np.full((len(poses), 3), np.inf)
        for corners, (at, turned) in zip(self.touching.values(), self.places(TOUCHING_LINKS, poses)):
            heights = at[:, 2, None] + turned[:, 2] @ corners.T
            points = at + np.einsum("ijk,ik->ij", turned, corners[heights.argmin(1)])
            lower = points[:, 2] < lowest[:, 2]
            lowest[lower] = points[lower]
        return lowest - [0, 0, self.foot]

    def heights(self, poses: np.ndarray) -> np.ndarray:
        return self.lowest_points(poses)[:, 2]

    def reach(self, poses: np.ndarray) -> np.ndarray:
        (tip, _), (wrist, _) = self.places((TIP, "gripper_link"), poses)
        shoulder = self.joint_above["shoulder_link"][2][:2]
        out = tip[:, :2] - shoulder
        radius = np.linalg.norm(out, axis=1)
        ahead = ((tip - wrist)[:, :2] * out).sum(1) / np.maximum(radius, 1e-6)
        return np.stack([radius, tip[:, 2] - self.foot, np.degrees(np.arctan2(ahead, (wrist - tip)[:, 2]))], 1)

    def way_down(self, spot: "Spot", heights: np.ndarray, jaw: float) -> np.ndarray | None:
        poses = np.zeros((len(heights), len(JOINTS)))
        poses[:] = spot.pan, -20, 40, 60, spot.roll, jaw
        wanted = np.stack([np.full(len(heights), spot.radius), heights, np.full(len(heights), spot.lean)], 1).astype(float)
        bending = [LIFT, ELBOW, FLEX]
        for _ in range(60):
            miss = wanted - self.reach(poses)
            if np.abs(miss).max() < 1e-6:
                break
            slopes = np.empty((len(heights), 3, 3))
            for column, joint in enumerate(bending):
                step = np.zeros(len(JOINTS))
                step[joint] = 0.01
                slopes[:, :, column] = (self.reach(poses + step) - self.reach(poses - step)) / 0.02
            slopes += 1e-9 * np.eye(3)
            poses[:, bending] += np.clip(np.linalg.solve(slopes, miss[:, :, None])[:, :, 0], -8, 8)
        bends = all((np.abs(poses[:, JOINTS.index(joint)]) < most).all() for joint, most in MOST_DEGREES.items())
        return poses if bends and np.abs(wanted - self.reach(poses)).max() < 1e-3 else None


@dataclasses.dataclass(frozen=True)
class Spot:
    pan: float
    radius: float
    lean: float
    roll: float


@dataclasses.dataclass
class Fit:
    off: np.ndarray
    unsure: np.ndarray
    misfit: float
    gaps: np.ndarray
    covariance: np.ndarray


def prior(unsure: tuple[float, float, float]) -> np.ndarray:
    return np.array([*unsure, ROLL_UNSURE, TILT_UNSURE, TILT_UNSURE, HEIGHT_UNSURE])


def gaps(shape: ArmShape, touches: np.ndarray, off: np.ndarray) -> np.ndarray:
    poses = touches.copy()
    poses[:, [LIFT, ELBOW, FLEX, ROLL]] += off[:4]
    x, y, z = shape.lowest_points(poses).T
    return z - (off[6] + np.radians(off[4]) * x + np.radians(off[5]) * y)


def slopes(shape: ArmShape, touches: np.ndarray, off: np.ndarray) -> np.ndarray:
    columns = []
    for k, step in enumerate((0.3, 0.3, 0.3, 1.0, 0.1, 0.1, 0.1)):
        more = np.zeros(7)
        more[k] = step
        columns.append((gaps(shape, touches, off + more) - gaps(shape, touches, off - more)) / (2 * step))
    return np.stack(columns, 1)


def fit(shape: ArmShape, touches: np.ndarray, unsure: np.ndarray) -> Fit:
    weights = np.diag(1 / unsure**2)
    best = None
    for roll in (0.0, 15.0, -15.0):
        off = np.zeros(7)
        off[3] = roll if unsure[3] > 1 else 0
        for _ in range(15):
            jacobian, left = slopes(shape, touches, off), gaps(shape, touches, off)
            information = jacobian.T @ jacobian / TOUCH_MM**2 + weights
            move = np.linalg.solve(information, -jacobian.T @ left / TOUCH_MM**2 - weights @ off)
            off = off + move * min(1, 10 / np.abs(move).max())
            if np.abs(move).max() < 1e-3:
                break
        left = gaps(shape, touches, off)
        misfit = float((left**2).sum() / TOUCH_MM**2 + off @ weights @ off)
        if best is None or misfit < best.misfit:
            covariance = np.linalg.inv(information)
            best = Fit(off, np.sqrt(np.diag(covariance)), misfit, left, covariance)
    return best


def read_joint_map(path: pathlib.Path) -> tuple[np.ndarray, np.ndarray]:
    rows = {}
    for line in path.read_text().splitlines():
        if line.strip() and not line.startswith("#"):
            joint, scale, offset = line.split()
            rows[joint] = float(scale), float(offset)
    scales, offsets = zip(*(rows[joint] for joint in JOINTS))
    return np.array(scales), np.array(offsets)
