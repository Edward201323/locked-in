#!/usr/bin/env python3
import argparse
import concurrent.futures
import copy
import dataclasses
import hashlib
import json
import pathlib
import struct
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import minimize
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

HERE = pathlib.Path(__file__).resolve().parent
MODEL = HERE.parent / "model"
FILE = MODEL / "cables.txt"
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
CABLES = JOINTS[:5]
LINKS = ("base_link", "shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_link", "gripper_link", "moving_jaw_so101_v1_link")
PIECES = 16
PLUG_MM = np.array([-1.6, 5.2, -19.3])
HALF_RIBBON_MM = 1.95
BEYOND_ENDS = np.radians(1)
FIELD_STEP_MM, FIELD_MARGIN_MM = 0.5, 12.0


def rows_by_joint(file: pathlib.Path) -> dict[str, list[float]]:
    rows = [line.split() for line in file.read_text().splitlines() if line.strip() and not line.startswith("#")]
    return {joint: [float(number) for number in numbers] for joint, *numbers in rows}


JOINT_MAP = rows_by_joint(HERE.parent / "joint_map.txt")
CALIBRATION = rows_by_joint(HERE.parent.parent / "streamer" / "reference_calibration.txt")
SCALE, OFFSET = np.array([JOINT_MAP[joint] for joint in JOINTS]).T
HALF_TRAVEL = np.array([(CALIBRATION[joint][3] - CALIBRATION[joint][2]) * 180 / 4095 for joint in CABLES[:4]])
ENDS_LOW, ENDS_HIGH = (np.radians([*(OFFSET[:4] + side * HALF_TRAVEL), OFFSET[4] + np.degrees(roll)]) for side, roll in ((-1, -2.74), (1, 2.84)))
FOLDED = np.radians(np.array([1.58, -93.28, 95.60, 78.73, 86.37, 0.13]) * SCALE + OFFSET)


def frame(element) -> np.ndarray:
    matrix = np.eye(4)
    if element is None:
        return matrix
    matrix[:3, 3] = [1000 * float(v) for v in element.get("xyz", "0 0 0").split()]
    matrix[:3, :3] = Rotation.from_euler("xyz", [float(v) for v in element.get("rpy", "0 0 0").split()]).as_matrix()
    return matrix


@dataclasses.dataclass
class Joint:
    from_parent: np.ndarray
    axis: np.ndarray
    low: float
    high: float


ROBOT = ET.parse(MODEL / "so101_new_calib.urdf").getroot()
JOINT = {}
for _joint in ROBOT.findall("joint"):
    if _joint.get("name") in JOINTS:
        _axis = np.array([float(v) for v in _joint.find("axis").get("xyz").split()])
        _limit = _joint.find("limit")
        JOINT[_joint.get("name")] = Joint(frame(_joint.find("origin")), _axis / np.linalg.norm(_axis), float(_limit.get("lower")), float(_limit.get("upper")))
VISUALS = [
    (link.get("name"), visual.find("geometry/mesh").get("filename").split("/")[-1], frame(visual.find("origin")))
    for link in ROBOT.findall("link") for visual in link.findall("visual")
]
SERVO = {link: at for link, mesh, at in VISUALS if mesh.startswith("sts3215")}


def turned(joint: str, angles) -> np.ndarray:
    angles = np.atleast_1d(angles)
    turns = np.tile(np.eye(4), (len(angles), 1, 1))
    turns[:, :3, :3] = Rotation.from_rotvec(JOINT[joint].axis * angles[:, None]).as_matrix()
    return JOINT[joint].from_parent @ turns


def poses_of_links(angles: np.ndarray) -> np.ndarray:
    angles = np.atleast_2d(angles)
    out = np.tile(np.eye(4), (len(angles), len(LINKS), 1, 1))
    for i, joint in enumerate(JOINTS):
        out[:, i + 1] = out[:, i] @ turned(joint, angles[:, i])
    return out


class Field:
    def __init__(self, link: str):
        rng = np.random.default_rng(1)
        fields = []
        parts = [(mesh, at) for name, mesh, at in VISUALS if name == link]
        surfaces = []
        for mesh, at in parts:
            data = (MODEL / "assets" / mesh).read_bytes()
            count = struct.unpack("<I", data[80:84])[0]
            triangles = np.frombuffer(data[84 : 84 + 50 * count], np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))["v"].reshape(-1, 3, 3) * 1000.0
            triangles = triangles @ at[:3, :3].T + at[:3, 3]
            normal = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
            area = np.linalg.norm(normal, axis=1) / 2
            good = area > 1e-8
            triangles, normal, area = triangles[good], normal[good] / (2 * area[good, None]), area[good]
            of = np.repeat(np.arange(len(area)), np.floor(area / 0.16 + rng.random(len(area))).astype(int))
            u, v = rng.random((2, len(of)))
            over = u + v > 1
            u[over], v[over] = 1 - u[over], 1 - v[over]
            a, b, c = triangles[of].transpose(1, 0, 2)
            surfaces.append((a + (b - a) * u[:, None] + (c - a) * v[:, None], normal[of]))
        self.low = np.min([s[0].min(0) for s in surfaces], axis=0) - FIELD_MARGIN_MM
        high = np.max([s[0].max(0) for s in surfaces], axis=0) + FIELD_MARGIN_MM
        self.shape = np.ceil((high - self.low) / FIELD_STEP_MM).astype(int) + 1
        axes = [self.low[k] + FIELD_STEP_MM * np.arange(self.shape[k]) for k in range(3)]
        points = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
        for surface, normals in surfaces:
            away, nearest = cKDTree(surface).query(points, k=6, workers=6)
            side = np.einsum("ijk,ijk->ij", points[:, None] - surface[nearest], normals[nearest])
            inside = (side < 0).sum(1) >= 5
            fields.append(np.where(inside, -away[:, 0], away[:, 0]))
        self.values = np.min(fields, axis=0).reshape(self.shape).astype(np.float32)

    def at(self, points: np.ndarray, slopes: bool = False):
        shape = points.shape[:-1]
        flat = (points.reshape(-1, 3) - self.low) / FIELD_STEP_MM
        held = np.clip(flat, 0, self.shape - 1.001)
        outside = (flat - held) * FIELD_STEP_MM
        cell = held.astype(np.int32)
        part = held - cell
        corner = cell[:, 0] * self.shape[1] * self.shape[2] + cell[:, 1] * self.shape[2] + cell[:, 2]
        flatValues = self.values.reshape(-1)
        dx, dy = self.shape[1] * self.shape[2], self.shape[2]
        c = [flatValues[corner + i * dx + j * dy + k] for i in (0, 1) for j in (0, 1) for k in (0, 1)]
        x, y, z = part.T
        x0, x1 = [c[i] * (1 - z) + c[i + 1] * z for i in (0, 2)], [c[i] * (1 - z) + c[i + 1] * z for i in (4, 6)]
        near, far = x0[0] * (1 - y) + x0[1] * y, x1[0] * (1 - y) + x1[1] * y
        beyond = np.linalg.norm(outside, axis=1)
        height = near * (1 - x) + far * x + beyond
        if not slopes:
            return height.reshape(shape)
        slope = np.empty((len(flat), 3))
        slope[:, 0] = far - near
        slope[:, 1] = (x0[1] - x0[0]) * (1 - x) + (x1[1] - x1[0]) * x
        dz = [c[i + 1] - c[i] for i in (0, 2, 4, 6)]
        slope[:, 2] = (dz[0] * (1 - y) + dz[1] * y) * (1 - x) + (dz[2] * (1 - y) + dz[3] * y) * x
        slope /= FIELD_STEP_MM
        isOut = beyond > 1e-9
        slope[isOut] = outside[isOut] / beyond[isOut, None]
        return height.reshape(shape), slope.reshape(points.shape)


_FIELDS = {}


def field(link: int) -> Field:
    if link not in _FIELDS:
        shapes = b"".join((MODEL / "assets" / mesh).read_bytes() + at.tobytes() for name, mesh, at in VISUALS if name == LINKS[link])
        kept = pathlib.Path(tempfile.gettempdir()) / f"so101-field-{hashlib.sha256(shapes).hexdigest()[:16]}-{FIELD_STEP_MM}.npz"
        if kept.exists():
            stored = np.load(kept)
            made = Field.__new__(Field)
            made.low, made.shape, made.values = stored["low"], stored["shape"], stored["values"]
        else:
            made = Field(LINKS[link])
            np.savez(kept, low=made.low, shape=made.shape, values=made.values)
        _FIELDS[link] = made
    return _FIELDS[link]


NEED_MM = HALF_RIBBON_MM + 0.35
NEAR_MM = 9.0
WIRE_RADIUS_MM, BETWEEN_WIRES_MM, PLUG_HOLDS_MM = 0.65, 1.3, 1.5
SHARES = np.array([0.35, 0.5, 0.7, 0.9] + [1.0] * (PIECES - 8) + [0.9, 0.7, 0.5, 0.35])
SHARES /= SHARES.sum()
SAMPLES = np.array([(piece, share) for piece in range(PIECES) for share in np.arange(0.0625, 1, 0.125)])
NAMED = {
    "folded": FOLDED,
    "photo": np.radians([0, -60, 36.6, -55.3, 15, 2.2]),
    "reaching": np.radians([17.2, 14.4, -17.9, 36.4, 15, 51.1]),
    "up": np.radians([0, -8.5, -86.6, 2, 60.8, 26.7]),
    "down": np.radians([-34.4, -25.7, 33.7, 65, -25.1, 63.3]),
}


def surface_points(link: int, count: int) -> np.ndarray:
    f = field(link)
    near = np.argwhere(np.abs(f.values) < 0.5 * FIELD_STEP_MM)
    return f.low + FIELD_STEP_MM * near[np.random.default_rng(link).choice(len(near), min(count, len(near)), replace=False)]


def in_frame(matrices: np.ndarray, points: np.ndarray) -> np.ndarray:
    return np.einsum("...ij,...j->...i", matrices[..., :3, :3], points) + matrices[..., :3, 3]


def depths_between_links(angles: np.ndarray) -> np.ndarray:
    links = poses_of_links(angles)
    depths = []
    for a in range(len(LINKS)):
        points = surface_points(a, 500)
        for b in range(len(LINKS)):
            if abs(a - b) > 1:
                across = np.linalg.inv(links[:, b]) @ links[:, a]
                depths.append(-field(b).at(in_frame(across[:, None], points[None])).min(1))
    return np.array(depths).T


def overlap(angles: np.ndarray) -> np.ndarray:
    when_folded = np.maximum(0, depths_between_links(FOLDED[None]))
    return (depths_between_links(angles) - when_folded).max(1)


def random_poses(count: int, seed: int) -> np.ndarray:
    rng = np.random.default_rng(seed)
    low, high = (np.array([getattr(JOINT[j], end) for j in JOINTS]) for end in ("low", "high"))
    angles = low + (high - low) * rng.random((count, 6))
    folds = rng.random(count) < 0.35
    angles[folds] = np.clip(FOLDED + np.radians(12) * rng.normal(size=(count, 6)), low, high)[folds]
    angles[:, 4] = np.where(rng.random(count) < 0.5, low[4] + (high[4] - low[4]) * rng.random(count), angles[:, 4])
    return angles


ALLOWED_DEPTH_MM = 1.0


def surroundings(joint: int, angle: float, count: int, seed: int) -> tuple[np.ndarray, bool]:
    angles = np.concatenate([list(NAMED.values()), random_poses(count, seed)])
    angles[:, joint] = angle
    deep = overlap(angles)
    return angles[deep < max(ALLOWED_DEPTH_MM, deep.min() + 0.5)], bool(deep.min() < ALLOWED_DEPTH_MM)


class Problem:
    def __init__(self, cable: int, own: np.ndarray, length: float, plugs: tuple[int, int], lean: float, count=300, seed=5):
        self.cable, self.length, self.plugs, self.steps = cable, length, plugs, length * SHARES
        self.rows = len(own)
        self.poses, self.reached = [], []
        for angle in own:
            angles, reached = surroundings(cable, angle, count, seed)
            self.reached.append(reached)
            links = poses_of_links(angles)
            self.poses.append(np.linalg.inv(links) @ links[:, cable : cable + 1])
        first, last = SERVO[LINKS[cable]], SERVO[LINKS[cable + 1]]
        next_link = np.array([np.linalg.inv(p[0, cable + 1]) for p in self.poses]) @ last
        a, b = PLUG_MM * [1, plugs[0], 1], PLUG_MM * [1, plugs[1], 1]
        self.start = np.tile(in_frame(first, a), (self.rows, 1))
        self.start_way = np.tile(first[:3, :3] @ [-np.sin(np.radians(lean)), 0, -np.cos(np.radians(lean))], (self.rows, 1))
        self.end = in_frame(next_link, b)
        self.end_way = next_link[:, :3, :3] @ [0, 0, -1]
        self.end_width = next_link[:, :3, :3] @ [0, 1, 0]
        begins = np.concatenate([[0], np.cumsum(self.steps)])
        along = begins[SAMPLES[:, 0].astype(int)] + SAMPLES[:, 1] * self.steps[SAMPLES[:, 0].astype(int)]
        self.from_ends = np.minimum(along, length - along)
        self.offsets, self.need = [0.0], np.minimum(NEED_MM, 0.8 * self.from_ends)
        self.active = None

    def samples(self, x):
        i, share = SAMPLES[:, 0].astype(int), SAMPLES[:, 1][:, None]
        return x[:, i] * (1 - share) + x[:, i + 1] * share

    def _heights_of_row(self, points, poses, collect=False):
        best, near = np.full(len(points), 99.0), []
        for link in range(len(LINKS)):
            f = field(link)
            still = abs(link - self.cable) < 1 or link == self.cable + 1
            some = poses[:1, link] if still else poses[:, link]
            h = f.at(in_frame(some[:, None], points[None]))
            best = np.minimum(best, h.min(0))
            if collect:
                near.append((link, *np.where(h < NEAR_MM)))
        if self.cable == 0:
            best = np.minimum(best, points[:, 2] + 2.4)
        return best, near

    def choose_active(self, x):
        points = self.samples(x)
        by_link = {}
        for offset in self.offsets:
            shifts = np.broadcast_to(offset, points.shape)
            for r in range(self.rows):
                for link, k, sample in self._heights_of_row(points[r] + shifts[r], self.poses[r], True)[1]:
                    if len(k):
                        by_link.setdefault(link, []).append((np.full(len(k), r), sample, self.poses[r][k, link, :3], shifts[r, sample]))
        self.active = [(link, *(np.concatenate(part) for part in zip(*parts))) for link, parts in by_link.items()]

    def energy(self, x, push=30.0, smooth=0.02):
        g = np.zeros_like(x)
        d = np.diff(x, axis=1)
        size = np.linalg.norm(d, axis=2)
        off = size - self.steps
        e = 200 * (off**2).sum()
        pull = (400 * off / np.maximum(size, 1e-6))[..., None] * d
        g[:, 1:] += pull
        g[:, :-1] -= pull
        way = d / self.steps[:, None]
        bend = np.diff(way, axis=1)
        turn = np.linalg.norm(bend, axis=2)
        over = np.maximum(0, turn - 0.5)
        e += 20 * (bend**2).sum() + 400 * (over**2).sum()
        slope = (40 + 800 * over / np.maximum(turn, 1e-6))[..., None] * bend
        by_way = np.zeros_like(way)
        by_way[:, 1:] += slope
        by_way[:, :-1] -= slope
        by_way /= self.steps[:, None]
        g[:, 1:] += by_way
        g[:, :-1] -= by_way
        points = self.samples(x)
        by_point = np.zeros_like(points)
        for link, rows, sample, poses, shifts in self.active:
            h = field(link).at(in_frame(poses, points[rows, sample] + shifts))
            hit = h < self.need[sample]
            rows, sample, poses, shifts = rows[hit], sample[hit], poses[hit], shifts[hit]
            h, slopes = field(link).at(in_frame(poses, points[rows, sample] + shifts), True)
            lack = self.need[sample] - h
            e += push * (lack**2).sum()
            np.add.at(by_point, (rows, sample), -2 * push * lack[:, None] * np.einsum("nji,nj->ni", poses[:, :, :3], slopes))
        if self.cable == 0:
            lack = np.maximum(0, self.need - points[..., 2] - 2.4)
            e += push * (lack**2).sum()
            by_point[..., 2] -= 2 * push * lack
        i, share = SAMPLES[:, 0].astype(int), SAMPLES[:, 1][:, None]
        np.add.at(g, (slice(None), i), by_point * (1 - share))
        np.add.at(g, (slice(None), i + 1), by_point * share)
        step = np.diff(x, axis=0)
        e += smooth * (step**2).sum()
        g[1:] += 2 * smooth * step
        g[:-1] -= 2 * smooth * step
        g[:, [0, 1, -2, -1]] = 0
        return e, g

    def solve(self, x, rounds=6, steps=60, **weights):
        x = x.copy()
        x[:, 0], x[:, -1] = self.start, self.end
        x[:, 1], x[:, -2] = self.start + self.start_way * self.steps[0], self.end + self.end_way * self.steps[-1]
        for _ in range(rounds):
            self.choose_active(x)

            def of(flat):
                e, g = self.energy(flat.reshape(x.shape), **weights)
                return e, g.ravel()

            x = minimize(of, x.ravel(), jac=True, method="L-BFGS-B", options=dict(maxiter=steps, maxcor=15)).x.reshape(x.shape)
        return x

    def badness(self, x) -> np.ndarray:
        d = np.diff(x, axis=1)
        way = unit(d)
        turns = np.degrees(np.arccos(np.clip((way[:, 1:] * way[:, :-1]).sum(2), -1, 1)))
        stretch = np.abs(np.linalg.norm(d, axis=2).sum(1) - self.length)
        return np.maximum(0, self.skin_inside(x).max(1) - 0.15) + 0.3 * np.maximum(0, stretch - 0.005 * self.length) + 0.01 * np.maximum(0, turns.max(1) - 40)

    def shifted(self, shapes: np.ndarray) -> np.ndarray:
        share = np.concatenate([[0], np.cumsum(SHARES)])[None, :, None]
        return shapes + (self.start - shapes[:, 0])[:, None] * (1 - share) + (self.end - shapes[:, -1])[:, None] * share

    def solve_with_neighbours(self, x, sweeps=2, rounds=4, steps=60):
        bad = self.badness(x)
        for _ in range(sweeps):
            before = bad.sum()
            for step in (-1, 1):
                other = self.solve(self.shifted(x[np.clip(np.arange(self.rows) + step, 0, self.rows - 1)]), rounds, steps)
                its_bad = self.badness(other)
                better = its_bad < bad - 0.01
                x = np.where(better[:, None, None], other, x)
                bad = np.where(better, its_bad, bad)
            if bad.sum() > before - 0.01:
                break
        return self.solve(x, rounds, steps)

    def only_row(self, row: int) -> "Problem":
        one = copy.copy(self)
        one.rows, one.poses, one.reached = 1, [self.poses[row]], [self.reached[row]]
        for name in ("start", "start_way", "end", "end_way", "end_width"):
            setattr(one, name, getattr(self, name)[row : row + 1])
        return one

    def follow_from_middle(self, x) -> np.ndarray:
        x = x.copy()
        usual = np.median(np.linalg.norm(np.diff(x, axis=0), axis=-1).max(1))
        bad = lambda one, row, inner: float(one.badness(row)[0] + 0.03 * max(0, np.linalg.norm(row[0] - inner, axis=-1).max() - 1.5 * usual))
        middle = self.rows // 2
        for step in (1, -1):
            for row in range(middle + step, self.rows if step > 0 else -1, step):
                one, inner = self.only_row(row), x[row - step]
                now = bad(one, x[row : row + 1], inner)
                if now < 0.03:
                    continue
                other = one.solve(one.shifted(inner[None]), rounds=10, steps=100)
                if bad(one, other, inner) < now:
                    x[row] = other[0]
        return x

    def bow(self, side: np.ndarray) -> np.ndarray:
        s = np.linspace(0, 1, 121)[None, :, None]
        p, q = self.start[:, None], self.end[:, None]
        a, b = self.start_way[:, None], self.end_way[:, None]
        low, high = np.zeros(self.rows), np.full(self.rows, 250.0)

        def curve(size):
            size = size[:, None, None]
            out = np.minimum(12, 0.4 * size) / 2
            line = p * (1 - s) + q * s + (a * np.sin(np.pi * np.minimum(1, 2 * s)) + b * np.sin(np.pi * np.minimum(1, 2 * (1 - s)))) * out
            return line + side * size * np.sin(np.pi * s)

        for _ in range(30):
            middle = (low + high) / 2
            short = np.linalg.norm(np.diff(curve(middle), axis=1), axis=2).sum(1) < self.length
            low, high = np.where(short, middle, low), np.where(short, high, middle)
        fine = curve(low)
        at = np.concatenate([np.zeros((self.rows, 1)), np.cumsum(np.linalg.norm(np.diff(fine, axis=1), axis=2), axis=1)], axis=1)
        out = np.empty((self.rows, PIECES + 1, 3))
        for r in range(self.rows):
            wanted = at[r, -1] * np.concatenate([[0], np.cumsum(SHARES)])
            out[r] = np.stack([np.interp(wanted, at[r], fine[r, :, k]) for k in range(3)], 1)
        return out

    def push_each_wire(self, x, rounds=12, steps=60) -> np.ndarray:
        one = copy.copy(self)
        one.need = np.minimum(WIRE_RADIUS_MM + 0.25, 0.8 * self.from_ends)
        for _ in range(rounds):
            one.offsets = one.wires_from_middle(x)
            x = np.where(np.array(self.reached)[:, None, None], one.solve(x, 1, steps, push=300.0), x)
        return x

    def wires_from_middle(self, x) -> list[np.ndarray]:
        to_servo = np.linalg.inv(SERVO[LINKS[self.cable]])
        points = in_frame(to_servo, x)
        width = np.array([to_servo[:3, :3] @ way for way in self.end_width])
        across = widths(points, twists(points, width))
        i, share = SAMPLES[:, 0].astype(int), SAMPLES[:, 1][:, None]
        side = unit(across[:, i] + across[:, i + 1]) @ to_servo[:3, :3]
        return [side * wire * BETWEEN_WIRES_MM for wire in (-1, 0, 1)]

    def skin_inside(self, x) -> np.ndarray:
        middle = self.samples(x)
        deepest = np.zeros((self.rows, len(SAMPLES)))
        for offset in self.wires_from_middle(x):
            at = middle + offset
            deepest = np.maximum(deepest, WIRE_RADIUS_MM - np.stack([self._heights_of_row(at[r], self.poses[r])[0] for r in range(self.rows)]))
        return np.where(self.from_ends > PLUG_HOLDS_MM, deepest, 0)

    def verdict(self, x) -> dict:
        inside = np.where(np.array(self.reached)[:, None], self.skin_inside(x), 0)
        d = np.diff(x, axis=1)
        way = unit(d)
        turns = np.degrees(np.arccos(np.clip((way[:, 1:] * way[:, :-1]).sum(2), -1, 1)))
        return dict(
            out_of_reach=self.reached.count(False), deepest=round(float(inside.max()), 2), rows_in=round(float((inside.max(1) > 0.2).mean()), 2),
            stretch=round(float(np.abs(np.linalg.norm(d, axis=2).sum(1) - self.length).max()), 2), sharpest=round(float(turns.max())),
            jump=round(float(np.linalg.norm(np.diff(x, axis=0), axis=-1).max()), 1),
        )


def unit(v: np.ndarray) -> np.ndarray:
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


def untwisted(points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    numbers = np.arange(PIECES + 1)
    along = unit(points[..., np.minimum(numbers + 1, PIECES), :] - points[..., np.maximum(numbers - 1, 0), :])
    across = np.empty_like(along)
    width = np.broadcast_to([0.0, 1.0, 0.0], along[..., 0, :].shape)
    for i in numbers:
        width = unit(width - along[..., i, :] * (along[..., i, :] * width).sum(-1, keepdims=True))
        across[..., i, :] = width
    return along, across


def twists(points: np.ndarray, next_width: np.ndarray) -> np.ndarray:
    along, across = untwisted(points)
    end, width = along[..., -1, :], across[..., -1, :]
    twist = np.arctan2((np.cross(width, next_width) * end).sum(-1), (width * next_width).sum(-1))
    twist = np.unwrap(twist, axis=0)
    return twist - 2 * np.pi * np.round((twist.max() + twist.min()) / 4 / np.pi)


def widths(points: np.ndarray, twist: np.ndarray) -> np.ndarray:
    along, across = untwisted(points)
    turn = twist[..., None, None] * (np.arange(PIECES + 1) / PIECES)[:, None]
    return across * np.cos(turn) + np.cross(along, across) * np.sin(turn)


SIDES = [np.array(v, float) / np.linalg.norm(v) for v in np.ndindex(3, 3, 3) for v in [np.array(v) - 1] if np.any(v)]


def own_angles(cable: int, count: int) -> np.ndarray:
    joint = JOINT[CABLES[cable]]
    return np.linspace(min(joint.low, ENDS_LOW[cable]) - BEYOND_ENDS, max(joint.high, ENDS_HIGH[cable]) + BEYOND_ENDS, count)


def try_one(job):
    cable, length, plugs, side, is_rough = job
    lean = LOOPS[cable].lean
    problem = Problem(cable, own_angles(cable, 5 if is_rough else 7), length, plugs, lean, 40 if is_rough else 150)
    x = problem.solve(problem.bow(SIDES[side]), rounds=2 if is_rough else 4, steps=30 if is_rough else 50)
    if not is_rough:
        x = problem.solve_with_neighbours(x)
    return dict(cable=cable, length=length, plugs=plugs, side=side, lean=lean, **problem.verdict(x))


def cost(found: dict) -> float:
    return 10 * found["deepest"] + 40 * found["rows_in"] + 3 * found["stretch"] + 0.5 * max(0, found["sharpest"] - 25) + 0.02 * found["length"]


def search(cable: int, lengths, workers: int, most_checked=12):
    jobs = [(cable, length, (a, b), side, True) for length in lengths for a in (1, -1) for b in (1, -1) for side in range(len(SIDES))]
    with concurrent.futures.ProcessPoolExecutor(workers) as pool:
        rough = sorted(pool.map(try_one, jobs, chunksize=2), key=cost)[:most_checked]
        jobs = [(cable, found["length"], found["plugs"], found["side"], False) for found in rough]
        return sorted(pool.map(try_one, jobs), key=cost)


@dataclasses.dataclass
class Loop:
    length: float
    plugs: tuple[int, int]
    side: int
    lean: float = 0.0


# Leave the wrist roll out: a new table from here would put its loop deeper into the arm than the one in cables.txt, which was made step by step.
LOOPS = [
    Loop(160, (-1, -1), 8, lean=12),
    Loop(158, (1, -1), 15),
    Loop(163, (1, 1), 22),
    Loop(70, (-1, 1), 13),
]
STORED_ANGLES = 41


def problem_of(cable: int, own: np.ndarray, seed=5) -> Problem:
    loop = LOOPS[cable]
    return Problem(cable, own, loop.length, loop.plugs, loop.lean, seed=seed)


def solve_loop(cable: int):
    rough = problem_of(cable, own_angles(cable, 9))
    x = rough.solve_with_neighbours(rough.solve(rough.bow(SIDES[LOOPS[cable].side]), rounds=8, steps=120))
    own = own_angles(cable, STORED_ANGLES)
    at = np.linspace(0, len(x) - 1, STORED_ANGLES)
    below = np.minimum(at.astype(int), len(x) - 2)
    share = (at - below)[:, None, None]
    fine = problem_of(cable, own)
    x = fine.push_each_wire(fine.follow_from_middle(fine.solve(x[below] * (1 - share) + x[below + 1] * share, rounds=8, steps=120)))
    halfway = problem_of(cable, (own[1:] + own[:-1]) / 2, seed=99)
    return x, fine.verdict(x), halfway.verdict((x[1:] + x[:-1]) / 2)


def lines_of(cable: int, table: np.ndarray) -> list[str]:
    joint = CABLES[cable]
    to_servo = np.linalg.inv(SERVO[LINKS[cable]])
    at_zero = (to_servo @ JOINT[joint].from_parent @ SERVO[LINKS[cable + 1]])[:3, :3]
    axis = to_servo[:3, :3] @ JOINT[joint].from_parent[:3, :3] @ JOINT[joint].axis
    own = own_angles(cable, len(table))
    points = in_frame(to_servo, table)
    twist = twists(points, Rotation.from_rotvec(axis * own[:, None]).as_matrix() @ at_zero @ [0, 1, 0])
    head = [*at_zero.ravel(), *axis, own[0], own[-1]]
    return ["cable " + " ".join(f"{v:.9f}" for v in head) + f" {len(own)}"] + [
        f"{turn:.4f} " + " ".join(f"{v:.3f}" for v in row.ravel()) for row, turn in zip(points, twist)
    ]


def make(cables, workers: int, new_file: pathlib.Path):
    blocks = ["cable" + block for block in FILE.read_text().split("cable")[1:]]
    with concurrent.futures.ProcessPoolExecutor(workers) as pool:
        for cable, (table, stored, halfway) in zip(cables, pool.map(solve_loop, cables)):
            blocks[cable] = "\n".join(lines_of(cable, table)) + "\n"
            print(CABLES[cable], json.dumps(stored), "halfway between, in other poses:", json.dumps(halfway), flush=True)
    with new_file.open("x") as out:
        out.write("".join(blocks))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("what", choices=("search", "make"))
    parser.add_argument("--cable", type=int, choices=range(len(LOOPS)), action="append")
    parser.add_argument("--lengths", type=float, nargs="+")
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--checked", type=int, default=12)
    parser.add_argument("--to", type=pathlib.Path, help="the new file that make writes")
    options = parser.parse_args()
    if options.what == "make" and (options.to is None or options.to.exists()):
        parser.error("make needs --to with a file that does not exist yet")
    for link in range(len(LINKS)):
        field(link)
    cables = options.cable or list(range(len(LOOPS)))
    if options.what == "make":
        make(cables, options.workers, options.to)
        return
    for cable in cables:
        for found in search(cable, options.lengths or [LOOPS[cable].length], options.workers, options.checked)[:8]:
            print(CABLES[cable], json.dumps(found), flush=True)


if __name__ == "__main__":
    main()
