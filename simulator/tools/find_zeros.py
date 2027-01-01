#!/usr/bin/env python3
import math
import pathlib
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np

SIMULATOR = pathlib.Path(__file__).resolve().parent.parent
URDF = SIMULATOR / "model" / "so101_new_calib.urdf"
CALIBRATION = SIMULATOR.parent / "streamer" / "reference_calibration.txt"
REAL_RUNS = SIMULATOR / "tests" / "real_runs.txt"
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
FOUND = JOINTS[1:4]
TICKS_PER_TURN = 4095

RING_MM, FARTHEST_MM, ALONG_AXIS_MM = 0.4, 140, 80
AREAS_MM2 = (1, 3, 10)
MEETS_AT_MM_FROM_AXIS = {"shoulder_lift-": 21.5, "elbow_flex+": 105, "elbow_flex-": 22, "wrist_flex+": 25, "wrist_flex-": 23}
FACE_IS_OFF_MM, SLACK_DEGREES = 0.3, 0.4

PHOTO_DEGREES = np.array([-8.5, -6.4, 2])
PHOTO_IS_OFF_DEGREES = np.array([3, 3, 5])
ROLL_ZERO_DEGREES = 15
GRIPPER_DEGREES = (-10, 122.2)
GUESSED_THAT_LIFT_WAS_AT_ITS_STOP, GUESSED_THAT_FOLDED_ARM_LAY_ON_TABLE = 0.8, 0.5
GUESSED_THAT_STRETCHED_ARM_LAY_ON_TABLE, GUESSED_THAT_TABLE_WAS_IN_FRONT = 0.7, 0.6
STRETCHED_RUN = "12-07 15:35:04"
SECONDS_BELOW_THE_TABLE_WITH_THE_PHOTOS_ZEROS = {"12-06 12:46:28": (0.5, 1e9), "12-06 12:46:54": (1.5, 1e9), STRETCHED_RUN: (0.5, 25)}


def turned(rpy) -> np.ndarray:
    (cr, sr), (cp, sp), (cy, sy) = ((math.cos(angle), math.sin(angle)) for angle in rpy)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def place_of(element) -> tuple[np.ndarray, np.ndarray]:
    at, rpy = ([float(number) for number in element.get(name, "0 0 0").split()] for name in ("xyz", "rpy"))
    return 1000 * np.array(at), turned(rpy)


class Model:
    def __init__(self) -> None:
        self.root = ET.parse(URDF).getroot()
        self.joints = {joint.get("name"): joint for joint in self.root.findall("joint")}
        self.meshes = {}

    def mesh(self, name: str) -> np.ndarray:
        if name not in self.meshes:
            data = (URDF.parent / name).read_bytes()
            count = struct.unpack("<I", data[80:84])[0]
            kind = np.dtype([("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("more", "<u2")])
            self.meshes[name] = 1000 * np.frombuffer(data, kind, count, 84)["corners"].astype(float)
        return self.meshes[name]

    def triangles_of(self, link: str, only_printed: bool) -> np.ndarray:
        (found,) = (each for each in self.root.findall("link") if each.get("name") == link)
        parts = []
        for visual in found.findall("visual"):
            name = visual.find("geometry/mesh").get("filename")
            at, turn = place_of(visual.find("origin"))
            if not (only_printed and "sts3215" in name):
                parts.append(self.mesh(name) @ turn.T + at)
        return np.concatenate(parts)

    def around_axis(self, joint: str) -> tuple[np.ndarray, np.ndarray]:
        element = self.joints[joint]
        at, turn = place_of(element.find("origin"))
        assert element.find("axis").get("xyz").split() == ["0", "0", "1"]
        still = (self.triangles_of(element.find("parent").get("link"), True) - at) @ turn
        return still, self.triangles_of(element.find("child").get("link"), True)


def repeated(first: np.ndarray, last: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    counts = np.maximum(last - first, 0)
    owner = np.repeat(np.arange(len(first)), counts)
    return owner, first[owner] + np.arange(len(owner)) - np.repeat(np.cumsum(counts) - counts, counts)


def crossings(triangles: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    z = triangles[:, :, 2]
    rings_along = round(2 * ALONG_AXIS_MM / RING_MM)
    level = lambda height: np.ceil((height + ALONG_AXIS_MM) / RING_MM - 0.5003).astype(int)
    owner, k = repeated(np.clip(level(z.min(1)), 0, rings_along), np.clip(level(z.max(1)), 0, rings_along))
    height = (k + 0.5003) * RING_MM - ALONG_AXIS_MM
    corners = triangles[owner]
    is_above = corners[:, :, 2] > height[:, None]
    goes_through = is_above != np.roll(is_above, -1, 1)
    is_cut = goes_through.sum(1) == 2
    corners, k, height, goes_through = corners[is_cut], k[is_cut], height[is_cut], goes_through[is_cut]
    rows = np.arange(len(corners))
    ends = []
    for side in (goes_through.argmax(1), 2 - goes_through[:, ::-1].argmax(1)):
        a, b = corners[rows, side], corners[rows, (side + 1) % 3]
        ends.append((a + (b - a) * ((height - a[:, 2]) / (b[:, 2] - a[:, 2]))[:, None])[:, :2])
    outward = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])[:, :2]

    start, along = ends[0], ends[1] - ends[0]
    square = (along ** 2).sum(1)
    is_line = square > 1e-18
    start, along, square, outward, k = start[is_line], along[is_line], square[is_line], outward[is_line], k[is_line]
    middle = (start * along).sum(1)
    foot = np.clip(-middle / square, 0, 1)
    nearest = np.hypot(*(start + foot[:, None] * along).T)
    farthest = np.maximum(np.hypot(*start.T), np.hypot(*(start + along).T))
    rings_out = round(FARTHEST_MM / RING_MM)
    ring = lambda radius: np.clip(np.ceil(radius / RING_MM - 0.5007).astype(int), 0, rings_out)
    owner, i = repeated(ring(nearest), ring(farthest))
    radius = (i + 0.5007) * RING_MM
    start, along, square, middle, outward = start[owner], along[owner], square[owner], middle[owner], outward[owner]
    root = np.sqrt(np.maximum(middle ** 2 - square * ((start ** 2).sum(1) - radius ** 2), 0))
    cells, angles, goes_in = [], [], []
    for sign in (-1, 1):
        share = (-middle + sign * root) / square
        is_on = (share >= 0) & (share < 1)
        at = (start + share[:, None] * along)[is_on]
        cells.append((i * rings_along + k[owner])[is_on])
        angles.append(np.arctan2(at[:, 1], at[:, 0]) % (2 * np.pi))
        goes_in.append(outward[is_on, 0] * -at[:, 1] + outward[is_on, 1] * at[:, 0] < 0)
    return tuple(np.concatenate(each) for each in (cells, angles, goes_in))


def turns_until(from_cells, from_angles, to_cells, to_angles) -> np.ndarray:
    full = 2 * np.pi
    key = lambda cells, angles: cells * 2 * full + angles
    order = np.argsort(key(to_cells, to_angles))
    there, angle_there = to_cells[order], to_angles[order]
    both = np.isin(from_cells, there)
    cells, angles = from_cells[both], from_angles[both]
    next_one = np.searchsorted(key(there, angle_there), key(cells, angles))
    is_past_last = (next_one == len(there)) | (there[np.minimum(next_one, len(there) - 1)] != cells)
    first = np.searchsorted(there, cells)
    gaps = np.where(is_past_last, angle_there[first] + full, angle_there[np.where(is_past_last, 0, next_one)]) - angles
    _, ring = np.unique(cells, return_inverse=True)
    least = np.full(ring.max() + 1, np.inf)
    np.minimum.at(least, ring, gaps)
    return np.degrees(np.sort(least))


def contacts(model: Model, joint: str) -> dict[str, list[float]]:
    (still, still_at, still_in), (moving, moving_at, moving_in) = map(crossings, model.around_axis(joint))
    up = turns_until(moving[~moving_in], moving_at[~moving_in], still[still_in], still_at[still_in])
    down = turns_until(still[~still_in], still_at[~still_in], moving[moving_in], moving_at[moving_in])
    nth = [round(area / RING_MM ** 2) - 1 for area in AREAS_MM2]
    return {"+": [float(up[n]) for n in nth], "-": [-float(down[n]) for n in nth]}


def half_travels() -> dict[str, float]:
    rows = [line.split() for line in CALIBRATION.read_text().splitlines() if line and not line.startswith("#")]
    return {joint: (int(highest) - int(lowest)) / 2 * 360 / TICKS_PER_TURN for joint, _, _, lowest, highest in rows}


def zeros_from_stops(model: Model) -> dict[str, tuple[float, float]]:
    half, zeros = half_travels(), {}
    for joint in FOUND:
        for side, angles in contacts(model, joint).items():
            if joint + side not in MEETS_AT_MM_FROM_AXIS:
                continue
            printed = math.degrees(FACE_IS_OFF_MM * math.sqrt(2) / MEETS_AT_MM_FROM_AXIS[joint + side])
            zeros[joint + side] = angles[1] - float(side + "1") * half[joint], math.hypot(printed, SLACK_DEGREES, (angles[2] - angles[0]) / 2)
    return zeros


class LoggedPoses:
    def __init__(self) -> None:
        self.runs, self.seconds, self.measured, self.begins = [], [], [], []
        travel = {}
        for line in REAL_RUNS.read_text().splitlines():
            words = line.split()
            if line.startswith(("least", "most")):
                travel[words[0]] = np.array(words[1:], float)
            elif line.startswith("run"):
                run, is_first = " ".join(words[1:3]), True
            elif words and not line.startswith("#"):
                ticks = np.array(words[7:13], float)
                angles = (ticks - (travel["least"] + travel["most"]) / 2) * 360 / TICKS_PER_TURN
                angles[5] = (ticks[5] - travel["least"][5]) / (travel["most"][5] - travel["least"][5])
                self.runs.append(run), self.seconds.append(float(words[0])), self.measured.append(angles), self.begins.append(is_first)
                is_first = False
        self.runs, self.seconds, self.measured, self.begins = map(np.array, (self.runs, self.seconds, self.measured, self.begins))


class Heights:

    def __init__(self, model: Model) -> None:
        self.foot = model.triangles_of("base_link", False)[:, :, 2].min()
        self.steps = [(*place_of(model.joints[joint].find("origin")), joint) for joint in JOINTS]
        towards = np.random.default_rng(1).normal(size=(1200, 3))
        self.corners = {}
        for link, last in (("gripper_link", 5), ("moving_jaw_so101_v1_link", 6)):
            points = np.unique(np.round(model.triangles_of(link, False).reshape(-1, 3), 1), axis=0)
            self.corners[last] = points[np.unique(np.concatenate([(points @ some.T).argmax(0) for some in np.array_split(towards, 12)]))]

    def over_table(self, measured: np.ndarray, zeros: np.ndarray) -> np.ndarray:
        drawn = np.tile(measured, (len(zeros), 1))
        drawn[:, 1:4] += zeros
        drawn[:, 4] += ROLL_ZERO_DEGREES
        drawn[:, 5] = GRIPPER_DEGREES[0] + GRIPPER_DEGREES[1] * measured[5]
        at, turn, lowest = np.zeros((len(zeros), 3)), np.tile(np.eye(3), (len(zeros), 1, 1)), np.full(len(zeros), np.inf)
        for n, (origin, turned_by, _) in enumerate(self.steps):
            at = at + turn @ origin
            c, s = np.cos(np.radians(drawn[:, n])), np.sin(np.radians(drawn[:, n]))
            spin = np.zeros((len(zeros), 3, 3))
            spin[:, 0, 0], spin[:, 0, 1], spin[:, 1, 0], spin[:, 1, 1], spin[:, 2, 2] = c, -s, s, c, 1
            turn = turn @ turned_by @ spin
            if n + 1 in self.corners:
                lowest = np.minimum(lowest, at[:, 2] + (turn[:, 2, :] @ self.corners[n + 1].T).min(1))
        return lowest - self.foot


def bell(x, sd):
    return np.exp(-0.5 * (x / sd) ** 2) / (sd * math.sqrt(2 * math.pi))


def share_below(x):
    return 0.5 * (1 + np.vectorize(math.erf)(x / math.sqrt(2)))


def fitted(stops: dict[str, tuple[float, float]], logged: LoggedPoses, heights: Heights, draws=8000) -> tuple[np.ndarray, np.ndarray]:
    precision, total = 1 / PHOTO_IS_OFF_DEGREES ** 2, PHOTO_DEGREES / PHOTO_IS_OFF_DEGREES ** 2
    for end, (zero, sd) in stops.items():
        if end != "shoulder_lift-":
            precision[FOUND.index(end[:-1])] += 1 / sd ** 2
            total[FOUND.index(end[:-1])] += zero / sd ** 2
    middle, sd = total / precision, 1 / np.sqrt(precision)
    lift_stop, lift_sd = stops["shoulder_lift-"]
    random = np.random.default_rng(3)
    zeros = middle + 1.5 * sd * random.normal(size=(draws, 3))
    near_stop = random.random(draws) < 0.5
    zeros[near_stop, 0] = lift_stop + 1.5 * lift_sd * random.normal(size=near_stop.sum())
    drawn = 0.5 * bell(zeros[:, 0] - middle[0], 1.5 * sd[0]) + 0.5 * bell(zeros[:, 0] - lift_stop, 1.5 * lift_sd)
    drawn = drawn * bell(zeros[:, 1:] - middle[1:], 1.5 * sd[1:]).prod(1)

    likely = np.exp(-0.5 * precision * (zeros - middle) ** 2).prod(1)
    short = zeros[:, 0] - lift_stop
    stayed_short = np.where(short > 0, np.exp(-np.maximum(short, 0) / 4) / 4, 0)
    likely *= GUESSED_THAT_LIFT_WAS_AT_ITS_STOP * bell(short, lift_sd) + (1 - GUESSED_THAT_LIFT_WAS_AT_ITS_STOP) * stayed_short + 1e-9

    with_photo = np.array([heights.over_table(pose, PHOTO_DEGREES[None])[0] for pose in logged.measured])
    is_folded = logged.begins & (np.abs(with_photo) < 10)
    folded = np.mean([heights.over_table(pose, zeros) for pose in logged.measured[is_folded]], 0)
    hangs = (share_below(folded / 2.5) - share_below((folded - 20) / 2.5)) / 20
    likely *= GUESSED_THAT_FOLDED_ARM_LAY_ON_TABLE * bell(folded, 2.5) + (1 - GUESSED_THAT_FOLDED_ARM_LAY_ON_TABLE) * hangs + 1e-6
    (stretched,) = logged.measured[logged.begins & (logged.runs == STRETCHED_RUN)]
    likely *= GUESSED_THAT_STRETCHED_ARM_LAY_ON_TABLE * bell(heights.over_table(stretched, zeros), 5) + (1 - GUESSED_THAT_STRETCHED_ARM_LAY_ON_TABLE) / 80 + 1e-9
    for run, (begin, end) in SECONDS_BELOW_THE_TABLE_WITH_THE_PHOTOS_ZEROS.items():
        rows = (logged.runs == run) & (with_photo < 0) & (logged.seconds > begin) & (logged.seconds < end)
        lowest = np.min([heights.over_table(pose, zeros) for pose in logged.measured[rows]], 0)
        likely *= GUESSED_THAT_TABLE_WAS_IN_FRONT * share_below(lowest / 4) + (1 - GUESSED_THAT_TABLE_WAS_IN_FRONT) * 0.5 + 1e-9

    weight = likely / drawn / (likely / drawn).sum()
    mean = weight @ zeros
    return mean, np.sqrt(weight @ (zeros - mean) ** 2)


def main() -> int:
    model = Model()
    stops = zeros_from_stops(model)
    for end, (zero, sd) in stops.items():
        side = "up" if end[-1] == "+" else "down"
        print(f"{end[:-1]:14s} turned {side:5s} meets at {zero + float(end[-1] + '1') * half_travels()[end[:-1]]:7.2f} degrees, so its zero is {zero:6.2f} +- {sd:.1f}")
    for joint, mean, sd in zip(FOUND, *fitted(stops, LoggedPoses(), Heights(model))):
        print(f"{joint:14s} zero from everything together {mean:6.1f} +- {sd:.1f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
