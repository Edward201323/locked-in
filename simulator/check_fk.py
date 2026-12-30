#!/usr/bin/env python3
import pathlib
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

HERE = pathlib.Path(__file__).resolve().parent
URDF = HERE / "model" / "so101_new_calib.urdf"
SIMULATOR = HERE / "build" / "simulator"
JOINT_MAP = HERE / "joint_map.txt"
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
TOLERANCE = 1e-6

POSES = [
    [0, 0, 0, 0, 0, 0],
    [1.6, -94.2, 96.7, 78.7, 86.4, 0.13],
    [40, -30, 55, -70, 120, 1],
    [-105, 99, -96, 94, -150, 0.5],
    [17, 23, -31, 41, -53, 0.77],
]


def transform(rotation: Rotation, xyz) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, :3] = rotation.as_matrix()
    matrix[:3, 3] = xyz
    return matrix


def numbers(element, attribute: str, default: str) -> list[float]:
    return [float(x) for x in (element.get(attribute, default) if element is not None else default).split()]


def joint_map() -> dict[str, tuple[float, float]]:
    scale_and_offset = {}
    for line in JOINT_MAP.read_text().splitlines():
        fields = line.split("#")[0].split()
        if fields:
            scale_and_offset[fields[0]] = (float(fields[1]), float(fields[2]))
    return scale_and_offset


def base_link(robot) -> str:
    children = {joint.find("child").get("link") for joint in robot.findall("joint")}
    (base,) = [link.get("name") for link in robot.findall("link") if link.get("name") not in children]
    return base


def link_poses(pose: list[float]) -> dict[str, np.ndarray]:
    robot = ET.parse(URDF).getroot()
    scale_and_offset = joint_map()
    joints = robot.findall("joint")
    world_from_link = {base_link(robot): np.eye(4)}
    while len(world_from_link) <= len(joints):
        for joint in joints:
            parent, child = joint.find("parent").get("link"), joint.find("child").get("link")
            if parent not in world_from_link or child in world_from_link:
                continue
            origin = joint.find("origin")
            parent_from_child = transform(
                Rotation.from_euler("xyz", numbers(origin, "rpy", "0 0 0")), numbers(origin, "xyz", "0 0 0")
            )
            if joint.get("type") == "revolute":
                scale, offset = scale_and_offset[joint.get("name")]
                angle = np.radians(offset + scale * pose[JOINTS.index(joint.get("name"))])
                axis = np.array(numbers(joint.find("axis"), "xyz", "1 0 0"))
                turn = Rotation.from_rotvec(axis / np.linalg.norm(axis) * angle)
                parent_from_child = parent_from_child @ transform(turn, [0, 0, 0])
            world_from_link[child] = world_from_link[parent] @ parent_from_child
    return world_from_link


def simulated(pose: list[float]) -> dict[str, np.ndarray]:
    output = subprocess.run(
        [SIMULATOR, "--dump-fk", "--joint-map", JOINT_MAP, "--pose", *map(str, pose)],
        check=True,
        capture_output=True,
        text=True,
    ).stdout.split("\n")
    return {
        output[i]: np.array([[float(x) for x in row.split()] for row in output[i + 1 : i + 5]])
        for i in range(0, len(output) - 1, 5)
    }


def main() -> int:
    if not SIMULATOR.exists():
        sys.exit(
            f"{SIMULATOR} is not built. Run: cmake -S simulator -B simulator/build && cmake --build simulator/build"
        )
    worst = 0.0
    for pose in POSES:
        want, got = link_poses(pose), simulated(pose)
        assert want.keys() == got.keys(), (sorted(want), sorted(got))
        error = max(np.abs(want[link] - got[link]).max() for link in want)
        worst = max(worst, error)
        print(f"pose {pose}: {len(want)} links, largest difference {error:.1e}")
    if worst > TOLERANCE:
        print(f"FAILED: the simulator and the independent calculation differ by {worst:.1e}")
        return 1
    print(f"Forward kinematics agree to within {worst:.1e} at every link and pose.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
