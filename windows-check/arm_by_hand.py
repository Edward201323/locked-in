"""The arm by hand: where its weight is and what it stands on, from the URDF and the STL files alone.

It shares no code with the simulator or MuJoCo. Angles are the model's (those of the URDF), in degrees, in the order
shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper.
"""

import math
import os
import xml.etree.ElementTree as ElementTree

import numpy as np

FOLDER = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(FOLDER, "..", "simulator", "model", "so101_new_calib.urdf")
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
TIP = "gripper_frame_link"


def turn_about(axis, angle):
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def frame(turn, place):
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = turn, place
    return m


def origin(element):
    found = element.find("origin")
    read = lambda name: [float(x) for x in (found.get(name, "0 0 0") if found is not None else "0 0 0").split()]
    r, p, y = read("rpy")
    return frame(turn_about([0, 0, 1], y) @ turn_about([0, 1, 0], p) @ turn_about([1, 0, 0], r), read("xyz"))


def stl_points(path):
    raw = open(path, "rb").read()
    count = int.from_bytes(raw[80:84], "little")
    assert len(raw) == 84 + 50 * count, path
    rows = np.frombuffer(raw, dtype=np.dtype([("f", "<f4", 12), ("a", "<u2")]), offset=84, count=count)
    return rows["f"][:, 3:].reshape(-1, 3).astype(float)


def outline(points):
    """The convex outline of points in a plane, going round to the left."""
    points = sorted(set(map(tuple, np.round(points, 7))))
    def half(run):
        chain = []
        for p in run:
            while len(chain) > 1 and ((chain[-1][0] - chain[-2][0]) * (p[1] - chain[-2][1])
                                      - (chain[-1][1] - chain[-2][1]) * (p[0] - chain[-2][0])) <= 0:
                chain.pop()
            chain.append(p)
        return chain[:-1]
    return np.array(half(points) + half(points[::-1]))


class HandArm:
    def __init__(self):
        self.robot = ElementTree.parse(URDF).getroot()
        self.links = {link.get("name"): link for link in self.robot.findall("link")}
        points = []
        for visual in self.links["base_link"].findall("visual"):
            place = origin(visual)
            mesh = stl_points(os.path.join(os.path.dirname(URDF), visual.find("geometry/mesh").get("filename")))
            points.append(mesh @ place[:3, :3].T + place[:3, 3])
        points = np.concatenate(points)
        self.low = points[:, 2].min()
        self.foot = outline(points[points[:, 2] < self.low + 0.0002][:, :2])

    def poses(self, degrees):
        where, left = {"base_link": np.eye(4)}, list(self.robot.findall("joint"))
        while left:
            joint = left.pop(0)
            parent = joint.find("parent").get("link")
            if parent not in where:
                left.append(joint)
                continue
            here = where[parent] @ origin(joint)
            if joint.get("type") != "fixed":
                axis = [float(x) for x in joint.find("axis").get("xyz").split()]
                here = here @ frame(turn_about(axis, math.radians(degrees[JOINTS.index(joint.get("name"))])), [0, 0, 0])
            where[joint.find("child").get("link")] = here
        return where

    def centre(self, degrees, grams=0):
        """The whole mass and its centre, with some grams at the point between the fingertips."""
        where, total, moment = self.poses(degrees), 0.0, np.zeros(3)
        for name, link in self.links.items():
            kg = float(link.find("inertial/mass").get("value"))
            total += kg
            moment += kg * (where[name] @ np.append(origin(link.find("inertial"))[:3, 3], 1))[:3]
        moment += grams / 1000 * where[TIP][:3, 3]
        total += grams / 1000
        return total, moment / total

    def room_to_tip(self, degrees, grams=0):
        """How far the centre of mass is inside the outline of the foot, in metres. Below 0 it tips."""
        at = self.centre(degrees, grams)[1][:2]
        way = np.roll(self.foot, -1, axis=0) - self.foot
        inward = np.stack([-way[:, 1], way[:, 0]], axis=1) / np.linalg.norm(way, axis=1)[:, None]
        return float((inward * (at - self.foot)).sum(axis=1).min())

    def tips_at(self, pose_of, start, end, grams=0):
        """The first angle between start and end at which it tips, or None."""
        angles = np.linspace(start, end, 721)
        rooms = [self.room_to_tip(pose_of(a), grams) for a in angles]
        for a, b, room_a, room_b in zip(angles, angles[1:], rooms, rooms[1:]):
            if room_a >= 0 > room_b:
                while abs(b - a) > 1e-6:
                    middle = (a + b) / 2
                    a, b = (middle, b) if self.room_to_tip(pose_of(middle), grams) >= 0 else (a, middle)
                return a
        return None


if __name__ == "__main__":
    arm = HandArm()
    print("foot, mm:", np.round(arm.foot * 1000, 1).tolist())
    print("lowest point of the base, mm:", round(arm.low * 1000, 3))
    for lift in range(-100, 101, 10):
        kg, at = arm.centre([0, lift, -75, -5, 0, 0])
        tip = arm.poses([0, lift, -75, -5, 0, 0])[TIP][:3, 3]
        print(f"lift {lift:5d}: centre {np.round(at*1000,1)} tip {np.round(tip*1000)} room {arm.room_to_tip([0,lift,-75,-5,0,0])*1000:7.2f} mm")
    for elbow in (-75, -45, 0, 45, 90):
        print("elbow", elbow, [arm.tips_at(lambda a: [0, a, elbow, -5, 0, 0], -100, 100, g) for g in (0, 20, 50)])
