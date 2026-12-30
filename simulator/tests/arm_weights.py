#!/usr/bin/env python3
import pathlib
import sys
import xml.etree.ElementTree as ElementTree

import numpy as np

PRINTED_PART_GRAMS = {
    "base_so101_v2": 66, "base_motor_holder_so101_v1": 17, "waveshare_mounting_plate_so101_v2": 6,
    "rotation_pitch_so101_v1": 28, "motor_holder_so101_base_v1": 14,
    "upper_arm_so101_v1": 45,
    "under_arm_so101_v1": 35, "motor_holder_so101_wrist_v1": 11,
    "wrist_roll_pitch_so101_v2": 21,
    "wrist_roll_follower_so101_v1": 29,
    "moving_jaw_so101_v1": 12,
}
SERVO_GRAMS = 58
M3X6_SCREW_GRAMS, M2X6_SCREW_GRAMS = 0.63, 0.23
BOARD_GRAMS = 16

HORN_SCREW_CIRCLE = [(0.007 * np.cos(a), 0.007 * np.sin(a)) for a in np.radians([45, 135, 225, 315])]
HORN_SCREWS_IN_HINGE = [(0, 0, 0)] + [(x, y, -0.003) for x, y in HORN_SCREW_CIRCLE]
FAR_HORN_SCREWS_IN_HINGE = [(x, y, 0.039) for x, y in HORN_SCREW_CIRCLE]
HINGES_WITH_ONE_HORN = {"wrist_roll"}
SERVO_SCREWS_IN_SERVO = [(-0.016, -0.01, 0.017), (-0.016, 0.01, 0.017)]
FAR_SERVO_SCREWS_IN_SERVO = [(-0.02, -0.01, -0.017), (-0.02, 0.01, -0.017)]
LINKS_WITHOUT_FAR_SERVO_SCREWS = {"wrist_link"}
MOTOR_HOLDER_SCREWS_IN_BASE = [(0.0063, -0.022, 0.049), (0.0063, 0.022, 0.049)]
BOARD_IN_BASE = (-0.036, 0, 0.0474)


class Weight:
    def __init__(self, kg=0.0, kg_times_place=np.zeros(3), kg_times_place_squared=np.zeros((3, 3))):
        self.kg = kg
        self.kg_times_place = kg_times_place
        self.kg_times_place_squared = kg_times_place_squared

    def __add__(self, other):
        return Weight(
            self.kg + other.kg,
            self.kg_times_place + other.kg_times_place,
            self.kg_times_place_squared + other.kg_times_place_squared,
        )

    def centre(self) -> np.ndarray:
        return self.kg_times_place / self.kg

    def inertia_about_centre(self) -> np.ndarray:
        spread = self.kg_times_place_squared - self.kg * np.outer(self.centre(), self.centre())
        return np.trace(spread) * np.eye(3) - spread


def weight_at_points(grams_each, places) -> Weight:
    places, kg_each = np.array(places, float), grams_each / 1000
    return Weight(kg_each * len(places), kg_each * places.sum(0), kg_each * places.T @ places)


def weight_of_mesh(grams, triangles) -> Weight:
    volumes_to_origin = np.einsum("ij,ij->i", triangles[:, 0], np.cross(triangles[:, 1], triangles[:, 2])) / 6
    corner_sums = triangles.sum(1)
    density = grams / 1000 / volumes_to_origin.sum()
    squares = (
        np.einsum("i,ijk,ijl->kl", volumes_to_origin, triangles, triangles)
        + np.einsum("i,ik,il->kl", volumes_to_origin, corner_sums, corner_sums)
    )
    return Weight(grams / 1000, density * volumes_to_origin @ corner_sums / 4, density * squares / 20)


def triangles_of_stl(path) -> np.ndarray:
    facet = np.dtype([("normal", "<3f4"), ("corners", "<(3,3)f4"), ("attributes", "<u2")])
    return np.fromfile(path, facet, offset=84)["corners"].astype(float)


def rotation_and_place(element):
    origin = element.find("origin")
    (roll, pitch, yaw), place = ([float(x) for x in origin.get(name).split()] for name in ("rpy", "xyz"))
    cos, sin = np.cos, np.sin
    about_z = np.array([[cos(yaw), -sin(yaw), 0], [sin(yaw), cos(yaw), 0], [0, 0, 1]])
    about_y = np.array([[cos(pitch), 0, sin(pitch)], [0, 1, 0], [-sin(pitch), 0, cos(pitch)]])
    about_x = np.array([[1, 0, 0], [0, cos(roll), -sin(roll)], [0, sin(roll), cos(roll)]])
    return about_z @ about_y @ about_x, np.array(place)


def weights_of_visual(visual, folder, link_name: str) -> list[Weight]:
    rotation, place = rotation_and_place(visual)
    mesh = folder / visual.find("geometry/mesh").get("filename")
    triangles = triangles_of_stl(mesh) @ rotation.T + place
    if mesh.stem in PRINTED_PART_GRAMS:
        return [weight_of_mesh(PRINTED_PART_GRAMS[mesh.stem], triangles)]
    screws = SERVO_SCREWS_IN_SERVO + ([] if link_name in LINKS_WITHOUT_FAR_SERVO_SCREWS else FAR_SERVO_SCREWS_IN_SERVO)
    return [
        weight_of_mesh(SERVO_GRAMS, triangles),
        weight_at_points(M2X6_SCREW_GRAMS, np.array(screws) @ rotation.T + place),
    ]


def main() -> int:
    urdf = pathlib.Path(sys.argv[1])
    robot = ElementTree.parse(urdf).getroot()
    hinge_carrying = {
        joint.find("child").get("link"): joint.get("name")
        for joint in robot.findall("joint")
        if joint.get("type") == "revolute"
    }
    for link in robot.findall("link"):
        name, visuals = link.get("name"), link.findall("visual")
        if not visuals:
            continue
        weight = Weight()
        for visual in visuals:
            for own in weights_of_visual(visual, urdf.parent, name):
                weight += own
        if name in hinge_carrying:
            far_screws = [] if hinge_carrying[name] in HINGES_WITH_ONE_HORN else FAR_HORN_SCREWS_IN_HINGE
            weight += weight_at_points(M3X6_SCREW_GRAMS, HORN_SCREWS_IN_HINGE + far_screws)
        else:
            motor_holder_screws = weight_at_points(M2X6_SCREW_GRAMS, MOTOR_HOLDER_SCREWS_IN_BASE)
            weight += motor_holder_screws + weight_at_points(BOARD_GRAMS, [BOARD_IN_BASE])
        upper_half_of_inertia = weight.inertia_about_centre()[np.triu_indices(3)]
        print(name, *(f"{x:.6g}" for x in (weight.kg, *weight.centre(), *upper_half_of_inertia)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
