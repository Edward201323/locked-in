#!/usr/bin/env python3
"""What each link of the arm weighs, where, and how it resists turning, added up from its parts.

    python arm_weights.py robot.urdf

Prints a line for each link: name, kg, centre of mass, and ixx ixy ixz iyy iyz izz about that centre, in SI units and the link's
axes. From the URDF it takes where the parts and the hinges are, none of the weights: physics_tests holds those against this.
"""

import pathlib
import sys
import xml.etree.ElementTree as ElementTree

import numpy as np

# Grams. PRINTS and SERVO are what TheRobotStudio's CAD gives its parts: with them alone, each of even density, every link of
# the original URDF comes out, its centre to 0.01 mm. A shop's printed set for one arm weighs 281 g
# (roboticgen3d.com/marketplace/so-101-robot-arm-kit), these 284 g.
PRINTS = {
    "base_so101_v2": 66, "base_motor_holder_so101_v1": 17, "waveshare_mounting_plate_so101_v2": 6,
    "rotation_pitch_so101_v1": 28, "motor_holder_so101_base_v1": 14,
    "upper_arm_so101_v1": 45,
    "under_arm_so101_v1": 35, "motor_holder_so101_wrist_v1": 11,
    "wrist_roll_pitch_so101_v2": 21,
    "wrist_roll_follower_so101_v1": 29,
    "moving_jaw_so101_v1": 12,
}
# Feetech's data sheet says 55 g and not whether the horns (about 3 g) and the cable (about 2 g) are in that. So this may be 3 g
# too much or 5 g too little.
SERVO = 58
# Steel, pan head (DIN 7985, micrometals.co.in/iso-14583-din-7985-screw-weight-chart).
M3X6, M2X6 = 0.63, 0.23
# Waveshare's Bus Servo Adapter (A), waveshare.com/bus-servo-adapter-a.htm.
BOARD = 16

# Which screws go where: huggingface.co/docs/lerobot/en/so101, and the holes for them in the meshes. In metres.
# Those at a hinge turn with the link that it carries. In the hinge's axes, z along it: four into the servo's horn, one that holds
# the horn, and four into the horn on the servo's other side.
RING = [(0.007 * np.cos(a), 0.007 * np.sin(a)) for a in np.radians([45, 135, 225, 315])]
HORN_SCREWS = [(0, 0, 0)] + [(x, y, -0.003) for x, y in RING]
FAR_HORN_SCREWS = [(x, y, 0.039) for x, y in RING]
ONE_HORN = {"wrist_roll"}
# Those that hold a servo, in the axes of its mesh.
SERVO_SCREWS = [(-0.016, -0.01, 0.017), (-0.016, 0.01, 0.017)]
FAR_SERVO_SCREWS = [(-0.02, -0.01, -0.017), (-0.02, 0.01, -0.017)]
TWO_SCREWS = {"wrist_link"}
# On the base, in its axes: one screw on each side of the motor holder, and the board on the outside of its plate.
MOTOR_HOLDER_SCREWS = [(0.0063, -0.022, 0.049), (0.0063, 0.022, 0.049)]
BOARD_PLACE = (-0.036, 0, 0.0474)


class Weight:
    """Kilograms, kilograms times place, and the sums of x*x, x*y and so on."""

    def __init__(self, kg=0.0, first=np.zeros(3), squares=np.zeros((3, 3))):
        self.kg, self.first, self.squares = kg, first, squares

    def __add__(self, other):
        return Weight(self.kg + other.kg, self.first + other.first, self.squares + other.squares)


def at_points(grams, places) -> Weight:
    places = np.array(places, float)
    return Weight(grams / 1000 * len(places), grams / 1000 * places.sum(0), grams / 1000 * places.T @ places)


def of_mesh(grams, triangles) -> Weight:
    """Of even density. `triangles` has three corners for each."""
    volumes = np.einsum("ij,ij->i", triangles[:, 0], np.cross(triangles[:, 1], triangles[:, 2])) / 6
    sums = triangles.sum(1)
    density = grams / 1000 / volumes.sum()
    squares = np.einsum("i,ijk,ijl->kl", volumes, triangles, triangles) + np.einsum("i,ik,il->kl", volumes, sums, sums)
    return Weight(grams / 1000, density * volumes @ sums / 4, density * squares / 20)


def triangles_of(path) -> np.ndarray:
    facet = np.dtype([("normal", "<3f4"), ("corners", "<(3,3)f4"), ("more", "<u2")])
    return np.fromfile(path, facet, offset=84)["corners"].astype(float)


def origin(element):
    """The turn and the place that an <origin> gives."""
    found = element.find("origin")
    (r, p, y), place = ([float(x) for x in found.get(name).split()] for name in ("rpy", "xyz"))
    c, s = np.cos, np.sin
    return (np.array([[c(y), -s(y), 0], [s(y), c(y), 0], [0, 0, 1]]) @ np.array([[c(p), 0, s(p)], [0, 1, 0], [-s(p), 0, c(p)]])
            @ np.array([[1, 0, 0], [0, c(r), -s(r)], [0, s(r), c(r)]])), np.array(place)


def main() -> int:
    path = pathlib.Path(sys.argv[1])
    robot = ElementTree.parse(path).getroot()
    hinge_of = {joint.find("child").get("link"): joint.get("name") for joint in robot.findall("joint") if joint.get("type") == "revolute"}
    for link in robot.findall("link"):
        name = link.get("name")
        if not link.findall("visual"):
            continue
        weight = Weight()
        for part in link.findall("visual"):
            turn, place = origin(part)
            mesh = path.parent / part.find("geometry/mesh").get("filename")
            triangles = triangles_of(mesh) @ turn.T + place
            if mesh.stem in PRINTS:
                weight += of_mesh(PRINTS[mesh.stem], triangles)
                continue
            weight += of_mesh(SERVO, triangles)
            screws = SERVO_SCREWS + ([] if name in TWO_SCREWS else FAR_SERVO_SCREWS)
            weight += at_points(M2X6, np.array(screws) @ turn.T + place)
        if name in hinge_of:
            weight += at_points(M3X6, HORN_SCREWS + ([] if hinge_of[name] in ONE_HORN else FAR_HORN_SCREWS))
        else:
            weight += at_points(M2X6, MOTOR_HOLDER_SCREWS) + at_points(BOARD, [BOARD_PLACE])
        centre = weight.first / weight.kg
        spread = weight.squares - weight.kg * np.outer(centre, centre)
        inertia = np.trace(spread) * np.eye(3) - spread
        print(name, *(f"{x:.6g}" for x in (weight.kg, *centre, *inertia[np.triu_indices(3)])))
    return 0


if __name__ == "__main__":
    sys.exit(main())
