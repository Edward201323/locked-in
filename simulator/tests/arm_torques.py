#!/usr/bin/env python3
"""How much torque each joint of the arm must hold when it stands still: the sum of weight times lever, from the URDF alone.

    python arm_torques.py robot.urdf angles    # one angle for each hinge in radians, in the order in which the URDF hangs them on each other

Prints one torque in N m for each hinge, positive where the motor must turn it along its axis. It shares no code with the
simulator: physics_tests holds its arm against this (`physics_tests arm`).
"""

import math
import sys
import xml.etree.ElementTree as ElementTree

GRAVITY = 9.81


def times(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def turned(m, v):
    return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]


def plus(a, b):
    return [x + y for x, y in zip(a, b)]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def about(axis, angle):
    """The matrix that turns by an angle about an axis (Rodrigues)."""
    size = math.sqrt(sum(x * x for x in axis))
    x, y, z = (part / size for part in axis)
    c, s = math.cos(angle), math.sin(angle)
    return [[c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
            [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
            [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)]]


def origin(element):
    found = element.find("origin")
    read = lambda name: [float(x) for x in (found.get(name) if found is not None and found.get(name) else "0 0 0").split()]
    roll, pitch, yaw = read("rpy")
    return times(times(about([0, 0, 1], yaw), about([0, 1, 0], pitch)), about([1, 0, 0], roll)), read("xyz")


def base_of(robot):
    children = {joint.find("child").get("link") for joint in robot.findall("joint")}
    return next(link.get("name") for link in robot.findall("link") if link.get("name") not in children)


def stand(robot, angles):
    """Where each link is, with the numbers of the hinges between it and the base, and where each hinge is, with its axis."""
    joints, base = robot.findall("joint"), base_of(robot)
    where = {base: (about([1, 0, 0], 0), [0, 0, 0], [])}
    hinges, reached = [], [base]
    for parent in reached:
        for joint in joints:
            if joint.find("parent").get("link") != parent:
                continue
            turn, place, above = where[parent]
            own_turn, own_place = origin(joint)
            place, turn = plus(place, turned(turn, own_place)), times(turn, own_turn)
            if joint.get("type") != "fixed":
                axis = [float(x) for x in joint.find("axis").get("xyz").split()]
                above = above + [len(hinges)]
                hinges.append((place, turned(turn, axis)))
                turn = times(turn, about(axis, angles[len(hinges) - 1]))
            child = joint.find("child").get("link")
            where[child] = (turn, place, above)
            reached.append(child)
    return where, hinges


def torques_at(robot, angles):
    where, hinges = stand(robot, angles)
    torques = [0.0] * len(hinges)
    for link in robot.findall("link"):
        inertial = link.find("inertial")
        turn, place, above = where[link.get("name")]
        weight = [0, 0, -GRAVITY * float(inertial.find("mass").get("value"))]
        centre = plus(place, turned(turn, origin(inertial)[1]))
        for hinge in above:
            at, axis = hinges[hinge]
            pull = cross([c - a for c, a in zip(centre, at)], weight)
            torques[hinge] -= sum(a * p for a, p in zip(axis, pull))
    return torques


def main() -> int:
    torques = torques_at(ElementTree.parse(sys.argv[1]).getroot(), [float(x) for x in sys.argv[2:]])
    print(" ".join(f"{torque:.9f}" for torque in torques))
    return 0


if __name__ == "__main__":
    sys.exit(main())
