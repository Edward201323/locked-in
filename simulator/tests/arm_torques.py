#!/usr/bin/env python3
import math
import sys
import xml.etree.ElementTree as ElementTree

GRAVITY = 9.81


def matrix_product(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def rotate(m, v):
    return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]


def add(a, b):
    return [x + y for x, y in zip(a, b)]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def rotation_about(axis, angle):
    size = math.sqrt(sum(x * x for x in axis))
    x, y, z = (part / size for part in axis)
    c, s = math.cos(angle), math.sin(angle)
    return [[c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
            [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
            [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)]]


def rotation_and_place(element):
    origin = element.find("origin")

    def read(name):
        numbers = origin.get(name) if origin is not None else None
        return [float(x) for x in (numbers or "0 0 0").split()]

    roll, pitch, yaw = read("rpy")
    yaw_then_pitch = matrix_product(rotation_about([0, 0, 1], yaw), rotation_about([0, 1, 0], pitch))
    return matrix_product(yaw_then_pitch, rotation_about([1, 0, 0], roll)), read("xyz")


def base_link(robot):
    children = {joint.find("child").get("link") for joint in robot.findall("joint")}
    return next(link.get("name") for link in robot.findall("link") if link.get("name") not in children)


def links_and_hinges_in_room(robot, angles):
    base = base_link(robot)
    identity = rotation_about([1, 0, 0], 0)
    links = {base: (identity, [0, 0, 0], [])}
    hinges, reached = [], [base]
    for parent in reached:
        for joint in robot.findall("joint"):
            if joint.find("parent").get("link") != parent:
                continue
            parent_rotation, parent_place, hinges_to_base = links[parent]
            own_rotation, own_place = rotation_and_place(joint)
            place = add(parent_place, rotate(parent_rotation, own_place))
            rotation = matrix_product(parent_rotation, own_rotation)
            if joint.get("type") != "fixed":
                axis = [float(x) for x in joint.find("axis").get("xyz").split()]
                hinges_to_base = hinges_to_base + [len(hinges)]
                hinges.append((place, rotate(rotation, axis)))
                rotation = matrix_product(rotation, rotation_about(axis, angles[len(hinges) - 1]))
            child = joint.find("child").get("link")
            links[child] = (rotation, place, hinges_to_base)
            reached.append(child)
    return links, hinges


def torques_at(robot, angles):
    links, hinges = links_and_hinges_in_room(robot, angles)
    torques = [0.0] * len(hinges)
    for link in robot.findall("link"):
        inertial = link.find("inertial")
        rotation, place, hinges_to_base = links[link.get("name")]
        weight = [0, 0, -GRAVITY * float(inertial.find("mass").get("value"))]
        centre_of_mass = add(place, rotate(rotation, rotation_and_place(inertial)[1]))
        for hinge in hinges_to_base:
            hinge_place, axis = hinges[hinge]
            lever = [c - h for c, h in zip(centre_of_mass, hinge_place)]
            torques[hinge] -= sum(a * t for a, t in zip(axis, cross(lever, weight)))
    return torques


def main() -> int:
    urdf, *angles_in_radians = sys.argv[1:]
    torques = torques_at(ElementTree.parse(urdf).getroot(), [float(angle) for angle in angles_in_radians])
    print(" ".join(f"{torque:.9f}" for torque in torques))
    return 0


if __name__ == "__main__":
    sys.exit(main())
