#!/usr/bin/env python3
import math
import os
import struct
import sys
import xml.etree.ElementTree as ElementTree

from arm_torques import add, base_link, links_and_hinges_in_room, rotate, rotation_and_place

STANDS_ON_TABLE_WITHIN_METRES = 0.0002
HALF_DEGREE_STEPS_IN_HALF_A_TURN = 360


def corners_of(path):
    with open(path, "rb") as file:
        data = file.read()
    count = struct.unpack_from("<I", data, 80)[0]
    for triangle in range(count):
        numbers = struct.unpack_from("<9f", data, 84 + 50 * triangle + 12)
        yield from (numbers[0:3], numbers[3:6], numbers[6:9])


def outline_on_table_counterclockwise(robot, folder):
    link = next(link for link in robot.findall("link") if link.get("name") == base_link(robot))
    corners = []
    for visual in link.findall("visual"):
        rotation, place = rotation_and_place(visual)
        path = os.path.join(folder, visual.find("geometry/mesh").get("filename"))
        corners += [add(place, rotate(rotation, corner)) for corner in corners_of(path)]
    lowest = min(corner[2] for corner in corners)
    on_table = {(x, y) for x, y, height in corners if height < lowest + STANDS_ON_TABLE_WITHIN_METRES}
    left_to_right = sorted(on_table)
    return half_of_convex_hull(left_to_right) + half_of_convex_hull(left_to_right[::-1])


def half_of_convex_hull(points):
    kept = []
    for point in points:
        while len(kept) > 1 and not turns_left(kept[-2], kept[-1], point):
            kept.pop()
        kept.append(point)
    return kept[:-1]


def turns_left(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) > (b[1] - a[1]) * (c[0] - a[0])


def centre_of_mass(robot, load_kg, angles):
    links, _ = links_and_hinges_in_room(robot, angles)
    total, mass_times_place = 0.0, [0.0, 0.0, 0.0]
    for link in robot.findall("link"):
        inertial = link.find("inertial")
        rotation, place, _ = links[link.get("name")]
        own_centre = add(place, rotate(rotation, rotation_and_place(inertial)[1]))
        weights = [(float(inertial.find("mass").get("value")), own_centre)]
        if link.get("name") == "gripper_frame_link":
            weights.append((load_kg, place))
        for mass, centre in weights:
            total += mass
            mass_times_place = add(mass_times_place, [mass * x for x in centre])
    return [x / total for x in mass_times_place]


def distance_inside(outline, point):
    nearest = math.inf
    for a, b in zip(outline, outline[1:] + outline[:1]):
        side = (b[0] - a[0], b[1] - a[1])
        distance = (side[0] * (point[1] - a[1]) - side[1] * (point[0] - a[0])) / math.hypot(*side)
        nearest = min(nearest, distance)
    return nearest


def main() -> int:
    urdf, load_kg, turning_hinge, *angles_in_radians = sys.argv[1:]
    robot = ElementTree.parse(urdf).getroot()
    load_kg, turning_hinge, angles = float(load_kg), int(turning_hinge), [float(x) for x in angles_in_radians]
    outline = outline_on_table_counterclockwise(robot, os.path.dirname(urdf))

    def distance_inside_at(angle):
        turned = angles[:turning_hinge] + [angle] + angles[turning_hinge + 1:]
        return distance_inside(outline, centre_of_mass(robot, load_kg, turned))

    def tipping_angle(direction):
        angle, step = angles[turning_hinge], direction * math.radians(0.5)
        stands_at_first = distance_inside_at(angle) > 0

        def is_unchanged(at):
            return (distance_inside_at(at) > 0) == stands_at_first

        for _ in range(HALF_DEGREE_STEPS_IN_HALF_A_TURN):
            if not is_unchanged(angle + step):
                for _ in range(40):
                    step /= 2
                    if is_unchanged(angle + step):
                        angle += step
                return angle
            angle += step
        return math.nan

    print(f"{distance_inside_at(angles[turning_hinge]):.9f} {tipping_angle(-1):.9f} {tipping_angle(1):.9f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
