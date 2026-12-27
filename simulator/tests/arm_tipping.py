#!/usr/bin/env python3
"""When the arm tips over if nobody screwed it down: when its center of mass is no longer above the outline of its base. From the
weights in the URDF and the corners in its STL files alone.

    python arm_tipping.py robot.urdf load hinge angles
        load     kilograms at gripper_frame_link, between the fingertips
        hinge    which one goes on turning, counted from 0
        angles   one for each hinge in radians, as for arm_torques.py

Prints three numbers: how many metres the center of mass is inside the outline at these angles (less than 0 if it is outside),
and the angles nearest below and above at which that hinge brings it to the edge, or nan if there is none within half a turn. It
shares no code with the simulator: physics_tests holds its loose arm against this (`physics_tests loose`).
"""

import math
import os
import struct
import sys
import xml.etree.ElementTree as ElementTree

from arm_torques import base_of, origin, plus, stand, turned

FLAT = 0.0002  # Metres. The corners that are at most this much above the lowest one stand on the table.


def corners_of(path):
    with open(path, "rb") as file:
        data = file.read()
    count = struct.unpack_from("<I", data, 80)[0]
    for triangle in range(count):
        numbers = struct.unpack_from("<9f", data, 84 + 50 * triangle + 12)
        yield from (numbers[0:3], numbers[3:6], numbers[6:9])


def outline_of_base(robot, folder):
    """The corners around what stands on the table, seen from above, counterclockwise."""
    link = next(link for link in robot.findall("link") if link.get("name") == base_of(robot))
    corners = []
    for visual in link.findall("visual"):
        turn, place = origin(visual)
        path = os.path.join(folder, visual.find("geometry/mesh").get("filename"))
        corners += [plus(place, turned(turn, corner)) for corner in corners_of(path)]
    lowest = min(corner[2] for corner in corners)
    flat = sorted({(corner[0], corner[1]) for corner in corners if corner[2] < lowest + FLAT})

    def half(points):
        kept = []
        for p in points:
            while len(kept) > 1 and ((kept[-1][0] - kept[-2][0]) * (p[1] - kept[-2][1])
                                     <= (kept[-1][1] - kept[-2][1]) * (p[0] - kept[-2][0])):
                kept.pop()
            kept.append(p)
        return kept[:-1]

    return half(flat) + half(flat[::-1])


def centre_of_mass(robot, load, angles):
    where, _ = stand(robot, angles)
    total, sums = 0.0, [0.0, 0.0, 0.0]
    for link in robot.findall("link"):
        inertial = link.find("inertial")
        turn, place, _ = where[link.get("name")]
        weighed = [(float(inertial.find("mass").get("value")), plus(place, turned(turn, origin(inertial)[1])))]
        if link.get("name") == "gripper_frame_link":
            weighed.append((load, place))
        for mass, centre in weighed:
            total += mass
            sums = plus(sums, [mass * x for x in centre])
    return [x / total for x in sums]


def inside(outline, point):
    """How far the point is from the nearest side, less than 0 if it is beyond one."""
    least = math.inf
    for a, b in zip(outline, outline[1:] + outline[:1]):
        side = (b[0] - a[0], b[1] - a[1])
        least = min(least, (side[0] * (point[1] - a[1]) - side[1] * (point[0] - a[0])) / math.hypot(*side))
    return least


def main() -> int:
    robot = ElementTree.parse(sys.argv[1]).getroot()
    load, hinge, angles = float(sys.argv[2]), int(sys.argv[3]), [float(x) for x in sys.argv[4:]]
    outline = outline_of_base(robot, os.path.dirname(sys.argv[1]))

    def margin(angle):
        return inside(outline, centre_of_mass(robot, load, angles[:hinge] + [angle] + angles[hinge + 1:]))

    def edge(way):
        here, step = angles[hinge], way * math.radians(0.5)
        isInside = margin(here) > 0
        for _ in range(360):
            if (margin(here + step) > 0) != isInside:
                for _ in range(40):
                    step /= 2
                    if (margin(here + step) > 0) == isInside:
                        here += step
                return here
            here += step
        return math.nan

    print(f"{margin(angles[hinge]):.9f} {edge(-1):.9f} {edge(1):.9f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
