#!/usr/bin/env python3
"""How far the drawer of a loose cabinet comes out until the cabinet tips over: when the center of mass of all that the cabinet
bears is above the front edge of its floor. From its measures and weights alone, with level ground below it.

    python drawer_tipping.py deep wide high wall density load behind
        deep wide high   of the shut cabinet in metres, without its handle
        wall             how thick each of its walls and the drawer's are, in metres
        density          kg/m3
        load behind      kilograms of what lies in the drawer, and how many metres its middle is behind the cabinet's front face
                         while the drawer is shut

Prints the metres, or nan if it stands however far the drawer comes out. It shares no code with the simulator: physics_tests
holds its cabinet against this (`physics_tests open`).
"""

import math
import sys

GAP = 0.001  # Between the drawer and the cabinet around it, on each side and behind it.
BAR_LENGTH, BAR_THICKNESS, BAR_MIDDLE = 0.034, 0.010, 0.030  # Of the handle, in front of the face.
END_WIDTH, END_THICKNESS, END_LENGTH = 0.008, 0.010, 0.035


def block(deep, wide, high, middle):
    """Its volume, and where its middle is behind the front face."""
    return deep * wide * high, middle


def together(blocks):
    volume = sum(own for own, _ in blocks)
    return volume, sum(own * middle for own, middle in blocks) / volume


def main():
    deep, wide, high, wall, density, load, behind = map(float, sys.argv[1:])
    frame = together([
        block(deep - wall, wide, high, (deep + wall) / 2),  # All that is behind the drawer's front,
        block(-(deep - 2 * wall), wide - 2 * wall, high - 2 * wall, deep / 2),  # but hollow.
    ])
    drawer_deep, drawer_wide, drawer_high = deep - 2 * wall - GAP, wide - 2 * (wall + GAP), high - 2 * (wall + GAP)
    drawer = together([
        block(wall, wide, high - wall / 2, wall / 2),  # Its front does not reach down to the ground.
        block(drawer_deep, drawer_wide, drawer_high, wall + drawer_deep / 2),
        block(-(drawer_deep - 2 * wall), drawer_wide - 2 * wall, drawer_high - wall, wall + drawer_deep / 2),
        (math.pi / 4 * BAR_THICKNESS ** 2 * BAR_LENGTH, -BAR_MIDDLE),
        (2 * END_WIDTH * END_THICKNESS * END_LENGTH, -END_LENGTH / 2),
    ])
    edge = wall  # The floor of the cabinet begins behind the drawer's front.
    moment = density * (frame[0] * (frame[1] - edge) + drawer[0] * (drawer[1] - edge)) + load * (behind - edge)
    comes_out = moment / (density * drawer[0] + load)
    print(comes_out if comes_out < 0.75 * drawer_deep else math.nan)


if __name__ == "__main__":
    main()
