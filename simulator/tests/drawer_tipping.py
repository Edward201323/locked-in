#!/usr/bin/env python3
import math
import sys

GAP_AROUND_DRAWER = 0.001
HANDLE_BAR_LENGTH, HANDLE_BAR_THICKNESS, HANDLE_BAR_FROM_FACE = 0.034, 0.010, 0.030
HANDLE_END_WIDTH, HANDLE_END_THICKNESS, HANDLE_END_LENGTH = 0.008, 0.010, 0.035
MOST_OPEN_SHARE_OF_DRAWER = 0.75


def block(depth, width, height, middle_behind_face):
    return depth * width * height, middle_behind_face


def hollow(depth, width, height, middle_behind_face):
    return block(-depth, width, height, middle_behind_face)


def volume_and_middle(blocks):
    volume = sum(own for own, _ in blocks)
    return volume, sum(own * middle for own, middle in blocks) / volume


def main():
    depth, width, height, wall, density, load_kg, load_behind_face = map(float, sys.argv[1:])
    frame_volume, frame_middle = volume_and_middle([
        block(depth - wall, width, height, (depth + wall) / 2),
        hollow(depth - 2 * wall, width - 2 * wall, height - 2 * wall, depth / 2),
    ])
    box_depth = depth - 2 * wall - GAP_AROUND_DRAWER
    box_width = width - 2 * (wall + GAP_AROUND_DRAWER)
    box_height = height - 2 * (wall + GAP_AROUND_DRAWER)
    box_middle = wall + box_depth / 2
    front_height = height - wall / 2
    drawer_volume, drawer_middle = volume_and_middle([
        block(wall, width, front_height, wall / 2),
        block(box_depth, box_width, box_height, box_middle),
        hollow(box_depth - 2 * wall, box_width - 2 * wall, box_height - wall, box_middle),
        (math.pi / 4 * HANDLE_BAR_THICKNESS ** 2 * HANDLE_BAR_LENGTH, -HANDLE_BAR_FROM_FACE),
        (2 * HANDLE_END_WIDTH * HANDLE_END_THICKNESS * HANDLE_END_LENGTH, -HANDLE_END_LENGTH / 2),
    ])
    front_edge_of_floor = wall
    frame_moment = frame_volume * (frame_middle - front_edge_of_floor)
    drawer_moment = drawer_volume * (drawer_middle - front_edge_of_floor)
    load_moment = load_kg * (load_behind_face - front_edge_of_floor)
    moment_when_shut = density * (frame_moment + drawer_moment) + load_moment
    tips_when_open_by = moment_when_shut / (density * drawer_volume + load_kg)
    print(tips_when_open_by if tips_when_open_by < MOST_OPEN_SHARE_OF_DRAWER * box_depth else math.nan)


if __name__ == "__main__":
    main()
