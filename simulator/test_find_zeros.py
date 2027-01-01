#!/usr/bin/env python3
import math
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "tools"))
import find_zeros  # noqa: E402

RINGS_ARE_OFF_DEGREES = 0.4


def block(low, high, turn_degrees=0.0) -> np.ndarray:
    corner = lambda *which: [high[k] if upper else low[k] for k, upper in enumerate(which)]
    triangles = []
    for axis in range(3):
        for side in (0, 1):
            around = []
            for a, b in ((0, 0), (1, 0), (1, 1), (0, 1)):
                which = [a, b]
                which.insert(axis, side)
                around.append(corner(*which))
            if (side == 0) != (axis == 1):
                around.reverse()
            triangles += [[around[0], around[1], around[2]], [around[0], around[2], around[3]]]
    c, s = math.cos(math.radians(turn_degrees)), math.sin(math.radians(turn_degrees))
    return np.array(triangles, float) @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]).T


class TwoBlocks:
    def __init__(self, still, moving) -> None: self.both = still, moving

    def around_axis(self, _joint): return self.both


def main() -> int:
    failed = []

    def check(what, ok, seen):
        print(f"{'ok  ' if ok else 'FAIL'}  {what}" + ("" if ok else f"\n      saw: {seen}"))
        if not ok: failed.append(what)

    low, high = (20, 0, -5), (40, 6, 5)
    inner_corner = math.degrees(math.atan2(6, 20))
    for turned in (0, 10, -25):
        seen = find_zeros.contacts(TwoBlocks(block(low, high, 90), block(low, high, turned)), "")
        wanted = {"+": 90 - turned - inner_corner, "-": 90 - turned + inner_corner - 360}
        for side, degrees in wanted.items():
            check(
                f"a block turned by {turned} degrees meets the one at 90 after {degrees:.1f} degrees",
                abs(seen[side][0] - degrees) < RINGS_ARE_OFF_DEGREES and seen[side][2] * float(side + "1") >= seen[side][0] * float(side + "1"),
                seen,
            )

    model = find_zeros.Model()
    stops = find_zeros.zeros_from_stops(model)
    in_map = {}
    for line in (HERE / "joint_map.txt").read_text().splitlines():
        words = line.split("#")[0].split()
        if words: in_map[words[0]] = float(words[2])
    mean, sd = find_zeros.fitted(stops, find_zeros.LoggedPoses(), find_zeros.Heights(model), draws=3000)
    for joint, zero, off in zip(find_zeros.FOUND, mean, sd):
        check(f"joint_map.txt has the {joint} where the real arm's ends and runs put it", abs(in_map[joint] - zero) < off, (in_map[joint], zero, off))
    print(f"{len(failed)} checks FAILED." if failed else "Every check passed.")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
