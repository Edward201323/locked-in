"""The two recordings of the default world "Two arms": one arm brings a block to the middle, and the other takes it from there to its place.
make_default_worlds.py writes them with the world.

The motions are made up from poses that the kinematics of check_fk.py give, and no arm is involved. Each file says that it was not made on an arm, so
play_on_arm.py and the simulator's menu keep it on the screen.
"""
import math
import pathlib
import sys
import xml.etree.ElementTree as ET

from scipy.optimize import least_squares

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parent.parent / "streamer")]
import check_fk  # noqa: E402
from stream_angles import format_sample  # noqa: E402

MIDDLE = (0.2, 0.0)  # In metres from the first arm, and as far from the second, which faces it.
SHOULDER = 0.0388
REST = [1.58, -93.28, 95.60, 78.73, 86.37, 0.13]  # In degrees, and how far the gripper is open.
FOLDED = (0.02762, -1.7763029864195181, 1.5569089278723629, 1.4089265850398867, 1.7692993877991494, 0, 0.10319929408849242)  # REST in the model's own joints.
BACK = [0, -40, -60, 40, -13, 0.4]
OPEN, SHUT = 0.5, 0.0
LOW, HIGH = 0.012, 0.09  # Of the finger tips over what the block stands on.
WIDE, NEAR = 0.008, 0.003  # From the fixed finger to the block: when it comes down, and when the gripper shuts.
NOT_FOR_THE_ARM = "#w made_by 0 0 recording"
PER_SECOND = 100


def around(x: float, y: float, side: float, up: float, gap: float, lean: float = 0) -> list[float]:
    """The pose with the fingers beside a block of that size, along the way outwards from the shoulder."""
    way = math.atan2(y, x - SHOULDER)

    def off(turns):
        links = check_fk.expected([*turns, OPEN])
        tip, opens, ahead = links["gripper_frame_link"][:3, 3], links["gripper_link"][:3, 0], -links["gripper_link"][:3, 2]
        leans = math.degrees(math.atan2(ahead[0] * math.cos(way) + ahead[1] * math.sin(way), -ahead[2]))
        away = side / 2 + gap
        return [100 * (tip[0] + away * math.cos(way) - x), 100 * (tip[1] + away * math.sin(way) - y), 100 * (tip[2] - up), 0.05 * (leans - lean),
                3 * (opens[0] * math.sin(way) - opens[1] * math.cos(way))]
    found = least_squares(off, [-math.degrees(way), 20, 20, 60, -13])
    assert found.cost < 0.02, (x, y, up, found)
    return [float(turn) for turn in found.x]


def carry(start: tuple, start_up: float, end: tuple, end_up: float, side: float) -> list[tuple]:
    """Takes hold of the block at one place and stands it at another. Each is how long it takes, and the pose then."""
    def at(place, up, gap, gripper, lean=0): return [*around(*place, side, up, gap, lean), gripper]
    return [(1.8, at(start, start_up + HIGH, WIDE, OPEN)), (1.2, at(start, start_up + LOW, WIDE, OPEN)), (0.4, at(start, start_up + LOW, NEAR, OPEN)), (1.0, at(start, start_up + LOW, NEAR, SHUT)),
            (0.4, at(start, start_up + LOW, NEAR, SHUT)), (1.2, at(start, start_up + HIGH, NEAR, SHUT)), (1.8, at(end, end_up + HIGH, 0, SHUT)), (1.4, at(end, end_up + LOW, 0, SHUT)), (0.4, at(end, end_up + LOW, 0, SHUT)),
            (0.8, at(end, end_up + LOW, 0, OPEN)), (0.4, at(end, end_up + LOW, NEAR, OPEN)), (1.2, at(end, end_up + HIGH, NEAR, OPEN))]


def motion(keys: list[tuple]) -> list[str]:
    now, count, lines = REST, 0, []
    for lasts, pose in [(0, REST), *keys]:
        steps = max(round(lasts * PER_SECOND), 1)
        for n in range(1, steps + 1):
            share = (1 - math.cos(math.pi * n / steps)) / 2
            between = [a + (b - a) * share for a, b in zip(now, pose)]
            lines.append(format_sample(count, 1_796_500_000 + count / PER_SECOND, [*(math.radians(turn) for turn in between[:5]), between[5]]) + " 0.000")
            count += 1
        now = pose
    return lines


def with_mark(samples: list[str]) -> list[str]:
    return [samples[0], NOT_FOR_THE_ARM, *samples[1:]]


def recordings(world: pathlib.Path) -> dict[str, str]:
    parts = {part.get("name"): part for part in ET.parse(world).getroot().iter("part")}
    block, goal, second = parts["block"], parts["goal"], parts["SO-101-2"]
    where = lambda part: (float(part.get("x")), float(part.get("y")))
    side = float(block.get("width"))
    from_second = lambda place: (float(second.get("x")) - place[0], float(second.get("y")) - place[1])
    brings = carry(where(block), 0, MIDDLE, 0, side)
    takes = carry(from_second(MIDDLE), 0, from_second(where(goal)), float(goal.get("height")), side)
    clear = sum(lasts for lasts, _ in brings) + 0.6
    ways = {
        "brings": [*brings, (1.4, BACK), (4, BACK), (2, REST)],
        "takes": [(2, BACK), (clear - 2, BACK), *takes, (2, REST)],
    }
    return {name: "\n".join(["# so101-angles v1", "# made up by simulator/tools/make_two_arms.py, not on an arm", *with_mark(motion(way))]) + "\n" for name, way in ways.items()}


def write_beside(world: pathlib.Path) -> None:
    folder = world.parent / "recordings"
    folder.mkdir(exist_ok=True)
    for name, text in recordings(world).items():
        (folder / f"{name}.txt").write_text(text)
        print(folder / f"{name}.txt")
