#!/usr/bin/env python3
"""Writes the worlds that come with the program: simulator/default_worlds/NAME/scene.xml, and the recordings of the one with two arms.

    python simulator/tools/make_default_worlds.py            # all of them
    python simulator/tools/make_default_worlds.py DIR        # into another folder

test_default_worlds.py checks what comes out: that nothing is in anything else, that the arm gets at all it is to handle, and what happens after Play.
Lengths are in metres. x = y = 0 is where the arm stands, it looks along x, and what is `on_table` has its height measured from the table's top.
"""
import math
import pathlib
import random
import sys
from xml.sax.saxutils import quoteattr

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import make_two_arms  # noqa: E402

TABLE = (0.60, 1.40, 0.73)
TABLE_AT = (0.20, 0.0)
ARM_ABOVE_ITS_ZERO = -0.0024002597058258218  # Where the lowest point of the arm's base is in its own model.
FOV_DEGREES = 38
MATERIALS = {  # As in src/materials.h: density, friction, bounce.
    "Plastic": (620, 0.4, 0.3), "Wood": (700, 0.45, 0.4), "Metal": (7850, 0.35, 0.5), "Rubber": (1100, 0.9, 0.75), "Ice": (917, 0.03, 0.05), "Oak": (720, 0.4, 0)}
RED, ORANGE, YELLOW, GREEN, BLUE, PURPLE = (0.01, 0.75, 0.85), (0.08, 0.80, 0.95), (0.13, 0.75, 0.95), (0.38, 0.55, 0.65), (0.58, 0.65, 0.80), (0.76, 0.40, 0.70)
WHITE, BLACK = (0.10, 0.03, 0.95), (0.60, 0.10, 0.22)
PINE, STEEL, GRAY = (0.09, 0.45, 0.80), (0.6, 0.02, 0.85), (0.6, 0.03, 0.55)
# The arm in the lifting test: the angle of each joint in radians, in the order of the model. Its fingers lie side by side, partly open, and point 12 degrees up. Under
# its own weight and that of 50 g it sinks until they are about level.
STRETCHED_OUT = (-0.0244, 0.0744, 0.5993, -0.8831, 1.6195, 0, 0.2)
ON_BOTH_FINGERS = (0.345, 0.0125, 0.1845)  # Where the weight's middle is, seen from above, and how high its lowest edge is over the table's top.


def words(**values) -> str:
    def word(value):
        if isinstance(value, bool): return "true" if value else "false"
        return value if isinstance(value, str) else repr(round(value, 9))
    return " ".join(f"{name}={quoteattr(word(value))}" for name, value in values.items())


def part(name, shape, size, at, on_table=0.0, turn=(0, 0, 0), color=WHITE, material="Plastic", anchored=False, density=None, **more) -> str:
    """`at` is its middle seen from above, and `on_table` how high its lowest point is over the table's top."""
    kilos, friction, bounce = MATERIALS[material]
    x, y, z = turn
    wide, deep, high = size
    return words(name=name, shape=shape, x=at[0], y=at[1], up=TABLE[2] + on_table, turn_x=x, turn_y=y, turn_z=z, width=wide, depth=deep, height=high,
                 keep_proportions=shape == "ball", painted=shape != "table", hue=color[0], strength=color[1], brightness=color[2], anchored=anchored,
                 density=kilos if density is None else density, friction=friction, bounce=bounce, look=material, **more)


def opens(name, shape, size, at, turn, color, **more) -> str:
    """Its frame is white, and the lid, the door or the drawer has the color."""
    return part(name, shape, size, at, turn=(0, 0, turn), color=WHITE, opening=0, opening_hue=color[0], opening_strength=color[1], opening_brightness=color[2],
                moves="normal", **more)


def cube(name, side, at, color, turn=0.0, **more) -> str: return part(name, "box", (side,) * 3, at, turn=(0, 0, turn), color=color, **more)


def arm(joints=None, name="SO-101", at=(0, 0), turn=0, recording="") -> str:
    led = {"follows_arm": True} if joints is None else {"follows_arm": False, "joints": " ".join(repr(angle) for angle in joints)}
    job = {"job": "recording", "recording": recording} if recording else {}
    return words(name=name, shape="so101", x=at[0], y=at[1], up=TABLE[2], turn_x=0, turn_y=0, turn_z=turn, **led, anchored=True, **job)


def view(eye, looks_at) -> str:
    way = [b - a for a, b in zip(eye, looks_at)]
    return words(x=eye[0], y=eye[1], z=eye[2], heading=math.degrees(math.atan2(way[1], way[0])), pitch=math.degrees(math.atan2(way[2], math.hypot(*way[:2]))), table_grid=False)


def world(eye, looks_at, things, joints=None, recording="") -> str:
    table = part("table", "table", TABLE, TABLE_AT, on_table=-TABLE[2], material="Oak", anchored=True)
    parts = "\n".join(f"    <part {text}/>" for text in [arm(joints, recording=recording), table, *things])
    return f'''<!-- A scene of the SO-101 simulator. Lengths are in metres, turns in degrees, densities in kg/m3, colours from 0 to 1. -->
<scene version="3" floor="{ARM_ABOVE_ITS_ZERO - TABLE[2]!r}" gravity="9.8">
    <view {view(eye, looks_at)}/>
{parts}
</scene>
'''


def around(distance, degrees) -> tuple[float, float]:
    """So far from where the arm turns, and so many degrees to its left. From above the gripper gets down to 25 cm, and with something in it 10 cm over the table to 24."""
    kTurnsAt = 0.0388
    return kTurnsAt + distance * math.cos(math.radians(degrees)), distance * math.sin(math.radians(degrees))


def pick_and_place() -> str:
    blocks = [("red block", RED, 0.20, -38, 10), ("yellow block", YELLOW, 0.24, -20, -25), ("green block", GREEN, 0.18, -4, 35), ("blue block", BLUE, 0.24, 7, 5), ("orange block", ORANGE, 0.21, 24, -15)]
    return world((0.86, -0.62, 0.52), (0.14, 0.03, 0.05), [
        *(cube(name, 0.03, around(away, degrees), color, turn) for name, color, away, degrees, turn in blocks),
        part("bin", "bin", (0.13, 0.13, 0.05), around(0.23, 62), turn=(0, 0, 62), color=WHITE)])


def stacking() -> str:
    places = [(0.17, -30), (0.24, -18), (0.17, 0), (0.24, 0), (0.17, 30), (0.24, 18)]
    colors = [RED, ORANGE, BLUE, YELLOW, PURPLE, GREEN]
    return world((0.80, -0.62, 0.42), (0.13, 0.0, 0.05), [
        cube(f"block-{n}", 0.035, around(away, degrees), color, degrees, material="Wood") for n, ((away, degrees), color) in enumerate(zip(places, colors), 1)])


def open_things() -> str:
    """Their handles are where arm_opens.py can lead the arm to them, one after the other: so far along a line from the shoulder that is turned to the left, and so far
    to the left of it."""
    sys.path[:0] = [str(HERE.parent)]
    from arm_opens import SHOULDER, where_handle_is
    box, cabinet, drawers = (0.12, 0.12, 0.08), (0.12, 0.12, 0.10), (0.11, 0.12, 0.10)

    def at(shape, size, line, away, aside, turn):
        c, s = math.cos(math.radians(line)), math.sin(math.radians(line))
        return where_handle_is(shape, size, (SHOULDER + away * c - aside * s, away * s + aside * c), turn)
    lid, door, drawer = at("box_with_lid", box, -30, 0.18, -0.18, 60), at("cabinet_with_door", cabinet, 40, 0.32, 0.15, 40), at("cabinet_with_drawer", drawers, 0, 0.31, 0, 0)
    inside = 0.004  # On the box's floor, which is as thick as its walls.
    return world((-0.36, -0.74, 0.62), (0.22, 0.0, 0.03), [
        opens("box with lid", "box_with_lid", box, lid, 60, RED),
        opens("cabinet with door", "cabinet_with_door", cabinet, door, 40, GREEN, hinge="right"),
        opens("cabinet with drawer", "cabinet_with_drawer", drawers, drawer, 0, BLUE),
        cube("yellow block", 0.025, lid, YELLOW, 60, on_table=inside)])


def lifting_test() -> str:
    """The motors of an SO-101 that does not follow the real one hold the pose that it is saved in, so this one can begin stretched out. One that is led begins folded."""
    grams, size = 50, (0.05, 0.06, 0.02)
    density = grams / 1000 / (size[0] * size[1] * size[2])
    return world((0.55, -0.95, 0.42), (0.20, 0.0, 0.10), [
        part("weight", "box", size, ON_BOTH_FINGERS[:2], on_table=ON_BOTH_FINGERS[2], turn=(0, -7, 0), color=ORANGE, material="Rubber", density=density)], STRETCHED_OUT)


def slide_test() -> str:
    """The four begin side by side near the top of a board that leans by 28 degrees: tan 28 = 0.53. Two things rub with the root of the product of their frictions, so
    on the plastic board rubber has 0.60 and stays. Wood has 0.42, plastic 0.40 and ice 0.11: they slide."""
    leans, long, wide, thick, side, gap = 28, 0.26, 0.26, 0.012, 0.035, 0.0003
    middle_x, low_end_y = 0.33, 0.30
    c, s = math.cos(math.radians(leans)), math.sin(math.radians(leans))
    board_y = low_end_y + long / 2 * c
    board = part("board", "box", (wide, long, thick), (middle_x, board_y), turn=(leans, 0, 0), color=WHITE, anchored=True)
    middle_up = (long * s + thick * c) / 2
    from_middle = long / 2 - 0.035
    off_board = thick / 2 + side / 2 + gap
    y, up = board_y + from_middle * c - off_board * s, middle_up + from_middle * s + off_board * c
    lowest = up - side / 2 * (c + s)
    kinds = [("rubber", BLACK, "Rubber"), ("wood", PINE, "Wood"), ("plastic", RED, "Plastic"), ("ice", WHITE, "Ice")]
    return world((0.98, -0.60, 0.52), (0.24, 0.17, 0.04), [board, *(
        part(f"{name} block", "box", (side,) * 3, (middle_x + (n - 1.5) * 0.06, y), on_table=lowest, turn=(leans, 0, 0), color=color, material=material)
        for n, (name, color, material) in enumerate(kinds))])


def sorting() -> str:
    blue, orange = BLUE, ORANGE
    things = [
        ("blue block", "box", (0.03,) * 3, blue, "Plastic", 0.17, -33), ("orange ball", "ball", (0.034,) * 3, orange, "Rubber", 0.24, -27),
        ("orange can", "cylinder", (0.03, 0.03, 0.045), orange, "Metal", 0.17, -11), ("blue can", "cylinder", (0.032, 0.032, 0.04), blue, "Wood", 0.24, -9),
        ("blue ball", "ball", (0.032,) * 3, blue, "Plastic", 0.17, 11), ("orange block", "box", (0.03, 0.03, 0.04), orange, "Wood", 0.24, 9),
        ("orange brick", "box", (0.03, 0.045, 0.025), orange, "Plastic", 0.17, 33), ("blue brick", "box", (0.028, 0.045, 0.03), blue, "Rubber", 0.24, 27)]
    return world((0.92, -0.42, 0.62), (0.13, 0.0, 0.03), [
        part("blue bin", "bin", (0.13, 0.13, 0.05), around(0.23, -72), turn=(0, 0, -72), color=blue), part("orange bin", "bin", (0.13, 0.13, 0.05), around(0.23, 72), turn=(0, 0, 72), color=orange),
        *(part(name, shape, size, around(away, degrees), turn=(0, 0, degrees), color=color, material=material) for name, shape, size, color, material, away, degrees in things)])




def big_heap() -> str:
    """68 things in four layers in the air over a place beside the arm, each layer smaller than the one below it and over its gaps, so that they fall into a pile. Each thing is
    turned at random. There are only three cups, and those are on top: a cup is of many pieces, and with one among six things the slowest moment takes the physics five times as
    long. `simulator_tests --timing` says how long. The seed is the one of ten after which the most things lie on others and none rolls on."""
    layers, apart, layer_high, cups = ((6, 5), (5, 4), (4, 3), (3, 2)), 0.052, 0.053, 3
    middle = (0.23, 0.34)
    kinds = [("box", (0.034, 0.034, 0.034)), ("cylinder", (0.03, 0.03, 0.036)), ("box", (0.042, 0.026, 0.022)), ("ball", (0.034,) * 3), ("box", (0.028, 0.038, 0.030)),
             ("cylinder", (0.034, 0.034, 0.022)), ("box", (0.030, 0.030, 0.030))]
    materials = ["Plastic", "Wood", "Rubber", "Plastic", "Metal", "Wood"]
    colors = [RED, ORANGE, YELLOW, GREEN, BLUE, PURPLE, WHITE]
    places = [(middle[0] + (column - (across - 1) / 2) * apart, middle[1] + (row - (along - 1) / 2) * apart, 0.01 + layer * layer_high)
              for layer, (along, across) in enumerate(layers) for row in range(along) for column in range(across)]
    chance = random.Random(6)
    things = []
    for n, (x, y, on_table) in enumerate(places):
        shape, size = kinds[n % len(kinds)] if n < len(places) - cups else ("cup", (0.038, 0.038, 0.036))
        turn = tuple(round(chance.uniform(-most, most), 1) for most in (45, 45, 180))
        material = chance.choice(materials)
        if material == "Rubber" and chance.random() > 0.4: material = "Wood"  # Rubber jumps off the table.
        things.append(part(f"thing-{n + 1}", shape, size, (x, y), on_table=on_table, turn=turn, color=chance.choice(colors), material=material))
    return world((0.95, -0.55, 0.60), (0.17, 0.19, 0.07), things)


def cup_and_balls() -> str:
    balls = [("red ball", RED, 0.18, -42), ("yellow ball", YELLOW, 0.24, -28), ("green ball", GREEN, 0.18, -14), ("orange ball", ORANGE, 0.24, 0), ("purple ball", PURPLE, 0.18, 14)]
    return world((0.84, -0.50, 0.48), (0.14, 0.04, 0.04), [
        *(part(name, "ball", (0.032,) * 3, around(away, degrees), color=color) for name, color, away, degrees in balls),
        part("cup", "cup", (0.10, 0.10, 0.07), around(0.22, 52), color=BLUE)])


def clear_the_table() -> str:
    things = [
        ("red block", "box", (0.03,) * 3, RED, "Plastic", 0.17, -56, 12), ("green can", "cylinder", (0.03, 0.03, 0.045), GREEN, "Plastic", 0.17, -30, 0), ("yellow ball", "ball", (0.034,) * 3, YELLOW, "Rubber", 0.17, -4, 0),
        ("purple brick", "box", (0.03, 0.045, 0.025), PURPLE, "Plastic", 0.17, 22, -20), ("wood block", "box", (0.03, 0.03, 0.04), PINE, "Wood", 0.24, -64, 30), ("white cup", "cup", (0.038, 0.038, 0.036), WHITE, "Plastic", 0.24, -46, 0),
        ("blue brick", "box", (0.028, 0.045, 0.03), BLUE, "Plastic", 0.24, -28, 25), ("orange block", "box", (0.028,) * 3, ORANGE, "Rubber", 0.24, -11, -30), ("blue can", "cylinder", (0.034, 0.034, 0.03), BLUE, "Wood", 0.24, 6, 0),
        ("red ball", "ball", (0.03,) * 3, RED, "Plastic", 0.24, 24, 0)]
    return world((0.90, -0.52, 0.62), (0.12, 0.01, 0.03), [
        *(part(name, shape, size, around(away, degrees), turn=(0, 0, degrees + turn), color=color, material=material) for name, shape, size, color, material, away, degrees, turn in things),
        part("bin", "bin", (0.16, 0.16, 0.06), around(0.22, 78), turn=(0, 0, 78), color=GRAY)])


def dominoes() -> str:
    count, first, last, away, size = 19, -58, 62, 0.21, (0.024, 0.008, 0.048)
    colors = [RED, ORANGE, YELLOW, GREEN, BLUE, PURPLE]
    turns = [first + (last - first) * n / (count - 1) for n in range(count)]
    return world((0.80, -0.48, 0.44), (0.14, 0.02, 0.03), [
        part(f"domino-{n + 1}", "box", size, around(away, degrees), turn=(0, 0, degrees), color=colors[n % len(colors)], material="Wood") for n, degrees in enumerate(turns)])


def over_the_wall() -> str:
    blocks = [("red block", RED, 0.19, -52), ("yellow block", YELLOW, 0.23, -36), ("blue block", BLUE, 0.18, -26)]
    return world((0.92, -0.42, 0.52), (0.14, 0.0, 0.04), [
        part("wall", "box", (0.20, 0.02, 0.08), around(0.22, 0), color=WHITE, anchored=True),
        part("goal", "box", (0.12, 0.12, 0.004), around(0.20, 38), turn=(0, 0, 38), color=GREEN, anchored=True),
        *(cube(name, 0.03, around(away, degrees), color, degrees) for name, color, away, degrees in blocks)])


def tight_spots() -> str:
    side, gap, thick, high = 0.03, 0.006, 0.015, 0.05

    def placed(away, degrees, outwards, aside):
        x, y = around(away, degrees)
        c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
        return x + outwards * c - aside * s, y + outwards * s + aside * c
    row, slot, corner = (0.21, -42), (0.21, 0), (0.21, 40)
    beside = side + gap
    wall_beside = side / 2 + gap + thick / 2
    walls = [("slot wall 1", slot, 0, wall_beside, (0.06, thick, high)), ("slot wall 2", slot, 0, -wall_beside, (0.06, thick, high)), ("corner wall 1", corner, 0, wall_beside, (0.09, thick, high)),
             ("corner wall 2", corner, 0.045 + thick / 2, 0, (thick, 0.09, high))]
    return world((0.80, -0.46, 0.56), (0.15, 0.0, 0.02), [
        *(cube(name, side, placed(*row, 0, aside), color, row[1]) for name, color, aside in (("red block", RED, -beside), ("orange block", ORANGE, 0), ("yellow block", YELLOW, beside))),
        cube("green block", side, placed(*slot, 0, 0), GREEN, slot[1]), cube("blue block", side, placed(*corner, 0, 0), BLUE, corner[1]),
        *(part(name, "box", size, placed(*at, outwards, aside), turn=(0, 0, at[1]), color=WHITE, anchored=True) for name, at, outwards, aside, size in walls)])


def two_arms() -> str:
    """The second arm faces the first, and between them is the place where one puts the block down and the other takes it. Both ways are from make_two_arms.py."""
    first = around(0.215, -52)
    opposite = (2 * make_two_arms.MIDDLE[0], 0.0)
    second = arm(make_two_arms.FOLDED, "SO-101-2", opposite, 180, "takes")
    return world((0.20, -0.95, 0.60), (0.20, 0.0, 0.216), [
        second, part("goal", "box", (0.12, 0.12, 0.004), (opposite[0] - first[0], -first[1]), turn=(0, 0, -52), color=GREEN, anchored=True), cube("block", 0.03, first, RED, -52)], recording="brings")


WORLDS = {"Pick and place": pick_and_place, "Stacking": stacking, "Open things": open_things, "Lifting test": lifting_test, "Slide test": slide_test, "Sorting": sorting, "Big heap": big_heap,
          "Clear the table": clear_the_table, "Cup and balls": cup_and_balls, "Dominoes": dominoes, "Over the wall": over_the_wall, "Tight spots": tight_spots, "Two arms": two_arms}


def main() -> int:
    into = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent / "default_worlds"
    for name, made in WORLDS.items():
        (into / name).mkdir(parents=True, exist_ok=True)
        (into / name / "scene.xml").write_text(made())
        print(into / name / "scene.xml")
    make_two_arms.write_beside(into / "Two arms" / "scene.xml")
    return 0


if __name__ == "__main__":
    sys.exit(main())
