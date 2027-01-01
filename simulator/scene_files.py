import math
import pathlib

from menu_state import number
from menu_steps import open_world

FLOOR_METRES = -0.032400259705825822
EARTH_GRAVITY, MOON_GRAVITY = 9.8, 1.6
SECONDS_PER_PICTURE = 1 / 60
SECONDS_PER_STEP = 1 / 240
MATERIALS = {
    "Plastic": (620, 0.4, 0.3),
    "Wood": (700, 0.45, 0.4),
    "Metal": (7850, 0.35, 0.5),
    "Rubber": (1100, 0.9, 0.75),
    "Ice": (917, 0.03, 0.05),
}
TABLE_TOP_METRES = 0.03


class Place:
    def __init__(self, text: str):
        self.words = text
        middle, turn = text.split(":")
        self.x, self.y, self.z = (float(word) / 100 for word in middle.split())
        numbers = [float(word) for word in turn.split()]
        self.rows = [numbers[0:3], numbers[3:6], numbers[6:9]]

    def __eq__(self, other): return self.words == other.words

    def __repr__(self): return f"({self.x:.4f}, {self.y:.4f}, {self.z:.4f})"

    def of(self, x: float, y: float, z: float) -> tuple:
        return tuple(at + row[0] * x + row[1] * y + row[2] * z for at, row in zip((self.x, self.y, self.z), self.rows))

    def lean_degrees(self) -> float:
        return math.degrees(math.acos(max(-1, min(1, self.rows[2][2]))))

    def distance_to(self, other) -> float:
        return math.dist((self.x, self.y, self.z), (other.x, other.y, other.z))

    def is_the_same_but_for_rounding(self, other) -> bool:
        turned = max(abs(a - b) for one, two in zip(self.rows, other.rows) for a, b in zip(one, two))
        return self.distance_to(other) < 1e-9 and turned < 1e-9


def places(state: dict) -> dict:
    return {name: Place(rest) for name, _, rest in (text.partition(":") for text in state["places"].split("|"))}


def physics_seconds(state: dict) -> float:
    return number(state, "physics_seconds")


def part_xml(name, shape, size, at, turn=(0, 0, 0), material="Plastic", anchored=False, file=None) -> str:
    density, friction, bounce = MATERIALS[material]
    yes = lambda so: "true" if so else "false"
    return (
        f'<part name="{name}" shape="{shape}" x="{at[0]!r}" y="{at[1]!r}" up="{at[2]!r}" turn_x="{turn[0]!r}" '
        f'turn_y="{turn[1]!r}" turn_z="{turn[2]!r}" '
        + (f'file="{file}" ' if file else "")
        + f'width="{size[0]!r}" depth="{size[1]!r}" height="{size[2]!r}" keep_proportions="false" painted="true" '
        'hue="0.58" strength="0.65" brightness="0.8" '
        f'anchored="{yes(anchored)}" density="{density}" friction="{friction}" bounce="{bounce}" look="{material}"/>'
    )


TABLE_XML = part_xml("table", "table", (0.52, 0.40, TABLE_TOP_METRES), (0.09, 0.0, 0.0), material="Wood", anchored=True)
ARM_XML = (
    '<part name="SO-101" shape="so101" x="0" y="0" up="0.03" '
    'turn_x="0" turn_y="0" turn_z="0" follows_arm="true"/>'
)


def write_scene(
    folder: pathlib.Path,
    name: str,
    parts: list,
    gravity=EARTH_GRAVITY,
    usual=(ARM_XML, TABLE_XML),
) -> pathlib.Path:
    file = folder / "scenes" / name / "scene.xml"
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_text(
        f'<scene version="3" floor="{FLOOR_METRES!r}" gravity="{gravity!r}">\n'
        '<view x="0.9" y="-1.1" z="0.6" heading="126" pitch="-22" table_grid="false"/>\n'
        + "\n".join([*usual, *parts])
        + "\n</scene>\n"
    )
    return file


def open_and_wait(name: str) -> list[str]:
    return ["wait 0.2", *open_world(name), "wait-for gliding 0 5"]


def moved_parts(a: dict, b: dict) -> list:
    return [name for name, place in places(a).items() if place != places(b)[name]]


def wedge_triangles(long=60, wide=30, high=20):
    a, b, c, d, e, f = (0, 0, 0), (long, 0, 0), (long, wide, 0), (0, wide, 0), (0, 0, high), (0, wide, high)
    return [(a, c, b), (a, d, c), (a, b, e), (d, f, c), (a, e, f), (a, f, d), (b, c, f), (b, f, e)]
