import itertools
import statistics

from menu_steps import PHYSICS_BAR_LABELS, PROPERTIES_SECTIONS

RAIL_WIDTH_POINTS = 72


def menu_width_points(window: int = 1280) -> int:
    return RAIL_WIDTH_POINTS + min(358, max(300, window // 2 - RAIL_WIDTH_POINTS))


def numbers(state: dict, key: str) -> list[float]:
    return [float(word) for word in state[key].split()]


def number(state: dict, key: str) -> float:
    return float(state[key])


def usual(run, states, key: str) -> float:
    return statistics.median(number(run[state], key) for state in states)


def largest_difference(one, other) -> float:
    return max(abs(a - b) for a, b in zip(one, other))


def difference(before: dict, after: dict, key: str = "time") -> float:
    return number(after, key) - number(before, key)


def controls(state: dict) -> list[str]:
    return state["controls"].split("|") if state["controls"] else []


class ShownText:
    def __init__(self, text: str):
        left, top, right, bottom, self.words = text.split(" ", 4)
        self.left, self.top, self.right, self.bottom = float(left), float(top), float(right), float(bottom)

    def __repr__(self): return f"{self.words!r} at {self.left:.0f}..{self.right:.0f}, {self.top:.0f}..{self.bottom:.0f}"

    def touches(self, other) -> bool:
        return (
            min(self.right, other.right) - max(self.left, other.left) > 0.5
            and min(self.bottom, other.bottom) - max(self.top, other.top) > 0.5
        )


def menu_texts(state: dict) -> list:
    if state["menu_open"] == "1":
        menu_left = number(state, "view_width")
    else:
        menu_left = numbers(state, "window")[0] - RAIL_WIDTH_POINTS
    written = (ShownText(words) for words in state["texts"].split("|") if words)
    return [text for text in written if text.left >= menu_left]


def menu_says(state: dict, words: str) -> bool:
    return any(text.words == words for text in menu_texts(state))


def check_tidy(check, what: str, state: dict) -> None:
    written, (wide, high) = menu_texts(state), numbers(state, "window")
    touching = [(a, b) for i, a in enumerate(written) for b in written[i + 1:] if a.touches(b)]
    check(f"{what}: no text touches another", len(written) > 5 and not touching, touching[:3])
    outside = [text for text in written if text.right > wide - 1 or text.bottom > high]
    check(f"{what}: ... or runs out of the window", not outside, outside[:3])


def stop_buttons(state: dict) -> list[str]:
    return [label for label in controls(state) if label.startswith("Stop")]


def labels_in_section(state: dict, name: str) -> list[str]:
    shown = controls(state)
    shown = shown[shown.index("Properties") + 1:]
    shown = shown[:shown.index("Home")]
    if name not in shown: return []
    return list(itertools.takewhile(lambda label: label not in PROPERTIES_SECTIONS, shown[shown.index(name) + 1:]))


def window_says(state: dict, words: str) -> bool:
    return any(ShownText(text).words == words for text in state["texts"].split("|") if text)


class ShownPart:
    def __init__(self, text: str):
        name, shape, size, place, turns, color, middle, flags = text.split(":")
        self.name, self.shape = name, shape
        self.size, self.place, self.turns, self.color, self.middle = (
            [float(v) for v in words.split()]
            for words in (size, place, turns, color, middle)
        )
        self.follows_arm, self.is_plain = "follows" in flags, "plain" in flags

    def __eq__(self, other): return vars(self) == vars(other)

    def __repr__(self): return str(vars(self))


def things(state: dict) -> dict:
    return {part.name: part for part in (ShownPart(text) for text in state["parts"].split("|") if text)}


class ShownMaterial:
    def __init__(self, text: str):
        self.name, self.material, values, mass, anchored = text.split(":")
        self.friction, self.bounce, self.density = (float(v) for v in values.split())
        self.mass, self.is_anchored = float(mass), anchored == "1"

    def __repr__(self): return str(vars(self))


def materials(state: dict) -> dict:
    return {part.name: part for part in (ShownMaterial(text) for text in state["materials"].split("|") if text)}


def added_parts(state: dict) -> dict:
    return {name: part for name, part in things(state).items() if name not in ("SO-101", "table")}


def table_size_and_place(state: dict, name: str = "table") -> list[float]:
    table = things(state)[name]
    return table.size + table.place[:2]


def table_top_cm(state: dict, name: str = "table") -> float:
    table = things(state)[name]
    return number(state, "floor_cm") + table.place[2] + table.size[2]


def handles_on_screen(state: dict) -> dict:
    named = (words.split() for words in state["handles"].split("|") if words)
    return {name: (float(x), float(y)) for name, x, y in named}


def explorer_rows(state: dict) -> list[str]:
    on_page = controls(state)
    return [label for label in on_page[on_page.index("Explorer") + 1:on_page.index("Properties")] if label != "Save"]


def toolbox_tiles(state: dict) -> list[str]:
    shown = controls(state)
    offered = shown[len(PHYSICS_BAR_LABELS.split("|")):shown.index("Home")]
    return [
        label
        for label in offered
        if label not in ("Shapes", "Containers", "Things that open", "Controls", "Things")
    ]


def arms_that_follow(state: dict) -> list[str]:
    return [name for name, part in things(state).items() if part.follows_arm]


def check_nothing_overlaps(check, run, but=()):
    seen = {
        name: state["inside_each_other"]
        for name, state in run.states.items()
        if name not in but and state["inside_each_other"]
    }
    check("nothing is ever inside anything else", not seen, seen)
