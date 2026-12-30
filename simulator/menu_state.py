import itertools

from menu_steps import PHYSICS_BAR, SECTIONS


def menu_width(window: int = 1280) -> int:
    """How much of a window that many points wide the menu takes, with its rail."""
    return 72 + min(358, max(300, window // 2 - 72))


def numbers(state: dict, key: str) -> list[float]:
    return [float(word) for word in state[key].split()]


def number(state: dict, key: str) -> float:
    return float(state[key])


def between(before: dict, after: dict, key: str = "time") -> float:
    """How far a number got from one state to the next. A busy Mac takes the steps later than asked, never sooner, so what is said about a speed
    is held against the time that passed and not against the one the steps ask for."""
    return number(after, key) - number(before, key)


def controls(state: dict) -> list[str]:
    return state["controls"].split("|") if state["controls"] else []


class TextNow:
    """Something written on screen: what it says, and the part of the window it takes, in points."""

    def __init__(self, text: str):
        left, top, right, bottom, self.words = text.split(" ", 4)
        self.left, self.top, self.right, self.bottom = float(left), float(top), float(right), float(bottom)

    def __repr__(self): return f"{self.words!r} at {self.left:.0f}..{self.right:.0f}, {self.top:.0f}..{self.bottom:.0f}"

    def touches(self, other) -> bool:
        return min(self.right, other.right) - max(self.left, other.left) > 0.5 and min(self.bottom, other.bottom) - max(self.top, other.top) > 0.5


def texts(state: dict) -> list:
    """What is written in the menu and its rail. Over the 3D view the words have shadows, which are texts as well."""
    beside = number(state, "view_width") if state["menu_open"] == "1" else numbers(state, "window")[0] - 72
    return [text for text in (TextNow(words) for words in state["texts"].split("|") if words) if text.left >= beside]


def says(state: dict, words: str) -> bool:
    return any(text.words == words for text in texts(state))


def is_tidy(check, what: str, state: dict) -> None:
    """No text runs into another one or out of the window."""
    written, (wide, high) = texts(state), numbers(state, "window")
    touching = [(a, b) for i, a in enumerate(written) for b in written[i + 1:] if a.touches(b)]
    check(f"{what}: no text touches another", len(written) > 5 and not touching, touching[:3])
    outside = [text for text in written if text.right > wide - 1 or text.bottom > high]
    check(f"{what}: ... or runs out of the window", not outside, outside[:3])


def stop_words(state: dict) -> list[str]:
    """The buttons that stop something."""
    return [label for label in controls(state) if label.startswith("Stop")]


def in_section(state: dict, name: str) -> list[str]:
    """What there is to press in one section of what is picked. Nothing if the section is folded, or not there."""
    shown = controls(state)
    shown = shown[shown.index("Properties") + 1:]
    shown = shown[:shown.index("Home")]  # the rail
    if name not in shown: return []
    return list(itertools.takewhile(lambda label: label not in SECTIONS, shown[shown.index(name) + 1:]))


def says_in_view(state: dict, words: str) -> bool:
    return any(TextNow(text).words == words for text in state["texts"].split("|") if text)


class PartNow:
    """One part as the state file has it, in centimetres and degrees."""

    def __init__(self, text: str):
        name, shape, size, place, turns, color, middle, flags = text.split(":")
        self.name, self.shape = name, shape
        self.size, self.place, self.turns, self.color, self.middle = ([float(v) for v in words.split()] for words in (size, place, turns, color, middle))
        self.follows_arm, self.is_plain = "follows" in flags, "plain" in flags

    def __eq__(self, other): return vars(self) == vars(other)
    def __repr__(self): return str(vars(self))


def things(state: dict) -> dict:
    return {part.name: part for part in (PartNow(text) for text in state["parts"].split("|") if text)}


class MaterialNow:
    """What one part is made of as the state file has it. Its mass is in kilograms."""

    def __init__(self, text: str):
        self.name, self.material, values, mass, anchored = text.split(":")
        self.friction, self.bounce, self.density = (float(v) for v in values.split())
        self.mass, self.is_anchored = float(mass), anchored == "1"

    def __repr__(self): return str(vars(self))


def materials(state: dict) -> dict:
    return {part.name: part for part in (MaterialNow(text) for text in state["materials"].split("|") if text)}


def parts(state: dict) -> dict:
    """The things that were added to those a new scene has."""
    return {name: part for name, part in things(state).items() if name not in ("SO-101", "table")}


def table_of(state: dict, name: str = "table") -> list[float]:
    """How wide, deep and high it is, and its place."""
    table = things(state)[name]
    return table.size + table.place[:2]


def top_of(state: dict, name: str = "table") -> float:
    """The height of a table's top in the room, whose zero is where the arm stands at first."""
    table = things(state)[name]
    return number(state, "floor_cm") + table.place[2] + table.size[2]


def handles(state: dict) -> dict:
    """Where the handles of the tool are on screen. "+x" is on the side towards the part's x, "x@90" is a place on the ring of the turn about x."""
    named = (words.split() for words in state["handles"].split("|") if words)
    return {name: (float(x), float(y)) for name, x, y in named}


def tree(state: dict) -> list[str]:
    """The rows of the Explorer that are in sight."""
    on_page = controls(state)
    return [label for label in on_page[on_page.index("Explorer") + 1:on_page.index("Properties")] if label != "Save"]


def tiles(state: dict) -> list[str]:
    """What the Toolbox offers."""
    shown = controls(state)
    offered = shown[len(PHYSICS_BAR.split("|")):shown.index("Home")]
    return [label for label in offered if label not in ("Shapes", "Containers", "Things that open", "Controls", "Things")]


def followers(state: dict) -> list[str]:
    return [name for name, part in things(state).items() if part.follows_arm]
