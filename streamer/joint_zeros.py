import bisect
import math
import os
import pathlib

JOINT_MAP = pathlib.Path(os.environ.get("SO101_JOINT_MAP") or pathlib.Path(__file__).resolve().parent.parent / "simulator" / "joint_map.txt")
ANGLES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
ZEROS_BEFORE_THEY_WERE_NOTED = {"shoulder_pan": 0, "shoulder_lift": -8.5, "elbow_flex": -6.4, "wrist_flex": 2, "wrist_roll": 15}
MARK = b"# joint zeros: "
STEPS_PER_SECOND = 240


def scales_and_zeros() -> dict[str, tuple[float, float]]:
    rows = (line.split("#")[0].split() for line in JOINT_MAP.read_text().splitlines())
    found = {row[0]: (float(row[1]), float(row[2])) for row in rows if row}
    return {joint: found[joint] for joint in ANGLES}


def zeros_now() -> dict[str, float]:
    return {joint: zero for joint, (_, zero) in scales_and_zeros().items()}


def line_of_zeros() -> str:
    return MARK.decode() + " ".join(f"{joint} {zero:g}" for joint, zero in zeros_now().items()) + "\n"


def whole_number(word: bytes) -> int | None:
    return int(word) if word.isdigit() else None


class HowItWasMade:
    def __init__(self, lines) -> None:
        self.zeros = None
        self.is_readable = True
        self.is_all_by_sliders = False
        self.tied = self.first_told = None
        self.makers = []
        for line in lines:
            if line.startswith(b"#"):
                self.read(line)

    def read(self, line: bytes) -> None:
        if line.startswith(b"# made with the simulator's sliders:"):
            self.is_all_by_sliders = True
        if line.startswith(MARK):
            self.read_zeros(line[len(MARK):].decode(errors="replace").split())
        if not line.startswith(b"#w "):
            return
        kind, *rest = line[3:].split(None, 3) or [b""]
        if kind not in (b"tied", b"told", b"made_by") or len(rest) < 2:
            return
        step, part = whole_number(rest[0]), whole_number(rest[1])
        if step is None or part is None:
            return
        if kind == b"tied":
            self.tied = part
        elif part == self.tied and kind == b"told" and self.first_told is None:
            self.first_told = step
        elif part == self.tied and kind == b"made_by" and len(rest) > 2 and rest[2].strip() != b"nothing":
            self.makers.append((step, rest[2].strip()))

    def read_zeros(self, words: list[str]) -> None:
        try:
            zeros = {joint: float(value) for joint, value in zip(words[::2], words[1::2], strict=True)}
        except ValueError:
            zeros = {}
        is_whole = zeros.keys() == set(ANGLES) and all(map(math.isfinite, zeros.values()))
        self.is_readable = self.is_readable and is_whole and self.zeros in (None, zeros)
        self.zeros = zeros

    def turns(self) -> list[float]:
        before = self.zeros or ZEROS_BEFORE_THEY_WERE_NOTED
        return [math.radians((before[joint] - zero) / scale) for joint, (scale, zero) in scales_and_zeros().items()]

    def has_zeros_of_now(self) -> bool:
        return max(map(abs, self.turns())) < 1e-6

    def is_by_sliders_at(self, seconds: float) -> bool:
        if self.is_all_by_sliders or not self.makers:
            return self.is_all_by_sliders
        step = (self.first_told or 0) + round(seconds * STEPS_PER_SECOND)
        return self.makers[max(0, bisect.bisect_right(self.makers, step, key=lambda maker: maker[0]) - 1)][1] == b"sliders"


def with_zeros_of_now(samples: list[tuple[float, list[float]]], how: HowItWasMade) -> list[tuple[float, list[float]]]:
    if how.has_zeros_of_now() or not samples:
        return samples
    turns, began = how.turns(), samples[0][0]
    return [
        (time, [value + turn for value, turn in zip(values, turns)] + values[len(turns):]) if how.is_by_sliders_at(time - began) else (time, values)
        for time, values in samples
    ]
