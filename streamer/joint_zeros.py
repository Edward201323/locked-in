import bisect
import math
import os
import pathlib

HERE = pathlib.Path(__file__).resolve().parent
JOINT_MAP = HERE.parent / "simulator" / "joint_map.txt"
REFERENCE_CALIBRATION_FILE = HERE / "reference_calibration.txt"
MARGIN_TICKS = 20
TICKS_PER_TURN = 4095
ANGLES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
ZEROS_BEFORE_THEY_WERE_NOTED = {"shoulder_pan": 0, "shoulder_lift": -8.5, "elbow_flex": -6.4, "wrist_flex": 2, "wrist_roll": 15}
MARK = b"# joint zeros"
STEPS_PER_SECOND = 240


def rows_of(text: str) -> dict[str, list[float]]:
    rows = (line.split("#")[0].split() for line in text.splitlines())
    return {row[0]: [float(word) for word in row[1:]] for row in rows if row}


def scales_and_zeros() -> dict[str, tuple[float, float]]:
    found = rows_of(os.environ.get("SO101_JOINTS") or JOINT_MAP.read_text())
    return {joint: (found[joint][0], found[joint][1]) for joint in ANGLES}


def told_ends() -> list[tuple[float, float]]:
    from_simulator = rows_of(os.environ.get("SO101_JOINTS", ""))
    if from_simulator:
        return [(from_simulator[joint][2], from_simulator[joint][3]) for joint in ANGLES[:4]]
    ticks = rows_of(REFERENCE_CALIBRATION_FILE.read_text())
    most = [((ticks[joint][3] - ticks[joint][2]) / 2 - MARGIN_TICKS) * 2 * math.pi / TICKS_PER_TURN for joint in ANGLES[:4]]
    return [(-end, end) for end in most]


def zeros_now() -> dict[str, float]:
    return {joint: zero for joint, (_, zero) in scales_and_zeros().items()}


def line_of_zeros() -> str:
    return MARK.decode() + ": " + " ".join(f"{joint} {zero:g}" for joint, zero in zeros_now().items()) + "\n"


def whole_number(word: bytes) -> int | None:
    return int(word) if word.isdigit() else None


def is_finite(word: bytes) -> bool:
    try:
        return math.isfinite(float(word))
    except ValueError:
        return True


class HowItWasMade:
    def __init__(self, lines) -> None:
        self.zeros = None
        self.are_zeros_whole = self.are_numbers = True
        self.is_all_by_sliders = False
        self.tied = None
        self.first_told = {}
        self.makers = []
        for line in lines:
            if line.startswith(b"#"):
                self.read(line)
            else:
                self.are_numbers = self.are_numbers and all(map(is_finite, line.split()))

    def read(self, line: bytes) -> None:
        if line.startswith(b"# made with the simulator's sliders:"):
            self.is_all_by_sliders = True
        if line.startswith(MARK):
            self.read_zeros(line[len(MARK):].decode(errors="replace"))
        if not line.startswith(b"#w "):
            return
        kind, *rest = line[3:].split(None, 3) or [b""]
        if kind not in (b"tied", b"told", b"made_by") or len(rest) < 2:
            return
        step, part = whole_number(rest[0]), whole_number(rest[1])
        if step is None or part is None:
            return
        if kind == b"tied":
            if self.tied is None:
                self.makers = [made for made in self.makers if made[1] == part]
            self.tied = part
        elif self.tied not in (None, part):
            return
        elif kind == b"told":
            self.first_told.setdefault(part, step)
        elif len(rest) > 2 and rest[2].strip() != b"nothing":
            self.makers.append((step, part, rest[2].strip()))

    @property
    def is_readable(self) -> bool:
        return self.are_zeros_whole and self.are_numbers and not (self.is_all_by_sliders and any(maker != b"sliders" for _, _, maker in self.makers))

    def read_zeros(self, text: str) -> None:
        words = text[2:].split() if text.startswith(": ") else []
        try:
            zeros = {joint: float(value) for joint, value in zip(words[::2], words[1::2], strict=True)}
        except ValueError:
            zeros = {}
        is_whole = zeros.keys() == set(ANGLES) and len(words) == 2 * len(ANGLES) and all(map(math.isfinite, zeros.values()))
        self.are_zeros_whole = self.are_zeros_whole and is_whole and self.zeros in (None, zeros)
        self.zeros = zeros

    def turns(self) -> list[float]:
        before = self.zeros or ZEROS_BEFORE_THEY_WERE_NOTED
        return [math.radians((before[joint] - zero) / scale) for joint, (scale, zero) in scales_and_zeros().items()]

    def has_zeros_of_now(self) -> bool:
        return max(map(abs, self.turns())) < 1e-6

    def is_by_sliders_at(self, seconds: float) -> bool:
        if self.is_all_by_sliders or not self.makers:
            return self.is_all_by_sliders
        part = self.makers[0][1] if self.tied is None else self.tied
        step = self.first_told.get(part, 0) + math.floor(seconds * STEPS_PER_SECOND + 0.5)
        return self.makers[max(0, bisect.bisect_right(self.makers, step, key=lambda maker: maker[0]) - 1)][2] == b"sliders"


def with_zeros_of_now(samples: list[tuple[float, list[float]]], how: HowItWasMade) -> list[tuple[float, list[float]]]:
    if how.has_zeros_of_now() or not samples:
        return samples
    turns, ends, began = how.turns(), told_ends(), samples[0][0]

    def turned(values: list[float]) -> list[float]:
        angles = [value + turn for value, turn in zip(values, turns)]
        return [max(low, min(high, angle)) for angle, (low, high) in zip(angles, ends)] + angles[len(ends):] + values[len(angles):]

    return [(time, turned(values)) if how.is_by_sliders_at(time - began) else (time, values) for time, values in samples]
