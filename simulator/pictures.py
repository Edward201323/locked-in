import pathlib
import struct
import zlib

from menu_state import menu_texts, numbers

DARKEST_HIGHLIGHT = 0x2A


def png_size(path: pathlib.Path) -> tuple[int, int]:
    data = path.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n" and data[12:16] == b"IHDR", f"{path} is not a PNG"
    return struct.unpack(">II", data[16:24])


def png_pixels(path: pathlib.Path) -> tuple[int, int, list[bytes]]:
    data = path.read_bytes()
    width, height = png_size(path)
    packed, at = b"", 8
    while at < len(data):
        (length,), kind = struct.unpack(">I", data[at:at + 4]), data[at + 4:at + 8]
        if kind == b"IDAT":
            packed += data[at + 8:at + 8 + length]
        at += 12 + length
    raw = zlib.decompress(packed)
    row = 1 + 3 * width
    is_unfiltered = len(raw) == row * height and all(raw[y * row] == 0 for y in range(height))
    assert is_unfiltered, f"{path} is not a plain RGB picture"
    return width, height, [raw[y * row + 1:(y + 1) * row] for y in range(height)]


def highlighted_labels(picture: pathlib.Path, state: dict, labels) -> list[str]:
    width, _, rows = png_pixels(picture)
    scale = width / numbers(state, "window")[0]
    lit = []
    play = next((text for text in menu_texts(state) if text.words == "Play"), None)
    for text in menu_texts(state):
        if text.words not in labels or play and abs(text.top - play.top) < 10: continue
        x, y = int((text.left - 5) * scale), int((text.top + text.bottom) / 2 * scale)
        if sum(rows[y][3 * x:3 * x + 3]) > 3 * DARKEST_HIGHLIGHT: lit.append(text.words)
    return lit


def below_frame_rate(height: int) -> int:
    return height * 50 // 800


def between_chips_and_message(height: int) -> slice:
    return slice(below_frame_rate(height), height * 690 // 800)
