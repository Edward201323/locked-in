#!/usr/bin/env python3
import pathlib

from PIL import Image, ImageDraw, ImageFont

SIZE = 32
COLUMNS, FIRST, LAST = 16, 32, 126
EXTRA_IN_THE_ORDER_OF_THE_UI = "°²³×¼½−"
PAD = 4

ASSETS = pathlib.Path(__file__).resolve().parent.parent / "assets"
font = ImageFont.truetype(str(ASSETS / "OpenSans-SemiBold.ttf"), SIZE)
ascent, descent = font.getmetrics()
characters = [chr(code) for code in range(FIRST, LAST + 1)] + list(EXTRA_IN_THE_ORDER_OF_THE_UI)
cell_width = PAD * 2 + max(max(font.getbbox(c)[2], round(font.getlength(c))) for c in characters)
cell_height = ascent + descent + 2
rows = -(-len(characters) // COLUMNS)

atlas = Image.new("L", (COLUMNS * cell_width, 1 + rows * cell_height), 0)
draw = ImageDraw.Draw(atlas)
header = []
for index, character in enumerate(characters):
    x = (index % COLUMNS) * cell_width + PAD
    y = 1 + (index // COLUMNS) * cell_height + 1
    draw.text((x, y), character, font=font, fill=255)
    header.append(round(font.getlength(character) * 4))
header += [cell_width, cell_height, PAD, SIZE, ascent]
assert max(header) < 256 and len(header) <= atlas.width
for x, value in enumerate(header):
    atlas.putpixel((x, 0), value)

out = ASSETS / "font.pgm"
out.write_bytes(f"P5\n{atlas.width} {atlas.height}\n255\n".encode() + atlas.tobytes())
print(f"Wrote {out}: {atlas.width} x {atlas.height}, cells of {cell_width} x {cell_height}.")
