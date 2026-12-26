#!/usr/bin/env python3
"""Draw the menu's letters into simulator/assets/font.pgm.

    python simulator/tools/make_font.py

The simulator draws its own text, and for that it needs a picture of every
letter. This makes that picture from assets/OpenSans-SemiBold.ttf, the font
NVIDIA's Isaac Sim uses for its own menus (Open Sans is free to use and pass
on under the SIL Open Font License, in assets/OpenSans-LICENSE.txt). It only
has to be run again to change the font or its size; the result is kept in the
repository. Needs Pillow.

The file is a plain greyscale image (binary PGM). Its first row holds numbers
instead of pixels:

    first        how far to move right after each of the characters 32 to 126
                 and then each of EXTRA, in quarter pixels
    then         cell width, cell height, left padding, font size, ascent

Below that row are the characters themselves, 16 to a row, each in its own
cell, with 255 where there is ink.
"""

import pathlib

from PIL import Image, ImageDraw, ImageFont

SIZE = 32
COLUMNS, FIRST, LAST = 16, 32, 126
EXTRA = "°²³×¼½−"  # in the order of kExtraCharacters in src/ui.cpp
PAD = 4

ASSETS = pathlib.Path(__file__).resolve().parent.parent / "assets"
font = ImageFont.truetype(str(ASSETS / "OpenSans-SemiBold.ttf"), SIZE)
ascent, descent = font.getmetrics()
characters = [chr(code) for code in range(FIRST, LAST + 1)] + list(EXTRA)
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
