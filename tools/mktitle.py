#!/usr/bin/env python3
"""Draws the 1-bpp title picture (640x200, CGA mode 6) procedurally with Pillow.

  - "TAXI RACER" in big solid block letters (own 5x7 letter grid, 10 px x
    5 line cells) between two rows of the taxi checker pattern (16 px x 6
    line squares)
  - left: a skyline (dark buildings with light windows, a church and a TV
    tower), a street with curbs and lane dashes and a taxi in side view with
    speed lines, separated from the buildings by a light halo
  - right: an empty framed panel; the game writes the highscore table or the
    shift evaluation into its text cells (rows 8..21, columns 44..77), and
    the key hints into rows 23..24 below (left blank here)

STN rules: light background, dark objects, no 1x1 dithering, strokes at
least 2 px wide (vertical strokes 4 px, horizontal ones 2 lines, as the
640x200 pixels are about 2.5x taller than wide).

Output: <out.bin> in CGA memory layout (8000 bytes of even lines, 192 bytes
gap, 8000 bytes of odd lines = 16192 bytes, ink = 1), so the game can
unpack it straight to B800:0000; optionally a PNG preview (ink dark, lines
doubled-and-a-half to the LCD aspect).

Usage: mktitle.py <out.bin> [preview.png]
"""
import sys

from PIL import Image, ImageDraw

W, H = 640, 200
PANEL = (340, 59, 631, 180)            # outer frame (x0, y0, x1, y1)

LOGO = {
    "T": ["#####", "..#..", "..#..", "..#..", "..#..", "..#..", "..#.."],
    "A": [".###.", "#...#", "#...#", "#####", "#...#", "#...#", "#...#"],
    "X": ["#...#", "#...#", ".#.#.", "..#..", ".#.#.", "#...#", "#...#"],
    "I": ["#####", "..#..", "..#..", "..#..", "..#..", "..#..", "#####"],
    "R": ["####.", "#...#", "#...#", "####.", "#.#..", "#..#.", "#...#"],
    "C": [".####", "#....", "#....", "#....", "#....", "#....", ".####"],
    "E": ["#####", "#....", "#....", "####.", "#....", "#....", "#####"],
    " ": ["....."] * 7,
}
CW, CH = 10, 5                         # logo cell: 10 px x 5 lines


def logo(d, text, x0, y0):
    """Solid block letters: each set cell of the 5x7 grid is a 10 px x 5 line
    block (strokes 10 px / 5 lines wide, no shadow: the cleanest shape on
    the STN, where thin offset outlines turn into noise)."""
    for k, ch in enumerate(text):
        for r, row in enumerate(LOGO[ch]):
            for c, v in enumerate(row):
                if v == "#":
                    x, y = x0 + (k * 6 + c) * CW, y0 + r * CH
                    d.rectangle((x, y, x + CW - 1, y + CH - 1), fill=1)


def checker(d, y, phase):
    for k in range(W // 16):
        if (k + phase) & 1:
            d.rectangle((k * 16, y, k * 16 + 15, y + 5), fill=1)


def frame(d, x0, y0, x1, y1, fill=None):
    """Rectangle with a 4 px / 2 line outline (inside the bounds)."""
    if fill is not None:
        d.rectangle((x0, y0, x1, y1), fill=fill)
    d.rectangle((x0, y0, x1, y0 + 1), fill=1)
    d.rectangle((x0, y1 - 1, x1, y1), fill=1)
    d.rectangle((x0, y0, x0 + 3, y1), fill=1)
    d.rectangle((x1 - 3, y0, x1, y1), fill=1)


def building(d, x0, x1, top, base, win=True, step=(10, 7)):
    d.rectangle((x0, top, x1, base), fill=1)
    if not win:
        return
    for y in range(top + 4, base - 6, step[1]):
        for x in range(x0 + 4, x1 - 6, step[0]):
            d.rectangle((x, y, x + 5, y + 2), fill=0)


def skyline(d, base):
    # moon: a 3 px ring
    d.ellipse((262, 64, 298, 80), fill=1)
    d.ellipse((266, 66, 294, 78), fill=0)
    blocks = [(0, 36, 96), (40, 76, 112), (80, 120, 84), (124, 150, 104),
              (154, 196, 90), (200, 234, 116), (238, 280, 98), (284, 326, 108)]
    for x0, x1, top in blocks:
        building(d, x0, x1, top, base)
    # church tower with a spire on the third block
    d.rectangle((92, 70, 108, 84), fill=1)
    d.polygon([(90, 70), (100, 58), (110, 70)], fill=1)
    d.rectangle((98, 74, 101, 79), fill=0)
    # TV tower on the fifth block
    d.rectangle((172, 62, 177, 90), fill=1)
    d.ellipse((164, 66, 185, 72), fill=1)
    d.rectangle((174, 58, 175, 62), fill=1)


def taxi(d, x, y):
    """Side view, x = rear end, y = body top line; about 170 px x 38 lines."""
    L = 170
    # light halo so the outline does not merge with the buildings
    d.rectangle((x - 6, y - 16, x + L + 6, y + 26), fill=0)
    # cabin (trapezoid) and body
    cab = [(x + 40, y), (x + 58, y - 12), (x + 118, y - 12), (x + 136, y)]
    d.polygon(cab, fill=1)
    d.polygon([(x + 45, y - 1), (x + 60, y - 10), (x + 116, y - 10), (x + 131, y - 1)], fill=0)
    # windows (dark), split by the door pillar
    d.polygon([(x + 50, y - 1), (x + 62, y - 8), (x + 84, y - 8), (x + 84, y - 1)], fill=1)
    d.polygon([(x + 92, y - 1), (x + 92, y - 8), (x + 114, y - 8), (x + 126, y - 1)], fill=1)
    # roof sign
    d.rectangle((x + 76, y - 18, x + 100, y - 13), fill=1)
    d.rectangle((x + 80, y - 17, x + 96, y - 15), fill=0)
    # body
    frame(d, x, y, x + L, y + 18, fill=0)
    # checker stripe along the side
    for k in range(18):
        for r in range(2):
            if (k + r) & 1:
                xx, yy = x + 10 + k * 8, y + 6 + r * 3
                d.rectangle((xx, yy, xx + 7, yy + 2), fill=1)
    # headlight (front = right) and tail light
    d.rectangle((x + L - 12, y + 3, x + L - 4, y + 5), fill=1)
    d.rectangle((x + 4, y + 3, x + 9, y + 5), fill=1)
    # door gap
    d.rectangle((x + 86, y + 2, x + 89, y + 16), fill=1)
    # wheels: dark tyres with a light hub
    for cx in (x + 36, x + L - 36):
        d.ellipse((cx - 17, y + 12, cx + 17, y + 26), fill=0)
        d.ellipse((cx - 14, y + 13, cx + 14, y + 25), fill=1)
        d.ellipse((cx - 6, y + 17, cx + 6, y + 21), fill=0)
    # speed lines behind it
    for k, (ln, yy) in enumerate(((44, y + 2), (64, y + 8), (36, y + 14))):
        d.rectangle((x - 14 - ln, yy, x - 14, yy + 1), fill=1)


def street(d, top, bottom):
    d.rectangle((0, top, 327, top + 1), fill=1)          # curb
    d.rectangle((0, bottom - 1, 327, bottom), fill=1)
    for x in range(0, 300, 40):                           # lane dashes
        d.rectangle((x, (top + bottom) // 2, x + 23, (top + bottom) // 2 + 1), fill=1)


def draw():
    img = Image.new("1", (W, H), 0)
    d = ImageDraw.Draw(img)
    checker(d, 0, 0)
    logo(d, "TAXI RACER", 25, 10)
    checker(d, 50, 1)
    skyline(d, 132)
    street(d, 133, 181)
    taxi(d, 96, 146)
    frame(d, *PANEL)
    return img


def vram(img):
    px = img.load()
    rows = [bytes(sum((0x80 >> b) for b in range(8) if px[x * 8 + b, y])
                  for x in range(W // 8)) for y in range(H)]
    return b"".join(rows[0::2]) + bytes(192) + b"".join(rows[1::2])


def main():
    img = draw()
    data = vram(img)
    assert len(data) == 16192
    open(sys.argv[1], "wb").write(data)
    if len(sys.argv) > 2:
        prev = Image.eval(img.convert("L"), lambda v: 0 if v else 255)
        prev.resize((W * 2, H * 5 // 2 * 2), Image.NEAREST).save(sys.argv[2])


main()
