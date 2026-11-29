#!/usr/bin/env python3
"""Generates the taxi sprites and the sine table as NASM data (build/sprites.inc).

  - sin_table: 256 signed bytes, round(127 * sin(2*pi*i/256)); cos = sin[i+64]
  - taxi_ink / taxi_mask: 16 angles x 16 lines x 5 bytes (40 px, MSB = left).
    ink = dark pixels, mask = area cleared before the ink is ORed in (body
    plus a 1 px / 1 line light halo). ink is always a subset of mask.
  - taxi_span: 16 angles x 16 lines x 2 bytes (x0, x1): first and last pixel
    of each sprite line of the collision shape (body inset by HIT_IN; 255, 0
    = empty), tested line by line against the tile hit boxes (the shape is
    convex, so each line is one interval).

  - pax_ovl / frame_ovl / walk1_ovl / walk2_ovl / spark_ovl: byte-aligned
    overlays (waiting passenger 16x16, target frame 64x32, two walking frames
    of the passenger running off 16x16, crash sparks 32x12), per byte a
    (keep = NOT mask, ink) pair, W pairs per line; ovl_end marks the end of
    the block (inverted as a whole by the game's I key)
  - arrow_gfx: 16 HUD arrows of 48x24 px (6 bytes x 24 lines), direction
    d * 22.5 degrees (0 = east, clockwise), drawn with the LCD aspect;
    entry 16 is blank (no arrow while looking for passengers)
  - font8: 8x8 glyphs for ASCII 32..95 ('[' = Ä, '\\' = Ö, ']' = Ü)

Angle a points along theta = a * 16 (0 = east, 64 = south; screen y down).
The car is drawn in isotropic units; one scanline is 2.5 units tall because
the 640x200 pixels are about 2.5x taller than wide.

Usage: mksprites.py <output.inc>
"""
import math
import sys

W, H = 40, 16
AX, AY = 20, 8          # anchor (= world position of the taxi)
LEN, WID = 34.0, 19.0   # car body in isotropic units
RAD = 4.0               # corner radius
HIT_IN = 2.5            # collision shape inset (isotropic units)
YS = 2.5                # isotropic units per scanline


def body(u, v):
    du, dv = abs(u) - (LEN / 2 - RAD), abs(v) - (WID / 2 - RAD)
    if du > 0 and dv > 0:
        return du * du + dv * dv <= RAD * RAD
    return abs(u) <= LEN / 2 and abs(v) <= WID / 2


def wheel(u, v):
    return abs(abs(u) - 9.5) <= 3 and WID / 2 - 1 <= abs(v) <= WID / 2 + 1


def dark(u, v):
    """Dark details on the light body: windows, roof sign, wheels."""
    av = abs(v)
    if 4 <= u <= 10 and av <= WID / 2 - 2.5 - (u - 4) * 0.3:
        return True                          # windscreen (tapers to the hood)
    if -13 <= u <= -10 and av <= WID / 2 - 3:
        return True                          # rear window
    if -4.5 <= u <= -1 and av <= 3.5:
        return True                          # TAXI roof sign
    return False


def headlight(u, v):
    return u >= LEN / 2 - 2 and WID / 2 - 6 <= abs(v) <= WID / 2 - 2.5


def render(a):
    th = a * 2 * math.pi / 16
    c, s = math.cos(th), math.sin(th)
    ink = [[0] * W for _ in range(H)]
    car = [[0] * W for _ in range(H)]
    lamp = [[0] * W for _ in range(H)]
    hit = [[0] * W for _ in range(H)]
    for y in range(H):
        for x in range(W):
            X, Y = x + 0.5 - AX, (y + 0.5 - AY) * YS
            u, v = X * c + Y * s, -X * s + Y * c
            if wheel(u, v):
                car[y][x] = ink[y][x] = 1
            if body(u, v):
                car[y][x] = 1
                ink[y][x] = 1 if dark(u, v) else 0
                lamp[y][x] = headlight(u, v)
            if abs(u) <= LEN / 2 - HIT_IN and abs(v) <= WID / 2 - HIT_IN:
                hit[y][x] = 1

    def inside(x, y):
        return 0 <= x < W and 0 <= y < H and car[y][x]

    for y in range(H):
        for x in range(W):
            if car[y][x] and not lamp[y][x] and not all(
                    inside(x + dx, y + dy) for dx, dy in
                    ((-2, 0), (-1, 0), (1, 0), (2, 0), (0, -1), (0, 1))):
                ink[y][x] = 1                # contour
    mask = [row[:] for row in car]
    # Collision shape: the body shrunk by HIT_IN (wheels and the outer
    # contour may graze obstacles). Per line: first and last pixel (255, 0
    # if empty).
    span = []
    for y in range(H):
        xs = [x for x in range(W) if hit[y][x]]
        span += [min(xs), max(xs)] if xs else [255, 0]
    return ink, mask, span


def pack(rows):
    out = []
    for row in rows:
        for b in range(W // 8):
            v = 0
            for bit in range(8):
                v = (v << 1) | row[b * 8 + bit]
            out.append(v)
    return out


def db_lines(data, per_line=16):
    for i in range(0, len(data), per_line):
        yield "        db " + ",".join(f"{b:4d}" for b in data[i:i + per_line])


# --- Passenger and target frame overlays ---------------------------------------
PAX = [
    "...........##...",
    "....####...##...",
    "...######..##...",
    "...######..##...",
    "....####..##....",
    "..##########....",
    ".############...",
    ".##.######......",
    ".##.######......",
    ".##.######......",
    "....######......",
    "....##..##......",
    "....##..##......",
    "....##..##......",
    "...###..###.....",
    "................",
]
# Passenger running off (bail-out): two walking frames, arms down
WALK1 = [
    "................",
    "......####......",
    ".....######.....",
    ".....######.....",
    "......####......",
    "....########....",
    "...##########...",
    "...##.####.##...",
    "...##.####.##...",
    "..##..####..##..",
    "......####......",
    ".....##..##.....",
    "....##....##....",
    "...##......##...",
    "..###......###..",
    "................",
]
WALK2 = [
    "................",
    "......####......",
    ".....######.....",
    ".....######.....",
    "......####......",
    "....########....",
    "...##########...",
    "...##.####.##...",
    "...##.####.##...",
    "...##.####.##...",
    "......####......",
    "......##..##....",
    "......##..##....",
    "......##..##....",
    ".....###..###...",
    "................",
]
# Crash sparks around the impact point (centre: column 16, line 6)
SPARK = [
    "...............##...............",
    "...##..........##..........##...",
    ".....###.......##.......###.....",
    ".......###............###.......",
    "................................",
    "######....................######",
    "######....................######",
    "................................",
    ".......###............###.......",
    ".....###.......##.......###.....",
    "...##..........##..........##...",
    "...............##...............",
]
FRM_W, FRM_H = 64, 32


def frame_ink():
    ink = [[0] * FRM_W for _ in range(FRM_H)]
    arm_x, arm_y = 16, 8                 # bracket arm length (px / lines)
    for y in range(FRM_H):
        for x in range(FRM_W):
            ex = x < 5 or x >= FRM_W - 5         # 4 px strokes inside a 1 px halo
            ey = y < 3 or y >= FRM_H - 3         # 2 line strokes inside a 1 line halo
            nx = x < arm_x or x >= FRM_W - arm_x
            ny = y < arm_y or y >= FRM_H - arm_y
            if (ex and ny and 1 <= y < FRM_H - 1 and 1 <= x < FRM_W - 1 and
                    (x < 5 and x >= 1 or x >= FRM_W - 5 and x < FRM_W - 1)) or \
               (ey and nx and 1 <= x < FRM_W - 1 and (1 <= y < 3 or FRM_H - 3 <= y < FRM_H - 1)):
                ink[y][x] = 1
    return ink


def halo(ink):
    h, w = len(ink), len(ink[0])
    return [[int(any(0 <= y + dy < h and 0 <= x + dx < w and ink[y + dy][x + dx]
                     for dx in (-1, 0, 1) for dy in (-1, 0, 1)))
             for x in range(w)] for y in range(h)]


def overlay(ink):
    mask = halo(ink)
    w = len(ink[0])
    out = []
    for y in range(len(ink)):
        keep = pack_row([1 - v for v in mask[y]], w)
        for k, i in zip(keep, pack_row(ink[y], w)):
            out += [k, i]
    return out


def pack_row(row, w):
    out = []
    for b in range(w // 8):
        v = 0
        for bit in range(8):
            v = (v << 1) | row[b * 8 + bit]
        out.append(v)
    return out


# --- HUD arrows ---------------------------------------------------------------
ARW_W, ARW_H = 48, 24


def arrow(d):
    th = d * 2 * math.pi / 16
    c, s = math.cos(th), math.sin(th)
    rows = []
    for y in range(ARW_H):
        row = []
        for x in range(ARW_W):
            hits = 0
            for sy in (0.25, 0.75):          # 2x2 supersampling
                for sx in (0.25, 0.75):
                    X, Y = x + sx - ARW_W / 2, (y + sy - ARW_H / 2) * YS
                    u, v = X * c + Y * s, -X * s + Y * c
                    if -20 <= u <= 3 and abs(v) <= 4.5 or \
                            3 <= u <= 23 and abs(v) <= (23 - u) * 0.7:
                        hits += 1
            row.append(1 if hits >= 2 else 0)
        rows.append(row)
    return [b for r in rows for b in pack_row(r, ARW_W)]


# --- 8x8 font (ASCII 32..95), 2 px vertical strokes -----------------------------
GLYPHS = {
    "0": [0x7C, 0xC6, 0xCE, 0xDE, 0xF6, 0xE6, 0x7C, 0],
    "1": [0x30, 0x70, 0x30, 0x30, 0x30, 0x30, 0xFC, 0],
    "2": [0x78, 0xCC, 0x0C, 0x38, 0x60, 0xCC, 0xFC, 0],
    "3": [0x78, 0xCC, 0x0C, 0x38, 0x0C, 0xCC, 0x78, 0],
    "4": [0x1C, 0x3C, 0x6C, 0xCC, 0xFE, 0x0C, 0x1E, 0],
    "5": [0xFC, 0xC0, 0xF8, 0x0C, 0x0C, 0xCC, 0x78, 0],
    "6": [0x38, 0x60, 0xC0, 0xF8, 0xCC, 0xCC, 0x78, 0],
    "7": [0xFC, 0xCC, 0x0C, 0x18, 0x30, 0x30, 0x30, 0],
    "8": [0x78, 0xCC, 0xCC, 0x78, 0xCC, 0xCC, 0x78, 0],
    "9": [0x78, 0xCC, 0xCC, 0x7C, 0x0C, 0x18, 0x70, 0],
}
ART = {
    "A": ".####...|##..##..|##..##..|######..|##..##..|##..##..|##..##..",
    "B": "#####...|##..##..|##..##..|#####...|##..##..|##..##..|#####...",
    "C": ".####...|##..##..|##......|##......|##......|##..##..|.####...",
    "D": "####....|##.##...|##..##..|##..##..|##..##..|##.##...|####....",
    "E": "######..|##......|##......|#####...|##......|##......|######..",
    "F": "######..|##......|##......|#####...|##......|##......|##......",
    "G": ".####...|##..##..|##......|##.###..|##..##..|##..##..|.#####..",
    "H": "##..##..|##..##..|##..##..|######..|##..##..|##..##..|##..##..",
    "I": "######..|..##....|..##....|..##....|..##....|..##....|######..",
    "J": "...###..|....##..|....##..|....##..|##..##..|##..##..|.####...",
    "K": "##..##..|##.##...|####....|###.....|####....|##.##...|##..##..",
    "L": "##......|##......|##......|##......|##......|##......|######..",
    "M": "##...##.|###.###.|#######.|##.#.##.|##...##.|##...##.|##...##.",
    "N": "##...##.|###..##.|####.##.|##.####.|##..###.|##...##.|##...##.",
    "O": ".####...|##..##..|##..##..|##..##..|##..##..|##..##..|.####...",
    "P": "#####...|##..##..|##..##..|#####...|##......|##......|##......",
    "Q": ".####...|##..##..|##..##..|##..##..|##.###..|.####...|...###..",
    "R": "#####...|##..##..|##..##..|#####...|####....|##.##...|##..##..",
    "S": ".####...|##..##..|##......|.####...|....##..|##..##..|.####...",
    "T": "######..|..##....|..##....|..##....|..##....|..##....|..##....",
    "U": "##..##..|##..##..|##..##..|##..##..|##..##..|##..##..|.####...",
    "V": "##..##..|##..##..|##..##..|##..##..|##..##..|.####...|..##....",
    "W": "##...##.|##...##.|##...##.|##.#.##.|#######.|###.###.|##...##.",
    "X": "##..##..|##..##..|.####...|..##....|.####...|##..##..|##..##..",
    "Y": "##..##..|##..##..|##..##..|.####...|..##....|..##....|..##....",
    "Z": "######..|....##..|...##...|..##....|.##.....|##......|######..",
    "[": "##..##..|........|.####...|##..##..|######..|##..##..|##..##..",
    "\\": "##..##..|........|.####...|##..##..|##..##..|##..##..|.####...",
    "]": "##..##..|........|##..##..|##..##..|##..##..|##..##..|.####...",
    "-": "........|........|........|######..|........|........|........",
    ".": "........|........|........|........|........|..##....|..##....",
    ",": "........|........|........|........|..##....|..##....|.##.....",
    "!": "..##....|..##....|..##....|..##....|..##....|........|..##....",
    "?": ".####...|##..##..|....##..|...##...|..##....|........|..##....",
    ":": "........|..##....|..##....|........|..##....|..##....|........",
    "+": "........|..##....|..##....|######..|..##....|..##....|........",
    "$": "..##....|.#####..|##......|.####...|....##..|#####...|..##....",
    "/": ".....##.|....##..|...##...|..##....|.##.....|##......|........",
    "'": "..##....|..##....|.##.....|........|........|........|........",
}
for ch, art in ART.items():
    GLYPHS[ch] = [int(r.replace("#", "1").replace(".", "0"), 2) for r in art.split("|")] + [0]


def font():
    out = []
    for code in range(32, 96):
        g = GLYPHS.get(chr(code), [0] * 8)
        assert len(g) == 8
        out += g
    return out


def main():
    out = ["; Generated by tools/mksprites.py - do not edit.", "",
           "sin_table:"]
    out.extend(db_lines([round(127 * math.sin(2 * math.pi * i / 256)) for i in range(256)]))
    inks, masks, spans = [], [], []
    for a in range(16):
        ink, mask, span = render(a)
        assert all(not ink[y][x] or mask[y][x] for y in range(H) for x in range(W))
        inks += pack(ink)
        masks += pack(mask)
        spans += span
    out += ["", "taxi_ink:"]
    out.extend(db_lines(inks, W // 8 * 2))
    out += ["", "taxi_mask:"]
    out.extend(db_lines(masks, W // 8 * 2))
    out += ["", "taxi_span:"]
    out.extend(db_lines(spans, 2 * H))
    art = lambda rows: [[1 if c == "#" else 0 for c in r] for r in rows]
    pax = art(PAX)
    assert all(len(r) == 16 for r in WALK1 + WALK2) and len(WALK1) == len(WALK2) == len(PAX)
    assert all(len(r) == len(SPARK[0]) for r in SPARK)
    out += ["", f"PAX_WB          equ {len(pax[0]) // 8}", f"PAX_H           equ {len(pax)}",
            f"FRM_WB          equ {FRM_W // 8}", f"FRM_H           equ {FRM_H}",
            f"ARW_WB          equ {ARW_W // 8}", f"ARW_H           equ {ARW_H}",
            f"SPK_WB          equ {len(SPARK[0]) // 8}", f"SPK_H           equ {len(SPARK)}",
            "", "pax_ovl:"]
    out.extend(db_lines(overlay(pax), 4))
    out += ["", "frame_ovl:"]
    out.extend(db_lines(overlay(frame_ink()), 16))
    for label, img in (("walk1_ovl", WALK1), ("walk2_ovl", WALK2), ("spark_ovl", SPARK)):
        out += ["", f"{label}:"]
        out.extend(db_lines(overlay(art(img)), 2 * len(img[0]) // 8))
    out += ["", "ovl_end:"]
    out += ["", "arrow_gfx:"]
    for d in range(16):
        out.extend(db_lines(arrow(d), 12))
    out.extend(db_lines([0] * (ARW_W // 8 * ARW_H), 12))     # 16 = no arrow
    out += ["", "font8:"]
    out.extend(db_lines(font(), 8))
    with open(sys.argv[1], "w") as f:
        f.write("\n".join(out) + "\n")


main()
