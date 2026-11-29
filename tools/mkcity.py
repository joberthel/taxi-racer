#!/usr/bin/env python3
"""Generates the test city as NASM data (build/city.inc).

Three levels, all 1 bpp (bit set = ink = dark pixel on the LCD):
  - base tiles: 32x16 px = 4 bytes x 16 lines = 64 bytes, MSB = leftmost pixel
  - metatiles:  4x4 base tile indices = 16 bytes (one city block, 128x64 px)
  - city grid:  64x64 metatile indices = 4096 bytes (8192x4096 px)
plus the 96-byte tile attribute table.

Usage: mkcity.py <output.inc>
"""
import random
import sys

TW, TH = 32, 16
MAX_TILES = 96
MAP = 64

# Tile attribute bits
N, E, S, W = 0x01, 0x02, 0x04, 0x08
ROAD, WALK, SOLID, SOFT = 0x10, 0x20, 0x40, 0x80


class Tile:
    def __init__(self):
        self.px = [[0] * TW for _ in range(TH)]

    def set(self, x, y, v=1):
        if 0 <= x < TW and 0 <= y < TH:
            self.px[y][x] = v

    def rect(self, x0, y0, x1, y1, v=1):
        """Fill the inclusive rectangle x0..x1, y0..y1."""
        for y in range(y0, y1 + 1):
            for x in range(x0, x1 + 1):
                self.set(x, y, v)

    def pattern(self, fn, x0=0, y0=0, x1=TW - 1, y1=TH - 1):
        for y in range(y0, y1 + 1):
            for x in range(x0, x1 + 1):
                if fn(x, y):
                    self.set(x, y)

    def to_bytes(self):
        out = []
        for row in self.px:
            for b in range(TW // 8):
                v = 0
                for bit in range(8):
                    v = (v << 1) | row[b * 8 + bit]
                out.append(v)
        return out


tiles = []      # list of (name, Tile, attr)
index = {}


def tile(name, attr):
    """Decorator: registers a tile drawn by the decorated function."""
    def reg(fn):
        t = Tile()
        fn(t)
        index[name] = len(tiles)
        tiles.append((name, t, attr))
        return fn
    return reg


# Contours: horizontal edges 2 lines, vertical edges 4 px (the pixels are
# roughly 2.4x taller than wide, so this keeps strokes visually balanced).
def top(t):    t.rect(0, 0, TW - 1, 1)
def bottom(t): t.rect(0, TH - 2, TW - 1, TH - 1)
def left(t):   t.rect(0, 0, 3, TH - 1)
def right(t):  t.rect(TW - 4, 0, TW - 1, TH - 1)


# --- Roads (right-hand traffic) ---------------------------------------------
@tile("road", ROAD | N | E | S | W)
def _(t): pass

@tile("lane_w", ROAD | W)            # upper lane of an E-W road
def _(t): t.rect(0, TH - 1, 15, TH - 1)          # centre dash, upper half

@tile("lane_e", ROAD | E)            # lower lane of an E-W road
def _(t): t.rect(0, 0, 15, 0)                    # centre dash, lower half

@tile("lane_s", ROAD | S)            # left lane of a N-S road
def _(t): t.rect(TW - 2, 0, TW - 1, 7)

@tile("lane_n", ROAD | N)            # right lane of a N-S road
def _(t): t.rect(0, 0, 1, 7)

# Zebra crossings where a road cuts through the sidewalk ring of a junction
def zebra_v(t):                      # crossing a N-S road: vertical bars
    t.pattern(lambda x, y: (x & 7) < 4, 0, 2, TW - 1, TH - 3)

def zebra_h(t):                      # crossing an E-W road: horizontal bars
    t.pattern(lambda x, y: (y & 3) < 2, 4, 0, TW - 5, TH - 1)

@tile("zebra_s", ROAD | S)
def _(t): zebra_v(t)

@tile("zebra_n", ROAD | N)
def _(t): zebra_v(t)

@tile("zebra_w", ROAD | W)
def _(t): zebra_h(t)

@tile("zebra_e", ROAD | E)
def _(t): zebra_h(t)

# --- Sidewalks (curb on the road side) --------------------------------------
@tile("walk_above", WALK)            # road below
def _(t): bottom(t)

@tile("walk_below", WALK)            # road above
def _(t): top(t)

@tile("walk_left", WALK)             # road to the right
def _(t): right(t)

@tile("walk_right", WALK)            # road to the left
def _(t): left(t)

# Junction corners: road on two sides, curb wraps around the corner
@tile("corner_tl", WALK)
def _(t): right(t); bottom(t)

@tile("corner_tr", WALK)
def _(t): left(t); bottom(t)

@tile("corner_bl", WALK)
def _(t): right(t); top(t)

@tile("corner_br", WALK)
def _(t): left(t); top(t)


# --- Buildings: roof rows 0-2 (hatched, outlined), facade row 3 --------------
def building(prefix, roof, windows):
    pieces = {
        "tl": (top, left), "t": (top,), "tr": (top, right),
        "l": (left,), "c": (), "r": (right,),
    }
    for name, edges in pieces.items():
        def draw(t, edges=edges):
            t.pattern(roof)
            for e in edges:
                e(t)
        tile(f"{prefix}_{name}", SOLID)(draw)

    for name, edges in {"fl": (left,), "fc": (), "fr": (right,)}.items():
        def draw(t, edges=edges):
            t.rect(0, 0, TW - 1, TH - 1)         # dark front wall (2.5D)
            windows(t)
            for e in edges:
                e(t)
        tile(f"{prefix}_{name}", SOLID)(draw)


def windows_a(t):                    # two separate windows per tile
    t.rect(6, 5, 12, 10, 0)
    t.rect(19, 5, 25, 10, 0)

def windows_b(t):                    # continuous window band with mullions
    t.rect(0, 6, TW - 1, 9, 0)
    t.pattern(lambda x, y: (x & 7) < 2, 0, 6, TW - 1, 9)

building("ba", lambda x, y: (((x >> 1) + y) & 7) == 0, windows_a)  # 2 px diagonals
building("bb", lambda x, y: (y & 7) < 2, windows_b)                # 2-line ribs


# --- Park ---------------------------------------------------------------------
@tile("grass", 0)
def _(t):
    for (x, y) in ((4, 3), (20, 11)):        # sparse grass tufts
        t.rect(x, y, x + 1, y)
        t.rect(x + 4, y, x + 5, y)
        t.rect(x + 2, y + 1, x + 3, y + 1)

@tile("tree", SOLID)
def _(t):
    for y in range(TH):
        for x in range(TW):
            if ((x - 15.5) / 13.5) ** 2 + ((y - 7.5) / 7.5) ** 2 <= 1.0:
                t.set(x, y)
            if ((x - 10.5) / 5) ** 2 + ((y - 4.5) / 2) ** 2 <= 1.0:
                t.set(x, y, 0)               # highlight


# --- Metatiles ------------------------------------------------------------------
def meta(rows):
    return [index[n] for row in rows for n in row]

metatiles = {
    "junction": meta([
        ["corner_tl", "zebra_s", "zebra_n", "corner_tr"],
        ["zebra_w", "road", "road", "zebra_w"],
        ["zebra_e", "road", "road", "zebra_e"],
        ["corner_bl", "zebra_s", "zebra_n", "corner_br"],
    ]),
    "road_h": meta([
        ["walk_above"] * 4,
        ["lane_w"] * 4,
        ["lane_e"] * 4,
        ["walk_below"] * 4,
    ]),
    "road_v": meta([["walk_left", "lane_s", "lane_n", "walk_right"]] * 4),
}
for p in ("ba", "bb"):
    metatiles[p] = meta([
        [f"{p}_tl", f"{p}_t", f"{p}_t", f"{p}_tr"],
        [f"{p}_l", f"{p}_c", f"{p}_c", f"{p}_r"],
        [f"{p}_l", f"{p}_c", f"{p}_c", f"{p}_r"],
        [f"{p}_fl", f"{p}_fc", f"{p}_fc", f"{p}_fr"],
    ])
metatiles["park"] = meta([
    ["grass", "tree", "grass", "grass"],
    ["grass", "grass", "grass", "tree"],
    ["tree", "grass", "grass", "grass"],
    ["grass", "grass", "tree", "grass"],
])
meta_names = list(metatiles)
meta_id = {n: i for i, n in enumerate(meta_names)}


# --- City grid: roads every 3rd block, buildings/parks in between -------------
rng = random.Random(1994)
grid = []
for by in range(MAP):
    for bx in range(MAP):
        rv, rh = bx % 3 == 0, by % 3 == 0
        if rv and rh:
            m = "junction"
        elif rh:
            m = "road_h"
        elif rv:
            m = "road_v"
        else:
            m = rng.choices(["ba", "bb", "park"], weights=[45, 40, 15])[0]
        grid.append(meta_id[m])


def db_lines(data, per_line=16):
    for i in range(0, len(data), per_line):
        yield "        db " + ",".join(f"{b:3d}" for b in data[i:i + per_line])


def main():
    assert len(tiles) <= MAX_TILES
    out = [
        "; Generated by tools/mkcity.py - do not edit.",
        f"NUM_TILES       equ {len(tiles)}",
        f"NUM_METATILES   equ {len(metatiles)}",
        "",
        "        ALIGN 2",
        "tile_gfx:",
    ]
    for name, t, _ in tiles:
        out.append(f"        ; {index[name]:2d} {name}")
        out.extend(db_lines(t.to_bytes()))
    out += ["", "tile_attr:"]
    attrs = [a for _, _, a in tiles] + [0] * (MAX_TILES - len(tiles))
    out.extend(db_lines(attrs))
    out += ["", "        ALIGN 2", "metatiles:"]
    for n in meta_names:
        out.append(f"        ; {meta_id[n]} {n}")
        out.extend(db_lines(metatiles[n]))
    out += ["", "city_grid:"]
    out.extend(db_lines(grid, MAP))
    with open(sys.argv[1], "w") as f:
        f.write("\n".join(out) + "\n")


main()
