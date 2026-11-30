#!/usr/bin/env python3
"""Generates the test city as NASM data (build/city.inc).

Three levels, all 1 bpp (bit set = ink = dark pixel on the LCD):
  - base tiles: 32x16 px = 4 bytes x 16 lines = 64 bytes, MSB = leftmost pixel
  - metatiles:  4x4 base tile indices = 16 bytes (one city block, 128x64 px)
  - city grid:  64x64 metatile indices = 4096 bytes (8192x4096 px)
plus per tile an attribute byte and 16 per-line collision spans (tile_hit).
Attribute bits 0-3 are the lane directions N/E/S/W for the AI cars (junction
centre tiles carry the two lanes crossing them); the generator checks that
every lane leads on. Also the 64x64-metatile minimap (1 bpp, 2 px x 1 line
per metatile) for the HUD.

Usage: mkcity.py <output.inc> [preview.png] [--map city.png]
"""
import math
import random
import sys

TW, TH = 32, 16
YS = 2.4                             # aspect: one line ~ 2.4 pixel widths
MAX_TILES = 128                      # 128 x 64 B gfx + attr + hit = 12.4 KB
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


hits = []       # per tile: 16 lines x (x0, x1) collision span, (255, 0) = none


def spans(fn):
    """Per-line collision spans of the pixels where fn(x, y) is true (each
    line must be one interval)."""
    out = []
    for y in range(TH):
        xs = [x for x in range(TW) if fn(x, y)]
        assert not xs or len(xs) == xs[-1] - xs[0] + 1, "hit line not convex"
        out += [(xs[0], xs[-1]) if xs else (255, 0)]
    return out


def add_tile(name, t, attr, hit=None):
    """Registers a tile; hit = predicate (x, y) of its solid pixels (default:
    the whole tile if SOLID). Returns the tile index."""
    index[name] = len(tiles)
    tiles.append((name, t, attr))
    if hit is None:
        hit = (lambda x, y: True) if attr & SOLID else (lambda x, y: False)
    hits.append(spans(hit))
    return index[name]


def tile(name, attr, hit=None):
    """Decorator: registers a tile drawn by the decorated function."""
    def reg(fn):
        t = Tile()
        fn(t)
        add_tile(name, t, attr, hit)
        return fn
    return reg


def round_hit(cx, cy, rx):
    """Hit predicate: visually round disc (rx in px)."""
    ry = rx / YS
    return lambda x, y: ((x + 0.5 - cx) / rx) ** 2 + ((y + 0.5 - cy) / ry) ** 2 <= 1.0


# Stroke widths: horizontal edges >= 1-2 lines, vertical edges >= 2-4 px (the
# pixels are roughly 2.4x taller than wide). No 1x1 dithering (STN smears it):
# the finest grey is a 2 px x 1 line checker.


def ellipse(t, cx, cy, rx, v=1):
    """Visually round disc: rx in px, centre in px/lines."""
    ry = rx / YS
    for y in range(TH):
        for x in range(TW):
            if ((x + 0.5 - cx) / rx) ** 2 + ((y + 0.5 - cy) / ry) ** 2 <= 1.0:
                t.set(x, y, v)


def frame(t, x0, y0, x1, y1, v=1):
    """Rectangle outline, 2 px wide sides and 1 line high top/bottom."""
    t.rect(x0, y0, x1, y0, v)
    t.rect(x0, y1, x1, y1, v)
    t.rect(x0, y0, x0 + 1, y1, v)
    t.rect(x1 - 1, y0, x1, y1, v)


GREY = lambda x, y: ((x >> 1) + y) & 1          # 2x1 checker, ~50 %


# --- Roads: dark asphalt, light markings (right-hand traffic) ---------------
def asphalt(t): t.rect(0, 0, TW - 1, TH - 1)

# Junction centre (2x2 tiles): each tile carries the two lanes crossing it,
# so AI cars circulate counter-clockwise (right-hand traffic): top-left W|S,
# top-right W|N, bottom-left E|S, bottom-right E|N. Entering from a lane
# and taking the first legal exit is a right turn, the second goes
# straight, the third turns left.
for _name, _bits in (("road_ws", W | S), ("road_wn", W | N), ("road_es", E | S),
                     ("road_en", E | N)):
    tile(_name, ROAD | _bits)(asphalt)

@tile("lane_w", ROAD | W)            # upper lane of an E-W road
def _(t): asphalt(t); t.rect(0, TH - 1, 15, TH - 1, 0)

@tile("lane_e", ROAD | E)            # lower lane of an E-W road
def _(t): asphalt(t); t.rect(0, 0, 15, 0, 0)

@tile("lane_s", ROAD | S)            # left lane of a N-S road
def _(t): asphalt(t); t.rect(TW - 2, 0, TW - 1, 7, 0)

@tile("lane_n", ROAD | N)            # right lane of a N-S road
def _(t): asphalt(t); t.rect(0, 0, 1, 7, 0)

def zebra_v(t):                      # crossing a N-S road: vertical bars
    asphalt(t)
    for y in range(3, TH - 3):
        for x in range(TW):
            if (x & 7) < 4:
                t.set(x, y, 0)

def zebra_h(t):                      # crossing an E-W road: horizontal bars
    asphalt(t)
    for y in range(TH):
        for x in range(6, TW - 6):
            if (y & 3) < 2:
                t.set(x, y, 0)

@tile("zebra_s", ROAD | S)
def _(t): zebra_v(t)

@tile("zebra_n", ROAD | N)
def _(t): zebra_v(t)

@tile("zebra_w", ROAD | W)
def _(t): zebra_h(t)

@tile("zebra_e", ROAD | E)
def _(t): zebra_h(t)


# --- Sidewalks: light slabs with joint marks, occasional street trees ------
def slabs(t):
    for x in (0, 16):
        t.rect(x, 0, x + 1, 0)       # joint marks at slab corners

@tile("walk", WALK)
def _(t): slabs(t)

@tile("walk_tree", WALK | SOLID, hit=round_hit(17, 9, 8))   # crown core
def _(t):
    ellipse(t, 17, 9, 11)            # crown
    ellipse(t, 12, 6, 4, 0)          # highlight
    t.rect(12, 6, 13, 6)

# Junction corners: rounded curb towards the junction
def corner(t, cx, cy):
    for y in range(TH):
        for x in range(TW):
            dx = max(0, abs(x + 0.5 - cx) - 0) / 10.0
            dy = abs(y + 0.5 - cy) / (10.0 / YS)
            if (x + 0.5 - cx) * (cx - TW / 2) > 0 and (y + 0.5 - cy) * (cy - TH / 2) > 0 \
                    and dx * dx + dy * dy > 1.0:
                t.set(x, y)

@tile("corner_tl", WALK)
def _(t): corner(t, TW - 10, TH - 4)

@tile("corner_tr", WALK)
def _(t): corner(t, 10, TH - 4)

@tile("corner_bl", WALK)
def _(t): corner(t, TW - 10, 4)

@tile("corner_br", WALK)
def _(t): corner(t, 10, 4)


# --- Buildings: flat roofs with parapet (outer contour + inner line), roof
# texture, optional roof features; the front row is a dark facade (2.5D).
def building(prefix, roof, windows):
    pieces = {
        "tl": "TL", "t": "T", "tr": "TR",
        "l": "L", "c": "", "r": "R",
    }
    for name, sides in pieces.items():
        def draw(t, sides=sides):
            x0 = 8 if "L" in sides else 0
            x1 = TW - 9 if "R" in sides else TW - 1
            y0 = 4 if "T" in sides else 0
            for y in range(y0, TH):
                for x in range(x0, x1 + 1):
                    if roof(x, y):
                        t.set(x, y)
            if "T" in sides:
                t.rect(0, 0, TW - 1, 1)
                t.rect(4 if "L" in sides else 0, 3, TW - 5 if "R" in sides else TW - 1, 3)
            if "L" in sides:
                t.rect(0, 0, 3, TH - 1)
                t.rect(6, 3 if "T" in sides else 0, 7, TH - 1)
            if "R" in sides:
                t.rect(TW - 4, 0, TW - 1, TH - 1)
                t.rect(TW - 8, 3 if "T" in sides else 0, TW - 7, TH - 1)
        tile(f"{prefix}_{name}", SOLID)(draw)

    for name, sides in {"fl": "L", "fc": "", "fr": "R"}.items():
        def draw(t, sides=sides):
            t.rect(0, 0, TW - 1, TH - 1)         # dark front wall
            t.rect(0, 2, TW - 1, 2, 0)           # roof ledge
            windows(t)
            if "L" in sides:
                t.rect(0, 0, 5, TH - 1)
            if "R" in sides:
                t.rect(TW - 6, 0, TW - 1, TH - 1)
        tile(f"{prefix}_{name}", SOLID)(draw)


def windows_a(t):                    # two framed windows per tile
    for x in (6, 20):
        t.rect(x, 5, x + 7, 12, 0)
        t.rect(x + 3, 5, x + 4, 12)
        t.rect(x, 8, x + 7, 8)

def windows_b(t):                    # continuous window band with mullions
    t.rect(0, 6, TW - 1, 11, 0)
    t.pattern(lambda x, y: (x & 7) < 2, 0, 6, TW - 1, 11)

def windows_c(t):                    # small punched windows, two storeys
    for x in (3, 11, 19, 27):
        t.rect(x, 5, x + 3, 7, 0)
        t.rect(x, 10, x + 3, 12, 0)

building("ba", lambda x, y: 0, windows_a)                                    # plain
building("bb", lambda x, y: (x % 8) < 2 and y % 4 == (2 if (x // 8) & 1 else 0),
         windows_b)                                                          # gravel
building("bc", GREY, windows_c)                                              # tar


# Roof features (on the plain "ba" roof)
@tile("roof_ac", SOLID)
def _(t):
    t.rect(6, 4, 21, 12)             # shadow
    t.rect(4, 3, 19, 11, 0)
    frame(t, 4, 3, 19, 11)
    ellipse(t, 12, 7, 5)
    ellipse(t, 12, 7, 2, 0)
    t.rect(24, 6, 28, 10)

@tile("roof_sky", SOLID)
def _(t):
    frame(t, 3, 3, 28, 12)
    t.pattern(lambda x, y: ((x >> 1) + y) % 4 == 0, 5, 4, 26, 11)
    t.rect(15, 3, 16, 12)

@tile("roof_tower", SOLID)
def _(t):
    ellipse(t, 18, 9, 11)            # shadow
    ellipse(t, 15, 7, 11)
    ellipse(t, 15, 7, 8, 0)
    ellipse(t, 15, 7, 3)

@tile("roof_hut", SOLID)
def _(t):
    t.rect(8, 4, 27, 13)             # shadow side
    t.rect(4, 2, 23, 11)
    t.rect(8, 4, 19, 9, 0)
    t.rect(12, 11, 15, 11, 0)        # door

@tile("roof_vents", SOLID)
def _(t):
    for cx, cy in ((7, 5), (17, 10), (26, 4)):
        ellipse(t, cx, cy, 4)
        ellipse(t, cx - 1, cy - 0.5, 1.5, 0)


# --- Parks: textured lawn, trees, bushes, paths ------------------------------
def lawn(t):
    for (x, y) in ((3, 2), (19, 6), (9, 10), (25, 13)):
        t.rect(x, y, x + 1, y)
        t.rect(x + 4, y, x + 5, y)
        t.rect(x + 2, y + 1, x + 3, y + 1)

@tile("grass", 0)
def _(t): lawn(t)

@tile("tree", SOLID, hit=round_hit(15.5, 7.5, 9))
def _(t):
    lawn(t)
    ellipse(t, 18, 9.5, 14)          # shadow
    ellipse(t, 15.5, 7.5, 14, 0)
    ellipse(t, 15.5, 7.5, 12)        # crown
    for cx, cy in ((10, 5), (17, 4), (12, 9), (21, 8)):
        t.rect(cx, cy, cx + 1, cy, 0)  # leaf highlights

@tile("bushes", SOFT | WALK)          # light rough ground
def _(t):
    lawn(t)
    for cx, cy in ((8, 5), (20, 11)):
        ellipse(t, cx, cy, 6)
        ellipse(t, cx - 2, cy - 1, 2, 0)

# Paths: 16 px / 8 lines wide, grey gravel with dark edges, crossing at the
# block centre.
def path(t, horiz, vert):
    lawn(t)
    if horiz:
        y0 = 0 if horiz == "t" else 8
        t.rect(0, y0, TW - 1, y0 + 7, 0)
        t.pattern(GREY, 0, y0, TW - 1, y0 + 7)
        ey = y0 + 7 if horiz == "t" else y0
        t.rect(0, ey, TW - 1, ey)
    if vert:
        x0 = 0 if vert == "l" else 16
        t.rect(x0, 0, x0 + 15, TH - 1, 0)
        t.pattern(GREY, x0, 0, x0 + 15, TH - 1)
        ex = x0 + 14 if vert == "l" else x0
        t.rect(ex, 0, ex + 1, TH - 1)
    if horiz and vert:                # open the crossing
        y0 = 0 if horiz == "t" else 8
        x0 = 0 if vert == "l" else 16
        t.rect(x0, y0, x0 + 15, y0 + 7, 0)
        t.pattern(GREY, x0, y0, x0 + 15, y0 + 7)

for h in ("t", "b", None):
    for v in ("l", "r", None):
        if h or v:
            tile(f"path_{h or ''}{v or ''}", 0)(lambda t, h=h, v=v: path(t, h, v))


# --- Parking lot: asphalt with light stall lines and parked cars -----------
# One stall per tile: 32 px x 16 lines, the taxi (about 19 px x 14 lines
# nose-in) fits with a margin.
def stalls(t, top):
    asphalt(t)
    t.rect(0, 0 if top else 2, 1, TH - 3 if top else TH - 1, 0)   # stall line
    t.rect(0, 0 if top else TH - 1, TW - 1, 0 if top else TH - 1, 0)  # back line

def parked(t, top):
    """Parked car, taxi-sized: light body with dark contour and windows."""
    y0 = 1 if top else 2
    t.rect(6, y0, 25, y0 + 12, 0)
    frame(t, 6, y0, 25, y0 + 12)
    t.rect(9, y0 + 3, 22, y0 + 4)        # windscreen
    t.rect(9, y0 + 9, 22, y0 + 9)        # rear window

@tile("lot_top", ROAD)
def _(t): stalls(t, True)

@tile("lot_bot", ROAD)
def _(t): stalls(t, False)

@tile("lot_top_car", ROAD)
def _(t): stalls(t, True); parked(t, True)

@tile("lot_bot_car", ROAD)
def _(t): stalls(t, False); parked(t, False)

@tile("lot", ROAD)
def _(t): asphalt(t)


# --- Small houses (outskirts) and church: gable roofs ------------------------
# A house is 2x2 tiles: ridge N-S on the tile seam, lit west slope with
# courses, shaded (grey) east slope; the front row ends in eave + facade.
def slope(t, side, y0, y1):
    if side == "l":
        t.pattern(lambda x, y: x % 6 >= 4, 2, y0, 29, y1)
        t.rect(0, y0, 1, y1)             # gable outline
        t.rect(30, y0, 31, y1)           # ridge
    else:
        t.pattern(GREY, 0, y0, 29, y1)
        t.rect(30, y0, 31, y1)

for side in "lr":
    @tile(f"house_t{side}", SOLID)
    def _(t, side=side):
        slope(t, side, 0, 15)
        t.rect(0, 0, TW - 1, 1)

    @tile(f"nave_{side}", SOLID)       # church nave: roof without ends
    def _(t, side=side):
        slope(t, side, 0, 15)

    @tile(f"house_f{side}", SOLID)
    def _(t, side=side):
        slope(t, side, 0, 8)
        t.rect(0, 9, TW - 1, TH - 1)     # eave + dark facade
        t.rect(0, 10, TW - 1, 10, 0)
        if side == "l":
            t.rect(8, 12, 17, 13, 0)     # window
        else:
            t.rect(6, 12, 11, 15, 0)     # door
            t.rect(18, 12, 25, 13, 0)


# Church transept (ridge E-W); the nave uses the house tiles.
def transept(t, lend, rend, ridge):
    t.rect(0, 0, TW - 1, 1)
    t.pattern(lambda x, y: y == 4, 0, 2, TW - 1, 6)
    t.rect(0, 7, TW - 1, 8)              # ridge
    t.pattern(GREY, 0, 9, TW - 1, 13)
    t.rect(0, 14, TW - 1, 15)
    if lend: t.rect(0, 0, 1, TH - 1)
    if rend: t.rect(TW - 2, 0, TW - 1, TH - 1)
    if ridge: t.rect(TW - 2, 0, TW - 1, TH - 1)   # nave ridge meets it

@tile("trans_l", SOLID)
def _(t): transept(t, True, False, False)

@tile("trans_r", SOLID)
def _(t): transept(t, False, True, False)

@tile("cross_l", SOLID)
def _(t): transept(t, False, False, True)

@tile("cross_r", SOLID)
def _(t): transept(t, False, False, False)


# --- Riverside promenade: benches and lamps on the sidewalk ------------------
@tile("prom_bench", WALK | SOLID, hit=lambda x, y: 6 <= x <= 25 and 6 <= y <= 10)
def _(t):
    slabs(t)
    t.rect(6, 6, 25, 7)                  # seat
    t.rect(6, 9, 25, 10)                 # backrest
    t.rect(8, 8, 9, 8); t.rect(22, 8, 23, 8)

@tile("prom_lamp", WALK | SOLID, hit=round_hit(16, 8, 4))
def _(t):
    slabs(t)
    ellipse(t, 16, 8, 5)
    ellipse(t, 16, 8, 2, 0)


# --- Plaza / pedestrian zone: drivable paving (fountain is generated) -------
def pave_px(x, y):
    """Large slabs: 1-line courses every 8 lines, 2 px joints staggered."""
    if y % 8 == 7:
        return 1
    return 1 if (x + (8 if (y // 8) & 1 else 0)) % 16 < 2 else 0

@tile("pave", WALK)
def _(t): t.pattern(pave_px)


# --- Avenue: 4 lanes with a planted median ----------------------------------
@tile("av_w", ROAD | W)
def _(t): asphalt(t)

@tile("av_e", ROAD | E)
def _(t): asphalt(t)

def median(t, top):
    lawn(t)
    t.rect(0, 0 if top else 14, TW - 1, 1 if top else 15)    # curb

@tile("median_t", SOFT | WALK)
def _(t): median(t, True)

@tile("median_b", SOFT | WALK)
def _(t): median(t, False)

def median_tree(t, cy):
    ellipse(t, 16, cy, 14)
    ellipse(t, 13, cy - 2, 3, 0)

@tile("medtree_t", SOLID, hit=round_hit(16, 16, 10))
def _(t): median(t, True); median_tree(t, 16)

@tile("medtree_b", SOLID, hit=round_hit(16, 0, 10))
def _(t): median(t, False); median_tree(t, 0)


# --- Railway: two tracks per corridor, ballast shoulders, level crossings ---
RAILS = ((7, 8), (23, 24))

@tile("rail", SOFT)
def _(t):
    t.pattern(lambda x, y: y % 4 == 1, 3, 0, 28, TH - 1)    # sleepers
    for a, b in RAILS:
        t.rect(a, 0, b, TH - 1)

@tile("ballast", SOFT)
def _(t):
    t.pattern(lambda x, y: (x + (8 if (y // 4) & 1 else 0)) % 16 < 2 and y % 4 == 1)
    t.rect(0, 0, 1, TH - 1); t.rect(TW - 2, 0, TW - 1, TH - 1)   # fence

def xing(t, lane):
    asphalt(t)
    t.rect(0, TH - 1 if lane == "w" else 0, 15, TH - 1 if lane == "w" else 0, 0)
    for a, b in RAILS:
        t.rect(a, 0, b, TH - 1, 0)       # light rails in the road

@tile("xing_w", ROAD | W)
def _(t): xing(t, "w")

@tile("xing_e", ROAD | E)
def _(t): xing(t, "e")


# --- Station: platforms, glazed hall roof, entrance --------------------------
@tile("platform", SOLID)
def _(t):
    t.rect(0, 0, 1, TH - 1); t.rect(TW - 2, 0, TW - 1, TH - 1)   # edges
    t.pattern(GREY, 6, 0, 25, TH - 1)    # canopy
    t.rect(6, 0, 7, TH - 1); t.rect(24, 0, 25, TH - 1)

@tile("station_door", SOLID)
def _(t):
    t.rect(0, 0, TW - 1, TH - 1)
    t.rect(0, 2, TW - 1, 2, 0)
    ellipse(t, 16, 6, 4, 0)              # clock
    t.rect(16, 4, 17, 6)
    t.rect(4, 11, 27, TH - 1, 0)         # wide entrance
    t.pattern(lambda x, y: x % 8 < 2, 4, 11, 27, TH - 1)


# --- Hospital entrance with cross sign ----------------------------------------
@tile("hosp_front", SOLID)
def _(t):
    t.rect(0, 0, TW - 1, TH - 1)
    t.rect(0, 2, TW - 1, 2, 0)
    t.rect(8, 6, 23, 9, 0)               # cross: horizontal bar
    t.rect(13, 4, 18, 11, 0)             #        vertical bar
    t.rect(12, 13, 19, TH - 1, 0)        # door


# --- Harbour: containers, gantry crane, bollards on a paved quay ------------
@tile("container", SOLID)
def _(t):
    for y0 in (1, 9):
        t.rect(1, y0, 30, y0 + 5)
        t.pattern(lambda x, y: x % 4 >= 2, 3, y0 + 1, 28, y0 + 4, )
        for y in range(y0 + 1, y0 + 5):  # light corrugation gaps
            for x in range(3, 29):
                if x % 4 < 2:
                    t.set(x, y, 0)

@tile("crane_l", SOLID)
def _(t):
    t.pattern(pave_px)
    t.rect(2, 0, TW - 1, 1); t.rect(2, 14, TW - 1, 15)       # gantry beams
    t.rect(2, 0, 5, TH - 1)                                  # legs
    t.rect(14, 4, 27, 11)                                    # cabin
    t.rect(17, 6, 23, 8, 0)

@tile("crane_r", SOLID)
def _(t):
    t.pattern(pave_px)
    t.rect(0, 0, 29, 1); t.rect(0, 14, 29, 15)
    t.rect(26, 0, 29, TH - 1)
    for y in range(2, 14):               # diagonal bracing, 2 px strokes
        x = (y - 2) * 2
        t.rect(x, y, x + 1, y)

@tile("bollard", WALK | SOLID, hit=round_hit(16, 8, 4))
def _(t):
    t.pattern(pave_px)
    t.rect(10, 6, 21, 10, 0)
    ellipse(t, 16, 8, 4)


# --- Metatiles ------------------------------------------------------------------
def meta(rows):
    return [index[n] for row in rows for n in row]

rng = random.Random(1994)
metatiles = {
    "junction": meta([
        ["corner_tl", "zebra_s", "zebra_n", "corner_tr"],
        ["zebra_w", "road_ws", "road_wn", "zebra_w"],
        ["zebra_e", "road_es", "road_en", "zebra_e"],
        ["corner_bl", "zebra_s", "zebra_n", "corner_br"],
    ]),
}

def walkrow():
    """4 sidewalk tiles: at most 2 street trees, never side by side, so the
    sidewalk stays drivable."""
    row = ["walk"] * 4
    for i in rng.sample(range(4), rng.choice([0, 1, 1, 2])):
        if "walk_tree" not in row[max(0, i - 1):i + 2]:
            row[i] = "walk_tree"
    return row

ROAD_VARIANTS = 4
for i in range(ROAD_VARIANTS):
    metatiles[f"road_h{i}"] = meta([walkrow(), ["lane_w"] * 4, ["lane_e"] * 4, walkrow()])
    a, b = walkrow(), walkrow()
    metatiles[f"road_v{i}"] = meta([[a[r], "lane_s", "lane_n", b[r]] for r in range(4)])

# Buildings: one 4x4 building or two 2x4 buildings side by side.
FEATURES = ["roof_ac", "roof_sky", "roof_tower", "roof_hut", "roof_vents"]

def bldg(p, w, feats=()):
    """Columns of a w-wide building, 4 rows; feats replace inner roof tiles."""
    rows = []
    for r, (lft, mid, rgt) in enumerate([("tl", "t", "tr"), ("l", "c", "r"),
                                         ("l", "c", "r"), ("fl", "fc", "fr")]):
        rows.append([f"{p}_{lft}"] + [f"{p}_{mid}"] * (w - 2) + [f"{p}_{rgt}"])
    for (r, c), f in feats:
        rows[r][c] = f
    return rows

BUILDING_VARIANTS = 10
for i in range(BUILDING_VARIANTS):
    if i < 4:
        p = ["ba", "ba", "bb", "bc"][i]
        inner = [(1, 1), (1, 2), (2, 1), (2, 2)]
        feats = []
        if p == "ba":
            for pos in rng.sample(inner, 2):
                feats.append((pos, rng.choice(FEATURES)))
        rows = bldg(p, 4, feats)
    else:
        l = bldg(rng.choice(["ba", "bb", "bc"]), 2)
        r = bldg(rng.choice(["ba", "bb", "bc"]), 2)
        rows = [l[k] + r[k] for k in range(4)]
    metatiles[f"bldg{i}"] = meta(rows)

# Park quadrants: paths run along the block centre (inner edges).
metatiles["park_tl"] = meta([
    ["grass", "tree", "grass", "path_r"],
    ["bushes", "grass", "grass", "path_r"],
    ["grass", "grass", "tree", "path_r"],
    ["path_b", "path_b", "path_b", "path_br"]])
metatiles["park_tr"] = meta([
    ["path_l", "grass", "tree", "grass"],
    ["path_l", "grass", "grass", "bushes"],
    ["path_l", "tree", "grass", "grass"],
    ["path_bl", "path_b", "path_b", "path_b"]])
metatiles["park_bl"] = meta([
    ["path_t", "path_t", "path_t", "path_tr"],
    ["grass", "tree", "grass", "path_r"],
    ["grass", "grass", "bushes", "path_r"],
    ["tree", "grass", "grass", "path_r"]])
metatiles["park_br"] = meta([
    ["path_tl", "path_t", "path_t", "path_t"],
    ["path_l", "grass", "tree", "grass"],
    ["path_l", "bushes", "grass", "tree"],
    ["path_l", "grass", "grass", "grass"]])
metatiles["parking"] = meta([
    ["lot_top", "lot_top_car", "lot_top_car", "lot_top"],
    ["lot"] * 4,
    ["lot"] * 4,
    ["lot_bot_car", "lot_bot", "lot_bot_car", "lot_bot_car"]])

meta_names = list(metatiles)
meta_id = {n: i for i, n in enumerate(meta_names)}


# --- River ----------------------------------------------------------------------
# The river flows west to east through one row of lots per lot column
# (2 metatiles = 128 lines wide). Between two columns it may step one lot row
# up or down; the step floods the road column in between (including its
# junction) and the next metatile column on both sides. Only a few N-S roads cross it on bridges, the others end at the
# bank.
J = (MAP - 1) // 3 + 1                  # 22 junctions per axis (cells 0..63)
NLOT = J - 1                            # 21 lots per axis
RIVER_ROWS = (12, 17)                   # lot rows the river may use
BRIDGES = 4

river = [rng.randint(13, 15)]
for i in range(1, NLOT):
    r = river[-1]
    if rng.random() < 0.35:
        r += rng.choice((-1, 1))
    river.append(min(max(r, RIVER_ROWS[0]), RIVER_ROWS[1]))


def river_span(k):
    """Lot rows (lo, hi) the river covers in road column k (x = 3k)."""
    a, b = river[max(k - 1, 0)], river[min(k, NLOT - 1)]
    return min(a, b), max(a, b)


water = set()                            # flooded cells (cx, cy)
for i in range(NLOT):
    for cx in (3 * i + 1, 3 * i + 2):
        for cy in (3 * river[i] + 1, 3 * river[i] + 2):
            water.add((cx, cy))
for k in range(J):
    lo, hi = river_span(k)
    # A step floods the road column plus one lot column on each side: 3
    # metatiles = 384 px, visually about as wide as the 128 lines of the E-W
    # stretches (pixels are ~2.4x taller than wide)
    cols = (3 * k,) if lo == hi else (3 * k - 1, 3 * k, 3 * k + 1)
    for cx in cols:
        if 0 <= cx < MAP:
            for cy in range(3 * lo + 1, 3 * hi + 3):
                water.add((cx, cy))


# --- Road network -------------------------------------------------------------
# Junctions sit on every 3rd cell (J x J lattice); a segment between two
# neighbouring junctions is a road strip of 2 metatiles. Segments crossing
# the river are removed except the bridges, dead ends are pruned, then random
# interior segments are removed while every junction keeps >= 2 roads and
# the network stays connected. What remains decides the junction shape:
# crossing, T junction, curve or plain straight road. Removed segments merge
# the lots next to them into wider blocks.
P_REMOVE = 0.3


def seg_h(i, j): return ("h", i, j)     # (i, j) - (i + 1, j), along row 3j
def seg_v(i, j): return ("v", i, j)     # (i, j) - (i, j + 1), along column 3i


def seg_ends(e):
    k, i, j = e
    return ((i, j), (i + 1, j)) if k == "h" else ((i, j), (i, j + 1))


def seg_cells(e):
    k, i, j = e
    return [(3 * i + t, 3 * j) for t in (1, 2)] if k == "h" else \
           [(3 * i, 3 * j + t) for t in (1, 2)]


# Bridges: N-S segments the river crosses straight (no step), spread out
bridge_cols = [k for k in range(1, J - 1) if river_span(k)[0] == river_span(k)[1]]
bridges = {seg_v(k, river_span(k)[0])
           for k in (bridge_cols[int((t + 0.5) * len(bridge_cols) / BRIDGES)]
                     for t in range(BRIDGES))}

segs = {seg_h(i, j) for i in range(J - 1) for j in range(J)} | \
       {seg_v(i, j) for i in range(J) for j in range(J - 1)}
for e in sorted(segs):
    ends_wet = any((3 * i, 3 * j) in water for i, j in seg_ends(e))
    if ends_wet or (e not in bridges and any(c in water for c in seg_cells(e))):
        segs.discard(e)


def roads_at(i, j):
    """Set of directions N/E/S/W with a road segment at junction (i, j)."""
    out = set()
    if seg_v(i, j - 1) in segs: out.add("N")
    if seg_h(i, j) in segs: out.add("E")
    if seg_v(i, j) in segs: out.add("S")
    if seg_h(i - 1, j) in segs: out.add("W")
    return out


def neighbours(i, j):
    for d, (di, dj) in (("N", (0, -1)), ("E", (1, 0)), ("S", (0, 1)), ("W", (-1, 0))):
        if d in roads_at(i, j):
            yield i + di, j + dj


def reachable():
    seen, todo = {START_J}, [START_J]
    while todo:
        for n in neighbours(*todo.pop()):
            if n not in seen:
                seen.add(n)
                todo.append(n)
    return seen


def connected():
    return all(n in reach0 or not roads_at(*n) for n in nodes) and \
        len(reachable()) == sum(1 for n in nodes if roads_at(*n))


# Avenue: junction row AVE_J becomes a 4-lane boulevard two metatiles tall
# (cells 3*AVE_J and 3*AVE_J + 1); it is never thinned out.
# Railway: replaces the N-S road column RAIL_K (a column where the river runs
# straight, so the rail bridge reuses the road-bridge water tiles); E-W roads
# only cross it at the level crossings RAIL_XING.
AVE_J = 7
RAIL_K = min((k for k in range(12, J - 3) if river_span(k)[0] == river_span(k)[1]
              and seg_v(k, river_span(k)[0]) not in bridges), key=lambda k: abs(k - 16))
RAIL_XING = (3, AVE_J, 20)
for j in range(J - 1):
    segs.discard(seg_v(RAIL_K, j))
for j in range(J):
    if j not in RAIL_XING:
        segs.discard(seg_h(RAIL_K - 1, j))
        segs.discard(seg_h(RAIL_K, j))

# Around the start junction (10, 10) = cell (30, 30): keep the roads; the
# segment south of (11, 10) is removed so the start shows a T junction and a
# wide block right next to it.
START_J = (10, 10)
KEEP = {seg_h(9, 10), seg_h(10, 10), seg_h(11, 10), seg_v(10, 9), seg_v(10, 10),
        seg_h(10, 11), seg_h(11, 11)} | bridges | \
       {seg_h(i, AVE_J) for i in range(J - 1)} | \
       {seg_h(RAIL_K + d, j) for j in RAIL_XING for d in (-1, 0)}
segs.discard(seg_v(11, 10))
# Stadium: lots (4..5, 19..20) merge into one 5x5-cell block (inner roads go)
STADIUM_LOT = (4, 19)
_si, _sj = STADIUM_LOT
for e in (seg_v(_si + 1, _sj), seg_v(_si + 1, _sj + 1), seg_h(_si, _sj + 1),
          seg_h(_si + 1, _sj + 1)):
    segs.discard(e)
# Hospital: lots (5, 3) and (6, 3) merge into one 5x2-cell block
HOSPITAL_LOT = (5, 3)
segs.discard(seg_v(HOSPITAL_LOT[0] + 1, HOSPITAL_LOT[1]))
# Promenade: the E-W road along the south bank gives way to a riverside walk
for i in range(NLOT):
    e = seg_h(i, river[i] + 1)
    if e not in KEEP and all((cx, cy - 1) in water for cx, cy in seg_cells(e)):
        segs.discard(e)
nodes = [(i, j) for j in range(J) for i in range(J)]

# Prune dead ends left by the river, drop pockets cut off from the start
while True:
    dead = [n for n in nodes if len(roads_at(*n)) == 1]
    if not dead:
        break
    for n in dead:
        for e in list(segs):
            if n in seg_ends(e):
                segs.discard(e)
reach0 = reachable()
for e in sorted(segs):
    if seg_ends(e)[0] not in reach0:
        segs.discard(e)
reach0 = reachable()

candidates = sorted(segs)
rng.shuffle(candidates)
for e in candidates:
    (a, b) = seg_ends(e)
    border = e[0] == "h" and e[2] in (0, J - 1) or e[0] == "v" and e[1] in (0, J - 1)
    if border or e in KEEP or rng.random() >= P_REMOVE:
        continue
    if len(roads_at(*a)) < 3 or len(roads_at(*b)) < 3:
        continue
    segs.discard(e)
    if not connected():
        segs.add(e)


# Junction metatiles for every road combination (built from existing tiles)
def junction_meta(dirs):
    n, e, s_, w = ("N" in dirs), ("E" in dirs), ("S" in dirs), ("W" in dirs)
    rows = [["walk"] * 4 for _ in range(4)]
    rows[1][1:3] = ["road_ws", "road_wn"]
    rows[2][1:3] = ["road_es", "road_en"]
    if n: rows[0][1:3] = ["zebra_s", "zebra_n"]
    if s_: rows[3][1:3] = ["zebra_s", "zebra_n"]
    if w: rows[1][0], rows[2][0] = "zebra_w", "zebra_e"
    if e: rows[1][3], rows[2][3] = "zebra_w", "zebra_e"
    if n and w: rows[0][0] = "corner_tl"
    if n and e: rows[0][3] = "corner_tr"
    if s_ and w: rows[3][0] = "corner_bl"
    if s_ and e: rows[3][3] = "corner_br"
    return meta(rows)


for dirs in [set(c) for c in ("NESW", "ESW", "NSW", "NEW", "NES", "ES", "SW", "NW", "NE")]:
    metatiles["junction_" + "".join(sorted(dirs))] = junction_meta(dirs)
del metatiles["junction"]
meta_names = list(metatiles)
meta_id = {n: i for i, n in enumerate(meta_names)}


# --- Generated tiles (rendered pixel by pixel, identical ones shared) -----------
tile_key = {}
for _i, (_n, _t, _a) in enumerate(tiles):
    tile_key[(tuple(map(tuple, _t.px)), _a, tuple(hits[_i]))] = _i


def intern_tile(px, attr, solid):
    hit = spans(lambda x, y: solid[y][x])
    key = (tuple(map(tuple, px)), attr, tuple(hit))
    if key not in tile_key:
        t = Tile()
        t.px = [list(r) for r in px]
        tile_key[key] = add_tile(f"gen{len(tiles)}", t, attr, lambda x, y: solid[y][x])
    return tile_key[key]


meta_key = {tuple(v): n for n, v in metatiles.items()}


def intern_meta(tidx):
    key = tuple(tidx)
    if key not in meta_key:
        name = f"gen_meta{len(metatiles)}"
        metatiles[name] = list(tidx)
        meta_names.append(name)
        meta_id[name] = len(meta_names) - 1
        meta_key[key] = name
    return meta_id[meta_key[key]]


def wet(wx, wy):
    """World pixel lies in a river cell (bridge cells included)."""
    return (wx // 128, wy // 64) in water


def water_px(wx, wy):
    """River pixel: quay along the banks (dark wall 4 px / 2 lines, light
    gap 2 px / 1 line), grey water with light wave dashes elsewhere."""
    def bank(dx, dy):
        return any(not wet(wx + k, wy) or not wet(wx - k, wy) for k in range(1, dx + 1)) or \
            any(not wet(wx, wy + k) or not wet(wx, wy - k) for k in range(1, dy + 1))
    if bank(4, 2):
        return 1
    if bank(6, 3):
        return 0
    x = (wx + (16 if (wy >> 3) & 1 else 0)) & 31
    if (wy & 7) == 3 and 6 <= x < 16:
        return 0                        # wave
    return GREY(wx, wy)


def render_meta(cx, cy, pixel):
    """Metatile at cell (cx, cy) from pixel(wx, wy, tx) -> (ink, solid, attr)."""
    tidx = []
    for ty in range(4):
        for tx in range(4):
            px, solid, attr = [], [], 0
            for y in range(TH):
                prow, srow = [], []
                for x in range(TW):
                    ink, sol, a = pixel(cx * 128 + tx * TW + x, cy * 64 + ty * TH + y, tx)
                    prow.append(ink)
                    srow.append(sol)
                    attr |= a
                px.append(prow)
                solid.append(srow)
            tidx.append(intern_tile(px, attr, solid))
    return intern_meta(tidx)


def river_pixel(wx, wy, tx):
    return water_px(wx, wy), True, SOLID


def bridge_pixel(wx, wy, tx):
    """N-S bridge: lanes as on land, 16 px sidewalks, 4 px railings, water
    outside."""
    x = wx & 31
    if tx in (1, 2):                    # lanes: the road tiles themselves
        t = tiles[index["lane_s" if tx == 1 else "lane_n"]][1]
        return t.px[wy & 15][x], False, ROAD | (S if tx == 1 else N)
    if tx == 3:
        x = 31 - x                      # right side mirrored
    if x >= 16:
        return 0, False, WALK           # sidewalk
    if x >= 12:
        return 1, True, SOLID           # railing
    return water_px(wx, wy), True, SOLID


# --- City grid -------------------------------------------------------------------
grid = [None] * (MAP * MAP)
for j in range(J):
    for i in range(J):
        dirs = roads_at(i, j)
        if not dirs:
            continue
        if dirs == {"E", "W"}:
            m = f"road_h{rng.randrange(ROAD_VARIANTS)}"
        elif dirs == {"N", "S"}:
            m = f"road_v{rng.randrange(ROAD_VARIANTS)}"
        else:
            m = "junction_" + "".join(sorted(dirs))
        grid[3 * j * MAP + 3 * i] = meta_id[m]
for e in sorted(segs):                  # sorted: sets iterate in hash order
    for cx, cy in seg_cells(e):
        if e in bridges:
            grid[cy * MAP + cx] = render_meta(cx, cy, bridge_pixel)
        elif e[0] == "h":
            grid[cy * MAP + cx] = meta_id[f"road_h{rng.randrange(ROAD_VARIANTS)}"]
        else:
            grid[cy * MAP + cx] = meta_id[f"road_v{rng.randrange(ROAD_VARIANTS)}"]


road_cells = {(c % MAP, c // MAP) for c in range(MAP * MAP) if grid[c] is not None}


# --- Generated landmark tiles ---------------------------------------------------
def gen_block(w, h, fn, attr=0):
    """w x h tiles from fn(X, Y) -> (ink, solid) in block pixels; returns rows
    of tile indices (identical tiles are shared)."""
    rows = []
    for ty in range(h):
        row = []
        for tx in range(w):
            px = [[fn(tx * TW + x, ty * TH + y)[0] for x in range(TW)] for y in range(TH)]
            sol = [[fn(tx * TW + x, ty * TH + y)[1] for x in range(TW)] for y in range(TH)]
            a = attr | (SOLID if any(map(any, sol)) else 0)
            row.append(intern_tile(px, a, sol))
        rows.append(row)
    return rows


def oval(X, Y, cx, cy, rx):
    return ((X + 0.5 - cx) / rx) ** 2 + ((Y + 0.5 - cy) / (rx / YS)) ** 2


def fountain_px(X, Y):                   # 2x2 tiles on paving
    e = oval(X, Y, 32, 16, 30)
    if e > 1:
        return pave_px(X % TW, Y % TH), False
    ink = 1 if e > 0.72 else 0 if e > 0.55 else GREY(X, Y) if e > 0.14 else \
        1 if e > 0.05 else 0
    return ink, True


def helipad_px(X, Y):                    # 2x2 tiles on a plain flat roof
    e = oval(X, Y, 32, 16, 30)
    h = (20 <= X <= 25 or 38 <= X <= 43) and 7 <= Y <= 24 or \
        20 <= X <= 43 and 15 <= Y <= 16
    return (1 if 0.72 < e <= 1 or h else 0), True


LAWN = [[0] * TW for _ in range(TH)]
for _y in range(TH):
    for _x in range(TW):
        LAWN[_y][_x] = tiles[index["grass"]][1].px[_y][_x]


STAD_N = 16                              # stadium size in tiles (square)


def stadium_px(X, Y):                    # oval stands around the pitch
    tx, ty, x, y = X // TW, Y // TH, X % TW, Y % TH
    last = STAD_N - 1
    et, es = ty in (0, last), tx in (0, last)
    if et and es:                        # rounded corner
        u = x if tx == 0 else TW - 1 - x
        v = y if ty == 0 else TH - 1 - y
        e = ((TW - u - 0.5) / TW) ** 2 + ((TH - v - 0.5) / TH) ** 2
        return (0 if e > 1 else 1 if e > 0.62 else GREY(X, Y)), True
    if et:
        return (1 if y <= 1 or y >= 14 or y in (5, 10) else 0), True
    if es:
        return (1 if x <= 3 or x >= 28 or x in (9, 10, 21, 22) else 0), True
    if ty == STAD_N // 2 - 1 and y >= 14:   # halfway line
        return 1, True
    return LAWN[y][x], True


FOUNTAIN = gen_block(2, 2, fountain_px, WALK)
HELIPAD = gen_block(2, 2, helipad_px)
STADIUM = gen_block(STAD_N, STAD_N, stadium_px)


# --- Landmark and district blocks ------------------------------------------------
def T(n): return index[n]


def place_meta(cx, cy, rows4):
    grid[cy * MAP + cx] = intern_meta([t for r in rows4 for t in r])


def place_lot(li, lj, rows8):
    """8x8 tile indices onto lot (li, lj) = cells 3li+1.., 3lj+1.."""
    for qy in range(2):
        for qx in range(2):
            place_meta(3 * li + 1 + qx, 3 * lj + 1 + qy,
                       [r[4 * qx:4 * qx + 4] for r in rows8[4 * qy:4 * qy + 4]])


def block_rows(p, w, h, feats=()):
    """Tile indices of a w x h flat-roof building of style p."""
    rows = []
    for r in range(h):
        k = ("tl", "t", "tr") if r == 0 else ("fl", "fc", "fr") if r == h - 1 else ("l", "c", "r")
        rows.append([T(f"{p}_{k[0]}")] + [T(f"{p}_{k[1]}")] * (w - 2) + [T(f"{p}_{k[2]}")])
    for (r, c), f in feats:
        rows[r][c] = T(f) if isinstance(f, str) else f
    return rows


# Districts: 0 = downtown, 1 = inner city, 2 = outskirts (Chebyshev distance
# from the centre); the north is greener.
def district(cx, cy):
    d = max(abs(cx - 31.5), abs(cy - 28)) / 32
    return 0 if d < 0.3 else 1 if d < 0.62 else 2


def houses_meta():
    G, Tr, B = "grass", "tree", "bushes"
    v = rng.randrange(3)
    if v == 0:
        rows = [["house_tl", "house_tr", G, Tr], ["house_fl", "house_fr", G, G],
                [G, B, "house_tl", "house_tr"], [Tr, G, "house_fl", "house_fr"]]
    elif v == 1:
        rows = [[Tr, G, "house_tl", "house_tr"], [G, B, "house_fl", "house_fr"],
                ["house_tl", "house_tr", G, G], ["house_fl", "house_fr", B, Tr]]
    else:
        rows = [[Tr, G, G, Tr], ["house_tl", "house_tr", "house_tl", "house_tr"],
                ["house_fl", "house_fr", "house_fl", "house_fr"], [G, B, G, B]]
    return intern_meta([T(n) for r in rows for n in r])


def _downtown(k):
    """4x4 office block with 3-4 roof features."""
    inner = [(1, 1), (1, 2), (2, 1), (2, 2)]
    f = [(pos, rng.choice(FEATURES)) for pos in rng.sample(inner, 3 + (k & 1))]
    return intern_meta([t for r in block_rows("ba", 4, 4, f) for t in r])


DOWNTOWN = [_downtown(k) for k in range(6)]


def downtown_meta():
    return rng.choice(DOWNTOWN)


def building_meta(cx, cy):
    z, north = district(cx, cy), cy < 20
    r = rng.random()
    if z == 0:
        return meta_id["parking"] if r < 0.03 else downtown_meta() if r < 0.5 else \
            meta_id[f"bldg{rng.randrange(4)}"]
    if z == 2:
        if r < (0.25 if north else 0.12):
            return meta_id["parking"] if r < 0.06 else meta_id[f"park_{rng.choice(('tl', 'br'))}"]
        if r < 0.7:
            return houses_meta()
        return meta_id[f"bldg{4 + rng.randrange(BUILDING_VARIANTS - 4)}"]
    return meta_id["parking"] if r < 0.08 else \
        meta_id[f"bldg{rng.randrange(BUILDING_VARIANTS)}"]


def big_block():
    """Downtown: one 8x8 building filling the whole lot, many roof features."""
    p = rng.choice(("ba", "ba", "bb"))
    feats = []
    if p == "ba":
        inner = [(r, c) for r in range(1, 7) for c in range(1, 7)]
        feats = [(pos, rng.choice(FEATURES)) for pos in rng.sample(inner, 7)]
    return block_rows(p, 8, 8, feats)


# Landmarks (lot coordinates); VS-3 can use these as named destinations.
LANDMARKS = {}


def plaza_rows():
    rows = [[T("pave")] * 8 for _ in range(8)]
    for r in (0, 1):
        for c in (0, 1):
            rows[3 + r][3 + c] = FOUNTAIN[r][c]
    return rows


def hospital_rows():
    """20x8 tiles: wide block, helipad on the roof, entrance in the middle."""
    rows = block_rows("ba", 20, 8, [((5, 3), "roof_ac"), ((1, 15), "roof_vents"),
                                    ((5, 16), "roof_hut"), ((2, 9), "roof_sky"),
                                    ((5, 10), "roof_ac"), ((7, 9), "hosp_front"),
                                    ((7, 10), "hosp_front")])
    for r in (0, 1):
        for c in (0, 1):
            rows[2 + r][4 + c] = HELIPAD[r][c]
    return rows


def station_hall():
    """12x8 tiles centred on the rail corridor (cells RX-1, RX, RX+1): the
    train shed covers the two main tracks, station wings on both sides."""
    feats = [((r, c), "ba_c") for r in range(1, 7) for c in range(4, 8)]   # plain shed roof
    feats += [((7, c), "station_door") for c in (1, 2, 5, 6, 9, 10)]
    feats += [((2, 1), "roof_ac"), ((4, 10), "roof_vents")]
    return block_rows("ba", 12, 8, feats)


def church_rows():
    G, Tr, B, P = "grass", "tree", "bushes", "pave"
    return [[T(n) for n in r] for r in (
        (G, G, G, "house_tl", "house_tr", G, G, Tr),
        (G, Tr, G, "nave_l", "nave_r", G, G, G),
        (G, "trans_l", "cross_r", "cross_l", "cross_r", "cross_r", "trans_r", G),
        (B, G, G, "nave_l", "nave_r", G, B, G),
        (Tr, G, G, "nave_l", "nave_r", G, G, Tr),
        (G, G, B, "house_fl", "house_fr", B, G, G),
        (P,) * 8, (P,) * 8)]


LOTS = {
    (11, 9): ("PLAZA", plaza_rows),
    (8, 5): ("CHURCH", church_rows),
}


# --- City grid: lots ---------------------------------------------------------------
fixed = set(road_cells)
for ly in range(0, MAP - 1, 3):
    for lx in range(0, MAP - 1, 3):
        li, lj = lx // 3, ly // 3
        cells = [(lx + 1 + qx, ly + 1 + qy) for qy in range(2) for qx in range(2)]
        if (li, lj) in LOTS:
            assert not any(c in water for c in cells) and lj != AVE_J and \
                li not in (RAIL_K - 1, RAIL_K) or LOTS[(li, lj)][0] in (None, "STATION")
            name, fn = LOTS[(li, lj)]
            place_lot(li, lj, fn())
            fixed.update(cells)
            if name:
                LANDMARKS[name] = (lx + 1, ly + 1)
            continue
        z = district(lx + 1, ly + 1)
        p_park = (0.04, 0.12, 0.3 if ly < 20 else 0.18)[z]
        r = rng.random()
        if r < p_park:
            for qy in range(2):
                for qx in range(2):
                    grid[(ly + 1 + qy) * MAP + lx + 1 + qx] = meta_id["park_" + "tb"[qy] + "lr"[qx]]
        elif z == 0 and r < 0.45:
            place_lot(li, lj, big_block())
        else:
            for cx, cy in cells:
                grid[cy * MAP + cx] = building_meta(cx, cy)
# River cells; cells of removed segments / junctions become buildings
for cy in range(MAP):
    for cx in range(MAP):
        c = cy * MAP + cx
        if (cx, cy) in water and grid[c] is None or (cx, cy) in water and \
                not any((cx, cy) in seg_cells(e) for e in bridges):
            grid[c] = render_meta(cx, cy, river_pixel)
        elif grid[c] is None:
            grid[c] = building_meta(cx, cy)


# Stadium block: 20x20 tiles, stadium centred on a paved forecourt
_sx, _sy = 3 * _si + 1, 3 * _sj + 1
_rows = [[T("pave")] * 20 for _ in range(20)]
for r in range(STAD_N):
    _rows[2 + r][2:2 + STAD_N] = STADIUM[r]
for qy in range(5):
    for qx in range(5):
        place_meta(_sx + qx, _sy + qy, [r[4 * qx:4 * qx + 4] for r in _rows[4 * qy:4 * qy + 4]])
        fixed.add((_sx + qx, _sy + qy))
LANDMARKS["STADIUM"] = (_sx, _sy)


# Hospital block: 20x8 tiles over the merged lots
_hx, _hy = 3 * HOSPITAL_LOT[0] + 1, 3 * HOSPITAL_LOT[1] + 1
_rows = hospital_rows()
for qy in range(2):
    for qx in range(5):
        place_meta(_hx + qx, _hy + qy, [r[4 * qx:4 * qx + 4] for r in _rows[4 * qy:4 * qy + 4]])
        fixed.add((_hx + qx, _hy + qy))
LANDMARKS["HOSPITAL"] = (_hx, _hy)


# --- Avenue ------------------------------------------------------------------------
def avenue_cells(cx):
    """Top and bottom metatile (rows of tile names) of the avenue at column cx."""
    i = cx // 3
    if cx % 3 == 0 and cx // 3 == RAIL_K:
        return [["ballast", "rail", "rail", "ballast"], ["xing_w", "xing_w", "xing_w", "xing_w"],
                ["xing_w"] * 4, ["xing_w"] * 4], \
               [["xing_e"] * 4, ["xing_e"] * 4, ["xing_e"] * 4,
                ["ballast", "rail", "rail", "ballast"]]
    if cx % 3 == 0:
        dirs = roads_at(i, AVE_J) | ({"S"} if seg_v(i, AVE_J) in segs else set())
        w, e = "W" in dirs, "E" in dirs
        # 4-lane crossing: the median rows carry only the N-S lanes
        top = [["walk"] * 4, [None, "road_ws", "road_wn", None],
               [None, "road_ws", "road_wn", None], [None, "lane_s", "lane_n", None]]
        bot = [[None, "lane_s", "lane_n", None], [None, "road_es", "road_en", None],
               [None, "road_es", "road_en", None], ["walk"] * 4]
        for rows, lanes in ((top, ("zebra_w", "zebra_w", "median_t")),
                            (bot, ("median_b", "zebra_e", "zebra_e"))):
            r0 = 1 if rows is top else 0
            for k, n in enumerate(lanes):
                rows[r0 + k][0] = n if w or n.startswith("median") else "walk"
                rows[r0 + k][3] = n if e or n.startswith("median") else "walk"
        if not w:
            for rows in (top, bot):
                for r in rows:
                    if r[0].startswith("median"): r[0] = "walk"
        if not e:
            for rows in (top, bot):
                for r in rows:
                    if r[3].startswith("median"): r[3] = "walk"
        if "N" in dirs:
            top[0] = ["corner_tl" if w else "walk", "zebra_s", "zebra_n", "corner_tr" if e else "walk"]
        if "S" in dirs:
            bot[3] = ["corner_bl" if w else "walk", "zebra_s", "zebra_n", "corner_br" if e else "walk"]
        return top, bot
    med_t = ["median_t"] * 4
    med_b = ["median_b"] * 4
    for c in rng.sample((0, 2), rng.choice((1, 2))) if rng.random() < 0.8 else ():
        med_t[c], med_b[c] = "medtree_t", "medtree_b"
    return [walkrow(), ["lane_w"] * 4, ["av_w"] * 4, med_t], \
           [med_b, ["av_e"] * 4, ["lane_e"] * 4, walkrow()]


for cx in range(MAP):
    top, bot = avenue_cells(cx)
    for cy, rows in ((3 * AVE_J, top), (3 * AVE_J + 1, bot)):
        place_meta(cx, cy, [[T(n) for n in r] for r in rows])
        fixed.add((cx, cy))


# --- Railway -----------------------------------------------------------------------
def rail_bridge_pixel(wx, wy, tx):
    if tx in (1, 2):
        return tiles[index["rail"]][1].px[wy & 15][wx & 31], False, SOFT
    return bridge_pixel(wx, wy, tx)


RX = 3 * RAIL_K
for cy in range(MAP):
    if cy in (3 * AVE_J, 3 * AVE_J + 1):
        continue
    if (RX, cy) in water:
        grid[cy * MAP + RX] = render_meta(RX, cy, rail_bridge_pixel)
    elif cy % 3 == 0 and cy // 3 in RAIL_XING:
        place_meta(RX, cy, [[T(n) for n in r] for r in (
            ("ballast", "rail", "rail", "ballast"), ["xing_w"] * 4, ["xing_e"] * 4,
            ("ballast", "rail", "rail", "ballast"))])
    elif cy in (7, 8):                  # station straddling the tracks
        for k, cx in enumerate((RX - 1, RX, RX + 1)):
            place_meta(cx, cy, [r[4 * k:4 * k + 4] for r in station_hall()[4 * (cy - 7):4 * (cy - 6)]])
            fixed.add((cx, cy))
        LANDMARKS["STATION"] = (RX - 1, 7)
    elif cy in (5, 6):                  # platform ends north of the shed
        place_meta(RX, cy, [[T(n) for n in ("platform", "rail", "rail", "platform")]] * 4)
    else:
        place_meta(RX, cy, [[T(n) for n in ("ballast", "rail", "rail", "ballast")]] * 4)
    fixed.add((RX, cy))


# --- Riverbanks: promenade on the south bank, harbour at the east end --------------
for cy in range(MAP):
    for cx in range(MAP):
        if (cx, cy) in water or (cx, cy) in fixed:
            continue
        if cx >= MAP - 12 and any((cx + dx, cy + dy) in water
                                  for dx in (-1, 0, 1) for dy in (-1, 0, 1)):
            rows = [["container", "container", "pave", "container"],
                    ["pave", "container", "pave", "pave"] if cx & 1 else ["pave"] * 4,
                    ["pave", "bollard", "pave", "bollard"],
                    ["crane_l", "crane_r", "pave", "pave"] if cx & 1 else
                    ["pave", "pave", "crane_l", "crane_r"]]
            place_meta(cx, cy, [[T(n) for n in r] for r in rows])
            LANDMARKS.setdefault("HARBOUR", (cx, cy))
        elif cx < MAP - 12 and (cx, cy - 1) in water:
            rows = [["walk_tree", "prom_bench", "walk_tree", "prom_bench"] if cx & 1 else
                    ["prom_bench", "walk_tree", "prom_bench", "walk_tree"],
                    ["walk"] * 4,
                    ["prom_lamp", "walk", "walk", "prom_lamp"],
                    ["walk"] * 4]
            place_meta(cx, cy, [[T(n) for n in r] for r in rows])


# --- Destinations and pickup spots ------------------------------------------------
# Plain sidewalk tiles next to a road tile. 32 named destinations (the
# landmarks plus spread-out addresses) and 1024 pickup spots where waiting
# passengers may stand (no two on neighbouring tiles), sorted by line with a
# start index per metatile row (pickup_row) so the game only scans the spots
# near the viewport. Points are tile centres in world px / lines.
NUM_DEST, NUM_PICKUP = 32, 1024
NAME_LEN = 20


def world_tile(tx, ty):
    if not (0 <= tx < MAP * 4 and 0 <= ty < MAP * 4):
        return None
    return metatiles[meta_names[grid[(ty // 4) * MAP + tx // 4]]][(ty & 3) * 4 + (tx & 3)]


def curb_tiles():
    out = []
    for ty in range(4, MAP * 4 - 4):
        for tx in range(4, MAP * 4 - 4):
            t = world_tile(tx, ty)
            if tiles[t][2] != WALK:
                continue
            if any(tiles[world_tile(tx + dx, ty + dy)][2] & ROAD
                   for dx, dy in ((0, -1), (0, 1))):
                out.append((tx, ty))
    return out


def tdist(a, b):                         # visual distance in px
    return math.hypot((a[0] - b[0]) * TW, (a[1] - b[1]) * TH * YS)


DEST_NAMES = [
    "RATHAUS", "HAUPTPOST", "KINO ROYAL", "MUSEUM", "STADTTHEATER", "OPERNHAUS",
    "BIBLIOTHEK", "GYMNASIUM", "UNIVERSIT[T", "TIERPARK", "HALLENBAD", "HOTEL ADLER",
    "CAFE ZENTRAL", "PIZZERIA ROMA", "B[CKEREI", "POLIZEI", "FEUERWACHE", "APOTHEKE",
    "KAUFHAUS", "SPARKASSE", "BRAUEREI", "TANKSTELLE", "FERNSEHTURM", "BUSBAHNHOF",
    "MESSEHALLE", "AMTSGERICHT"]
# '[' = Ä, '\\' = Ö, ']' = Ü in the game font (ASCII 91..93)
LANDMARK_NAMES = {"HOSPITAL": "KRANKENHAUS", "STATION": "HAUPTBAHNHOF",
                  "STADIUM": "STADION", "CHURCH": "STADTKIRCHE",
                  "PLAZA": "MARKTPLATZ", "HARBOUR": "HAFEN"}
LANDMARK_SIZE = {"HOSPITAL": (5, 2), "STATION": (3, 2), "STADIUM": (5, 5),
                 "CHURCH": (2, 2), "PLAZA": (2, 2), "HARBOUR": (1, 1)}

curbs = curb_tiles()
dests = []                               # (name, (tx, ty))
for lm, name in LANDMARK_NAMES.items():
    cx, cy = LANDMARKS[lm]
    w, h = LANDMARK_SIZE[lm]
    centre = (cx * 4 + w * 2, cy * 4 + h * 2)
    dests.append((name, min(curbs, key=lambda c: tdist(c, centre))))


def spread(n, taken):
    """Farthest-point sampling: n curb tiles far from each other and from
    the taken ones (deterministic)."""
    pts = list(taken)
    out = []
    pool = sorted(curbs)
    best = {c: min((tdist(c, p) for p in pts), default=1e9) for c in pool}
    first = not pts
    for _ in range(n):
        c = rng.choice(pool) if first else max(pool, key=lambda c: (best[c], c))
        first = False
        out.append(c)
        for q in pool:
            best[q] = min(best[q], tdist(q, c))
    return out


for name, c in zip(DEST_NAMES, spread(NUM_DEST - len(dests), [p for _, p in dests])):
    dests.append((name, c))
def scatter(n, taken):
    """n random curb tiles, none next to another or to a taken one."""
    pool = sorted(curbs)
    rng.shuffle(pool)
    used = set(taken)
    out = []
    for tx, ty in pool:
        if any((tx + dx, ty + dy) in used for dx in (-1, 0, 1) for dy in (-1, 0, 1)):
            continue
        used.add((tx, ty))
        out.append((tx, ty))
        if len(out) == n:
            return out
    raise AssertionError(f"only {len(out)} pickup spots")


pickups = sorted(scatter(NUM_PICKUP, [p for _, p in dests]), key=lambda c: (c[1], c[0]))
pickup_row = [next((i for i, (_, ty) in enumerate(pickups) if ty // 4 >= r), NUM_PICKUP)
              for r in range(MAP + 1)]
assert len(dests) == NUM_DEST and all(len(n) <= NAME_LEN for n, _ in dests)


# --- AI lanes and minimap -------------------------------------------------------
# AI cars drive from tile centre to tile centre. A car moving in direction d
# may continue in d' (never straight back) if its tile has the bit d' and
# the neighbour in d' has the bit d' as well. Every state (tile, d) with d
# among the tile's bits must have such a successor, otherwise a car could
# get stuck (the game would despawn it).
DIRS = ((E, 1, 0), (S, 0, 1), (W, -1, 0), (N, 0, -1))   # game order 0..3
OPP = {E: W, W: E, N: S, S: N}


def lane_bits(tx, ty):
    t = world_tile(tx, ty)
    return 0 if t is None else tiles[t][2] & 0x0F


def lane_check():
    """-> (number of lane states, list of dead (tx, ty, d) states)."""
    dead, n = [], 0
    for ty in range(MAP * 4):
        for tx in range(MAP * 4):
            bits = lane_bits(tx, ty)
            for d, _, _ in DIRS:
                if not bits & d:
                    continue
                n += 1
                if not any(b & bits and b != OPP[d] and lane_bits(tx + dx, ty + dy) & b
                           for b, dx, dy in DIRS):
                    dead.append((tx, ty, d))
    return n, dead


def minimap():
    """64 x 64 cells as 2 px x 1 line each (the LCD aspect): road cells (any
    tile with lane bits) dark, river cells a 2x1 checker, the rest light.
    16 bytes x 64 lines, MSB = left."""
    out = []
    for cy in range(MAP):
        row = []
        for cx in range(MAP):
            m = metatiles[meta_names[grid[cy * MAP + cx]]]
            road = any(tiles[t][2] & 0x0F for t in m)
            v = 1 if road else ((cx + cy) & 1) if (cx, cy) in water else 0
            row += [v, v]
        out += [sum(row[b * 8 + i] << (7 - i) for i in range(8)) for b in range(16)]
    return out


def render(x0, y0, w, h):
    """Renders a world region (multiple of the tile size) from the real tiles
    with LCD aspect: pixels are ~2.4x taller than wide, so the image is
    stretched vertically (ink = black)."""
    from PIL import Image
    imgs = []
    for _, t, _ in tiles:
        ti = Image.new("1", (TW, TH))
        ti.putdata([0 if v else 1 for row in t.px for v in row])
        imgs.append(ti)
    img = Image.new("1", (w, h))
    for ty in range(y0 // TH, (y0 + h) // TH):
        for tx in range(x0 // TW, (x0 + w) // TW):
            mi = grid[(ty // 4) * MAP + tx // 4]
            ti = metatiles[meta_names[mi]][(ty & 3) * 4 + (tx & 3)]
            img.paste(imgs[ti], (tx * TW - x0, ty * TH - y0))
    return img.resize((w, round(h * YS)), Image.NEAREST)


def db_lines(data, per_line=16):
    for i in range(0, len(data), per_line):
        yield "        db " + ",".join(f"{b:3d}" for b in data[i:i + per_line])


def main():
    import argparse
    ap = argparse.ArgumentParser(description="Generates the city as NASM data.")
    ap.add_argument("output", help="output .inc file")
    ap.add_argument("preview", nargs="?", help="PNG of the area around the start")
    ap.add_argument("--map", help="PNG of the whole city (LCD aspect)")
    args = ap.parse_args()
    assert len(tiles) <= MAX_TILES, f"{len(tiles)} tiles"
    assert len(metatiles) <= 256
    n, dead = lane_check()
    # The only lane tiles without a way on are the two median rows of the
    # avenue's level crossing (no car can drive in; a car spawned there is
    # removed by the game)
    assert len(dead) <= 4 and all(tx // 4 == RX for tx, _, _ in dead), dead
    out = [
        "; Generated by tools/mkcity.py - do not edit.",
        f"NUM_TILES       equ {len(tiles)}",
        f"NUM_METATILES   equ {len(metatiles)}",
        f"RAIL_CELL_X     equ {3 * RAIL_K}             ; railway corridor (metatile column)",
    ] + [f"LM_{n + '_X':<13} equ {x}\nLM_{n + '_Y':<13} equ {y}"
         for n, (x, y) in sorted(LANDMARKS.items())] + [
        "",
        "        ALIGN 2",
        "tile_gfx:",
    ]
    for name, t, _ in tiles:
        out.append(f"        ; {index[name]:2d} {name}")
        out.extend(db_lines(t.to_bytes()))
    out += ["", "tile_attr:"]
    attrs = [a for _, _, a in tiles]
    out.extend(db_lines(attrs))
    out += ["", "tile_hit:"]
    flat = [b for h in hits for span in h for b in span]
    out.extend(db_lines(flat, 2 * TH))
    out += ["", f"NUM_DEST        equ {NUM_DEST}", f"NUM_PICKUP      equ {NUM_PICKUP}",
            f"DEST_NAME_LEN   equ {NAME_LEN}", "", "        ALIGN 2", "dest_pos:"]
    for name, (tx, ty) in dests:
        out.append(f"        dw {tx * TW + TW // 2:5d}, {ty * TH + TH // 2:5d}     ; {name}")
    out += ["", "pickup_pos:"]
    for tx, ty in pickups:
        out.append(f"        dw {tx * TW + TW // 2:5d}, {ty * TH + TH // 2:5d}")
    out += ["", "pickup_row:"]
    for i in range(0, MAP + 1, 13):
        out.append("        dw " + ", ".join(str(v) for v in pickup_row[i:i + 13]))
    out += ["", "dest_name:"]
    for name, _ in dests:
        out.append("        db '" + name.ljust(NAME_LEN).replace("'", "") + "'")
    out += ["", f"; {n} lane states, {len(dead)} without a successor",
            "minimap:"]
    out.extend(db_lines(minimap()))
    out += ["", "        ALIGN 2", "metatiles:"]
    for n in meta_names:
        out.append(f"        ; {meta_id[n]} {n}")
        out.extend(db_lines(metatiles[n]))
    out += ["", "city_grid:"]
    out.extend(db_lines(grid, MAP))
    with open(args.output, "w") as f:
        f.write("\n".join(out) + "\n")
    if args.preview:                 # 9x9 metatiles around the start junction
        render(26 * 128, 26 * 64, 9 * 128, 9 * 64).save(args.preview)
    if args.map:                     # whole city: 8192 x 9830 px
        render(0, 0, MAP * 128, MAP * 64).save(args.map, optimize=True)


main()
