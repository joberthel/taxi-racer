#!/usr/bin/env python3
"""Generates the test city as NASM data (build/city.inc).

Three levels, all 1 bpp (bit set = ink = dark pixel on the LCD):
  - base tiles: 32x16 px = 4 bytes x 16 lines = 64 bytes, MSB = leftmost pixel
  - metatiles:  4x4 base tile indices = 16 bytes (one city block, 128x64 px)
  - city grid:  64x64 metatile indices = 4096 bytes (8192x4096 px)
plus per tile an attribute byte and 16 per-line collision spans (tile_hit).

Usage: mkcity.py <output.inc> [preview.png] [--map city.png]
"""
import random
import sys

TW, TH = 32, 16
YS = 2.4                             # aspect: one line ~ 2.4 pixel widths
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

@tile("road", ROAD | N | E | S | W)
def _(t): asphalt(t)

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

@tile("bushes", SOFT)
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
def stalls(t, top):
    asphalt(t)
    y0, y1 = (0, 11) if top else (4, TH - 1)
    t.rect(0, y0, 1, y1, 0)
    t.rect(16, y0, 17, y1, 0)

def parked(t, x, top):
    y0 = 1 if top else 4
    t.rect(x + 3, y0, x + 12, y0 + 10, 0)
    frame(t, x + 3, y0, x + 12, y0 + 10)
    t.rect(x + 5, y0 + 3, x + 10, y0 + 3)
    t.rect(x + 5, y0 + 7, x + 10, y0 + 7)

@tile("lot_top", ROAD)
def _(t): stalls(t, True)

@tile("lot_bot", ROAD)
def _(t): stalls(t, False)

@tile("lot_top_car", ROAD)
def _(t): stalls(t, True); parked(t, 16, True)

@tile("lot_bot_car", ROAD)
def _(t): stalls(t, False); parked(t, 0, False)

@tile("lot", ROAD)
def _(t): asphalt(t)


# --- Metatiles ------------------------------------------------------------------
def meta(rows):
    return [index[n] for row in rows for n in row]

rng = random.Random(1994)
metatiles = {
    "junction": meta([
        ["corner_tl", "zebra_s", "zebra_n", "corner_tr"],
        ["zebra_w", "road", "road", "zebra_w"],
        ["zebra_e", "road", "road", "zebra_e"],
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


# Around the start junction (10, 10) = cell (30, 30): keep the roads; the
# segment south of (11, 10) is removed so the start shows a T junction and a
# wide block right next to it.
START_J = (10, 10)
KEEP = {seg_h(9, 10), seg_h(10, 10), seg_h(11, 10), seg_v(10, 9), seg_v(10, 10),
        seg_h(10, 11), seg_h(11, 11)} | bridges
segs.discard(seg_v(11, 10))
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
    for r in (1, 2):
        for c in (1, 2):
            rows[r][c] = "road"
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
    if tx in (1, 2):                    # lanes: copy the road tiles
        t = tiles[index["lane_s" if tx == 1 else "lane_n"]][1]
        return t.px[wy & 15][x], False, ROAD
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


def building_meta():
    return meta_id["parking"] if rng.random() < 0.08 else \
        meta_id[f"bldg{rng.randrange(BUILDING_VARIANTS)}"]


# Lots (2x2 metatiles between the roads): buildings or a park
for ly in range(0, MAP - 1, 3):
    for lx in range(0, MAP - 1, 3):
        park = rng.random() < 0.14
        for qy in range(2):
            for qx in range(2):
                c = (ly + 1 + qy) * MAP + lx + 1 + qx
                grid[c] = meta_id["park_" + "tb"[qy] + "lr"[qx]] if park else building_meta()
# River cells; cells of removed segments / junctions become buildings
for cy in range(MAP):
    for cx in range(MAP):
        c = cy * MAP + cx
        if (cx, cy) in water and grid[c] is None or (cx, cy) in water and \
                not any((cx, cy) in seg_cells(e) for e in bridges):
            grid[c] = render_meta(cx, cy, river_pixel)
        elif grid[c] is None:
            grid[c] = building_meta()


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
    attrs = [a for _, _, a in tiles]
    out.extend(db_lines(attrs))
    out += ["", "tile_hit:"]
    flat = [b for h in hits for span in h for b in span]
    out.extend(db_lines(flat, 2 * TH))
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
