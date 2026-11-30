#!/usr/bin/env python3
"""Renders the 1-bpp title picture (640x200, CGA mode 6) with Pillow.

A small z-buffer renderer (pure Python, build time only) draws a 3D scene:
a street canyon in perspective, a setting sun at its vanishing point and a
taxi in three-quarter view whose nose sticks out over the panel frame. Above
it an extruded "TAXI RACER" logo. The panel on the right stays empty: the
game writes the highscores / evaluation into its text cells (rows 8..21,
columns 44..77) and the key hints into rows 23..24 (also left blank here).

STN rules: light background, no 1x1 dithering (tones are made of 4 px x 2
line cells), outlines at least 2 lines high. A line is PIX times as tall as
a pixel is wide; the 3D code works in square units (y * PIX).

Output: <out.bin> in CGA memory layout (8000 bytes of even lines, 192 bytes
gap, 8000 bytes of odd lines = 16192 bytes, ink = 1), so the game can
unpack it straight to B800:0000; optionally a PNG preview.

Usage: mktitle.py <out.bin> [preview.png]
"""
import math
import sys

from PIL import Image, ImageChops, ImageDraw

W, H = 640, 200
PIX = 2.4
PANEL = (340, 59, 631, 180)            # outer frame (x0, y0, x1, y1)
TEXT = (352, 64, 623, 175)             # text cells in it
SCENE = (0, 57, 336, 181)              # x1, y1 exclusive
NOSE_X = 352                           # the taxi may cover the frame up to here
VX, VY, FOCAL = 136, 119, 300          # vanishing point (px, lines), focal length

# Tones: 0 light .. 4 dark in 4 x 2 px cells, 2 x 2 cells
TONES = {0: (0, 0, 0, 0), 1: (1, 0, 0, 0), 2: (1, 0, 0, 1),
         3: (1, 1, 0, 1), 4: (1, 1, 1, 1)}


def tone_at(t, x, y):
    return TONES[t][(y >> 1 & 1) * 2 + (x >> 2 & 1)]


# --- z-buffer ----------------------------------------------------------------
class Scene:
    def __init__(self):
        self.z = [[0.0] * W for _ in range(H)]        # 1 / depth
        self.tone = [[0] * W for _ in range(H)]
        self.grp = [[0] * W for _ in range(H)]        # outline group (0 = none)
        self.car = [[False] * W for _ in range(H)]

    def poly(self, pts, tone, grp=0, bias=1.0, car=False):
        """Planar convex polygon of (x, y, z) camera-space points."""
        x1 = NOSE_X if car else SCENE[2]
        p = [(VX + FOCAL * x / z, VY - FOCAL * y / z / PIX, 1 / z) for x, y, z in pts]
        for i in range(1, len(p) - 1):
            (ax, ay, az), (bx, by, bz), (cx, cy, cz) = p[0], p[i], p[i + 1]
            det = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay)
            if abs(det) < 1e-9:
                continue
            for y in range(max(SCENE[1], math.floor(min(ay, by, cy))),
                           min(SCENE[3], math.ceil(max(ay, by, cy)) + 1)):
                for x in range(max(SCENE[0], math.floor(min(ax, bx, cx))),
                               min(x1, math.ceil(max(ax, bx, cx)) + 1)):
                    px, py = x + .5 - ax, y + .5 - ay
                    u = (px * (cy - ay) - (cx - ax) * py) / det
                    v = ((bx - ax) * py - px * (by - ay)) / det
                    if u < -1e-9 or v < -1e-9 or u + v > 1 + 1e-9:
                        continue
                    z = (az + u * (bz - az) + v * (cz - az)) * bias
                    if z > self.z[y][x]:
                        self.z[y][x], self.tone[y][x] = z, tone
                        self.grp[y][x], self.car[y][x] = grp, car


# --- street canyon -----------------------------------------------------------
EYE = 1.62                              # camera height above the street (m)
CURB, WALL = 4.8, 7.4                   # half widths of the road / the canyon


def street(s):
    far = 400
    for sx in (-1, 1):
        s.poly([(sx * CURB, -EYE, 1), (sx * WALL, -EYE, 1),
                (sx * WALL, -EYE, far), (sx * CURB, -EYE, far)], 1)
        s.poly([(sx * (CURB - .18), -EYE, 1), (sx * (CURB + .1), -EYE, 1),
                (sx * (CURB + .1), -EYE, 60), (sx * (CURB - .18), -EYE, 60)], 4, bias=1.01)
    z = 3.0                             # lane dashes
    while z < 45:
        s.poly([(-1.2, -EYE, z), (-.95, -EYE, z), (-.95, -EYE, z + 2.2),
                (-1.2, -EYE, z + 2.2)], 4, bias=1.01)
        z += 4.6


def tower(s, side, z0, z1, h, face, grp, floors, wall):
    """Building along the street: facade towards it (dark, lit windows) and
    the end towards the viewer."""
    xi, xo = side * WALL, side * (WALL + 12)
    y0, y1 = -EYE, h
    s.poly([(xi, y0, z0), (xi, y1, z0), (xi, y1, z1), (xi, y0, z1)], wall, grp)
    s.poly([(xo, y0, z0), (xo, y1, z0), (xi, y1, z0), (xi, y0, z0)], face, grp + 1)
    if not floors:
        return
    n = 3
    for f in range(floors):
        a = y0 + 2.6 + (y1 - y0 - 3.2) * f / floors
        b = a + (y1 - y0 - 3.2) / floors * .55
        for c in range(n):
            # columns evenly spaced on screen, i.e. in 1 / z
            t0, t1 = (c + .28) / n, (c + .76) / n
            za = 1 / (1 / z0 + (1 / z1 - 1 / z0) * t0)
            zb = 1 / (1 / z0 + (1 / z1 - 1 / z0) * t1)
            s.poly([(xi, a, za), (xi, b, za), (xi, b, zb), (xi, a, zb)], 0 if wall > 2 else 4, grp, 1.004)


def canyon(s):
    left = [(7, 13, 7.5, 1, 5, 4), (14.5, 22, 5.5, 1, 4, 0), (24, 36, 11, 1, 5, 4),
            (40, 60, 8, 2, 0, 2), (66, 110, 13, 1, 0, 4)]
    right = [(8, 14.5, 9, 1, 5, 0), (16, 24, 8, 1, 5, 4), (26, 38, 8, 1, 4, 0),
             (42, 64, 13, 2, 0, 4), (70, 110, 9, 1, 0, 2)]
    for side, rows in ((-1, left), (1, right)):
        for k, (z0, z1, h, face, fl, wall) in enumerate(rows):
            tower(s, side, z0, z1, h, face, 100 + 20 * k + 10 * (side > 0), fl, wall)


# --- taxi --------------------------------------------------------------------
YAW = math.radians(33)
CAR = (1.17, 5.9)                       # position (x, z) of its centre


def car_pt(p):
    """Car space (x forward, y up, z to its left; m) -> camera space. The
    front points towards the viewer and to the right."""
    f, u, l = p
    s, c = math.sin(YAW), math.cos(YAW)
    return CAR[0] + f * s + l * c, u - EYE, CAR[1] - f * c + l * s


def taxi(s):
    ids = iter(range(1, 90))

    def q(pts, tone, grp=None, bias=1.0):
        s.poly([car_pt(p) for p in pts], tone, next(ids) if grp is None else grp, bias, True)

    def side(pts, tone, w, bias=1.012, g=85):          # flat shape on the right side
        q([(a, b, -w) for a, b in pts], tone, g, bias)

    HW = .92
    # ground shadow
    s.poly([car_pt(p) for p in ((-2.45, .01, -1.25), (2.15, .01, -1.02),
                                (2.15, .01, .95), (-2.4, .01, 1.0))], 4, 99, 1.01, True)
    # body: profile from the front bumper over the hood to the boot
    top = [(2.2, .34), (2.24, .62), (2.12, .84), (.95, 1.0), (-1.45, 1.02), (-2.2, .94), (-2.25, .34)]
    body_tone = (0, 0, 0, 0, 0, 1)
    for k in range(len(top) - 1):
        (a, b), (c, d) = top[k], top[k + 1]
        q([(a, b, -HW), (a, b, HW), (c, d, HW), (c, d, -HW)], body_tone[k], 87 if k < 1 else 88)
    for w, g in ((-HW, 85), (HW, 86)):
        for x0, x1, y0, y1 in ((2.2, .95, .84, 1.0), (.95, -1.45, 1.0, 1.02), (-1.45, -2.22, 1.02, .94)):
            q([(x0, .3, w), (x0, y0, w), (x1, y1, w), (x1, .3, w)], 0, g)
    # cabin: lower / upper ring, windows as dark decals
    lo = ((.98, .99), (-1.5, 1.02))
    hi = ((.2, 1.5), (-1.02, 1.5))
    wl, wh = .86, .68

    def lerp(a, b, t):
        return tuple(m + (n - m) * t for m, n in zip(a, b))

    def pane(c, u0, u1, v0, v1, tone, g, bias=1.012):           # bilinear patch of a quad
        def at(u, v):
            return lerp(lerp(c[0], c[1], u), lerp(c[3], c[2], u), v)
        q([at(u0, v0), at(u1, v0), at(u1, v1), at(u0, v1)], tone, g, bias)

    fl, fr = (lo[0][0], lo[0][1], wl), (lo[0][0], lo[0][1], -wl)
    rl, rr = (lo[1][0], lo[1][1], wl), (lo[1][0], lo[1][1], -wl)
    tfl, tfr = (hi[0][0], hi[0][1], wh), (hi[0][0], hi[0][1], -wh)
    trl, trr = (hi[1][0], hi[1][1], wh), (hi[1][0], hi[1][1], -wh)
    wind, flank = (fr, fl, tfl, tfr), (rr, fr, tfr, trr)
    for c, g in ((wind, 80), (flank, 81), ((rl, rr, trr, trl), 82),
                 ((fl, rl, trl, tfl), 83), ((tfr, tfl, trl, trr), 84)):
        q(c, 0, g)
    pane(wind, .05, .95, .08, .9, 4, 80)
    pane(wind, .58, .76, .08, .9, 0, 80, 1.016)  # reflection
    pane(flank, .12, .50, .14, .86, 4, 81)
    pane(flank, .57, .92, .14, .86, 4, 81)
    # checker stripe, door gap and handle on the flank
    n = 9
    for k in range(n):
        for r in range(2):
            x = -1.3 + 2.3 * k / n
            side([(x, .50 + .18 * r), (x + 2.3 / n, .50 + .18 * r),
                  (x + 2.3 / n, .68 + .18 * r), (x, .68 + .18 * r)], 4 if (k + r) & 1 else 0, HW)
    # wheels: dark arch and tyre, light rim, dark hub
    def disc(x, y, r, w, tone, bias):
        side([(x + r * math.cos(t * math.pi / 12), max(.0, y + r * math.sin(t * math.pi / 12)))
              for t in range(24)], tone, w, bias)
    for x in (1.42, -1.42):
        disc(x, .36, .43, HW, 4, 1.02)
        disc(x, .34, .36, HW + .02, 4, 1.03)
        disc(x, .34, .20, HW + .03, 0, 1.04)
        disc(x, .34, .08, HW + .04, 4, 1.05)
    # front: headlights, grille, bumper, plate
    def front(z0, z1, y0, y1, tone, bias=1.02):
        q([(2.25, y0, z0), (2.25, y0, z1), (2.25, y1, z1), (2.25, y1, z0)], tone, 87, bias)
    front(-.5, .5, .50, .74, 4)
    for k in range(4):
        front(-.40 + k * .23, -.30 + k * .23, .53, .71, 0, 1.03)
    for m in (-1, 1):
        front(m * .88, m * .54, .50, .77, 4)
        front(m * .83, m * .59, .54, .73, 0, 1.03)
    front(-.94, .94, .28, .45, 4, 1.03)
    front(-.3, .3, .31, .42, 0, 1.04)
    # roof sign: a box with TAXI on its front
    x0, x1, y0, y1, w = -.15, -.5, 1.5, 1.94, .6
    q([(x0, y0, -w), (x0, y0, w), (x0, y1, w), (x0, y1, -w)], 0)
    q([(x1, y0, -w), (x0, y0, -w), (x0, y1, -w), (x1, y1, -w)], 4)
    q([(x0, y1, -w), (x0, y1, w), (x1, y1, w), (x1, y1, -w)], 0)


SMALL = {"T": ("###", ".#.", ".#.", ".#.", ".#."), "A": (".#.", "#.#", "###", "#.#", "#.#"),
         "X": ("#.#", "#.#", ".#.", "#.#", "#.#"), "I": ("#", "#", "#", "#", "#")}


def sign_text(px):
    """TAXI on the roof sign, set by hand (1 line x 2 px is its stroke)."""
    pts = [car_pt((-.15, 1.72, w)) for w in (-.6, .6)]
    (xa, ya), (xb, yb) = [(VX + FOCAL * p[0] / p[2], VY - FOCAL * p[1] / p[2] / PIX) for p in pts]
    x = round((xa + xb) / 2) - 13
    for ch in "TAXI":
        for r, row in enumerate(SMALL[ch]):
            for c, v in enumerate(row):
                if v == "#":
                    for k in (0, 1):
                        xx = x + c * 2 + k
                        yy = round(ya + (yb - ya) * (xx - xa) / (xb - xa)) - 2 + r
                        px[xx, yy] = 1
        x += len(SMALL[ch][0]) * 2 + 2


def sun(d):
    """Setting sun at the vanishing point, cut by stripes that get thicker."""
    r = 66
    d.ellipse((VX - r, VY - 5 - r / PIX, VX + r, VY - 5 + r / PIX), fill=1)
    d.rectangle((0, VY, SCENE[2], SCENE[3]), fill=0)
    y, h = VY - 21, 1
    while y < VY:
        d.rectangle((0, y, SCENE[2], y + max(1, h) - 1 + (h == 1)), fill=0)
        y += 5
        h += 1


def render(img):
    s = Scene()
    street(s)
    canyon(s)
    taxi(s)
    d = ImageDraw.Draw(img)
    sun(d)
    px = img.load()
    for y in range(SCENE[1], SCENE[3]):
        for x in range(NOSE_X):
            if s.z[y][x]:
                px[x, y] = tone_at(s.tone[y][x], x, y)

    def at(a, x, y):
        return a[y][x] if 0 <= x < NOSE_X and SCENE[1] <= y < SCENE[3] else None
    # light halo around the taxi
    for y in range(SCENE[1], SCENE[3]):
        for x in range(NOSE_X):
            if not s.car[y][x] and any(at(s.car, x + i, y + j)
                                       for i, j in ((-5, 0), (5, 0), (0, -2), (0, 2),
                                                    (-3, -1), (3, -1), (-3, 1), (3, 1))):
                px[x, y] = 0
    # outlines between groups: 2 lines, 3 px
    for y in range(SCENE[1], SCENE[3]):
        for x in range(NOSE_X):
            g = s.grp[y][x]
            here = s.car[y][x]
            for i, j in ((1, 0), (2, 0), (-1, 0), (-2, 0), (0, 1), (0, -1)):
                o = at(s.grp, x + i, y + j)
                if o is None or o == g:
                    continue
                if here or (g >= 100 and not at(s.car, x + i, y + j)):
                    # decals are dark already: no second outline inside light ones
                    if here and at(s.car, x + i, y + j) and 4 in (s.tone[y][x], s.tone[y + j][x + i]):
                        continue
                    px[x, y] = 1
    sign_text(px)


# --- logo --------------------------------------------------------------------
# Letters as polygons on a 10 x 10 grid; holes are cut out afterwards
GLYPH = {
    "T": ([[(0, 0), (10, 0), (10, 2.9), (6.7, 2.9), (6.7, 10), (3.3, 10), (3.3, 2.9), (0, 2.9)]], []),
    "A": ([[(2.8, 0), (7.2, 0), (10, 10), (6.7, 10), (6.1, 7.8), (3.9, 7.8), (3.3, 10), (0, 10)]],
          [[(4.5, 2.6), (5.5, 2.6), (5.9, 5.4), (4.1, 5.4)]]),
    "X": ([[(0, 0), (3.5, 0), (5, 2.7), (6.5, 0), (10, 0), (7, 5), (10, 10), (6.5, 10), (5, 7.3),
            (3.5, 10), (0, 10), (3, 5)]], []),
    "I": ([[(0, 0), (10, 0), (10, 10), (0, 10)]], []),
    "R": ([[(0, 0), (8, 0), (10, 1.6), (10, 5), (8.2, 6.3), (10, 10), (6.4, 10), (5, 6.8),
            (3.3, 6.8), (3.3, 10), (0, 10)]], [[(3.3, 2.5), (6.7, 2.5), (6.7, 4.5), (3.3, 4.5)]]),
    "C": ([[(1.8, 0), (10, 0), (10, 2.9), (3.6, 2.9), (3.3, 3.3), (3.3, 6.7), (3.6, 7.1), (10, 7.1),
            (10, 10), (1.8, 10), (0, 8.2), (0, 1.8)]], []),
    "E": ([[(0, 0), (10, 0), (10, 2.6), (3.3, 2.6), (3.3, 3.8), (9, 3.8), (9, 6.2), (3.3, 6.2),
            (3.3, 7.4), (10, 7.4), (10, 10), (0, 10)]], []),
}


SS = 4                                  # supersampling of the letters


def logo_mask(depth):
    """The word at an extrusion depth 0..1, scaled towards (320, 62); the
    front bulges: letters get taller towards both ends."""
    k, kx = 1 - .38 * depth, 1 - .03 * depth
    m = Image.new("L", (W * SS, H * SS), 0)
    d = ImageDraw.Draw(m)

    def warp(x, y):
        t = (x - 320) / 320
        yy = 23 + (y - 5) * (3.1 + 1.1 * t * t)
        return 320 + (x - 320) * kx, 58 + (yy - 58) * k
    x = 11
    for ch in "TAXI RACER":
        if ch == " ":
            x += 14
            continue
        w = 24 if ch == "I" else 62
        for shapes, v in zip(GLYPH[ch], (255, 0)):
            for p in shapes:
                pts = []                # edges subdivided: they follow the bulge
                for (a, b), (c, e) in zip(p, p[1:] + p[:1]):
                    for t in range(8):
                        u, o = warp(x + (a + (c - a) * t / 8) * w / 10, b + (e - b) * t / 8)
                        pts.append((u * SS, o * SS))
                d.polygon(pts, fill=v)
        x += w + 11
    m = m.resize((W, H), Image.BOX).point(lambda v: 255 if v >= 128 else 0)
    return m.convert("1", dither=Image.Dither.NONE)


def grow(m, dx, dy):
    out = m.copy()
    for i in range(-dx, dx + 1):
        for j in range(-dy, dy + 1):
            if (i / (dx + .5)) ** 2 + (j / (dy + .5)) ** 2 <= 1.3:
                out = ImageChops.logical_or(out, ImageChops.offset(m, i, j))
    return out


def shrink(m, dx, dy):
    return ImageChops.invert(grow(ImageChops.invert(m), dx, dy))


def logo(img):
    solid = Image.new("1", (W, H), 0)
    for k in range(25):
        solid = ImageChops.logical_or(solid, logo_mask(k / 24))
    solid = ImageChops.logical_or(solid, grow(logo_mask(0), 1, 0))
    front = logo_mask(0)
    img.paste(0, mask=grow(solid, 6, 2))          # clear the scene around it
    img.paste(1, mask=solid)                      # extrusion
    img.paste(0, mask=shrink(front, 3, 1))        # light face in a dark outline


# --- rest --------------------------------------------------------------------
def panel(d):
    x0, y0, x1, y1 = PANEL
    d.rectangle((x0 + 8, y0 + 4, x1 + 8, y1 + 2), fill=1)    # raised: hard shadow
    d.rectangle(PANEL, fill=1)
    d.rectangle((x0 + 4, y0 + 2, x1 - 4, y1 - 2), fill=0)


def draw():
    img = Image.new("1", (W, H), 0)
    d = ImageDraw.Draw(img)
    panel(d)
    render(img)
    logo(img)
    d.rectangle((0, 182, 335, 183), fill=1)
    d.rectangle(TEXT, fill=0)
    d.rectangle((0, 184, W, H), fill=0)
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
        prev.resize((W * 2, H * 5), Image.NEAREST).save(sys.argv[2])


main()
