#!/usr/bin/env python3
"""Headless renderer and driving test for TAXI.COM.

Runs the real .COM in a Unicorn x86 emulator with minimal DOS/BIOS/PIT/CGA
stubs, drives it with simulated key presses and timer interrupts, and after
every frame blit (full or dirty rectangle) compares the whole VRAM viewport
byte for byte against a reference rendering of the city from build/city.inc
with the taxi from build/sprites.inc (also inverted). It also checks that
the taxi body never overlaps a solid tile. Logic test only: instruction
counts are not cycle accurate, so timings shown in the HUD are meaningless.

Usage (after ./build.sh):
    python3 tools/emutest.py [--shots DIR]

Requires: pip install -r tools/requirements.txt  (unicorn, pillow)
Exit code 0 = all blits matched.
"""
import argparse
import os
import random
import re
import subprocess
import sys

from unicorn import Uc, UC_ARCH_X86, UC_MODE_16, UC_HOOK_INTR, UC_HOOK_INSN, UC_HOOK_CODE
from unicorn.x86_const import *

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUILD = os.path.join(ROOT, "build")

PSP = 0x1000            # program segment
CACHE = 0x2000          # segment returned by INT 21h/48h
STUB = 0x0050           # segment holding a lone IRET (original vectors)
TICK_INSNS = 3000       # instructions per 120 Hz tick

SC = dict(esc=0x01, i=0x17, s=0x1F, f=0x21, space=0x39, up=0x48, left=0x4B,
          right=0x4D, down=0x50)


def build_with_map():
    """Assemble a copy of TAXI.COM with a symbol map (same binary)."""
    test_dir = os.path.join(BUILD, "test")
    os.makedirs(test_dir, exist_ok=True)
    com = os.path.join(test_dir, "TAXI.COM")
    mapf = os.path.join(test_dir, "taxi.map")
    subprocess.run(["nasm", "-f", "bin", "-I", BUILD + "/",
                    "--before", f"[map symbols {mapf}]",
                    "-o", com, os.path.join(ROOT, "src", "taxi.asm")], check=True)
    sym = {}
    for line in open(mapf):
        m = re.match(r"([0-9A-F]{8})\s+(\w+)$", line)           # constants
        if m:
            sym[m.group(2)] = int(m.group(1), 16)
        m = re.match(r"\s+[0-9A-F]+\s+([0-9A-F]+)\s+(\w+)$", line)  # labels
        if m:
            sym[m.group(2)] = int(m.group(1), 16)
    return open(com, "rb").read(), sym


def load_inc(*names):
    data, cur = {}, None
    for name in names:
        for line in open(os.path.join(BUILD, name)):
            m = re.match(r"(\w+):", line)
            if m:
                cur = m.group(1)
                data[cur] = []
                continue
            m = re.match(r"\s+db\s+(.*)", line)
            if m and cur:
                data[cur] += [int(v) & 0xFF for v in m.group(1).split(",")]
    return data


class Machine:
    def __init__(self, code, sym, cmdline=""):
        self.sym = sym
        self.vec = {8: (STUB, 0), 9: (STUB, 0)}
        self.exited = False
        self.port60 = 0
        self.vs_reads = 0
        self.pit_latch = 0
        self.keys = []
        self.on_blit = None

        mu = self.mu = Uc(UC_ARCH_X86, UC_MODE_16)
        mu.mem_map(0, 0x100000)
        mu.mem_write(STUB * 16, b"\xcf")
        mu.mem_write(PSP * 16 + 0x100, code)
        cmd = (" " + cmdline) if cmdline else ""
        mu.mem_write(PSP * 16 + 0x80, bytes([len(cmd)]) + cmd.encode() + b"\r")
        for r in (UC_X86_REG_CS, UC_X86_REG_DS, UC_X86_REG_ES, UC_X86_REG_SS):
            mu.reg_write(r, PSP)
        mu.reg_write(UC_X86_REG_SP, 0xFFFE)
        mu.reg_write(UC_X86_REG_IP, 0x100)

        mu.hook_add(UC_HOOK_INTR, self._int)
        mu.hook_add(UC_HOOK_INSN, self._in, None, 1, 0, UC_X86_INS_IN)
        mu.hook_add(UC_HOOK_INSN, self._out, None, 1, 0, UC_X86_INS_OUT)
        for off, b in enumerate(code):
            if b == 0xF4:                                   # HLT (or data byte)
                a = PSP * 16 + 0x100 + off
                mu.hook_add(UC_HOOK_CODE, self._hlt, None, a, a)
        a = PSP * 16 + self._after_call(code, "blit_frame")
        mu.hook_add(UC_HOOK_CODE, lambda *_: self.on_blit and self.on_blit(), None, a, a)

    def _after_call(self, code, name):
        """Offset right after 'CALL name' in the main loop."""
        target = self.sym[name]
        for off in range(self.sym["main_loop"] - 0x100, len(code) - 3):
            if code[off] == 0xE8:
                ret = off + 0x103
                if (ret + int.from_bytes(code[off + 1:off + 3], "little")) & 0xFFFF == target:
                    return ret
        raise RuntimeError(f"CALL {name} not found")

    # --- stubs ----------------------------------------------------------------
    def _flag_cf(self, cf):
        f = self.mu.reg_read(UC_X86_REG_FLAGS)
        self.mu.reg_write(UC_X86_REG_FLAGS, (f | 1) if cf else (f & ~1))

    def _int(self, mu, intno, _):
        ax = mu.reg_read(UC_X86_REG_AX)
        ah, al = ax >> 8, ax & 0xFF
        if intno == 0x21:
            if ah in (0x4A, 0x49):
                self._flag_cf(False)
            elif ah == 0x48:
                mu.reg_write(UC_X86_REG_AX, CACHE)
                self._flag_cf(False)
            elif ah == 0x35:
                s, o = self.vec.get(al, (STUB, 0))
                mu.reg_write(UC_X86_REG_ES, s)
                mu.reg_write(UC_X86_REG_BX, o)
            elif ah == 0x25:
                self.vec[al] = (mu.reg_read(UC_X86_REG_DS), mu.reg_read(UC_X86_REG_DX))
            elif ah == 0x4C:
                self.exited = True
                mu.emu_stop()
            elif ah != 0x09:
                raise RuntimeError(f"unhandled INT 21h AH={ah:02X}")
        elif intno == 0x10:
            if ah == 0x0F:
                mu.reg_write(UC_X86_REG_AX, 0x5003)
            elif ah == 0x00:
                mu.mem_write(0xB8000, bytes(0x4000))
            # 02h/0Eh (cursor, teletype): text is not rendered
        else:
            raise RuntimeError(f"unhandled INT {intno:02X}h")

    def _in(self, mu, port, size, _):
        if port == 0x3DA:                       # toggle the retrace bit
            self.vs_reads += 1
            return 8 if (self.vs_reads // 3) % 2 else 0
        if port == 0x60:
            return self.port60
        if port == 0x40:
            v = self.pit_latch & 0xFF
            self.pit_latch >>= 8
            return v
        return 0

    def _out(self, mu, port, size, value, _):
        if port == 0x43 and value == 0:         # counter latch
            self.pit_latch = 5000

    def _hlt(self, mu, address, size, _):
        if mu.mem_read(address, 1) == b"\xf4":
            mu.reg_write(UC_X86_REG_IP, mu.reg_read(UC_X86_REG_IP) + 1)
            mu.emu_stop()

    # --- execution --------------------------------------------------------------
    def _run(self, n):
        cs, ip = self.mu.reg_read(UC_X86_REG_CS), self.mu.reg_read(UC_X86_REG_IP)
        self.mu.emu_start(cs * 16 + ip, 0xFFFFF, count=n)

    def _irq(self, n):
        mu = self.mu
        f = mu.reg_read(UC_X86_REG_FLAGS)
        if not f & 0x200:
            return False
        ss, sp = mu.reg_read(UC_X86_REG_SS), mu.reg_read(UC_X86_REG_SP)
        for w in (f, mu.reg_read(UC_X86_REG_CS), mu.reg_read(UC_X86_REG_IP)):
            sp = (sp - 2) & 0xFFFF
            mu.mem_write(ss * 16 + sp, w.to_bytes(2, "little"))
        mu.reg_write(UC_X86_REG_SP, sp)
        mu.reg_write(UC_X86_REG_FLAGS, f & ~0x200)
        s, o = self.vec[n]
        mu.reg_write(UC_X86_REG_CS, s)
        mu.reg_write(UC_X86_REG_IP, o)
        return True

    def tick(self):
        """One 120 Hz period, then keyboard (if queued) and timer IRQs."""
        for _ in range(10):
            if self.exited:
                return
            self._run(TICK_INSNS // 10)
        if self.keys and self._irq(9):
            self.port60 = self.keys.pop(0)
            self._run(200)
        self._irq(8)

    def ticks(self, n):
        for _ in range(n):
            self.tick()

    def press(self, *names):
        self.keys += [SC[k] for k in names]

    def release(self, *names):
        self.keys += [SC[k] | 0x80 for k in names]

    def tap(self, name):
        self.press(name)
        self.release(name)

    # --- memory -------------------------------------------------------------
    def r8(self, name):
        return self.mu.mem_read(PSP * 16 + self.sym[name], 1)[0]

    def r16(self, name):
        return int.from_bytes(self.mu.mem_read(PSP * 16 + self.sym[name], 2), "little")

    def s16(self, name):
        v = self.r16(name)
        return v - 0x10000 if v & 0x8000 else v

    def vram_line(self, y):
        return self.mu.mem_read(0xB8000 + (y & 1) * 0x2000 + (y >> 1) * 80, 80)


class Checker:
    def __init__(self, m, data):
        self.m = m
        self.tg, self.mt, self.grid = data["tile_gfx"], data["metatiles"], data["city_grid"]
        self.attr = data["tile_attr"]
        self.ink, self.mask, self.box = data["taxi_ink"], data["taxi_mask"], data["taxi_box"]
        s = m.sym
        self.vp_w, self.vp_h = s["VP_W"], s["VP_H"]
        self.vp_xb, self.vp_y = s["VP_XB"], s["VP_Y"]
        self.blocks = s["MAP_BLOCKS"]
        self.blits = 0
        self.worst = 0
        self.overlaps = 0
        self.taxi_seen = 0
        self.cams = set()
        m.on_blit = self.check

    def tile_index(self, tx, ty):
        meta = self.grid[(ty // 4) * self.blocks + tx // 4]
        return self.mt[meta * 16 + (ty & 3) * 4 + (tx & 3)]

    def world_byte(self, bx, y):
        t = self.tile_index(bx // 4, y // 16)
        return self.tg[t * 64 + (y & 15) * 4 + (bx & 3)]

    def taxi(self):
        m = self.m
        sx = (m.r16("pos_x") - 12) & ~1
        return sx, m.r16("pos_y") - 8, m.r8("spr_idx")

    def expected(self):
        m = self.m
        cx, cy = m.r16("cam_x"), m.r16("cam_y")
        inv = 0xFF if m.r8("inv_mode") else 0
        wb = self.vp_w // 8
        rows = [[self.world_byte(cx // 8 + b, cy + r) ^ inv for b in range(wb)]
                for r in range(self.vp_h)]
        sx, sy, a = self.taxi()
        vx, vy = sx - (cx & ~7), sy - cy
        if 0 <= vx and vx + 32 <= self.vp_w and 0 <= vy and vy + 16 <= self.vp_h:
            self.taxi_seen += 1
            for line in range(16):
                for px in range(24):
                    o = a * 48 + line * 3 + px // 8
                    bit = 0x80 >> (px & 7)
                    if self.mask[o] & bit:
                        ink = bool(self.ink[o] & bit) != bool(inv)
                        x, y = vx + px, vy + line
                        b = 0x80 >> (x & 7)
                        rows[y][x >> 3] = (rows[y][x >> 3] | b) if ink else (rows[y][x >> 3] & ~b)
        return rows

    def overlap(self):
        """True if the taxi body box touches a solid tile."""
        sx, sy, a = self.taxi()
        x0, x1, y0, y1 = self.box[a * 4:a * 4 + 4]
        for ty in range((sy + y0) // 16, (sy + y1) // 16 + 1):
            for tx in range((sx + x0) // 32, (sx + x1) // 32 + 1):
                if self.attr[self.tile_index(tx, ty)] & 0x40:
                    return True
        return False

    def check(self):
        self.blits += 1
        self.cams.add((self.m.r16("cam_x"), self.m.r16("cam_y")))
        wb = self.vp_w // 8
        bad = 0
        for r, row in enumerate(self.expected()):
            line = self.m.vram_line(self.vp_y + r)
            bad += sum(1 for b in range(wb) if line[self.vp_xb + b] != row[b])
        self.worst = max(self.worst, bad)
        if self.overlap():
            self.overlaps += 1


def screenshot(m, path):
    from PIL import Image
    img = Image.new("1", (640, 200))
    px = img.load()
    for y in range(200):
        line = m.vram_line(y)
        for x in range(640):
            px[x, y] = 0 if line[x >> 3] & (0x80 >> (x & 7)) else 1   # ink = dark
    img.resize((1280, 480), Image.NEAREST).save(path)


def scenario(code, sym, data, cmdline, shots, name):
    m = Machine(code, sym, cmdline)
    c = Checker(m, data)
    fails = []

    def status(label):
        print(f"  {label:24s} pos=({m.r16('pos_x'):4d},{m.r16('pos_y'):4d}) "
              f"theta={m.r8('theta'):3d} v_fwd={m.s16('v_fwd'):5d} "
              f"cam=({m.r16('cam_x'):4d},{m.r16('cam_y'):4d}) crashes={m.r16('crashes'):3d} "
              f"mismatch={c.worst} overlaps={c.overlaps}")
        if c.worst:
            fails.append(f"{label}: viewport mismatch")
        c.worst = 0

    def step(label, n, *keys, coast=16):
        m.press(*keys)
        m.ticks(n)
        m.release(*keys)
        m.ticks(coast)
        status(label)

    print(f"[{name}] args={cmdline!r}")
    step("start", 40)
    x0 = m.r16("pos_x")
    step("gas east", 160, "up", coast=0)
    if m.s16("v_fwd") < 0x300 or m.r16("pos_x") <= x0 + 100:
        fails.append("taxi does not accelerate")
    step("gas + left", 60, "up", "left", coast=0)
    if m.r8("theta") in range(0, 10):
        fails.append("taxi does not steer")
    step("brake", 120, "down", coast=0)
    if m.s16("v_fwd") > 0:
        fails.append("taxi does not brake/reverse")
    step("reverse", 120, "down")
    step("gas + right + drift", 120, "up", "right", "space")
    if shots:
        screenshot(m, os.path.join(shots, f"{name}_drive.png"))
    # Face north (theta 192) and drive head-on into the block above the road
    for _ in range(400):
        if m.r8("theta") in range(184, 201):
            break
        m.press("up", "left")
        m.tick()
        m.release("up", "left")
        m.ticks(3)
    step("head-on into building", 120, "up")
    if m.r16("crashes") == 0:
        fails.append("head-on crash not registered")
    if shots:
        screenshot(m, os.path.join(shots, f"{name}_crash.png"))

    # Random driving: lots of wall contact, rotations near walls, both modes
    rng = random.Random(name)
    combos = [("up",), ("up", "left"), ("up", "right"), ("up", "left", "space"),
              ("up", "right", "space"), ("down",), ("down", "left"), ()]
    for i in range(120):
        keys = rng.choice(combos)
        m.press(*keys)
        m.ticks(rng.randint(10, 60))
        m.release(*keys)
        if i == 30:
            m.tap("i")
        if i == 60:
            m.tap("s")
        if i == 90:
            m.tap("i")
            m.tap("s")
    m.ticks(8)
    status("random driving")
    if shots:
        screenshot(m, os.path.join(shots, f"{name}_end.png"))
    if c.overlaps:
        fails.append(f"taxi overlapped buildings in {c.overlaps} frames")
    if c.taxi_seen < c.blits:
        fails.append(f"taxi off screen in {c.blits - c.taxi_seen} frames")

    m.tap("esc")
    for _ in range(50):
        m.tick()
        if m.exited:
            break
    if not m.exited:
        fails.append("no exit on ESC")
    if m.vec[8] != (STUB, 0) or m.vec[9] != (STUB, 0):
        fails.append("interrupt vectors not restored")
    print(f"  blits checked: {c.blits}, camera positions: {len(c.cams)}, "
          f"{'OK' if not fails else 'FAILED: ' + '; '.join(fails)}")
    return not fails


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--shots", help="directory for PNG screenshots")
    args = ap.parse_args()
    if args.shots:
        os.makedirs(args.shots, exist_ok=True)

    code, sym = build_with_map()
    shipped = os.path.join(BUILD, "TAXI.COM")
    if os.path.exists(shipped) and open(shipped, "rb").read() != code:
        print("warning: build/TAXI.COM differs from the test build - run ./build.sh")
    data = load_inc("city.inc", "sprites.inc")

    ok = True
    for cmdline, name in [("", "default"), ("/smooth", "smooth"), ("-SNAP", "snap")]:
        ok &= scenario(code, sym, data, cmdline, args.shots, name)
    print("ALL OK" if ok else "FAILURES")
    sys.exit(0 if ok else 1)


main()
