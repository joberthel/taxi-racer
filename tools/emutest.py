#!/usr/bin/env python3
"""Headless renderer and driving test for TAXI.COM.

Runs the real .COM in a Unicorn x86 emulator with minimal DOS/BIOS/PIT/CGA
stubs, drives it with simulated key presses and timer interrupts, and after
every frame blit (full or dirty rectangle) compares the whole VRAM viewport
byte for byte against a reference rendering of the city from build/city.inc
with the taxi from build/sprites.inc (also inverted). It also checks that
the taxi body never overlaps a solid tile. The overlays (waiting passenger,
target frame, sparks above the taxi, passenger running off) are part of the
reference picture. A ride test plays five fares in a row (waiting passengers
without arrow, pickup, destination, payout, HUD), and the HUD arrow is
checked in all 16 directions. Crash rides check the light and heavy crash
penalties (fare, tip, patience, cooldown, sparks, HUD message and patience
bar) and the bail-out at patience 0 and on timeout; ramming an AI car with
a passenger aboard costs the same as a wall.

Sound: writes to ports 42h / 43h / 61h are logged with the game's tick
count, so the speaker frequency per timer tick can be rebuilt and compared
with the sound tables of the binary: each sound effect is checked at its
game event (boarding, payout, light / heavy crash, bail-out, countdown
beeps, horn, start jingle), the priority rules (higher cuts in, lower is
dropped, equal restarts, music resumes after an SFX), mute (silent at once,
no speaker writes while muted), pause (state frozen, silent, no catch-up
after resuming), the 3200..4500 Hz range of every divisor and the speaker /
PIT channel 2 state after ESC. The timer ISR's instructions per tick are
reported.

Traffic (AI cars, pedestrians, particles) is part of the reference picture
(pre-shifted here independently from the raw sprite data). Per frame the
checker also verifies the traffic rules: cars on lane centre lines, on lane
tiles only, never on solid pixels, never overlapping each other or the taxi
(AABB); pedestrians on plain sidewalks; new cars / pedestrians appear outside
the viewport; no car stands still for long unless the taxi is right there.
A second scenario drives at random through the traffic for a minute of game
time (inverted LCD included) and checks the pool limits and the minimap
with its taxi marker.

The debug variable ai_off (1 = cars and pedestrians removed, none spawned)
keeps teleport-heavy tests deterministic. Logic test only: instruction counts
are not cycle accurate, so timings shown in the HUD are meaningless; the
work per frame is reported in instructions (from frame start to the frame
limiter's HLT) to make regressions visible.

Usage (after ./build.sh):
    python3 tools/emutest.py [--shots DIR]      (about 20 s)
    python3 tools/emutest.py --long             (endurance: 15 min of game time)

Requires: pip install -r tools/requirements.txt  (unicorn, pillow)
Exit code 0 = all blits matched.
"""
import argparse
import math
import os
import random
import re
import subprocess
import zlib
import sys

from unicorn import Uc, UC_ARCH_X86, UC_MODE_16, UC_HOOK_INTR, UC_HOOK_INSN, UC_HOOK_CODE
from unicorn.x86_const import *

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUILD = os.path.join(ROOT, "build")

PSP = 0x1000            # program segment
CACHE = 0x2000          # segment returned by INT 21h/48h
STUB = 0x0050           # segment holding a lone IRET (original vectors)
STUB_CONT = 0x10        # ... and INT 0FEh: DOS continuing after INT 24h
ENV = 0x0F00            # environment block (variables, program path)
MEM_TOP = 0x4000        # first segment beyond the memory (256 KB machine)
TICK_INSNS = 3000       # instructions per 120 Hz tick
PROG_PATH = "A:\\GAMES\\TAXI.COM"

SC = dict(esc=0x01, r=0x13, i=0x17, p=0x19, s=0x1F, f=0x21, h=0x23, m=0x32, ctrl=0x1D, space=0x39,
          up=0x48, left=0x4B, right=0x4D, down=0x50, enter=0x1C, bksp=0x0E)
# letters / digits by scancode, German keyboard layout (Z and Y swapped)
for _row, _sc in (("1234567890", 0x02), ("QWERTZUIOP", 0x10), ("ASDFGHJKL", 0x1E),
                  ("YXCVBNM", 0x2C)):
    for _k, _ch in enumerate(_row):
        SC.setdefault("k" + _ch, _sc + _k)
PIT_HZ = 1193182
SOUNDS = ("snd_jingle", "snd_horn", "snd_board", "snd_warn", "snd_pay", "snd_thud",
          "snd_crash", "snd_bail")


def build_with_map():
    """Assemble a copy of TAXI.COM with a symbol map (same binary)."""
    test_dir = os.path.join(BUILD, "test")
    os.makedirs(test_dir, exist_ok=True)
    com = os.path.join(test_dir, "TAXI.COM")
    mapf = os.path.join(test_dir, "taxi.map")
    subprocess.run(["nasm", "-f", "bin", "-I", BUILD + "/", "-I", os.path.join(ROOT, "src") + "/",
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
            m = re.match(r"\s+db\s+(-?\d.*)", line)          # numbers only
            if m and cur:
                data[cur] += [int(v) & 0xFF for v in m.group(1).split(",")]
    return data


class Machine:
    def __init__(self, code, sym, cmdline="", files=None, prog_path=PROG_PATH, mem_top=MEM_TOP):
        self.sym = sym
        self.vec = {8: (STUB, 0), 9: (STUB, 0), 0x23: (STUB, 0), 0x24: (STUB, 0)}
        self.exited = False
        self.exit_code = None
        # DOS: files (upper-case path -> bytes, shared with the caller),
        # open handles, a write-protected disk (create -> INT 24h), memory
        # blocks, text printed with AH = 09h
        self.files = {} if files is None else files
        self.handles = {}
        self.write_protect = False
        self.disk_full = False                  # writes store 10 bytes only
        self.int24 = []                         # answers of the game's INT 24h handler
        self.int24_ctx = None
        self.dos_log = []                       # (AH, file name / size, result)
        self.allocs, self.freed, self.resized = [], [], []
        self.printed = ""
        self.events = []                        # (screen routine, tick)
        self.menu_ticks = 0                     # wait_tick calls (menus)
        self.sp_bad = 0                         # frames started with an unexpected SP
        self.port60 = 0
        self.vs_reads = 0
        self.pit_latch = 0
        self.keys = []
        self.on_blit = None
        # PC speaker: writes to 42h, 43h (channel 2 control words) and 61h,
        # tagged with the game's own 32-bit tick count (tick_hi:tick_lo), so
        # the speaker state can be rebuilt per timer tick (see speaker())
        self.snd_log = []
        self.port61 = 0
        # BIOS teletype output (static labels, modes row) as a text grid
        self.text_grid = [[" "] * 80 for _ in range(25)]
        self.cursor = (0, 0)
        # instructions per timer ISR call (isr_timer .. isr_keyboard)
        self.isr_insns = []

        mu = self.mu = Uc(UC_ARCH_X86, UC_MODE_16)
        mu.mem_map(0, 0x100000)
        mu.mem_write(STUB * 16, b"\xcf")
        mu.mem_write(STUB * 16 + STUB_CONT, b"\xcd\xfe")
        mu.mem_write(PSP * 16 + 0x100, code)
        cmd = (" " + cmdline) if cmdline else ""
        mu.mem_write(PSP * 16 + 0x80, bytes([len(cmd)]) + cmd.encode() + b"\r")
        mu.mem_write(PSP * 16 + 2, mem_top.to_bytes(2, "little"))
        if prog_path is not None:               # DOS 3+: variables, 0, count 1, path
            env = b"COMSPEC=A:\\COMMAND.COM\0PATH=A:\\\0\0\x01\x00" + prog_path.encode() + b"\0"
            mu.mem_write(ENV * 16, env)
            mu.mem_write(PSP * 16 + 0x2C, ENV.to_bytes(2, "little"))
        for r in (UC_X86_REG_CS, UC_X86_REG_DS, UC_X86_REG_ES, UC_X86_REG_SS):
            mu.reg_write(r, PSP)
        mu.reg_write(UC_X86_REG_SP, 0xFFFE)
        mu.reg_write(UC_X86_REG_IP, 0x100)

        mu.hook_add(UC_HOOK_INTR, self._int)
        mu.hook_add(UC_HOOK_INSN, self._in, None, 1, 0, UC_X86_INS_IN)
        mu.hook_add(UC_HOOK_INSN, self._out, None, 1, 0, UC_X86_INS_OUT)
        for off, b in enumerate(code[:sym["data_start"] - 0x100]):
            if b == 0xF4:                                   # HLT (or data byte)
                a = PSP * 16 + 0x100 + off
                mu.hook_add(UC_HOOK_CODE, self._hlt, None, a, a)
        a = PSP * 16 + self._after_call(code, "blit_frame")
        mu.hook_add(UC_HOOK_CODE, lambda *_: self.on_blit and self.on_blit(), None, a, a)
        self.pause_at_loop = self.paused = False
        a = PSP * 16 + sym["main_loop"]
        mu.hook_add(UC_HOOK_CODE, self._loop, None, a, a)
        # rough work per frame: instruction chunks from frame_start to the
        # frame limiter's HLT (TICK_INSNS / 10 granularity)
        self.chunks, self.f_start, self.busy = 0, None, []
        a = PSP * 16 + sym["frame_start"]
        mu.hook_add(UC_HOOK_CODE, self._fstart, None, a, a)
        self.frames, self.phys, self.phys0 = [], 0, 0
        a = PSP * 16 + sym["phys_step"]
        mu.hook_add(UC_HOOK_CODE, self._phys, None, a, a)
        self.isr_at = PSP * 16 + sym["isr_timer"]
        mu.hook_add(UC_HOOK_CODE, self._isr, None, self.isr_at,
                    PSP * 16 + sym["isr_keyboard"] - 1)
        # screens: title, shift start, evaluation, name entry; menu ticks
        for name in ("title_screen", "shift_init", "shift_end", "name_entry", "hi_save"):
            a = PSP * 16 + sym[name]
            mu.hook_add(UC_HOOK_CODE, lambda *_, n=name: self.events.append((n, self.now())),
                        None, a, a)
        a = PSP * 16 + sym["wait_tick"]
        mu.hook_add(UC_HOOK_CODE, self._menu, None, a, a)

    def _menu(self, *_):
        self.menu_ticks += 1

    def _isr(self, mu, address, *_):
        if address == self.isr_at or not self.isr_insns:
            self.isr_insns.append(0)
        self.isr_insns[-1] += 1

    def _fstart(self, *_):
        self.f_start = self.chunks
        # the main loop runs at the top level: SP = stack_top at every frame
        if self.mu.reg_read(UC_X86_REG_SP) != self.sym["stack_top"]:
            self.sp_bad += 1
        # per frame: physics steps run in the frame before, its game dt
        self.frames.append((self.phys - self.phys0, self.r16("g_dt")))
        self.phys0 = self.phys

    def _phys(self, *_):
        self.phys += 1

    def _loop(self, mu, *_):
        if self.pause_at_loop:
            self.paused = True
            mu.emu_stop()

    def sync(self):
        """Runs to the start of the next frame, so the caller can change
        state (e.g. teleport the taxi) without tearing a frame."""
        self.pause_at_loop, self.paused = True, False
        for _ in range(100):
            self.tick()
            if self.paused:
                break
        self.pause_at_loop = False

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

    def _asciiz(self, seg, off):
        b = bytes(self.mu.mem_read(seg * 16 + off, 128))
        return b[:b.index(0)].decode("latin-1")

    def _fail(self, code):
        self.mu.reg_write(UC_X86_REG_AX, code)
        self._flag_cf(True)

    def _ok(self, ax=None):
        if ax is not None:
            self.mu.reg_write(UC_X86_REG_AX, ax)
        self._flag_cf(False)

    def _crit_error(self, regs):
        """DOS meets a write-protected disk: it calls INT 24h (AH = 39h:
        write, data area, fail / retry / ignore allowed; DI = 0: write
        protect) with a frame returning to the INT 0FEh stub; that one
        continues the DOS call with the handler's answer."""
        mu = self.mu
        s, o = self.vec[0x24]
        if (s, o) == (STUB, 0):
            raise RuntimeError("INT 24h: no handler of the game installed")
        self.int24_ctx = regs
        ss, sp = mu.reg_read(UC_X86_REG_SS), mu.reg_read(UC_X86_REG_SP)
        for w in (mu.reg_read(UC_X86_REG_FLAGS), STUB, STUB_CONT):
            sp = (sp - 2) & 0xFFFF
            mu.mem_write(ss * 16 + sp, w.to_bytes(2, "little"))
        mu.reg_write(UC_X86_REG_SP, sp)
        mu.reg_write(UC_X86_REG_AX, 0x3900)
        mu.reg_write(UC_X86_REG_DI, 0)
        mu.reg_write(UC_X86_REG_CS, s)
        mu.reg_write(UC_X86_REG_IP, o)

    def _crit_done(self):
        mu, regs = self.mu, self.int24_ctx
        al = mu.reg_read(UC_X86_REG_AX) & 0xFF
        self.int24.append(al)
        for r, v in regs.items():
            mu.reg_write(r, v)
        self.int24_ctx = None
        if al == 3:                             # fail: error 83 to the program
            self._fail(83)
        elif al == 2:                           # abort: the program would be terminated
            raise RuntimeError("INT 24h answered 'abort'")
        else:
            raise RuntimeError(f"INT 24h answered {al} (only 'fail' is expected)")

    def _dos_file(self, ah, al):
        mu = self.mu
        ds, dx = mu.reg_read(UC_X86_REG_DS), mu.reg_read(UC_X86_REG_DX)
        bx, cx = mu.reg_read(UC_X86_REG_BX), mu.reg_read(UC_X86_REG_CX)
        if ah == 0x41:
            name = self._asciiz(ds, dx).upper()
            self.dos_log.append((ah, name, "delete"))
            if self.files.pop(name, None) is None:
                return self._fail(2)
            return self._ok()
        if ah in (0x3C, 0x3D):
            name = self._asciiz(ds, dx).upper()
            if ah == 0x3C and self.write_protect:
                regs = {r: mu.reg_read(r) for r in (UC_X86_REG_AX, UC_X86_REG_BX, UC_X86_REG_CX,
                        UC_X86_REG_DX, UC_X86_REG_SI, UC_X86_REG_DI, UC_X86_REG_BP,
                        UC_X86_REG_DS, UC_X86_REG_ES, UC_X86_REG_CS, UC_X86_REG_IP,
                        UC_X86_REG_FLAGS)}
                self.dos_log.append((ah, name, "INT 24h"))
                return self._crit_error(regs)
            if ah == 0x3D and name not in self.files:
                self.dos_log.append((ah, name, "not found"))
                return self._fail(2)
            if ah == 0x3C:
                self.files[name] = b""
            h = 5 + len(self.handles)
            while h in self.handles:
                h += 1
            self.handles[h] = [name, 0]
            self.dos_log.append((ah, name, h))
            return self._ok(h)
        if bx not in self.handles:
            return self._fail(6)
        name, pos = self.handles[bx]
        if ah == 0x3E:
            del self.handles[bx]
            self.dos_log.append((ah, name, 0))
            return self._ok()
        if ah == 0x3F:
            data = self.files[name][pos:pos + cx]
            mu.mem_write(ds * 16 + dx, data)
            self.handles[bx][1] += len(data)
            self.dos_log.append((ah, name, len(data)))
            return self._ok(len(data))
        if ah == 0x40:
            data = bytes(mu.mem_read(ds * 16 + dx, cx))[:10 if self.disk_full else cx]
            f = self.files[name]
            self.files[name] = f[:pos] + data + f[pos + len(data):]
            self.handles[bx][1] += len(data)
            self.dos_log.append((ah, name, len(data)))
            return self._ok(len(data))

    def _int(self, mu, intno, _):
        ax = mu.reg_read(UC_X86_REG_AX)
        ah, al = ax >> 8, ax & 0xFF
        if intno == 0xFE:
            self._crit_done()
        elif intno == 0x21:
            if ah == 0x4A:
                self.resized.append(mu.reg_read(UC_X86_REG_BX))
                self._flag_cf(False)
            elif ah == 0x49:
                self.freed.append(mu.reg_read(UC_X86_REG_ES))
                self._flag_cf(False)
            elif ah == 0x48:
                self.allocs.append(mu.reg_read(UC_X86_REG_BX))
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
                self.exit_code = al
                mu.emu_stop()
            elif ah == 0x09:
                ds, dx = mu.reg_read(UC_X86_REG_DS), mu.reg_read(UC_X86_REG_DX)
                b = bytes(mu.mem_read(ds * 16 + dx, 1024))
                self.printed += b[:b.index(b"$")].decode("cp437")
            elif ah in (0x3C, 0x3D, 0x3E, 0x3F, 0x40, 0x41):
                self._dos_file(ah, al)
            else:
                raise RuntimeError(f"unhandled INT 21h AH={ah:02X}")
        elif intno == 0x10:
            if ah == 0x0F:
                mu.reg_write(UC_X86_REG_AX, 0x5003)
            elif ah == 0x00:
                mu.mem_write(0xB8000, bytes(0x4000))
                self.text_grid = [[" "] * 80 for _ in range(25)]
            elif ah == 0x02:                    # cursor: DH = row, DL = column
                dx = mu.reg_read(UC_X86_REG_DX)
                self.cursor = (dx >> 8, dx & 0xFF)
            elif ah == 0x0E:                    # teletype (not rendered to VRAM)
                r, col = self.cursor
                if r < 25 and col < 80:
                    self.text_grid[r][col] = chr(al)
                self.cursor = (r + (col + 1) // 80, (col + 1) % 80)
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
        if port == 0x61:                        # PPI port B reads back its latch
            return self.port61
        return 0

    def _out(self, mu, port, size, value, _):
        if port == 0x43 and value == 0:         # counter latch
            self.pit_latch = 5000
        if port in (0x42, 0x61) or (port == 0x43 and value >> 6 == 2):
            self.snd_log.append((self.now(), port, value))
        if port == 0x61:
            self.port61 = value

    def _hlt(self, mu, address, size, _):
        if self.f_start is not None:
            self.busy.append((self.chunks - self.f_start) * (TICK_INSNS // 10))
            self.f_start = None
        if mu.mem_read(address, 1) == b"\xf4":
            mu.reg_write(UC_X86_REG_IP, mu.reg_read(UC_X86_REG_IP) + 1)
            mu.emu_stop()

    # --- execution --------------------------------------------------------------
    def _run(self, n):
        if self.paused:
            return
        self.chunks += 1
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

    def resume(self):
        self.paused = False

    def ticks(self, n):
        self.paused = False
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

    def w8(self, name, v):
        self.mu.mem_write(PSP * 16 + self.sym[name], bytes([v & 0xFF]))

    def w16(self, name, v):
        self.mu.mem_write(PSP * 16 + self.sym[name], (v & 0xFFFF).to_bytes(2, "little"))

    def arr8(self, name, n):
        return list(self.mu.mem_read(PSP * 16 + self.sym[name], n))

    def arr16(self, name, n):
        b = self.mu.mem_read(PSP * 16 + self.sym[name], 2 * n)
        return [int.from_bytes(b[2 * i:2 * i + 2], "little", signed=True) for i in range(n)]

    def traffic(self, on):
        """Debug switch ai_off: 0 = traffic, 1 = pools cleared, no spawns
        (applied by the next AI steps)."""
        self.sync()
        self.w8("ai_off", 0 if on else 1)
        self.ticks(10)

    def pools(self):
        """Cars, pedestrians and particles as dicts (pool state)."""
        s, n = self.sym, (self.sym["NCAR"], self.sym["NPED"], self.sym["NPART"])
        car = dict(on=self.arr8("car_on", n[0]), type=self.arr8("car_type", n[0]),
                   dir=self.arr8("car_dir", n[0]), stun=self.arr8("car_stun", n[0]),
                   off=[v - 256 if v > 127 else v for v in self.arr8("car_off", n[0])],
                   x=self.arr16("car_x", n[0]), y=self.arr16("car_y", n[0]),
                   box=list(zip(*(self.arr16(k, n[0]) for k in
                                  ("car_bx0", "car_bx1", "car_by0", "car_by1")))))
        ped = dict(on=self.arr8("ped_on", n[1]), anim=self.arr8("ped_anim", n[1]),
                   x=self.arr16("ped_x", n[1]), y=self.arr16("ped_y", n[1]))
        part = dict(life=self.arr8("part_life", n[2]), kind=self.arr8("part_kind", n[2]),
                    x=self.arr16("part_x", n[2]), y=self.arr16("part_y", n[2]))
        return car, ped, part

    def s16(self, name):
        v = self.r16(name)
        return v - 0x10000 if v & 0x8000 else v

    def ov_slot(self, k):
        """(ptr, wb, h, x, y) of overlay slot k."""
        s = self.sym
        base = PSP * 16 + s["ov_slots"] + k * s["OV_SIZE"]
        rd = lambda f, n: int.from_bytes(self.mu.mem_read(base + s[f] - s["ov_ptr"], n), "little")
        return rd("ov_ptr", 2), rd("ov_wb", 1), rd("ov_h", 1), rd("ov_x", 2), rd("ov_y", 2)

    def vram_line(self, y):
        return self.mu.mem_read(0xB8000 + (y & 1) * 0x2000 + (y >> 1) * 80, 80)

    def text(self, row, col, n):
        """BIOS teletype text at (row, col), n characters."""
        return "".join(self.text_grid[row][col:col + n])

    # --- sound ----------------------------------------------------------------
    def now(self):
        """The game's tick count (32 bit, incremented by its timer ISR)."""
        return self.r16("tick_hi") << 16 | self.r16("tick_lo")

    def speaker(self, t0, t1=None):
        """Sounding PIT divisor per game tick t0 .. t1 - 1 (0 = silent: gate
        or speaker bit of port 61h off), rebuilt from the port writes: the
        state after all writes of a tick (the ISR plays one step per tick)."""
        t1 = self.now() + 1 if t1 is None else t1
        div, lo, p61, out, i, log = 0, None, 0, [], 0, self.snd_log

        def apply(port, v):
            nonlocal div, lo, p61
            if port == 0x43:
                lo = None                       # control word: lo byte next
            elif port == 0x42:
                if lo is None:
                    lo = v
                else:
                    div, lo = lo | v << 8, None
            else:
                p61 = v
        while i < len(log) and log[i][0] < t0:
            apply(*log[i][1:])
            i += 1
        for t in range(t0, t1):
            while i < len(log) and log[i][0] == t:
                apply(*log[i][1:])
                i += 1
            out.append(div if p61 & 3 == 3 else 0)
        return out

    def divisors(self):
        """All divisors written to channel 2."""
        out, lo = [], None
        for _, port, v in self.snd_log:
            if port == 0x43:
                lo = None
            elif port == 0x42:
                if lo is None:
                    lo = v
                else:
                    out.append(lo | v << 8)
                    lo = None
        return out

    def sound_writes(self, since):
        """Port writes from log index since on that could make a sound:
        divisors, channel 2 control words, port 61h with bit 0 or 1 set."""
        return [e for e in self.snd_log[since:] if e[1] != 0x61 or e[2] & 3]

    def sound(self, name):
        """(priority, per-tick divisors) of a sound table in the binary."""
        a = PSP * 16 + self.sym[name]
        mem, out, i = self.mu.mem_read(a, 1024), [], 2
        while mem[i + 2]:
            div, t = int.from_bytes(mem[i:i + 2], "little"), mem[i + 2]
            out += [div] * t
            i += 4
        return mem[0], out


class Checker:
    def __init__(self, m, data):
        self.m = m
        self.tg, self.mt, self.grid = data["tile_gfx"], data["metatiles"], data["city_grid"]
        self.attr = data["tile_attr"]
        self.ink, self.mask = data["taxi_ink"], data["taxi_mask"]
        self.span, self.hit = data["taxi_span"], data["tile_hit"]
        self.spr_w, self.spr_h = m.sym["SPR_W"], m.sym["SPR_H"]
        self.spr_bytes = m.sym["SPR_BYTES"]
        self.ovl = {m.sym[k]: data[k] for k in
                    ("pax_ovl", "frame_ovl", "walk1_ovl", "walk2_ovl", "spark_ovl")}
        self.ov_seen = 0
        self.seen = {}                  # overlay image -> frames drawn
        self.anchor = m.sym["SPR_ANCHOR_X"], m.sym["SPR_ANCHOR_Y"]
        s = m.sym
        self.vp_w, self.vp_h = s["VP_W"], s["VP_H"]
        self.vp_xb, self.vp_y = s["VP_XB"], s["VP_Y"]
        self.blocks = s["MAP_BLOCKS"]
        # traffic sprites: descriptors from the binary, raw data from the
        # .inc, pre-shifted here independently of the game's code
        desc = data["ai_desc"]          # (the db lines: wb, h per sprite)
        names = [f"car{t}{d}" for t in range(s["AI_CAR_TYPES"]) for d in "eswn"] + \
            ["ped0", "ped1"] + [f"part{k}" for k in range(4)]
        self.ai = []                    # per sprite: wb, h, raw, 4 shifted frames
        for k, name in enumerate(names):
            wb, h = desc[2 * k], desc[2 * k + 1]
            raw, rb = data["ai_raw_" + name], wb - 1
            frames = []
            for sh in (0, 2, 4, 6):
                fr = []
                for y in range(h):
                    line = raw[y * 2 * rb:(y + 1) * 2 * rb]
                    mk = int.from_bytes(bytes(line[:rb]), "big") << 8 >> sh
                    ik = int.from_bytes(bytes(line[rb:]), "big") << 8 >> sh
                    mb, ib = mk.to_bytes(wb, "big"), ik.to_bytes(wb, "big")
                    fr.append([(~mb[b] & 0xFF, ib[b]) for b in range(wb)])
                frames.append(fr)
            self.ai.append((wb, h, frames))
        self.car_boxo = [v - 256 if v > 127 else v for v in data["car_boxo"]]
        self.taxi_box = data["taxi_box"]
        self.ped_spr, self.part_spr = s["AI_SPR_PED"], s["AI_SPR_PART"]
        self.traffic_seen = 0           # frames with traffic sprites in the viewport
        self.bad = {}                   # traffic rule violations: name -> count
        self.prev_pools = None
        self.swerves = 0
        self.stand = {}                 # car slot -> (x, y, first tick seen there)
        self.max_on = [0, 0, 0]
        self.spawns_checked = 0
        self.blits = 0
        self.every = 1                  # --long: byte-exact check of every n-th frame only
        self.rules = True               # (and then without the frame-to-frame traffic rules)
        self.checked = 0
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
        sx = (m.r16("pos_x") - self.anchor[0]) & ~1
        return sx, m.r16("pos_y") - self.anchor[1], m.r8("spr_idx")

    def car_pixels(self):
        """(px, line, offset, bit) of every pixel of the taxi mask."""
        a = self.m.r8("spr_idx")
        rb = self.spr_w // 8
        for line in range(self.spr_h):
            for px in range(self.spr_w):
                o = (a * self.spr_h + line) * rb + px // 8
                bit = 0x80 >> (px & 7)
                if self.mask[o] & bit:
                    yield px, line, o, bit

    def expected(self):
        m = self.m
        cx, cy = m.r16("cam_x"), m.r16("cam_y")
        inv = 0xFF if m.r8("inv_mode") else 0
        wb = wb_vp = self.vp_w // 8
        rows = [[self.world_byte(cx // 8 + b, cy + r) ^ inv for b in range(wb)]
                for r in range(self.vp_h)]

        def overlay(k):
            ptr, wb, h, ox, oy = m.ov_slot(k)
            if not ptr:
                return
            ox, oy = ox // 8 - cx // 8, oy - cy
            if 0 <= ox <= wb_vp - wb and 0 <= oy <= self.vp_h - h:
                self.ov_seen += 1
                self.seen[ptr] = self.seen.get(ptr, 0) + 1
                d = self.ovl[ptr]
                for r in range(h):
                    for b in range(wb):
                        keep, ink = d[(r * wb + b) * 2:][:2]
                        bg = rows[oy + r][ox + b] ^ inv
                        rows[oy + r][ox + b] = ((bg & keep) | ink) ^ inv
        fx = m.sym["OV_FX"]
        for k in range(m.sym["OV_SLOTS"]):
            if k != fx:
                overlay(k)
        self.draw_bobs(rows, inv)
        sx, sy, a = self.taxi()
        vx, vy = sx - (cx & ~7), sy - cy
        if 0 <= vx and vx + self.spr_bytes * 8 <= self.vp_w and 0 <= vy \
                and vy + self.spr_h <= self.vp_h:
            self.taxi_seen += 1
            for px, line, o, bit in self.car_pixels():
                ink = bool(self.ink[o] & bit) != bool(inv)
                x, y = vx + px, vy + line
                b = 0x80 >> (x & 7)
                rows[y][x >> 3] = (rows[y][x >> 3] | b) if ink else (rows[y][x >> 3] & ~b)
        overlay(fx)                     # sparks above the taxi
        return rows

    def bobs(self):
        """(sprite, anchor x, anchor y) of all traffic sprites in slot order:
        cars, pedestrians, particles (from the pool state)."""
        car, ped, part = self.m.pools()
        out = []
        for i, on in enumerate(car["on"]):
            if on:
                out.append((car["type"][i] * 4 + car["dir"][i], car["x"][i], car["y"][i]))
        for i, on in enumerate(ped["on"]):
            if on:
                out.append((self.ped_spr + (ped["anim"][i] >> 2 & 1), ped["x"][i], ped["y"][i]))
        for i, life in enumerate(part["life"]):
            if life:
                f = 3 if part["kind"][i] else 0 if life >= 5 else 1 if life >= 3 else 2
                out.append((self.part_spr + f, part["x"][i], part["y"][i]))
        return out

    def draw_bobs(self, rows, inv):
        """Traffic sprites, clipped to the viewport (below the taxi)."""
        m = self.m
        cbx, cy = m.r16("cam_x") // 8, m.r16("cam_y")
        wb_vp = self.vp_w // 8
        for spr, ax, ay in self.bobs():
            wb, h, frames = self.ai[spr]
            sx = (ax - (wb - 1) * 4) & ~1
            fr = frames[(sx & 6) >> 1]
            bx, top = (sx >> 3) - cbx, ay - h // 2 - cy
            drawn = False
            for r in range(h):
                if not 0 <= top + r < self.vp_h:
                    continue
                for b in range(wb):
                    if 0 <= bx + b < wb_vp:
                        keep, ink = fr[r][b]
                        bg = rows[top + r][bx + b] ^ inv
                        rows[top + r][bx + b] = ((bg & keep) | ink) ^ inv
                        drawn = True
            self.traffic_seen += drawn

    def overlap(self):
        """True if a line of the taxi's collision shape (taxi_span) overlaps
        the solid pixels of a tile on that line (tile_hit)."""
        sx, sy, a = self.taxi()
        for line in range(self.spr_h):
            x0, x1 = self.span[(a * self.spr_h + line) * 2:][:2]
            if x0 > x1:
                continue
            y = sy + line
            for tx in range((sx + x0) // 32, (sx + x1) // 32 + 1):
                t = self.tile_index(tx, y // 16)
                if not self.attr[t] & 0x40:
                    continue
                hx0, hx1 = self.hit[(t * 16 + y % 16) * 2:][:2]
                if hx0 <= hx1 and sx + x0 <= tx * 32 + hx1 \
                        and sx + x1 >= tx * 32 + hx0:
                    return True
        return False

    def check(self):
        self.blits += 1
        if self.blits % self.every:
            return
        self.checked += 1
        self.cams.add((self.m.r16("cam_x"), self.m.r16("cam_y")))
        wb = self.vp_w // 8
        bad = 0
        for r, row in enumerate(self.expected()):
            line = self.m.vram_line(self.vp_y + r)
            bad += sum(1 for b in range(wb) if line[self.vp_xb + b] != row[b])
        if bad and os.environ.get("DBG") and not getattr(self, "dumped", 0) > 3:
            self.dumped = getattr(self, "dumped", 0) + 1
            m = self.m
            rows = [r for r, row in enumerate(self.expected())
                    if any(m.vram_line(self.vp_y + r)[self.vp_xb + b] != row[b] for b in range(wb))]
            cols = [b for b in range(wb) if any(m.vram_line(self.vp_y + r)[self.vp_xb + b] != self.expected()[r][b] for r in rows)]
            print("   MISMATCH rows", rows[0], rows[-1], "cols", cols[0], cols[-1], "state", m.r8("g_state"),
                  "cam", m.r16("cam_x"), m.r16("cam_y"), "pos", m.r16("pos_x"), m.r16("pos_y"),
                  "slots", [m.ov_slot(k) for k in range(8) if m.ov_slot(k)[0]], "blink", m.r8("g_blink"))
        self.worst = max(self.worst, bad)
        if self.overlap():
            self.overlaps += 1
        if self.rules:
            self.traffic_rules()

    def fail(self, name):
        self.bad[name] = self.bad.get(name, 0) + 1

    def taxi_aabb(self):
        sx, sy, a = self.taxi()
        x0, x1, y0, y1 = self.taxi_box[4 * a:4 * a + 4]
        return sx + x0, sx + x1, sy + y0, sy + y1

    def tile_attr(self, x, y):
        return self.attr[self.tile_index(x // 32, y // 16)]

    def box_hits_solid(self, b):
        """True if the box (x0, x1, y0, y1) overlaps the solid pixels of a tile."""
        x0, x1, y0, y1 = b
        for y in range(y0, y1 + 1):
            for tx in range(x0 // 32, x1 // 32 + 1):
                t = self.tile_index(tx, y // 16)
                if self.attr[t] & 0x40:
                    hx0, hx1 = self.hit[(t * 16 + y % 16) * 2:][:2]
                    if hx0 <= hx1 and x0 <= tx * 32 + hx1 and x1 >= tx * 32 + hx0:
                        return True
        return False

    def traffic_rules(self):
        """Per frame: cars on lanes, never on solid pixels, never overlapping
        each other or the taxi; pedestrians on plain sidewalks; new ones
        appear outside the viewport; no car stands still for long."""
        m, s = self.m, self.m.sym
        car, ped, part = m.pools()
        cx, cy = m.r16("cam_x"), m.r16("cam_y")
        vp = (cx, cx + self.vp_w - 1, cy, cy + self.vp_h - 1)
        meet = lambda a, b: a[0] <= b[1] and a[1] >= b[0] and a[2] <= b[3] and a[3] >= b[2]
        tb = self.taxi_aabb()
        tick = m.r16("tick_lo")
        cars = [i for i, on in enumerate(car["on"]) if on]
        self.max_on = [max(self.max_on[0], len(cars)), max(self.max_on[1], sum(ped["on"])),
                       max(self.max_on[2], sum(1 for v in part["life"] if v))]
        prev = self.prev_pools
        for i in cars:
            x, y, d = car["x"][i], car["y"][i], car["dir"][i]
            o = self.car_boxo[4 * (car["type"][i] * 4 + d):][:4]
            box = (x + o[0], x + o[1], y + o[2], y + o[3])
            if box != car["box"][i]:
                self.fail("car box out of date")
            off = car["off"][i]          # (swerving: off the centre by car_off)
            if off:
                self.swerves += 1
            if abs(off) > (s["SWERVE_Y"] if d in (0, 2) else s["SWERVE_X"]):
                self.fail("swerve offset too large")
            if (y - off - 8) % 16 if d in (0, 2) else (x - off - 16) % 32:
                self.fail("car off the lane centre line")
            for ty in range(box[2] // 16, box[3] // 16 + 1):
                for tx in range(box[0] // 32, box[1] // 32 + 1):
                    if not self.attr[self.tile_index(tx, ty)] & 0x0F:
                        self.fail("car box on a tile without lane")
            if self.box_hits_solid(box):
                self.fail("car on solid pixels")
            if meet(box, tb):
                self.fail("car overlaps the taxi")
            for j in cars:
                if j > i and meet(box, car["box"][j]):
                    self.fail("cars overlap")
            new = prev is None or not prev[0]["on"][i] or \
                abs(prev[0]["x"][i] - x) + abs(prev[0]["y"][i] - y) > 24
            if new and prev is not None:
                self.spawns_checked += 1
                if meet(box, vp):
                    self.fail("car appeared inside the viewport")
            # standing still: bounded, unless the taxi is right there or
            # keeps ramming it (the clock only runs without those)
            st = self.stand.get(i)
            near = (tb[0] - 48 <= x <= tb[1] + 48) and (tb[2] - 24 <= y <= tb[3] + 24)
            if new or not st or st[:2] != (x, y) or near or car["stun"][i]:
                self.stand[i] = (x, y, tick)
            elif (tick - st[2]) & 0xFFFF > (s["WAIT_KILL"] + 30) * 8:
                self.fail("car stuck")
                self.stand[i] = (x, y, tick)
        for i in [i for i in self.stand if i not in cars]:
            del self.stand[i]
        for i, on in enumerate(ped["on"]):
            if not on:
                continue
            x, y = ped["x"][i], ped["y"][i]
            if self.tile_attr(x, y) & 0xF0 != 0x20:
                self.fail("pedestrian off the sidewalk")
            new = prev is None or not prev[1]["on"][i] or \
                abs(prev[1]["x"][i] - x) + abs(prev[1]["y"][i] - y) > 24
            if new and prev is not None:
                self.spawns_checked += 1
                if meet((x - 5, x + 5, y - 6, y + 6), vp):
                    self.fail("pedestrian appeared inside the viewport")
        self.prev_pools = (car, ped, part)


def code_bytes(m):
    return bytes(m.mu.mem_read(PSP * 16 + 0x100, m.sym["code_end"] - 0x100))


def boot(m, limit=3000):
    """Startup (unpacking, pre-shifting, highscores) until the title screen
    waits for a key."""
    for _ in range(limit):
        if m.menu_ticks or m.exited:
            break
        m.tick()
    if not m.menu_ticks:
        raise RuntimeError("no title screen")
    m.ticks(4)


def start_shift(m, key="enter"):
    """Title screen -> Enter (or Space) -> runs until the first frame of
    the shift."""
    n = len(m.frames)
    for _ in range(6):                   # (the title ignores keys for a moment)
        m.tap(key)
        for _ in range(100):
            m.tick()
            if len(m.frames) > n:
                return
    raise RuntimeError("shift did not start")


def leave(m, limit=40):
    """ESC until the program has exited: shift -> evaluation -> title ->
    DOS (each screen ignores keys for a moment, so ESC is repeated)."""
    for _ in range(limit):
        if m.exited:
            return True
        m.tap("esc")
        m.ticks(30)
    return m.exited


def minimap_ok(m, data):
    """VRAM minimap (frame, map, opaque markers at their recorded places)."""
    s = m.sym
    xb, wb, y0 = s["MM_XB"], s["MM_WB"], s["MM_Y"]
    ox, oy = m.r16("mm_ox"), m.r16("mm_oy")
    want = {}
    for line in range(-2, s["MM_H"] + 2):
        if line in (-2, s["MM_H"] + 1):
            row = [0x0F] + [0xFF] * wb + [0xF0]
        elif line in (-1, s["MM_H"]):
            row = [0x0C] + [0] * wb + [0x30]
        else:
            bits = [data["minimap"][(oy + line // 4) * 8 + x // 8] >> (7 - x % 8) & 1
                    for x in range(ox, ox + wb)]
            row = [0x0C] + [0xFF * v for v in bits] + [0x30]
        want[line] = row
    for rec, mask, shape in (
            ("mk_dest", 0xFFFF, [0, 16380, 12300, 13260, 13260, 13260, 12300, 16380, 0]),
            ("mk_taxi", 0xFF00, [0, 0, 15360, 15360, 15360, 0, 0])):
        b = m.mu.mem_read(PSP * 16 + s[rec], 6)
        if b[0]:
            x, y = int.from_bytes(b[2:4], "little"), int.from_bytes(b[4:6], "little")
            for k, ink in enumerate(shape):
                keep, ink = ~(mask >> (x & 7)), ink >> (x & 7)
                row, i = want[y + k], 1 + x // 8
                row[i] = row[i] & (keep >> 8) & 0xFF | ink >> 8
                row[i + 1] = row[i + 1] & keep & 0xFF | ink & 0xFF
    return all(list(m.vram_line(y0 + line)[xb - 1:xb + wb + 1]) == row
               for line, row in want.items())


def find(trace, seq, start=0):
    """Index of the first complete occurrence of seq in trace (-1: none)."""
    n = len(seq)
    for i in range(start, len(trace) - n + 1):
        if trace[i:i + n] == seq:
            return i
    return -1


def heard(m, t0, name):
    """True if the sound table name played completely since tick t0."""
    return find(m.speaker(t0), m.sound(name)[1]) >= 0


def from_first(trace):
    """The trace from its first sounding tick on ([] if silent)."""
    return next((trace[i:] for i, d in enumerate(trace) if d), [])


def interrupted(trace, first, second):
    """-> k if trace (from its first sounding tick) is first[:k] + second,
    0 < k < len(first), then silence (second cut into first), else None."""
    if not trace or trace[-1]:
        return None                      # (still sounding)
    end = max(i for i, d in enumerate(trace) if d) + 1
    k = end - len(second)
    if 0 < k < len(first) and trace[:k] == first[:k] and trace[k:end] == second:
        return k
    return None


def exit_sound_ok(m):
    """After ESC: speaker off, channel 2 left in the BIOS beep setup (mode 3,
    divisor 0533h, both bytes written)."""
    tail = [(p, v) for _, p, v in m.snd_log[-3:]]
    return not m.port61 & 3 and tail == [(0x43, 0xB6), (0x42, 0x33), (0x42, 0x05)]


def freqs_ok(m):
    """All divisors written to channel 2 sound within 3200..4500 Hz (except
    the BIOS beep divisor 0533h, restored at exit with the gate closed)."""
    bios = m.sym["SND_BIOS_DIV"]
    return all(3200 <= PIT_HZ / d <= 4500 for d in m.divisors() if d != bios)


def game_state(m):
    """Everything the simulation advances: taxi, game, timers, traffic."""
    words = ("pos_x", "pos_xf", "pos_y", "pos_yf", "vx", "vy", "v_fwd", "v_lat", "cam_x",
             "cam_y", "g_timer", "sec_acc", "time_left", "fare", "bonus", "account", "rides",
             "lfsr", "crash_cool", "fx_timer", "car_spawns", "ped_spawns", "crashes")
    return tuple(m.r16(k) for k in words) + tuple(m.r8(k) for k in (
        "theta", "g_state", "patience", "ai_phase")) + tuple(map(str, m.pools()))


def pause_check(m, c, data, fails, label, drive):
    """P (while driving if drive) with a sound playing: the game state stays
    frozen (taxi, timers, countdown, traffic), the speaker goes off at once
    and stays silent (H is ignored), the status line shows PAUSE and the
    frames are still drawn byte-exact (also when I inverts the LCD meanwhile);
    P again resumes without a time jump (no physics burst or game dt for the
    paused ticks) and restores the status line."""
    if drive:
        m.press("up")                    # held through the pause
    m.tap("h")                           # horn plays (one key event per tick, then
    m.ticks(15)                          # up to a frame until it is read)
    if not m.speaker(m.now())[-1]:
        fails.append(f"{label}: horn not playing before the pause")
    msg = m.r16("msg_ptr")
    m.tap("p")
    m.ticks(12)
    t0, n0, blits0, before = m.now(), len(m.snd_log), c.blits, game_state(m)
    fp = len(m.frames)                   # frames started from here on are paused
    m.tap("h")                           # (no horn while paused)
    m.ticks(80)
    m.tap("i")                           # still drawn: inverted and back
    m.ticks(80)
    m.tap("i")
    m.ticks(80)
    after = game_state(m)
    off = not any(m.speaker(t0 - 2)) and not m.sound_writes(n0) and not m.r8("snd_on")
    shown = hud_text(m, data, 10, 60, "PAUSE - P: WEITER".ljust(20))
    print(f"  {label}: paused {m.now() - t0} ticks, frozen {before == after}, "
          f"silent {off}, frames drawn {c.blits - blits0}")
    if not m.r8("paused") or before != after:
        fails.append(f"{label}: game state not frozen")
    if not off or m.port61 & 3:
        fails.append(f"{label}: speaker not off while paused")
    if not shown or c.blits - blits0 < 20:
        fails.append(f"{label}: PAUSE not shown / no frames drawn")
    steps = sum(f[0] for f in m.frames[fp:])
    clock = m.r16("time_left") * 120 - m.r16("sec_acc")
    m.tap("p")
    f0 = len(m.frames)
    m.ticks(40)
    m.sync()
    # first frames after the resume: physics steps and game dt as usual
    # (2-3 steps, 8-12 ticks per frame), no burst for the paused time
    burst = max(m.frames[f0:])
    ran = clock - (m.r16("time_left") * 120 - m.r16("sec_acc"))
    print(f"  {label}: physics steps while paused {steps}; after the resume max "
          f"{burst[0]} steps / frame, max game dt {max(f[1] for f in m.frames[f0:])} ticks, "
          f"countdown ran {ran} ticks")
    if m.r8("paused") or steps or burst[0] > 3 or max(f[1] for f in m.frames[f0:]) > 16 \
            or m.r16("msg_ptr") != msg or (m.r16("time_left") and not 0 < ran <= 60):
        fails.append(f"{label}: resume with a time jump ({burst}, countdown {ran})")
    text = bytes(m.mu.mem_read(PSP * 16 + msg, 20)).decode()
    if not hud_text(m, data, 10, 60, text):
        fails.append(f"{label}: status line not restored after the pause")
    if drive:
        m.release("up")
        m.ticks(4)


def screenshot(m, path):
    from PIL import Image
    img = Image.new("1", (640, 200))
    px = img.load()
    for y in range(200):
        line = m.vram_line(y)
        for x in range(640):
            px[x, y] = 0 if line[x >> 3] & (0x80 >> (x & 7)) else 1   # ink = dark
    img.resize((1280, 480), Image.NEAREST).save(path)


def hud_text(m, data, row, col, text):
    """True if VRAM shows text in the game font at the 8x8 cell (row, col)."""
    f = data["font8"]
    for i, ch in enumerate(text):
        g = f[(ord(ch) - 32) * 8:][:8]
        for j in range(8):
            if m.vram_line(row * 8 + j)[col + i] != g[j]:
                return False
    return True


def rides(m, c, data, fails, shots, name, n=5):
    """Plays n fares in a row: stop next to the waiting passenger, wait for
    boarding, stop at the destination, check payout and HUD; then checks
    the HUD arrow in all 16 directions. Then crash penalties, patience and
    the passenger bailing out (crash_rides)."""
    s = m.sym
    m.traffic(False)                     # teleports all over the city: no traffic

    def w16(var, v):
        m.mu.mem_write(PSP * 16 + s[var], (v & 0xFFFF).to_bytes(2, "little"))

    def place(x, y):
        if not m.paused:
            m.sync()
        for var, v in (("pos_x", x), ("pos_xf", 0), ("pos_y", y), ("pos_yf", 0),
                       ("vx", 0), ("vy", 0), ("v_fwd", 0), ("v_lat", 0)):
            w16(var, v)
        m.mu.mem_write(PSP * 16 + s["theta"], b"\0")
        m.mu.mem_write(PSP * 16 + s["spr_idx"], b"\0")

    def stop_near(x, y):
        """Puts the taxi on the road next to the point (x, y), not touching
        obstacles."""
        for dy in (16, -16):
            for dx in (0, 8, -8, 16, -16):
                place(x + dx, y + dy)
                t = c.tile_index((x + dx) // 32, (y + dy) // 16)
                if c.attr[t] & 0x10 and not c.overlap():
                    return True
        return False

    def status(label):
        print(f"  {label:24s} state={m.r8('g_state')} account={m.r16('account'):5d} "
              f"rides={m.r16('rides')} fare={m.r16('fare'):3d} time={m.r16('time_left'):3d} "
              f"mismatch={c.worst}")
        if c.worst:
            fails.append(f"{label}: viewport mismatch")
        c.worst = 0

    def check_arrows():
        """IN_TAXI: arrow in 16 directions, each at the centre and +-8 deg."""
        arrows = data["arrow_gfx"]
        ax, ay = s["ARW_XB"], s["ARW_Y"]
        tx, ty = m.r16("tgt_x"), m.r16("tgt_y")
        bad = []
        for d in range(16):
            for off in (-8, 0, 8):
                m.sync()
                a = math.radians(d * 22.5 + off)
                w16("tgt_x", m.r16("pos_x") + round(1500 * math.cos(a)))
                w16("tgt_y", m.r16("pos_y") + round(1500 * math.sin(a) / 2.5))
                m.ticks(10)
                if m.r8("arrow_dir") != d:
                    bad.append((d, off, m.r8("arrow_dir")))
            g = arrows[d * 144:(d + 1) * 144]
            if any(m.vram_line(ay + y)[ax + b] != g[y * 6 + b]
                   for y in range(24) for b in range(6)):
                bad.append((d, "vram"))
        if bad:
            fails.append(f"arrow wrong: {bad}")
        m.sync()
        w16("tgt_x", tx)
        w16("tgt_y", ty)
        m.ticks(10)

    def no_arrow():
        ax, ay = s["ARW_XB"], s["ARW_Y"]
        return m.r8("arrow_dir") == 16 and \
            not any(m.vram_line(ay + y)[ax + b] for y in range(24) for b in range(6))

    def waiting():
        """Set of pickup spots with a waiting passenger."""
        busy = m.mu.mem_read(PSP * 16 + s["spot_busy"], s["NUM_PICKUP"])
        out = {i for i, v in enumerate(busy) if v}
        if len(out) != s["NUM_WAIT"]:
            fails.append(f"{len(out)} waiting passengers, expected {s['NUM_WAIT']}")
        return out

    def pax_pos(k):
        """World point of some waiting passenger (a different one per k)."""
        spots = sorted(waiting())
        i = spots[(k * 97 + 13) % len(spots)]
        return tuple(int.from_bytes(m.mu.mem_read(PSP * 16 + s["pickup_pos"] + i * 4 + o, 2),
                                    "little") for o in (0, 2))

    # waiting passengers blink (2-4 Hz: toggle every 16 ticks); park the taxi
    # next to one so at least one is on screen
    stop_near(*pax_pos(0))
    w16("vx", 0x300)                     # (too fast to board)
    phases, most = set(), 0
    for _ in range(40):
        m.ticks(2)
        vis = sum(1 for k in range(1, s["OV_SLOTS"]) if m.ov_slot(k)[0] == s["pax_ovl"])
        phases.add(vis > 0)
        most = max(most, vis)
    if phases != {False, True}:
        fails.append(f"waiting passengers do not blink ({phases})")
    print(f"  waiting passengers on screen (max): {most}")

    names = s["dest_name"]
    for k in range(n):
        if m.r8("g_state") != 0:
            fails.append(f"ride {k}: no waiting passenger")
            break
        px, py = pax_pos(k)
        if not no_arrow():
            fails.append(f"ride {k}: arrow shown while looking for passengers")
        before = waiting()
        if k == 0:                       # too fast: no boarding
            stop_near(px, py)
            w16("vx", 0x300)
            m.ticks(6)
            if m.r8("g_state") != 0:
                fails.append("boarded while driving fast")
        t_board = m.now()
        if not stop_near(px, py):
            fails.append(f"ride {k}: no free road next to the passenger at ({px},{py})")
            break
        m.ticks(24)                      # (visible list is from the last frame)
        if m.r8("g_state") != 1 or (m.r16("tgt_x"), m.r16("tgt_y")) != (px, py):
            fails.append(f"ride {k}: no boarding (state {m.r8('g_state')}, pax {(px, py)}, "
                         f"taxi {(m.r16('pos_x'), m.r16('pos_y'))}, cam {(m.r16('cam_x'), m.r16('cam_y'))}, "
                         f"visible {m.r16('vis_n')} list {m.r8('vis_list')} idx0 {list(m.mu.mem_read(PSP*16+s['wait_idx'],4))} "
                         f"v {m.s16('vx')},{m.s16('vy')})")
            break
        m.ticks(80)
        if not heard(m, t_board, "snd_board"):
            fails.append(f"ride {k}: no boarding sound")
        fare, t = m.r16("fare"), m.r16("time_left")
        dx, dy = m.r16("tgt_x"), m.r16("tgt_y")
        idx = (m.r16("name_ptr") - names) // 20
        name_s = bytes(m.mu.mem_read(PSP * 16 + m.r16("name_ptr"), 20)).decode()
        status(f"ride {k} to {name_s.strip()}")
        if m.r8("g_state") != 2 or not 0 <= idx < 32 or fare < 3 or t < 10:
            fails.append(f"ride {k}: bad trip (state {m.r8('g_state')}, fare {fare}, time {t})")
            break
        if not hud_text(m, data, 6, 60, name_s) or not hud_text(m, data, 2, 72, str(fare).rjust(5)):
            fails.append(f"ride {k}: destination / fare not shown in the HUD")
        after = waiting()
        if len(before ^ after) != 2:
            fails.append(f"ride {k}: boarded passenger not replaced ({before} -> {after})")
        if k == 0:
            check_arrows()
            pause_check(m, c, data, fails, "pause in a ride", False)
        if (dx, dy) == (px, py) or abs(dx - px) + abs(dy - py) * 2.5 < s["DEST_MIN"] - 60:
            fails.append(f"ride {k}: destination too close")
        if shots and k == 0:
            m.ticks(16)
            screenshot(m, os.path.join(shots, f"{name}_ride.png"))
        acc, t_pay = m.r16("account"), m.now()
        if not stop_near(dx, dy):
            fails.append(f"ride {k}: no free road next to the destination ({dx},{dy})")
            break
        m.ticks(12)
        bonus = m.r16("bonus")
        if m.r8("g_state") != 3 or m.r16("account") != acc + fare + bonus or bonus > t \
                or m.r16("rides") != k + 1:
            fails.append(f"ride {k}: no payout (state {m.r8('g_state')}, account "
                         f"{acc} -> {m.r16('account')}, fare {fare}, bonus {bonus})")
            break
        m.ticks(140)
        if not hud_text(m, data, 1, 72, str(m.r16("account")).rjust(5)):
            fails.append(f"ride {k}: account not shown in the HUD")
        if not heard(m, t_pay, "snd_pay"):
            fails.append(f"ride {k}: no payout sound")
    status("rides done")

    def bar_ok(p):
        """Patience bar in VRAM: 2 px frame, 2 px gap, p px fill (pixels
        532..639 on 6 lines from PAT_Y)."""
        xb, wb, y0 = s["PAT_XB"], s["PAT_WB"], s["PAT_Y"]
        fill = {532, 533, 638, 639} | set(range(536, 536 + p))
        for line in range(6):
            on = set(range(532, 640)) if line in (0, 5) else fill
            want = [sum(0x80 >> i for i in range(8) if (xb + b) * 8 + i in on)
                    for b in range(wb)]
            if list(m.vram_line(y0 + line)[xb:xb + wb]) != want:
                return False
        return True

    def msg_ok(text):
        return hud_text(m, data, 10, 60, text.ljust(20))

    def cut(f):
        return max(1, (f >> 3) + (f >> 4)) if f else 0

    def crash_rides():
        """Light crash (fare -19 %, patience -12), cooldown, heavy crash
        (also tip halved, patience -25, sparks above the taxi), patience
        bar, bail-out at patience 0 and on timeout (message, $0, passenger
        runs off, back to searching)."""
        st = {k: s[k] for k in ("ST_WAVING", "ST_IN_TAXI", "ST_BAIL_OUT")}
        spark, walks = s["spark_ovl"], (s["walk1_ovl"], s["walk2_ovl"])
        # bridge south of the start: the east railing is the wall
        wall = next(x for x in range(3880, 3960) if (place(x, 2432), c.overlap())[1]) - 1

        def board(k):
            px, py = pax_pos(k)
            if not stop_near(px, py):
                return False
            m.ticks(24 + 80)
            return m.r8("g_state") == st["ST_IN_TAXI"]

        def crash(v):
            """Drive east into the railing at speed v (8.8 px per step)."""
            place(wall - 2, 2432)
            w16("vx", v)
            crashes = m.r16("crashes")
            m.ticks(12)
            m.sync()                     # stand still after the bounce
            w16("vx", 0)
            w16("vy", 0)
            if m.r16("crashes") == crashes:
                fails.append(f"crash at {v:#x} not registered")

        if not board(5):
            fails.append(f"crash ride: no boarding (state {m.r8('g_state')})")
            return
        m.ticks(8)
        if m.r8("patience") != 100 or not bar_ok(100):
            fails.append(f"boarding: patience {m.r8('patience')} / bar not full")

        # light crash: fare -19 %, patience -12, message
        f0, acc, rides0 = m.r16("fare"), m.r16("account"), m.r16("rides")
        t_snd = m.now()
        crash(0x300)
        m.ticks(8)
        if not heard(m, t_snd, "snd_thud"):
            fails.append("light crash: no thud")
        f1 = m.r16("fare")
        print(f"  light crash: fare {f0} -> {f1}, patience {m.r8('patience')}, "
              f"tip shift {m.r8('tip_shift')}")
        if f1 != f0 - cut(f0) or m.r8("patience") != 88 or m.r8("tip_shift") != 0:
            fails.append(f"light crash: fare {f0} -> {f1}, patience {m.r8('patience')}, "
                         f"tip shift {m.r8('tip_shift')}")
        if not msg_ok(f"AUA! PREIS -${cut(f0)}") or not bar_ok(88) \
                or not hud_text(m, data, 2, 72, str(f1).rjust(5)):
            fails.append("light crash: message / fare / patience bar not shown")

        # within the cooldown (0.5 s) another bump costs nothing
        crash(0x300)
        m.ticks(8)
        if m.r16("fare") != f1 or m.r8("patience") != 88:
            fails.append(f"cooldown: penalty applied twice (fare {m.r16('fare')}, "
                         f"patience {m.r8('patience')})")

        # heavy crash: fare cut, tip halved, patience -25, sparks
        m.ticks(70)
        seen = c.seen.get(spark, 0)
        t_snd = m.now()
        place(wall - 2, 2432)
        w16("vx", 0x700)
        m.resume()
        for _ in range(16):
            m.tick()
            if c.seen.get(spark, 0) > seen:
                break
        if shots:
            screenshot(m, os.path.join(shots, f"{name}_sparks.png"))
        m.ticks(12)
        m.sync()
        w16("vx", 0)
        w16("vy", 0)
        m.ticks(8)
        f2 = m.r16("fare")
        print(f"  heavy crash: fare {f1} -> {f2}, patience {m.r8('patience')}, "
              f"tip shift {m.r8('tip_shift')}, bonus {m.r16('bonus')} of "
              f"{m.r16('time_left')} s, spark frames {c.seen.get(spark, 0) - seen}")
        if f2 != f1 - cut(f1) or m.r8("patience") != 63 or m.r8("tip_shift") != 1 \
                or m.r16("bonus") != m.r16("time_left") >> 1:
            fails.append(f"heavy crash: fare {f1} -> {f2}, patience {m.r8('patience')}, "
                         f"tip shift {m.r8('tip_shift')}, bonus {m.r16('bonus')}")
        if not msg_ok(f"CRASH! -${cut(f1)} BONUS/2") or not bar_ok(63):
            fails.append("heavy crash: message / patience bar not shown")
        if not 2 <= c.seen.get(spark, 0) - seen <= 6:
            fails.append(f"heavy crash: sparks shown in {c.seen.get(spark, 0) - seen} frames")
        status("crashes")
        m.ticks(16)
        if m.ov_slot(s["OV_FX"])[0]:
            fails.append("sparks do not vanish")
        if not heard(m, t_snd, "snd_crash"):
            fails.append("heavy crash: no crash sound")

        m.w8("patience", s["PAT_HEAVY"])     # (test hook: the last straw)
        # second heavy crash: patience 0 -> the passenger gets out unpaid
        # (inverted LCD polarity: sparks and runner inverted, too)
        m.tap("i")
        m.ticks(70)
        t_snd = m.now()
        crash(0x700)
        if m.r8("g_state") != st["ST_BAIL_OUT"] or m.r16("fare") or m.r16("bonus") \
                or m.r16("account") != acc or m.r16("rides") != rides0:
            fails.append(f"patience 0: no bail-out (state {m.r8('g_state')}, fare "
                         f"{m.r16('fare')}, account {acc} -> {m.r16('account')})")
        m.ticks(8)
        if not msg_ok("MIR REICHT'S! $0") or not bar_ok(0) \
                or not hud_text(m, data, 2, 72, "    0"):
            fails.append("patience 0: message / $0 / empty bar not shown")

        def runs_off(label):
            """The passenger runs off in slot 0, then the search goes on."""
            bx, by = m.r16("bail_x"), m.r16("bail_y")
            walk0 = sum(c.seen.get(w, 0) for w in walks)
            dist, imgs = [], set()
            for i in range(30):
                ptr, wb, h, ox, oy = m.ov_slot(0)
                if m.r8("g_state") != st["ST_BAIL_OUT"]:
                    break
                imgs.add(ptr)
                dist.append(abs(ox + 8 - bx) + abs(oy + 8 - by) * 2.5)
                if shots and i == 6:
                    screenshot(m, os.path.join(shots, f"{name}_{label}.png"))
                m.ticks(8)
            frames = sum(c.seen.get(w, 0) for w in walks) - walk0
            print(f"  {label}: {len(dist)} frames, distance {dist[0]:.0f} -> "
                  f"{dist[-1]:.0f}, walking frames drawn {frames}")
            if imgs != set(walks) or dist != sorted(dist) or dist[-1] < dist[0] + 40 \
                    or not frames:
                fails.append(f"{label}: passenger does not run off ({imgs}, {dist})")
            m.ticks(16)
            if m.r8("g_state") != st["ST_WAVING"] or m.ov_slot(0)[0] or not no_arrow():
                fails.append(f"{label}: not back to searching (state {m.r8('g_state')})")
            waiting()

        runs_off("bail patience")
        m.tap("i")
        if not heard(m, t_snd, "snd_bail"):
            fails.append("bail-out (patience): no sad sound")

        # time is up -> the passenger gets out unpaid
        if not board(7):
            fails.append(f"timeout ride: no boarding (state {m.r8('g_state')})")
            return
        m.sync()
        w16("time_left", 6)
        t, t_snd = 0, m.now()
        while m.r8("g_state") == st["ST_IN_TAXI"] and t < 900:
            m.ticks(4)
            t += 4
        m.ticks(8)
        print(f"  timeout after {t} ticks: state {m.r8('g_state')}, fare {m.r16('fare')}")
        if m.r8("g_state") != st["ST_BAIL_OUT"] or not 600 <= t <= 732 or m.r16("fare") \
                or m.r16("account") != acc or not msg_ok("ZU SP[T! $0, TSCH]SS"):
            fails.append(f"timeout: no bail-out (state {m.r8('g_state')}, after {t} ticks)")
        runs_off("bail timeout")
        # countdown: a beep at 5, 4, 3, 2 and 1 s left, then the bail-out sound
        tr, warn = m.speaker(t_snd), m.sound("snd_warn")[1]
        beeps, i = [], find(tr, warn)
        while i >= 0:
            beeps.append(i)
            i = find(tr, warn, i + len(warn))
        gaps = [b - a for a, b in zip(beeps, beeps[1:])]
        bail = find(tr, m.sound("snd_bail")[1])
        print(f"  countdown beeps at ticks {beeps}, bail-out sound at {bail}")
        if len(beeps) != 5 or not all(112 <= g <= 128 for g in gaps) \
                or not 112 <= bail - beeps[-1] <= 128:
            fails.append(f"countdown: beeps {beeps}, bail-out sound at {bail}")
        status("bail-outs done")

        # R throws the passenger out: unpaid, only while one is aboard (not
        # latched while searching / paused); the trip lengths vary, fare and
        # time follow the distance
        dists = []
        for k in range(32):
            if k == 0:
                m.tap("r")               # (nobody aboard)
                m.ticks(16)
                if m.r8("g_state") != st["ST_WAVING"]:
                    fails.append("R without a passenger does something")
            if not board(k):
                fails.append(f"kick-out {k}: no boarding (state {m.r8('g_state')})")
                return
            f, n = m.r16("fare"), m.r16("bailouts")
            # (distance from the taxi, which has not moved since boarding)
            a = abs(m.r16("tgt_x") - m.r16("pos_x"))
            b = abs(m.r16("tgt_y") - m.r16("pos_y"))
            b = 2 * b + b // 2
            d = max(a, b) + 3 * min(a, b) // 8
            dists.append(d)
            want = "KURZE FAHRT!" if d < s["TRIP_SHORT"] else \
                "LANGE FAHRT!" if d >= s["TRIP_LONG"] else "BITTE ZUM ZIEL!"
            m.ticks(8)
            if d < s["DEST_MIN"] or f != 3 + (d >> 7) or not msg_ok(want):
                fails.append(f"trip {k}: distance {d}, fare {f}, message {want!r} expected")
            if k == 0:
                m.tap("p")
                m.ticks(16)
                m.tap("r")
                m.ticks(16)
                m.tap("p")
                m.ticks(24)
                if m.r8("g_state") != st["ST_IN_TAXI"]:
                    fails.append("R while paused threw the passenger out")
            t_snd = m.now()
            m.tap("r")
            m.ticks(16)
            if m.r8("g_state") != st["ST_BAIL_OUT"] or m.r16("fare") or m.r16("bonus") \
                    or m.r16("account") != acc or m.r16("rides") != rides0 \
                    or m.r16("bailouts") != n + 1 or not msg_ok("RAUS HIER! KEIN GELD"):
                fails.append(f"kick-out {k}: not unpaid (state {m.r8('g_state')})")
            if k == 0:
                runs_off("kick-out")
                if not heard(m, t_snd, "snd_bail"):
                    fails.append("kick-out: no sound")
            else:
                m.ticks(200)
        print(f"  trip lengths: {sorted(dists)}")
        if not any(d < s["TRIP_SHORT"] for d in dists) or \
                not any(d >= s["TRIP_LONG"] for d in dists) or \
                not any(s["TRIP_SHORT"] <= d < s["TRIP_LONG"] for d in dists):
            fails.append(f"trip lengths do not vary: {sorted(dists)}")
        status("kick-outs done")

        # ram an AI car with a passenger aboard: the taxi bounces like off
        # a wall (light crash penalty), the car stands for a while
        if not board(9):
            fails.append(f"ram ride: no boarding (state {m.r8('g_state')})")
            return
        f0 = m.r16("fare")
        m.sync()
        m.w8("ai_off", 0)
        place(4016, 1960)                # eastbound lane east of the start
        w16("vx", 0x400)                 # (about 60 % top speed)
        k, tile = 0, (122 << 8) | 128
        cx, cy = 128 * 32 + 16, 1960
        o = c.car_boxo[0:4]              # sedan heading east
        for var, v in (("car_on", 1), ("car_type", 0), ("car_dir", 0), ("car_left", 0),
                       ("car_frac", 0), ("car_stun", 200), ("car_wait", 0)):
            m.mu.mem_write(PSP * 16 + s[var] + k, bytes([v]))
        for var, v in (("car_x", cx), ("car_y", cy), ("car_t", tile), ("car_n", tile),
                       ("car_bx0", cx + o[0]), ("car_bx1", cx + o[1]),
                       ("car_by0", cy + o[2]), ("car_by1", cy + o[3])):
            m.mu.mem_write(PSP * 16 + s[var] + 2 * k, (v & 0xFFFF).to_bytes(2, "little"))
        c.prev_pools = None              # (placed by hand, not spawned)
        crashes, t_snd = m.r16("crashes"), m.now()
        m.press("up")
        m.resume()
        for t in range(120):
            m.tick()
            if m.r16("crashes") != crashes:
                break
        m.release("up")
        m.ticks(16)
        stun = m.r8("car_stun")
        print(f"  ram AI car: after {t} ticks fare {f0} -> {m.r16('fare')}, patience "
              f"{m.r8('patience')}, car stun {stun}, car x {m.r16('car_x')}")
        if m.r16("crashes") == crashes or m.r16("fare") != f0 - cut(f0) \
                or m.r8("patience") != 88 or not 0 < stun < s["STUN_STEPS"] \
                or m.r16("car_x") != cx or m.r16("pos_x") >= cx:
            fails.append("ramming an AI car: no crash penalty / car not stopped")
        if not msg_ok(f"AUA! PREIS -${cut(f0)}"):
            fails.append("ramming an AI car: message not shown")
        if not heard(m, t_snd, "snd_thud"):
            fails.append("ramming an AI car: no thud")
        if shots:
            screenshot(m, os.path.join(shots, f"{name}_ram.png"))
        # head-on: the taxi in front holds the stun; after it has left the car
        # still stands for STUN_STEPS
        m.sync()
        w16("pos_x", cx + 52)
        w16("pos_y", cy)
        for var in ("vx", "vy", "v_fwd", "v_lat"):
            w16(var, 0)
        m.w8("car_stun", 1)
        c.prev_pools = None
        m.ticks(8 * (s["STUN_STEPS"] * 2 + 10))
        held = m.r8("car_stun"), m.r16("car_x")
        m.sync()
        w16("pos_x", cx - 80)
        m.ticks(8 * (s["STUN_STEPS"] - 4))
        mid = m.r8("car_stun"), m.r16("car_x")
        # (by now out of the stun)
        m.ticks(8 * 10)
        end = m.r8("car_stun"), m.r16("car_x")
        print(f"  head-on: stun / x held {held}, left {mid}, after the timeout {end}")
        if held[0] < s["STUN_STEPS"] - 1 or held[1] > cx + 26 or not mid[0] or mid[1] != held[1] \
                or end[0] or end[1] <= cx:
            fails.append("rammed car: timeout does not start when the taxi has left")
        m.traffic(False)
        status("ram done")

    crash_rides()


def traffic_scenario(code, sym, data, shots):
    """Living city: a long random drive with AI cars, pedestrians and
    particles. Every frame is compared byte for byte (traffic included, also
    inverted) and checked by Checker.traffic_rules (lanes, solid pixels,
    overlaps, spawns outside the viewport, no car stuck); pool limits,
    spawn / despawn statistics, the minimap and its taxi marker."""
    m = Machine(code, sym, "")
    c = Checker(m, data)
    s, fails = sym, []
    print("[traffic]")
    boot(m)
    start_shift(m)
    m.ticks(240)                         # standing: traffic comes in from the edges
    car, ped, _ = m.pools()
    print(f"  after 2 s standing: {sum(car['on'])} cars, {sum(ped['on'])} pedestrians")
    if not sum(car["on"]) or not sum(ped["on"]):
        fails.append("no traffic after 2 s")
    m.sync()
    if not minimap_ok(m, data):
        fails.append("minimap / markers not drawn")
    rng = random.Random("traffic")
    combos = [("up",)] * 4 + [("up", "left"), ("up", "right"), ("up", "left", "ctrl"),
                              ("up", "right", "ctrl"), ("down",), ()]
    marks, blink, mm_bad, t0 = set(), set(), 0, m.r16("tick_lo")
    seen0 = c.traffic_seen
    for i in range(220):
        keys = rng.choice(combos)
        m.press(*keys)
        m.ticks(rng.randint(10, 60))
        m.release(*keys)
        if i % 3 == 1:
            m.tap("h")                   # cars nearby swerve
        if i in (60, 140):
            m.tap("i")                   # inverted LCD (traffic sprites too)
        if i in (100, 180):
            m.tap("i")
        if i == 120:
            pause_check(m, c, data, fails, "pause in traffic", True)
        if i % 20 == 5:
            m.sync()
            blink.add(m.r8("mk_taxi"))
            mm_bad += not minimap_ok(m, data)
        if shots and i == 30:
            screenshot(m, os.path.join(shots, "traffic.png"))
    m.ticks(8)
    ticks = (m.r16("tick_lo") - t0) & 0xFFFF

    def marker():
        """Taxi marker (x, line) once it is drawn (it blinks)."""
        for _ in range(8):
            m.sync()
            if m.r8("mk_taxi"):
                return tuple(m.arr16("mk_taxi", 3)[1:])
            m.ticks(4)
    # minimap: the taxi marker follows a teleport across the city
    marks.add(marker())
    m.traffic(False)
    rail_x = int(re.search(r"RAIL_CELL_X\s+equ\s+(\d+)",
                           open(os.path.join(BUILD, "city.inc")).read()).group(1)) * 128 + 64
    m.sync()
    for var, v in (("pos_x", rail_x), ("pos_xf", 0), ("pos_y", 1952), ("pos_yf", 0),
                   ("vx", 0), ("vy", 0), ("v_fwd", 0), ("v_lat", 0)):
        m.w16(var, v)
    m.ticks(40)
    marks.add(marker())
    ox, oy = (min(max(v - 8, 0), 48) for v in (rail_x >> 7, 1952 >> 6))
    want = ((rail_x >> 4) - ox * 8 - 4, (1952 >> 4) - oy * 4 - 3)
    if (m.r16("mm_ox"), m.r16("mm_oy")) != (ox, oy):
        fails.append("minimap: section not centred on the taxi after the teleport")
    if want not in marks:
        fails.append(f"minimap: taxi marker not at {want} after the teleport ({marks})")
    mm_bad += not minimap_ok(m, data)
    # sections along the map border, destination inside / outside of them
    dest_seen = set()
    overlaps = c.overlaps                # (the taxi may be put into a building here)
    for x, y in ((200, 100), (8000, 100), (200, 4000), (8000, 4000), (4000, 2000)):
        for tx, ty in ((100, 60), (8100, 4050), (x, y)):
            m.sync()
            for var, v in (("pos_x", x), ("pos_y", y), ("tgt_x", tx), ("tgt_y", ty),
                           ("vx", 0), ("vy", 0), ("v_fwd", 0), ("v_lat", 0),
                           ("time_left", 99)):
                m.w16(var, v)
            m.w8("g_state", s["ST_IN_TAXI"])
            m.w8("patience", 100)
            m.w8("paused", 1)            # taxi and state stay as they are
            m.ticks(24)
            m.sync()
            ox, oy = m.r16("mm_ox"), m.r16("mm_oy")
            want_d = (min(max((tx >> 4) - ox * 8 - 8, 0), 112) + 4 & ~7,
                      min(max((ty >> 4) - oy * 4 - 4, 0), 55))
            got = m.arr16("mk_dest", 3)
            mm_bad += not minimap_ok(m, data)
            rx, ry = (x >> 7) - ox, (y >> 6) - oy
            inside = 0 <= (tx >> 7) - ox < 16 and 0 <= (ty >> 6) - oy < 16
            dest_seen.add(inside)
            if m.r8("mk_dest") != inside or inside and tuple(got[1:]) != want_d or \
                    not (0 <= rx < 16 and 0 <= ry < 16):
                fails.append(f"minimap: destination {got} != {want_d}, taxi cell {rx, ry}")
    c.overlaps = overlaps
    if dest_seen != {True, False}:
        fails.append("minimap: destination inside and outside not both tested")
    if shots:
        screenshot(m, os.path.join(shots, "minimap.png"))
    print(f"  random drive: {ticks} ticks, {c.blits} frames, crashes {m.r16('crashes')}, "
          f"cars spawned {m.r16('car_spawns')}, pedestrians spawned {m.r16('ped_spawns')}, "
          f"spawns checked {c.spawns_checked}, cars given up waiting {m.r16('car_giveups')}")
    print(f"  pools max active: cars {c.max_on[0]}/{s['NCAR']}, pedestrians "
          f"{c.max_on[1]}/{s['NPED']}, particles {c.max_on[2]}/{s['NPART']}; frames "
          f"with traffic in view {c.traffic_seen - seen0}; taxi marker {sorted(marks)}")
    print(f"  mismatch={c.worst} overlaps={c.overlaps} rule violations={c.bad or 'none'}")
    print(f"  horn: {c.swerves} car frames off the lane centre")
    if not c.swerves:
        fails.append("no car swerved at the horn")
    if c.worst:
        fails.append("viewport mismatch")
    if c.overlaps:
        fails.append(f"taxi overlapped obstacles in {c.overlaps} frames")
    if c.bad:
        fails.append(f"traffic rules violated: {c.bad}")
    if c.max_on[0] > s["NCAR"] or c.max_on[1] > s["NPED"] or c.max_on[2] > s["NPART"]:
        fails.append("pool limits exceeded")
    if m.r16("car_spawns") < 20 or m.r16("ped_spawns") < 20 or c.spawns_checked < 40:
        fails.append("too few spawns")
    if c.traffic_seen - seen0 < c.blits // 2:
        fails.append("traffic rarely visible")
    if len(marks) < 2 or blink != {0, 1} or mm_bad:
        fails.append(f"minimap: taxi marker at {marks}, blink {blink}, {mm_bad} bad checks")
    if not freqs_ok(m):
        fails.append("frequency outside 3200..4500 Hz")
    busy = sorted(m.busy)
    if busy:
        print(f"  work per frame (instructions, +-{TICK_INSNS // 10}): median "
              f"{busy[len(busy) // 2]}, 90 % {busy[len(busy) * 9 // 10]}, max {busy[-1]} "
              f"(15 FPS limiter budget here: {8 * TICK_INSNS})")
    print(f"  {'OK' if not fails else 'FAILED: ' + '; '.join(fails)}")
    return not fails


def sound_scenario(code, sym, data):
    """PC speaker: the sound tables (3200..4500 Hz), the start jingle on the
    music layer interrupted by the horn and resumed where it stopped; a
    higher priority SFX cuts into a lower one, a lower one is dropped while
    a higher one plays, an equal one restarts; M silences at once, nothing
    is written to the speaker while muted, M again unmutes (HUD "Ton
    aus / an"); ESC while a sound plays leaves the speaker off and channel 2
    in the BIOS setup. Reports the timer ISR's instructions per tick."""
    m = Machine(code, sym, "")
    c = Checker(m, data)
    s, fails = sym, []
    print("[sound]")
    boot(m)
    start_shift(m)
    snd = {n: m.sound(n) for n in SOUNDS}
    for n, (prio, seq) in snd.items():
        f = [PIT_HZ / d for d in seq if d]
        print(f"  {n[4:]:7s} priority {prio:3d}, {len(seq):3d} ticks, "
              f"{min(f):4.0f}..{max(f):4.0f} Hz")
        if not all(3200 <= v <= 4500 for v in f):
            fails.append(f"{n}: frequency outside 3200..4500 Hz")
    if snd["snd_jingle"][0] != 1 or len({p for p, _ in snd.values()}) != len(snd):
        fails.append("priorities: music must be 1, SFX distinct")
    J, H = snd["snd_jingle"][1], snd["snd_horn"][1]
    T, C = snd["snd_thud"][1], snd["snd_crash"][1]
    # music layer: the horn cuts into the start jingle, which then goes on
    # where it stopped
    m.ticks(30)
    if m.text(0, 73, 7) != "Ton an ":
        fails.append(f"HUD: sound mode shown as {m.text(0, 73, 7)!r}")
    m.tap("h")
    m.ticks(200)
    tr = from_first(m.speaker(0))
    k = next((i for i, (a, b) in enumerate(zip(tr, J)) if a != b), len(J))
    ok = 0 < k < len(J) and tr[:len(J) + len(H)] == J[:k] + H + J[k:] \
        and not any(tr[len(J) + len(H):])
    print(f"  jingle cut by the horn after {k} ticks, then resumed: {ok}")
    if not ok:
        fails.append("music: not interrupted by the horn / not resumed")

    m.traffic(False)

    def place(x, y, v=0):
        m.sync()
        for var, val in (("pos_x", x), ("pos_xf", 0), ("pos_y", y), ("pos_yf", 0),
                         ("vx", v), ("vy", 0), ("v_fwd", 0), ("v_lat", 0)):
            m.w16(var, val)
        m.w8("theta", 0)
        m.w8("spr_idx", 0)

    def stop():
        m.sync()
        for var in ("vx", "vy"):
            m.w16(var, 0)
    # the bridge railing south of the start (as in the crash rides)
    wall = next(x for x in range(3880, 3960) if (place(x, 2432), c.overlap())[1]) - 1

    # higher priority cuts in: horn, then a light crash (thud)
    place(wall - 40, 2432)
    t0 = m.now()
    m.tap("h")
    m.ticks(20)
    place(wall - 2, 2432, 0x300)
    m.ticks(12)
    stop()
    m.ticks(60)
    k1 = interrupted(from_first(m.speaker(t0)), H, T)
    # lower priority dropped: heavy crash, then the horn while it plays
    t0 = m.now()
    place(wall - 2, 2432, 0x700)
    m.resume()
    for _ in range(24):
        m.tick()
        prio = m.mu.mem_read(PSP * 16 + s["snd_sfx"] + s["L_PRIO"], 1)[0]
        if m.r16("snd_sfx") and prio == s["PRIO_CRASH"]:
            break
    m.tap("h")
    m.ticks(12)
    stop()
    m.ticks(60)
    tr = from_first(m.speaker(t0))
    ok2 = tr[:len(C)] == C and not any(tr[len(C):])
    # equal priority restarts
    t0 = m.now()
    m.tap("h")
    m.ticks(12)
    m.tap("h")
    m.ticks(60)
    k3 = interrupted(from_first(m.speaker(t0)), H, H)
    print(f"  priorities: thud cuts the horn after {k1} ticks, horn dropped during the "
          f"crash noise {ok2}, horn restarts the horn after {k3} ticks")
    if k1 is None or not ok2 or k3 is None:
        fails.append("priority rules broken")

    # M: silent at once, nothing written while muted, M again: sound back
    m.tap("h")
    m.ticks(6)
    t0 = m.now()
    m.tap("m")
    m.ticks(16)
    tr = m.speaker(t0)
    lat = next((i for i in range(len(tr)) if not any(tr[i:])), None)
    shown = m.text(0, 73, 7)
    print(f"  mute: speaker off {lat} ticks after the key press, HUD {shown!r}")
    if not m.r8("snd_off") or lat is None or lat > 12 or m.port61 & 3 or shown != "Ton aus":
        fails.append(f"mute: not silent at once ({lat} ticks, HUD {shown!r})")
    n0, crashes = len(m.snd_log), m.r16("crashes")
    m.tap("h")
    m.ticks(20)
    place(wall - 2, 2432, 0x700)
    m.ticks(12)
    stop()
    m.ticks(40)
    quiet = not m.sound_writes(n0) and not m.r8("snd_on")
    print(f"  muted: horn and crash ({m.r16('crashes') - crashes}) -> speaker writes "
          f"{len(m.sound_writes(n0))}")
    if not quiet or m.r16("crashes") == crashes:
        fails.append("mute: sound activity while muted")
    m.tap("m")
    m.ticks(12)
    t0 = m.now()
    m.tap("h")
    m.ticks(60)
    if m.r8("snd_off") or m.text(0, 73, 7) != "Ton an " or not heard(m, t0, "snd_horn"):
        fails.append("unmute: no sound / HUD not updated")

    # ESC while the horn plays: the shift ends, the speaker is off at once
    # (evaluation of an aborted shift: no fanfare); then title, DOS: channel
    # 2 left sane
    m.tap("h")
    m.ticks(6)
    playing = bool(m.speaker(m.now())[-1])
    m.tap("esc")
    m.ticks(12)
    off_at_once = not m.port61 & 3 and not any(m.speaker(m.now() - 2))
    left = leave(m)
    print(f"  ESC while a sound plays ({playing}): speaker off {off_at_once}, after exit "
          f"{not m.port61 & 3}, channel 2 {m.snd_log[-3:]}")
    if not playing or not off_at_once or not left or not exit_sound_ok(m):
        fails.append("exit: speaker / PIT channel 2 not left sane")
    if not freqs_ok(m):
        fails.append("frequency outside 3200..4500 Hz")
    if c.worst:
        fails.append("viewport mismatch")

    # timer ISR cost per tick (instructions, BIOS chaining every 6.6 ticks)
    counts = m.isr_insns
    idle = [n for n in counts if n <= 11]
    play = sorted(n for n in counts if n > 11)
    print(f"  timer ISR: {len(counts)} ticks, silent {max(idle)} instructions (9 without "
          f"the sound check), playing {len(play)} ticks: median {play[len(play) // 2]}, "
          f"max {play[-1]} instructions")
    print(f"  {'OK' if not fails else 'FAILED: ' + '; '.join(fails)}")
    return not fails


def scenario(code, sym, data, cmdline, shots, name):
    m = Machine(code, sym, cmdline)
    c = Checker(m, data)
    fails = []

    def status(label):
        print(f"  {label:24s} pos=({m.r16('pos_x'):4d},{m.r16('pos_y'):4d}) "
              f"theta={m.r8('theta'):3d} v_fwd={m.s16('v_fwd'):5d} "
              f"cam=({m.r16('cam_x'):4d},{m.r16('cam_y'):4d}) crashes={m.r16('crashes'):3d} "
              f"mismatch={c.worst} overlaps={c.overlaps} {c.bad or ''}")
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
    boot(m)                              # startup, title screen
    start_shift(m)
    step("start", 40)
    x0 = m.r16("pos_x")
    step("gas east", 160, "up", coast=0)
    if m.s16("v_fwd") < 0x300 or m.r16("pos_x") <= x0 + 100:
        fails.append("taxi does not accelerate")
    jingle, tr = m.sound("snd_jingle")[1], m.speaker(0)
    i = find(tr, jingle)
    print(f"  start jingle (music layer): {len(jingle)} ticks, played from tick {i}")
    if i < 0 or any(tr[i + len(jingle):]):
        fails.append("start jingle not played")
    for off, want in ((250, 0), (5, 0), (240, 240)):
        # invisible deviations (sprite still axis-parallel) are pulled onto
        # the axis while driving straight; visible angles stay untouched
        m.mu.mem_write(PSP * 16 + m.sym["theta"], bytes([off]))
        m.press("up")
        m.ticks(40)
        m.release("up")
        if m.r8("theta") != want:
            fails.append(f"lane assist: theta {off} -> {m.r8('theta')}, expected {want}")
        m.mu.mem_write(PSP * 16 + m.sym["theta"], bytes([0]))
    status("lane assist")
    step("gas + left", 60, "up", "left", coast=0)
    if m.r8("theta") in range(0, 10):
        fails.append("taxi does not steer")
    step("brake", 120, "down", coast=0)
    if m.s16("v_fwd") > 0:
        fails.append("taxi does not brake/reverse")
    step("reverse", 120, "down")
    step("gas + right + drift", 120, "up", "right", "ctrl")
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
    for _ in range(5):                   # (how far it is depends on the drive so far)
        step("head-on into building", 120, "up")
        if m.r16("crashes"):
            break
    if m.r16("crashes") == 0:
        fails.append("head-on crash not registered")
    if shots:
        screenshot(m, os.path.join(shots, f"{name}_crash.png"))

    # Bridge south of the start (column x 3840..3967, lines 2368..2495;
    # railings at x 3852..3855 and 3952..3955): from the middle of the
    # roadway, drive into both railings
    def w16(name, v):
        m.mu.mem_write(PSP * 16 + m.sym[name], (v & 0xFFFF).to_bytes(2, "little"))
    m.traffic(False)                     # (a car on the bridge would change the impact)
    for theta, start, label in ((0, 3880, "east"), (128, 3928, "west")):
        m.sync()                         # teleport between frames
        for var, v in (("pos_x", start), ("pos_xf", 0), ("pos_y", 2432), ("pos_yf", 0),
                       ("vx", 0), ("vy", 0), ("v_fwd", 0), ("v_lat", 0)):
            w16(var, v)
        m.mu.mem_write(PSP * 16 + m.sym["theta"], bytes([theta]))
        before = m.r16("crashes")
        step(f"bridge railing {label}", 120, "up")
        x = m.r16("pos_x")
        if m.r16("crashes") == before or not 3856 <= x < 3952:
            fails.append(f"bridge railing {label}: no crash or broke through (x={x})")

    # Random driving with traffic: lots of wall contact, rotations near
    # walls, both modes
    m.traffic(True)
    rng = random.Random(name)
    combos = [("up",), ("up", "left"), ("up", "right"), ("up", "left", "ctrl"),
              ("up", "right", "space"), ("down",), ("down", "left"), ()]
    for i in range(120):
        keys = rng.choice(combos)
        m.press(*keys)
        m.ticks(rng.randint(10, 60))
        m.release(*keys)
        if i == 30:
            m.tap("i")
        if i == 90:
            m.tap("i")
    m.ticks(8)
    status("random driving")

    # Railway (soft ground): drivable, but very slow and the picture rumbles
    m.traffic(False)
    m.sync()
    rail_x = int(re.search(r"RAIL_CELL_X\s+equ\s+(\d+)",
                           open(os.path.join(BUILD, "city.inc")).read()).group(1)) * 128 + 64
    for var, v in (("pos_x", rail_x), ("pos_xf", 0), ("pos_y", 30 * 64 + 32), ("pos_yf", 0),
                   ("vx", 0), ("vy", 0), ("v_fwd", 0), ("v_lat", 0)):
        w16(var, v)
    w16("cam_bx", (rail_x - 224) & ~7)          # camera follows the teleport
    w16("cam_by", 30 * 64 + 32 - 88)
    m.mu.mem_write(PSP * 16 + m.sym["theta"], bytes([192]))
    m.mu.mem_write(PSP * 16 + m.sym["spr_idx"], bytes([12]))   # sprite of theta 192
    before, y0 = m.r16("crashes"), m.r16("pos_y")
    m.press("up")
    m.ticks(100)
    cams = set()
    for _ in range(8):
        m.ticks(8)
        cams.add(m.r16("cam_y"))
    v = m.s16("v_fwd")                  # terminal speed on rails: ~1/5 of the road's
    m.release("up")
    m.ticks(16)
    status("rails")
    dy = y0 - m.r16("pos_y")
    if m.r16("crashes") != before or dy <= 4:
        fails.append(f"rails: not drivable (dy={dy})")
    if v > 0x200:
        fails.append(f"rails: too fast (v_fwd={v})")
    if len(cams) < 2:
        fails.append("rails: no rumble")

    rides(m, c, data, fails, shots, name)

    if shots:
        screenshot(m, os.path.join(shots, f"{name}_end.png"))
    if not c.ov_seen:
        fails.append("overlay never visible")
    if c.overlaps:
        fails.append(f"taxi overlapped obstacles in {c.overlaps} frames")
    if c.taxi_seen < c.blits:
        fails.append(f"taxi off screen in {c.blits - c.taxi_seen} frames")

    if not leave(m):
        fails.append("no exit on ESC")
    if any(v != (STUB, 0) for v in m.vec.values()):
        fails.append(f"interrupt vectors not restored: {m.vec}")
    if m.sp_bad:
        fails.append(f"stack pointer off in {m.sp_bad} frames")
    if not exit_sound_ok(m):
        fails.append(f"speaker / PIT channel 2 not left sane at exit {m.snd_log[-4:]}")
    if not freqs_ok(m):
        fails.append("frequency outside 3200..4500 Hz")
    if c.bad:
        fails.append(f"traffic rules violated: {c.bad}")
    busy = sorted(m.busy)
    if busy:
        print(f"  work per frame (instructions): median {busy[len(busy) // 2]}, "
              f"max {busy[-1]}")
    print(f"  blits checked: {c.blits}, camera positions: {len(c.cams)}, "
          f"overlay frames: {c.ov_seen}, traffic frames: {c.traffic_seen}, "
          f"{'OK' if not fails else 'FAILED: ' + '; '.join(fails)}")
    return not fails


# --- teleport rides, LZ4, startup, options, shifts and highscores -------------

def place_taxi(m, x, y):
    m.sync()
    for var, v in (("pos_x", x), ("pos_xf", 0), ("pos_y", y), ("pos_yf", 0),
                   ("vx", 0), ("vy", 0), ("v_fwd", 0), ("v_lat", 0)):
        m.w16(var, v)
    m.w8("theta", 0)
    m.w8("spr_idx", 0)


def stop_near(m, c, x, y):
    """Taxi standing on the road next to (x, y), not touching obstacles."""
    for dy in (16, -16):
        for dx in (0, 8, -8, 16, -16):
            place_taxi(m, x + dx, y + dy)
            t = c.tile_index((x + dx) // 32, (y + dy) // 16)
            if c.attr[t] & 0x10 and not c.overlap():
                return True
    return False


def quick_ride(m, c, k=0):
    """One fare by teleporting (traffic off): next to a waiting passenger,
    boarding, next to the destination. -> money paid (0 = failed)."""
    s = m.sym
    if m.r8("g_state") != 0:
        return 0
    busy = m.mu.mem_read(PSP * 16 + s["spot_busy"], s["NUM_PICKUP"])
    spots = [i for i, v in enumerate(busy) if v]
    i = spots[(k * 97 + 13) % len(spots)]
    px, py = (int.from_bytes(m.mu.mem_read(PSP * 16 + s["pickup_pos"] + i * 4 + o, 2), "little")
              for o in (0, 2))
    if not stop_near(m, c, px, py):
        return 0
    m.ticks(24)
    if m.r8("g_state") != 1:
        return 0
    m.ticks(80)
    acc = m.r16("account")
    if m.r8("g_state") != 2 or not stop_near(m, c, m.r16("tgt_x"), m.r16("tgt_y")):
        return 0
    m.ticks(12)
    if m.r8("g_state") != 3:
        return 0
    m.ticks(140)
    return m.r16("account") - acc


def lz4_scenario():
    """Round trip of tools/lz4pack.py and the 8086 decoder src/lz4.asm (run
    in Unicorn): edge cases (empty, one byte, literal runs >= 15 + 255, long
    and overlapping matches), random data, the game's tables and title
    picture; in-place decoding with the computed margin; cross-checks with
    the reference 'lz4' tool if it is installed (it must decode our blocks,
    our decoder must decode its blocks)."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import lz4pack
    print("[lz4]")
    fails = []
    src = os.path.join(BUILD, "test", "lz4test.asm")
    with open(src, "w") as f:
        f.write("        CPU 8086\n        BITS 16\n        ORG 0\n        cld\n"
                "        call lz4_unpack\n        hlt\n%include \"lz4.asm\"\n")
    out = os.path.join(BUILD, "test", "lz4test.bin")
    subprocess.run(["nasm", "-f", "bin", "-I", os.path.join(ROOT, "src") + "/", "-o", out, src],
                   check=True)
    stub = open(out, "rb").read()
    CODE, IN, OUT = 0x1000, 0x2000, 0x3000

    def run(block, n, inplace=False, margin=0):
        mu = Uc(UC_ARCH_X86, UC_MODE_16)
        mu.mem_map(0, 0x100000)
        mu.mem_write(CODE * 16, stub)
        if inplace:                      # block at the end of the output (+ margin)
            seg, si = OUT, n + margin - len(block)
        else:
            seg, si = IN, 0
        mu.mem_write(seg * 16 + si, block)
        count = [0]
        mu.hook_add(UC_HOOK_CODE, lambda *_: count.__setitem__(0, count[0] + 1))
        for r, v in ((UC_X86_REG_CS, CODE), (UC_X86_REG_DS, seg), (UC_X86_REG_ES, OUT),
                     (UC_X86_REG_SS, 0x8000), (UC_X86_REG_SP, 0xFFFE), (UC_X86_REG_SI, si),
                     (UC_X86_REG_CX, len(block)), (UC_X86_REG_DI, 0)):
            mu.reg_write(r, v)
        end = CODE * 16 + stub.index(b"\xf4")
        mu.emu_start(CODE * 16, end, count=50_000_000)
        ok = mu.reg_read(UC_X86_REG_DI) == n and mu.reg_read(UC_X86_REG_DS) == seg \
            and mu.reg_read(UC_X86_REG_SI) == si + len(block)
        return bytes(mu.mem_read(OUT * 16, n)), ok, count[0]

    rng = random.Random(7)
    cases = {
        "empty": b"", "one byte": b"x", "12 bytes": b"abcdefghijkl",
        "zeros 60000": bytes(60000),
        "random 300": bytes(rng.randrange(256) for _ in range(300)),
        "random 5000": bytes(rng.randrange(256) for _ in range(5000)),
        "period 1..3": b"a" * 40 + b"ab" * 40 + b"abc" * 300 + b"tail.",
        "text": b"TAXI RACER " * 50 + b"HAUPTBAHNHOF STADION MARKTPLATZ " * 20,
        "mixed": b"".join(bytes(rng.randrange(256) for _ in range(rng.randrange(1, 40))) +
                          bytes([rng.randrange(4)]) * rng.randrange(4, 400) for _ in range(60)),
        "tables": open(os.path.join(BUILD, "tables.bin"), "rb").read(),
        "title": open(os.path.join(BUILD, "title.bin"), "rb").read(),
    }
    have_lz4 = subprocess.run(["sh", "-c", "command -v lz4"], capture_output=True).returncode == 0
    for name, data in cases.items():
        block = lz4pack.compress(data)
        mg = lz4pack.margin(block, len(data))
        res, ok, insns = run(block, len(data))
        res2, ok2, _ = run(block, len(data), True, mg)
        ref = ""
        if have_lz4:
            r = subprocess.run(["lz4", "-d", "-c"], input=lz4pack.frame(block), capture_output=True)
            ok3 = r.returncode == 0 and r.stdout == data
            r = subprocess.run(["lz4", "-12", "-c", "--no-frame-crc"], input=data, capture_output=True)
            try:
                assert data, "an empty input is a frame without blocks"
                rb = lz4pack.unframe(r.stdout)
                res4, ok4, _ = run(rb, len(data))
                ok4 = ok4 and res4 == data
                ref = f", lz4 -12 {len(rb)}"
            except AssertionError:       # (stored uncompressed: incompressible input)
                ok4 = True
                ref = ", lz4 -12 stored" if data else ", lz4 -12 no block"
            if not ok3 or not ok4:
                fails.append(f"{name}: reference lz4 cross-check failed ({ok3}, {ok4})")
        print(f"  {name:12s} {len(data):6d} -> {len(block):6d} bytes{ref}, margin {mg:3d}, "
              f"{insns:7d} instructions")
        if res != data or not ok:
            fails.append(f"{name}: asm decoder output differs")
        if res2 != data or not ok2:
            fails.append(f"{name}: in-place decoding with margin {mg} failed")
        if lz4pack.decompress(block) != data:
            fails.append(f"{name}: Python decoder output differs")
    t = lz4pack.compress(cases["tables"])
    ti = lz4pack.compress(cases["title"])
    c1, c2 = lz4pack.cycles_8086(t), lz4pack.cycles_8086(ti)
    print(f"  decode time estimate (8086 clocks at 7.16 MHz; the V30 is faster): tables "
          f"{c1 / 7159:.0f} ms (once at startup), title {c2 / 7159:.0f} ms (each title / "
          f"evaluation screen); reference lz4 tool {'used' if have_lz4 else 'not installed'}")
    print(f"  {'OK' if not fails else 'FAILED: ' + '; '.join(fails)}")
    return not fails


def startup_scenario(code, sym, data):
    """Startup: memory (block resized to the program, one graphics segment,
    everything below 200 KB, freed at exit), the unpacked tables equal the
    assembled ones (relocated pointers included), the title picture in VRAM
    equals build/title.bin outside the text cells; not enough memory: message
    and exit code 1 before anything is changed."""
    print("[startup]")
    fails = []
    s = sym
    m = Machine(code, sym, "")
    boot(m)
    tables = open(os.path.join(BUILD, "tables.bin"), "rb").read()
    import importlib.util
    spec = importlib.util.spec_from_file_location("lz4pack", os.path.join(ROOT, "tools", "lz4pack.py"))
    lz4pack = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(lz4pack)
    relocs = lz4pack.relocations(tables, open(os.path.join(BUILD, "tables_hi.bin"), "rb").read())
    want = bytearray(tables)
    for o in relocs:
        v = int.from_bytes(want[o:o + 2], "little") + s["unpack_base"]
        want[o:o + 2] = v.to_bytes(2, "little")
    got = bytes(m.mu.mem_read(PSP * 16 + s["unpack_base"], len(tables)))
    if got != bytes(want):
        bad = [i for i in range(len(tables)) if got[i] != want[i]]
        fails.append(f"unpacked tables differ at {len(bad)} bytes (first {bad[:4]})")
    title = open(os.path.join(BUILD, "title.bin"), "rb").read()
    text_rows = set(range(s["PANEL_ROW"], s["PANEL_ROW"] + 14)) | {23, 24}
    diff = 0
    for y in range(200):
        line = m.vram_line(y)
        ref = title[(y & 1) * 8192 + (y >> 1) * 80:][:80]
        for x in range(80):
            in_panel = y // 8 in text_rows and (y // 8 >= 23 or
                                                s["PANEL_COL"] <= x < s["PANEL_COL"] + s["PANEL_W"])
            if not in_panel and line[x] != ref[x]:
                diff += 1
    if diff:
        fails.append(f"title picture differs in {diff} bytes")
    seg = (s["prog_end"] + 15) // 16
    gfx = m.allocs[0] if m.allocs else 0
    total = (seg + 1 + gfx + 1) * 16
    print(f"  memory: program block {seg * 16} bytes (resized to {m.resized}), graphics segment "
          f"{gfx * 16} bytes, total {total} bytes = {total / 1024:.1f} KB with the 2 MCBs "
          f"(limit 200 KB); stack {s['STACK_SIZE']} bytes")
    print(f"  unpacked tables: {len(tables)} bytes, {len(relocs)} pointers relocated; "
          f"title picture in VRAM: {'OK' if not diff else 'differs'}")
    if m.resized != [seg] or len(m.allocs) != 1 or gfx != s["GFX_PARAS"] or total > 200 * 1024:
        fails.append(f"memory: resize {m.resized}, allocations {m.allocs}")
    if not leave(m) or m.freed != [CACHE] or m.exit_code != 0:
        fails.append(f"exit: freed {m.freed}, exit code {m.exit_code}")
    # too little memory (DOS gave less than the program needs)
    m = Machine(code, sym, "", mem_top=PSP + seg - 1)
    for _ in range(200):
        if m.exited:
            break
        m.tick()
    print(f"  too little memory: exit code {m.exit_code}, printed {m.printed.strip()!r}")
    if m.exit_code != 1 or "Speicher" not in m.printed or m.allocs or \
            any(v != (STUB, 0) for v in m.vec.values()):
        fails.append("too little memory not handled")
    print(f"  {'OK' if not fails else 'FAILED: ' + '; '.join(fails)}")
    return not fails


def options_scenario(code, sym, data):
    """Command line: /INV and -inv (any case) start inverted (frames checked
    byte for byte in inverse), /? prints the usage (exit code 0), unknown
    options print it with exit code 1 before anything is changed."""
    print("[options]")
    fails = []
    for args in ("/INV", "-inv", "  /Inv  "):
        m = Machine(code, sym, args)
        c = Checker(m, data)
        boot(m)
        start_shift(m)
        m.press("up")
        m.ticks(60)
        m.release("up")
        m.ticks(20)
        ok = m.r8("inv_mode") == 1 and c.blits > 5 and not c.worst
        print(f"  {args!r:10s}: inverted {m.r8('inv_mode')}, {c.blits} frames byte-exact "
              f"{not c.worst}")
        if not ok or not leave(m):
            fails.append(f"{args}: not started inverted")
    for args, code_want in (("/?", 0), ("/X", 1), ("/INVX", 1), ("INV", 1), ("/INV /Q", 1)):
        m = Machine(code, sym, args)
        for _ in range(100):
            if m.exited:
                break
            m.tick()
        print(f"  {args!r:10s}: exit code {m.exit_code}, usage printed {'Aufruf' in m.printed}")
        if m.exit_code != code_want or "Aufruf: TAXI [/INV]" not in m.printed or m.allocs \
                or any(v != (STUB, 0) for v in m.vec.values()):
            fails.append(f"{args}: exit code {m.exit_code}")
    print(f"  {'OK' if not fails else 'FAILED: ' + '; '.join(fails)}")
    return not fails


def hi_parse(b):
    """TAXI.HI -> (valid, [(name, money, rides)])."""
    if len(b) != 128 or b[:6] != b"TXHI\x01\x0a":
        return False, []
    h = 0
    for i in range(0, 126, 2):
        h = ((h << 1 | h >> 15) & 0xFFFF) + int.from_bytes(b[i:i + 2], "little") & 0xFFFF
    ent = [(b[6 + k * 12:14 + k * 12].decode(), int.from_bytes(b[14 + k * 12:16 + k * 12], "little"),
            int.from_bytes(b[16 + k * 12:18 + k * 12], "little")) for k in range(10)]
    return h == int.from_bytes(b[126:128], "little"), ent


def hi_lines(m, data):
    """Highscore lines shown on the title screen (VRAM, game font)."""
    f, out = data["font8"], []
    for row in range(m.sym["PANEL_ROW"] + 2, m.sym["PANEL_ROW"] + 12):
        txt = ""
        for col in range(m.sym["PANEL_COL"] + 3, m.sym["PANEL_COL"] + 32):
            cell = [m.vram_line(row * 8 + j)[col] for j in range(8)]
            ch = next((chr(32 + k) for k in range(64) if f[k * 8:k * 8 + 8] == cell), "?")
            txt += ch
        out.append(txt)
    return out


def screen_text(m, data, row, col, n):
    f, txt = data["font8"], ""
    for x in range(col, col + n):
        cell = [m.vram_line(row * 8 + j)[x] for j in range(8)]
        txt += next((chr(32 + k) for k in range(64) if f[k * 8:k * 8 + 8] == cell), "?")
    return txt


def type_name(m, text):
    for ch in text:
        m.tap("bksp" if ch == "<" else "k" + ch)
        m.ticks(6)


def wait_event(m, name, limit=6000):
    m.resume()                           # (after sync() the machine stands still)
    n = sum(1 for e in m.events if e[0] == name)
    for _ in range(limit):
        if sum(1 for e in m.events if e[0] == name) > n or m.exited:
            break
        m.tick()
    m.ticks(20)                          # (unpacking and drawing the title picture)


def shift_scenario(code, sym, data, shots):
    """Title screen with the default list (no TAXI.HI next to the program),
    shift clock in the HUD (game time, frozen while paused), a shift ending
    on the clock: evaluation (earnings, rides, bail-outs, crashes, best
    fare, rating, fanfare), name entry (German layout, Backspace), TAXI.HI
    written (checksum) and the new entry marked on the title; a shift ended
    with ESC (no rating, no entry); loading the file in a new run; a
    write-protected disk (the game's INT 24h handler answers 'fail', the
    list stays in memory); corrupt, short and long files (defaults); no
    program path (current directory); exit: vectors, memory, stack."""
    print("[shift]")
    s, fails = sym, []
    files = {}
    hi = PROG_PATH.rsplit("\\", 1)[0] + "\\TAXI.HI"
    m = Machine(code, sym, "", files)
    c = Checker(m, data)
    boot(m)
    lines = hi_lines(m, data)
    print(f"  title: {lines[0].strip()!r} ... {lines[-1].strip()!r}; looked for {m.dos_log[:1]}")
    if lines[0].rstrip() != "  1. ANNA      $  400       8" or m.dos_log[:1] != [(0x3D, hi, "not found")]:
        fails.append(f"title: default list / file name ({lines[0]!r}, {m.dos_log[:1]})")
    if screen_text(m, data, s["PANEL_ROW"], 55, 11) != "BESTENLISTE" or \
            not hud_text(m, data, 23, 2, "ENTER/LEERTASTE: START   1-9: SOUNDTEST"):
        fails.append("title: heading / keys not shown")
    if shots:
        screenshot(m, os.path.join(shots, "title.png"))
    # sound test on the title: keys 1-9 play each sound
    heard = []
    for k, name in enumerate(SOUNDS + ("snd_end",)):
        t0 = m.now()
        m.tap("k" + "123456789"[k])
        m.ticks(60)
        first = s[name] + 2                  # first note's divisor
        want = int.from_bytes(m.mu.mem_read(PSP * 16 + first, 2), "little")
        heard.append(want in m.speaker(t0))
        m.ticks(400)                         # let it end
    print(f"  title sound test keys 1-9: {heard}")
    if not all(heard):
        fails.append(f"title sound test: {heard}")
    # shift clock
    start_shift(m)
    m.ticks(12)
    clock0 = screen_text(m, data, 0, s["CLOCK_COL"], 5)
    m.ticks(240)
    m.tap("p")                           # paused: the clock stands still
    m.ticks(240)
    left_p = m.r16("shift_left")
    m.tap("p")
    m.ticks(4)
    clock1 = screen_text(m, data, 0, s["CLOCK_COL"], 5)
    print(f"  shift clock: {clock0!r} -> {clock1!r} after 2 s driving + 2 s pause")
    if clock0 != " 5:00" or clock1 not in (" 4:58", " 4:57") or left_p != m.r16("shift_left"):
        fails.append(f"shift clock: {clock0!r} -> {clock1!r}")
    m.traffic(False)
    paid = quick_ride(m, c, 0) + quick_ride(m, c, 1)
    crashes, rides_n = m.r16("crashes"), m.r16("rides")
    m.sync()
    m.w16("shift_left", 2)               # (test hook: end the shift soon)
    t_end = m.now()
    wait_event(m, "shift_end")
    m.ticks(40)
    acc = m.r16("account")
    ev = [screen_text(m, data, s["PANEL_ROW"] + k, s["PANEL_COL"] + 3, 25) for k in (2, 3, 4, 5, 6)]
    head = screen_text(m, data, s["PANEL_ROW"], s["PANEL_COL"], s["PANEL_W"]).strip()
    rating = screen_text(m, data, s["PANEL_ROW"] + 8, s["PANEL_COL"], s["PANEL_W"]).strip()
    record = screen_text(m, data, s["PANEL_ROW"] + 10, s["PANEL_COL"], s["PANEL_W"]).strip()
    print(f"  evaluation after {m.now() - t_end} ticks: {head!r}, {[e.strip() for e in ev]}, "
          f"{rating!r}, {record!r}")
    want = [f"EINNAHMEN          ${acc:5d}", f"FAHRTEN             {rides_n:5d}",
            f"AUSGESTIEGEN        {m.r16('bailouts'):5d}", f"CRASHS              {crashes:5d}",
            f"BESTE FAHRT        ${m.r16('best_fare'):5d}"]
    if head != "SCHICHTENDE!" or [e.rstrip() for e in ev] != want or paid != acc or not paid:
        fails.append(f"evaluation: {head!r} {ev} (want {want}, paid {paid})")
    exp_rating = next(t for lim, t in ((400, "TAXI-K\\NIG DER STADT!"), (250, "PROFI AM STEUER!"),
                                       (120, "SOLIDE SCHICHT."), (40, "DA GEHT NOCH WAS."),
                                       (0, "AB IN DIE FAHRSCHULE!")) if acc >= lim)
    rank = sum(1 for v in (400, 320, 260, 200, 150, 110, 80, 50, 30, 15) if v >= acc)
    if rating != exp_rating or record != f"NEUER REKORD! PLATZ {rank + 1}":
        fails.append(f"evaluation: rating {rating!r} / {record!r} (rank {rank + 1})")
    if shots:
        screenshot(m, os.path.join(shots, "evaluation.png"))
    m.ticks(60)
    type_name(m, "TESTX<Z1")             # Backspace; Z by the German layout
    m.ticks(40)
    name_shown = screen_text(m, data, s["PANEL_ROW"] + 11, s["PANEL_COL"] + 10, 14)
    if shots:
        screenshot(m, os.path.join(shots, "name.png"))
    m.tap("enter")
    m.ticks(20)
    if find(m.speaker(t_end), m.sound("snd_end")[1]) < 0:   # (plays while the name is typed)
        fails.append("evaluation: no fanfare")
    ok, ent = hi_parse(files.get(hi, b""))
    print(f"  name {name_shown!r} -> {hi}: valid {ok}, place {rank + 1} = {ent[rank] if ok else None}")
    if not name_shown.startswith("NAME: TESTZ1") or not ok or \
            ent[rank] != ("TESTZ1  ", acc, rides_n) or ent[0][0] != "ANNA    " and rank:
        fails.append(f"name entry / TAXI.HI: {name_shown!r}, {ent}")
    m.ticks(120)
    m.tap("enter")
    wait_event(m, "title_screen")
    m.ticks(10)
    lines = hi_lines(m, data)
    if not lines[rank].startswith(f">{rank + 1:2d}. TESTZ1") or lines[-1].strip().endswith("$   15       1"):
        fails.append(f"title: new entry not shown / marked ({lines[rank]!r}, {lines[-1]!r})")
    if shots:
        screenshot(m, os.path.join(shots, "title_new.png"))
    # ESC during a shift: no rating, no name entry, no file written
    writes = len([e for e in m.dos_log if e[0] == 0x3C])
    start_shift(m, "space")
    m.ticks(100)
    m.tap("esc")
    wait_event(m, "shift_end")
    m.ticks(140)
    head = screen_text(m, data, s["PANEL_ROW"], s["PANEL_COL"], s["PANEL_W"]).strip()
    rating = screen_text(m, data, s["PANEL_ROW"] + 8, s["PANEL_COL"], s["PANEL_W"]).strip()
    names = sum(1 for e in m.events if e[0] == "name_entry")
    print(f"  ESC in a shift: {head!r}, {rating!r}, name entries {names}")
    if head != "SCHICHT ABGEBROCHEN" or rating != "KEINE WERTUNG" or names != 1 or \
            len([e for e in m.dos_log if e[0] == 0x3C]) != writes:
        fails.append("ESC in a shift: evaluation wrong")
    m.tap("enter")
    wait_event(m, "title_screen")
    leave(m)
    if not m.exited or m.exit_code != 0 or any(v != (STUB, 0) for v in m.vec.values()) or \
            m.freed != [CACHE] or m.sp_bad or m.handles:
        fails.append(f"exit: {m.exit_code}, vectors {m.vec}, freed {m.freed}, sp {m.sp_bad}, "
                     f"open files {m.handles}")
    if c.worst or c.overlaps:
        fails.append("viewport mismatch")

    # a new run loads the list; a write-protected disk: INT 24h -> fail
    m = Machine(code, sym, "", files)
    c = Checker(m, data)
    boot(m)
    lines = hi_lines(m, data)
    loaded = lines[rank].startswith(f" {rank + 1:2d}. TESTZ1")
    m.write_protect = True
    before = files[hi]
    start_shift(m)
    m.traffic(False)
    quick_ride(m, c, 2)
    quick_ride(m, c, 3)
    m.sync()
    m.w16("shift_left", 1)
    wait_event(m, "shift_end")
    m.ticks(120)
    type_name(m, "WP")
    m.tap("enter")
    m.ticks(160)
    m.tap("enter")
    wait_event(m, "title_screen")
    m.ticks(10)
    lines = hi_lines(m, data)
    kept = any(ln[5:13] == "WP      " for ln in lines)
    print(f"  new run: list loaded {loaded}; write-protected: INT 24h answers {m.int24}, "
          f"file unchanged {files[hi] == before}, entry kept in memory {kept}")
    if not loaded or m.int24 != [3] or files[hi] != before or not kept or m.exited:
        fails.append("write-protected disk not handled")
    if not leave(m) or m.exit_code != 0 or m.vec[0x24] != (STUB, 0):
        fails.append("exit after the write error")

    # disk full: short write -> the incomplete file is deleted, the list stays in memory
    f3 = {hi: files[hi]}
    m = Machine(code, sym, "", f3)
    c3 = Checker(m, data)
    boot(m)
    m.disk_full = True
    start_shift(m)
    m.traffic(False)
    quick_ride(m, c3, 4)
    m.sync()
    m.w16("shift_left", 1)
    wait_event(m, "shift_end")
    m.ticks(120)
    type_name(m, "FULL")
    m.tap("enter")
    m.ticks(160)
    m.tap("enter")
    wait_event(m, "title_screen")
    m.ticks(10)
    kept = any(ln[5:13] == "FULL    " for ln in hi_lines(m, data))
    deleted = [e for e in m.dos_log if e[0] == 0x41]
    print(f"  disk full: incomplete file deleted {hi not in f3 and bool(deleted)}, entry kept in memory {kept}")
    if hi in f3 or not deleted or not kept or m.handles or not leave(m):
        fails.append("disk full not handled")

    # corrupt, short, long files -> defaults; no program path -> TAXI.HI
    good = files[hi]
    for label, content in (("corrupt", good[:40] + bytes([good[40] ^ 1]) + good[41:]),
                           ("short", good[:100]), ("long", good + b"\0"),
                           ("bad name", good[:6] + b"t" + good[7:])):
        f2 = {hi: content}
        m = Machine(code, sym, "", f2)
        boot(m)
        lines = hi_lines(m, data)
        if lines[0].rstrip() != "  1. ANNA      $  400       8" or f2[hi] != content:
            fails.append(f"{label} file: not ignored ({lines[0]!r})")
    m = Machine(code, sym, "", {}, prog_path=None)
    boot(m)
    if m.dos_log[:1] != [(0x3D, "TAXI.HI", "not found")]:
        fails.append(f"no program path: {m.dos_log[:1]}")
    print(f"  corrupt / short / long / bad name files ignored, without program path: "
          f"{m.dos_log[:1]}")
    print(f"  {'OK' if not fails else 'FAILED: ' + '; '.join(fails)}")
    return not fails


def long_scenario(code, sym, data, shots):
    """--long: endurance run. 15 minutes of game time (108,000 timer ticks)
    over several shifts with the whole cycle: title (I / M toggles), shift
    with traffic, random driving and teleport rides, evaluation, name entry,
    highscore file (also a write-protected spell), ESC aborts, back to the
    title; finally ESC to DOS. Byte-exact viewport checks are sampled (every
    20th frame), the frame-to-frame traffic rules are off. Checked: no hang
    (every screen is left, frames keep coming), SP at every frame, a checksum
    of the code and the constants before and after, invariants every few
    seconds (taxi on the map and not inside a wall, pools, patience, state,
    account), the highscore file after every shift, and at the end speaker
    off, all vectors restored, memory freed, no open file."""
    import time
    t_start = time.time()
    print("[long] 15 minutes of game time, several shifts")
    s, fails = sym, []
    files = {}
    hi = PROG_PATH.rsplit("\\", 1)[0] + "\\TAXI.HI"
    m = Machine(code, sym, "", files)
    c = Checker(m, data)
    c.every, c.rules = 20, False
    boot(m)

    def csum():
        a = PSP * 16 + 0x100
        code_b = bytes(m.mu.mem_read(a, s["data_start"] - 0x100))
        const_b = bytes(m.mu.mem_read(PSP * 16 + s["const_start"], s["const_end"] - s["const_start"]))
        return zlib.crc32(code_b), zlib.crc32(const_b)
    sums0 = csum()
    total = 108000
    t0 = m.now()
    rng = random.Random("long")
    combos = [("up",)] * 4 + [("up", "left"), ("up", "right"), ("up", "left", "ctrl"),
                              ("up", "right", "ctrl"), ("down",), (), ("up", "h")]
    inv_ok = {"checks": 0}
    shifts, names_done, aborted, ends = 0, 0, 0, 0
    last_frames, max_money = 0, 0

    def invariants(tag):
        inv_ok["checks"] += 1
        x, y = m.r16("pos_x"), m.r16("pos_y")
        if not (0 <= x < s["WORLD_W"] and 0 <= y < s["WORLD_H"]):
            fails.append(f"{tag}: taxi off the map ({x}, {y})")
        if m.r8("g_state") > 4 or m.r8("patience") > 100:
            fails.append(f"{tag}: state {m.r8('g_state')} patience {m.r8('patience')}")
        if m.s16("account") < 0 or m.r16("shift_left") > s["SHIFT_SECS"]:
            fails.append(f"{tag}: account / clock")
        car, ped, part = m.pools()
        if sum(car["on"]) > s["NCAR"] or sum(ped["on"]) > s["NPED"]:
            fails.append(f"{tag}: pools")
        if c.overlap():
            fails.append(f"{tag}: taxi inside a wall")
        if m.sp_bad:
            fails.append(f"{tag}: SP off in {m.sp_bad} frames")

    def check_file(tag):
        ok, ent = hi_parse(files.get(hi, b""))
        if files.get(hi) is not None and (not ok or [e[1] for e in ent] != sorted((e[1] for e in ent), reverse=True)):
            fails.append(f"{tag}: highscore file invalid")

    while m.now() - t0 < total and not fails:
        shifts += 1
        kind = shifts % 4                       # 1: full, 2: ESC, 3: full, 0: full, write-protected
        secs = min(150, (total - (m.now() - t0)) // 120 + 2)
        m.write_protect = kind == 0
        start_shift(m, "space" if shifts & 1 else "enter")
        m.sync()
        m.w16("shift_left", secs)
        if shifts == 2:
            m.tap("i")
        t_shift = m.now()
        n = 0
        while m.r8("shift_left") or m.r16("shift_left"):
            if m.exited or m.now() - t_shift > 150 * 120 + 2400:
                fails.append(f"shift {shifts}: does not end")
                break
            if kind == 2 and m.now() - t_shift > 40 * 120:
                m.tap("esc")
                aborted += 1
                break
            keys = rng.choice(combos)
            m.press(*keys)
            m.ticks(rng.randint(10, 90))
            m.release(*keys)
            n += 1
            if n % 25 == 0:
                m.sync()
                invariants(f"shift {shifts}")
                if len(m.frames) == last_frames:
                    fails.append(f"shift {shifts}: no frames")
                last_frames = len(m.frames)
            if n % 60 == 0 and kind != 2:       # a teleport ride for fares and evaluation
                m.traffic(False)
                quick_ride(m, c, n // 60 + shifts)
                m.traffic(True)
            if n % 90 == 0:
                m.tap("m")
        wait_event(m, "shift_end")
        ends += 1
        m.ticks(100)
        ev_names = sum(1 for e in m.events if e[0] == "name_entry")
        if ev_names > names_done:
            names_done = ev_names
            type_name(m, rng.choice(["LONG", "TEST1", "ZZ9", "A"]))
            m.tap("enter")
            m.ticks(30)
        m.tap("enter")
        wait_event(m, "title_screen")
        m.ticks(20)
        if kind == 0:
            m.write_protect = False
        check_file(f"after shift {shifts}")
        if shifts == 3:
            m.tap("i")
        invariants_ok = not m.sp_bad
        if not invariants_ok:
            fails.append(f"after shift {shifts}: SP")
    game_ticks = m.now() - t0
    sums1 = csum()
    if sums0 != sums1:
        fails.append(f"code / constants changed: {sums0} -> {sums1}")
    if not leave(m) or m.exit_code != 0:
        fails.append(f"exit: {m.exit_code}")
    if m.port61 & 3:
        fails.append("speaker still on")
    if any(v != (STUB, 0) for v in m.vec.values()) or m.freed != [CACHE] or m.handles or m.sp_bad:
        fails.append(f"exit state: vectors {m.vec}, freed {m.freed}, files {m.handles}, sp {m.sp_bad}")
    if c.worst or c.overlaps:
        fails.append(f"viewport mismatch {c.worst} / overlaps {c.overlaps}")
    ok_h, ent = hi_parse(files.get(hi, b""))
    secs = time.time() - t_start
    print(f"  {game_ticks} ticks ({game_ticks / 7200:.1f} min game time), {shifts} shifts "
          f"({ends} evaluations, {aborted} aborted, {names_done} names entered), {len(m.frames)} frames, "
          f"{c.checked} byte-exact checks of {c.blits} blits, {inv_ok['checks']} invariant checks")
    print(f"  highscore file valid {ok_h}, best {ent[0] if ent else None}; code CRC {sums0[0]:08x}, "
          f"constants CRC {sums0[1]:08x} unchanged {sums0 == sums1}; runtime {secs:.0f} s")
    print(f"  {'OK' if not fails else 'FAILED: ' + '; '.join(fails[:6])}")
    return not fails


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--shots", help="directory for PNG screenshots")
    ap.add_argument("--long", action="store_true",
                    help="endurance run: 15 minutes of game time over several shifts (slow)")
    args = ap.parse_args()
    if args.shots:
        os.makedirs(args.shots, exist_ok=True)

    code, sym = build_with_map()
    shipped = os.path.join(BUILD, "TAXI.COM")
    if os.path.exists(shipped) and open(shipped, "rb").read() != code:
        print("warning: build/TAXI.COM differs from the test build - run ./build.sh")
    data = load_inc("city.inc", "sprites.inc")

    if args.long:
        ok = long_scenario(code, sym, data, args.shots)
        print("ALL OK" if ok else "FAILURES")
        sys.exit(0 if ok else 1)
    ok = lz4_scenario()
    ok = startup_scenario(code, sym, data) and ok
    ok = options_scenario(code, sym, data) and ok
    ok = scenario(code, sym, data, "", args.shots, "default") and ok
    ok = traffic_scenario(code, sym, data, args.shots) and ok
    ok = sound_scenario(code, sym, data) and ok
    ok = shift_scenario(code, sym, data, args.shots) and ok
    print("ALL OK" if ok else "FAILURES")
    sys.exit(0 if ok else 1)


main()
