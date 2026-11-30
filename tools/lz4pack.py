#!/usr/bin/env python3
"""LZ4 raw block compressor (pure Python) and the game's data packer.

LZ4 block format (no frame): a sequence is a token (high nibble = literal
count, low nibble = match length - 4; 15 = more bytes follow, each added,
until one is < 255), the literals, a 16-bit little-endian offset back into
the output (1..65535) and the extra match length bytes. The last sequence
has literals only. The encoder keeps the format's end rules (the last 5
bytes are literals, the last match starts at least 12 bytes before the end),
so the blocks also decode with the reference LZ4 library.

Parsing is optimal for a simplified price model (literal = 1 byte, match =
3 bytes + length bytes): the longest match per position from hash chains,
then a backward dynamic programme over literal / match choices.

In-place decompression: the game moves a block to the end of its output
area (plus a small margin) and decodes it forwards over itself. margin()
computes the smallest safety distance for which the write pointer never
overtakes the unread input.

Relocation: the tables may hold pointers (dw label, e.g. the traffic sprite
descriptors). They are assembled twice, at ORG 0 and at ORG RELOC_ORG; the
words that differ by RELOC_ORG are pointers. Their offsets go into a table
the game uses to add the real address after unpacking.

Usage (build.sh):
  lz4pack.py tables <tables.bin> <tables_hi.bin> <tables.map> <city.inc> <sprites.inc>
                    <out.lz4> <layout.inc>
      Packs the city and sprite tables (assembled at ORG 0 into tables.bin,
      at ORG RELOC_ORG into tables_hi.bin, label offsets from NASM's map
      file). layout.inc holds the constants (equ lines) of the .inc files,
      the block sizes, the label layout of the unpacked tables (label: resb n)
      for an ABSOLUTE section and the relocation table.
  lz4pack.py file <in> <out.lz4> <NAME>
      Packs one file, prints NAME_SIZE / NAME_CSIZE equ lines to stdout.
"""
import re
import sys

MIN_MATCH = 4
MF_LIMIT = 12           # the last match starts at least 12 bytes before the end
LAST_LITERALS = 5       # the last 5 bytes are always literals
MAX_OFFSET = 65535
DEPTH = 96              # hash chain candidates tried per position
RELOC_ORG = 0x4000      # second origin of the tables (relocation detection)


def _common(d, j, i, limit):
    """Length of the common prefix of d[j:] and d[i:], at most limit (j < i;
    the regions may overlap, as an LZ4 match may)."""
    if limit <= 0 or d[j] != d[i]:
        return 0
    k = 1
    while k < limit and d[j:j + 2 * k] == d[i:i + 2 * k]:
        k *= 2
    lo, hi = k, min(2 * k, limit)
    lo = min(lo, limit)
    while lo < hi:                       # d[j:j+lo] equal, d[j:j+hi+1] not known
        mid = (lo + hi + 1) // 2
        if d[j:j + mid] == d[i:i + mid]:
            lo = mid
        else:
            hi = mid - 1
    return lo


def _matches(d):
    """Longest match (length, offset) per position (0, 0 = none)."""
    n = len(d)
    best = [(0, 0)] * n
    chains = {}
    last = n - MF_LIMIT                  # last position a match may start at
    for i in range(n - MIN_MATCH + 1):
        key = d[i:i + MIN_MATCH]
        c = chains.get(key)
        if c is None:
            chains[key] = [i]
            continue
        if i <= last:
            limit = n - LAST_LITERALS - i
            bl, bo = 0, 0
            for j in reversed(c[-DEPTH:]):
                if i - j > MAX_OFFSET:
                    break
                ln = _common(d, j, i, limit)
                if ln > bl:
                    bl, bo = ln, i - j
                    if ln == limit:
                        break
            if bl >= MIN_MATCH:
                best[i] = (bl, bo)
        c.append(i)
    return best


def _len_bytes(n):
    """Extra bytes for a nibble count n (literals or match length - 4)."""
    return 0 if n < 15 else 1 + (n - 15) // 255


def compress(d):
    d = bytes(d)
    n = len(d)
    best = _matches(d)
    INF = float("inf")
    price = [INF] * (n + 1)
    choice = [0] * (n + 1)               # 0 = literal, else match length
    price[n] = 1                         # token of the last literals
    for i in range(n - 1, -1, -1):
        p, ch = price[i + 1] + 1, 0
        ln, off = best[i]
        if ln:
            cands = list(range(MIN_MATCH, min(ln, 40) + 1))
            if ln > 40:
                cands.append(ln)
            for l in cands:
                q = 3 + _len_bytes(l - MIN_MATCH) + price[i + l]
                if q < p:
                    p, ch = q, l
        price[i], choice[i] = p, ch
    out = bytearray()

    def nibble_ext(v):
        v -= 15
        while v >= 255:
            out.append(255)
            v -= 255
        out.append(v)

    i, lit = 0, 0
    while i < n:
        l = choice[i]
        if not l:
            lit += 1
            i += 1
            continue
        off = best[i][1]
        ml = l - MIN_MATCH
        out.append((min(lit, 15) << 4) | min(ml, 15))
        if lit >= 15:
            nibble_ext(lit)
        out += d[i - lit:i]
        out += off.to_bytes(2, "little")
        if ml >= 15:
            nibble_ext(ml)
        i += l
        lit = 0
    out.append(min(lit, 15) << 4)        # last sequence: literals only
    if lit >= 15:
        nibble_ext(lit)
    out += d[n - lit:]
    return bytes(out)


def _sequences(b):
    """Decodes block b; yields (ip, op, lits, off, mlen, ip_next) per sequence
    (ip at the token, op where its literals start, ip_next after it)."""
    ip, op, n = 0, 0, len(b)
    while True:
        t = b[ip]
        p = ip + 1
        lits = t >> 4
        if lits == 15:
            while True:
                v = b[p]
                p += 1
                lits += v
                if v != 255:
                    break
        lit_ip = p
        p += lits
        if p >= n:
            yield ip, op, lit_ip, lits, 0, 0, p
            return
        off = b[p] | b[p + 1] << 8
        p += 2
        ml = t & 15
        if ml == 15:
            while True:
                v = b[p]
                p += 1
                ml += v
                if v != 255:
                    break
        yield ip, op, lit_ip, lits, off, ml + MIN_MATCH, p
        ip, op = p, op + lits + ml + MIN_MATCH


def decompress(b):
    out = bytearray()
    for _, op, lit_ip, lits, off, ml, _ in _sequences(b):
        out += b[lit_ip:lit_ip + lits]
        if ml:
            if not 0 < off <= len(out):
                raise ValueError("bad offset")
            for _ in range(ml):          # (may overlap)
                out.append(out[-off])
    return bytes(out)


def margin(b, n):
    """Smallest margin m such that block b, placed to end m bytes past the
    end of its n-byte output, decodes forwards in place: no output byte is
    written over input that has not been read yet."""
    c, need = len(b), 0
    for ip, op, lit_ip, lits, off, ml, ip_next in _sequences(b):
        # literals: byte k is read (from lit_ip + k) before it is written
        # (to op + k): op + k < S + lit_ip + k + 1, i.e. op - lit_ip <= S
        if lits:
            need = max(need, op - lit_ip)
        # match: its last byte lands at op + lits + ml - 1, the next unread
        # input byte is ip_next
        if ml:
            need = max(need, op + lits + ml - ip_next)
    # S = n - c + m must be >= need (and the end: n - c + m >= n - c)
    return max(0, need - (n - c))


def stats(b):
    """(sequences, literal bytes, match bytes, extra length bytes) of a block."""
    seqs = lits = matches = ext = 0
    for ip, op, lit_ip, nl, off, ml, ip_next in _sequences(b):
        seqs += 1
        lits += nl
        matches += ml
        ext += ip_next - ip - 1 - nl - (2 if ml else 0)
    return seqs, lits, matches, ext


def cycles_8086(b):
    """Rough 8086 clock count of src/lz4.asm for block b: about 205 clocks
    per sequence (token, shifts, offset, segment switch, jumps) plus 17 per
    byte copied by REP MOVSB and 30 per extra length byte. The V30 needs
    fewer clocks for most of these instructions."""
    seqs, lits, matches, ext = stats(b)
    return 205 * seqs + 17 * (lits + matches) + 30 * ext


def xxh32(data, seed=0):
    """xxHash32 (for the LZ4 frame header checksum only)."""
    P1, P2, P3, P4, P5 = 2654435761, 2246822519, 3266489917, 668265263, 374761393
    M = 0xFFFFFFFF

    def rotl(x, r):
        return ((x << r) | (x >> (32 - r))) & M
    n, i = len(data), 0
    if n >= 16:
        v = [(seed + P1 + P2) & M, (seed + P2) & M, seed & M, (seed - P1) & M]
        while i + 16 <= n:
            for k in range(4):
                v[k] = rotl((v[k] + int.from_bytes(data[i:i + 4], "little") * P2) & M, 13) * P1 & M
                i += 4
        h = (rotl(v[0], 1) + rotl(v[1], 7) + rotl(v[2], 12) + rotl(v[3], 18)) & M
    else:
        h = (seed + P5) & M
    h = (h + n) & M
    while i + 4 <= n:
        h = rotl((h + int.from_bytes(data[i:i + 4], "little") * P3) & M, 17) * P4 & M
        i += 4
    while i < n:
        h = rotl((h + data[i] * P5) & M, 11) * P1 & M
        i += 1
    h ^= h >> 15
    h = h * P2 & M
    h ^= h >> 13
    h = h * P3 & M
    return h ^ (h >> 16)


def frame(block):
    """Wraps one block into an LZ4 frame (for the reference 'lz4' tool):
    magic, FLG (version 1, independent blocks), BD (4 MB), header checksum,
    block size, block, end mark."""
    desc = bytes([0x60, 0x70])
    return (b"\x04\x22\x4d\x18" + desc + bytes([xxh32(desc) >> 8 & 0xFF]) +
            len(block).to_bytes(4, "little") + block + bytes(4))


def unframe(f):
    """The block of a one-block LZ4 frame without content size / checksums."""
    assert f[:4] == b"\x04\x22\x4d\x18"
    p = 7 + (8 if f[4] & 8 else 0)
    size = int.from_bytes(f[p:p + 4], "little")
    assert not size >> 31, "stored uncompressed"
    return f[p + 4:p + 4 + size]


# --- data packer ---------------------------------------------------------------
def read_map(path):
    """Labels (name -> value) from a NASM 'map symbols' file."""
    sym = {}
    for line in open(path):
        m = re.match(r"\s+[0-9A-F]+\s+([0-9A-F]+)\s+(\w+)$", line)
        if m:
            sym[m.group(2)] = int(m.group(1), 16)
    return sym


def relocations(lo, hi):
    """Offsets of the words that hold an address (they differ by RELOC_ORG
    between the two assemblies, everything else is identical)."""
    assert len(lo) == len(hi) and RELOC_ORG & 0xFF == 0
    out, i = [], 0
    while i < len(lo):
        if lo[i] == hi[i]:
            i += 1
            continue
        w0 = int.from_bytes(lo[i - 1:i + 1], "little")
        w1 = int.from_bytes(hi[i - 1:i + 1], "little")
        assert i >= 1 and w1 - w0 == RELOC_ORG and w0 < len(lo), f"odd difference at {i}"
        out.append(i - 1)
        i += 1
    return out


def pack_tables(args):
    tbin, tbin_hi, tmap, incs, out_lz4, out_inc = (args[0], args[1], args[2], args[3:-2],
                                                   args[-2], args[-1])
    data = open(tbin, "rb").read()
    relocs = relocations(data, open(tbin_hi, "rb").read())
    sym = read_map(tmap)
    labels, equs = [], []
    for inc in incs:
        for line in open(inc):
            m = re.match(r"(\w+):", line)
            if m:
                labels.append(m.group(1))
            elif re.match(r"\w+\s+equ\s", line):
                equs.append(line.rstrip())
    labels.sort(key=lambda k: sym[k])
    block = compress(data)
    assert decompress(block) == data
    m = margin(block, len(data))
    lines = ["; Generated by tools/lz4pack.py - do not edit.",
             "; Constants of the packed tables (from " + ", ".join(incs) + ")"]
    lines += equs
    lines += ["", f"PACK_SIZE       equ {len(data)}     ; unpacked tables (bytes)",
              f"PACK_CSIZE      equ {len(block)}     ; LZ4 block",
              f"PACK_MARGIN     equ {m}     ; in-place safety distance",
              f"PACK_NRELOC     equ {len(relocs)}     ; pointer words to relocate", "",
              "; Offsets of the pointer words in the unpacked tables (+ their address)",
              "%macro PACKED_RELOCS 0"] + [
              f"        dw {', '.join(map(str, relocs[k:k + 12]))}" for k in range(0, len(relocs), 12)] + [
              "%endmacro", "",
              "; Layout of the unpacked tables (inside an ABSOLUTE section)",
              "%macro PACKED_LAYOUT 0"]
    for k, name in enumerate(labels):
        end = sym[labels[k + 1]] if k + 1 < len(labels) else len(data)
        if k == 0 and sym[name]:
            lines.append(f"        resb {sym[name]}")
        lines.append(f"{name}:" + " " * max(1, 24 - len(name)) + f"resb {end - sym[name]}")
    lines += ["%endmacro", ""]
    open(out_lz4, "wb").write(block)
    open(out_inc, "w").write("\n".join(lines) + "\n")
    print(f"tables: {len(data)} -> {len(block)} bytes ({100 * len(block) / len(data):.1f} %), "
          f"in-place margin {m}, {len(relocs)} pointers")


def pack_file(args):
    src, out, name = args
    data = open(src, "rb").read()
    block = compress(data)
    assert decompress(block) == data
    open(out, "wb").write(block)
    print(f"{name}_SIZE equ {len(data)}")
    print(f"{name}_CSIZE equ {len(block)}")
    print(f"{name.lower()}: {len(data)} -> {len(block)} bytes "
          f"({100 * len(block) / len(data):.1f} %)", file=sys.stderr)


if __name__ == "__main__":
    if len(sys.argv) >= 8 and sys.argv[1] == "tables":
        pack_tables(sys.argv[2:])
    elif len(sys.argv) == 5 and sys.argv[1] == "file":
        pack_file(sys.argv[2:])
    else:
        sys.exit(__doc__)
