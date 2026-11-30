#!/bin/sh
# Build script: generates the city, sprite and title data, packs it (LZ4),
# assembles TAXI.COM and creates the floppy images and VMs.
#
#   ./build.sh                     -> build/TAXI.COM, build/taxi360.img (data floppy)
#                                     and, with vendor/dos622/, build/boot360.img
#                                     (bootable DOS 6.22 floppy) and the 86Box VMs
#   DOS_IMAGE=dos330.img ./build.sh -> also copy TAXI.COM into an existing DOS image
#   DOS_IMAGE='hdd.img@@32256' ./build.sh   (hard disk image: partition offset in bytes)
set -eu
cd "$(dirname "$0")"

NASM=${NASM:-nasm}
PYTHON=${PYTHON:-python3}
mkdir -p build

if ! "$PYTHON" -c "import PIL" 2>/dev/null; then
    echo "error: Pillow missing (title picture): $PYTHON -m pip install -r tools/requirements.txt" >&2
    exit 1
fi

# City (tiles, metatiles, 64x64 grid) and sprites as NASM data, the city
# map PNG for reviewing the layout, the title picture (CGA memory layout)
"$PYTHON" tools/mkcity.py build/city.inc --map build/city.png
"$PYTHON" tools/mksprites.py build/sprites.inc
"$PYTHON" tools/mktitle.py build/title.bin build/title.png

# Pack: the tables are assembled on their own (at ORG 0, and at ORG 4000h to
# find the pointer words) and LZ4 packed as one block; packed.inc holds their
# constants, label layout and relocations, title.inc the sizes of the title
printf '%%include "city.inc"\n%%include "sprites.inc"\n' > build/tables.asm
"$NASM" -f bin -I build/ --before "ORG 0" --before "[map symbols build/tables.map]" \
    -o build/tables.bin build/tables.asm
"$NASM" -f bin -I build/ --before "ORG 4000h" -o build/tables_hi.bin build/tables.asm
"$PYTHON" tools/lz4pack.py tables build/tables.bin build/tables_hi.bin build/tables.map \
    build/city.inc build/sprites.inc build/tables.lz4 build/packed.inc
"$PYTHON" tools/lz4pack.py file build/title.bin build/title.lz4 TITLE > build/title.inc

"$NASM" -f bin -w+all -w-reloc-abs-word -I build/ -I src/ -l build/taxi.lst \
    --before "[map symbols build/taxi.map]" -o build/TAXI.COM src/taxi.asm
SIZE=$(wc -c < build/TAXI.COM | tr -d ' ')
echo "TAXI.COM: $SIZE Bytes"
"$PYTHON" - <<'EOF'
import re
sym = {}
for line in open("build/taxi.map"):
    m = re.match(r"\s+[0-9A-F]+\s+([0-9A-F]+)\s+(\w+)$", line) or \
        re.match(r"([0-9A-F]{8})\s+(\w+)$", line)
    if m:
        sym[m.group(2)] = int(m.group(1), 16)
seg = (sym["prog_end"] + 15) // 16 * 16             # PSP + .COM + BSS + stack
gfx = sym["GFX_PARAS"] * 16
total = seg + 16 + gfx + 16                          # + 2 memory control blocks
print(f"RAM: program segment {seg} B (64 KB max), graphics segment {gfx} B, "
      f"total {total} B = {total / 1024:.1f} KB (+ DOS environment block)")
assert seg <= 65536 and total <= 200 * 1024, "memory budget exceeded"
EOF

# Speaker test synthesizer (standalone utility)
"$NASM" -f bin -w+all -w-reloc-abs-word -o build/SYNTH.COM src/synth.asm

# Standalone 360 KB data floppy (for A: in 86Box/MartyPC)
rm -f build/taxi360.img
mformat -i build/taxi360.img -C -f 360 -v TAXI ::
mcopy -i build/taxi360.img build/TAXI.COM build/SYNTH.COM ::
echo "build/taxi360.img created"

# Optional: copy into an existing bootable DOS image
if [ -n "${DOS_IMAGE:-}" ]; then
    mcopy -o -i "$DOS_IMAGE" build/TAXI.COM ::TAXI.COM
    echo "TAXI.COM -> $DOS_IMAGE"
fi

# Bootable 360 KB floppy and 86Box VMs with DOS 6.22 (base images in
# vendor/dos622/, not in git: DOS is proprietary, generated images stay in build/)
if [ -f vendor/dos622/dos622_client.vhd ]; then
    vm/mkboot.sh
    # Target machine: NEC V30 @ 7.16 MHz (86Box step closest to the real 7.15 MHz), 256 KB, IBM CGA
    vm/mkvm.sh v30 deskpro necv30 7159092 256
    # Worst-case reference (like MartyPC): IBM XT, 8088 @ 4.77 MHz, 256 KB, IBM CGA
    vm/mkvm.sh xt ibmxt 8088 4772728 256
    # The V30 machine booting from the 360 KB floppy (no hard disk)
    vm/mkvm.sh floppy deskpro necv30 7159092 256 build/boot360.img
else
    echo "vendor/dos622/dos622_client.vhd missing - skipping the bootable floppy and the VMs"
fi
