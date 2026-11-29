#!/bin/sh
# Build script: generates the city data, assembles TAXI.COM and copies it into a test image.
#
#   ./build.sh                     -> build/TAXI.COM + build/taxi360.img (empty 360 KB floppy)
#   DOS_IMAGE=dos330.img ./build.sh -> also copy TAXI.COM into an existing DOS 3.30 image
#   DOS_IMAGE='hdd.img@@32256' ./build.sh   (hard disk image: partition offset in bytes)
set -eu
cd "$(dirname "$0")"

NASM=${NASM:-nasm}
PYTHON=${PYTHON:-python3}
mkdir -p build

# Test city (tiles, metatiles, 64x64 grid) and taxi sprites as NASM data
# City map PNG for reviewing the layout (needs Pillow, optional)
if "$PYTHON" -c "import PIL" 2>/dev/null; then
    "$PYTHON" tools/mkcity.py build/city.inc --map build/city.png
else
    echo "note: Pillow missing, skipping build/city.png (pip install -r tools/requirements.txt)"
    "$PYTHON" tools/mkcity.py build/city.inc
fi
"$PYTHON" tools/mksprites.py build/sprites.inc

"$NASM" -f bin -w+all -w-reloc-abs-word -I build/ -l build/taxi.lst -o build/TAXI.COM src/taxi.asm
SIZE=$(wc -c < build/TAXI.COM | tr -d ' ')
echo "TAXI.COM: $SIZE Bytes"

# Standalone 360 KB data floppy (for A: in 86Box/MartyPC)
rm -f build/taxi360.img
mformat -i build/taxi360.img -C -f 360 -v TAXI ::
mcopy -i build/taxi360.img build/TAXI.COM ::TAXI.COM
echo "build/taxi360.img created"

# Optional: copy into an existing bootable DOS image
if [ -n "${DOS_IMAGE:-}" ]; then
    mcopy -o -i "$DOS_IMAGE" build/TAXI.COM ::TAXI.COM
    echo "TAXI.COM -> $DOS_IMAGE"
fi

# 86Box VMs with DOS 6.22 (base images in vendor/dos622/, not in git)
if [ -f vendor/dos622/dos622_client.vhd ]; then
    # Target machine: NEC V30 @ 7.16 MHz (86Box step closest to the real 7.15 MHz), 256 KB, IBM CGA
    vm/mkvm.sh v30 deskpro necv30 7159092 256
    # Worst-case reference (like MartyPC): IBM XT, 8088 @ 4.77 MHz, 256 KB, IBM CGA
    vm/mkvm.sh xt ibmxt 8088 4772728 256
else
    echo "vendor/dos622/dos622_client.vhd missing - skipping VMs"
fi
