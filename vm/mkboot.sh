#!/bin/sh
# Builds build/boot360.img: a bootable 360 KB (5.25", 40 x 2 x 9) MS-DOS 6.22
# floppy that starts the game. DOS files come from the local, untracked
# vendor/dos622/dos622_client.vhd (partition at byte offset 8704, as in
# vm/mkvm.sh) and the boot sector code from vendor/dos622/dos622_boot.img;
# nothing proprietary is committed, the result stays in build/.
#
# Layout: IO.SYS and MSDOS.SYS are copied first, so they are the first two
# root directory entries and start the data area (what the DOS boot sector
# expects), then COMMAND.COM, CONFIG.SYS, AUTOEXEC.BAT and TAXI.COM.
set -eu
cd "$(dirname "$0")/.."

VHD=vendor/dos622/dos622_client.vhd
BOOT=vendor/dos622/dos622_boot.img
OUT=build/boot360.img
C="$VHD@@8704"
[ -f "$VHD" ] && [ -f "$BOOT" ] || { echo "vendor/dos622 incomplete - no bootable floppy"; exit 0; }
[ -f build/TAXI.COM ] && [ -f build/SYNTH.COM ] || { echo "build/TAXI.COM or SYNTH.COM missing" >&2; exit 1; }

TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT

# Boot sector: the DOS 6.22 code, the BPB replaced by a 360 KB one
# (0Bh..23h: 512 B/sector, 2 sectors/cluster, 1 reserved, 2 FATs, 112 root
# entries, 720 sectors, media FDh, 2 sectors/FAT, 9 sectors/track, 2 heads,
# no hidden sectors); drive number, signature, label etc. stay as they were
dd if="$BOOT" of="$TMP/boot.bin" bs=512 count=1 2>/dev/null
python3 - "$TMP/boot.bin" <<'PY'
import struct, sys
p = sys.argv[1]
b = bytearray(open(p, "rb").read())
b[0x0B:0x24] = struct.pack("<HBHBHHBHHHII", 512, 2, 1, 2, 112, 720, 0xFD, 2, 9, 2, 0, 0)[:0x24 - 0x0B]
open(p, "wb").write(b)
PY

rm -f "$OUT"
mformat -C -f 360 -v TAXIBOOT -B "$TMP/boot.bin" -i "$OUT" ::
for f in IO.SYS MSDOS.SYS COMMAND.COM; do
    mcopy -i "$C" "::$f" "$TMP/$f"
done
mcopy -i "$OUT" "$TMP/IO.SYS" "$TMP/MSDOS.SYS" ::
mattrib -i "$OUT" +s +h +r ::IO.SYS ::MSDOS.SYS
mcopy -i "$OUT" "$TMP/COMMAND.COM" ::

printf 'FILES=8\r\nBUFFERS=2\r\nSTACKS=0,0\r\nSHELL=A:\\COMMAND.COM A:\\ /P /E:128\r\n' > "$TMP/CONFIG.SYS"
printf '@ECHO OFF\r\nPROMPT $P$G\r\nPATH A:\\\r\nECHO.\r\nECHO TAXI RACER - Willkommen zur Schicht! Das Spiel startet...\r\nECHO.\r\nTAXI\r\n' > "$TMP/AUTOEXEC.BAT"
mcopy -i "$OUT" "$TMP/CONFIG.SYS" "$TMP/AUTOEXEC.BAT" build/TAXI.COM build/SYNTH.COM ::

echo "$OUT created:"
mdir -a -i "$OUT" ::
minfo -i "$OUT" :: | sed -n 1,12p
