#!/bin/sh
# Creates an 86Box VM in build/vm/<name>/ with its own DOS 6.22 hard disk (C:)
# that holds TAXI.COM and starts it from AUTOEXEC.BAT.
#
#   vm/mkvm.sh <name> <machine> <cpu_family> <cpu_speed_hz> <mem_kb> [floppy.img]
#
# With a floppy image the VM has no hard disk and boots from A: (360 KB drive).
set -eu
cd "$(dirname "$0")/.."
ROOT=$(pwd)

NAME=$1 MACHINE=$2 CPU_FAMILY=$3 CPU_SPEED=$4 MEM_KB=$5 FLOPPY=${6:-}
BASE_VHD="$ROOT/vendor/dos622/dos622_client.vhd"
VMDIR="$ROOT/build/vm/$NAME"
VHD="$VMDIR/c.vhd"
C="$VHD@@8704"                         # partition 1 starts at sector 17

mkdir -p "$VMDIR"
if [ -z "$FLOPPY" ]; then
cp "$BASE_VHD" "$VHD"

# Remove leftovers from the base image (OpenLNK tools, setup files)
for f in OPENLNK.EXE OPENSVR.EXE TEST_RD.DAT ORACLE.DAT QB_RD.EXE FINSETUP.BAT; do
    mdel -i "$C" "::$f" 2>/dev/null || true
done
for d in RCOPY SETUP ._DOS; do
    mdeltree -i "$C" "::$d" 2>/dev/null || true
done

TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT

# Trimmed CONFIG.SYS to save conventional memory
printf 'FILES=8\r\nBUFFERS=2\r\nSTACKS=0,0\r\nLASTDRIVE=C\r\nSHELL=C:\\COMMAND.COM C:\\ /P /E:160\r\n' > "$TMP/CONFIG.SYS"
printf '@ECHO OFF\r\nPROMPT $P$G\r\nPATH C:\\DOS;C:\\\r\nECHO.\r\nECHO TAXI RACER Testsystem: TAXI startet das Spiel, ESC beendet es.\r\nECHO.\r\nTAXI\r\n' > "$TMP/AUTOEXEC.BAT"

mcopy -o -i "$C" "$TMP/CONFIG.SYS" ::CONFIG.SYS
mcopy -o -i "$C" "$TMP/AUTOEXEC.BAT" ::AUTOEXEC.BAT
mcopy -o -i "$C" build/TAXI.COM build/SYNTH.COM ::
fi

cat > "$VMDIR/86box.cfg" <<CFG
[General]
vid_renderer = qt_software
confirm_exit = 0
confirm_reset = 0

[Machine]
machine = $MACHINE
cpu_family = $CPU_FAMILY
cpu_speed = $CPU_SPEED
cpu_use_dynarec = 0
fpu_type = none
mem_size = $MEM_KB
time_sync = disabled

[Video]
gfxcard = cga

[Storage controllers]
hdc_1 = xta_wdxt150

[Floppy and CD-ROM drives]
fdd_01_type = 525_2dd
fdd_02_type = none
CFG

if [ -n "$FLOPPY" ]; then
    cp "$ROOT/$FLOPPY" "$VMDIR/a.img"
    echo "fdd_01_fn = $VMDIR/a.img" >> "$VMDIR/86box.cfg"
else
    cat >> "$VMDIR/86box.cfg" <<CFG

[Hard disks]
hdd_01_fn = $VHD
hdd_01_parameters = 17, 4, 306, 0, xta
hdd_01_xta_channel = 0
CFG
fi

echo "VM $NAME -> $VMDIR"
