#!/bin/sh
# Starts a prepared 86Box VM:  ./run.sh v30   |   ./run.sh xt
set -eu
cd "$(dirname "$0")"
VM=${1:-v30}
DIR="$(pwd)/build/vm/$VM"
[ -f "$DIR/86box.cfg" ] || { echo "VM '$VM' missing - run ./build.sh first" >&2; exit 1; }
BOX=${BOX86:-$HOME/Applications/86Box.app}
open -n "$BOX" --args -P "$DIR"
