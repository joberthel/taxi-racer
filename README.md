# Taxi Racer

Top-down taxi game for DOS, written in 16-bit assembly (NASM). The target platform is the Highscreen Handy Organizer (NEC V30 @ 7.15 MHz, 256 KB RAM, CGA mode 6 at 640×200 black and white).

## Build

Requires `nasm` and `mtools`:

```sh
brew install nasm mtools
./build.sh
```

Output: `build/TAXI.COM` and the 360 KB floppy image `build/taxi360.img`.

## Run

Requires [86Box](https://86box.net) in `~/Applications/86Box.app` (override the path with `BOX86=...`) and the DOS 6.22 base images in `vendor/dos622/`. With those in place, `./build.sh` also creates the VMs:

```sh
./run.sh v30    # NEC V30 @ 7.16 MHz, 256 KB (target machine)
./run.sh xt     # IBM XT, 8088 @ 4.77 MHz (worst case)
```

DOS boots and starts the game automatically. ESC quits.
