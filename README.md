# Taxi Racer

Top-down taxi game for DOS, written in 16-bit assembly (NASM): pick up passengers and take them to named places in time, without crashing. On-screen texts are German.

Target machine: Highscreen Handy Organizer (NEC V30 @ 7.15 MHz, 256 KB RAM, CGA mode 6, 640×200 black and white). 8086 instructions only, about 89 KB of RAM.

## Play

Copy `TAXI.COM` to a DOS machine, or use the (non-bootable) 360 KB floppy image `taxi360.img`, and start `TAXI`. Highscores are saved next to it in `TAXI.HI`.

`TAXI [/INV]`: `/INV` starts with inverted LCD polarity, `/?` shows the usage.

### Controls

| Key | Function |
| --- | --- |
| Enter / Space | Title: start a shift; evaluation: continue |
| ESC | Shift: end early (to the evaluation); title: quit to DOS |
| Up (numpad 7/9 = up + steer) | Accelerate |
| Down (numpad 1/3 = down + steer) | Brake, then reverse |
| Left / Right | Steer (turn rate grows with speed and while the key is held, inverted while reversing) |
| Ctrl / Space | Handbrake: less lateral grip, the taxi drifts |
| H | Horn |
| R | Throw the passenger out (while driving or standing; no pay, counts as a bail-out) |
| M | Sound on / off (mute; silences the speaker at once) |
| 1–9 (title screen) | Sound test: plays jingle, horn, boarding, countdown beep, payout, light crash, heavy crash, bail-out, shift-end fanfare |
| P | Pause / resume (simulation and timers frozen, silent) |
| I | Invert LCD polarity of the viewport (contrast test) |
| F | Toggle the 15 FPS frame limiter (to measure headroom) |

All keys used while driving are letters or Ctrl: on the Handy Organizer the keyboard matrix blocks Space while arrow keys are held (Space as handbrake is for PCs and VMs).

## Build

Requires `nasm`, `mtools` and Python 3 with Pillow:

```sh
brew install nasm mtools          # Ubuntu: sudo apt install nasm mtools
python3 -m venv .venv && . .venv/bin/activate
pip install -r tools/requirements.txt
./build.sh
```

Output: `build/TAXI.COM`, `build/taxi360.img` and `build/city.png` (city map).

With `dos622_client.vhd` and `dos622_boot.img` in `vendor/dos622/` (proprietary, not in git) the build also creates the bootable floppy `build/boot360.img` and VMs for [86Box](https://86box.net) (`~/Applications/86Box.app`, override with `BOX86=...`). Booting the floppy image has not been verified yet.

```sh
./run.sh v30     # NEC V30 @ 7.16 MHz, 256 KB (target machine)
./run.sh xt      # IBM XT, 8088 @ 4.77 MHz (worst case)
./run.sh floppy  # V30 booting build/boot360.img (no hard disk)
```

## Test

`python3 tools/emutest.py` runs the real binary in an emulator (about 20 s) and must pass before every commit. See [docs/TESTING.md](docs/TESTING.md).

## Documentation

- [docs/DESIGN.md](docs/DESIGN.md): game rules, traffic, sound, renderer, physics, data packing
- [docs/TESTING.md](docs/TESTING.md): what the headless test covers
- [docs/HARDWARE_AUDIT.md](docs/HARDWARE_AUDIT.md): static audit and checklist for the real device
