# Hardware audit

Everything the headless test (`tools/emutest.py`, Unicorn) cannot show: timing, the real keyboard matrix, the piezo, the STN panel, DOS on the device. Part A is the static audit of the source (done, results below), part B is the checklist and measurement procedure with a blank results table.

Targets: **Dev** = Highscreen Handy Organizer (NEC V30 @ 7.15 MHz, MS-DOS 5.0 ROM, 7.2" STN), **V30** = 86Box VM `./run.sh v30` (V30 @ 7.16 MHz), **XT** = 86Box VM `./run.sh xt` (8088 @ 4.77 MHz, worst case), optionally **Floppy** = `./run.sh floppy` (V30 booting `build/boot360.img`). 86Box shows black and white swapped compared with the real LCD (known, accepted); the `I` key flips the viewport. Never measure performance in DOSBox.

## A. Static audit (done)

| Check | Method | Result |
| --- | --- | --- |
| Only 8086 instructions | `CPU 8086` at the top of `src/taxi.asm` (NASM refuses 186+ encodings); grep for `pusha`, `popa`, `enter`, `leave`, `bound`, `ins`/`outs`, `movzx`, `imul r,r,imm`, `push imm`, shifts / rotates by an immediate other than 1 (all variable counts go through `CL`) | no hits; `PUSHALL` / `POPALL` macros used |
| No doubly prefixed string instructions | grep for `rep` + segment override, `es:`/`cs:` before `rep`; LZ4 match copy switches `DS` instead of using a prefix (`src/lz4.asm`) | none |
| `MOV SS` / `MOV SP` | grep | the only stack change is `mov sp, stack_top` at startup, inside `CLI`/`STI` (SS is never reloaded; it is the PSP segment of the .COM) |
| `AAM` / `AAD` | grep | two `aam` (HUD digits), assembled with the default base 10 |
| Word alignment / string ops | `ALIGN 2` before the variable blocks; `REP MOVSW` / `STOSW` in the blit, cache and unpack paths | as designed in AGENTS.md |

Error handling of every DOS / BIOS call:

| Call | Where | Handling |
| --- | --- | --- |
| INT 21h/4Ah resize | start | CF -> `mem_error`: German message, exit code 1 (also when DOS gave the .COM less than 64 KB: PSP:2 is checked first) |
| INT 21h/48h allocate | start | CF -> `mem_error` |
| INT 21h/09h, 4Ch | usage, errors, exit | no error possible |
| INT 21h/35h, 25h | `install_handlers`, `shutdown` | cannot fail; vectors 08h, 09h, 23h, 24h restored on every exit path after installation |
| INT 21h/49h free | `shutdown` | result ignored on purpose (exiting anyway; DOS frees the program block, the graphics segment is freed explicitly) |
| INT 10h/0Fh, 00h, 02h, 0Eh | video mode, text | no error codes |
| INT 21h/3Dh open | `hi_load` | CF -> defaults |
| INT 21h/3Fh read | `hi_load` | CF or length != 128 (a 129th byte is requested to detect long files) -> defaults; file closed in every case |
| INT 21h/3Eh close | `hi_load`, `hi_save` | result ignored on read; on write a failing close deletes the file |
| INT 21h/3Ch create | `hi_save` | CF (write-protected disk, read-only file, full directory) -> ignored |
| INT 21h/40h write | `hi_save` | **was unchecked**; now CF or a short write (disk full) -> close and delete the incomplete file (fixed in this audit; test: "disk full") |
| INT 21h/41h delete | `hi_save` | result ignored (nothing sensible to do) |
| INT 24h critical error | own handler, installed while running | answers "fail" (AL = 3), so a write-protected floppy never shows Abort/Retry/Ignore, never ends the program with our vectors installed; restored on exit |
| INT 23h Ctrl-Break | own handler | ignored (the own INT 09h handler does not put keys into the BIOS buffer anyway); restored on exit |

Findings fixed: unchecked write result and a possibly left-over truncated `TAXI.HI` (see above); harness fixes only otherwise. No non-8086 instruction, prefix or `MOV SS` problem found.

Memory: the `.COM` segment uses 57.6 KB (including 2 KB stack and the unpack window), the graphics segment 30.4 KB, in total 88 KB (85.9 KB) plus the DOS environment; the build asserts <= 200 KB. Check `MEM` on the device for what DOS leaves free.

## B. Measurements on the device and in the VMs

Preparation: `./build.sh`; copy `build/TAXI.COM` (or boot `build/boot360.img`, or the 360 KB data floppy `build/taxi360.img`) to the device. Start with `TAXI`. HUD row 21 shows FPS and the blit time of the last second (`F` toggles the 15 FPS frame limiter, so the headroom becomes visible: with the limiter off the FPS shown is the maximum).

Write down the machine, DOS version and free memory (`MEM`) first.

| # | Test | Procedure | Pass criterion |
| --- | --- | --- | --- |
| 1 | FPS, typical | Limiter on, drive 2 min through town (dirty rects, traffic around). Note the FPS field every 10 s. Then limiter off (`F`) and note the maximum. | >= 15 FPS with limiter on; note max with limiter off |
| 2 | FPS, full blit | Drive straight at full speed along a road so the snap camera jumps every second; read FPS and blit time right after a jump and averaged over 1 min | >= 12 FPS (earlier measurement on the device: ~25 FPS with full blits only) |
| 3 | FPS, heavy traffic | Park (or drive slowly) in a crossing near the centre until the HUD shows many cars and pedestrians; 1 min; also with a crash (sparks and particles) | >= 12 FPS, no visible stutter |
| 4 | Keyboard ghosting | Hold Up + Left (and Up + Right) and press H, M, P, Ctrl one at a time, then in pairs; also Space with arrows (known to be blocked on the device). Note every key that does not react. | H, M, P and Ctrl work while steering; list blocked combinations |
| 5 | Piezo audibility | Trigger every effect: jingle (shift start), horn (H), ding-dong (boarding), countdown beeps (last 5 s of a ride), payout, thud (light crash), crash noise (heavy crash), bail-out, fanfare (shift end). Rate each: clear / weak / inaudible. M mutes, P pauses silently. | every effect audible and distinguishable; silent after ESC |
| 6 | STN legibility per sprite | With `I` both ways and at the usual contrast setting: taxi (all 16 angles; drive in circles), passenger waving, running passenger, target frame, sparks, the 3 car types in 4 directions, pedestrians, dust / debris, HUD font, arrow, patience bar, minimap, title picture, highscore list. Rate each: sharp / smeared / unreadable. | HUD digits and the taxi readable at speed; list problems |
| 7 | 15-minute run | Play three full shifts (5 min each) incl. name entry; note FPS at the start and the end, any crash, hang, garbage, drifting sound or timer. Optional: leave the title screen idle for 5 min. | no hang, no crash, FPS does not degrade, clock steady (compare with a watch) |
| 8 | RAM-disk start | Copy `TAXI.COM` to the 365 KB RAM disk, start from there; note the load time (a 33 KB file, the decompression takes ~0.13 s at 7 MHz) and that `TAXI.HI` is created next to the program | starts, list saved on the RAM disk |
| 9 | Write-protected highscore | Write-protect the floppy (or mark `TAXI.HI` read-only with `ATTRIB +R`), finish a shift and enter a name | no DOS prompt, game returns to the title, list shown for this session only |
| 10 | Clean exit | ESC from the title: LCD polarity, text mode, cursor, keyboard (Shift / Ctrl not stuck), system clock, sound (piezo silent, `BEEP` still normal), free memory with `MEM` equals the value before | all as before the start |
| 11 | Options | `TAXI /INV` and `TAXI -inv` start inverted; `TAXI /?` prints the usage; a wrong option prints it and returns errorlevel 1 | as described |
| 12 | Boot floppy | Boot from `build/boot360.img` (Floppy VM or device): German greeting, game starts, ESC leaves to the DOS prompt | boots and starts |

### Results

| # | Dev | V30 | XT | Notes |
| --- | --- | --- | --- | --- |
| 1 FPS typical | | | | |
| 2 FPS full blit | | | | |
| 3 FPS heavy traffic | | | | |
| 4 Keyboard ghosting | | | | |
| 5 Piezo audibility | | | | |
| 6 STN legibility | | | | |
| 7 15-minute run | | | | |
| 8 RAM-disk start | | | | |
| 9 Write-protected highscore | | | | |
| 10 Clean exit | | | | |
| 11 Options | | | | |
| 12 Boot floppy | | | | |

Piezo detail (test 5), one row per effect:

| Effect | Dev | V30 | XT |
| --- | --- | --- | --- |
| Jingle | | | |
| Horn | | | |
| Ding-dong | | | |
| Countdown beep | | | |
| Payout | | | |
| Thud | | | |
| Crash noise | | | |
| Bail-out | | | |
| Shift-end fanfare | | | |

STN detail (test 6), one row per sprite: taxi, passenger waving, passenger running, target frame, sparks, car (sedan / van / compact), pedestrian, particles, HUD font, arrow, patience bar, minimap, title picture, highscore list - columns Dev normal / Dev inverted / 86Box.

Status of this document: part A done by static review and the headless test; part B is **not** executed (no device, no running 86Box in the authoring environment).
