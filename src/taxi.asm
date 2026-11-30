; =============================================================================
;  TAXI RACER (DOS / NEC V30 / CGA mode 6)
; -----------------------------------------------------------------------------
;  - .COM program, NASM:  nasm -f bin -I build/ -o TAXI.COM src/taxi.asm
;  - Screen: 448x176 viewport (left), static cockpit HUD (right + bottom)
;  - World: 64x64 metatiles of 4x4 base tiles (32x16 px) = 8192x4096 px
;  - Sliding tile cache: 480x192 px (15x12 tiles) 1 bpp ring buffer in its own
;    segment; only the tile column/row crossed by the camera is redrawn
;  - Taxi: 16 angles x 4 pre-shifts (2 px steps), AND mask + OR ink,
;    composited into the tile cache (save-under), then blitted
;  - Blit: full viewport (2 passes, REP MOVSW) when the camera moved,
;    otherwise only the dirty rectangle around the old and new taxi
;  - Physics at 30 Hz: 8.8 velocity, 16.16 position, byte heading, IMUL
;    projection onto the heading, shift damping, axis-separated collision
;  - INT 08h: PIT channel 0 at 120 Hz, BIOS chaining at 18.2 Hz
;  - INT 09h: 128-byte key state array (00h/FFh) + press latch, E0/E1, XT ack
;  - Game loop: 480 passengers wait (blink) around the city, no arrow ->
;    boarding when stopped next to one -> drive to one of 32 named destinations (blinking target frame,
;    16-direction HUD arrow, countdown) -> payout with time bonus
;  - Crashes with a passenger cost fare, tip and patience; at patience 0 or
;    when the time runs out the passenger gets out unpaid and runs off
;  - Overlays (passenger, target frame; crash sparks above the taxi):
;    byte-aligned, composited into the tile cache below the taxi; their
;    rectangle is blitted when they change
;  - Traffic: SoA pools of 10 AI cars, 16 pedestrians, 16 particles, spawned
;    just outside the viewport; cars follow the lane bits of the tiles and
;    reserve tiles, the taxi collides with them (AABB -> crash penalties);
;    pre-shifted sprites clipped into the tile cache, dirty-rect blits
;  - HUD minimap of the road network with blinking taxi / destination marker
;  - Sound: PC speaker (PIT channel 2) driven from the 120 Hz ISR, an SFX
;    layer with priorities over a music layer (priority 1), note tables
;    (divisor, ticks) of 3200..4500 Hz; M mutes, P pauses
;  - Title screen (packed 1-bpp picture unpacked straight into VRAM) with the
;    highscore list; a shift lasts SHIFT_SECS of game time (clock in the HUD),
;    then an evaluation screen and, for a top-10 result, name entry; the list
;    is kept in TAXI.HI next to the program (INT 21h, own INT 24h handler)
;  - City and sprite tables are LZ4 packed in the .COM and unpacked in place
;    at startup (src/lz4.asm, tools/lz4pack.py)
;  - Command line: /INV (or -INV) starts with inverted LCD polarity
;  - ESC ends the shift (evaluation) or, on the title screen, quits cleanly
;    (speaker, PIT, vectors, video mode, BDA keyboard state, memory)
; =============================================================================

        CPU 8086
        BITS 16
        ORG 100h

%include "packed.inc"                   ; packed tables: constants, sizes, layout
%include "title.inc"                    ; packed title picture: sizes

; --- Constants ----------------------------------------------------------------
PIT_DIVISOR     equ 9943                ; 1,193,182 / 9943 = 120.00 Hz
PIT_PER_TENTH   equ 119                 ; PIT counts per 0.1 ms (119.3)
STACK_SIZE      equ 2048
VRAM_SEG        equ 0B800h
BDA_SEG         equ 0040h

; World
TILE_W          equ 32
TILE_H          equ 16
MAP_BLOCKS      equ 64
WORLD_W         equ MAP_BLOCKS * 4 * TILE_W     ; 8192 px
WORLD_H         equ MAP_BLOCKS * 4 * TILE_H     ; 4096 px
ATTR_SOLID      equ 40h
ATTR_SOFT       equ 80h                 ; rough ground: slow + rumble
ATTR_WALK       equ 20h                 ; with SOFT: light rough ground (median, bushes)

; Viewport on screen
VP_W            equ 448
VP_H            equ 176
VP_WB           equ VP_W / 8            ; 56 bytes per line
VP_XB           equ 2                   ; byte column (even)
VP_Y            equ 4                   ; first scanline (must be even)
VP_VRAM         equ (VP_Y / 2) * 80 + VP_XB

; Sliding tile cache (ring buffer in both directions)
CACHE_TW        equ 15                  ; tiles (480 px)
CACHE_TH        equ 12                  ; tiles (192 lines)
CACHE_PITCH     equ CACHE_TW * TILE_W / 8               ; 60 bytes
CACHE_LINES     equ CACHE_TH * TILE_H                   ; 192
CACHE_BYTES     equ CACHE_PITCH * CACHE_LINES           ; 11520
CACHE_TROW      equ CACHE_PITCH * TILE_H                ; bytes per tile row
CACHE_PARAS     equ (CACHE_BYTES + 15) / 16
%if CACHE_TW < VP_W / TILE_W + 1 || CACHE_TH < VP_H / TILE_H + 1
  %error "tile cache too small for the viewport"
%endif
%if CACHE_LINES > 255 || CACHE_PITCH > 255
  %error "cache dimensions must fit 8-bit DIV"
%endif

CAM_MAX_X       equ WORLD_W - VP_W
CAM_MAX_Y       equ WORLD_H - VP_H
START_X         equ (30 * 4 + 2) * TILE_W   ; junction near the map centre
START_Y         equ (30 * 4 + 2) * TILE_H

; Snap camera: recentre (ahead of the taxi) once it leaves the inner zone
SNAP_MARGIN_X   equ 40
SNAP_MARGIN_Y   equ 16
LEAD_X          equ 128                 ; camera lead in px at full heading
LEAD_Y          equ 48                  ; ... and in lines

; Taxi sprite: raw 40x16, pre-shifted to 48 px (6 bytes) in 2 px steps.
; Per frame and line: 6 keep bytes (AND), then 6 ink bytes (OR).
SPR_W           equ 40
SPR_H           equ 16
SPR_RAW         equ SPR_W / 8           ; raw bytes per line
SPR_BYTES       equ SPR_RAW + 1         ; pre-shifted bytes per line (even)
SPR_ANCHOR_X    equ 20                  ; sprite pixel at the taxi position
SPR_ANCHOR_Y    equ 8
SPR_FRAME       equ SPR_H * 2 * SPR_BYTES       ; 192 bytes
SPR_ANGLES      equ 16
SPR_SHIFTS      equ 4
%if SPR_BYTES & 1 || SPR_H * 2 != 32
  %error "sprite: SPR_BYTES must be even, col_test assumes SPR_H = 16"
%endif

; Physics (one step = 4 ticks = 30 Hz). Velocities in 8.8 isotropic px
; per step (1 unit = 1 horizontal pixel); screen y = iso y * ASPECT_Y / 256.
PHYS_TICKS      equ 4
MAX_STEPS       equ 8
ASPECT_Y        equ 102                 ; pixels are ~2.5x taller than wide
ACCEL           equ 38h                 ; terminal speed = ACCEL * 32 = 7 px/step
REVERSE         equ 20h
BRAKE           equ 0C0h
STOP_EPS        equ 18h                 ; coasting below this -> stand still
TURN_MAX        equ 6                   ; heading units (of 256) per step
TURN_HB         equ 8                   ; ... with the handbrake
TURN_START      equ 2                   ; first step of a key press, then +1 per step
ASSIST_MIN      equ 200h                ; lane assist above this forward speed
SHAKE_MIN       equ 100h                ; impact speed for shake + crash count
SHAKE_FRAMES    equ 2
SHAKE_PX        equ 2
RUMBLE_MIN      equ 20h                 ; |v_fwd| above which rough ground rumbles

FRAME_TICKS     equ 8                   ; frame limiter: 120 / 8 = 15 FPS

; Game: passenger state machine
ST_WAVING       equ 0                   ; passenger waits (blinks) on the sidewalk
ST_BOARDING     equ 1                   ; taxi stopped next to them: getting in
ST_IN_TAXI      equ 2                   ; drive to the destination (frame blinks)
ST_DROPOFF      equ 3                   ; paid, passenger stands at the destination
ST_BAIL_OUT     equ 4                   ; unpaid, passenger gets out and runs off
NEAR_PX         equ 24                  ; stop within this distance (px / lines)
SLOW_V          equ 60h                 ; |vx|, |vy| below this = nearly standing
BOARD_TICKS     equ 60                  ; 0.5 s getting in
DROP_TICKS      equ 120                 ; 1 s getting out
NUM_WAIT        equ 480                 ; passengers waiting around the city
SPAWN_MIN       equ 450                 ; new one this far from the taxi (off screen)
OV_WAIT         equ 7                   ; slots 1..7: waiting passengers
OV_FX           equ 8                   ; slot 8: sparks (drawn above the taxi)
OV_SLOTS        equ 9                   ; slot 0: target / passenger getting in or out
DEST_MIN        equ 500                 ; destination: at least this far away
TRIP_SHORT      equ 1800                ; shorter / at least this long: announced as
TRIP_LONG       equ 4500                ;   a short / long trip
FARE_BASE       equ 3                   ; fare = 3 + d / 128 dollars
TIME_BASE       equ 10                  ; time = 10 + d * 3 / 256 seconds
BLINK_BIT       equ 16                  ; tick bit: toggle every 16 ticks = 3.75 Hz
MAX_OV_BYTES    equ FRM_WB * FRM_H      ; largest overlay (save-under buffer)
%define S0(f) (ov_slots + (f) - ov_ptr) ; field f of overlay slot 0
%define FX(f) (ov_slots + OV_FX * OV_SIZE + (f) - ov_ptr)      ; ... of the sparks slot
TEXT_LEN        equ 20                  ; HUD text fields (destination, message)

; Crashes: impact = |dvx| + |dvy| of the bounces in one physics step (8.8;
; a head-on bounce at speed v changes it by 1.5 v)
HIT_LIGHT       equ 300h                ; >= 2 px/step head-on: fare -19 %, patience -12
HIT_HEAVY       equ 800h                ; >= 5.3 px/step head-on (76 % top speed):
                                        ;   also tip halved, patience -25, sparks
CRASH_COOL      equ 60                  ; ticks (0.5 s) without a further penalty
PAT_MAX         equ 100                 ; patience at boarding
PAT_LIGHT       equ 12
PAT_HEAVY       equ 25
SPARK_TICKS     equ 30                  ; sparks visible for ~4 frames (0.25 s)
SPK_DX          equ 20                  ; impact point: taxi edge (px / lines)
SPK_DY          equ 8
BAIL_TICKS      equ 180                 ; 1.5 s running off
BAIL_OFF_X      equ 16                  ; start next to the taxi (px / lines)
BAIL_OFF_Y      equ 10

; Traffic (SoA pools, one AI step every second physics step = 15 Hz)
NCAR            equ 6                   ; AI cars
NPED            equ 16                  ; pedestrians
NPART           equ 16                  ; particles (power of 2)
NBOB            equ NCAR + NPED + NPART ; sprite slots: cars, pedestrians, particles
BOB_PED         equ NCAR
BOB_PART        equ NCAR + NPED
KEEP_X          equ 128                 ; despawn beyond the viewport + this (px)
KEEP_Y          equ 64                  ; ... (lines)
WAIT_MAX        equ 45                  ; AI steps (3 s) blocked: gone if out of sight
WAIT_KILL       equ 150                 ; 10 s blocked by other cars: gone anyway
STUN_STEPS      equ 30                  ; a car stands 2 s after the taxi hit it,
STUN_LOOK_X     equ 16                  ;   counted from when this much room is ahead
STUN_LOOK_Y     equ 8                   ;   (px / lines)
HORN_X          equ 160                 ; cars this close to the taxi hear the horn
HORN_Y          equ 72                  ;   (px / lines)
SWERVE_STEPS    equ 15                  ; they swerve for 1..2 s,
SWERVE_X        equ 6                   ;   this far off the lane centre (px / lines;
SWERVE_Y        equ 4                   ;   the box stays inside its tile)
GAP_X           equ 4                   ; cars stop this far before the taxi
GAP_Y           equ 2                   ;   (px / lines)
PED_V           equ 0180h               ; walking speed, 8.8 px per AI step (22 px/s)
PED_VV          equ PED_V * ASPECT_Y / 256      ; ... vertically in lines
FLEE_X          equ 24                  ; pedestrians run from the taxi within
FLEE_Y          equ 10                  ;   this margin around its box
FLEE_STEPS      equ 15                  ; ... for 1 s at double speed
VIEW_MX         equ 24                  ; sprites drawn only with the anchor this
VIEW_MY         equ 12                  ;   close to the viewport (px / lines)
DUST_V          equ 200h                ; dust behind the taxi above this |v_fwd|
DUST_LAT        equ 0C0h                ;   when sliding (|v_lat|) or on rough ground
DUST_LIFE       equ 6                   ; AI steps
DEBRIS_LIFE     equ 5
PART_DUST       equ 0                   ; particle kinds = first sprite frame
PART_DEBRIS     equ 3
%if NPART & (NPART - 1) || NBOB & 1
  %error "NPART must be a power of 2, NBOB even"
%endif

; Graphics segment (allocated): tile cache ring, pre-shifted taxi, the
; pre-shifted traffic sprites as (keep, ink) pairs, then the packed title
; picture (copied there at startup, unpacked into VRAM for every screen)
TAXI_GFX_OFF    equ CACHE_BYTES
AI_GFX_OFF      equ TAXI_GFX_OFF + SPR_ANGLES * SPR_SHIFTS * SPR_FRAME
TITLE_GFX_OFF   equ AI_GFX_OFF + AI_GFX_BYTES
GFX_PARAS       equ (TITLE_GFX_OFF + TITLE_CSIZE + 15) / 16
%if TITLE_SIZE != 8192 + 8000 || PACK_SIZE < TITLE_CSIZE + PACK_CSIZE + 2
  %error "packed data: unexpected sizes"
%endif
BOB_SAVE_BYTES  equ NCAR * CAR_SAVE + NPED * PED_SAVE + NPART * PART_SAVE

; HUD arrow position (bytes / scanlines)
ARW_XB          equ 67
ARW_Y           equ 56
; HUD patience bar (row 11): 2 px frame, 2 px gap, 100 px fill (1 px per
; point), 2 px gap, 2 px frame = pixels 532..639 (bytes 66..79)
PAT_XB          equ 66
PAT_WB          equ 14
PAT_Y           equ 11 * 8 + 1          ; top frame line (then 4 fill lines, frame)
; HUD minimap: section of 16 x 16 metatiles, 8 px x 4 lines each, framed (2 px / 1 line, 2 px / 1 line gap), rows 12..20
MM_XB           equ 62
MM_WB           equ 16
MM_Y            equ 99                  ; first map line (frame at 97, 164)
MM_W            equ 128
MM_H            equ 64
MM_CELLS        equ 16                  ; metatiles per side
MM_EDGE         equ 4                   ; taxi this close to the border: new section
%if PAT_XB & 1 || PAT_WB & 1
  %error "patience bar must be word aligned"
%endif

; Sound (PIT channel 2 -> PC speaker / piezo). The piezo of the device
; is quiet at low pitch: only plain steady tones of 3200..4500 Hz, at least
; 6 ticks long, with rests of at least 4 ticks; the macros refuse anything else.
PIT_HZ          equ 1193182
SND_MIN_HZ      equ 3200
SND_MAX_HZ      equ 4500
SND_BIOS_DIV    equ 0533h               ; BIOS beep divisor (896 Hz), left at exit
WARN_SECS       equ 5                   ; beep every second for the last 5 s
; Priorities 0..255: 0 = silent, 1 = music; an SFX starts if no SFX plays or
; its priority is >= the running one's (equal ones restart), else it is
; dropped. While an SFX plays the music layer holds its position and
; continues where it stopped when the SFX ends.
PRIO_MUSIC      equ 1
PRIO_HORN       equ 30
PRIO_BOARD      equ 40
PRIO_WARN       equ 50
PRIO_PAY        equ 60
PRIO_THUD       equ 80
PRIO_CRASH      equ 100
PRIO_BAIL       equ 120
; Sound layer (snd_sfx, snd_mus): next note, current divisor (0 = rest),
; ticks left of the note, priority.
L_PTR           equ 0
L_DIV           equ 2
L_LEFT          equ 4
L_PRIO          equ 6
L_SIZE          equ 8

; Scancodes (set 1)
SC_ESC          equ 01h
SC_I            equ 17h
SC_R            equ 13h
SC_P            equ 19h
SC_F            equ 21h
SC_H            equ 23h
SC_M            equ 32h
SC_CTRL         equ 1Dh                 ; left/right (E0 1D)
SC_SPACE        equ 39h
SC_HOME         equ 47h                 ; numpad 7: up-left
SC_UP           equ 48h
SC_PGUP         equ 49h                 ; numpad 9: up-right
SC_LEFT         equ 4Bh
SC_RIGHT        equ 4Dh
SC_END          equ 4Fh                 ; numpad 1: down-left
SC_DOWN         equ 50h
SC_PGDN         equ 51h                 ; numpad 3: down-right

; HUD text layout (8x8 cells)
HUD_COL         equ 60                  ; labels
HUD_VAL         equ 72                  ; values
CLOCK_COL       equ HUD_COL + 7         ; shift clock "mm:ss" in row 0

; Shift, title / evaluation screens, highscores
SHIFT_SECS      equ 300                 ; a shift: 5 minutes of game time
KEY_DELAY       equ 90                  ; ticks keys are ignored after a shift
PANEL_COL       equ 44                  ; text panel of the title picture:
PANEL_W         equ 34                  ;   columns 44..77,
PANEL_ROW       equ 8                   ;   rows 8..21
HI_N            equ 10                  ; highscore entries
HI_NAME         equ 8                   ; name characters (A-Z, 0-9)
HI_ENT          equ HI_NAME + 4         ; entry: name, dw money, dw rides
HI_HEAD         equ 6                   ; file: 'TXHI', version, count,
HI_FILE         equ HI_HEAD + HI_N * HI_ENT + 2     ; entries, checksum (128)
HI_VERSION      equ 1
PATH_MAX        equ 80                  ; program path + "TAXI.HI"
SC_BKSP         equ 0Eh
SC_ENTER        equ 1Ch                 ; (also numpad Enter, E0 1C)
FIELD_SIZE      equ 12                  ; HUD number field (see FIELD)
NUM_FIELDS      equ 7
%if HI_FILE != 128 || (HI_HEAD + HI_NAME) & 1
  %error "highscore file layout"
%endif
%if SHIFT_SECS / 60 > 9 || SHIFT_SECS % 60
  %error "shift length: whole minutes, at most 9 (title text)"
%endif

%define AT(row, col) (((row) << 8) | (col))

; 8086 replacement for PUSHA/POPA (the XT's 8088 has no 186 instructions:
; 60h/61h decode as JO/JNO there, C0h/C1h shifts as RET)
%macro PUSHALL 0
        push ax
        push cx
        push dx
        push bx
        push bp
        push si
        push di
%endmacro
%macro POPALL 0
        pop  di
        pop  si
        pop  bp
        pop  bx
        pop  dx
        pop  cx
        pop  ax
%endmacro

; =============================================================================
;  Start
; =============================================================================
start:
        cld
        ; --- Enough memory for the whole segment? (PSP:02h = first segment
        ; beyond our block; DOS may give a .COM less than 64 KB) ---
        mov  ax, [2]
        mov  bx, cs
        sub  ax, bx                     ; paragraphs we own
        mov  bx, prog_end + 15
        mov  cl, 4
        shr  bx, cl                     ; paragraphs we need
        cmp  ax, bx
        jb   mem_error

        ; --- Own stack: above the unpacked tables and the in-place window ---
        cli
        mov  sp, stack_top
        sti

        call parse_args                 ; /INV; bad option: usage and exit

        ; --- Shrink memory block to program size (ES = PSP) ---
        mov  ah, 4Ah
        mov  bx, prog_end + 15
        mov  cl, 4
        shr  bx, cl
        int  21h
        jc   mem_error

        ; --- Allocate the graphics segment (tile cache, sprites, title) ---
        mov  ah, 48h
        mov  bx, GFX_PARAS
        int  21h
        jc   mem_error
        mov  [cache_seg], ax

        call unpack_data                ; tables in place, title -> graphics segment

        ; --- Zero BSS (excluding the stack) ---
        mov  di, bss_start
        mov  cx, stack_bottom - bss_start
        xor  al, al
        rep  stosb

        call build_row_lut
        call build_cache_row
        call build_taxi_gfx
        call build_ai_gfx
        mov  word [lfsr], 0ACE1h
        cmp  byte [opt_inv], 0
        je   .ninv
        mov  byte [inv_mode], 1         ; /INV: like pressing I
        call invert_gfx
.ninv:
        ; --- Save video mode, set CGA mode 6 ---
        mov  ah, 0Fh
        int  10h
        mov  [old_video_mode], al

        mov  ax, 0006h
        int  10h
        mov  dx, 3D8h
        mov  al, 1Eh                    ; graphics | b/w | video on | 640 px
        out  dx, al

        call install_handlers           ; INT 08h, 09h, 23h, 24h
        call hi_path_init
        call hi_load

; Title screen -> shift (main loop) -> evaluation -> title ...
title:
        call title_screen               ; CF = 1: ESC
        jc   quit
        call shift_init

; =============================================================================
;  Main loop
; =============================================================================
main_loop:
        ; --- frame limiter (HLT until the next timer tick) ---
        cmp  byte [cap_off], 0
        jne  .go
.limit: mov  ax, [tick_lo]
        sub  ax, [frame_tick]
        cmp  ax, FRAME_TICKS
        jae  .go
        sti
        hlt
        jmp  .limit
.go:
frame_start:                            ; (hook for the emulator test)
        mov  ax, [tick_lo]
        mov  bx, ax
        sub  bx, [frame_tick]
        mov  [frame_ticks], bx
        mov  [frame_tick], ax

        call handle_toggles
        cmp  byte [paused], 0
        jne  .frozen                    ; pause: no simulation, still drawn
        call simulate                   ; taxi physics + traffic steps
        call game_update
        call update_camera
        call assign_waiting
        call ai_frame                   ; spawn / despawn, sprite list

.frozen:
        call read_timer
        mov  [t0_tick], ax
        mov  [t0_count], bx
        call update_cache
        call ov_draw_all                ; overlays below the taxi
        call bob_draw_all               ; traffic and particles, too
        call sprite_draw
        call fx_draw                    ; sparks above it
        call elapsed_tenths
        cmp  ax, [cache_peak]
        jbe  .nopeak
        mov  [cache_peak], ax
.nopeak:

        call wait_vsync

        call read_timer
        mov  [t0_tick], ax
        mov  [t0_count], bx
        call blit_frame
        call elapsed_tenths
        mov  [blit_time], ax

        call fx_restore                 ; clean background for the next frame
        call sprite_restore             ; (reverse order of drawing)
        call bob_restore_all
        call ov_restore_all

        call update_hud

        inc  word [fps_frames]
        mov  al, [key_hit + SC_ESC]     ; latched: short taps count too
        or   al, [shift_over]           ; shift clock ran out
        jz   main_loop

        call shift_end                  ; evaluation, name entry, TAXI.HI
        jmp  title

quit:   call shutdown
        mov  ax, 4C00h
        int  21h

mem_error:
        call spk_off                    ; (nothing of ours plays yet; be safe)
        mov  dx, msg_mem_error
        mov  ah, 09h
        int  21h
        mov  ax, 4C01h
        int  21h

; Command line (PSP:80h): /INV or -INV in any case -> opt_inv (inverted LCD
; polarity, like the key I); /? -> usage, exit code 0; anything else ->
; usage, exit code 1. Runs before memory, vectors or video are touched.
parse_args:
        mov  si, 81h
        mov  dl, [80h]
        xor  dh, dh
        add  dx, si                     ; DX = end of the tail
.ws:    call .next
        jc   .r
        test al, al
        jz   .ws                        ; blanks between options
        cmp  al, '/'
        je   .opt
        cmp  al, '-'
        jne  .bad
.opt:   call .next
        cmp  al, '?'
        je   .help
        cmp  al, 'I'
        jne  .bad
        call .next
        cmp  al, 'N'
        jne  .bad
        call .next
        cmp  al, 'V'
        jne  .bad
        call .next                      ; then a blank or the end
        jc   .inv
        test al, al
        jnz  .bad
.inv:   mov  byte [opt_inv], 1
        jmp  .ws
.r:     ret
.help:  call .next
        jc   .h0
        test al, al
        jnz  .bad
.h0:    mov  bx, 4C00h
        jmp  .usage
.bad:   mov  bx, 4C01h
.usage: mov  dx, msg_usage
        mov  ah, 09h
        int  21h
        mov  ax, bx
        int  21h
; next character -> AL (upper case; 0 = blank), CF = 1 at the end
.next:  cmp  si, dx
        jae  .end
        lodsb
        cmp  al, 13
        je   .end
        cmp  al, ' '
        je   .blank
        cmp  al, 9
        je   .blank
        cmp  al, 'a'
        jb   .c
        cmp  al, 'z'
        ja   .c
        sub  al, 'a' - 'A'
.c:     clc
        ret
.blank: xor  al, al
        clc
        ret
.end:   xor  al, al
        stc
        ret

; Unpack the tables in place and park the packed title picture in the
; graphics segment. The packed blocks lie at unpack_base (title, then
; tables); the tables block is moved to the end of its output area plus
; PACK_MARGIN (backwards: the areas overlap, the destination is higher) and
; decoded forwards over itself; the margin (tools/lz4pack.py) keeps the
; output from overtaking the unread input. -> ES = DS
unpack_data:
        mov  es, [cache_seg]
        mov  si, title_lz4
        mov  di, TITLE_GFX_OFF
        mov  cx, TITLE_CSIZE
        rep  movsb
        push ds
        pop  es
        mov  si, tables_lz4 + PACK_CSIZE - 1
        mov  di, unpack_base + PACK_SIZE + PACK_MARGIN - 1
        mov  cx, PACK_CSIZE
        std
        rep  movsb
        cld
        mov  si, unpack_base + PACK_SIZE + PACK_MARGIN - PACK_CSIZE
        mov  di, unpack_base
        mov  cx, PACK_CSIZE
        call lz4_unpack
        mov  si, pack_relocs            ; pointers in the tables: + their address
        mov  cx, PACK_NRELOC
        jcxz .r
.rl:    lodsw
        mov  bx, ax
        add  word [unpack_base + bx], unpack_base
        loop .rl
.r:     ret

%include "lz4.asm"

; New shift: shift state zeroed, taxi at the start, passengers placed, HUD
; and minimap drawn, start jingle
shift_init:
        push ds
        pop  es
        mov  di, shift_bss
        mov  cx, stack_bottom - shift_bss
        xor  al, al
        rep  stosb
        mov  si, fld_account            ; HUD number fields: redraw all digits
        mov  cx, NUM_FIELDS
.f:     lea  di, [si + 4]
        mov  ax, 0FFFFh
        stosw
        stosw
        stosw
        stosw
        add  si, FIELD_SIZE
        loop .f
        mov  byte [mk_taxi], 0          ; minimap markers not drawn
        mov  byte [mk_dest], 0

        mov  word [pos_x], START_X
        mov  word [pos_y], START_Y
        call get_heading
        mov  byte [modes_dirty], 1
        mov  byte [arrow_shown], 0FFh   ; force first arrow draw
        mov  byte [pat_shown], 0FFh     ; ... and patience bar (with frame)
        mov  word [shift_left], SHIFT_SECS
        mov  word [clock_shown], 0FFFFh
        call init_overlays
        call init_passengers
        mov  byte [force_full], 1

        call cls
        call draw_frame
        call draw_static_text
        call draw_minimap
        call clear_keys
        mov  si, snd_jingle             ; start of the shift (music layer)
        call snd_play

        mov  ax, [tick_lo]
        mov  [sim_tick], ax
        mov  [frame_tick], ax
        mov  [fps_tick], ax
        mov  [g_last], ax
        ret


; =============================================================================
;  Hardware takeover & exit
; =============================================================================
install_handlers:
        ; INT 23h (Ctrl-Break: ignored) and INT 24h (critical errors such as
        ; a write-protected floppy: "fail" the DOS call instead of the
        ; Abort/Retry/Ignore prompt, which could end the program with our
        ; vectors still installed)
        mov  ax, 3523h
        int  21h
        mov  [old_int23], bx
        mov  [old_int23 + 2], es
        mov  dx, isr_break
        mov  ax, 2523h
        int  21h
        mov  ax, 3524h
        int  21h
        mov  [old_int24], bx
        mov  [old_int24 + 2], es
        mov  dx, isr_crit
        mov  ax, 2524h
        int  21h

        ; save & set INT 09h
        mov  ax, 3509h
        int  21h
        mov  [old_int09], bx
        mov  [old_int09 + 2], es
        mov  dx, isr_keyboard
        mov  ax, 2509h
        int  21h

        ; save & set INT 08h
        mov  ax, 3508h
        int  21h
        mov  [old_int08], bx
        mov  [old_int08 + 2], es
        mov  dx, isr_timer
        mov  ax, 2508h
        int  21h

        ; PIT channel 0: mode 2 (rate generator), 120 Hz
        cli
        mov  al, 34h
        out  43h, al
        mov  al, PIT_DIVISOR & 0FFh
        out  40h, al
        mov  al, PIT_DIVISOR >> 8
        out  40h, al
        sti
        ret

shutdown:
        ; speaker off for good (the ISR stays silent), channel 2 back to the
        ; BIOS beep setup (mode 3, 896 Hz) with the gate closed
        call snd_stop
        cli
        mov  al, 0B6h
        out  43h, al
        mov  ax, SND_BIOS_DIV
        out  42h, al
        mov  al, ah
        out  42h, al
        sti

        ; PIT channel 0 back to 18.2 Hz (BIOS default: mode 3, divisor 0)
        cli
        mov  al, 36h
        out  43h, al
        xor  al, al
        out  40h, al
        out  40h, al
        sti

        ; restore vectors
        push ds
        lds  dx, [old_int08]
        mov  ax, 2508h
        int  21h
        pop  ds
        push ds
        lds  dx, [old_int09]
        mov  ax, 2509h
        int  21h
        pop  ds
        push ds
        lds  dx, [old_int23]
        mov  ax, 2523h
        int  21h
        pop  ds
        push ds
        lds  dx, [old_int24]
        mov  ax, 2524h
        int  21h
        pop  ds

        ; BDA: clear Shift/Ctrl/Alt state, flush keyboard buffer
        mov  ax, BDA_SEG
        mov  es, ax
        cli
        and  byte [es:17h], 0F0h
        mov  byte [es:18h], 0
        mov  ax, [es:1Ch]
        mov  [es:1Ah], ax
        sti

        ; restore video mode
        xor  ah, ah
        mov  al, [old_video_mode]
        int  10h

        ; free the graphics segment (DOS frees the program block at exit)
        mov  es, [cache_seg]
        mov  ah, 49h
        int  21h
        ret

; =============================================================================
;  ISRs
; =============================================================================
; INT 24h: critical error (drive not ready, write protected, ...) -> AL = 3
; "fail": DOS returns an error (CF = 1) to the call, which we ignore.
; INT 23h: Ctrl-Break / Ctrl-C -> ignored (our INT 09h handler never puts
; keys into the BIOS buffer anyway).
isr_crit:
        mov  al, 3
isr_break:
        iret

        ALIGN 2
isr_timer:
        push ax
        add  word [cs:tick_lo], 1
        adc  word [cs:tick_hi], 0
        cmp  byte [cs:snd_on], 0        ; a sound plays (or must stop)?
        jne  .sound
.chain: add  word [cs:pit_accum], PIT_DIVISOR
        jc   .chain_bios                ; chain to BIOS every ~54.9 ms
        mov  al, 20h                    ; not chaining -> send EOI ourselves
        out  20h, al
        pop  ax
        iret
.chain_bios:
        pop  ax
        jmp  far [cs:old_int08]         ; BIOS sends EOI and IRET
.sound: call snd_tick
        jmp  .chain

; One tick of the sound engine (from the timer ISR, any DS; AX is saved by
; the ISR). The SFX layer plays if active, else the music layer; a layer
; loads its next note when the current one is used up. PIT channel 2 is written only when the divisor
; changes, port 61h only when the speaker switches on or off.
snd_tick:
        push bx
        mov  bx, snd_sfx
        cmp  word [cs:bx + L_PTR], 0
        jne  .step
.mus:   mov  bx, snd_mus
        cmp  word [cs:bx + L_PTR], 0
        je   .idle
.step:  cmp  byte [cs:bx + L_LEFT], 0
        je   .load
        dec  byte [cs:bx + L_LEFT]
        mov  ax, [cs:bx + L_DIV]
        jmp  .set
.load:  push si
        mov  si, [cs:bx + L_PTR]
        mov  al, [cs:si + 2]            ; ticks (0 = end)
        test al, al
        jz   .end
        dec  al
        mov  [cs:bx + L_LEFT], al
        mov  ax, [cs:si]
        mov  [cs:bx + L_DIV], ax
        add  si, 4
        mov  [cs:bx + L_PTR], si
        pop  si
        jmp  .set
.end:   pop  si
        mov  word [cs:bx + L_PTR], 0
        cmp  bx, snd_sfx
        je   .mus                       ; SFX over: the music goes on
.idle:  mov  byte [cs:snd_on], 0        ; all done: speaker off
        xor  ax, ax
.set:   mov  bx, [cs:snd_cur]           ; AX = divisor to sound (0 = none)
        cmp  ax, bx
        je   .same
        mov  [cs:snd_cur], ax
        test ax, ax
        jz   .off
        push ax
        mov  al, 0B6h                   ; channel 2, lo/hi byte, mode 3
        out  43h, al
        pop  ax
        out  42h, al
        mov  al, ah
        out  42h, al
        test bx, bx
        jnz  .r                         ; speaker already on
        in   al, 61h
        or   al, 3                      ; gate channel 2 + speaker data
        out  61h, al
.r:     pop  bx
        ret
.same:  test ax, ax                     ; still playing: re-assert the gate
        jz   .r                         ; every tick, in case anything else
        in   al, 61h                    ; (keyboard acknowledge, BIOS) wrote
        or   al, 3                      ; 61h without the speaker bits
        out  61h, al
        pop  bx
        ret
.off:   in   al, 61h
        and  al, 0FCh
        out  61h, al
        pop  bx
        ret

        ALIGN 2
isr_keyboard:
        push ax
        push bx
        in   al, 60h
        cmp  byte [cs:kb_skip], 0       ; rest of an E1 sequence (Pause)?
        jne  .skip_byte
        cmp  al, 0E0h
        je   .prefix_e0
        cmp  al, 0E1h
        je   .prefix_e1

        mov  bl, al
        and  bx, 007Fh                  ; 7-bit scancode index
        cmp  byte [cs:kb_e0], 0
        jne  .extended

.store:
        shl  al, 1                      ; bit 7 (1 = released) into carry
        cmc
        sbb  al, al                     ; FFh = pressed, 00h = released
        mov  ah, [cs:key_state + bx]    ; latch new presses (not typematic
        not  ah                         ; repeats) so short taps between two
        and  ah, al                     ; frames are not lost
        or   [cs:key_hit + bx], ah
        mov  [cs:key_state + bx], al

.ack_xt:
        in   al, 61h                    ; PC/XT acknowledge (pulse bit 7)
        cmp  word [cs:snd_cur], 0       ; keep the speaker bits while a tone
        je   .ack                       ; plays: some machines do not read
        or   al, 3                      ; them back from 61h, and the write
.ack:   mov  ah, al                     ; would silence every key press
        or   al, 80h
        out  61h, al
        mov  al, ah
        out  61h, al

        mov  al, 20h                    ; EOI
        out  20h, al
        pop  bx
        pop  ax
        iret

.extended:
        mov  byte [cs:kb_e0], 0
        cmp  bl, 2Ah                    ; E0 2A / E0 AA = fake shift
        je   .ack_xt
        cmp  bl, 36h                    ; E0 36 / E0 B6 = fake shift
        je   .ack_xt
        jmp  .store                     ; arrows etc. = numpad scancodes
.prefix_e0:
        mov  byte [cs:kb_e0], 1
        jmp  .ack_xt
.prefix_e1:
        mov  byte [cs:kb_skip], 2       ; skip E1 1D 45 / E1 9D C5
        jmp  .ack_xt
.skip_byte:
        dec  byte [cs:kb_skip]
        jmp  .ack_xt

; =============================================================================
;  Timing
; =============================================================================

; Latch PIT channel 0 -> AX = tick_lo, BX = counter (counts down 9943..1)
read_timer:
        cli
        xor  al, al                     ; latch counter 0
        out  43h, al
        in   al, 40h
        mov  bl, al
        in   al, 40h
        mov  bh, al
        mov  ax, [tick_lo]
        sti
        ret

; Time since [t0_tick]/[t0_count] -> AX = tenths of a millisecond
elapsed_tenths:
        call read_timer
        sub  ax, [t0_tick]
        mov  cx, PIT_DIVISOR
        mul  cx                         ; DX:AX = whole ticks in PIT counts
        add  ax, [t0_count]
        adc  dx, 0
        sub  ax, bx
        sbb  dx, 0
        mov  cx, PIT_PER_TENTH
        cmp  dx, cx                     ; quotient would overflow
        jae  .max
        div  cx
        ret
.max:   mov  ax, 9999
        ret

; Wait for VSync (3DAh bit 3), with a tick timeout in case the LCD gate
; does not provide a retrace bit.
wait_vsync:
        mov  dx, 3DAh
        mov  bx, [tick_lo]
.w1:    in   al, dx                     ; let the current retrace finish
        test al, 8
        jz   .w2
        mov  ax, [tick_lo]
        sub  ax, bx
        cmp  ax, 3
        jb   .w1
        jmp  .timeout
.w2:    in   al, dx                     ; wait for the next one to start
        test al, 8
        jnz  .ok
        mov  ax, [tick_lo]
        sub  ax, bx
        cmp  ax, 3
        jb   .w2
.timeout:
        mov  byte [vsync_ok], 0
        ret
.ok:    mov  byte [vsync_ok], 1
        ret

; =============================================================================
;  Sound (main program side; the ISR plays the layers, see snd_tick)
; =============================================================================

; SI = sound (db priority, 0, then notes). Priority 1 replaces the music;
; an SFX replaces a running SFX of lower or equal priority, a higher one
; keeps playing (the new one is dropped). Nothing while muted.
; Preserves all registers.
snd_play:
        cmp  byte [snd_off], 0
        jne  .r
        push ax
        push bx
        mov  al, [si]
        mov  bx, snd_sfx
        cmp  al, PRIO_MUSIC
        ja   .sfx
        mov  bx, snd_mus
.sfx:   pushf
        cli
        cmp  word [bx + L_PTR], 0
        je   .take
        cmp  al, [bx + L_PRIO]
        jb   .drop
.take:  mov  [bx + L_PRIO], al
        lea  ax, [si + 2]
        mov  [bx + L_PTR], ax
        mov  byte [bx + L_LEFT], 0      ; first note on the next tick
        mov  byte [snd_on], 1
.drop:  popf
        pop  bx
        pop  ax
.r:     ret

; Stop both layers and switch the speaker off at once. Clobbers AX.
snd_stop:
        pushf
        cli
        xor  ax, ax
        mov  [snd_sfx + L_PTR], ax
        mov  [snd_mus + L_PTR], ax
        mov  [snd_cur], ax
        mov  [snd_on], al
        call spk_off
        popf
        ret

; Port 61h bits 0-1 off (timer 2 gate, speaker data). Clobbers AL.
spk_off:
        in   al, 61h
        and  al, 0FCh
        out  61h, al
        ret

; P toggled: pause (silence, "PAUSE" in the status line) or resume. The
; simulation clocks restart at the current tick, so the paused time never
; reaches physics, traffic, countdown or state timers (no catch-up).
pause_changed:
        cmp  byte [paused], 0
        je   .resume
        call snd_stop
        mov  ax, [msg_ptr]
        mov  [msg_saved], ax
        mov  word [msg_ptr], msg_pause
        mov  byte [msg_dirty], 1
        ret
.resume:
        mov  ax, [msg_saved]
        mov  [msg_ptr], ax
        mov  byte [msg_dirty], 1
        mov  ax, [tick_lo]
        mov  [sim_tick], ax
        mov  [g_last], ax
        mov  byte [key_hit + SC_R], 0   ; (pressed while paused: ignored)
        ret

; =============================================================================
;  Input
; =============================================================================

; Toggle on a latched key press: %1 = scancode, %2 = flag byte
%macro TOGGLE 2
        xor  al, al
        xchg al, [key_hit + %1]         ; read and clear (atomic vs. ISR)
        test al, al
        jz   %%no
        xor  byte [%2], 1
        mov  byte [modes_dirty], 1
%%no:
%endmacro

handle_toggles:
        TOGGLE SC_F, cap_off
        mov  bl, [inv_mode]
        TOGGLE SC_I, inv_mode
        cmp  bl, [inv_mode]
        je   .i
        call invert_gfx
.i:     mov  bl, [snd_off]
        TOGGLE SC_M, snd_off            ; M: sound off / on
        cmp  bl, [snd_off]
        je   .m
        cmp  byte [snd_off], 0
        je   .m
        call snd_stop                   ; muted: silent right now
.m:     mov  bl, [paused]
        TOGGLE SC_P, paused             ; P: pause / resume
        cmp  bl, [paused]
        je   .p
        call pause_changed
.p:     xor  al, al                     ; H: horn (not while paused)
        xchg al, [key_hit + SC_H]
        test al, al
        jz   .h
        cmp  byte [paused], 0
        jne  .h
        mov  si, snd_horn
        call snd_play
        call horn_cars
.h:     ret

; AL = 1 if any of the three keys is down
%macro ANYKEY 3
        mov  al, [key_state + %1]
        or   al, [key_state + %2]
        or   al, [key_state + %3]
        and  al, 1
%endmacro

read_input:
        ANYKEY SC_UP, SC_HOME, SC_PGUP
        mov  [in_gas], al
        ANYKEY SC_DOWN, SC_END, SC_PGDN
        mov  [in_brake], al
        ANYKEY SC_RIGHT, SC_PGUP, SC_PGDN
        mov  bl, al
        ANYKEY SC_LEFT, SC_HOME, SC_END
        sub  bl, al
        mov  [in_steer], bl             ; -1 / 0 / +1
        ; Handbrake on Ctrl or Space. On the device Space is blocked by the
        ; keyboard matrix while arrow keys are held (Ctrl has its own line);
        ; Space is for PCs and VMs
        ANYKEY SC_CTRL, SC_SPACE, SC_CTRL
        mov  [in_hbrake], al
        ret

; Run one physics step per elapsed 4 ticks (30 Hz)
simulate:
        call read_input
        mov  ax, [tick_lo]
        sub  ax, [sim_tick]
        mov  cl, 2
        shr  ax, cl                     ; whole steps
        jz   .done
        mov  cx, ax
        shl  ax, 1
        shl  ax, 1
        add  [sim_tick], ax
        cmp  cx, MAX_STEPS
        jbe  .l
        mov  cx, MAX_STEPS
.l:     push cx
        call phys_step
        xor  byte [ai_phase], 1         ; traffic on every second step (15 Hz)
        jnz  .na
        call ai_step
.na:    pop  cx
        loop .l
.done:  ret

; =============================================================================
;  Driving physics
; -----------------------------------------------------------------------------
;  f = (cos, sin) of theta, scaled by 127. Velocity is projected onto the
;  heading (v_fwd) and its normal (v_lat); the damped changes are rotated
;  back and added to (vx, vy), so the 127/128 table scale only affects the
;  size of the corrections, never the velocity itself.
; =============================================================================

; theta -> fx, fy
get_heading:
        mov  bl, [theta]
        xor  bh, bh
        mov  al, [sin_table + bx]
        cbw
        mov  [fy], ax
        add  bl, 64
        mov  al, [sin_table + bx]
        cbw
        mov  [fx], ax
        ret

; DX:AX >> 7 -> AX (result must fit 16 bits)
shr7:
        shl  ax, 1
        rcl  dx, 1
        mov  al, ah
        mov  ah, dl
        ret

; v_fwd = (vx*fx + vy*fy) >> 7,  v_lat = (vy*fx - vx*fy) >> 7
project:
        mov  ax, [vx]
        imul word [fx]
        mov  bx, ax
        mov  cx, dx
        mov  ax, [vy]
        imul word [fy]
        add  ax, bx
        adc  dx, cx
        call shr7
        mov  [v_fwd], ax
        mov  ax, [vy]
        imul word [fx]
        mov  bx, ax
        mov  cx, dx
        mov  ax, [vx]
        imul word [fy]
        sub  bx, ax
        sbb  cx, dx
        mov  ax, bx
        mov  dx, cx
        call shr7
        mov  [v_lat], ax
        ret

; AX = |AX|
abs_ax:
        test ax, ax
        jns  .p
        neg  ax
.p:     ret

phys_step:
        call get_heading
        call project

        ; --- steering: turn rate grows with speed and key time, inverted when reversing ---
        mov  cl, [in_steer]
        cmp  cl, [steer_last]
        je   .same
        mov  [steer_last], cl           ; pressed, released or other side:
        mov  byte [steer_rate], TURN_START      ; the lock builds up again
.same:  test cl, cl
        jz   .assist
        mov  ax, [v_fwd]
        mov  bh, ah                     ; sign of v_fwd
        call abs_ax
        shl  ax, 1
        shl  ax, 1
        mov  al, ah
        xor  ah, ah                     ; AX = |v_fwd| >> 6 (full lock sooner)
        mov  dl, TURN_MAX
        cmp  byte [in_hbrake], 0
        je   .t1
        mov  dl, TURN_HB
.t1:    mov  dh, [steer_rate]
        cmp  dh, dl
        jae  .full
        mov  dl, dh
        inc  byte [steer_rate]
.full:  cmp  al, dl
        jbe  .t2
        mov  al, dl
.t2:    test al, al
        jz   .gas
        test bh, bh
        jns  .t3
        neg  cl
.t3:    test cl, cl
        jns  .t4
        neg  al
.t4:    add  al, [theta]
        call try_rotate
        call get_heading
        call project                    ; heading changed: lateral slip appears
        jmp  .gas

        ; --- lane assist: without steering, pull a heading whose sprite
        ; looks axis-parallel (sprite index (theta + 8) >> 4, i.e. -8..+7
        ; units off) onto the axis, 1 unit per step. Unnoticeable, but the
        ; taxi no longer drifts sideways while looking straight; visible
        ; angles are never touched
.assist:
        cmp  byte [in_hbrake], 0
        jne  .gas                       ; drifting stays free
        cmp  word [v_fwd], ASSIST_MIN
        jl   .gas                       ; forward only, not when crawling
        mov  al, [theta]
        mov  ah, al
        and  ah, 63                     ; offset from the axis below
        jz   .gas
        cmp  ah, 7
        ja   .a1
        dec  al
        jmp  .a2
.a1:    cmp  ah, 64 - 8
        jb   .gas
        inc  al
.a2:    call try_rotate
        call get_heading
        call project

        ; --- longitudinal: gas / brake / reverse / coast ---
.gas:   mov  bx, [v_fwd]
        cmp  byte [in_gas], 0
        je   .nogas
        mov  ax, ACCEL
        jmp  .drag
.nogas: cmp  byte [in_brake], 0
        je   .coast
        mov  ax, -REVERSE
        test bx, bx
        jle  .drag
        mov  ax, BRAKE                  ; brake, but not past standstill
        cmp  ax, bx
        jbe  .b1
        mov  ax, bx
.b1:    neg  ax
        jmp  .drag
.coast: mov  ax, bx
        call abs_ax
        cmp  ax, STOP_EPS
        jae  .c1
        mov  ax, [v_lat]
        call abs_ax
        cmp  ax, STOP_EPS
        jae  .c1
        xor  ax, ax                     ; rolled out: stand still
        mov  [vx], ax
        mov  [vy], ax
        jmp  .move
.c1:    xor  ax, ax
.drag:  mov  dx, bx                     ; drag: v_fwd >> 5
        mov  cl, 5
        sar  dx, cl
        sub  ax, dx
        cmp  byte [in_hbrake], 0
        je   .d1
        mov  dx, bx                     ; handbrake also slows: v_fwd >> 4
        mov  cl, 4
        sar  dx, cl
        sub  ax, dx
.d1:    call ground_attr                ; DL = attr of the tile under the taxi
        test dl, ATTR_SOFT
        jz   .d1b
        mov  dh, 2                      ; rails: drag v_fwd >> 3 (top speed
        mov  cl, 3                      ;   ~1/5), rumble +-2 lines
        test dl, ATTR_WALK
        jz   .r1
        mov  dh, 1                      ; median/bushes: v_fwd >> 5, +-1 line
        mov  cl, 5
.r1:    mov  dl, dh
        mov  si, bx
        sar  si, cl
        sub  ax, si
        push ax
        mov  ax, bx
        call abs_ax
        cmp  ax, RUMBLE_MIN
        pop  ax
        jb   .d1b
        mov  [rumble], dl
.d1b:   mov  [d_fwd], ax

        ; --- lateral grip: v_lat >> 1, handbrake (drift) v_lat >> 3 ---
        mov  ax, [v_lat]
        sar  ax, 1
        cmp  byte [in_hbrake], 0
        je   .d2
        sar  ax, 1
        sar  ax, 1
.d2:    neg  ax
        mov  [d_lat], ax

        ; --- rotate the change back: dv = d_fwd * f + d_lat * n ---
        mov  ax, [d_fwd]
        imul word [fx]
        mov  bx, ax
        mov  cx, dx
        mov  ax, [d_lat]
        imul word [fy]
        sub  bx, ax
        sbb  cx, dx
        mov  ax, bx
        mov  dx, cx
        call shr7
        add  [vx], ax
        mov  ax, [d_fwd]
        imul word [fy]
        mov  bx, ax
        mov  cx, dx
        mov  ax, [d_lat]
        imul word [fx]
        add  ax, bx
        adc  dx, cx
        call shr7
        add  [vy], ax
.move:  jmp  move_taxi

; -> DL = attribute of the tile under the taxi's anchor.
; Preserves all other registers (DH is cleared).
ground_attr:
        push ax
        push bx
        push cx
        mov  cx, [pos_x]
        mov  dx, [pos_y]
        call tile_at
        mov  dl, [tile_attr + bx]
        xor  dh, dh
        pop  cx
        pop  bx
        pop  ax
        ret

; AL = new theta. Accept it if the hitbox of the new sprite angle fits at
; the current position or one nudged by a few pixels; otherwise keep the
; old heading (so the taxi can never rotate into a wall).
try_rotate:
        mov  [rot_theta], al
        add  al, 8
        mov  cl, 4
        shr  al, cl                     ; sprite index = (theta + 8) >> 4
        cmp  al, [spr_idx]
        je   .accept
        mov  bl, al
        mov  si, nudges
        mov  cx, NUM_NUDGES
.n:     lodsb
        cbw
        add  ax, [pos_x]
        mov  di, ax
        lodsb
        cbw
        add  ax, [pos_y]
        mov  dx, ax
        mov  ax, di
        call col_test
        jnc  .found
        loop .n
        ret                             ; blocked: heading unchanged
.found: mov  [pos_x], ax
        mov  [pos_y], dx
        mov  [spr_idx], bl
.accept:
        mov  al, [rot_theta]
        mov  [theta], al
        ret

; AX = velocity component of an axis that hit a wall -> AX = bounced.
; Adds |change| to the impact of this step. Clobbers DX.
bounce:
        push ax
        call abs_ax
        cmp  ax, SHAKE_MIN
        pop  ax
        jb   .soft
        mov  byte [shake], SHAKE_FRAMES
        inc  word [crashes]
.soft:  mov  dx, ax
        sar  ax, 1
        neg  ax
        push ax
        sub  ax, dx                     ; new - old
        call abs_ax
        add  [impact], ax
        pop  ax
        ret

; Integrate the position, one axis at a time; a blocked axis bounces
; (v = -v/2) while the other one keeps sliding along the wall.
move_taxi:
        xor  ax, ax
        mov  [impact], ax
        mov  [hit_dx], ax
        mov  [hit_dy], ax
        mov  ax, [vx]
        mov  bh, al                     ; BX = fraction part << 8
        xor  bl, bl
        mov  al, ah
        cbw                             ; AX = integer part
        mov  cx, [pos_xf]
        add  cx, bx
        adc  ax, [pos_x]
        mov  dx, [pos_y]
        mov  bl, [spr_idx]
        call col_test
        jc   .hitx
        mov  [pos_x], ax
        mov  [pos_xf], cx
        jmp  .y
.hitx:  mov  ax, [vx]
        mov  word [hit_dx], SPK_DX      ; impact point: front / rear edge
        test ax, ax
        jns  .hx
        mov  word [hit_dx], -SPK_DX
.hx:    call bounce
        mov  [vx], ax
        call car_bumped

.y:     mov  ax, [vy]                   ; screen y = vy * ASPECT_Y / 256
        mov  cx, ASPECT_Y
        imul cx
        mov  bh, ah                     ; DX:AX >> 8: fraction = AH,
        xor  bl, bl
        mov  al, dl                     ; integer part = DL
        cbw
        mov  cx, [pos_yf]
        add  cx, bx
        adc  ax, [pos_y]
        mov  dx, ax
        mov  ax, [pos_x]
        mov  bl, [spr_idx]
        call col_test
        jc   .hity
        mov  [pos_y], dx
        mov  [pos_yf], cx
        jmp  note_hit
.hity:  mov  ax, [vy]
        mov  word [hit_dy], SPK_DY
        test ax, ax
        jns  .hy
        mov  word [hit_dy], -SPK_DY
.hy:    call bounce
        mov  [vy], ax
        call car_bumped
        ; fall through
; Keep the strongest impact since the last frame and where it happened
; (read and cleared by the game once per frame)
note_hit:
        mov  ax, [impact]
        cmp  ax, [hit_max]
        jbe  .r
        mov  [hit_max], ax
        mov  ax, [pos_x]
        add  ax, [hit_dx]
        mov  [hit_px], ax
        mov  ax, [pos_y]
        add  ax, [hit_dy]
        mov  [hit_py], ax
.r:     ret

; =============================================================================
;  Camera
; =============================================================================

; AX = signed value -> clamped to 0..CX
clamp:
        test ax, ax
        jns  .p
        xor  ax, ax
        ret
.p:     cmp  ax, cx
        jbe  .r
        mov  ax, cx
.r:     ret

; AX = desired centre x -> AX = camera x (byte-aligned, clamped)
cam_from_x:
        sub  ax, VP_W / 2
        and  ax, 0FFF8h
        mov  cx, CAM_MAX_X
        jmp  clamp

; AX = desired centre y -> AX = camera y (clamped)
cam_from_y:
        sub  ax, VP_H / 2
        mov  cx, CAM_MAX_Y
        jmp  clamp

; Snap camera, looking ahead of the taxi along its heading (behind it while
; reversing): the background stays still until the taxi leaves the inner
; zone, then the camera jumps so the taxi sits behind the centre again.
update_camera:
        mov  ax, [fx]
        mov  cx, LEAD_X
        imul cx
        call shr7
        mov  bx, ax                     ; BX = lead x
        mov  ax, [fy]
        mov  cx, LEAD_Y
        imul cx
        call shr7                       ; AX = lead y
        cmp  word [v_fwd], 0
        jge  .fw
        neg  ax
        neg  bx
.fw:    mov  [lead_x], bx
        mov  [lead_y], ax
        mov  ax, [pos_x]
        sub  ax, [cam_bx]
        cmp  ax, SNAP_MARGIN_X
        jl   .sx
        cmp  ax, VP_W - SNAP_MARGIN_X
        jle  .y
.sx:    mov  ax, [pos_x]
        add  ax, [lead_x]
        call cam_from_x
        mov  [cam_bx], ax
.y:     mov  ax, [pos_y]
        sub  ax, [cam_by]
        cmp  ax, SNAP_MARGIN_Y
        jl   .sy
        cmp  ax, VP_H - SNAP_MARGIN_Y
        jle  .shake
.sy:    mov  ax, [pos_y]
        add  ax, [lead_y]
        call cam_from_y
        mov  [cam_by], ax

        ; --- crash shake: +2 / -2 lines for two frames; rough ground
        ; (rumble, set by the physics) alternates +2 / -2 every frame ---
.shake: mov  ax, [cam_bx]
        mov  [cam_x], ax
        mov  ax, [cam_by]
        mov  dl, [rumble]               ; amplitude in lines (0 = none)
        test dl, dl
        jz   .nr
        xor  dh, dh
        mov  byte [rumble], 0
        xor  byte [rumble_ph], 1
        jnz  .s1
        neg  dx
        jmp  .s1
.nr:    cmp  byte [shake], 0
        je   .ns
        dec  byte [shake]
        mov  dx, SHAKE_PX
        test byte [shake], 1
        jnz  .s1
        neg  dx
.s1:    add  ax, dx
        mov  cx, CAM_MAX_Y
        call clamp
.ns:    mov  [cam_y], ax
        ret

; =============================================================================
;  Sliding tile cache
; -----------------------------------------------------------------------------
;  World tile (tx, ty) always lives at cache column tx mod 15, row ty mod 12.
;  The cache holds tiles cache_tx0..+14 x cache_ty0..+11, exactly the 15x12
;  tiles a 448x176 viewport can touch at any sub-tile offset.
;  CACHE_TW/TH must stay >= VP_W/32 + 1 and VP_H/16 + 1.
; =============================================================================
update_cache:
        mov  es, [cache_seg]
        mov  ax, [cam_x]
        mov  cl, 5
        shr  ax, cl
        mov  [want_tx], ax
        mov  ax, [cam_y]
        mov  cl, 4
        shr  ax, cl
        mov  [want_ty], ax

        cmp  byte [cache_valid], 0
        je   .full
        mov  ax, [want_tx]
        sub  ax, [cache_tx0]
        cmp  ax, CACHE_TW
        jge  .full
        cmp  ax, -CACHE_TW
        jle  .full
        mov  ax, [want_ty]
        sub  ax, [cache_ty0]
        cmp  ax, CACHE_TH
        jge  .full
        cmp  ax, -CACHE_TH
        jle  .full

.right: mov  ax, [cache_tx0]            ; scrolled right: new column at +14
        cmp  ax, [want_tx]
        jge  .left
        add  ax, CACHE_TW
        call draw_col
        inc  word [cache_tx0]
        jmp  .right
.left:  mov  ax, [cache_tx0]            ; scrolled left: new column at tx0-1
        cmp  ax, [want_tx]
        jle  .down
        dec  ax
        mov  [cache_tx0], ax
        call draw_col
        jmp  .left
.down:  mov  ax, [cache_ty0]
        cmp  ax, [want_ty]
        jge  .up
        add  ax, CACHE_TH
        call draw_row
        inc  word [cache_ty0]
        jmp  .down
.up:    mov  ax, [cache_ty0]
        cmp  ax, [want_ty]
        jle  .done
        dec  ax
        mov  [cache_ty0], ax
        call draw_row
        jmp  .up
.done:  ret

.full:  mov  ax, [want_tx]
        mov  [cache_tx0], ax
        mov  ax, [want_ty]
        mov  [cache_ty0], ax
        mov  byte [cache_valid], 1
        mov  cx, CACHE_TH
.f:     call draw_row
        inc  ax
        loop .f
        ret

; AX = ty -> cache byte offset of that tile row (preserves DX)
row_offset:
        push dx
        mov  dl, CACHE_TH
        div  dl                         ; AH = ty mod CACHE_TH
        mov  al, ah
        xor  ah, ah
        mov  dx, CACHE_TROW
        mul  dx
        pop  dx
        ret

; AX = tx -> cache byte offset of that tile column (preserves DX)
col_offset:
        push dx
        mov  dl, CACHE_TW
        div  dl                         ; AH = tx mod CACHE_TW
        mov  al, ah
        xor  ah, ah
        shl  ax, 1
        shl  ax, 1
        pop  dx
        ret

; Draw world tile column AX (rows cache_ty0..+CACHE_TH-1) into the cache. ES = cache.
draw_col:
        PUSHALL
        mov  cx, ax                     ; CX = tx
        call col_offset
        mov  bp, ax                     ; BP = column offset
        mov  dx, [cache_ty0]            ; DX = ty
        mov  ax, dx
        call row_offset
        mov  [dc_pos], ax               ; line offset of the current row
        mov  word [dc_count], CACHE_TH
.l:     mov  di, [dc_pos]
        add  di, bp
        call draw_tile
        mov  ax, [dc_pos]
        add  ax, CACHE_TROW
        cmp  ax, CACHE_BYTES
        jae  .wrap
.w:     mov  [dc_pos], ax
        inc  dx
        dec  word [dc_count]
        jnz  .l
        POPALL
        ret
.wrap:  xor  ax, ax
        jmp  .w

; Draw world tile row AX (columns cache_tx0..+CACHE_TW-1) into the cache. ES = cache.
draw_row:
        PUSHALL
        mov  dx, ax                     ; DX = ty
        call row_offset
        mov  bp, ax                     ; BP = line offset
        mov  cx, [cache_tx0]            ; CX = tx
        mov  ax, cx
        call col_offset
        mov  [dc_pos], ax               ; column offset of the current tile
        mov  word [dc_count], CACHE_TW
.l:     mov  di, [dc_pos]
        add  di, bp
        call draw_tile
        mov  ax, [dc_pos]
        add  ax, TILE_W / 8
        cmp  ax, CACHE_PITCH
        jae  .wrap
.w:     mov  [dc_pos], ax
        inc  cx
        dec  word [dc_count]
        jnz  .l
        POPALL
        ret
.wrap:  xor  ax, ax
        jmp  .w

; CX = tx, DX = ty -> BX = base tile index. Coordinates outside the map wrap
; around. Preserves CX, DX; clobbers AX.
base_tile:
        mov  bx, dx
        and  bx, 00FCh                  ; (ty & 255) & ~3
        shl  bx, 1
        shl  bx, 1
        shl  bx, 1
        shl  bx, 1                      ; = (ty >> 2) * 64
        mov  ax, cx
        and  ax, 00FFh
        shr  ax, 1
        shr  ax, 1                      ; tx >> 2
        add  bx, ax
        mov  al, [city_grid + bx]       ; metatile index
        xor  ah, ah
        shl  ax, 1
        shl  ax, 1
        shl  ax, 1
        shl  ax, 1                      ; AX = metatile * 16
        mov  bx, dx
        and  bx, 3
        shl  bx, 1
        shl  bx, 1                      ; (ty & 3) * 4
        add  bx, ax
        mov  ax, cx
        and  ax, 3
        add  bx, ax
        mov  bl, [metatiles + bx]
        xor  bh, bh
        ret

; Copy base tile of world tile (CX = tx, DX = ty) to ES:DI.
; Preserves CX, DX, BP; clobbers AX, BX, SI, DI.
draw_tile:
        call base_tile
        mov  al, bl
        mov  ah, 64
        mul  ah
        add  ax, tile_gfx
        mov  si, ax
%rep TILE_H
        movsw
        movsw
        add  di, CACHE_PITCH - 4
%endrep
        ret

; =============================================================================
;  Collision
; =============================================================================

; CX = x, DX = y (world px, inside the world) -> BX = base tile index.
; Preserves CX, DX; clobbers AX.
tile_at:
        push cx
        push dx
        mov  ax, cx
        mov  cl, 5
        shr  ax, cl
        mov  bx, dx
        mov  cl, 4
        shr  bx, cl
        mov  cx, ax
        mov  dx, bx
        call base_tile
        pop  dx
        pop  cx
        ret

; BX = solid tile index, CX = a world x inside that tile, current band in
; ct_si/ct_y/ct_n -> CF = 1 if a car line of the band overlaps the tile's
; solid pixels on the same line (tile_hit: 16 lines x (x0, x1) inside the
; tile, (255, 0) = none), so round obstacles like trees collide round.
; Preserves CX, DX, SI, DI; clobbers AX, BX, BP.
hit_test:
        push cx
        push si
        push di
        mov  ax, cx
        and  ax, ~(TILE_W - 1)
        sub  ax, [ct_x]
        mov  di, ax                     ; DI = tile left, sprite-relative
        mov  cl, 5
        shl  bx, cl                     ; tile * TILE_H * 2
        lea  bp, [tile_hit + bx]
        mov  bx, [ct_y]
        and  bx, TILE_H - 1
        shl  bx, 1
        add  bp, bx                     ; BP -> tile span of the band's 1st line
        mov  si, [ct_si]                ; SI -> car span of the band's 1st line
        mov  cx, [ct_n]
.l:     mov  al, [si]                   ; car x0
        cmp  al, [si + 1]
        ja   .nx                        ; no car pixels on this line
        mov  bl, [bp]                   ; tile x0
        cmp  bl, [bp + 1]
        ja   .nx                        ; nothing solid on this line
        xor  ah, ah
        mov  bl, [bp + 1]
        xor  bh, bh
        add  bx, di
        cmp  ax, bx                     ; car x0 > tile x1?
        jg   .nx
        mov  al, [si + 1]
        mov  bl, [bp]
        xor  bh, bh
        add  bx, di
        cmp  ax, bx                     ; car x1 < tile x0?
        jl   .nx
        pop  di
        pop  si
        pop  cx
        stc
        ret
.nx:    add  si, 2
        add  bp, 2
        loop .l
        pop  di
        pop  si
        pop  cx
        clc
        ret

; AX = x, DX = y, BL = sprite angle -> CF = 1 if the car's collision shape
; would overlap the solid pixels of a tile or the sprite would leave the
; world. Line-exact: for each tile row the sprite covers (at most 2), the
; union of the per-line spans (taxi_span; the shape is convex) gives the x
; range; every solid tile in it is checked line by line (hit_test).
; Then the bounding box of the shape (taxi_box) is tested against the AI
; cars' boxes (hit_car = car + 1 if one is in the way, else 0).
; Preserves all registers.
col_test:
        PUSHALL
        mov  byte [hit_car], 0
        mov  [ct_a], bl
        sub  ax, SPR_ANCHOR_X
        and  al, 0FEh                   ; same 2 px rounding as the sprite
        cmp  ax, WORLD_W - SPR_BYTES * 8
        ja   .blocked                   ; (unsigned: also catches < 0)
        sub  dx, SPR_ANCHOR_Y
        cmp  dx, WORLD_H - SPR_H
        ja   .blocked
        mov  [ct_x], ax                 ; sprite x
        mov  [ct_sy], dx                ; ... and y
        xor  bh, bh
        mov  cl, 5
        shl  bx, cl                     ; angle * SPR_H * 2
        lea  si, [taxi_span + bx]
        mov  di, SPR_H                  ; lines left
.band:  mov  cx, dx                     ; lines in this tile row:
        and  cx, TILE_H - 1             ;   min(lines left, 16 - (y & 15))
        neg  cx
        add  cx, TILE_H
        cmp  cx, di
        jbe  .n
        mov  cx, di
.n:     sub  di, cx
        mov  [ct_si], si
        mov  [ct_y], dx
        mov  [ct_n], cx
        mov  bx, 00FFh                  ; BL = min x0, BH = max x1
.ln:    lodsw                           ; AL = x0, AH = x1 (empty: 255, 0)
        cmp  al, bl
        jae  .a
        mov  bl, al
.a:     cmp  ah, bh
        jbe  .b
        mov  bh, ah
.b:     loop .ln
        cmp  bl, bh
        ja   .next                      ; no car pixels in this tile row
        mov  ax, [ct_x]
        mov  cl, bh
        xor  ch, ch
        add  cx, ax
        mov  [ct_r], cx                 ; rightmost car pixel
        mov  cl, bl
        xor  ch, ch
        add  cx, ax                     ; CX = leftmost car pixel
.tile:  call tile_at
        test byte [tile_attr + bx], ATTR_SOLID
        jz   .free
        call hit_test
        jc   .blocked
.free:
        or   cx, TILE_W - 1             ; first pixel of the next tile
        inc  cx
        cmp  cx, [ct_r]
        jbe  .tile
.next:  add  dx, TILE_H                 ; first line of the next tile row
        and  dx, ~(TILE_H - 1)
        test di, di
        jnz  .band
        mov  ax, [ct_x]                 ; AI cars: AABB
        mov  dx, [ct_sy]
        mov  bl, [ct_a]
        call taxi_box_at
        call q_vs_cars
        jc   .blocked
        POPALL
        clc
        ret
.blocked:
        POPALL
        stc
        ret

; =============================================================================
;  Taxi sprite
; =============================================================================

; Pre-shift the 16 raw angles by 0/2/4/6 px into the graphics segment.
build_taxi_gfx:
        mov  es, [cache_seg]
        mov  di, TAXI_GFX_OFF
        xor  bp, bp                     ; raw offset of the angle
.ang:   xor  cl, cl                     ; CL = shift in px
.shf:   mov  bx, bp
        mov  byte [bt_lines], SPR_H
.line:  lea  si, [taxi_mask + bx]
        call load_shift
%assign k 0
%rep SPR_BYTES
        mov  al, [bt_buf + k]
        not  al                         ; keep = NOT mask
        mov  [es:di + k], al
%assign k k + 1
%endrep
        add  di, SPR_BYTES
        lea  si, [taxi_ink + bx]
        call load_shift
%assign k 0
%rep SPR_BYTES
        mov  al, [bt_buf + k]
        mov  [es:di + k], al
%assign k k + 1
%endrep
        add  di, SPR_BYTES
        add  bx, SPR_RAW
        dec  byte [bt_lines]
        jnz  .line
        add  cl, 2
        cmp  cl, 2 * SPR_SHIFTS
        jb   .shf
        add  bp, SPR_H * SPR_RAW
        cmp  bp, SPR_ANGLES * SPR_H * SPR_RAW
        jb   .ang
        ret

; [SI] = SPR_RAW bytes, CL = shift -> bt_buf = SPR_BYTES bytes shifted right
load_shift:
%assign k 0
%rep SPR_RAW
        mov  al, [si + k]
        mov  [bt_buf + k], al
%assign k k + 1
%endrep
        mov  byte [bt_buf + SPR_RAW], 0
        mov  ch, cl
.l:     test ch, ch
        jz   .d
        shr  byte [bt_buf], 1
%assign k 1
%rep SPR_RAW
        rcr  byte [bt_buf + k], 1
%assign k k + 1
%endrep
        dec  ch
        jmp  .l
.d:     ret

; Swap the LCD polarity of tiles, taxi, overlays and traffic (key I).
; Inverted sprite: inside the mask the ink becomes NOT ink, so ink' = NOT
; keep AND NOT ink (involution, because ink is a subset of the mask).
; Forces a full cache redraw.
invert_gfx:
        mov  si, tile_gfx
        mov  cx, NUM_TILES * 64 / 2
.t:     not  word [si]
        add  si, 2
        loop .t
        mov  es, [cache_seg]
        mov  si, TAXI_GFX_OFF
        mov  cx, SPR_ANGLES * SPR_SHIFTS * SPR_H
.s:
%assign k 0
%rep SPR_BYTES / 2
        mov  ax, [es:si + k]
        not  ax
        mov  bx, [es:si + SPR_BYTES + k]
        not  bx
        and  bx, ax
        mov  [es:si + SPR_BYTES + k], bx
%assign k k + 2
%endrep
        add  si, 2 * SPR_BYTES
        loop .s
        mov  si, AI_GFX_OFF             ; traffic: (keep, ink) pairs
        mov  cx, AI_GFX_BYTES / 2
.a:     mov  ax, [es:si]
        not  al
        not  ah
        and  ah, al
        mov  [es:si + 1], ah
        add  si, 2
        loop .a
        mov  si, pax_ovl                ; overlays: (keep, ink) pairs
        mov  cx, (ovl_end - pax_ovl) / 2
.o:     mov  ax, [si]
        not  al
        not  ah
        and  ah, al
        mov  [si + 1], ah
        add  si, 2
        loop .o
        mov  byte [cache_valid], 0
        mov  byte [force_full], 1
        ret

; Composite the taxi into the tile cache, saving the bytes underneath.
; Skipped (spr_vis = 0) unless the whole sprite lies inside the viewport.
sprite_draw:
        mov  byte [spr_vis], 0
        mov  ax, [pos_x]
        sub  ax, SPR_ANCHOR_X
        and  al, 0FEh
        mov  [spr_sx], ax
        mov  cl, 3
        shr  ax, cl
        mov  bx, ax                     ; BX = world byte column
        mov  dx, [cam_x]
        shr  dx, cl
        sub  ax, dx
        cmp  ax, VP_WB - SPR_BYTES
        jbe  .inx
.out:   ret
.inx:   mov  [spr_vbx], ax
        mov  ax, [pos_y]
        sub  ax, SPR_ANCHOR_Y
        mov  dx, ax
        sub  dx, [cam_y]
        cmp  dx, VP_H - SPR_H
        ja   .out
        mov  [spr_vy], dx

        mov  cl, CACHE_LINES            ; ring line -> byte offset
        div  cl
        mov  al, ah
        xor  ah, ah
        mov  cx, CACHE_PITCH
        mul  cx
        mov  [spr_di], ax
        mov  ax, bx                     ; ring columns of the 4 bytes
        mov  cl, CACHE_PITCH
        div  cl
        mov  al, ah
        xor  ah, ah
        mov  di, spr_col
        mov  cx, SPR_BYTES
.c:     mov  [di], ax
        add  di, 2
        inc  ax
        cmp  ax, CACHE_PITCH
        jb   .c1
        xor  ax, ax
.c1:    loop .c

        mov  al, [spr_idx]              ; frame = (angle * 4 + shift) * SPR_FRAME
        mov  ah, SPR_SHIFTS
        mul  ah
        mov  dx, [spr_sx]
        and  dx, 6
        shr  dx, 1
        add  ax, dx
        mov  cx, SPR_FRAME
        mul  cx
        add  ax, TAXI_GFX_OFF           ; (in the graphics segment = ES)
        mov  si, ax

        mov  byte [spr_vis], 1
        mov  es, [cache_seg]
        mov  di, [spr_di]
        mov  bp, spr_save
        mov  dx, SPR_H
.line:
%assign k 0
%rep SPR_BYTES
        mov  bx, [spr_col + 2 * k]
        mov  al, [es:di + bx]
        mov  [bp + k], al
        and  al, [es:si + k]
        or   al, [es:si + SPR_BYTES + k]
        mov  [es:di + bx], al
%assign k k + 1
%endrep
        add  si, 2 * SPR_BYTES
        add  bp, SPR_BYTES
        add  di, CACHE_PITCH
        cmp  di, CACHE_BYTES
        jb   .nw
        sub  di, CACHE_BYTES
.nw:    dec  dx
        jnz  .line
        ret

; Put the saved background back into the cache
sprite_restore:
        cmp  byte [spr_vis], 0
        jne  .go
        ret
.go:    mov  es, [cache_seg]
        mov  di, [spr_di]
        mov  si, spr_save
        mov  dx, SPR_H
.line:
%assign k 0
%rep SPR_BYTES
        mov  bx, [spr_col + 2 * k]
        lodsb
        mov  [es:di + bx], al
%assign k k + 1
%endrep
        add  di, CACHE_PITCH
        cmp  di, CACHE_BYTES
        jb   .nw
        sub  di, CACHE_BYTES
.nw:    dec  dx
        jnz  .line
        ret

; =============================================================================
;  Frame blit: full viewport if the camera moved, else the dirty rectangle
;  covering the taxi's previous and current position
; =============================================================================
blit_frame:
        mov  ax, [cam_x]
        cmp  ax, [last_cam_x]
        jne  .full
        mov  ax, [cam_y]
        cmp  ax, [last_cam_y]
        jne  .full
        cmp  byte [force_full], 0
        jne  .full

        call ov_blit_dirty_all
        call bob_blit_dirty
        mov  ax, [spr_vbx]
        mov  dx, [spr_vy]
        cmp  byte [spr_vis], 0
        jne  .cur
        cmp  byte [prev_vis], 0
        je   .store                     ; nothing on screen to update
        mov  ax, [prev_vbx]             ; taxi gone: erase the old one
        mov  dx, [prev_vy]
        jmp  .union
.cur:   cmp  byte [prev_vis], 0
        jne  .union
        mov  [prev_vbx], ax
        mov  [prev_vy], dx
.union: mov  cx, [prev_vbx]
        mov  bx, ax
        cmp  ax, cx
        jle  .x1
        mov  ax, cx                     ; AX = left
.x1:    cmp  bx, cx
        jge  .x2
        mov  bx, cx                     ; BX = right
.x2:    sub  bx, ax
        add  bx, SPR_BYTES
        mov  cx, bx                     ; CX = width in bytes
        mov  si, [prev_vy]
        mov  bx, dx
        cmp  dx, si
        jle  .y1
        mov  dx, si                     ; DX = top
.y1:    cmp  bx, si
        jge  .y2
        mov  bx, si
.y2:    sub  bx, dx
        add  bx, SPR_H                  ; BX = height
        call blit_rect
        jmp  .store

.full:  mov  ax, [cam_x]
        mov  [last_cam_x], ax
        mov  ax, [cam_y]
        mov  [last_cam_y], ax
        mov  byte [force_full], 0
        call blit_viewport

.store: call ov_store_prev_all
        call bob_store_prev
        mov  al, [spr_vis]
        mov  [prev_vis], al
        mov  ax, [spr_vbx]
        mov  [prev_vbx], ax
        mov  ax, [spr_vy]
        mov  [prev_vy], ax
        ret

; Copy a viewport rectangle from the cache ring to VRAM.
; AX = byte column, DX = line (viewport coordinates), CX = width in bytes,
; BX = height in lines. The rectangle must lie inside the viewport.
blit_rect:
        mov  [br_h], bx
        mov  bp, dx
        add  bp, VP_Y
        shl  bp, 1
        add  bp, row_lut                ; BP -> row_lut entry of the first line
        mov  si, ax
        add  ax, VP_XB
        mov  [br_dst], ax
        push cx
        mov  ax, [cam_x]                ; source column = (cam_x/8 + col) mod 60
        mov  cl, 3
        shr  ax, cl
        add  ax, si
        mov  cl, CACHE_PITCH
        div  cl
        mov  al, ah
        xor  ah, ah
        mov  [br_col0], ax
        pop  cx
        mov  bx, CACHE_PITCH
        sub  bx, ax                     ; bytes up to the ring edge
        cmp  bx, cx
        jbe  .s
        mov  bx, cx
.s:     mov  [br_n1], bx
        sub  cx, bx
        mov  [br_n2], cx
        mov  ax, [cam_y]                ; source line = (cam_y + line) mod 192
        add  ax, dx
        mov  cl, CACHE_LINES
        div  cl
        mov  al, ah
        xor  ah, ah
        mov  cx, CACHE_PITCH
        mul  cx
        mov  bx, ax                     ; BX = line offset in the cache

        push ds
        mov  ax, VRAM_SEG
        mov  es, ax
        mov  dx, [br_h]
        mov  ds, [cache_seg]
.l:     mov  di, [cs:bp]
        add  di, [cs:br_dst]
        mov  si, bx
        add  si, [cs:br_col0]
        mov  cx, [cs:br_n1]
        rep  movsb
        mov  si, bx
        mov  cx, [cs:br_n2]
        rep  movsb
        add  bp, 2
        add  bx, CACHE_PITCH
        cmp  bx, CACHE_BYTES
        jb   .nw
        xor  bx, bx
.nw:    dec  dx
        jnz  .l
        pop  ds
        ret

; =============================================================================
;  Viewport blit: cache ring -> VRAM, 2 passes (even / odd scanlines)
; =============================================================================
blit_viewport:
        ; source byte column = (cam_x / 8) mod 56
        mov  ax, [cam_x]
        mov  cl, 3
        shr  ax, cl
        mov  cl, CACHE_PITCH
        div  cl
        mov  al, ah
        xor  ah, ah
        mov  dx, ax                     ; DX = source column
        ; source line = cam_y mod 176
        mov  ax, [cam_y]
        mov  cl, CACHE_LINES
        div  cl
        mov  al, ah
        xor  ah, ah
        mov  cx, CACHE_PITCH
        push dx
        mul  cx
        pop  dx
        mov  bx, ax                     ; BX = line offset (pass 1)
        add  ax, CACHE_PITCH
        cmp  ax, CACHE_BYTES
        jb   .l1
        sub  ax, CACHE_BYTES
.l1:    mov  [bl_line1], ax             ; line offset (pass 2)
        mov  ax, CACHE_PITCH
        sub  ax, dx                     ; AX = bytes up to the ring edge
        mov  cx, VP_WB
        sub  cx, ax
        mov  [bl_n2], cx                ; bytes after wrapping (if > 0)

        push ds
        push ax
        mov  ax, VRAM_SEG
        mov  es, ax
        pop  ax
        mov  ds, [cache_seg]
        mov  di, VP_VRAM                ; pass 1: even scanlines
        cmp  ax, VP_WB
        jb   .split
        call blit_pass
        mov  bx, [cs:bl_line1]
        mov  di, VP_VRAM + 2000h        ; pass 2: odd scanlines
        call blit_pass
        pop  ds
        ret
.split: call blit_pass_split
        mov  bx, [cs:bl_line1]
        mov  di, VP_VRAM + 2000h
        call blit_pass_split
        pop  ds
        ret

; One pass without horizontal wrap. DS:BX = first cache line,
; DX = source column, ES:DI = VRAM. Clobbers BX, CX, SI, DI, BP.
blit_pass:
        mov  bp, VP_H / 2
.row:   mov  si, bx
        add  si, dx
        mov  cx, VP_WB / 2
        rep  movsw
        add  di, 80 - VP_WB
        add  bx, 2 * CACHE_PITCH
        cmp  bx, CACHE_BYTES
        jae  .wrap
.back:  dec  bp
        jnz  .row
        ret
.wrap:  sub  bx, CACHE_BYTES
        jmp  .back

; One pass where each line wraps at the right ring edge:
; AX = bytes before the edge, [cs:bl_n2] = bytes after it.
blit_pass_split:
        mov  bp, VP_H / 2
.row:   mov  si, bx
        add  si, dx
        mov  cx, ax
        shr  cx, 1
        rep  movsw
        adc  cx, cx
        rep  movsb
        mov  si, bx
        mov  cx, [cs:bl_n2]
        shr  cx, 1
        rep  movsw
        adc  cx, cx
        rep  movsb
        add  di, 80 - VP_WB
        add  bx, 2 * CACHE_PITCH
        cmp  bx, CACHE_BYTES
        jae  .wrap
.back:  dec  bp
        jnz  .row
        ret
.wrap:  sub  bx, CACHE_BYTES
        jmp  .back

; =============================================================================
;  Screen setup
; =============================================================================

; row_lut[y] = (y & 1) * 2000h + (y >> 1) * 80
build_row_lut:
        xor  ax, ax                     ; offset of even lines
        mov  di, row_lut
        mov  cx, 100
.l:     stosw                           ; ES = DS here
        add  ax, 2000h
        stosw
        sub  ax, 2000h - 80
        loop .l
        ret

; 2-line / 4 px frame around the viewport
draw_frame:
        mov  ax, VRAM_SEG
        mov  es, ax
        mov  si, VP_Y - 2               ; SI = scanline
.h:     mov  bx, si
        shl  bx, 1
        mov  di, [row_lut + bx]
        add  di, VP_XB - 1
        cmp  si, VP_Y
        jb   .full
        cmp  si, VP_Y + VP_H
        jae  .full
        mov  byte [es:di], 0Fh          ; left edge
        mov  byte [es:di + VP_WB + 1], 0F0h
        jmp  .next
.full:  mov  al, 0Fh
        stosb
        mov  al, 0FFh
        mov  cx, VP_WB
        rep  stosb
        mov  al, 0F0h
        stosb
.next:  inc  si
        cmp  si, VP_Y + VP_H + 2
        jb   .h
        ret

; =============================================================================
;  Text: BIOS teletype for static labels, own glyphs for fast numbers
; =============================================================================

; DH = row, DL = column
set_cursor:
        PUSHALL
        mov  ah, 02h
        xor  bh, bh
        int  10h
        POPALL
        ret

putc:
        PUSHALL
        mov  ah, 0Eh
        mov  bx, 0001h                  ; page 0, foreground 1
        int  10h
        POPALL
        ret

; DS:SI = null-terminated string
print_str:
        PUSHALL
.l:     lodsb
        test al, al
        jz   .d
        call putc
        jmp  .l
.d:     POPALL
        ret

; DX = position, SI = string
print_at:
        call set_cursor
        jmp  print_str

; Table: db row, column, 'text', 0 ... db 0FFh
draw_static_text:
        mov  si, static_text
.l:     lodsw                           ; AL = row, AH = column
        cmp  al, 0FFh
        je   .d
        xchg al, ah
        mov  dx, ax
        call print_at
.skip:  lodsb                           ; skip past the null
        test al, al
        jnz  .skip
        jmp  .l
.d:     ret

; AL = character (ASCII 32..95), DH = row, DL = column. ES = VRAM.
draw_glyph:
        PUSHALL
        sub  al, 32
        xor  ah, ah
        mov  cl, 3
        shl  ax, cl
        add  ax, font8
        mov  si, ax
        mov  al, dh
        xor  ah, ah
        mov  cx, 320                    ; 4 even scanlines * 80 bytes
        mov  bl, dl
        mul  cx
        xor  bh, bh
        add  ax, bx
        mov  di, ax
%assign i 0
%rep 4
        lodsb
        mov  [es:di + i], al            ; even line
        lodsb
        mov  [es:di + 2000h + i], al    ; odd line
%assign i i + 80
%endrep
        POPALL
        ret

; AX = value, SI = field. Redraws only digits that changed. ES = VRAM.
; Field: db row, col, digits, decimals(0/1), then 8 shadow bytes.
print_field:
        PUSHALL
        mov  cl, [si + 2]
        xor  ch, ch
        mov  di, numbuf
        add  di, cx
        mov  bx, 10
.cv:    xor  dx, dx
        div  bx
        dec  di
        add  dl, '0'
        mov  [di], dl
        loop .cv
        ; blank leading zeros (keep the units digit)
        mov  cl, [si + 2]
        dec  cx
        sub  cl, [si + 3]
        mov  di, numbuf
        jcxz .bd
.bl:    cmp  byte [di], '0'
        jne  .bd
        mov  byte [di], ' '
        inc  di
        loop .bl
.bd:    mov  cl, [si + 2]               ; CX = total characters
        cmp  byte [si + 3], 0
        je   .draw
        mov  bx, cx                     ; one decimal: "nn.n"
        mov  al, [numbuf + bx - 1]
        mov  [numbuf + bx], al
        mov  byte [numbuf + bx - 1], '.'
        inc  cx
.draw:  mov  dx, [si]                   ; DL = row, DH = column
        xchg dl, dh
        xor  bx, bx
.ch:    mov  al, [numbuf + bx]
        cmp  al, [si + 4 + bx]
        je   .same
        mov  [si + 4 + bx], al
        call draw_glyph
.same:  inc  dl
        inc  bx
        loop .ch
        POPALL
        ret

; DX = position (DH = row, DL = column), SI = TEXT_LEN characters. ES = VRAM.
draw_text:
        PUSHALL
        mov  cx, TEXT_LEN
.l:     lodsb
        call draw_glyph
        inc  dl
        loop .l
        POPALL
        ret

; Shift clock: AX = seconds left -> "mm:ss" at row 0, CLOCK_COL. ES = VRAM.
draw_clock:
        cmp  ax, 99 * 60 + 59
        jbe  .m
        mov  ax, 99 * 60 + 59           ; (test hook values: 2 digits only)
.m:     mov  bl, 60
        div  bl                         ; AL = minutes, AH = seconds
        mov  dl, ah
        aam                             ; AH = tens, AL = units (base 10)
        mov  cx, ax
        mov  al, dl
        aam
        mov  dx, AT(0, CLOCK_COL)
        push ax
        mov  al, ' '
        test ch, ch
        jz   .t
        mov  al, ch
        add  al, '0'
.t:     call draw_glyph
        inc  dl
        mov  al, cl
        add  al, '0'
        call draw_glyph
        inc  dl
        mov  al, ':'
        call draw_glyph
        pop  cx
        inc  dl
        mov  al, ch
        add  al, '0'
        call draw_glyph
        inc  dl
        mov  al, cl
        add  al, '0'
        jmp  draw_glyph

; Draw HUD arrow AL (0..15) at ARW_XB / ARW_Y. ES = VRAM.
draw_arrow:
        mov  ah, ARW_WB * ARW_H
        mul  ah
        add  ax, arrow_gfx
        mov  si, ax
        mov  bx, ARW_Y * 2
        mov  dx, ARW_H
.l:     mov  di, [row_lut + bx]
        add  di, ARW_XB
        mov  cx, ARW_WB / 2
        rep  movsw
        add  bx, 2
        dec  dx
        jnz  .l
        ret

; Patience bar: AL = 0..100 filled pixels. The frame lines are drawn only
; the first time (pat_shown = FFh), then just the 4 fill lines (56 bytes).
; ES = VRAM.
draw_patience:
        mov  cl, al
        mov  byte [bar_buf], 0Ch        ; left frame: pixels 532, 533
        mov  bx, 1
.f:     cmp  cl, 8
        jb   .part
        mov  byte [bar_buf + bx], 0FFh
        sub  cl, 8
        inc  bx
        jmp  .f
.part:  mov  al, 0FFh                   ; top CL bits
        shr  al, cl
        not  al
        mov  [bar_buf + bx], al
.z:     inc  bx
        cmp  bx, PAT_WB
        jae  .e
        mov  byte [bar_buf + bx], 0
        jmp  .z
.e:     or   byte [bar_buf + PAT_WB - 1], 03h   ; right frame: pixels 638, 639
        mov  bx, (PAT_Y + 1) * 2
        mov  dx, 4
.l:     mov  si, bar_buf
        call bar_line
        dec  dx
        jnz  .l
        cmp  byte [pat_shown], 0FFh
        jne  .r
        mov  si, bar_edge               ; bottom (BX already there) and top
        call bar_line
        mov  bx, PAT_Y * 2
        mov  si, bar_edge
        call bar_line
.r:     ret

; SI = PAT_WB bytes -> VRAM line row_lut[BX / 2], BX += 2
bar_line:
        mov  di, [row_lut + bx]
        add  di, PAT_XB
        mov  cx, PAT_WB / 2
        rep  movsw
        add  bx, 2
        ret

%macro FIELD 4                          ; row, col, digits, decimals
        db %1, %2, %3, %4
        times 8 db 0FFh
%endmacro

; =============================================================================
;  HUD update (dirty fields only)
; =============================================================================

; SI = string for a mode flag: str_on if AL != 0, else str_off
%macro ONOFF 2                          ; flag, position
        mov  dx, %2
        mov  si, str_off
        cmp  byte [%1], 0
        je   %%o
        mov  si, str_on
%%o:    call print_at
%endmacro

%macro SHOWNUM 2                        ; word variable, field
        mov  ax, [%1]
        mov  si, %2
        call print_field
%endmacro

update_hud:
        mov  ax, VRAM_SEG
        mov  es, ax

        SHOWNUM account, fld_account
        SHOWNUM fare, fld_fare
        SHOWNUM bonus, fld_bonus
        SHOWNUM time_left, fld_time
        SHOWNUM rides, fld_rides

        mov  al, [patience]
        cmp  al, [pat_shown]
        je   .arrow
        call draw_patience
        mov  al, [patience]
        mov  [pat_shown], al
.arrow: mov  al, [arrow_dir]
        cmp  al, [arrow_shown]
        je   .name
        mov  [arrow_shown], al
        call draw_arrow
.name:  cmp  byte [name_dirty], 0
        je   .msg
        mov  byte [name_dirty], 0
        mov  si, [name_ptr]
        mov  dx, AT(6, HUD_COL)
        call draw_text
.msg:   cmp  byte [msg_dirty], 0
        je   .map
        mov  byte [msg_dirty], 0
        mov  si, [msg_ptr]
        mov  dx, AT(10, HUD_COL)
        call draw_text
.map:   call update_markers
        mov  ax, [shift_left]           ; shift clock, once per second
        cmp  ax, [clock_shown]
        je   .sec
        mov  [clock_shown], ax
        call draw_clock

        ; once per second: FPS, blit time
.sec:   mov  ax, [tick_lo]
        sub  ax, [fps_tick]
        cmp  ax, 120
        jb   .modes
        add  word [fps_tick], 120
        cmp  ax, 240
        jb   .fps
        mov  ax, [tick_lo]              ; far behind: resync
        mov  [fps_tick], ax
.fps:   xor  ax, ax
        xchg ax, [fps_frames]
        mov  si, fld_fps
        call print_field
        mov  ax, [blit_time]
        mov  si, fld_blit
        call print_field

.modes: cmp  byte [modes_dirty], 0
        je   .done
        mov  byte [modes_dirty], 0
        mov  dx, AT(22, HUD_COL + 6)
        mov  si, str_cap
        cmp  byte [cap_off], 0
        je   .m2
        mov  si, str_off
.m2:    call print_at
        ONOFF inv_mode, AT(22, HUD_COL + 14)
        mov  dx, AT(0, HUD_COL + 17)
        mov  si, str_on
        cmp  byte [snd_off], 0
        je   .m3
        mov  si, str_off
.m3:    call print_at
.done:  ret

; =============================================================================
;  Game: passengers, destinations, fares
; =============================================================================

; 16-bit Galois LFSR -> AX (also stirred once per frame). Preserves others.
lfsr_next:
        mov  ax, [lfsr]
        shr  ax, 1
        jnc  .n
        xor  ax, 0B400h
.n:     mov  [lfsr], ax
        ret

; AX = |a|, BX = |b| -> AX = max + 3 * min / 8 (octant distance). Clobbers BX, CX.
octant:
        cmp  ax, bx
        jae  .m
        xchg ax, bx
.m:     mov  cx, bx
        shl  bx, 1
        add  bx, cx
        mov  cl, 3
        shr  bx, cl
        add  ax, bx
        ret

; AX = |dy| in lines -> AX = visual units (* 2.5, the pixel aspect)
aspect_y:
        mov  cx, ax
        shl  ax, 1
        shr  cx, 1
        add  ax, cx
        ret

; AX = x, DX = y -> AX = visual octant distance from the taxi.
; Preserves BX, SI, DI, BP (clobbers CX, DX).
dist_taxi:
        push bx
        sub  ax, [pos_x]
        call abs_ax
        push ax
        mov  ax, dx
        sub  ax, [pos_y]
        call abs_ax
        call aspect_y
        pop  bx
        call octant
        pop  bx
        ret

; AX = |minor|, BX = |major| -> DL = 0 (axis), 1 (half diagonal), 2 (diagonal)
calc_subsector:
        mov  dx, ax
        shl  dx, 1
        shl  dx, 1
        add  dx, ax          ; 5a
        cmp  dx, bx          ; 5a < b  (< 11,31°)
        jb   .s0
        mov  dx, ax
        shl  dx, 1
        add  dx, ax          ; 3a
        mov  cx, bx
        shl  cx, 1           ; 2b
        cmp  dx, cx          ; 3a < 2b (< 33,69°)
        jb   .s1
        mov  dl, 2
        ret
.s0:    xor  dl, dl
        ret
.s1:    mov  dl, 1
        ret

; Vector taxi -> target: arrow direction (0 = east, clockwise, 16 steps,
; division-free) and the "near" flag (octant distance in px / lines).
target_vec:
        mov  ax, [tgt_x]
        sub  ax, [pos_x]
        mov  [t_dx], ax
        mov  ax, [tgt_y]
        sub  ax, [pos_y]
        mov  [t_dy], ax
        ; near: max(|dx|, |dy|) + 3/8 min <= NEAR_PX, in screen px / lines
        call abs_ax
        mov  bx, ax
        mov  ax, [t_dx]
        call abs_ax
        call octant
        cmp  ax, NEAR_PX
        mov  al, 0
        ja   .far
        inc  al
.far:   mov  [t_near], al
        ; direction: angle within the quadrant in 22.5 degree steps (0..4)
        mov  ax, [t_dy]
        call abs_ax
        call aspect_y
        mov  bx, ax                     ; BX = |dy| visual
        mov  ax, [t_dx]
        call abs_ax                     ; AX = |dx|
        cmp  ax, bx
        jb   .ymaj
        xchg ax, bx                     ; minor = |dy|, major = |dx|
        call calc_subsector             ; DL = angle from the x axis
        jmp  .quad
.ymaj:  call calc_subsector             ; minor = |dx|, major = |dy|
        neg  dl
        add  dl, 4                      ; angle from the x axis = 4 - sub
.quad:  cmp  word [t_dx], 0
        jge  .xp
        neg  dl                         ; west half: 8 - a (S) / 8 + a (N)
        cmp  word [t_dy], 0
        jge  .w
        neg  dl
.w:     add  dl, 8
        jmp  .st
.xp:    cmp  word [t_dy], 0
        jge  .st
        neg  dl                         ; north-east: 16 - a
.st:    and  dl, 15
        mov  [arrow_dir], dl
        ret

; One more waiting passenger: a random free pickup spot at least SPAWN_MIN
; from the taxi (so nobody pops up on screen). About half the spots are
; free, so this takes a few tries. Preserves all registers.
spawn_one:
        PUSHALL
.t:     call lfsr_next
        and  ax, NUM_PICKUP - 1
        mov  di, ax
        cmp  byte [spot_busy + di], 0
        jne  .t
        call pickup_xy
        call dist_taxi
        cmp  ax, SPAWN_MIN
        jb   .t
        mov  byte [spot_busy + di], 1
        POPALL
        ret

; AX = pickup index -> AX = x, DX = y. Preserves the others.
pickup_xy:
        push bx
        mov  bx, ax
        shl  bx, 1
        shl  bx, 1
        mov  ax, [pickup_pos + bx]
        mov  dx, [pickup_pos + bx + 2]
        pop  bx
        ret

init_passengers:
        mov  cx, NUM_WAIT
.s:     call spawn_one
        loop .s
        ; fall through
; Look for passengers again: no arrow, no destination
start_search:
        mov  byte [g_state], ST_WAVING
        mov  word [time_left], 0
        mov  word [fare], 0
        mov  byte [patience], 0         ; empty bar while nobody is aboard
        mov  word [name_ptr], str_search
        mov  byte [name_dirty], 1
        mov  si, msg_wave
        jmp  set_msg

; AX = x, DX = y -> CF = 1 if the taxi is within NEAR_PX (octant distance
; in screen px / lines). Preserves BX, SI, DI, BP.
near_xy:
        push bx
        sub  ax, [pos_x]
        call abs_ax
        mov  bx, ax
        mov  ax, dx
        sub  ax, [pos_y]
        call abs_ax
        call octant
        pop  bx
        cmp  ax, NEAR_PX + 1
        ret

; Passenger in: draw a trip length (short ones are more frequent), take the
; destination (>= DEST_MIN away) whose distance comes closest to it; fare
; and time follow the real distance.
pick_dest:
        call lfsr_next                  ; bits 0-4 first place, 5-7 length class,
        mov  dx, ax                     ;   8-15 spread within it (0..1020)
        mov  bl, dh
        xor  bh, bh
        shl  bx, 1
        shl  bx, 1
        mov  si, ax
        mov  cl, 4
        shr  si, cl
        and  si, 14
        add  bx, [trip_len + si]
        mov  [trip_want], bx
        mov  bx, ax
        and  bx, NUM_DEST - 1
        shl  bx, 1
        shl  bx, 1
        mov  bp, 0FFFFh                 ; BP = smallest deviation, SI = its place,
        mov  si, bx                     ;   DI = its distance
        mov  di, DEST_MIN
        mov  cx, NUM_DEST
.t:     push cx
        mov  ax, [dest_pos + bx]
        mov  dx, [dest_pos + bx + 2]
        call dist_taxi
        pop  cx
        cmp  ax, DEST_MIN
        jb   .n
        mov  dx, ax
        sub  ax, [trip_want]
        call abs_ax
        cmp  ax, bp
        jae  .n
        mov  bp, ax
        mov  si, bx
        mov  di, dx
.n:     add  bx, 4
        and  bx, NUM_DEST * 4 - 1
        loop .t
        mov  bx, si
        mov  ax, di
.ok:    push ax
        mov  ax, [dest_pos + bx]
        mov  [tgt_x], ax
        mov  ax, [dest_pos + bx + 2]
        mov  [tgt_y], ax
        shr  bx, 1                      ; name = dest_name + i * 20
        shr  bx, 1
        mov  ax, bx
        mov  cl, 2
        shl  ax, cl
        add  ax, bx
        shl  ax, cl                     ; i * 20
        add  ax, dest_name
        mov  [name_ptr], ax
        mov  byte [name_dirty], 1
        pop  ax                         ; AX = distance
        mov  cl, 7
        mov  bx, ax
        shr  bx, cl
        add  bx, FARE_BASE
        mov  [fare], bx
        mov  bx, ax                     ; time = base + d/128 + d/256
        shr  bx, cl
        shr  ax, cl
        shr  ax, 1
        add  ax, bx
        add  ax, TIME_BASE
        mov  [time_left], ax
        mov  word [sec_acc], 0
        mov  si, msg_short
        cmp  di, TRIP_SHORT
        jb   set_msg
        mov  si, msg_long
        cmp  di, TRIP_LONG
        jae  set_msg
        mov  si, msg_drive
        ; fall through
; SI = message (TEXT_LEN characters)
set_msg:
        mov  [msg_ptr], si
        mov  byte [msg_dirty], 1
        ret

; CF = 1 if the taxi is nearly standing
is_slow:
        mov  ax, [vx]
        call abs_ax
        cmp  ax, SLOW_V
        jae  .no
        mov  ax, [vy]
        call abs_ax
        cmp  ax, SLOW_V
        jae  .no
        stc
        ret
.no:    clc
        ret

; Overlay = passenger standing at the target point (AL = 1: show)
show_pax:
        mov  word [S0(ov_ptr)], 0
        test al, al
        jz   .r
        mov  ax, [tgt_x]
        sub  ax, PAX_WB * 4
        mov  [S0(ov_x)], ax
        mov  ax, [tgt_y]
        sub  ax, PAX_H / 2
        mov  [S0(ov_y)], ax
        mov  word [S0(ov_ptr)], pax_ovl
        mov  byte [S0(ov_wb)], PAX_WB
        mov  byte [S0(ov_h)], PAX_H
.r:     ret

; Once per frame: sparks after heavy impacts (any state) and the crash
; cooldown. -> [g_hit] = impact to punish (0: none or still cooling down)
crash_fx:
        mov  ax, [g_dt]
        sub  [fx_timer], ax
        jg   .f1
        mov  word [fx_timer], 0
        mov  word [FX(ov_ptr)], 0       ; sparks gone
.f1:    xor  ax, ax
        xchg ax, [hit_max]              ; strongest impact since the last frame
        cmp  ax, HIT_LIGHT
        jb   .nd
        call emit_debris                ; (particles, also against AI cars)
        mov  si, snd_thud               ; light: thud, heavy: crash noise
        cmp  ax, HIT_HEAVY
        jb   .snd
        mov  si, snd_crash
.snd:   call snd_play
.nd:    cmp  ax, HIT_HEAVY
        jb   .cool
        mov  bx, [hit_px]               ; sparks centred on the impact point
        sub  bx, SPK_WB * 4
        mov  [FX(ov_x)], bx
        mov  bx, [hit_py]
        sub  bx, SPK_H / 2
        mov  [FX(ov_y)], bx
        mov  word [FX(ov_ptr)], spark_ovl
        mov  byte [FX(ov_wb)], SPK_WB
        mov  byte [FX(ov_h)], SPK_H
        mov  word [fx_timer], SPARK_TICKS
.cool:  mov  cx, [crash_cool]
        jcxz .r
        sub  cx, [g_dt]
        jae  .c1
        xor  cx, cx
.c1:    mov  [crash_cool], cx
        xor  ax, ax                     ; cooling down: no penalty
.r:     mov  [g_hit], ax
        ret

; ES:DI = text, AX = value -> decimal digits (no leading zeros), DI advanced
put_num:
        mov  bx, 10
        xor  cx, cx
.d:     xor  dx, dx
        div  bx
        push dx
        inc  cx
        test ax, ax
        jnz  .d
.o:     pop  ax
        add  al, '0'
        stosb
        loop .o
        ret

; ES:DI = text, SI = null-terminated string -> copied, DI advanced.
; Preserves AX.
put_str:
        push ax
.l:     lodsb
        test al, al
        jz   .r
        stosb
        jmp  .l
.r:     pop  ax
        ret

; Crash with a passenger aboard: AX = impact (>= HIT_LIGHT).
; Light: fare - (fare/8 + fare/16) (-19 %, at least $1), patience -12.
; Heavy: the same fare cut, tip (time bonus) halved, patience -25.
; Shows the penalty in the status line. -> CF = 1 if the patience is used up.
penalty:
        mov  word [crash_cool], CRASH_COOL
        push ds
        pop  es
        mov  bx, ax                     ; BX = impact
        mov  ax, [fare]
        mov  cl, 3
        shr  ax, cl
        mov  cx, ax
        shr  ax, 1
        add  ax, cx                     ; AX = cut
        jnz  .c
        cmp  [fare], ax
        je   .c                         ; (no fare, nothing to cut)
        inc  ax
.c:     sub  [fare], ax
        mov  di, msg_buf
        mov  bp, PAT_LIGHT              ; (put_num clobbers AX..DX)
        cmp  bx, HIT_HEAVY
        jae  .heavy
        mov  si, str_hit1               ; "AUA! PREIS -$n"
        call put_str
        call put_num
        jmp  .msg
.heavy: inc  byte [tip_shift]           ; (at most 4: patience runs out first)
        mov  bp, PAT_HEAVY
        mov  si, str_hit2               ; "CRASH! -$n BONUS/2"
        call put_str
        call put_num
        mov  si, str_hit2b
        call put_str
.msg:   mov  cx, msg_buf + TEXT_LEN     ; pad with blanks
        sub  cx, di
        mov  al, ' '
        rep  stosb
        mov  si, msg_buf
        call set_msg
        mov  ax, bp
        mov  dl, al
        mov  al, [patience]
        sub  al, dl
        ja   .ok                        ; still > 0
        mov  byte [patience], 0
        stc
        ret
.ok:    mov  [patience], al
        clc
        ret

; SI = message: the passenger gets out without paying ($0, no tip) and
; runs off from the taxi's left side (door), then the search goes on.
bail_out:
        call set_msg
        inc  word [bailouts]
        mov  si, snd_bail               ; (outranks the crash of this frame)
        call snd_play
        mov  byte [g_state], ST_BAIL_OUT
        mov  word [g_timer], BAIL_TICKS
        xor  ax, ax
        mov  [fare], ax
        mov  [bonus], ax
        mov  [time_left], ax
        mov  byte [arrow_dir], 16       ; no arrow
        mov  word [name_ptr], str_none
        mov  byte [name_dirty], 1
        mov  al, [theta]                ; left of the heading, as 0 = E,
        sub  al, 64 - 32                ;   1 = S, 2 = W, 3 = N
        mov  cl, 6
        shr  al, cl
        mov  [bail_dir], al
        mov  ax, [pos_x]
        mov  [bail_x], ax
        mov  ax, [pos_y]
        mov  [bail_y], ax
        ; fall through
; Overlay slot 0 = running passenger, BAIL_TICKS - g_timer ticks after
; getting out: 60 px/s sideways or 22.5 lines/s up / down, legs swapping
; at the blink rate
bail_show:
        mov  ax, BAIL_TICKS
        sub  ax, [g_timer]              ; AX = ticks since getting out
        mov  bx, [bail_x]
        mov  dx, [bail_y]
        test byte [bail_dir], 1
        jnz  .vert
        shr  ax, 1                      ; E / W: e / 2 px
        add  ax, BAIL_OFF_X
        test byte [bail_dir], 2
        jz   .e
        neg  ax
.e:     add  bx, ax
        jmp  .set
.vert:  mov  cl, 3                      ; S / N: e * 3 / 16 lines
        shr  ax, cl
        mov  cx, ax
        shr  ax, 1
        add  ax, cx
        add  ax, BAIL_OFF_Y
        test byte [bail_dir], 2
        jz   .s
        neg  ax
.s:     add  dx, ax
.set:   sub  bx, PAX_WB * 4
        mov  [S0(ov_x)], bx
        sub  dx, PAX_H / 2
        mov  [S0(ov_y)], dx
        mov  ax, walk1_ovl
        cmp  byte [g_blink], 0
        je   .w
        mov  ax, walk2_ovl
.w:     mov  [S0(ov_ptr)], ax
        mov  byte [S0(ov_wb)], PAX_WB
        mov  byte [S0(ov_h)], PAX_H
        ret

; Once per frame: advance the passenger state machine.
game_update:
        call lfsr_next
        mov  ax, [tick_lo]
        mov  bx, ax
        sub  ax, [g_last]
        mov  [g_last], bx
        mov  [g_dt], ax
        xor  al, al                     ; blink phase
        test byte [tick_lo], BLINK_BIT
        jz   .ph
        inc  al
.ph:    mov  [g_blink], al
        ; shift clock (game time: frozen while paused); at 0 the main loop
        ; ends the shift after this frame
        mov  ax, [shift_acc]
        add  ax, [g_dt]
.sc:    cmp  ax, 120
        jb   .sc2
        sub  ax, 120
        cmp  word [shift_left], 0
        je   .sc
        dec  word [shift_left]
        jnz  .sc
        mov  byte [shift_over], 1
        jmp  .sc
.sc2:   mov  [shift_acc], ax
        call crash_fx
        xor  al, al                     ; R: throw the passenger out (a press in
        xchg al, [key_hit + SC_R]       ;   another state is dropped)
        test al, al
        jz   .nokick
        cmp  byte [g_state], ST_IN_TAXI
        jne  .nokick
        mov  si, msg_kick
        jmp  bail_out
.nokick:
        mov  al, [g_state]
        cmp  al, ST_WAVING
        je   .waving
        cmp  al, ST_BAIL_OUT
        je   .bail
        call target_vec

        mov  al, [g_state]
        cmp  al, ST_WAVING
        je   .waving
        cmp  al, ST_BOARDING
        je   .boarding
        cmp  al, ST_IN_TAXI
        je   .in_taxi

        ; --- DROPOFF: passenger stands at the destination, then the next one ---
        mov  al, 1
        call show_pax
        mov  ax, [g_dt]
        sub  [g_timer], ax
        jg   .r
        jmp  start_search

        ; --- BAIL_OUT: the passenger runs off, then look for the next one ---
.bail:  mov  ax, [g_dt]
        sub  [g_timer], ax
        jg   bail_show
        jmp  start_search

        ; --- WAVING: no arrow; stop next to one of the visible passengers ---
.waving:
        mov  byte [arrow_dir], 16
        xor  al, al                     ; (they are drawn by assign_waiting)
        call show_pax
        call is_slow
        jnc  .r
        xor  si, si
.v:     cmp  si, [vis_n]
        jae  .r
        mov  bx, si
        shl  bx, 1
        mov  bx, [vis_list + bx]        ; BX = pickup spot
        mov  ax, bx
        call pickup_xy
        push ax
        push dx
        call near_xy
        pop  dx
        pop  ax
        jc   .board
        inc  si
        jmp  .v
.board: mov  [g_slot], bx
        mov  [tgt_x], ax
        mov  [tgt_y], dx
        mov  byte [g_state], ST_BOARDING
        mov  word [g_timer], BOARD_TICKS
        mov  si, snd_board
        call snd_play
        mov  si, msg_board
        jmp  set_msg

.boarding:
        mov  al, 1
        call show_pax
        mov  ax, [g_dt]
        sub  [g_timer], ax
        jg   .r
        mov  byte [g_state], ST_IN_TAXI
        mov  byte [patience], PAT_MAX
        mov  byte [tip_shift], 0
        mov  word [crash_cool], 0
        call spawn_one                  ; a new passenger waits elsewhere
        mov  bx, [g_slot]
        mov  byte [spot_busy + bx], 0
        jmp  pick_dest

.in_taxi:
        ; crash: fare, tip and patience; patience used up -> passenger leaves
        mov  ax, [g_hit]
        cmp  ax, HIT_LIGHT
        jb   .cnt
        call penalty
        jnc  .cnt
        mov  si, msg_angry
        jmp  bail_out
        ; countdown in whole seconds; time up -> passenger leaves
.cnt:   mov  ax, [g_dt]
        add  ax, [sec_acc]
.sec:   cmp  ax, 120
        jb   .s2
        sub  ax, 120
        dec  word [time_left]
        jz   .late
        cmp  word [time_left], WARN_SECS
        ja   .sec
        mov  si, snd_warn               ; last seconds: beep every second
        call snd_play
        jmp  .sec
.late:  mov  si, msg_late
        jmp  bail_out
.s2:    mov  [sec_acc], ax
        mov  ax, [time_left]            ; tip = seconds left, halved per
        mov  cl, [tip_shift]            ;   heavy crash
        shr  ax, cl
        mov  [bonus], ax
        ; blinking target frame around the destination
        mov  word [S0(ov_ptr)], 0
        cmp  byte [g_blink], 0
        je   .arr
        mov  ax, [tgt_x]
        sub  ax, FRM_WB * 4
        mov  [S0(ov_x)], ax
        mov  ax, [tgt_y]
        sub  ax, FRM_H / 2
        mov  [S0(ov_y)], ax
        mov  word [S0(ov_ptr)], frame_ovl
        mov  byte [S0(ov_wb)], FRM_WB
        mov  byte [S0(ov_h)], FRM_H
.arr:   cmp  byte [t_near], 0
        je   .r
        call is_slow
        jnc  .r
        ; arrived: fare + tip (bonus)
        mov  ax, [bonus]
        add  ax, [fare]
        cmp  ax, [best_fare]
        jbe  .pay
        mov  [best_fare], ax
.pay:   add  [account], ax
        jnc  .acc
        mov  word [account], 0FFFFh     ; (saturate)
.acc:   inc  word [rides]
        mov  byte [g_state], ST_DROPOFF
        mov  word [g_timer], DROP_TICKS
        mov  word [name_ptr], str_none
        mov  byte [name_dirty], 1
        mov  si, snd_pay
        call snd_play
        mov  si, msg_paid
        jmp  set_msg
.r:     ret

; =============================================================================
;  Overlays: byte-aligned AND/OR images composited into the tile cache
;  (before the taxi, restored after it). Drawn only when fully inside the
;  viewport, like the taxi.
; =============================================================================
ov_draw:
        mov  byte [ov_vis], 0
        mov  si, [ov_ptr]
        test si, si
        jz   .out
        mov  ax, [ov_x]
        mov  cl, 3
        shr  ax, cl
        mov  bx, ax                     ; BX = world byte column
        mov  dx, [cam_x]
        shr  dx, cl
        sub  ax, dx
        mov  cl, [ov_wb]
        xor  ch, ch
        mov  dx, VP_WB
        sub  dx, cx
        cmp  ax, dx
        ja   .out                       ; (unsigned: also left of the viewport)
        mov  [ov_vbx], ax
        mov  ax, [ov_y]
        mov  dx, ax
        sub  dx, [cam_y]
        mov  cl, [ov_h]
        mov  di, VP_H
        sub  di, cx
        cmp  dx, di
        ja   .out
        mov  [ov_vy], dx
        mov  cl, CACHE_LINES            ; ring line -> byte offset
        div  cl
        mov  al, ah
        xor  ah, ah
        mov  cx, CACHE_PITCH
        mul  cx
        mov  [ov_di], ax
        mov  ax, bx                     ; ring column of the first byte
        mov  cl, CACHE_PITCH
        div  cl
        mov  al, ah
        xor  ah, ah
        mov  [ov_col], ax

        mov  byte [ov_vis], 1
        mov  es, [cache_seg]
        mov  di, [ov_di]
        mov  bp, [ov_savep]
        mov  al, [ov_h]
        mov  [ov_n], al
.line:  mov  bx, [ov_col]
        mov  cl, [ov_wb]
        xor  ch, ch
.b:     lodsw                           ; AL = keep, AH = ink
        mov  dl, [es:di + bx]
        mov  [bp], dl
        inc  bp
        and  dl, al
        or   dl, ah
        mov  [es:di + bx], dl
        inc  bx
        cmp  bx, CACHE_PITCH
        jb   .c
        xor  bx, bx
.c:     loop .b
        add  di, CACHE_PITCH
        cmp  di, CACHE_BYTES
        jb   .nw
        sub  di, CACHE_BYTES
.nw:    dec  byte [ov_n]
        jnz  .line
.out:   ret

ov_restore:
        cmp  byte [ov_vis], 0
        jne  .go
        ret
.go:    mov  es, [cache_seg]
        mov  di, [ov_di]
        mov  si, [ov_savep]
        mov  al, [ov_h]
        mov  [ov_n], al
.line:  mov  bx, [ov_col]
        mov  cl, [ov_wb]
        xor  ch, ch
.b:     lodsb
        mov  [es:di + bx], al
        inc  bx
        cmp  bx, CACHE_PITCH
        jb   .c
        xor  bx, bx
.c:     loop .b
        add  di, CACHE_PITCH
        cmp  di, CACHE_BYTES
        jb   .nw
        sub  di, CACHE_BYTES
.nw:    dec  byte [ov_n]
        jnz  .line
        ret


; --- Overlay slots ------------------------------------------------------------
; AL = slot -> SI = its record. Clobbers AX.
ov_rec:
        mov  ah, OV_SIZE
        mul  ah
        add  ax, ov_slots
        mov  si, ax
        ret

; AL = slot -> working set
ov_load:
        push ds
        pop  es
        call ov_rec
        mov  di, ov_ptr
        mov  cx, OV_SIZE / 2
        rep  movsw
        ret

; working set -> slot [ov_k]
ov_store:
        push ds
        pop  es
        mov  al, [ov_k]
        call ov_rec
        mov  di, si
        mov  si, ov_ptr
        mov  cx, OV_SIZE / 2
        rep  movsw
        ret

; Run %1 for slots %3..%4 (%2 = 1: forward, store back; 0: backward, read only)
%macro OV_EACH 4
%if %2
        mov  byte [ov_k], %3
%%l:    mov  al, [ov_k]
        call ov_load
        call %1
        call ov_store
        inc  byte [ov_k]
        cmp  byte [ov_k], %4
        jbe  %%l
%else
        mov  byte [ov_k], %4
%%l:    mov  al, [ov_k]
        call ov_load
        call %1
        dec  byte [ov_k]
  %if %3 == 0
        jns  %%l
  %else
        cmp  byte [ov_k], %3
        jge  %%l
  %endif
%endif
        ret
%endmacro

ov_draw_all:            OV_EACH ov_draw, 1, 0, OV_FX - 1        ; below the taxi
fx_draw:                OV_EACH ov_draw, 1, OV_FX, OV_FX        ; above it
fx_restore:             OV_EACH ov_restore, 0, OV_FX, OV_FX
ov_restore_all:         OV_EACH ov_restore, 0, 0, OV_FX - 1
ov_blit_dirty_all:      OV_EACH ov_blit_dirty, 0, 0, OV_SLOTS - 1
ov_store_prev_all:      OV_EACH ov_store_prev, 1, 0, OV_SLOTS - 1
%if OV_FX != OV_SLOTS - 1 || OV_WAIT != OV_FX - 1
  %error "slot layout: 0 target, 1..OV_WAIT waiting, OV_FX last"
%endif

; Save-under buffers: slot 0 MAX_OV_BYTES, 1..OV_WAIT a passenger each,
; then the sparks slot (last, so its size never moves another buffer)
init_overlays:
        mov  dx, ov_save0
        mov  byte [ov_k], 0
.l:     mov  al, [ov_k]
        call ov_rec
        mov  [si + ov_savep - ov_ptr], dx
        cmp  byte [ov_k], 0
        mov  ax, PAX_WB * PAX_H
        jne  .w
        mov  ax, MAX_OV_BYTES
.w:     add  dx, ax
        inc  byte [ov_k]
        cmp  byte [ov_k], OV_SLOTS
        jb   .l
        ret

; Waiting passengers fully inside the viewport -> vis_list (at most
; OV_WAIT; checked for boarding next frame) and, in the light blink
; phase, overlay slots 1..OV_WAIT. The one getting in is drawn steady in slot 0.
; Only the spots of the metatile rows the viewport touches are scanned.
assign_waiting:
        mov  word [vis_n], 0
        mov  bx, [cam_y]
        mov  cl, 6
        shr  bx, cl
        shl  bx, 1
        mov  bp, [pickup_row + bx]      ; BP = first spot
        mov  bx, [cam_y]
        add  bx, VP_H + 63
        shr  bx, cl
        cmp  bx, MAP_BLOCKS
        jbe  .r1
        mov  bx, MAP_BLOCKS
.r1:    shl  bx, 1
        mov  bx, [pickup_row + bx]
        mov  [w_end], bx                ; end of the scan
.p:     cmp  bp, [w_end]
        jae  .fill
        cmp  byte [spot_busy + bp], 0
        je   .next
        cmp  byte [g_state], ST_BOARDING
        jne  .p1
        cmp  bp, [g_slot]               ; (drawn steady in slot 0)
        je   .next
.p1:    mov  ax, bp
        call pickup_xy
        sub  ax, PAX_WB * 4
        sub  ax, [cam_x]
        cmp  ax, VP_W - PAX_WB * 8
        ja   .next
        sub  dx, PAX_H / 2
        sub  dx, [cam_y]
        cmp  dx, VP_H - PAX_H
        ja   .next
        mov  bx, [vis_n]
        shl  bx, 1
        mov  [vis_list + bx], bp
        shr  bx, 1
        inc  bx
        mov  [vis_n], bx
        cmp  bx, OV_WAIT
        jae  .fill
.next:  inc  bp
        jmp  .p

.fill:  mov  byte [ov_k], 1
.f:     mov  al, [ov_k]
        call ov_rec                     ; SI = slot record
        mov  word [si], 0
        cmp  byte [g_blink], 0
        je   .fn
        mov  bl, [ov_k]
        dec  bl
        xor  bh, bh
        cmp  bx, [vis_n]
        jae  .fn
        shl  bx, 1
        mov  ax, [vis_list + bx]
        call pickup_xy
        sub  ax, PAX_WB * 4
        sub  dx, PAX_H / 2
        mov  [si + ov_x - ov_ptr], ax
        mov  [si + ov_y - ov_ptr], dx
        mov  word [si], pax_ovl
        mov  byte [si + ov_wb - ov_ptr], PAX_WB
        mov  byte [si + ov_h - ov_ptr], PAX_H
.fn:    inc  byte [ov_k]
        cmp  byte [ov_k], OV_WAIT
        jbe  .f
        ret

; Camera unchanged: blit the overlay's old and new rectangle if it appeared,
; vanished, moved or changed its image.
ov_blit_dirty:
        mov  al, [ov_vis]
        cmp  al, [ovp_vis]
        jne  .chg
        test al, al
        jz   .r
        mov  ax, [ov_vbx]
        cmp  ax, [ovp_vbx]
        jne  .chg
        mov  ax, [ov_vy]
        cmp  ax, [ovp_vy]
        jne  .chg
        mov  ax, [ov_ptr]
        cmp  ax, [ovp_ptr]
        jne  .chg
.r:     ret
.chg:   cmp  byte [ovp_vis], 0
        je   .new
        mov  ax, [ovp_vbx]
        mov  dx, [ovp_vy]
        mov  cl, [ovp_wb]
        xor  ch, ch
        mov  bl, [ovp_h]
        xor  bh, bh
        call blit_rect
.new:   cmp  byte [ov_vis], 0
        je   .r
        mov  ax, [ov_vbx]
        mov  dx, [ov_vy]
        mov  cl, [ov_wb]
        xor  ch, ch
        mov  bl, [ov_h]
        xor  bh, bh
        jmp  blit_rect

ov_store_prev:
        mov  al, [ov_vis]
        mov  [ovp_vis], al
        mov  ax, [ov_vbx]
        mov  [ovp_vbx], ax
        mov  ax, [ov_vy]
        mov  [ovp_vy], ax
        mov  ax, [ov_ptr]
        mov  [ovp_ptr], ax
        mov  al, [ov_wb]
        mov  [ovp_wb], al
        mov  al, [ov_h]
        mov  [ovp_h], al
        ret

; =============================================================================
;  Traffic: AI cars, pedestrians and particles in SoA pools
; -----------------------------------------------------------------------------
;  One AI step every second physics step (15 Hz), driven by the tick count,
;  so everything is deterministic (decisions from the LFSR).
;  - Cars drive from tile centre to tile centre. At a centre they pick the
;    next direction: candidates in LFSR order, legal if the tile has the
;    attribute bit (0-3: N/E/S/W), the neighbour has the same bit and it is
;    not straight back (only allowed at a dead end). The car claims the next
;    tile; a tile that another car holds (current or claimed) is not entered,
;    so cars keep their distance and never overlap. Before every move and
;    turn the car's box is tested against the taxi's box (AABB): it waits
;    instead of touching it.
;  - Blocked for WAIT_MAX steps out of sight, or WAIT_KILL steps by other
;    cars anywhere, a car vanishes (no gridlock lasts). The taxi only makes
;    it wait. When the taxi hits a car (col_test), the taxi bounces like off
;    a wall (impact -> crash penalties) and the car stands for STUN_STEPS.
;  - Pedestrians walk on plain sidewalk tiles (WALK, not solid / rough /
;    road), random turns at tile centres; they cannot be hit: when the taxi
;    comes close they turn round and run for a second (the taxi is drawn
;    above them anyway).
;  - Particles: dust behind the sliding taxi or on rough ground, debris at
;    crashes.
;  - New cars / pedestrians appear on a random tile of the ring just outside
;    the viewport, heading in; anything further than KEEP_X / KEEP_Y outside
;    is removed.
; =============================================================================

; AX = tile (AH = ty, AL = tx) -> AL = attribute. Preserves all but AX.
attr_tw:
        push bx
        push cx
        push dx
        mov  cl, al
        xor  ch, ch
        mov  dl, ah
        xor  dh, dh
        call base_tile
        mov  al, [tile_attr + bx]
        pop  dx
        pop  cx
        pop  bx
        ret

; AX = tile, BL = direction (0 E, 1 S, 2 W, 3 N) -> AX = neighbour tile,
; CF = 1 if that is off the map
step_tile:
        cmp  bl, 1
        jb   .e
        je   .s
        cmp  bl, 2
        je   .w
        sub  ah, 1                      ; N (CF if ty was 0)
        ret
.e:     add  al, 1
        ret
.s:     add  ah, 1
        ret
.w:     sub  al, 1
        ret

; CX = x, DX = y, AX = distance, BL = direction -> CX / DX moved
add_dir:
        cmp  bl, 1
        jb   .e
        je   .s
        cmp  bl, 2
        je   .w
        sub  dx, ax
        ret
.e:     add  cx, ax
        ret
.s:     add  dx, ax
        ret
.w:     sub  cx, ax
        ret

; AX = tile -> CX = centre x, DX = centre y. Clobbers AX.
tile_centre:
        mov  dl, ah
        xor  dh, dh
        xor  ah, ah
        mov  cl, 5
        shl  ax, cl
        add  ax, TILE_W / 2
        mov  cl, 4
        shl  dx, cl
        add  dx, TILE_H / 2
        mov  cx, ax
        ret

; AX = x, DX = y -> AX = tile. Clobbers CL, DX.
tile_of:
        mov  cl, 5
        shr  ax, cl
        mov  cl, 4
        shr  dx, cl
        mov  ah, dl
        ret

; AX = tile, DI = own car -> CF = 1 if another car holds it (current or
; claimed tile). Preserves all registers.
tile_held:
        push bx
        push si
        xor  bx, bx
        xor  si, si
.l:     cmp  bx, di
        je   .n
        cmp  byte [car_on + bx], 0
        je   .n
        cmp  ax, [car_t + si]
        je   .yes
        cmp  ax, [car_n + si]
        je   .yes
.n:     inc  bx
        add  si, 2
        cmp  bx, NCAR
        jb   .l
        pop  si
        pop  bx
        clc
        ret
.yes:   pop  si
        pop  bx
        stc
        ret

; AX = sprite left (even), DX = sprite top, BL = angle -> q_x0..q_y1 = the
; taxi's collision box. Clobbers BX, CX.
taxi_box_at:
        xor  bh, bh
        shl  bx, 1
        shl  bx, 1
        mov  cl, [taxi_box + bx]
        xor  ch, ch
        add  cx, ax
        mov  [q_x0], cx
        mov  cl, [taxi_box + bx + 1]
        xor  ch, ch
        add  cx, ax
        mov  [q_x1], cx
        mov  cl, [taxi_box + bx + 2]
        xor  ch, ch
        add  cx, dx
        mov  [q_y0], cx
        mov  cl, [taxi_box + bx + 3]
        xor  ch, ch
        add  cx, dx
        mov  [q_y1], cx
        ret

; Box q_x0..q_y1 against the active cars -> CF = 1 and hit_car = car + 1
; on overlap. Clobbers AX, BX, SI.
q_vs_cars:
        xor  bx, bx
        xor  si, si
.l:     cmp  byte [car_on + bx], 0
        je   .n
        mov  ax, [q_x0]
        cmp  ax, [car_bx1 + si]
        jg   .n
        mov  ax, [q_x1]
        cmp  ax, [car_bx0 + si]
        jl   .n
        mov  ax, [q_y0]
        cmp  ax, [car_by1 + si]
        jg   .n
        mov  ax, [q_y1]
        cmp  ax, [car_by0 + si]
        jl   .n
        inc  bx
        mov  [hit_car], bl
        stc
        ret
.n:     inc  bx
        add  si, 2
        cmp  bx, NCAR
        jb   .l
        clc
        ret

; The taxi ran into an AI car (hit_car = car + 1): it stands for a while.
; Clobbers BX.
car_bumped:
        mov  bl, [hit_car]
        test bl, bl
        jz   .r
        xor  bh, bh
        mov  byte [car_stun + bx - 1], STUN_STEPS
        mov  byte [car_hit + bx - 1], 1
.r:     ret

; The taxi's box at its current position -> tb_x0..tb_y1
taxi_box_now:
        mov  ax, [pos_x]
        sub  ax, SPR_ANCHOR_X
        and  al, 0FEh
        mov  dx, [pos_y]
        sub  dx, SPR_ANCHOR_Y
        mov  bl, [spr_idx]
        call taxi_box_at
        push ds
        pop  es
        mov  si, q_x0
        mov  di, tb_x0
        mov  cx, 4
        rep  movsw
        ret

; Box n_x0..n_y1, stretched by a small gap towards direction BL (front
; only: a car touched from behind can still drive off), against the taxi's
; box -> CF = 1 if they overlap. Preserves all but AX.
nb_vs_taxi:
        push cx
        push dx
        push si
        push di
        mov  si, [n_x0]
        mov  di, [n_x1]
        mov  cx, [n_y0]
        mov  dx, [n_y1]
        cmp  bl, 1
        jb   .e
        je   .s
        cmp  bl, 3
        jb   .w
        ja   .t                         ; 4: no gap at all
        sub  cx, GAP_Y                  ; N
        jmp  .t
.e:     add  di, GAP_X
        jmp  .t
.s:     add  dx, GAP_Y
        jmp  .t
.w:     sub  si, GAP_X
.t:     cmp  si, [tb_x1]
        jg   .no
        cmp  di, [tb_x0]
        jl   .no
        cmp  cx, [tb_y1]
        jg   .no
        cmp  dx, [tb_y0]
        jl   .no
        stc
        jmp  .r
.no:    clc
.r:     pop  di
        pop  si
        pop  dx
        pop  cx
        ret

; CX = x, DX = y, AL = car sprite (type * 4 + direction) -> n_x0..n_y1.
; Preserves all but AX.
car_box_at:
        push bx
        xor  ah, ah
        shl  ax, 1
        shl  ax, 1
        mov  bx, ax
        mov  al, [car_boxo + bx]
        cbw
        add  ax, cx
        mov  [n_x0], ax
        mov  al, [car_boxo + bx + 1]
        cbw
        add  ax, cx
        mov  [n_x1], ax
        mov  al, [car_boxo + bx + 2]
        cbw
        add  ax, dx
        mov  [n_y0], ax
        mov  al, [car_boxo + bx + 3]
        cbw
        add  ax, dx
        mov  [n_y1], ax
        pop  bx
        ret

; n_x0..n_y1 -> box of car SI / 2
car_set_box:
        mov  ax, [n_x0]
        mov  [car_bx0 + si], ax
        mov  ax, [n_x1]
        mov  [car_bx1 + si], ax
        mov  ax, [n_y0]
        mov  [car_by0 + si], ax
        mov  ax, [n_y1]
        mov  [car_by1 + si], ax
        ret

; CF = 1 if the box of car SI / 2 touches the viewport
car_visible:
        mov  ax, [car_bx1 + si]
        cmp  ax, [cam_x]
        jl   .no
        mov  ax, [cam_x]
        add  ax, VP_W - 1
        cmp  ax, [car_bx0 + si]
        jl   .no
        mov  ax, [car_by1 + si]
        cmp  ax, [cam_y]
        jl   .no
        mov  ax, [cam_y]
        add  ax, VP_H - 1
        cmp  ax, [car_by0 + si]
        jl   .no
        stc
        ret
.no:    clc
        ret

; --- One AI step (15 Hz) --------------------------------------------------------
ai_step:
        cmp  byte [ai_off], 0
        je   .on
        push ds                         ; debug switch: no cars, no pedestrians
        pop  es
        xor  al, al
        mov  di, car_on
        mov  cx, NCAR
        rep  stosb
        mov  di, ped_on
        mov  cx, NPED
        rep  stosb
        jmp  .parts
.on:    call taxi_box_now
        xor  di, di
        xor  si, si
.c:     cmp  byte [car_on + di], 0
        je   .cn
        call car_step
.cn:    inc  di
        add  si, 2
        cmp  di, NCAR
        jb   .c
        xor  di, di
        xor  si, si
.p:     cmp  byte [ped_on + di], 0
        je   .pn
        call ped_step
.pn:    inc  di
        add  si, 2
        cmp  di, NPED
        jb   .p
.parts: call part_step
        call emit_dust
        mov  byte [ai_spawn], 1
        ret

; The horn: 3 of 4 cars near the taxi swerve for a random time, mostly to
; the side away from it. Clobbers AX, BX, CX, DX, SI, DI.
horn_cars:
        xor  di, di
        xor  si, si
.l:     cmp  byte [car_on + di], 0
        je   .n
        mov  ax, [car_x + si]
        sub  ax, [pos_x]
        mov  bx, ax                     ; BX = dx
        call abs_ax
        cmp  ax, HORN_X
        ja   .n
        mov  ax, [car_y + si]
        sub  ax, [pos_y]
        mov  dx, ax                     ; DX = dy
        call abs_ax
        cmp  ax, HORN_Y
        ja   .n
        mov  cx, 5                      ; (fresh bits for every car)
.r:     call lfsr_next
        loop .r
        test al, 3
        jz   .n                         ; does not care
        test byte [car_dir + di], 1
        jnz  .s                         ; N / S: swerves in x
        mov  bx, dx
.s:     mov  cl, 1
        test bx, bx
        jns  .p
        neg  cl
.p:     test al, 1Ch
        jnz  .k
        neg  cl                         ; 1 of 8 to the wrong side
.k:     mov  [car_side + di], cl
        and  ah, 15
        add  ah, SWERVE_STEPS
        mov  [car_swerve + di], ah
.n:     inc  di
        add  si, 2
        cmp  di, NCAR
        jb   .l
        ret

; Car DI (SI = 2 * DI): one step sideways towards its swerve offset, or back
; to the lane centre; not if it would touch the taxi.
car_shift:
        xor  ax, ax                     ; AL = target offset, AH = step
        cmp  byte [car_swerve + di], 0
        je   .t
        dec  byte [car_swerve + di]
        mov  al, SWERVE_Y
        test byte [car_dir + di], 1
        jz   .v
        mov  al, SWERVE_X
.v:     cmp  byte [car_side + di], 0
        jge  .t
        neg  al
.t:     sub  al, [car_off + di]
        jz   .r
        mov  ax, 1                      ; (MOV keeps the flags)
        jg   .d
        neg  ax
.d:     mov  cx, [car_x + si]
        mov  dx, [car_y + si]
        mov  bl, [car_dir + di]
        test bl, 1
        jz   .h
        shl  ax, 1                      ; 2 px sideways ...
        add  cx, ax
        jmp  .m
.h:     add  dx, ax                     ; ... or 1 line
.m:     mov  bh, al
        mov  al, [car_type + di]
        shl  al, 1
        shl  al, 1
        add  al, bl
        call car_box_at
        mov  bl, 4                      ; no gap
        call nb_vs_taxi
        jc   .r
        mov  [car_x + si], cx
        mov  [car_y + si], dx
        add  [car_off + di], bh
        call car_set_box
.r:     ret

; Car DI (SI = 2 * DI): stunned, choose a direction at a tile centre, move
car_step:
        cmp  byte [car_stun + di], 0
        je   .go
        dec  byte [car_stun + di]
        mov  cx, [car_x + si]           ; taxi still in front: the time
        mov  dx, [car_y + si]           ; starts over
        mov  bl, [car_dir + di]
        mov  ax, STUN_LOOK_X
        test bl, 1
        jz   .sh
        mov  ax, STUN_LOOK_Y
.sh:    call add_dir
        mov  al, [car_type + di]
        shl  al, 1
        shl  al, 1
        add  al, bl
        call car_box_at
        call nb_vs_taxi
        jnc  .st
        mov  byte [car_stun + di], STUN_STEPS
.st:    ret
.go:    mov  al, [car_swerve + di]
        or   al, [car_off + di]
        jz   .lane
        call car_shift
.lane:  cmp  byte [car_left + di], 0
        jne  .move
        call car_decide
        jnc  .move
        test al, al
        jz   .r                         ; dead end: removed
        jmp  car_blocked
.move:  mov  bl, [car_type + di]        ; speed of the type (8.8 per step)
        xor  bh, bh
        shl  bx, 1
        mov  ax, [car_vh + bx]
        test byte [car_dir + di], 1
        jz   .h
        mov  ax, [car_vv + bx]          ; N / S: in lines
.h:     add  al, [car_frac + di]
        adc  ah, 0
        mov  [m_frac], al
        mov  al, ah
        xor  ah, ah                     ; AX = whole px / lines this step
        cmp  al, [car_left + di]
        jbe  .m1
        mov  al, [car_left + di]        ; stop exactly at the centre
.m1:    mov  [m_inc], al
        mov  cx, [car_x + si]
        mov  dx, [car_y + si]
        mov  bl, [car_dir + di]
        call add_dir
        mov  al, [car_type + di]
        shl  al, 1
        shl  al, 1
        add  al, bl
        call car_box_at
        call nb_vs_taxi
        jnc  .ok
        mov  al, 2                      ; would touch the taxi: wait
        jmp  car_blocked
.ok:    mov  [car_x + si], cx
        mov  [car_y + si], dx
        mov  al, [m_frac]
        mov  [car_frac + di], al
        mov  al, [m_inc]
        sub  [car_left + di], al
        jnz  .nb
        mov  ax, [car_n + si]           ; arrived at the claimed tile
        mov  [car_t + si], ax
        mov  byte [car_hit + di], 0     ; really under way again
.nb:    call car_set_box
        mov  byte [car_wait + di], 0
.r:     ret

; Car DI could not move: AL = 1 blocked by a car, 2 by the taxi. After
; WAIT_MAX steps it vanishes if out of sight; blocked by cars for WAIT_KILL
; steps it vanishes anyway. The taxi only makes it wait (counter held).
car_blocked:
        mov  ah, [car_wait + di]
        inc  ah
        cmp  al, 2
        jne  .c
        cmp  byte [car_hit + di], 0     ; hit and the taxi is still in the way:
        je   .k                         ; the time starts over
        mov  byte [car_stun + di], STUN_STEPS
.k:     cmp  ah, WAIT_MAX
        jbe  .c
        mov  ah, WAIT_MAX
.c:     mov  [car_wait + di], ah
        cmp  ah, WAIT_MAX
        jb   .r
        cmp  ah, WAIT_KILL
        jae  .gone
        call car_visible
        jc   .r
.gone:  mov  byte [car_on + di], 0
        inc  word [car_giveups]
.r:     ret

; Car DI at a tile centre: pick and claim the next tile. -> CF = 0: go on;
; CF = 1: AL = 1 (legal tiles held by cars), 2 (taxi in the way), 0 (dead
; end: car removed)
car_decide:
        mov  ax, [car_t + si]
        call attr_tw
        and  al, 0Fh
        mov  [d_bits], al
        mov  byte [d_why], 0
        mov  byte [d_turn], 0
        call lfsr_next
        and  al, 3
        mov  [d_try], al
        mov  al, [car_dir + di]
        xor  al, 2
        mov  [d_rev], al
        mov  cx, 4
.t:     mov  bl, [d_try]
        cmp  bl, [d_rev]
        je   .n
        push cx
        call car_try
        pop  cx
        jnc  .go
.n:     inc  byte [d_try]
        and  byte [d_try], 3
        loop .t
        cmp  byte [d_why], 0
        jne  .wait                      ; legal, but blocked: wait
        mov  bl, [d_rev]                ; dead end: back if the lane allows
        call car_try
        jnc  .go
        cmp  byte [d_why], 0
        jne  .wait
        mov  byte [car_on + di], 0      ; no way on at all
        xor  al, al
        stc
        ret
.wait:  cmp  byte [d_turn], 0
        je   .w1
        mov  byte [car_swerve + di], 0  ; has to turn: back to the centre first
.w1:    mov  al, [d_why]
        stc
        ret
.go:    mov  [car_n + si], ax           ; BL = direction, AX = next tile
        mov  [car_dir + di], bl
        mov  al, TILE_W
        test bl, 1
        jz   .w
        mov  al, TILE_H
.w:     mov  [car_left + di], al
        call car_set_box                ; (box in the new direction)
        clc
        ret

; Car DI, direction BL -> CF = 0: legal and free, AX = next tile, n_x0.. =
; the car's box turned to BL; CF = 1: not possible (d_why = 1 / 2 if legal
; but held by a car / blocked by the taxi). Preserves BX, SI, DI.
car_try:
        push bx
        xor  bh, bh
        mov  al, [dirbit + bx]
        pop  bx
        test al, [d_bits]
        jz   .no
        mov  [d_bit], al
        mov  ax, [car_t + si]
        call step_tile
        jc   .no
        mov  [d_next], ax
        call attr_tw
        test al, [d_bit]
        jz   .no
        mov  ax, [d_next]
        call tile_held
        jc   .car
        cmp  bl, [car_dir + di]         ; turns only from the lane centre
        je   .str
        cmp  byte [car_off + di], 0
        jne  .turn
.str:   mov  cx, [car_x + si]
        mov  dx, [car_y + si]
        mov  al, [car_type + di]
        shl  al, 1
        shl  al, 1
        add  al, bl
        call car_box_at
        call nb_vs_taxi
        jc   .taxi
        mov  ax, [d_next]
        clc
        ret
.turn:  mov  byte [d_turn], 1
.car:   mov  byte [d_why], 1
        stc
        ret
.taxi:  mov  byte [d_why], 2
.no:    stc
        ret

; Pedestrian DI (SI = 2 * DI)
ped_step:
        cmp  byte [ped_flee + di], 0
        je   .near
        dec  byte [ped_flee + di]
        jmp  .go
.near:  mov  ax, [ped_x + si]           ; taxi close: turn round and run
        mov  dx, [ped_y + si]
        mov  cx, [tb_x0]
        sub  cx, FLEE_X
        cmp  ax, cx
        jl   .go
        mov  cx, [tb_x1]
        add  cx, FLEE_X
        cmp  ax, cx
        jg   .go
        mov  cx, [tb_y0]
        sub  cx, FLEE_Y
        cmp  dx, cx
        jl   .go
        mov  cx, [tb_y1]
        add  cx, FLEE_Y
        cmp  dx, cx
        jg   .go
        mov  byte [ped_flee + di], FLEE_STEPS
        xor  byte [ped_dir + di], 2
        mov  al, [ped_left + di]        ; back to the centre just left
        test al, al
        jz   .go
        neg  al
        add  al, TILE_W
        test byte [ped_dir + di], 1
        jz   .lw
        sub  al, TILE_W - TILE_H
.lw:    mov  [ped_left + di], al
.go:    cmp  byte [ped_left + di], 0
        jne  .move
        call ped_decide
        cmp  byte [ped_left + di], 0
        je   .r                         ; nowhere to go: stand
.move:  mov  ax, PED_V
        test byte [ped_dir + di], 1
        jz   .h
        mov  ax, PED_VV
.h:     cmp  byte [ped_flee + di], 0
        je   .s
        shl  ax, 1
.s:     add  al, [ped_frac + di]
        adc  ah, 0
        mov  [ped_frac + di], al
        mov  al, ah
        xor  ah, ah
        cmp  al, [ped_left + di]
        jbe  .m1
        mov  al, [ped_left + di]
.m1:    sub  [ped_left + di], al
        mov  cx, [ped_x + si]
        mov  dx, [ped_y + si]
        mov  bl, [ped_dir + di]
        call add_dir
        mov  [ped_x + si], cx
        mov  [ped_y + si], dx
        inc  byte [ped_anim + di]       ; legs swap every 4 steps (2 fleeing)
        cmp  byte [ped_flee + di], 0
        je   .r
        inc  byte [ped_anim + di]
.r:     ret

; Pedestrian DI at a tile centre: random walkable neighbour, not back unless
; it is a dead end; none at all: it stands (ped_left stays 0)
ped_decide:
        mov  ax, [ped_x + si]
        mov  dx, [ped_y + si]
        call tile_of
        mov  [p_cur], ax
        call lfsr_next
        and  al, 3
        mov  [d_try], al
        mov  al, [ped_dir + di]
        xor  al, 2
        mov  [d_rev], al
        mov  cx, 4
.t:     mov  bl, [d_try]
        cmp  bl, [d_rev]
        je   .n
        call ped_try
        jnc  .go
.n:     inc  byte [d_try]
        and  byte [d_try], 3
        loop .t
        mov  bl, [d_rev]
        call ped_try
        jnc  .go
        ret
.go:    mov  [ped_dir + di], bl
        mov  al, TILE_W
        test bl, 1
        jz   .w
        mov  al, TILE_H
.w:     mov  [ped_left + di], al
        ret

; BL = direction -> CF = 0 if the neighbour of p_cur is a plain sidewalk
ped_try:
        mov  ax, [p_cur]
        call step_tile
        jc   .no
        call attr_tw
        and  al, 0F0h
        cmp  al, ATTR_WALK
        jne  .no
        clc
        ret
.no:    stc
        ret

; --- Particles ------------------------------------------------------------------
part_step:
        xor  bx, bx
        xor  si, si
.l:     cmp  byte [part_life + bx], 0
        je   .n
        dec  byte [part_life + bx]
        mov  al, [part_vx + bx]
        cbw
        add  [part_x + si], ax
        mov  al, [part_vy + bx]
        cbw
        add  [part_y + si], ax
.n:     inc  bx
        add  si, 2
        cmp  bx, NPART
        jb   .l
        ret

; AL = kind, AH = life, CX = x, DX = y, BL = vx, BH = vy (per AI step) ->
; the oldest particle slot (round robin). Preserves all but AX.
part_emit:
        push si
        mov  si, [part_next]
        inc  si
        and  si, NPART - 1
        mov  [part_next], si
        mov  [part_kind + si], al
        mov  [part_life + si], ah
        mov  [part_vx + si], bl
        mov  [part_vy + si], bh
        shl  si, 1
        mov  [part_x + si], cx
        mov  [part_y + si], dx
        pop  si
        ret

; Dust behind the taxi when it slides fast or drives on rough ground
emit_dust:
        mov  ax, [v_fwd]
        call abs_ax
        cmp  ax, DUST_V
        jb   .r
        mov  ax, [v_lat]
        call abs_ax
        cmp  ax, DUST_LAT
        jae  .go
        call ground_attr
        test dl, ATTR_SOFT
        jz   .r
.go:    mov  ax, [fy]                   ; 24 px behind: f * 3/16 (lines: f * 5/64)
        mov  cl, 4
        sar  ax, cl
        mov  bx, ax
        mov  cl, 2
        sar  ax, cl
        add  ax, bx
        mov  dx, [pos_y]
        sub  dx, ax
        mov  ax, [fx]
        mov  cl, 3
        sar  ax, cl
        mov  bx, ax
        sar  ax, 1
        add  ax, bx
        mov  cx, [pos_x]
        sub  cx, ax
        xor  bx, bx
        mov  ax, (DUST_LIFE << 8) | PART_DUST
        jmp  part_emit
.r:     ret

; Four bits of debris flying off the impact point (hit_px, hit_py).
; Preserves AX.
emit_debris:
        push ax
        mov  cx, [hit_px]
        mov  dx, [hit_py]
        mov  si, debris_v
.l:     mov  bx, [si]
        mov  ax, (DEBRIS_LIFE << 8) | PART_DEBRIS
        call part_emit
        add  si, 2
        cmp  si, debris_v + 8
        jb   .l
        pop  ax
        ret

; --- Once per frame (after the camera): despawn, spawn, sprite list ------------
ai_frame:
        cmp  byte [ai_off], 0
        jne  .bobs
        call despawn_far
        cmp  byte [ai_spawn], 0
        je   .bobs
        mov  byte [ai_spawn], 0         ; at most one of each per AI step
        call car_spawn
        call ped_spawn
.bobs:  jmp  bob_build

; AX = x, DX = y -> CF = 1 inside the area kept around the viewport
in_keep:
        cmp  ax, [k_x0]
        jl   .no
        cmp  ax, [k_x1]
        jg   .no
        cmp  dx, [k_y0]
        jl   .no
        cmp  dx, [k_y1]
        jg   .no
        stc
        ret
.no:    clc
        ret

despawn_far:
        mov  ax, [cam_x]
        sub  ax, KEEP_X
        mov  [k_x0], ax
        add  ax, VP_W + 2 * KEEP_X
        mov  [k_x1], ax
        mov  ax, [cam_y]
        sub  ax, KEEP_Y
        mov  [k_y0], ax
        add  ax, VP_H + 2 * KEEP_Y
        mov  [k_y1], ax
        xor  bx, bx
        xor  si, si
.c:     cmp  byte [car_on + bx], 0
        je   .cn
        mov  ax, [car_x + si]
        mov  dx, [car_y + si]
        call in_keep
        jc   .cn
        mov  byte [car_on + bx], 0
.cn:    inc  bx
        add  si, 2
        cmp  bx, NCAR
        jb   .c
        xor  bx, bx
        xor  si, si
.p:     cmp  byte [ped_on + bx], 0
        je   .pn
        mov  ax, [ped_x + si]
        mov  dx, [ped_y + si]
        call in_keep
        jc   .pn
        mov  byte [ped_on + bx], 0
.pn:    inc  bx
        add  si, 2
        cmp  bx, NPED
        jb   .p
        ret

; A random tile just outside the viewport and the direction into it:
; BL = 0 (E): column left of the viewport, 1 (S): row above it, 2 (W):
; column right of it, 3 (N): row below it. -> AX = tile, CF = 1 if none
; (off the map, or the random offset missed the viewport's extent)
ring_tile:
        call lfsr_next
        mov  bl, al
        and  bl, 3
        mov  dl, ah
        and  dx, 15                     ; DX = random offset
        test bl, 1
        jnz  .ns
        cmp  dx, VP_H / TILE_H          ; 12 tile rows touch the viewport
        ja   .fail
        mov  ax, [cam_y]
        mov  cl, 4
        shr  ax, cl
        add  dx, ax                     ; DX = ty
        mov  ax, [cam_x]
        mov  cl, 5
        test bl, 2
        jnz  .w
        shr  ax, cl
        dec  ax                         ; heading E: column left of it
        jmp  .xy
.w:     add  ax, VP_W - 1
        shr  ax, cl
        inc  ax                         ; heading W: column right of it
        jmp  .xy
.ns:    cmp  dx, VP_W / TILE_W          ; 15 tile columns
        ja   .fail
        mov  ax, [cam_x]
        mov  cl, 5
        shr  ax, cl
        add  ax, dx
        push ax                         ; tx
        mov  ax, [cam_y]
        mov  cl, 4
        test bl, 2
        jnz  .n
        shr  ax, cl
        dec  ax                         ; heading S: row above
        jmp  .y
.n:     add  ax, VP_H - 1
        shr  ax, cl
        inc  ax                         ; heading N: row below
.y:     mov  dx, ax
        pop  ax
.xy:    cmp  ax, 255                    ; AX = tx, DX = ty
        ja   .fail                      ; (unsigned: also -1)
        cmp  dx, 255
        ja   .fail
        mov  ah, dl
        clc
        ret
.fail:  stc
        ret

; A new car on a ring tile whose lane leads into the viewport
car_spawn:
        xor  di, di
.f:     cmp  byte [car_on + di], 0
        je   .free
        inc  di
        cmp  di, NCAR
        jb   .f
        ret
.free:  mov  si, di
        shl  si, 1
        call ring_tile                  ; AX = tile, BL = direction
        jc   .r
        mov  [d_next], ax
        push bx
        xor  bh, bh
        mov  cl, [dirbit + bx]
        pop  bx
        call attr_tw
        test al, cl
        jz   .r                         ; no lane in that direction
        mov  ax, [d_next]
        call tile_held
        jc   .r
        mov  [car_t + si], ax
        mov  [car_n + si], ax
        mov  [car_dir + di], bl
        call tile_centre
        mov  [car_x + si], cx
        mov  [car_y + si], dx
        call lfsr_next
        and  al, 3
        cmp  al, AI_CAR_TYPES
        jb   .t
        xor  al, al                     ; (sedans twice as common)
.t:     mov  [car_type + di], al
        shl  al, 1
        shl  al, 1
        add  al, bl
        call car_box_at
        call car_set_box
        xor  al, al
        mov  [car_left + di], al
        mov  [car_frac + di], al
        mov  [car_stun + di], al
        mov  [car_hit + di], al
        mov  [car_off + di], al
        mov  [car_swerve + di], al
        mov  [car_wait + di], al
        mov  byte [car_on + di], 1
        inc  word [car_spawns]
.r:     ret

; A new pedestrian on a ring tile with a plain sidewalk
ped_spawn:
        xor  di, di
.f:     cmp  byte [ped_on + di], 0
        je   .free
        inc  di
        cmp  di, NPED
        jb   .f
        ret
.free:  mov  si, di
        shl  si, 1
        call ring_tile
        jc   .r
        mov  [p_cur], ax
        call attr_tw
        and  al, 0F0h
        cmp  al, ATTR_WALK
        jne  .r
        mov  ax, [p_cur]
        call tile_centre
        mov  [ped_x + si], cx
        mov  [ped_y + si], dx
        mov  [ped_dir + di], bl
        call lfsr_next
        mov  [ped_anim + di], al        ; random leg phase
        xor  al, al
        mov  [ped_left + di], al
        mov  [ped_frac + di], al
        mov  [ped_flee + di], al
        mov  byte [ped_on + di], 1
        inc  word [ped_spawns]
.r:     ret

; --- Sprite list ("bobs"): image, position and size per slot --------------------
; AL = sprite (ai_desc index), CX = anchor x, DX = anchor y, BX = slot.
; The sprite is centred on the anchor, its left edge rounded to 2 px (the
; pre-shift step). Preserves BX, SI, DI.
bob_set:
        push si
        push bx
        xor  ah, ah
        mov  si, ax
        shl  si, 1
        shl  si, 1
        shl  si, 1
        add  si, ai_desc                ; SI -> descriptor
        mov  ax, [si + 6]               ; AL = width in bytes, AH = lines
        mov  [bob_wb + bx], al
        mov  [bob_h + bx], ah
        shl  bx, 1
        mov  al, ah                     ; top = y - lines / 2
        shr  al, 1
        xor  ah, ah
        sub  dx, ax
        mov  [bob_y + bx], dx
        mov  al, [si + 6]               ; left = x - raw width / 2
        dec  al
        shl  al, 1
        shl  al, 1
        sub  cx, ax
        and  cl, 0FEh
        mov  ax, cx
        sar  ax, 1
        sar  ax, 1
        sar  ax, 1
        mov  [bob_bx + bx], ax          ; byte column
        mov  ax, [si + 2]               ; frame = pre-shift (x & 6) / 2
        add  ax, AI_GFX_OFF
        and  cx, 6
        jz   .f
.s:     add  ax, [si + 4]
        sub  cx, 2
        jnz  .s
.f:     mov  [bob_img + bx], ax
        pop  bx
        pop  si
        ret

; CX = anchor x, DX = anchor y -> CF = 1 if a sprite there may touch the
; viewport (margin: half the widest / tallest sprite + the 2 px rounding)
near_view:
        cmp  cx, [v_x0]
        jl   .no
        cmp  cx, [v_x1]
        jg   .no
        cmp  dx, [v_y0]
        jl   .no
        cmp  dx, [v_y1]
        jg   .no
        stc
        ret
.no:    clc
        ret

bob_build:
        mov  ax, [cam_x]                ; objects far outside are skipped
        sub  ax, VIEW_MX
        mov  [v_x0], ax
        add  ax, VP_W + 2 * VIEW_MX
        mov  [v_x1], ax
        mov  ax, [cam_y]
        sub  ax, VIEW_MY
        mov  [v_y0], ax
        add  ax, VP_H + 2 * VIEW_MY
        mov  [v_y1], ax
        xor  bx, bx                     ; cars: slots 0..NCAR-1
        xor  si, si
.c:     mov  word [bob_img + si], 0
        cmp  byte [car_on + bx], 0
        je   .cn
        mov  cx, [car_x + si]
        mov  dx, [car_y + si]
        call near_view
        jnc  .cn
        mov  al, [car_type + bx]
        shl  al, 1
        shl  al, 1
        add  al, [car_dir + bx]
        call bob_set
.cn:    inc  bx
        add  si, 2
        cmp  bx, NCAR
        jb   .c
        xor  di, di                     ; pedestrians: legs swap every 4 steps
.p:     mov  word [bob_img + si], 0
        cmp  byte [ped_on + di], 0
        je   .pn
        shl  di, 1
        mov  cx, [ped_x + di]
        mov  dx, [ped_y + di]
        shr  di, 1
        call near_view
        jnc  .pn
        mov  al, [ped_anim + di]
        shr  al, 1
        shr  al, 1
        and  al, 1
        add  al, AI_SPR_PED
        call bob_set
.pn:    inc  bx
        inc  di
        add  si, 2
        cmp  di, NPED
        jb   .p
        xor  di, di                     ; particles: dust shrinks with age
.q:     mov  word [bob_img + si], 0
        mov  al, [part_life + di]
        test al, al
        jz   .qn
        mov  ah, [part_kind + di]
        cmp  ah, PART_DUST
        jne  .k
        cmp  al, 5
        jae  .k                         ; big puff (AH = 0)
        inc  ah
        cmp  al, 3
        jae  .k
        inc  ah                         ; small
.k:     mov  al, ah
        add  al, AI_SPR_PART
        shl  di, 1
        mov  cx, [part_x + di]
        mov  dx, [part_y + di]
        shr  di, 1
        call bob_set
.qn:    inc  bx
        inc  di
        add  si, 2
        cmp  di, NPART
        jb   .q
        ret

; --- Sprite slots composited into the tile cache --------------------------------
; Each visible slot is clipped to the viewport and drawn with AND/OR into the
; cache ring; the bytes underneath go onto a save stack (bob_save) and are
; put back in reverse order after the blit. The clipped rectangle (viewport
; bytes / lines) is kept for the restore and the dirty-rectangle blit.
bob_draw_all:
        mov  es, [cache_seg]
        mov  ax, [cam_x]
        mov  cl, 3
        shr  ax, cl
        mov  [b_vb0], ax                ; viewport's left byte column (world)
        mov  cl, CACHE_PITCH
        div  cl
        mov  [b_col0], ah               ; ... its ring column
        mov  ax, [cam_y]
        mov  cl, CACHE_LINES
        div  cl
        mov  [b_line0], ah              ; ring line of the viewport's top
        mov  bp, bob_save
        xor  bx, bx
.k:     mov  byte [bob_vis + bx], 0
        mov  si, bx
        shl  si, 1
        cmp  word [bob_img + si], 0
        je   .n
        push bx
        call bob_draw
        pop  bx
.n:     inc  bx
        cmp  bx, NBOB
        jb   .k
        ret

; AL = viewport byte column, AH = viewport line, CL = width in bytes ->
; b_lo = cache offset of that line, b_colw = ring column, b_n1 / b_n2 =
; bytes before / after the ring's right edge. Clobbers AX, BX, DX.
bob_cache_pos:
        push cx
        mov  dl, ah
        xor  dh, dh
        xor  ah, ah
        mov  bl, [b_line0]
        xor  bh, bh
        add  bx, dx
        cmp  bx, CACHE_LINES
        jb   .l
        sub  bx, CACHE_LINES
.l:     shl  bx, 1
        mov  bx, [cache_row + bx]
        mov  [b_lo], bx
        add  al, [b_col0]
        cmp  al, CACHE_PITCH
        jb   .c
        sub  al, CACHE_PITCH
.c:     mov  [b_colw], ax
        mov  dx, CACHE_PITCH
        sub  dx, ax
        xor  ch, ch
        cmp  dx, cx
        jbe  .s
        mov  dx, cx
.s:     mov  [b_n1], dx
        sub  cx, dx
        mov  [b_n2], cx
        pop  cx
        ret

; Slot BX (SI = 2 * BX); BP = save stack (advanced). ES = graphics segment.
bob_draw:
        mov  ax, [bob_bx + si]          ; --- clip horizontally ---
        sub  ax, [b_vb0]                ; AX = viewport byte column (signed)
        mov  cl, [bob_wb + bx]
        xor  ch, ch
        xor  dx, dx                     ; DX = bytes cut off on the left
        test ax, ax
        jns  .x1
        sub  dx, ax
        cmp  dx, cx
        jae  .out
        xor  ax, ax
.x1:    cmp  ax, VP_WB
        jge  .out
        mov  [b_skx], dl
        mov  [b_vbx], al
        sub  cx, dx
        mov  dx, VP_WB
        sub  dx, ax
        cmp  cx, dx
        jbe  .x2
        mov  cx, dx
.x2:    mov  [b_vw], cl
        mov  ax, [bob_y + si]           ; --- clip vertically ---
        sub  ax, [cam_y]
        mov  cl, [bob_h + bx]
        xor  ch, ch
        xor  dx, dx
        test ax, ax
        jns  .y1
        sub  dx, ax
        cmp  dx, cx
        jae  .out
        xor  ax, ax
.y1:    cmp  ax, VP_H
        jge  .out
        mov  [b_sky], dl
        mov  [b_vy], al
        sub  cx, dx
        mov  dx, VP_H
        sub  dx, ax
        cmp  cx, dx
        jbe  .y2
        mov  cx, dx
.y2:    mov  [b_vh], cl
        mov  byte [bob_vis + bx], 1     ; --- visible: keep the rectangle ---
        mov  [bob_sav + si], bp
        mov  di, bx
        shl  di, 1
        shl  di, 1
        mov  ax, [b_vbx]
        mov  [bob_rect + di], ax
        mov  ax, [b_vw]
        mov  [bob_rect + di + 2], ax
        xor  ax, ax                     ; source: image + (cut lines * width
        cmp  [b_sky], al                ;   + cut bytes) * 2
        je   .s1
        mov  al, [b_sky]
        mul  byte [bob_wb + bx]         ; (only at the viewport's top edge)
.s1:    add  al, [b_skx]
        adc  ah, 0
        shl  ax, 1
        add  ax, [bob_img + si]
        mov  [b_src], ax
        mov  al, [bob_wb + bx]
        sub  al, [b_vw]
        xor  ah, ah
        shl  ax, 1
        mov  [b_sadd], ax               ; source bytes skipped per line
        mov  al, [b_vbx]
        mov  ah, [b_vy]
        mov  cl, [b_vw]
        call bob_cache_pos
        mov  si, [b_src]
        mov  dl, [b_vh]
.ln:    mov  di, [b_lo]
        add  di, [b_colw]
        mov  cx, [b_n1]
.b1:    mov  bl, [es:di]                ; background -> save stack (SS = DS)
        mov  [bp], bl
        inc  bp
        es lodsw                        ; AL = keep, AH = ink
        and  al, bl
        or   al, ah
        stosb
        loop .b1
        mov  cx, [b_n2]                 ; rest after the ring's right edge
        jcxz .eol
        mov  di, [b_lo]
.b2:    mov  bl, [es:di]
        mov  [bp], bl
        inc  bp
        es lodsw
        and  al, bl
        or   al, ah
        stosb
        loop .b2
.eol:   add  si, [b_sadd]
        mov  ax, [b_lo]
        add  ax, CACHE_PITCH
        cmp  ax, CACHE_BYTES
        jb   .nw
        xor  ax, ax
.nw:    mov  [b_lo], ax
        dec  dl
        jnz  .ln
.out:   ret

bob_restore_all:
        mov  es, [cache_seg]
        mov  bx, NBOB - 1
.k:     cmp  byte [bob_vis + bx], 0
        je   .n
        push bx
        call bob_restore
        pop  bx
.n:     dec  bx
        jns  .k
        ret

; Slot BX: saved background back into the cache
bob_restore:
        mov  si, bx
        shl  si, 1
        mov  di, si
        shl  di, 1
        mov  ax, [bob_rect + di]        ; AL = column, AH = line
        mov  cx, [bob_rect + di + 2]    ; CL = width, CH = lines
        push cx
        call bob_cache_pos
        pop  cx
        mov  si, [bob_sav + si]
        mov  dl, ch
.ln:    mov  di, [b_lo]
        add  di, [b_colw]
        mov  cx, [b_n1]
        rep  movsb
        mov  di, [b_lo]
        mov  cx, [b_n2]
        rep  movsb
        mov  ax, [b_lo]
        add  ax, CACHE_PITCH
        cmp  ax, CACHE_BYTES
        jb   .nw
        xor  ax, ax
.nw:    mov  [b_lo], ax
        dec  dl
        jnz  .ln
        ret

; Camera unchanged: blit the old and new rectangle (their union) of every
; slot that appeared, vanished, moved or changed its image
bob_blit_dirty:
        xor  bx, bx
.k:     mov  dl, [bob_vis + bx]
        mov  dh, [bobp_vis + bx]
        mov  al, dl
        or   al, dh
        jz   .n
        mov  di, bx
        shl  di, 1
        shl  di, 1
        cmp  dl, dh
        jne  .chg
        mov  si, bx
        shl  si, 1
        mov  ax, [bob_img + si]
        cmp  ax, [bobp_img + si]
        jne  .chg
        mov  ax, [bob_rect + di]
        cmp  ax, [bobp_rect + di]
        jne  .chg
        mov  ax, [bob_rect + di + 2]
        cmp  ax, [bobp_rect + di + 2]
        je   .n
.chg:   push bx
        call bob_dirty1
        pop  bx
.n:     inc  bx
        cmp  bx, NBOB
        jb   .k
        ret

; DL = visible now, DH = before, DI = 4 * slot -> blit the union
bob_dirty1:
        test dl, dl
        jz   .prev
        mov  al, [bob_rect + di]        ; AL, AH = left, top; CL, CH = right, bottom
        mov  ah, [bob_rect + di + 1]
        mov  cl, al
        add  cl, [bob_rect + di + 2]
        mov  ch, ah
        add  ch, [bob_rect + di + 3]
        test dh, dh
        jz   .blit
        mov  bl, [bobp_rect + di]
        cmp  bl, al
        jae  .u1
        mov  al, bl
.u1:    mov  bh, [bobp_rect + di + 1]
        cmp  bh, ah
        jae  .u2
        mov  ah, bh
.u2:    add  bl, [bobp_rect + di + 2]
        cmp  bl, cl
        jbe  .u3
        mov  cl, bl
.u3:    add  bh, [bobp_rect + di + 3]
        cmp  bh, ch
        jbe  .blit
        mov  ch, bh
        jmp  .blit
.prev:  mov  al, [bobp_rect + di]
        mov  ah, [bobp_rect + di + 1]
        mov  cl, al
        add  cl, [bobp_rect + di + 2]
        mov  ch, ah
        add  ch, [bobp_rect + di + 3]
.blit:  mov  dl, ah
        xor  dh, dh                     ; DX = line
        mov  bl, ch
        sub  bl, ah
        xor  bh, bh                     ; BX = lines
        sub  cl, al
        xor  ch, ch                     ; CX = bytes
        xor  ah, ah                     ; AX = column
        jmp  blit_rect

; This frame's slot state -> previous (vis, image, rectangle; contiguous)
bob_store_prev:
        push ds
        pop  es
        mov  si, bob_vis
        mov  di, bobp_vis
        mov  cx, (bobp_vis - bob_vis) / 2
        rep  movsw
        ret

; cache_row[l] = l * CACHE_PITCH
build_cache_row:
        push ds
        pop  es
        mov  di, cache_row
        xor  ax, ax
        mov  cx, CACHE_LINES
.l:     stosw
        add  ax, CACHE_PITCH
        loop .l
        ret

; Pre-shift the traffic sprites (ai_desc: raw lines of mask + ink bytes) by
; 0/2/4/6 px into (keep, ink) pairs in the graphics segment
build_ai_gfx:
        mov  es, [cache_seg]
        mov  bp, ai_desc
        mov  byte [bt_k], AI_SPRITES
.spr:   mov  di, [bp + 2]
        add  di, AI_GFX_OFF
        xor  cl, cl                     ; CL = shift (px)
.shf:   mov  si, [bp]
        mov  al, [bp + 7]
        mov  [bt_lines], al
.line:  mov  dl, [bp + 6]
        dec  dl                         ; DL = raw bytes per line
        mov  bx, bt_buf
        call shift_raw                  ; mask
        mov  al, dl
        xor  ah, ah
        add  si, ax
        mov  bx, bt_buf2
        call shift_raw                  ; ink
        add  si, ax
        xor  bx, bx
.p:     mov  al, [bt_buf + bx]
        not  al                         ; keep = NOT mask
        mov  ah, [bt_buf2 + bx]
        stosw
        inc  bx
        cmp  bl, [bp + 6]
        jb   .p
        dec  byte [bt_lines]
        jnz  .line
        add  cl, 2
        cmp  cl, 2 * SPR_SHIFTS
        jb   .shf
        add  bp, 8
        dec  byte [bt_k]
        jnz  .spr
        ret

; SI = DL raw bytes, CL = shift -> BX = DL + 1 bytes shifted right.
; Preserves all registers.
shift_raw:
        push ax
        push cx
        push si
        push di
        mov  di, bx
        mov  ch, dl
.c:     lodsb
        mov  [di], al
        inc  di
        dec  ch
        jnz  .c
        mov  byte [di], 0
.s:     test cl, cl
        jz   .d
        mov  si, bx
        mov  ch, dl
        inc  ch
        clc
.r:     rcr  byte [si], 1               ; (INC / DEC keep the carry)
        inc  si
        dec  ch
        jnz  .r
        dec  cl
        jmp  .s
.d:     pop  di
        pop  si
        pop  cx
        pop  ax
        ret

; =============================================================================
;  Minimap (HUD rows 12-20): the roads around the taxi. The section jumps
;  when the taxi nears its border, otherwise only the markers change
; =============================================================================
draw_minimap:
        mov  ax, VRAM_SEG
        mov  es, ax
        mov  bx, (MM_Y - 2) * 2         ; row_lut index of the top frame line
        mov  cx, MM_H + 4               ; frame, gap, map lines, gap, frame
.l:     mov  di, [row_lut + bx]
        add  di, MM_XB - 1
        mov  ax, 300Ch                  ; sides (2 px, 2 px gap)
        mov  dl, 0
        cmp  cx, MM_H + 4
        je   .edge
        cmp  cx, 1
        jne  .d
.edge:  mov  ax, 0F00Fh
        mov  dl, 0FFh
.d:     stosb
        push cx
        mov  al, dl
        mov  cx, MM_WB
        rep  stosb
        pop  cx
        mov  al, ah
        stosb
        add  bx, 2
        loop .l
        mov  ax, [pos_x]
        call mm_cell
        call mm_center
        mov  [mm_ox], ax
        mov  ax, [pos_y]
        call mm_cell_y
        call mm_center
        mov  [mm_oy], ax
        jmp  mm_draw

; AX = world x (mm_cell) / y (mm_cell_y) -> metatile. Clobbers CL.
mm_cell:
        shr  ax, 1
mm_cell_y:
        mov  cl, 6
        shr  ax, cl
        ret

; AX = metatile -> first metatile of a section centred on it
mm_center:
        sub  ax, MM_CELLS / 2
        jns  .p
        xor  ax, ax
.p:     cmp  ax, MAP_BLOCKS - MM_CELLS
        jbe  .r
        mov  ax, MAP_BLOCKS - MM_CELLS
.r:     ret

; AX = taxi's metatile, BX = first metatile shown -> AX = the new one: the
; section jumps only when the taxi is within MM_EDGE cells of its border.
mm_follow:
        mov  dx, ax
        sub  dx, bx
        sub  dx, MM_EDGE
        cmp  dx, MM_CELLS - 2 * MM_EDGE
        jae  mm_center
        mov  ax, bx
        ret

; Section at (mm_ox, mm_oy) -> VRAM (ES): one byte x 4 lines per metatile.
; Erases the markers.
mm_draw:
        mov  byte [mk_taxi], 0
        mov  byte [mk_dest], 0
        mov  bp, MM_Y * 2
.row:   mov  bx, bp                     ; map row = oy + line / 4
        sub  bx, MM_Y * 2
        mov  cl, 3
        shr  bx, cl
        add  bx, [mm_oy]
        shl  bx, cl                     ; 8 bytes per map row
        mov  ax, [mm_ox]
        mov  dx, ax
        shr  ax, cl
        add  bx, ax
        mov  cx, dx
        and  cl, 7
        mov  dh, [minimap + bx]
        inc  bx
        shl  dh, cl
        mov  ch, 8
        sub  ch, cl                     ; bits left in DH
        mov  di, mm_buf
.c:     shl  dh, 1
        sbb  al, al                     ; 00h / FFh
        mov  [di], al
        inc  di
        dec  ch
        jnz  .k
        mov  dh, [minimap + bx]
        inc  bx
        mov  ch, 8
.k:     cmp  di, mm_buf + MM_WB
        jb   .c
        mov  dx, 4
.ln:    mov  si, mm_buf
        mov  di, [row_lut + bp]
        add  di, MM_XB
        mov  cx, MM_WB / 2
        rep  movsw
        add  bp, 2
        dec  dx
        jnz  .ln
        cmp  bp, (MM_Y + MM_H) * 2
        jb   .row
        ret

; SI = marker record -> CL = shift, CH = lines, BX = byte column, BP =
; row_lut entry of the first line, DI = save buffer, SI = shape data
mm_place:
        mov  bx, [si + 2]
        mov  cl, bl
        and  cl, 7
        shr  bx, 1
        shr  bx, 1
        shr  bx, 1
        add  bx, MM_XB
        mov  bp, [si + 4]
        add  bp, MM_Y
        shl  bp, 1
        add  bp, row_lut
        mov  di, [si + 8]
        mov  si, [si + 6]
        lodsb
        mov  ch, al
        ret

; Marker record SI: background back, if drawn (ES = VRAM). Preserves SI.
mk_restore:
        cmp  byte [si], 0
        je   .r
        mov  byte [si], 0
        push si
        call mm_place
        mov  si, di
.l:     mov  di, [bp]
        add  di, bx
        movsw
        add  bp, 2
        dec  ch
        jnz  .l
        pop  si
.r:     ret

; Marker record SI, AL = shown: save the background and draw the marker
mk_draw:
        test al, al
        jz   .r
        mov  [si], al
        push si
        call mm_place
.l:     push di
        mov  di, [bp]
        add  di, bx
        mov  dx, [es:di]
        pop  di
        mov  [di], dx
        add  di, 2
        lodsw                           ; opaque pixels
        shr  ax, cl
        not  ax
        xchg al, ah
        and  dx, ax
        lodsw                           ; ink
        shr  ax, cl
        xchg al, ah
        or   ax, dx
        push di
        mov  di, [bp]
        add  di, bx
        stosw
        pop  di
        add  bp, 2
        dec  ch
        jnz  .l
        pop  si
.r:     ret

; Record SI: AL = wanted state, CX = x, DX = line -> ZF = 1 if nothing changed
mk_same:
        cmp  al, [si]
        jne  .r
        test al, al
        jz   .r
        cmp  cx, [si + 2]
        jne  .r
        cmp  dx, [si + 4]
.r:     ret

; AX = world x, DX = world y, BL = marker width, BH = lines -> CX = x,
; DX = line of its top-left corner in the section (centred, kept inside:
; markers at the border stay whole)
mk_pos:
        mov  cl, 4                      ; 16 px / lines per map pixel / line
        shr  ax, cl
        shr  dx, cl
        dec  cl                         ; metatile = 8 px x 4 lines
        mov  si, [mm_ox]
        shl  si, cl
        sub  ax, si
        dec  cl
        mov  si, [mm_oy]
        shl  si, cl
        sub  dx, si
        mov  cl, bl
        shr  cl, 1
        xor  ch, ch
        sub  ax, cx
        jns  .x1
        xor  ax, ax
.x1:    mov  cx, MM_W
        sub  cl, bl
        cmp  ax, cx
        jbe  .x2
        mov  ax, cx
.x2:    mov  cx, ax
        mov  al, bh
        shr  al, 1
        xor  ah, ah
        sub  dx, ax
        jns  .y1
        xor  dx, dx
.y1:    mov  al, MM_H
        sub  al, bh
        cmp  dx, ax
        jbe  .y2
        mov  dx, ax
.y2:    ret

; Section of the map, destination (ringed dot, while a passenger is aboard
; and it lies inside the section) and taxi (blinking block, 3.75 Hz). ES = VRAM.
update_markers:
        mov  ax, [pos_x]
        call mm_cell
        mov  bx, [mm_ox]
        call mm_follow
        mov  si, ax
        mov  ax, [pos_y]
        call mm_cell_y
        mov  bx, [mm_oy]
        call mm_follow
        cmp  si, [mm_ox]
        jne  .new
        cmp  ax, [mm_oy]
        je   .same
.new:   mov  [mm_ox], si
        mov  [mm_oy], ax
        call mm_draw
.same:  mov  ax, [tgt_x]
        mov  dx, [tgt_y]
        mov  bx, 0910h
        call mk_pos
        add  cx, 4                      ; byte aligned: the shape is 16 px wide
        and  cx, 0FFF8h
        xor  al, al
        cmp  byte [g_state], ST_IN_TAXI
        jne  .d
        mov  bx, ax                     ; only if it is inside the section
        mov  [mk_nx], cx
        mov  ax, [tgt_x]
        call mm_cell
        sub  ax, [mm_ox]
        cmp  ax, MM_CELLS
        jae  .out
        mov  ax, [tgt_y]
        call mm_cell_y
        sub  ax, [mm_oy]
        cmp  ax, MM_CELLS
        jae  .out
        inc  bx
.out:   mov  ax, bx
        mov  cx, [mk_nx]
.d:     mov  [mk_want], al
        mov  [mk_nx], cx
        mov  [mk_ny], dx
        mov  ax, [pos_x]
        mov  dx, [pos_y]
        mov  bx, 0708h
        call mk_pos
        mov  al, [g_blink]
        mov  si, mk_taxi
        call mk_same
        jne  .upd
        push cx
        push dx
        mov  al, [mk_want]
        mov  cx, [mk_nx]
        mov  dx, [mk_ny]
        mov  si, mk_dest
        call mk_same
        pop  dx
        pop  cx
        jne  .upd
        ret
.upd:   push dx                         ; both off (taxi is on top), both on
        push cx
        mov  si, mk_taxi
        call mk_restore
        mov  si, mk_dest
        call mk_restore
        mov  ax, [mk_nx]
        mov  [si + 2], ax
        mov  ax, [mk_ny]
        mov  [si + 4], ax
        mov  al, [mk_want]
        call mk_draw
        mov  si, mk_taxi
        pop  word [si + 2]
        pop  word [si + 4]
        mov  al, [g_blink]
        jmp  mk_draw

; =============================================================================
;  Screens: title, shift evaluation, name entry; highscore file
; -----------------------------------------------------------------------------
;  The title picture is unpacked from the graphics segment straight into
;  VRAM; the highscore list or the evaluation goes into the empty panel on
;  its right (8x8 game font, rows 8..21, columns 44..77), key hints into rows
;  23..24. The menus wait with HLT for the next timer tick and read the
;  latched key presses (key_hit) of the own keyboard handler.
; =============================================================================

; Clear both CGA banks
cls:
        mov  ax, VRAM_SEG
        mov  es, ax
        xor  di, di
        mov  cx, 2000h
        xor  ax, ax
        rep  stosw
        ret

; Sleep until the next timer tick. Clobbers AX.
wait_tick:
        mov  ax, [tick_lo]
.w:     sti
        hlt
        cmp  ax, [tick_lo]
        je   .w
        ret

; Forget all latched key presses
clear_keys:
        push ds
        pop  es
        mov  di, key_hit
        mov  cx, 64
        xor  ax, ax
        rep  stosw
        ret

; Ignore keys for KEY_DELAY ticks (keys still held or hammered while
; driving must not skip a screen), then forget the latched presses
key_delay:
        mov  cx, KEY_DELAY
.l:     call wait_tick
        loop .l
        jmp  clear_keys

; Unpack the title picture into VRAM (16192 bytes: even lines, the bank
; gap, odd lines). -> ES = VRAM
draw_title:
        mov  ax, VRAM_SEG
        mov  es, ax
        xor  di, di
        mov  si, TITLE_GFX_OFF
        mov  cx, TITLE_CSIZE
        push ds
        mov  ds, [cache_seg]
        call lz4_unpack
        pop  ds
        ret

; DX = position (DH = row, DL = column), SI = null-terminated text in the
; game font (ASCII 32..95). ES = VRAM. -> DL after the text, SI after the null
text_at:
.l:     lodsb
        test al, al
        jz   .r
        call draw_glyph
        inc  dl
        jmp  .l
.r:     ret

; Table: db row, column, 'TEXT', 0 ... db 0FFh (game font). ES = VRAM.
draw_texts:
.l:     lodsw                           ; AL = row, AH = column
        cmp  al, 0FFh
        je   .r
        xchg al, ah
        mov  dx, ax
        call text_at
        jmp  .l
.r:     ret

; DH = row, SI = null-terminated text -> centred in the panel. ES = VRAM.
text_centre:
        push si
        mov  dl, PANEL_COL + PANEL_W / 2
.n:     lodsb
        test al, al
        jz   .d
        lodsb
        dec  dl                         ; one column left per two characters
        test al, al
        jnz  .n
.d:     pop  si
        jmp  text_at

; ES:DI = text, AX = value, CX = width -> right-aligned decimal number,
; blank-padded, DI += CX. Clobbers AX, BX, CX, DX.
put_num_w:
        add  di, cx
        push di
        mov  bx, 10
.d:     xor  dx, dx
        div  bx
        add  dl, '0'
        dec  di
        mov  [es:di], dl
        dec  cx
        test ax, ax
        jnz  .d
        test cx, cx
        jle  .e                         ; (wider than the field)
.p:     dec  di
        mov  byte [es:di], ' '
        loop .p
.e:     pop  di
        ret

; --- Title ------------------------------------------------------------------
; Picture, highscore list, keys. Enter / Space -> CF = 0 (start a shift),
; ESC -> CF = 1 (quit). I and M toggle the LCD polarity and the sound as in
; the game (state shown in row 24).
title_screen:
        call snd_stop
        call draw_title
        call draw_hiscores
        mov  si, txt_title
        call draw_texts
        call clear_keys
        mov  byte [modes_dirty], 1
.l:     call title_modes
        call sound_test
        call wait_tick
        mov  al, [key_hit + SC_ENTER]
        or   al, [key_hit + SC_SPACE]
        jnz  .go
        cmp  byte [key_hit + SC_ESC], 0
        je   .l
        stc
        ret
.go:    clc
        ret

; Sound test on the title screen: keys 1-9 play each sound once (for
; checking the piezo on the device without driving).
sound_test:
        mov  bx, 9
.k:     xor  al, al
        xchg al, [key_hit + 1 + bx]     ; scancodes 02h..0Ah = keys 1..9
        test al, al
        jz   .n
        push bx
        shl  bx, 1
        mov  si, [snd_test_tab + bx - 2]
        call snd_play
        pop  bx
.n:     dec  bx
        jnz  .k
        ret

snd_test_tab    dw snd_jingle, snd_horn, snd_board, snd_warn, snd_pay
                dw snd_thud, snd_crash, snd_bail, snd_end

title_modes:
        mov  bl, [inv_mode]
        TOGGLE SC_I, inv_mode
        cmp  bl, [inv_mode]
        je   .m
        call invert_gfx
.m:     TOGGLE SC_M, snd_off
        cmp  byte [modes_dirty], 0
        je   .r
        mov  byte [modes_dirty], 0
        mov  ax, VRAM_SEG
        mov  es, ax
        mov  si, str_on_g
        cmp  byte [inv_mode], 0
        jne  .i
        mov  si, str_off_g
.i:     mov  dx, AT(24, 12)
        call text_at
        mov  si, str_on_g
        cmp  byte [snd_off], 0
        je   .s
        mov  si, str_off_g
.s:     mov  dx, AT(24, 26)
        jmp  text_at
.r:     ret

; Highscore list in the panel: heading, column titles, HI_N lines, shift
; length. ES = VRAM.
draw_hiscores:
        mov  dh, PANEL_ROW
        mov  si, str_hi_title
        call text_centre
        mov  si, txt_hi_head
        call draw_texts
        xor  bx, bx
.l:     push bx
        call hi_line
        mov  ax, VRAM_SEG
        mov  es, ax
        pop  bx
        mov  dh, bl
        add  dh, PANEL_ROW + 2
        mov  dl, PANEL_COL + 3
        mov  si, line_buf
        call text_at
        inc  bx
        cmp  bx, HI_N
        jb   .l
        mov  dh, PANEL_ROW + 13
        mov  si, str_shift_len
        jmp  text_centre

; BX = entry -> line_buf: marker ('>' = entered last), place, name, money,
; rides. -> ES = DS
hi_line:
        push ds
        pop  es
        mov  di, line_buf
        mov  al, ' '
        mov  ah, bl
        inc  ah
        cmp  ah, [hi_last]
        jne  .m
        mov  al, '>'
.m:     stosb
        call hi_entry                   ; SI = entry
        push si
        mov  ax, bx
        inc  ax
        mov  cx, 2
        call put_num_w
        mov  ax, '. '
        stosw
        pop  si
        mov  cx, HI_NAME
        rep  movsb
        mov  ax, '  '
        stosw
        mov  al, '$'
        stosb
        lodsw
        push si
        mov  cx, 5
        call put_num_w
        pop  si
        lodsw
        mov  cx, 8
        call put_num_w
        mov  byte [di], 0
        ret

; BX = entry index -> SI = its address in hi_file. Preserves the others.
hi_entry:
        push ax
        mov  ax, bx
        shl  ax, 1
        shl  ax, 1                      ; * 4
        mov  si, ax
        shl  ax, 1                      ; * 8
        add  si, ax                     ; * 12
        add  si, hi_file + HI_HEAD
        pop  ax
        ret

; --- Evaluation ---------------------------------------------------------------
; Shift over (clock at 0) or ESC: earnings, rides, bail-outs, crashes, best
; fare and a rating. A complete shift with a top-10 result asks for a name
; and saves the list (an aborted one is not rated). Enter / Space / ESC
; return to the title screen.
shift_end:
        call snd_stop
        xor  al, al
        xchg al, [key_hit + SC_ESC]
        mov  [aborted], al
        call draw_title
        mov  dh, PANEL_ROW
        mov  si, str_ev_end
        cmp  byte [aborted], 0
        je   .h
        mov  si, str_ev_abort
.h:     call text_centre
        mov  bx, stat_tab               ; statistics, one per row
        mov  dh, PANEL_ROW + 2
.st:    push bx
        push dx
        push ds
        pop  es
        mov  di, line_buf
        mov  si, [bx]
        call put_str
        mov  si, [bx + 2]
        mov  ax, [si]
        mov  cx, 5
        call put_num_w
        mov  byte [di], 0
        mov  ax, VRAM_SEG
        mov  es, ax
        pop  dx
        mov  dl, PANEL_COL + 3
        mov  si, line_buf
        call text_at
        pop  bx
        add  bx, 4
        inc  dh
        cmp  bx, stat_end
        jb   .st
        mov  si, str_no_rating          ; rating by the earnings
        cmp  byte [aborted], 0
        jne  .rt
        mov  bx, rating_tab - 4
        mov  ax, [account]
.rl:    add  bx, 4
        cmp  ax, [bx]
        jb   .rl
        mov  si, [bx + 2]
.rt:    mov  dh, PANEL_ROW + 8
        call text_centre
        cmp  byte [aborted], 0
        jne  .wait
        mov  si, snd_end
        call snd_play
        call hi_rank                    ; BX = place, CF = 1: not in the list
        jc   .wait
        push bx
        push ds
        pop  es
        mov  di, line_buf               ; "NEUER REKORD! PLATZ n"
        mov  si, str_record
        call put_str
        mov  ax, bx
        inc  ax
        call put_num
        mov  byte [di], 0
        mov  ax, VRAM_SEG
        mov  es, ax
        mov  dh, PANEL_ROW + 10
        mov  si, line_buf
        call text_centre
        mov  si, txt_name_keys
        call draw_texts
        call key_delay
        call name_entry
        pop  bx
        call hi_insert
        call hi_save
.wait:  mov  ax, VRAM_SEG
        mov  es, ax
        mov  si, txt_continue
        call draw_texts
        call key_delay
.k:     call wait_tick
        mov  al, [key_hit + SC_ENTER]
        or   al, [key_hit + SC_SPACE]
        or   al, [key_hit + SC_ESC]
        jz   .k
        ret

; Name entry: "NAME: " + name + blinking cursor. A-Z and 0-9 append (by
; scancode, German layout: Z and Y swapped against US), Backspace deletes,
; Enter or ESC confirms; an empty name becomes "FAHRER".
name_entry:
        push ds
        pop  es
        mov  di, name_buf
        mov  cx, HI_NAME
        mov  al, ' '
        rep  stosb
        mov  byte [name_len], 0
.l:     call draw_name
        call wait_tick
        xor  al, al
        xchg al, [key_hit + SC_ENTER]
        or   al, [key_hit + SC_ESC]
        jnz  .done
        xor  al, al
        xchg al, [key_hit + SC_BKSP]
        test al, al
        jz   .keys
        mov  bl, [name_len]
        test bl, bl
        jz   .keys
        dec  bx
        mov  [name_len], bl
        xor  bh, bh
        mov  byte [name_buf + bx], ' '
.keys:  mov  bx, 2                      ; scancodes 02h..32h
.k:     xor  al, al
        xchg al, [key_hit + bx]
        test al, al
        jz   .nk
        mov  al, [sc_char + bx - 2]
        test al, al
        jz   .nk
        mov  cl, [name_len]
        cmp  cl, HI_NAME
        jae  .nk
        push bx
        mov  bl, cl
        xor  bh, bh
        mov  [name_buf + bx], al
        inc  byte [name_len]
        pop  bx
.nk:    inc  bx
        cmp  bx, SC_CHAR_END
        jb   .k
        jmp  .l
.done:  cmp  byte [name_len], 0
        jne  .r
        push ds
        pop  es
        mov  si, str_def_name
        mov  di, name_buf
        mov  cx, HI_NAME
        rep  movsb
.r:     mov  byte [name_len], HI_NAME   ; (no cursor any more)
        jmp  draw_name

draw_name:
        mov  ax, VRAM_SEG
        mov  es, ax
        mov  dx, AT(PANEL_ROW + 11, PANEL_COL + 10)
        mov  si, str_name
        call text_at
        xor  bx, bx
.c:     mov  al, [name_buf + bx]
        cmp  bl, [name_len]
        jne  .g
        test byte [tick_lo], BLINK_BIT  ; cursor blinks at 3.75 Hz
        jz   .g
        mov  al, '_'
.g:     call draw_glyph
        inc  dl
        inc  bx
        cmp  bx, HI_NAME
        jb   .c
        ret

; --- Highscore list (hi_file: the file image, entries sorted by money) ---------
; -> BX = place of [account] (0..HI_N-1; ties go below), CF = 1 if it does
; not get in or nothing was earned
hi_rank:
        mov  ax, [account]
        test ax, ax
        jz   .no
        xor  bx, bx
        mov  si, hi_file + HI_HEAD + HI_NAME
.l:     cmp  ax, [si]
        ja   .in
        add  si, HI_ENT
        inc  bx
        cmp  bx, HI_N
        jb   .l
.no:    stc
        ret
.in:    clc
        ret

; BX = place: the entries from there move down one (the last drops out),
; the new one (name_buf, account, rides) goes in; hi_last = place + 1
hi_insert:
        mov  al, bl
        inc  ax
        mov  [hi_last], al
        call hi_entry
        mov  dx, si                     ; DX = the new entry
        push ds
        pop  es
        mov  cx, hi_file + HI_HEAD + (HI_N - 1) * HI_ENT
        sub  cx, dx                     ; bytes to move (0 for the last place)
        mov  si, hi_file + HI_HEAD + (HI_N - 1) * HI_ENT - 1
        mov  di, hi_file + HI_HEAD + HI_N * HI_ENT - 1
        std
        rep  movsb
        cld
        mov  di, dx
        mov  si, name_buf
        mov  cx, HI_NAME
        rep  movsb
        mov  ax, [account]
        stosw
        mov  ax, [rides]
        stosw
        ret

; SI = file image -> AX = checksum of all words but the last (16-bit sum,
; rotated left by one before each word), SI = the checksum word
hi_sum:
        xor  ax, ax
        mov  cx, HI_FILE / 2 - 1
.l:     rol  ax, 1
        add  ax, [si]
        add  si, 2
        loop .l
        ret

; SI = file image -> CF = 1 if it is not a valid list: magic, version,
; count, checksum, names of A-Z / 0-9 / blanks, money not increasing
hi_valid:
        cmp  word [si], 'TX'
        jne  .bad
        cmp  word [si + 2], 'HI'
        jne  .bad
        cmp  word [si + 4], HI_VERSION | (HI_N << 8)
        jne  .bad
        push si
        call hi_sum
        cmp  ax, [si]
        pop  si
        jne  .bad
        lea  bx, [si + HI_HEAD]
        mov  dx, 0FFFFh                 ; money of the entry above
        mov  ch, HI_N
.e:     mov  cl, HI_NAME
.n:     mov  al, [bx]
        inc  bx
        cmp  al, ' '
        je   .ok
        cmp  al, '0'
        jb   .bad
        cmp  al, '9'
        jbe  .ok
        cmp  al, 'A'
        jb   .bad
        cmp  al, 'Z'
        ja   .bad
.ok:    dec  cl
        jnz  .n
        mov  ax, [bx]
        cmp  ax, dx
        ja   .bad
        mov  dx, ax
        add  bx, 4
        dec  ch
        jnz  .e
        clc
        ret
.bad:   stc
        ret

; hi_path = directory of the program + "TAXI.HI". DOS 3+ appends the full
; program path to the environment block (after the double null ending the
; variables and a word count of 1). Without it, or if it is too long, the
; file lives in the current directory.
hi_path_init:
        push ds
        pop  es
        mov  di, hi_path
        mov  bx, di                     ; BX = where the file name goes
        mov  ax, [2Ch]                  ; environment segment (PSP)
        test ax, ax
        jz   .name
        push ds
        mov  ds, ax
        xor  si, si
.var:   cmp  si, 7F00h                  ; (no end found)
        jae  .none
        lodsb
        test al, al
        jz   .end                       ; empty string: end of the variables
.skip:  lodsb
        test al, al
        jnz  .skip
        jmp  .var
.end:   lodsw
        cmp  ax, 1
        jne  .none
        mov  cx, PATH_MAX - 8           ; room for "TAXI.HI", 0
.cp:    lodsb
        test al, al
        jz   .done
        stosb
        cmp  al, '\'
        je   .sep
        cmp  al, ':'
        je   .sep
        cmp  al, '/'
        jne  .nx
.sep:   mov  bx, di
.nx:    loop .cp
.none:  mov  bx, hi_path                ; (too long / not found)
.done:  pop  ds
.name:  mov  di, bx
        mov  si, str_hi_name
        mov  cx, 8
        rep  movsb
        ret

; Defaults, then TAXI.HI if it can be read and is valid (missing, short,
; long or corrupt files leave the defaults; nothing is written)
hi_load:
        push ds
        pop  es
        mov  si, hi_default
        mov  di, hi_file
        mov  cx, HI_FILE
        rep  movsb
        mov  dx, hi_path
        mov  ax, 3D00h                  ; open, read only
        int  21h
        jc   .r
        mov  bx, ax
        mov  dx, hi_tmp
        mov  cx, HI_FILE + 1            ; one more: a longer file is not ours
        mov  ah, 3Fh
        int  21h
        mov  cx, ax                     ; bytes read (error code on CF = 1)
        pushf
        mov  ah, 3Eh
        int  21h
        popf
        jc   .r
        cmp  cx, HI_FILE
        jne  .r
        mov  si, hi_tmp
        call hi_valid
        jc   .r
        push ds
        pop  es
        mov  si, hi_tmp
        mov  di, hi_file
        mov  cx, HI_FILE
        rep  movsb
.r:     ret

; Write the list (checksum first). Every error is ignored: a write-protected
; floppy (INT 24h answers "fail"), a read-only file; a full disk (short write
; or failing close) deletes the incomplete file. The list stays in memory.
hi_save:
        mov  si, hi_file
        call hi_sum
        mov  [si], ax
        mov  dx, hi_path
        xor  cx, cx                     ; normal attributes
        mov  ah, 3Ch                    ; create / truncate
        int  21h
        jc   .r
        mov  bx, ax
        mov  dx, hi_file
        mov  cx, HI_FILE
        mov  ah, 40h
        int  21h
        jc   .bad
        cmp  ax, HI_FILE
        jne  .bad                       ; disk full: short write
        mov  ah, 3Eh
        int  21h
        jnc  .r
        jmp  short .del                 ; close failed (flush): do not keep a bad file
.bad:   mov  ah, 3Eh
        int  21h
.del:   mov  dx, hi_path                ; delete the incomplete file (it would be
        mov  ah, 41h                    ; ignored at the next start anyway)
        int  21h
.r:     ret

; =============================================================================
;  Data
; =============================================================================
; --- Variables in the .COM image (set before the BSS is cleared, or by the
; ISRs; the HUD field shadows and minimap markers are reset per shift) ---
        ALIGN 2
data_start:
old_int08       dd 0
old_int09       dd 0
old_int23       dd 0
old_int24       dd 0
tick_lo         dw 0
tick_hi         dw 0
pit_accum       dw 0
cache_seg       dw 0                    ; graphics segment (allocated)

kb_e0           db 0
kb_skip         db 0
opt_inv         db 0                    ; command line /INV

fld_account:    FIELD 1, HUD_VAL, 5, 0
fld_fare:       FIELD 2, HUD_VAL, 5, 0
fld_bonus:      FIELD 3, HUD_VAL, 5, 0
fld_time:       FIELD 4, HUD_VAL, 5, 0
fld_rides:      FIELD 5, HUD_VAL, 5, 0
fld_fps:        FIELD 21, HUD_COL + 3, 3, 0
fld_blit:       FIELD 21, HUD_COL + 11, 4, 1
%if fld_blit - fld_account != (NUM_FIELDS - 1) * FIELD_SIZE
  %error "HUD fields must be contiguous"
%endif
; Minimap markers: db drawn, pad, dw x, line, shape, background; shapes:
; db lines, dw opaque, ink per line (bit 15 = left pixel)
mk_taxi         db 0, 0
                dw 0, 0, mk_shape_taxi, mk_save_taxi
mk_dest         db 0, 0
                dw 0, 0, mk_shape_dest, mk_save_dest

; --- Constants (checked against the binary by the endurance test) ---
        ALIGN 2
const_start:

; Position offsets (x, y) tried when a rotation would touch a wall
nudges          db 0, 0,  0, -1,  0, 1,  -2, 0,  2, 0,  0, -2,  0, 2
                db -2, -1,  2, -1,  -2, 1,  2, 1,  -4, 0,  4, 0
                db -4, -2,  4, -2,  -4, 2,  4, 2
NUM_NUDGES      equ ($ - nudges) / 2

; HUD texts in the game font (upper case; '[' = Ä, '\' = Ö, ']' = Ü)
%macro TEXT 1
%%s:    db %1
        times TEXT_LEN - ($ - %%s) db ' '
%endmacro
str_search:     TEXT 'FAHRGAST SUCHEN'
str_none:       TEXT '-'
msg_wave:       TEXT 'WER WINKT DA?'
msg_board:      TEXT 'GAST STEIGT EIN...'
msg_drive:      TEXT 'BITTE ZUM ZIEL!'
msg_short:      TEXT 'KURZE FAHRT!'
msg_long:       TEXT 'LANGE FAHRT!'
msg_kick:       TEXT 'RAUS HIER! KEIN GELD'
        ALIGN 2
trip_len        dw 500, 500, 1000, 1500, 2500, 3500, 5000, 7000 ; trip length classes
msg_paid:       TEXT 'DANKE! BEZAHLT.'
msg_angry:      TEXT "MIR REICHT'S! $0"
msg_late:       TEXT 'ZU SP[T! $0, TSCH]SS'
msg_pause:      TEXT 'PAUSE - P: WEITER'
str_hit1        db 'AUA! PREIS -$', 0           ; + fare cut (light crash)
str_hit2        db 'CRASH! -$', 0               ; + fare cut (heavy crash)
str_hit2b       db ' BONUS/2', 0

; --- Sounds: db priority, 0, then notes of 4 bytes (dw PIT divisor, db
; ticks at 120 Hz, db 0), ended by a note of 0 ticks. Divisor 0 = rest.
; Word aligned (the ISR reads words). Only steady tones (>= 6 ticks) and
; rests (>= 4 ticks): the piezo does not reproduce anything fancier.
%macro SOUND 2                          ; label, priority
        ALIGN 2, db 0
%1:     db %2, 0
%endmacro
%macro TONE 2                           ; Hz, ticks
  %if PIT_HZ / (PIT_HZ / (%1)) < SND_MIN_HZ || PIT_HZ / (PIT_HZ / (%1)) > SND_MAX_HZ
    %error "sound: frequency outside the piezo range"
  %endif
  %if (%2) < 6
    %error "sound: note shorter than 6 ticks"
  %endif
        dw PIT_HZ / (%1)
        db %2, 0
%endmacro
%macro REST 1                           ; ticks
  %if (%1) < 4
    %error "sound: rest shorter than 4 ticks"
  %endif
        dw 0
        db %1, 0
%endmacro
%macro SND_END 0
        dw 0, 0
%endmacro

; Shift start (music layer): five-note motif
        SOUND snd_jingle, PRIO_MUSIC
        TONE 3300, 8
        REST 4
        TONE 3600, 8
        REST 4
        TONE 3900, 8
        REST 4
        TONE 3600, 8
        REST 4
        TONE 4400, 24
        SND_END
; Horn (H): two beeps
        SOUND snd_horn, PRIO_HORN
        TONE 3500, 18
        REST 6
        TONE 3500, 18
        SND_END
; Passenger gets in: two beeps, high-low
        SOUND snd_board, PRIO_BOARD
        TONE 4200, 8
        REST 4
        TONE 3500, 12
        SND_END
; Last seconds of the countdown: short beep
        SOUND snd_warn, PRIO_WARN
        TONE 4400, 6
        SND_END
; Payout: three rising beeps
        SOUND snd_pay, PRIO_PAY
        TONE 3300, 7
        REST 4
        TONE 3800, 7
        REST 4
        TONE 4400, 14
        SND_END
; Light crash: one short beep
        SOUND snd_thud, PRIO_THUD
        TONE 4000, 8
        SND_END
; Heavy crash: one long beep
        SOUND snd_crash, PRIO_CRASH
        TONE 3400, 36
        SND_END
; Bail-out: two long falling beeps
        SOUND snd_bail, PRIO_BAIL
        TONE 4000, 24
        REST 4
        TONE 3300, 36
        SND_END

; End of a complete shift (music layer): short fanfare
        SOUND snd_end, PRIO_MUSIC
        TONE 3900, 8
        REST 4
        TONE 3600, 8
        REST 4
        TONE 3300, 8
        REST 4
        TONE 4400, 30
        SND_END

; Traffic
dirbit          db 2, 4, 8, 1           ; direction E, S, W, N -> attribute bit
car_vh          dw 0400h, 0340h, 0480h  ; speed per type, 8.8 px per AI step
car_vv          dw 0400h * ASPECT_Y / 256, 0340h * ASPECT_Y / 256, 0480h * ASPECT_Y / 256
debris_v        db 2, -1,  -2, -1,  2, 1,  -2, 1        ; (vx, vy) per AI step
mk_shape_taxi   db 7
                dw 0FF00h, 00000h
                dw 0FF00h, 00000h
                dw 0FF00h, 03C00h
                dw 0FF00h, 03C00h
                dw 0FF00h, 03C00h
                dw 0FF00h, 00000h
                dw 0FF00h, 00000h
mk_shape_dest   db 9
                dw 0FFFFh, 00000h
                dw 0FFFFh, 03FFCh
                dw 0FFFFh, 0300Ch
                dw 0FFFFh, 033CCh
                dw 0FFFFh, 033CCh
                dw 0FFFFh, 033CCh
                dw 0FFFFh, 0300Ch
                dw 0FFFFh, 03FFCh
                dw 0FFFFh, 00000h

; Patience bar frame line (pixels 532..639)
bar_edge        db 0Fh
                times PAT_WB - 1 db 0FFh

msg_mem_error   db 'TAXI: Nicht genug Speicher.', 13, 10, '$'
; Usage (DOS text mode, code page 437/850: 84h = ae)
msg_usage       db 'TAXI RACER', 13, 10
                db 'Aufruf: TAXI [/INV]', 13, 10
                db '  /INV  mit invertierter LCD-Polarit', 84h, 't starten (wie Taste I)', 13, 10
                db '  /?    diese Hilfe', 13, 10, '$'
str_cap         db '15 ', 0
str_off         db 'aus', 0
str_on          db 'an ', 0

; Right panel: rows 0-11 game (row 0 also the sound mode), 12-20 minimap
; (drawn by draw_minimap), 21-22 measurement and modes; rows 23-24 below the viewport: keys, hints
static_text:
        db 0,  HUD_COL, 'Schicht', 0
        db 0,  HUD_COL + 13, 'Ton', 0
        db 1,  HUD_COL, 'Konto  $', 0
        db 2,  HUD_COL, 'Preis  $', 0
        db 3,  HUD_COL, 'Bonus  $', 0
        db 4,  HUD_COL, 'Zeit   s', 0
        db 5,  HUD_COL, 'Fahrten', 0
        db 11, HUD_COL, 'Geduld', 0
        db 21, HUD_COL, 'FPS', 0
        db 21, HUD_COL + 7, 'Blit', 0
        db 21, HUD_COL + 17, 'ms', 0
        db 22, HUD_COL, 'Limit', 0
        db 22, HUD_COL + 10, 'Inv', 0
        db 23, 2,  'Pfeile Fahren  Strg Drift  H Hupe  M Ton  P Pause  I Invers  F Limit  ESC Ende', 0
        db 24, 2,  'Gast winkt: daneben anhalten. Ziel: im Rahmen halten. R wirft Gast raus.', 0
        db 0FFh

; --- Title, evaluation and name entry texts (game font, upper case only;
; '[' = Ä, '\' = Ö, ']' = Ü) ---
%macro ROWTEXT 3                        ; row, column, text: padded to 76
        db %1, %2
%%s:    db %3
        times 76 - ($ - %%s) db ' '
        db 0
%endmacro
txt_title:
        db 23, 2, 'ENTER/LEERTASTE: START   1-9: SOUNDTEST   ESC: ZUR]CK ZU DOS', 0
        db 24, 2, 'I: INVERS', 0
        db 24, 16, 'M: TON', 0
        db 24, 36, 'PFEILE: FAHREN   STRG: DRIFT   P: PAUSE', 0
        db 0FFh
str_on_g        db 'AN ', 0
str_off_g       db 'AUS', 0
str_hi_title    db 'BESTENLISTE', 0
txt_hi_head     db PANEL_ROW + 1, 52, 'NAME', 0
                db PANEL_ROW + 1, 63, 'KASSE', 0
                db PANEL_ROW + 1, 69, 'FAHRTEN', 0
                db 0FFh
str_shift_len   db 'SCHICHT = ', '0' + SHIFT_SECS / 60, ' MINUTEN', 0
str_ev_end      db 'SCHICHTENDE!', 0
str_ev_abort    db 'SCHICHT ABGEBROCHEN', 0
%macro STAT 3                           ; label, text, '$' or ' '
%1:
%%s:    db %2
        times 19 - ($ - %%s) db ' '
        db %3, 0
%endmacro
        STAT str_st_earn, 'EINNAHMEN', '$'
        STAT str_st_rides, 'FAHRTEN', ' '
        STAT str_st_bail, 'AUSGESTIEGEN', ' '
        STAT str_st_crash, 'CRASHS', ' '
        STAT str_st_best, 'BESTE FAHRT', '$'
        ALIGN 2
stat_tab        dw str_st_earn, account
                dw str_st_rides, rides
                dw str_st_bail, bailouts
                dw str_st_crash, crashes
                dw str_st_best, best_fare
stat_end:
rating_tab      dw 400, str_rt1         ; earnings >= -> rating
                dw 250, str_rt2
                dw 120, str_rt3
                dw 40, str_rt4
                dw 0, str_rt5
str_rt1         db 'TAXI-K\NIG DER STADT!', 0
str_rt2         db 'PROFI AM STEUER!', 0
str_rt3         db 'SOLIDE SCHICHT.', 0
str_rt4         db 'DA GEHT NOCH WAS.', 0
str_rt5         db 'AB IN DIE FAHRSCHULE!', 0
str_no_rating   db 'KEINE WERTUNG', 0
str_record      db 'NEUER REKORD! PLATZ ', 0
str_name        db 'NAME: ', 0
str_def_name    db 'FAHRER  '
txt_name_keys:  ROWTEXT 23, 2, 'A-Z 0-9: NAME   <-: L\SCHEN   ENTER: FERTIG'
                db 0FFh
txt_continue:   ROWTEXT 23, 2, 'ENTER/LEERTASTE: WEITER'
                db 0FFh
; Scancodes 02h..32h -> name character (0 = none), German keyboard layout
sc_char         db '1234567890', 0, 0, 0, 0            ; 02-0B, (0C-0F)
                db 'QWERTZUIOP', 0, 0, 0, 0            ; 10-19, (1A-1D)
                db 'ASDFGHJKL', 0, 0, 0, 0, 0          ; 1E-26, (27-2B)
                db 'YXCVBNM'                           ; 2C-32
SC_CHAR_END     equ 2 + $ - sc_char
%if SC_CHAR_END != 33h
  %error "sc_char table"
%endif

; Offsets of the pointer words in the packed tables (tools/lz4pack.py)
pack_relocs:    PACKED_RELOCS

; Highscore file name and the default list (file image, checksum at save)
str_hi_name     db 'TAXI.HI', 0
%macro HI_DEF 3                         ; name, money, rides
%%n:    db %1
        times HI_NAME - ($ - %%n) db ' '
        dw %2, %3
%endmacro
hi_default:
        db 'TXHI', HI_VERSION, HI_N
        HI_DEF 'ANNA', 400, 8
        HI_DEF 'BERND', 320, 7
        HI_DEF 'CARLA', 260, 6
        HI_DEF 'DIETER', 200, 5
        HI_DEF 'EMIL', 150, 4
        HI_DEF 'FRIEDA', 110, 3
        HI_DEF 'GUSTAV', 80, 2
        HI_DEF 'HANNA', 50, 2
        HI_DEF 'ILSE', 30, 1
        HI_DEF 'JUPP', 15, 1
        dw 0
%if $ - hi_default != HI_FILE
  %error "default highscore list"
%endif
const_end:

; --- Packed data (overwritten at startup: the title block is copied to the
; graphics segment, the tables are unpacked in place, see unpack_data) ---
        ALIGN 2
unpack_base:
title_lz4:      incbin "title.lz4"
tables_lz4:     incbin "tables.lz4"
%if $ - title_lz4 != TITLE_CSIZE + PACK_CSIZE
  %error "packed blocks out of date (run ./build.sh)"
%endif

; =============================================================================
;  BSS (zeroed at startup; not part of the .COM file)
; =============================================================================
        ALIGN 2
code_end:
        ABSOLUTE unpack_base
        PACKED_LAYOUT                   ; the unpacked city and sprite tables
unpack_end:
        ALIGNB 2
bss_start:
pack_slack      resb PACK_MARGIN        ; (end of the in-place unpack window)
        ALIGNB 2
; --- Persistent state (cleared once at startup) ---
row_lut         resw 200                ; 400-byte row LUT
cache_row       resw CACHE_LINES        ; line -> cache offset
key_state       resb 128
key_hit         resb 128                ; FFh = pressed since last read
snd_sfx         resb L_SIZE             ; sound layers (see L_*)
snd_mus         resb L_SIZE
snd_cur         resw 1                  ; divisor on the speaker (0 = off)
lfsr            resw 1
hi_file         resb HI_FILE            ; highscore list (file image)
hi_tmp          resb HI_FILE + 2        ; file read buffer
hi_path         resb PATH_MAX           ; ...\TAXI.HI
line_buf        resb 40                 ; screen text line
name_buf        resb HI_NAME
name_len        resb 1
hi_last         resb 1                  ; place + 1 of the last entry (0 = none)
aborted         resb 1                  ; shift ended with ESC
snd_on          resb 1                  ; ISR: a layer plays or the speaker is on
snd_off         resb 1                  ; M: muted
old_video_mode  resb 1
inv_mode        resb 1
cap_off         resb 1
bt_lines        resb 1                  ; (startup: sprite pre-shifting)
bt_buf          resb SPR_BYTES
        ALIGNB 2
; --- Shift state (cleared at the start of every shift) ---
shift_bss:
shift_left      resw 1                  ; seconds of the shift left
shift_acc       resw 1                  ; ticks towards the next second
clock_shown     resw 1
bailouts        resw 1                  ; statistics for the evaluation
best_fare       resw 1
shift_over      resb 1
        ALIGNB 2
pos_x           resw 1                  ; taxi position, world px (16.16)
pos_xf          resw 1
pos_y           resw 1
pos_yf          resw 1
vx              resw 1                  ; velocity, 8.8 iso px per step
vy              resw 1
fx              resw 1                  ; heading (cos, sin) * 127
fy              resw 1
v_fwd           resw 1                  ; velocity along / across the heading
v_lat           resw 1
d_fwd           resw 1
d_lat           resw 1
crashes         resw 1
impact          resw 1                  ; |dvx| + |dvy| of this physics step
hit_dx          resw 1                  ; ... impact point relative to the taxi
hit_dy          resw 1
hit_max         resw 1                  ; strongest impact since the last frame
hit_px          resw 1                  ; ... and its world point
hit_py          resw 1
ct_x            resw 1                  ; collision: sprite x
ct_r            resw 1                  ; ... rightmost car pixel of a band
ct_si           resw 1                  ; ... span pointer, first line,
ct_y            resw 1                  ;     world y and line count of
ct_n            resw 1                  ;     the current band
lead_x          resw 1                  ; camera lead
lead_y          resw 1
cam_bx          resw 1                  ; camera without shake
cam_by          resw 1
cam_x           resw 1                  ; viewport top-left, world px
cam_y           resw 1
last_cam_x      resw 1                  ; camera of the last full blit
last_cam_y      resw 1
want_tx         resw 1
want_ty         resw 1
cache_tx0       resw 1                  ; world tile at the cache's top-left
cache_ty0       resw 1
dc_pos          resw 1
dc_count        resw 1
bl_line1        resw 1
bl_n2           resw 1
spr_sx          resw 1                  ; sprite left edge, world px (even)
spr_vbx         resw 1                  ; sprite in viewport: byte column
spr_vy          resw 1                  ;   and line
spr_di          resw 1                  ; cache offset of the first line
spr_col         resw SPR_BYTES          ; ring columns of the sprite bytes
prev_vbx        resw 1
prev_vy         resw 1
br_h            resw 1
br_dst          resw 1
br_col0         resw 1
br_n1           resw 1
br_n2           resw 1
sim_tick        resw 1
frame_tick      resw 1
frame_ticks     resw 1
fps_tick        resw 1
fps_frames      resw 1
t0_tick         resw 1
t0_count        resw 1
blit_time       resw 1
cache_peak      resw 1
numbuf          resb 8
spr_save        resb SPR_H * SPR_BYTES  ; background under the taxi
theta           resb 1                  ; heading 0..255 (0 = east, 64 = south)
rot_theta       resb 1
spr_idx         resb 1                  ; sprite angle 0..15
in_gas          resb 1
in_brake        resb 1
in_steer        resb 1
in_hbrake       resb 1
spr_vis         resb 1
prev_vis        resb 1
force_full      resb 1
shake           resb 1
rumble          resb 1                  ; rumble amplitude, set per physics step
rumble_ph       resb 1                  ; rumble direction, toggles per frame
cache_valid     resb 1
modes_dirty     resb 1
vsync_ok        resb 1
g_state         resb 1                  ; ST_*
g_blink         resb 1                  ; blink phase (0 / 1)

t_near          resb 1                  ; taxi within NEAR_PX of the target
arrow_dir       resb 1                  ; 0..15, 0 = east, clockwise
arrow_shown     resb 1
name_dirty      resb 1
msg_dirty       resb 1
        ALIGNB 2
msg_saved       resw 1                  ; status line under "PAUSE"
paused          resb 1                  ; P: simulation frozen
        ALIGNB 2
trip_want       resw 1                  ; trip length drawn by pick_dest
g_slot          resw 1                  ; spot of the passenger getting in
vis_n           resw 1
vis_list        resw OV_WAIT            ; waiting passengers inside the viewport
w_end           resw 1
g_last          resw 1                  ; tick of the last game update
g_dt            resw 1                  ; ticks since then
g_timer         resw 1                  ; state timer (ticks)
sec_acc         resw 1                  ; ticks towards the next second
steer_last      resb 1                  ; in_steer of the last step
steer_rate      resb 1                  ; turn rate limit, grows while held
mm_ox           resw 1                  ; minimap: first metatile column / row
mm_oy           resw 1
mk_nx           resw 1                  ; destination marker: new place, shown
mk_ny           resw 1
mk_want         resw 1
mk_save_taxi    resw 7                  ; VRAM under the markers
mk_save_dest    resw 9
mm_buf          resb MM_WB              ; one line of it
tgt_x           resw 1                  ; passenger / destination point
tgt_y           resw 1
t_dx            resw 1                  ; target - taxi
t_dy            resw 1
fare            resw 1                  ; dollars
time_left       resw 1                  ; seconds
bonus           resw 1                  ; time bonus of the last ride
account         resw 1
rides           resw 1
name_ptr        resw 1
msg_ptr         resw 1
g_hit           resw 1                  ; impact to punish this frame (0 = none)
crash_cool      resw 1                  ; ticks until the next penalty
fx_timer        resw 1                  ; ticks the sparks stay visible
bail_x          resw 1                  ; taxi position when the passenger left
bail_y          resw 1
msg_buf         resb TEXT_LEN           ; status line built at run time
bar_buf         resb PAT_WB             ; patience bar fill line
patience        resb 1                  ; 0..PAT_MAX (0 = nobody aboard)
pat_shown       resb 1                  ; value on screen (FFh = draw frame)
tip_shift       resb 1                  ; tip = seconds left >> tip_shift
bail_dir        resb 1                  ; running direction: 0 E, 1 S, 2 W, 3 N
; Traffic (SoA pools)
ai_off          resb 1                  ; debug switch (tests): != 0 = cars and
                                        ;   pedestrians removed, none spawned
ai_phase        resb 1                  ; AI step on every second physics step
ai_spawn        resb 1                  ; an AI step ran: spawn allowed
hit_car         resb 1                  ; col_test: car in the way + 1 (0 = none)
ct_a            resb 1                  ; col_test: sprite angle
d_bits          resb 1                  ; car_decide: lane bits of the tile,
d_bit           resb 1                  ;   bit of the direction tried,
d_why           resb 1                  ;   why a legal one was blocked (1 car, 2 taxi)
d_try           resb 1                  ;   direction tried,
d_turn          resb 1                  ;   a legal turn needs the lane centre first,
d_rev           resb 1                  ;   straight back
m_frac          resb 1                  ; car_step: tentative fraction and step
m_inc           resb 1
bt_k            resb 1
bt_buf2         resb SPR_BYTES
b_col0          resb 1                  ; ring column / line of the viewport
b_line0         resb 1
b_skx           resb 1                  ; bob_draw: bytes / lines clipped off
b_sky           resb 1
b_vbx           resb 1                  ; ... clipped rectangle (keep the order)
b_vy            resb 1
b_vw            resb 1
b_vh            resb 1
car_on          resb NCAR               ; cars: 1 = active
car_type        resb NCAR               ; 0 sedan, 1 van, 2 compact
car_dir         resb NCAR               ; 0 E, 1 S, 2 W, 3 N
car_left        resb NCAR               ; px / lines to the next tile centre
car_frac        resb NCAR               ; sub-pixel position along the axis
car_stun        resb NCAR               ; steps standing after a hit
car_wait        resb NCAR               ; steps blocked
car_hit         resb NCAR               ; 1 = hit, not under way again yet
car_off         resb NCAR               ; signed offset off the lane centre (px / lines)
car_swerve      resb NCAR               ; steps swerving (horn)
car_side        resb NCAR               ; ... to this side (1 / -1)
ped_on          resb NPED               ; pedestrians
ped_dir         resb NPED
ped_left        resb NPED
ped_frac        resb NPED
ped_anim        resb NPED               ; leg phase
ped_flee        resb NPED               ; steps running from the taxi
part_life       resb NPART              ; particles: AI steps left (0 = off)
part_kind       resb NPART              ; PART_DUST / PART_DEBRIS
part_vx         resb NPART              ; velocity, px / lines per AI step
part_vy         resb NPART
        ALIGNB 2
ct_sy           resw 1                  ; col_test: sprite y
q_x0            resw 1                  ; taxi box being tested (keep the order)
q_x1            resw 1
q_y0            resw 1
q_y1            resw 1
tb_x0           resw 1                  ; taxi box at this AI step (keep the order)
tb_x1           resw 1
tb_y0           resw 1
tb_y1           resw 1
n_x0            resw 1                  ; tentative car box
n_x1            resw 1
n_y0            resw 1
n_y1            resw 1
v_x0            resw 1                  ; anchors of sprites that may be visible
v_x1            resw 1
v_y0            resw 1
v_y1            resw 1
k_x0            resw 1                  ; area kept around the viewport
k_x1            resw 1
k_y0            resw 1
k_y1            resw 1
d_next          resw 1                  ; tile in the direction tried
p_cur           resw 1                  ; pedestrian's tile
part_next       resw 1                  ; last particle slot used
car_spawns      resw 1                  ; statistics (tests)
ped_spawns      resw 1
car_giveups     resw 1                  ; cars removed after waiting too long
b_vb0           resw 1                  ; viewport's left byte column (world)
b_src           resw 1                  ; bob_draw: source, skip per line,
b_sadd          resw 1
b_lo            resw 1                  ;   cache offset of the line,
b_colw          resw 1                  ;   ring column,
b_n1            resw 1                  ;   bytes before / after the ring edge
b_n2            resw 1
car_x           resw NCAR               ; anchor = centre, world px / lines
car_y           resw NCAR
car_t           resw NCAR               ; tile (ty << 8 | tx)
car_n           resw NCAR               ; claimed next tile (= car_t if none)
car_bx0         resw NCAR               ; collision box, world px / lines
car_bx1         resw NCAR
car_by0         resw NCAR
car_by1         resw NCAR
ped_x           resw NPED
ped_y           resw NPED
part_x          resw NPART
part_y          resw NPART
bob_bx          resw NBOB               ; sprite slots: left byte column (world),
bob_y           resw NBOB               ;   top line, save stack position,
bob_sav         resw NBOB
bob_wb          resb NBOB               ;   width in bytes, lines
bob_h           resb NBOB
bob_vis         resb NBOB               ; this frame (keep the order: copied
bob_img         resw NBOB               ;   to bobp_* in one go): drawn,
bob_rect        resb 4 * NBOB           ;   image (0 = none), viewport rectangle
bobp_vis        resb NBOB               ; ... previous frame
bobp_img        resw NBOB
bobp_rect       resb 4 * NBOB
bob_save        resb BOB_SAVE_BYTES     ; background under the sprite slots
        ALIGNB 2
; Overlay working set: ov_load copies a slot here, ov_store copies it back
ov_ptr          resw 1                  ; overlay image (0 = none)
ov_x            resw 1                  ; world px (multiple of 8), line
ov_y            resw 1
ov_vbx          resw 1                  ; viewport byte column / line
ov_vy           resw 1
ov_di           resw 1                  ; cache offset of the first line
ov_col          resw 1                  ; ring column of the first byte
ov_savep        resw 1                  ; save-under buffer of the slot
ovp_ptr         resw 1                  ; ... state of the previous frame
ovp_vbx         resw 1
ovp_vy          resw 1
ov_wb           resb 1                  ; width in bytes, height
ov_h            resb 1
ov_vis          resb 1                  ; composited this frame
ovp_vis         resb 1
ovp_wb          resb 1
ovp_h           resb 1
ov_end:
OV_SIZE         equ ov_end - ov_ptr
ov_n            resb 1
ov_k            resb 1                  ; slot loop counter
ov_slots        resb OV_SIZE * OV_SLOTS
ov_save0        resb MAX_OV_BYTES           ; slot 0, then slots 1..7, sparks (init_overlays)
ov_savew        resb PAX_WB * PAX_H * OV_WAIT
ov_savefx       resb SPK_WB * SPK_H     ; sparks (slot OV_FX)
spot_busy       resb NUM_PICKUP         ; 1 = a passenger waits at this spot
        ALIGNB 2
stack_bottom:
                resb STACK_SIZE
stack_top:
prog_end:
