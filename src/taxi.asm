; =============================================================================
;  TAXI RACER (DOS / NEC V30 / CGA mode 6)  --  driving test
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
;  - ESC: clean exit (PIT, vectors, video mode, BDA keyboard state)
; =============================================================================

        CPU 8086
        BITS 16
        ORG 100h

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
TURN_MAX        equ 8                   ; heading units (of 256) per step
TURN_HB         equ 10                  ; ... with the handbrake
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
DEST_MIN        equ 1500                ; destination: at least this far away
FARE_BASE       equ 3                   ; fare = 3 + d / 128 dollars
TIME_BASE       equ 10                  ; time = 10 + d * 3 / 256 seconds
BLINK_BIT       equ 16                  ; tick bit: toggle every 16 ticks = 3.75 Hz
MAX_OV_BYTES    equ FRM_WB * FRM_H      ; largest overlay (save-under buffer)
%define S0(f) (ov_slots + (f) - ov_ptr) ; field f of overlay slot 0
%define FX(f) (ov_slots + OV_FX * OV_SIZE + (f) - ov_ptr)      ; ... of the sparks slot
TEXT_LEN        equ 20                  ; HUD text fields (destination, message)

; Crashes: impact = |dvx| + |dvy| of the bounces in one physics step (8.8;
; a head-on bounce at speed v changes it by 1.5 v)
HIT_LIGHT       equ 300h                ; >= 2 px/step head-on: fare -19 %, patience -20
HIT_HEAVY       equ 800h                ; >= 5.3 px/step head-on (76 % top speed):
                                        ;   also tip halved, patience -40, sparks
CRASH_COOL      equ 60                  ; ticks (0.5 s) without a further penalty
PAT_MAX         equ 100                 ; patience at boarding
PAT_LIGHT       equ 20
PAT_HEAVY       equ 40
SPARK_TICKS     equ 30                  ; sparks visible for ~4 frames (0.25 s)
SPK_DX          equ 20                  ; impact point: taxi edge (px / lines)
SPK_DY          equ 8
BAIL_TICKS      equ 180                 ; 1.5 s running off
BAIL_OFF_X      equ 16                  ; start next to the taxi (px / lines)
BAIL_OFF_Y      equ 10

; HUD arrow position (bytes / scanlines)
ARW_XB          equ 67
ARW_Y           equ 64
; HUD patience bar (row 12): 2 px frame, 2 px gap, 100 px fill (1 px per
; point), 2 px gap, 2 px frame = pixels 532..639 (bytes 66..79)
PAT_XB          equ 66
PAT_WB          equ 14
PAT_Y           equ 12 * 8 + 1          ; top frame line (then 4 fill lines, frame)
%if PAT_XB & 1 || PAT_WB & 1
  %error "patience bar must be word aligned"
%endif

; Scancodes (set 1)
SC_ESC          equ 01h
SC_I            equ 17h
SC_F            equ 21h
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

        ; --- Zero BSS (excluding stack); SP is still at segment end ---
        mov  di, bss_start
        mov  cx, stack_bottom - bss_start
        xor  al, al
        rep  stosb

        ; --- Move stack to our own word-aligned area ---
        cli
        mov  sp, stack_top
        sti

        ; --- Shrink memory block to program size (ES = PSP) ---
        mov  ah, 4Ah
        mov  bx, prog_end + 15          ; offset from PSP start
        mov  cl, 4
        shr  bx, cl                     ; -> paragraphs
        int  21h
        jc   mem_error

        ; --- Allocate tile cache segment ---
        mov  ah, 48h
        mov  bx, CACHE_PARAS
        int  21h
        jc   mem_error
        mov  [cache_seg], ax

        call build_row_lut
        call build_taxi_gfx

        mov  word [pos_x], START_X
        mov  word [pos_y], START_Y
        call get_heading
        mov  byte [modes_dirty], 1
        mov  byte [arrow_shown], 0FFh   ; force first arrow draw
        mov  byte [pat_shown], 0FFh     ; ... and patience bar (with frame)
        mov  word [lfsr], 0ACE1h
        call init_overlays
        call init_passengers
        mov  byte [force_full], 1

        ; --- Save video mode, set CGA mode 6 ---
        mov  ah, 0Fh
        int  10h
        mov  [old_video_mode], al

        mov  ax, 0006h
        int  10h
        mov  dx, 3D8h
        mov  al, 1Eh                    ; graphics | b/w | video on | 640 px
        out  dx, al

        call draw_frame
        call draw_static_text

        call install_handlers

        mov  ax, [tick_lo]
        mov  [sim_tick], ax
        mov  [frame_tick], ax
        mov  [fps_tick], ax
        mov  [g_last], ax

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
        mov  ax, [tick_lo]
        mov  bx, ax
        sub  bx, [frame_tick]
        mov  [frame_ticks], bx
        mov  [frame_tick], ax

        call handle_toggles
        call simulate
        call game_update
        call update_camera
        call assign_waiting

        call read_timer
        mov  [t0_tick], ax
        mov  [t0_count], bx
        call update_cache
        call ov_draw_all                ; overlays below the taxi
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
        call ov_restore_all

        call update_hud

        inc  word [fps_frames]
        cmp  byte [key_hit + SC_ESC], 0  ; latched: short taps count too
        je   main_loop

        call shutdown
        mov  ax, 4C00h
        int  21h

mem_error:
        mov  dx, msg_mem_error
        mov  ah, 09h
        int  21h
        mov  ax, 4C01h
        int  21h

; =============================================================================
;  Hardware takeover & exit
; =============================================================================
install_handlers:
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

        ; free tile cache
        mov  es, [cache_seg]
        mov  ah, 49h
        int  21h
        ret

; =============================================================================
;  ISRs
; =============================================================================
        ALIGN 2
isr_timer:
        push ax
        add  word [cs:tick_lo], 1
        adc  word [cs:tick_hi], 0
        add  word [cs:pit_accum], PIT_DIVISOR
        jc   .chain_bios                ; chain to BIOS every ~54.9 ms
        mov  al, 20h                    ; not chaining -> send EOI ourselves
        out  20h, al
        pop  ax
        iret
.chain_bios:
        pop  ax
        jmp  far [cs:old_int08]         ; BIOS sends EOI and IRET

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
        mov  ah, al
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
.i:     ret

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
        pop  cx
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

        ; --- steering: turn rate grows with speed, inverted when reversing ---
        mov  cl, [in_steer]
        test cl, cl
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
.t1:    cmp  al, dl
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
        mov  ah, 16
        mul  ah                         ; AX = metatile * 16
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
; Preserves all registers.
col_test:
        PUSHALL
        sub  ax, SPR_ANCHOR_X
        and  al, 0FEh                   ; same 2 px rounding as the sprite
        cmp  ax, WORLD_W - SPR_BYTES * 8
        ja   .blocked                   ; (unsigned: also catches < 0)
        sub  dx, SPR_ANCHOR_Y
        cmp  dx, WORLD_H - SPR_H
        ja   .blocked
        mov  [ct_x], ax                 ; sprite x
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

; Pre-shift the 16 raw angles by 0/2/4/6 px into taxi_gfx (ES = DS).
build_taxi_gfx:
        mov  di, taxi_gfx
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
        mov  [di + k], al
%assign k k + 1
%endrep
        add  di, SPR_BYTES
        lea  si, [taxi_ink + bx]
        call load_shift
%assign k 0
%rep SPR_BYTES
        mov  al, [bt_buf + k]
        mov  [di + k], al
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

; Swap the LCD polarity of tiles and taxi (key I). Inverted taxi: inside the
; mask the ink becomes NOT ink, so ink' = NOT keep AND NOT ink (involution,
; because ink is a subset of the mask). Forces a full cache redraw.
invert_gfx:
        mov  si, tile_gfx
        mov  cx, NUM_TILES * 64 / 2
.t:     not  word [si]
        add  si, 2
        loop .t
        mov  si, taxi_gfx
        mov  cx, SPR_ANGLES * SPR_SHIFTS * SPR_H
.s:
%assign k 0
%rep SPR_BYTES / 2
        mov  ax, [si + k]
        not  ax
        mov  bx, [si + SPR_BYTES + k]
        not  bx
        and  bx, ax
        mov  [si + SPR_BYTES + k], bx
%assign k k + 2
%endrep
        add  si, 2 * SPR_BYTES
        loop .s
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
        add  ax, taxi_gfx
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
        and  al, [si + k]
        or   al, [si + SPR_BYTES + k]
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
%macro ONOFF 2                          ; flag, row
        mov  dx, AT(%2, HUD_VAL)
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
        mov  dx, AT(7, HUD_COL)
        call draw_text
.msg:   cmp  byte [msg_dirty], 0
        je   .sec
        mov  byte [msg_dirty], 0
        mov  si, [msg_ptr]
        mov  dx, AT(11, HUD_COL)
        call draw_text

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
        mov  dx, AT(15, HUD_VAL)
        mov  si, str_cap
        cmp  byte [cap_off], 0
        je   .m2
        mov  si, str_off
.m2:    call print_at
        ONOFF inv_mode, 16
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

; Passenger in: a random destination >= DEST_MIN away, fare and time.
pick_dest:
        mov  cx, 32
.t:     push cx
        call lfsr_next
        and  ax, NUM_DEST - 1
        mov  bx, ax
        shl  bx, 1
        shl  bx, 1
        mov  ax, [dest_pos + bx]
        mov  dx, [dest_pos + bx + 2]
        call dist_taxi
        pop  cx
        cmp  ax, DEST_MIN
        jae  .ok
        loop .t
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
        cmp  ax, HIT_HEAVY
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
; Light: fare - (fare/8 + fare/16) (-19 %, at least $1), patience -20.
; Heavy: the same fare cut, tip (time bonus) halved, patience -40.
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
.heavy: inc  byte [tip_shift]           ; (at most 2: patience runs out first)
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
        call crash_fx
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
        jnz  .sec
        mov  si, msg_late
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
        add  [account], ax
        inc  word [rides]
        mov  byte [g_state], ST_DROPOFF
        mov  word [g_timer], DROP_TICKS
        mov  word [name_ptr], str_none
        mov  byte [name_dirty], 1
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
;  Data
; =============================================================================
        ALIGN 2
old_int08       dd 0
old_int09       dd 0
tick_lo         dw 0
tick_hi         dw 0
pit_accum       dw 0

kb_e0           db 0
kb_skip         db 0

fld_account:    FIELD 2, HUD_VAL, 5, 0
fld_fare:       FIELD 3, HUD_VAL, 5, 0
fld_bonus:      FIELD 4, HUD_VAL, 5, 0
fld_time:       FIELD 5, HUD_VAL, 5, 0
fld_rides:      FIELD 6, HUD_VAL, 5, 0
fld_fps:        FIELD 13, HUD_VAL, 3, 0
fld_blit:       FIELD 14, HUD_VAL, 4, 1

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
msg_paid:       TEXT 'DANKE! BEZAHLT.'
msg_angry:      TEXT "MIR REICHT'S! $0"
msg_late:       TEXT 'ZU SP[T! $0, TSCH]SS'
str_hit1        db 'AUA! PREIS -$', 0           ; + fare cut (light crash)
str_hit2        db 'CRASH! -$', 0               ; + fare cut (heavy crash)
str_hit2b       db ' BONUS/2', 0

; Patience bar frame line (pixels 532..639)
bar_edge        db 0Fh
                times PAT_WB - 1 db 0FFh

msg_mem_error   db 'TAXI: Nicht genug Speicher.', 13, 10, '$'
str_cap         db '15   ', 0
str_off         db 'aus  ', 0
str_on          db 'an   ', 0

static_text:
        db 0,  HUD_COL, 'TAXI RACER', 0
        db 2,  HUD_COL, 'Konto  $', 0
        db 3,  HUD_COL, 'Preis  $', 0
        db 4,  HUD_COL, 'Bonus  $', 0
        db 5,  HUD_COL, 'Zeit   s', 0
        db 6,  HUD_COL, 'Fahrten', 0
        db 12, HUD_COL, 'Geduld', 0
        db 13, HUD_COL, 'FPS', 0
        db 14, HUD_COL, 'Blit ms', 0
        db 15, HUD_COL, 'FPS-Limit', 0
        db 16, HUD_COL, 'Invers', 0
        db 18, HUD_COL, 'Pfeile  Fahren', 0
        db 19, HUD_COL, 'Strg/Leer Drift', 0
        db 20, HUD_COL, 'I Invers', 0
        db 21, HUD_COL, 'F FPS-Limit', 0
        db 22, HUD_COL, 'ESC     Ende', 0
        db 23, 2,  'Winkenden Fahrgast abholen: daneben anhalten.', 0
        db 24, 2,  'Am Ziel im blinkenden Rahmen anhalten. Crashs kosten Geld + Geduld.', 0
        db 0FFh

%include "city.inc"
%include "sprites.inc"

; =============================================================================
;  BSS (zeroed at startup; not part of the .COM file)
; =============================================================================
        ALIGN 2
code_end:
        ABSOLUTE code_end
bss_start:
cache_seg       resw 1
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
row_lut         resw 200                ; 400-byte row LUT
key_state       resb 128
key_hit         resb 128                ; FFh = pressed since last read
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
bt_lines        resb 1
bt_buf          resb SPR_BYTES          ; pre-shift line buffer
old_video_mode  resb 1
cache_valid     resb 1
cap_off         resb 1
inv_mode        resb 1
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
lfsr            resw 1
g_slot          resw 1                  ; spot of the passenger getting in
vis_n           resw 1
vis_list        resw OV_WAIT            ; waiting passengers inside the viewport
w_end           resw 1
g_last          resw 1                  ; tick of the last game update
g_dt            resw 1                  ; ticks since then
g_timer         resw 1                  ; state timer (ticks)
sec_acc         resw 1                  ; ticks towards the next second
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
taxi_gfx        resb SPR_ANGLES * SPR_SHIFTS * SPR_FRAME        ; 12 KB
stack_bottom:
                resb STACK_SIZE
stack_top:
prog_end:
