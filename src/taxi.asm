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

GLYPH_SPACE     equ 10
GLYPH_DOT       equ 11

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
        mov  byte [vsync_shown], 0FFh  ; force first HUD draw
        mov  byte [modes_dirty], 1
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
        call update_camera

        call read_timer
        mov  [t0_tick], ax
        mov  [t0_count], bx
        call update_cache
        call sprite_draw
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

        call sprite_restore             ; clean background for the next frame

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

; AX = velocity component of an axis that hit a wall -> AX = bounced
bounce:
        push ax
        call abs_ax
        cmp  ax, SHAKE_MIN
        pop  ax
        jb   .soft
        mov  byte [shake], SHAKE_FRAMES
        inc  word [crashes]
.soft:  sar  ax, 1
        neg  ax
        ret

; Integrate the position, one axis at a time; a blocked axis bounces
; (v = -v/2) while the other one keeps sliding along the wall.
move_taxi:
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
        call bounce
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
        ret
.hity:  mov  ax, [vy]
        call bounce
        mov  [vy], ax
        ret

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

.store: mov  al, [spr_vis]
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

; AL = glyph (0-9, GLYPH_SPACE, GLYPH_DOT), DH = row, DL = column. ES = VRAM.
draw_glyph:
        PUSHALL
        xor  ah, ah
        mov  cl, 3
        shl  ax, cl
        add  ax, glyphs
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
        mov  [di], dl
        loop .cv
        ; blank leading zeros (keep the units digit)
        mov  cl, [si + 2]
        dec  cx
        sub  cl, [si + 3]
        mov  di, numbuf
        jcxz .bd
.bl:    cmp  byte [di], 0
        jne  .bd
        mov  byte [di], GLYPH_SPACE
        inc  di
        loop .bl
.bd:    mov  cl, [si + 2]               ; CX = total characters
        cmp  byte [si + 3], 0
        je   .draw
        mov  bx, cx                     ; one decimal: "nn.n"
        mov  al, [numbuf + bx - 1]
        mov  [numbuf + bx], al
        mov  byte [numbuf + bx - 1], GLYPH_DOT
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

update_hud:
        mov  ax, VRAM_SEG
        mov  es, ax

        mov  ax, [tick_lo]
        mov  si, fld_ticks
        call print_field
        mov  ax, [pos_x]
        mov  si, fld_pos_x
        call print_field
        mov  ax, [pos_y]
        mov  si, fld_pos_y
        call print_field
        mov  ax, [frame_ticks]
        mov  si, fld_frame
        call print_field
        mov  ax, [v_fwd]                ; px/s = |v_fwd| * 30 / 256
        call abs_ax
        mov  cx, 30
        mul  cx
        mov  al, ah
        mov  ah, dl
        mov  si, fld_speed
        call print_field
        mov  al, [theta]
        xor  ah, ah
        mov  si, fld_angle
        call print_field
        mov  ax, [crashes]
        mov  si, fld_crash
        call print_field

        ; once per second: FPS, blit time, cache peak
        mov  ax, [tick_lo]
        sub  ax, [fps_tick]
        cmp  ax, 120
        jb   .vs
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
        xor  ax, ax
        xchg ax, [cache_peak]
        mov  si, fld_cache
        call print_field

.vs:    mov  al, [vsync_ok]
        cmp  al, [vsync_shown]
        je   .modes
        mov  [vsync_shown], al
        mov  si, str_ok
        test al, al
        jnz  .vs1
        mov  si, str_timeout
.vs1:   mov  dx, AT(13, HUD_VAL)
        call print_at

.modes: cmp  byte [modes_dirty], 0
        je   .done
        mov  byte [modes_dirty], 0
        mov  dx, AT(14, HUD_VAL)
        mov  si, str_cap
        cmp  byte [cap_off], 0
        je   .m2
        mov  si, str_off
.m2:    call print_at
        ONOFF inv_mode, 15
.done:  ret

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

; 8x8 digits 0-9, space, dot
glyphs  db 07Ch, 0C6h, 0CEh, 0DEh, 0F6h, 0E6h, 07Ch, 000h
        db 030h, 070h, 030h, 030h, 030h, 030h, 0FCh, 000h
        db 078h, 0CCh, 00Ch, 038h, 060h, 0CCh, 0FCh, 000h
        db 078h, 0CCh, 00Ch, 038h, 00Ch, 0CCh, 078h, 000h
        db 01Ch, 03Ch, 06Ch, 0CCh, 0FEh, 00Ch, 01Eh, 000h
        db 0FCh, 0C0h, 0F8h, 00Ch, 00Ch, 0CCh, 078h, 000h
        db 038h, 060h, 0C0h, 0F8h, 0CCh, 0CCh, 078h, 000h
        db 0FCh, 0CCh, 00Ch, 018h, 030h, 030h, 030h, 000h
        db 078h, 0CCh, 0CCh, 078h, 0CCh, 0CCh, 078h, 000h
        db 078h, 0CCh, 0CCh, 07Ch, 00Ch, 018h, 070h, 000h
        db 000h, 000h, 000h, 000h, 000h, 000h, 000h, 000h
        db 000h, 000h, 000h, 000h, 000h, 030h, 030h, 000h

fld_ticks:      FIELD 3, HUD_VAL, 5, 0
fld_fps:        FIELD 4, HUD_VAL, 3, 0
fld_frame:      FIELD 5, HUD_VAL, 3, 0
fld_blit:       FIELD 6, HUD_VAL, 4, 1
fld_cache:      FIELD 7, HUD_VAL, 4, 1
fld_pos_x:      FIELD 8, HUD_VAL, 5, 0
fld_pos_y:      FIELD 9, HUD_VAL, 5, 0
fld_speed:      FIELD 10, HUD_VAL, 5, 0
fld_angle:      FIELD 11, HUD_VAL, 3, 0
fld_crash:      FIELD 12, HUD_VAL, 5, 0

; Position offsets (x, y) tried when a rotation would touch a wall
nudges          db 0, 0,  0, -1,  0, 1,  -2, 0,  2, 0,  0, -2,  0, 2
                db -2, -1,  2, -1,  -2, 1,  2, 1,  -4, 0,  4, 0
                db -4, -2,  4, -2,  -4, 2,  4, 2
NUM_NUDGES      equ ($ - nudges) / 2

msg_mem_error   db 'TAXI: Nicht genug Speicher.', 13, 10, '$'
str_ok          db 'OK     ', 0
str_timeout     db 'TIMEOUT', 0
str_cap         db '15   ', 0
str_off         db 'aus  ', 0
str_on          db 'an   ', 0

static_text:
        db 0,  HUD_COL, 'TAXI RACER', 0
        db 1,  HUD_COL, 'Fahrtest', 0
        db 3,  HUD_COL, 'Ticks 120 Hz', 0
        db 4,  HUD_COL, 'FPS', 0
        db 5,  HUD_COL, 'Ticks/Frame', 0
        db 6,  HUD_COL, 'Blit ms', 0
        db 7,  HUD_COL, 'Cache max', 0
        db 8,  HUD_COL, 'Taxi X', 0
        db 9,  HUD_COL, 'Taxi Y', 0
        db 10, HUD_COL, 'Tempo px/s', 0
        db 11, HUD_COL, 'Winkel', 0
        db 12, HUD_COL, 'Crashs', 0
        db 13, HUD_COL, 'VSync 3DAh', 0
        db 14, HUD_COL, 'FPS-Limit', 0
        db 15, HUD_COL, 'Invers', 0
        db 19, HUD_COL, 'Pfeile  Fahren', 0
        db 20, HUD_COL, 'Strg/Leer Drift', 0
        db 21, HUD_COL, 'I Invers', 0
        db 22, HUD_COL, 'F FPS-Limit', 0
        db 23, HUD_COL, 'ESC     Ende', 0
        db 23, 2,  'Hoch Gas, Runter Bremse/Rueckwaerts', 0
        db 24, 2,  'Strg oder Leertaste: Handbremse zum Driften', 0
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
vsync_shown     resb 1
        ALIGNB 2
taxi_gfx        resb SPR_ANGLES * SPR_SHIFTS * SPR_FRAME        ; 12 KB
stack_bottom:
                resb STACK_SIZE
stack_top:
prog_end:
