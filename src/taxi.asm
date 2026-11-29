; =============================================================================
;  TAXI RACER (DOS / NEC V30 / CGA mode 6)  --  viewport renderer & scrolling
; -----------------------------------------------------------------------------
;  - .COM program, NASM:  nasm -f bin -I build/ -o TAXI.COM src/taxi.asm
;  - Screen: 448x176 viewport (left), static cockpit HUD (right + bottom)
;  - World: 64x64 metatiles of 4x4 base tiles (32x16 px) = 8192x4096 px
;  - Sliding tile cache: 480x192 px (15x12 tiles) 1 bpp ring buffer in its own
;    segment; only the tile column/row crossed by the camera is redrawn
;  - Blit: cache -> VRAM in 2 passes (even/odd scanlines), REP MOVSW,
;    horizontal ring wrap handled per line; camera x moves in 8 px steps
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

; Viewport on screen
VP_W            equ 448
VP_H            equ 176
VP_WB           equ VP_W / 8            ; 48 bytes per line
VP_XB           equ 2                   ; byte column (even)
VP_Y            equ 4                   ; first scanline (must be even)
VP_VRAM         equ (VP_Y / 2) * 80 + VP_XB

; Sliding tile cache (ring buffer in both directions)
CACHE_TW        equ 15                  ; tiles (480 px)
CACHE_TH        equ 12                  ; tiles (192 lines)
CACHE_PITCH     equ CACHE_TW * TILE_W / 8               ; 56 bytes
CACHE_LINES     equ CACHE_TH * TILE_H                   ; 176
CACHE_BYTES     equ CACHE_PITCH * CACHE_LINES           ; 9856
CACHE_TROW      equ CACHE_PITCH * TILE_H                ; 896 bytes per tile row
CACHE_PARAS     equ (CACHE_BYTES + 15) / 16
%if CACHE_TW < VP_W / TILE_W + 1 || CACHE_TH < VP_H / TILE_H + 1
  %error "tile cache too small for the viewport"
%endif
%if CACHE_LINES > 255 || CACHE_PITCH > 255
  %error "cache dimensions must fit 8-bit DIV"
%endif

; Camera target (= world point at the viewport centre)
TGT_MIN_X       equ VP_W / 2
TGT_MAX_X       equ WORLD_W - VP_W / 2
TGT_MIN_Y       equ VP_H / 2
TGT_MAX_Y       equ WORLD_H - VP_H / 2
CAM_MAX_X       equ WORLD_W - VP_W
CAM_MAX_Y       equ WORLD_H - VP_H
START_X         equ (30 * 4 + 2) * TILE_W   ; junction near the map centre
START_Y         equ (30 * 4 + 2) * TILE_H

; Snap camera: recentre once the target leaves the inner zone
SNAP_MARGIN_X   equ 80
SNAP_MARGIN_Y   equ 32

; Speed per 120 Hz tick as 16.16 fixed point (x is ~2.5x faster to match
; the wide pixels of 640x200), doubled while Shift is held
SPD_X_INT       equ 2
SPD_X_FRAC      equ 8000h               ; 2.5 px/tick = 300 px/s
SPD_Y_INT       equ 1
SPD_Y_FRAC      equ 0                   ; 1.0 px/tick = 120 px/s

FRAME_TICKS     equ 8                   ; frame limiter: 120 / 8 = 15 FPS
MAX_CATCHUP     equ 30                  ; max. simulation ticks per frame

; Scancodes (set 1)
SC_ESC          equ 01h
SC_P            equ 19h
SC_S            equ 1Fh
SC_F            equ 21h
SC_LSHIFT       equ 2Ah
SC_RSHIFT       equ 36h
SC_HOME         equ 47h                 ; numpad 7: up-left
SC_UP           equ 48h
SC_PGUP         equ 49h                 ; numpad 9: up-right
SC_LEFT         equ 4Bh
SC_RIGHT        equ 4Dh
SC_END          equ 4Fh                 ; numpad 1: down-left
SC_DOWN         equ 50h
SC_PGDN         equ 51h                 ; numpad 3: down-right

; Rasterbar colours (3D9h selects the foreground colour in 640x200 mode)
RB_IDLE         equ 0Fh                 ; white
RB_CACHE        equ 0Ah                 ; light green
RB_BLIT         equ 0Ch                 ; light red
RB_HUD          equ 0Eh                 ; yellow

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

; Set the rasterbar colour if profiling is enabled (clobbers AL, DX)
%macro RASTER 1
        cmp  byte [raster_on], 0
        je   %%skip
        mov  dx, 3D9h
        mov  al, %1
        out  dx, al
%%skip:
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

        call parse_cmdline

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

        mov  word [tgt_x], START_X
        mov  word [tgt_y], START_Y
        mov  byte [vsync_shown], 0FFh  ; force first HUD draw
        mov  byte [modes_dirty], 1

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

        RASTER RB_CACHE
        call read_timer
        mov  [t0_tick], ax
        mov  [t0_count], bx
        call update_cache
        call marker_xor
        call elapsed_tenths
        cmp  ax, [cache_peak]
        jbe  .nopeak
        mov  [cache_peak], ax
.nopeak:
        RASTER RB_IDLE

        call wait_vsync

        RASTER RB_BLIT
        call read_timer
        mov  [t0_tick], ax
        mov  [t0_count], bx
        call blit_viewport
        call elapsed_tenths
        mov  [blit_time], ax
        RASTER RB_IDLE

        call marker_xor                 ; remove marker from the cache

        RASTER RB_HUD
        call update_hud
        RASTER RB_IDLE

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
;  Command line: /SNAP (default) or /SMOOTH, case-insensitive, also -
; =============================================================================
parse_cmdline:
        mov  byte [snap_mode], 1        ; default: snap camera (STN-friendly)
        mov  si, 81h
        mov  cl, [80h]
        xor  ch, ch
.next:  jcxz .done
        lodsb
        dec  cx
        cmp  al, '/'
        je   .opt
        cmp  al, '-'
        jne  .next
.opt:   mov  di, options
.try:   mov  bl, [di]                   ; option length, 0 = end of table
        test bl, bl
        jz   .next
        xor  bh, bh
        cmp  cx, bx
        jb   .skip
        push si
        push di
        inc  di
.cmp:   lodsb
        and  al, 0DFh                   ; upper case
        cmp  al, [di]
        jne  .nomatch
        inc  di
        dec  bx
        jnz  .cmp
        mov  al, [di]
        mov  [snap_mode], al
.nomatch:
        pop  di
        pop  si
.skip:  mov  bl, [di]                   ; next entry: length + text + value
        xor  bh, bh
        add  di, bx
        add  di, 2
        jmp  .try
.done:  ret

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
;  Input & camera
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
        TOGGLE SC_S, snap_mode
        TOGGLE SC_F, cap_off
        mov  bl, [raster_on]
        TOGGLE SC_P, raster_on
        cmp  bl, [raster_on]
        je   .r
        mov  dx, 3D9h                   ; back to the normal colour
        mov  al, RB_IDLE
        out  dx, al
.r:     ret

; AL = 1 if any of the three keys is down
%macro ANYKEY 3
        mov  al, [key_state + %1]
        or   al, [key_state + %2]
        or   al, [key_state + %3]
        and  al, 1
%endmacro

; Move the camera target by the elapsed 120 Hz ticks
simulate:
        mov  ax, [tick_lo]
        mov  cx, ax
        sub  cx, [sim_tick]
        mov  [sim_tick], ax
        cmp  cx, MAX_CATCHUP
        jbe  .n
        mov  cx, MAX_CATCHUP
.n:     mov  al, [key_state + SC_LSHIFT]
        or   al, [key_state + SC_RSHIFT]
        jz   .slow
        shl  cx, 1
.slow:  test cx, cx                     ; (8086: no near Jcc)
        jnz  .move
        ret
.move:
        ANYKEY SC_RIGHT, SC_PGUP, SC_PGDN
        mov  bl, al
        ANYKEY SC_LEFT, SC_HOME, SC_END
        sub  bl, al                     ; BL = -1 / 0 / +1
        ANYKEY SC_DOWN, SC_END, SC_PGDN
        mov  bh, al
        ANYKEY SC_UP, SC_HOME, SC_PGUP
        sub  bh, al                     ; BH = -1 / 0 / +1

.step:  test bl, bl
        jz   .y
        js   .left
        add  word [tgt_xf], SPD_X_FRAC
        adc  word [tgt_x], SPD_X_INT
        jmp  .y
.left:  sub  word [tgt_xf], SPD_X_FRAC
        sbb  word [tgt_x], SPD_X_INT
.y:     test bh, bh
        jz   .next
        js   .up
        add  word [tgt_yf], SPD_Y_FRAC
        adc  word [tgt_y], SPD_Y_INT
        jmp  .next
.up:    sub  word [tgt_yf], SPD_Y_FRAC
        sbb  word [tgt_y], SPD_Y_INT
.next:  loop .step

        ; clamp to the world (target never gets near 0, so unsigned is fine)
        mov  ax, [tgt_x]
        cmp  ax, TGT_MIN_X
        jae  .x1
        mov  ax, TGT_MIN_X
        mov  word [tgt_xf], 0
.x1:    cmp  ax, TGT_MAX_X
        jbe  .x2
        mov  ax, TGT_MAX_X
        mov  word [tgt_xf], 0
.x2:    mov  [tgt_x], ax
        mov  ax, [tgt_y]
        cmp  ax, TGT_MIN_Y
        jae  .y1
        mov  ax, TGT_MIN_Y
        mov  word [tgt_yf], 0
.y1:    cmp  ax, TGT_MAX_Y
        jbe  .y2
        mov  ax, TGT_MAX_Y
        mov  word [tgt_yf], 0
.y2:    mov  [tgt_y], ax
.done:  ret

; Camera (viewport top-left) from target. Smooth: follow every frame.
; Snap: keep still until the target leaves the inner zone, then recentre.
update_camera:
        cmp  byte [snap_mode], 0
        je   .cx
        mov  ax, [tgt_x]
        sub  ax, [cam_x]
        cmp  ax, SNAP_MARGIN_X
        jl   .cx
        cmp  ax, VP_W - SNAP_MARGIN_X
        jle  .y
.cx:    mov  ax, [tgt_x]
        sub  ax, VP_W / 2
        and  ax, 0FFF8h                 ; byte-aligned scrolling
        cmp  ax, CAM_MAX_X              ; (tgt >= VP_W/2, never negative)
        jbe  .sx
        mov  ax, CAM_MAX_X
.sx:    mov  [cam_x], ax
.y:     cmp  byte [snap_mode], 0
        je   .cy
        mov  ax, [tgt_y]
        sub  ax, [cam_y]
        cmp  ax, SNAP_MARGIN_Y
        jl   .cy
        cmp  ax, VP_H - SNAP_MARGIN_Y
        jle  .done
.cy:    mov  ax, [tgt_y]
        sub  ax, VP_H / 2
        cmp  ax, CAM_MAX_Y
        jbe  .sy
        mov  ax, CAM_MAX_Y
.sy:    mov  [cam_y], ax
.done:  ret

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

; Copy base tile of world tile (CX = tx, DX = ty) to ES:DI.
; Coordinates outside the map wrap around (never visible).
; Preserves CX, DX, BP; clobbers AX, BX, SI, DI.
draw_tile:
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
        mov  al, [metatiles + bx]       ; base tile index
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

; XOR a 16x8 crosshair at the camera target into the cache (snap mode only).
; Calling it twice restores the cache.
marker_xor:
        cmp  byte [snap_mode], 0
        jne  .go
        ret
.go:    mov  es, [cache_seg]
        mov  ax, [tgt_x]
        sub  ax, 8
        mov  bl, al
        and  bl, 7
        mov  [mk_shift], bl
        mov  cl, 3
        shr  ax, cl
        mov  cl, CACHE_PITCH
        div  cl                         ; AH = byte column in the ring
        mov  al, ah
        xor  ah, ah
        mov  [mk_col], ax
        inc  ax
        cmp  ax, CACHE_PITCH
        jb   .c1
        xor  ax, ax
.c1:    mov  [mk_col + 2], ax
        inc  ax
        cmp  ax, CACHE_PITCH
        jb   .c2
        xor  ax, ax
.c2:    mov  [mk_col + 4], ax
        mov  ax, [tgt_y]
        sub  ax, 4
        mov  cl, CACHE_LINES
        div  cl                         ; AH = line in the ring
        mov  al, ah
        xor  ah, ah
        mov  cx, CACHE_PITCH
        mul  cx
        mov  di, ax
        mov  si, marker_pat
        mov  bp, 8
.line:  lodsw                           ; AL = left byte, AH = right byte
        xor  dl, dl
        mov  cl, [mk_shift]
.sh:    test cl, cl
        jz   .put
        shr  al, 1                      ; 24-bit shift [AL AH DL] >> 1
        rcr  ah, 1
        rcr  dl, 1
        dec  cl
        jmp  .sh
.put:   mov  bx, [mk_col]
        xor  [es:di + bx], al
        mov  bx, [mk_col + 2]
        xor  [es:di + bx], ah
        mov  bx, [mk_col + 4]
        xor  [es:di + bx], dl
        add  di, CACHE_PITCH
        cmp  di, CACHE_BYTES
        jb   .nw
        sub  di, CACHE_BYTES
.nw:    dec  bp
        jnz  .line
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
update_hud:
        mov  ax, VRAM_SEG
        mov  es, ax

        mov  ax, [tick_lo]
        mov  si, fld_ticks
        call print_field
        mov  ax, [cam_x]
        mov  si, fld_cam_x
        call print_field
        mov  ax, [cam_y]
        mov  si, fld_cam_y
        call print_field
        mov  ax, [frame_ticks]
        mov  si, fld_frame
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
.vs1:   mov  dx, AT(11, HUD_VAL)
        call print_at

.modes: cmp  byte [modes_dirty], 0
        je   .done
        mov  byte [modes_dirty], 0
        mov  dx, AT(13, HUD_VAL)
        mov  si, str_smooth
        cmp  byte [snap_mode], 0
        je   .m1
        mov  si, str_snap
.m1:    call print_at
        mov  dx, AT(14, HUD_VAL)
        mov  si, str_cap
        cmp  byte [cap_off], 0
        je   .m2
        mov  si, str_off
.m2:    call print_at
        mov  dx, AT(15, HUD_VAL)
        mov  si, str_off
        cmp  byte [raster_on], 0
        je   .m3
        mov  si, str_on
.m3:    call print_at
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

; Crosshair 16x8 (left byte, right byte)
marker_pat      db 03h, 0C0h, 03h, 0C0h, 03h, 0C0h, 0FFh, 0FFh
                db 0FFh, 0FFh, 03h, 0C0h, 03h, 0C0h, 03h, 0C0h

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
fld_cam_x:      FIELD 8, HUD_VAL, 5, 0
fld_cam_y:      FIELD 9, HUD_VAL, 5, 0

; Command line options: db length, 'TEXT', snap_mode value
options         db 4, 'SNAP', 1
                db 6, 'SMOOTH', 0
                db 0
msg_mem_error   db 'TAXI: Nicht genug Speicher.', 13, 10, '$'
str_ok          db 'OK     ', 0
str_timeout     db 'TIMEOUT', 0
str_smooth      db 'weich', 0
str_snap        db 'Snap ', 0
str_cap         db '15   ', 0
str_off         db 'aus  ', 0
str_on          db 'an   ', 0

static_text:
        db 0,  HUD_COL, 'TAXI RACER', 0
        db 1,  HUD_COL, 'Scroll-Test', 0
        db 3,  HUD_COL, 'Ticks 120 Hz', 0
        db 4,  HUD_COL, 'FPS', 0
        db 5,  HUD_COL, 'Ticks/Frame', 0
        db 6,  HUD_COL, 'Blit ms', 0
        db 7,  HUD_COL, 'Cache max', 0
        db 8,  HUD_COL, 'Kamera X', 0
        db 9,  HUD_COL, 'Kamera Y', 0
        db 11, HUD_COL, 'VSync 3DAh', 0
        db 13, HUD_COL, 'Kamera', 0
        db 14, HUD_COL, 'FPS-Limit', 0
        db 15, HUD_COL, 'Rasterbars', 0
        db 17, HUD_COL, 'Pfeile  Kamera', 0
        db 18, HUD_COL, 'Shift   schnell', 0
        db 19, HUD_COL, 'S       Snap-Kamera', 0
        db 20, HUD_COL, 'F       FPS-Limit', 0
        db 21, HUD_COL, 'P       Rasterbars', 0
        db 22, HUD_COL, 'ESC     Ende', 0
        db 23, 2,  'Stadt 64x64 Bloecke = 8192x4096 px', 0
        db 24, 2,  'Viewport 448x176, Tile-Cache 480x192', 0
        db 0FFh

%include "city.inc"

; =============================================================================
;  BSS (zeroed at startup; not part of the .COM file)
; =============================================================================
        ALIGN 2
code_end:
        ABSOLUTE code_end
bss_start:
cache_seg       resw 1
tgt_x           resw 1                  ; camera target, world px
tgt_xf          resw 1                  ;   fraction
tgt_y           resw 1
tgt_yf          resw 1
cam_x           resw 1                  ; viewport top-left, world px
cam_y           resw 1
want_tx         resw 1
want_ty         resw 1
cache_tx0       resw 1                  ; world tile at the cache's top-left
cache_ty0       resw 1
dc_pos          resw 1
dc_count        resw 1
bl_line1        resw 1
bl_n2           resw 1
mk_col          resw 3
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
old_video_mode  resb 1
cache_valid     resb 1
snap_mode       resb 1
cap_off         resb 1
raster_on       resb 1
modes_dirty     resb 1
vsync_ok        resb 1
vsync_shown     resb 1
mk_shift        resb 1
        ALIGNB 2
stack_bottom:
                resb STACK_SIZE
stack_top:
prog_end:
