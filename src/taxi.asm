; =============================================================================
;  TAXI RACER (DOS / NEC V30 / CGA mode 6)  --  hardware harness
; -----------------------------------------------------------------------------
;  - .COM program, NASM:  nasm -f bin -o TAXI.COM src/taxi.asm
;  - Memory: SetBlock (4Ah) to program size, back buffer via 48h
;  - CGA mode 6 (INT 10h/AX=0006h + OUT 3D8h,1Eh), 1-bit test pattern
;  - INT 08h: PIT channel 0 at 120 Hz, BIOS chaining at 18.2 Hz
;  - INT 09h: 128-byte key state array (00h/FFh), E0/E1 prefixes, XT ack
;  - ESC: clean exit (PIT, vectors, video mode, BDA keyboard state)
; =============================================================================

        CPU 8086
        BITS 16
        ORG 100h

; --- Constants ----------------------------------------------------------------
PIT_DIVISOR     equ 9943                ; 1,193,182 / 9943 = 120.00 Hz
STACK_SIZE      equ 2048
BACKBUF_BYTES   equ 16000               ; 640x200 / 8
BACKBUF_PARAS   equ (BACKBUF_BYTES + 15) / 16
VRAM_SEG        equ 0B800h
BDA_SEG         equ 0040h

SW_Y            equ 28                  ; test pattern swatches: first line
SW_H            equ 56                  ; height in lines
SW_W            equ 12                  ; width in bytes (96 px)
SW_STEP         equ 13                  ; spacing in bytes
SW_COUNT        equ 6

GRID_X          equ 4                   ; key grid: byte column (= text column)
GRID_Y          equ 112                 ; first scanline (= text row 14)
VAL_COL         equ 56                  ; text column of status values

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
        shr  bx, 1                      ; -> paragraphs (8086: no SHR r,imm)
        shr  bx, 1
        shr  bx, 1
        shr  bx, 1
        int  21h
        jc   mem_error

        ; --- Allocate back buffer segment ---
        mov  ah, 48h
        mov  bx, BACKBUF_PARAS
        int  21h
        jc   mem_error
        mov  [backbuf_seg], ax

        call build_row_lut
        call compose_testimage

        ; --- Save video mode, set CGA mode 6 ---
        mov  ah, 0Fh
        int  10h
        mov  [old_video_mode], al

        mov  ax, 0006h
        int  10h
        mov  dx, 3D8h
        mov  al, 1Eh                    ; graphics | b/w | video on | 640 px
        out  dx, al

        call blit_backbuffer
        call draw_static_text
        call draw_all_cells

        call install_handlers

        push es
        mov  ax, BDA_SEG
        mov  es, ax
        mov  ax, [es:6Ch]
        pop  es
        mov  [bios_start], ax

; =============================================================================
;  Main loop
; =============================================================================
main_loop:
        call wait_vsync
        inc  word [frame_count]
        call update_keys
        call update_status
        cmp  byte [key_state + 01h], 0  ; ESC pressed?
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

        ; free back buffer
        mov  es, [backbuf_seg]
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
        mov  [cs:last_code], al
        mov  ah, [cs:kb_e0]
        mov  [cs:last_e0], ah
        test ah, ah
        jnz  .extended

.store:
        shl  al, 1                      ; bit 7 (1 = released) into carry
        cmc
        sbb  al, al                     ; FFh = pressed, 00h = released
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
;  Graphics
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

; Linear back buffer (80 bytes/line) -> VRAM, 2 passes (even/odd)
blit_backbuffer:
        push ds
        mov  ax, VRAM_SEG
        mov  es, ax
        mov  ds, [backbuf_seg]
        xor  si, si                     ; pass 1: even scanlines
        xor  di, di
        call .pass
        mov  si, 80                     ; pass 2: odd scanlines
        mov  di, 2000h
        call .pass
        pop  ds
        ret
.pass:
        mov  dx, 100
.row:   mov  cx, 40
        rep  movsw
        add  si, 80                     ; skip source line
        dec  dx
        jnz  .row
        ret

; Draw the test pattern into the back buffer
compose_testimage:
        mov  es, [backbuf_seg]
        xor  di, di
        xor  ax, ax
        mov  cx, BACKBUF_BYTES / 2
        rep  stosw

        mov  ax, 0FFFFh                 ; 2 px separator lines
        mov  di, 19 * 80
        mov  cx, 80
        rep  stosw
        mov  di, 100 * 80
        mov  cx, 80
        rep  stosw
        mov  di, 196 * 80
        mov  cx, 80
        rep  stosw

        xor  bp, bp                     ; swatch index
.swatch:
        mov  ax, SW_STEP
        mul  bp
        add  ax, SW_Y * 80 + 1
        mov  di, ax
        mov  bx, bp
        shl  bx, 1
        mov  bx, [swatch_fn + bx]
        xor  dx, dx                     ; line within the swatch
.line:
        call bx                         ; -> AL = fill byte, AH = edge?
        push di
        mov  cx, SW_W
        rep  stosb
        pop  di
        test ah, ah
        jz   .no_edge
        mov  byte [es:di], 0C0h
        mov  byte [es:di + SW_W - 1], 03h
.no_edge:
        add  di, 80
        inc  dx
        cmp  dx, SW_H
        jb   .line
        inc  bp
        cmp  bp, SW_COUNT
        jb   .swatch
        ret

; Swatch pattern functions: DX = line -> AL = byte, AH = side edge
sw_black:
        mov  ax, 00FFh
        ret
sw_frame:
        mov  ax, 00FFh
        cmp  dx, 2
        jb   .r
        cmp  dx, SW_H - 2
        jae  .r
        mov  ax, 0100h
.r:     ret
sw_check2:                              ; coarse 2x2 grid
        mov  ax, 00CCh
        test dl, 2
        jz   .r
        mov  al, 33h
.r:     ret
sw_diag:                                ; 2 px wide diagonal, period 8
        mov  cl, dl
        and  cl, 7
        mov  ax, 00C0h
        ror  al, cl
        ret
sw_hlines:                              ; 2 px horizontal lines
        xor  ax, ax
        test dl, 2
        jz   .r
        mov  al, 0FFh
.r:     ret
sw_check1:                              ; 1x1 checkerboard (negative example)
        mov  ax, 00AAh
        test dl, 1
        jz   .r
        mov  al, 55h
.r:     ret

; Draw all 128 key cells in released state
draw_all_cells:
        mov  ax, VRAM_SEG
        mov  es, ax
        xor  bx, bx
        xor  al, al
.l:     call draw_cell
        inc  bx
        cmp  bx, 128
        jb   .l
        ret

; BX = scancode 0..127, AL = state (0 / FFh), ES = VRAM. Preserves all.
; Cell 16x8 px: column = BX & 15, row = BX >> 4.
draw_cell:
        PUSHALL
        mov  si, pat_released
        test al, al
        jz   .p
        mov  si, pat_pressed
.p:     mov  dx, bx
        and  dx, 000Fh
        shl  dx, 1
        add  dx, GRID_X                 ; DX = byte column
        and  bx, 0070h                  ; row * 8 scanlines * 2 bytes LUT
        add  bx, row_lut + GRID_Y * 2
        mov  cx, 8
.l:     mov  di, [bx]
        add  di, dx
        lodsw
        stosw
        add  bx, 2
        loop .l
        POPALL
        ret

; =============================================================================
;  Text (BIOS teletype in graphics mode)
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

; AX = value, CX = digits (1..5), leading zeros
print_dec:
        PUSHALL
        mov  di, numbuf + 5
        mov  byte [di], 0
        mov  bx, 10
.l:     xor  dx, dx
        div  bx
        add  dl, '0'
        dec  di
        mov  [di], dl
        loop .l
        mov  si, di
        call print_str
        POPALL
        ret

; AL = byte as 2 hex digits
print_hex2:
        push ax
        shr  al, 1                      ; preserves CL
        shr  al, 1
        shr  al, 1
        shr  al, 1
        call .nib
        pop  ax
        and  al, 0Fh
.nib:   add  al, '0'
        cmp  al, '9'
        jbe  .out
        add  al, 7
.out:   jmp  putc

; Table: db row, column, 'text', 0 ... db 0FFh
draw_static_text:
        mov  si, static_text
.l:     lodsw                           ; AL = row, AH = column
        cmp  al, 0FFh
        je   .d
        xchg al, ah
        mov  dx, ax
        call set_cursor
        call print_str
.skip:  lodsb                           ; skip past the null
        test al, al
        jnz  .skip
        jmp  .l
.d:
        ; column headers 0..F above the key grid
        xor  cx, cx
.col:   mov  dh, 13
        mov  dl, cl
        shl  dl, 1
        add  dl, GRID_X
        call set_cursor
        mov  al, cl
        call print_hex2.nib
        inc  cx
        cmp  cx, 16
        jb   .col
        ; row labels 0x..7x
        xor  cx, cx
.row:   mov  dh, cl
        add  dh, 14
        mov  dl, 1
        call set_cursor
        mov  al, cl
        call print_hex2.nib
        mov  al, 'x'
        call putc
        inc  cx
        cmp  cx, 8
        jb   .row
        ret

; =============================================================================
;  Status updates
; =============================================================================

; Redraw changed key cells, update the list on change
update_keys:
        mov  ax, VRAM_SEG
        mov  es, ax
        xor  bx, bx
        xor  ah, ah                     ; AH = changed flag
.l:     mov  al, [key_state + bx]
        cmp  al, [key_shadow + bx]
        je   .same
        mov  [key_shadow + bx], al
        call draw_cell
        mov  ah, 1
.same:  inc  bx
        cmp  bx, 128
        jb   .l
        test ah, ah
        jnz  .redraw_list
        ret

.redraw_list:
        mov  dx, AT(21, 47)
        call set_cursor
        xor  bx, bx
        xor  cx, cx                     ; CX = number pressed
.c:     cmp  byte [key_shadow + bx], 0
        je   .n
        inc  cx
        cmp  cx, 6
        ja   .n                         ; show at most 6 codes
        mov  al, bl
        call print_hex2
        mov  al, ' '
        call putc
.n:     inc  bx
        cmp  bx, 128
        jb   .c

        mov  bx, cx                     ; pad the rest with spaces
        cmp  bx, 6
        jbe  .pad
        mov  bx, 6
.pad:   cmp  bx, 6
        jae  .count
        mov  si, str_blank3
        call print_str
        inc  bx
        jmp  .pad
.count:
        mov  dx, AT(20, VAL_COL)
        call set_cursor
        mov  ax, cx
        mov  cx, 3
        call print_dec
        ret

; Update counters & clocks at ~15 Hz
update_status:
        mov  ax, [tick_lo]
        shr  ax, 1
        shr  ax, 1
        shr  ax, 1
        cmp  ax, [status_stamp]
        jne  .go
        ret
.go:    mov  [status_stamp], ax
        mov  cx, 5

        mov  dx, AT(14, VAL_COL)        ; Timer-Ticks 120 Hz
        call set_cursor
        mov  ax, [tick_lo]
        call print_dec

        push es                         ; BIOS ticks 18.2 Hz
        mov  ax, BDA_SEG
        mov  es, ax
        mov  ax, [es:6Ch]
        pop  es
        mov  [bios_now], ax
        mov  dx, AT(15, VAL_COL)
        call set_cursor
        call print_dec

        cli                             ; uptime per timer ISR
        mov  ax, [tick_lo]
        mov  dx, [tick_hi]
        sti
        cmp  dx, 120
        jae  .ovf
        mov  bx, 120
        div  bx
        jmp  .p_timer
.ovf:   mov  ax, 0FFFFh
.p_timer:
        mov  dx, AT(16, VAL_COL)
        call set_cursor
        call print_dec

        mov  ax, [bios_now]             ; uptime per BIOS clock
        sub  ax, [bios_start]
        mov  bx, 10
        mul  bx
        mov  bx, 182
        div  bx
        mov  dx, AT(17, VAL_COL)
        call set_cursor
        call print_dec

        mov  dx, AT(18, VAL_COL)        ; Frames
        call set_cursor
        mov  ax, [frame_count]
        call print_dec

        mov  dx, AT(19, VAL_COL)        ; VSync status
        call set_cursor
        mov  si, str_ok
        cmp  byte [vsync_ok], 0
        jne  .vs
        mov  si, str_timeout
.vs:    call print_str

        mov  dx, AT(22, VAL_COL)        ; last raw scancode
        call set_cursor
        mov  si, str_blank3
        cmp  byte [last_e0], 0
        je   .noe0
        mov  si, str_e0
.noe0:  call print_str
        mov  al, [last_code]
        call print_hex2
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

swatch_fn       dw sw_black, sw_frame, sw_check2, sw_diag, sw_hlines, sw_check1

; Cell patterns (word: low byte = left 8 pixels), 2 px outlines
pat_released    dw 0, 0FE7Fh, 0FE7Fh, 0660h, 0660h, 0FE7Fh, 0FE7Fh, 0
pat_pressed     dw 0, 0FE7Fh, 0FE7Fh, 0FE7Fh, 0FE7Fh, 0FE7Fh, 0FE7Fh, 0

kb_e0           db 0
kb_skip         db 0
last_code       db 0
last_e0         db 0
vsync_ok        db 0

msg_mem_error   db 'TAXI: Nicht genug Speicher.', 13, 10, '$'
str_ok          db 'OK     ', 0
str_timeout     db 'TIMEOUT', 0
str_blank3      db '   ', 0
str_e0          db 'E0 ', 0

static_text:
        db 0, 1,  'TAXI RACER  VS-0  HARDWARE-HARNESS', 0
        db 0, 59, 'NEC V30 / CGA MODE 6', 0
        db 1, 1,  'Kontrast-/Schraffurtest  |  Mehrfachtasten-Test  |  ESC = Beenden', 0
        db 11, 1,  'SCHWARZ', 0
        db 11, 14, 'WEISS', 0
        db 11, 27, '2x2 RASTER', 0
        db 11, 40, 'DIAGONAL', 0
        db 11, 53, 'H-LINIEN', 0
        db 11, 66, '1x1 (MATSCH)', 0
        db 14, 40, 'TIMER 120 Hz  :', 0
        db 15, 40, 'BIOS 18,2 Hz  :', 0
        db 16, 40, 'ZEIT TIMER  s :', 0
        db 17, 40, 'ZEIT BIOS   s :', 0
        db 18, 40, 'FRAMES        :', 0
        db 19, 40, 'VSYNC 3DAh    :', 0
        db 20, 40, 'TASTEN        :', 0
        db 21, 40, 'CODES:', 0
        db 22, 40, 'LETZTER CODE  :', 0
        db 23, 1,  'Scancode = Zeile*16 + Spalte', 0
        db 0FFh

; =============================================================================
;  BSS (zeroed at startup; not part of the .COM file)
; =============================================================================
        ALIGN 2
code_end:
        ABSOLUTE code_end
bss_start:
backbuf_seg     resw 1
frame_count     resw 1
status_stamp    resw 1
bios_start      resw 1
bios_now        resw 1
row_lut         resw 200                ; 400-byte row LUT
key_state       resb 128
key_shadow      resb 128
numbuf          resb 6
old_video_mode  resb 1
        ALIGNB 2
stack_bottom:
                resb STACK_SIZE
stack_top:
prog_end:
