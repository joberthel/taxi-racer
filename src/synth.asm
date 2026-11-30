; SYNTH.COM - PC speaker / piezo test synthesizer (text mode, 8086).
; A 120 Hz timer ISR plays one voice on PIT channel 2. The main loop handles
; key events and only redraws when something changed. Keys are read as
; scancodes, one at a time (the device's keyboard matrix blocks combinations).
        CPU  8086
        BITS 16
        ORG  100h

PIT_DIVISOR EQU 9943            ; 120 Hz
HZ_MIN      EQU 40
HZ_MAX      EQU 10000
MARKS       EQU 16
MARK_SIZE   EQU 8               ; divisor, effect, speed, length (words)
SCAN_FROM   EQU 200
SCAN_TO     EQU 6000
SCAN_STEP   EQU 50
SCAN_TICKS  EQU 18              ; 150 ms per step
FX_COUNT    EQU 8
SPEEDS      EQU 6
LENGTHS     EQU 7
STEPS       EQU 5

start:  cld
        mov  ah, 0Fh
        int  10h
        and  al, 7Fh
        cmp  al, 7              ; keep mono text, else 80x25 text
        je   .mode
        mov  al, 3
.mode:  mov  [vmode], al
        xor  ah, ah
        int  10h
        mov  ah, 1              ; hide the cursor
        mov  cx, 2000h
        int  10h
        mov  si, screen
        call puts
        mov  dx, crit           ; DOS restores INT 24h at exit
        mov  ax, 2524h
        int  21h
        mov  ax, 3508h
        int  21h
        mov  [old08], bx
        mov  [old08 + 2], es
        mov  ax, 3509h
        int  21h
        mov  [old09], bx
        mov  [old09 + 2], es
        push cs
        pop  es
        mov  dx, isr09
        mov  ax, 2509h
        int  21h
        mov  dx, isr08
        mov  ax, 2508h
        int  21h
        mov  ax, PIT_DIVISOR
        call set_pit0
        mov  ax, 2400
        call set_hz

main:   cmp  byte [quit], 0
        jne  leave_
        call get_key
        jc   .keys
        call auto
        cmp  byte [dirty], 0
        je   .idle
        mov  byte [dirty], 0
        call draw
        jmp  main
.idle:  hlt
        jmp  main
.keys:  call on_key
        jmp  main

leave_: cli
        mov  byte [playing], 0
        in   al, 61h
        and  al, 0FCh
        out  61h, al
        mov  al, 0B6h           ; channel 2 back to the BIOS beep
        out  43h, al
        mov  al, 33h
        out  42h, al
        mov  al, 5
        out  42h, al
        sti
        xor  ax, ax
        call set_pit0
        push ds
        lds  dx, [old08]
        mov  ax, 2508h
        int  21h
        pop  ds
        push ds
        lds  dx, [old09]
        mov  ax, 2509h
        int  21h
        pop  ds
        mov  al, [vmode]
        xor  ah, ah
        int  10h
        mov  ax, 4C00h
        int  21h

set_pit0:
        pushf
        cli
        push ax
        mov  al, 36h
        out  43h, al
        pop  ax
        out  40h, al
        mov  al, ah
        out  40h, al
        popf
        ret

; ---- interrupts ---------------------------------------------------------
crit:   mov  al, 3              ; critical error -> fail the DOS call
        iret

isr08:  push ax
        push bx
        push dx
        push ds
        push cs
        pop  ds
        inc  word [ticks]
        call engine
        add  word [accum], PIT_DIVISOR
        pop  ds
        pop  dx
        pop  bx
        jc   .bios              ; POP keeps the carry of ADD
        mov  al, 20h
        out  20h, al
        pop  ax
        iret
.bios:  pop  ax
        jmp  far [cs:old08]

isr09:  push ax
        push bx
        push ds
        push cs
        pop  ds
        in   al, 60h
        mov  bx, [q_in]
        mov  [queue + bx], al
        inc  bx
        and  bx, 31
        cmp  bx, [q_out]        ; full: drop the event
        je   .ack
        mov  [q_in], bx
.ack:   in   al, 61h            ; the speaker bits may not read back
        and  al, 0FCh
        cmp  word [cur_div], 0
        je   .silent
        or   al, 3
.silent:
        mov  ah, al
        or   al, 80h
        out  61h, al
        mov  al, ah
        out  61h, al
        mov  al, 20h
        out  20h, al
        pop  ds
        pop  bx
        pop  ax
        iret

; One 120 Hz tick of the voice. Clobbers AX, BX, DX.
engine: cmp  byte [playing], 0
        je   .mute
        cmp  word [left], 0     ; 0 = endless
        je   .run
        dec  word [left]
        jnz  .run
        mov  byte [playing], 0
        mov  byte [dirty], 1
.mute:  xor  ax, ax
        jmp  out_div
.run:   dec  word [fx_wait]
        jnz  .same
        mov  bx, [speed]
        shl  bx, 1
        mov  ax, [speed_tab + bx]
        mov  [fx_wait], ax
        inc  word [phase]
        mov  bx, [fx]
        shl  bx, 1
        call [fx_tab + bx]
        mov  [fx_div], ax
.same:  mov  ax, [fx_div]
; AX = divisor to sound now, 0 = silence
out_div:
        cmp  ax, [cur_div]
        je   .gate
        mov  [cur_div], ax
        test ax, ax
        jz   .off
        push ax
        mov  al, 0B6h
        out  43h, al
        pop  ax
        out  42h, al
        mov  al, ah
        out  42h, al
.gate:  test ax, ax
        mov  ax, 3              ; MOV keeps the flags
        jz   .none
        in   al, 61h            ; re-assert the speaker every tick
        or   al, 3
        out  61h, al
.none:  ret
.off:   in   al, 61h
        and  al, 0FCh
        out  61h, al
        ret

; Effects: return AX = divisor (may read/modify fx_div, phase)
fx_flat:
        mov  ax, [div_]
        ret
fx_vib: mov  ax, [div_]
        mov  dx, ax
        shr  dx, 1
        shr  dx, 1
        shr  dx, 1
        shr  dx, 1
        shr  dx, 1              ; +-3 %
        mov  bx, [phase]
        test bl, 1
        jz   .r
        test bl, 2
        jz   .up
        add  ax, dx
        ret
.up:    sub  ax, dx
.r:     ret
fx_pulse:
        mov  ax, [div_]
        test byte [phase], 1
        jnz  .r
        xor  ax, ax
.r:     ret
fx_two: mov  ax, [div_]
        test byte [phase], 1
        jnz  .r
        mov  dx, ax
        shr  dx, 1
        shr  dx, 1
        sub  ax, dx             ; a fourth up
.r:     ret
fx_arp: mov  bx, [phase]        ; major chord: 1, 4/5, 2/3, 1/2
        and  bx, 3
        shl  bx, 1
        mov  ax, [div_]
        mul  word [arp_tab + bx]
        mov  ax, dx
        test bx, bx
        jnz  .r
        mov  ax, [div_]
.r:     ret
fx_up:  mov  ax, [fx_div]
        mov  dx, ax
        shr  dx, 1
        shr  dx, 1
        shr  dx, 1
        shr  dx, 1
        sub  ax, dx
        mov  dx, [div_]
        shr  dx, 1
        cmp  ax, dx
        jae  .r                 ; one octave, then again
        mov  ax, [div_]
.r:     ret
fx_down:
        mov  ax, [fx_div]
        mov  dx, ax
        shr  dx, 1
        shr  dx, 1
        shr  dx, 1
        shr  dx, 1
        add  ax, dx
        jc   .again
        mov  dx, [div_]
        shl  dx, 1
        cmp  ax, dx
        jbe  .r
.again: mov  ax, [div_]
.r:     ret
fx_noise:
        mov  ax, [lfsr]
        shr  ax, 1
        jnc  .n
        xor  ax, 0B400h
.n:     mov  [lfsr], ax
        mov  dx, [div_]
        mul  dx                 ; random share of the divisor
        mov  ax, [div_]
        shr  ax, 1
        add  ax, dx             ; 0.5 .. 1.5 times
        ret

; ---- voice control --------------------------------------------------------
; Starts the voice with the current settings.
play:   pushf
        cli
        mov  ax, [div_]
        mov  [fx_div], ax
        mov  word [fx_wait], 1
        mov  word [phase], 0
        mov  bx, [len]
        shl  bx, 1
        mov  ax, [len_tab + bx]
        test ax, ax
        jz   .set
        inc  ax                 ; the engine decrements before it plays
.set:   mov  [left], ax
        mov  byte [playing], 1
        mov  byte [dirty], 1
        popf
        ret

stop:   mov  byte [playing], 0
        mov  byte [dirty], 1
        ret

; AX = Hz (clamped) -> hz, div_
set_hz: cmp  ax, HZ_MIN
        jge  .a
        mov  ax, HZ_MIN
.a:     cmp  ax, HZ_MAX
        jle  .b
        mov  ax, HZ_MAX
.b:     mov  [hz], ax
        call hz_div
; AX = divisor -> div_
set_div:
        pushf
        cli
        mov  [div_], ax
        cmp  word [fx], 0       ; a plain tone follows at once
        jne  .r
        mov  [fx_div], ax
.r:     mov  byte [dirty], 1
        popf
        ret

; AX = Hz <-> divisor (1193182 / AX, rounded)
hz_div: mov  bx, ax
        shr  ax, 1
        add  ax, 34DEh
        mov  dx, 12h
        adc  dx, 0
        div  bx
        ret

; ---- automatic scan and list playback -------------------------------------
auto:   cmp  byte [mode], 0
        je   .r
        mov  ax, [ticks]
        sub  ax, [auto_t]
        cmp  ax, [auto_wait]
        jb   .r
        mov  ax, [ticks]
        mov  [auto_t], ax
        cmp  byte [mode], 1
        jne  .list
        mov  ax, [hz]
        add  ax, SCAN_STEP
        cmp  ax, SCAN_TO
        ja   .end
        call set_hz
        cmp  word [fx], 0
        jne  .again
        cmp  word [len], 0
        je   .r
.again: jmp  play
.list:  cmp  byte [gap], 0      ; alternate tone and pause
        jne  .next
        mov  byte [gap], 1
        mov  word [auto_wait], 24
        jmp  stop
.next:  mov  byte [gap], 0
        mov  ax, [list_i]
        cmp  ax, [n_marks]
        jae  .end
        inc  word [list_i]
        call load_mark
        mov  word [auto_wait], 96
        jmp  play
.end:   mov  byte [mode], 0
        jmp  stop
.r:     ret

; AX = index -> SI = mark
mark_si:
        mov  si, ax
        shl  si, 1
        shl  si, 1
        shl  si, 1
        add  si, marks
        ret
load_mark:
        call mark_si
        mov  ax, [si + 2]
        mov  [fx], ax
        mov  ax, [si + 4]
        mov  [speed], ax
        mov  ax, [si + 6]
        mov  [len], ax
        mov  ax, [si]
        push ax
        call hz_div
        mov  [hz], ax
        pop  ax
        jmp  set_div

; ---- keyboard ---------------------------------------------------------------
; CF = 1: AL = scancode event
get_key:
        mov  bx, [q_out]
        cmp  bx, [q_in]
        je   .none
        mov  al, [queue + bx]
        inc  bx
        and  bx, 31
        mov  [q_out], bx
        stc
        ret
.none:  clc
        ret

on_key: mov  ah, al
        and  ah, 7Fh
        cmp  al, 0E0h
        jae  .r                 ; prefix bytes
        test al, 80h
        jz   .make
        cmp  ah, [last]
        jne  .up
        mov  byte [last], 0
.up:    cmp  ah, [held]         ; piano key released
        jne  .r
        mov  byte [held], 0
        cmp  word [len], 0
        jne  .r
        jmp  stop
.make:  mov  ah, [last]         ; ignore typematic repeats, except of
        mov  [last], al         ; the arrow keys
        cmp  al, ah
        jne  .new
        cmp  al, 48h
        jb   .r
        cmp  al, 50h
        ja   .r
.new:   mov  si, piano
.find:  mov  bl, [si]
        test bl, bl
        jz   .cmd
        inc  si
        cmp  al, bl
        jne  .find
        cmp  al, [held]         ; typematic repeat
        je   .r
        mov  [held], al
        mov  byte [mode], 0
        sub  si, piano + 1      ; 0..24 semitones
        mov  ax, si
        mov  bl, 12
        div  bl                 ; AL = octave, AH = note
        mov  cl, al
        add  cl, [octave]
        mov  bl, ah
        xor  bh, bh
        shl  bx, 1
        mov  ax, [notes + bx]   ; divisors of octave 1
        dec  cl
        shr  ax, cl
        adc  ax, 0
        push ax
        call hz_div
        mov  [hz], ax
        pop  ax
        call set_div
        jmp  play
.cmd:   mov  si, commands
.next:  cmp  byte [si], 0
        je   .r
        cmp  al, [si]
        je   .hit
        add  si, 3
        jmp  .next
.hit:   mov  byte [dirty], 1
        jmp  [si + 1]
.r:     ret

k_esc:  mov  byte [quit], 1
        ret
k_left: call step_hz
        neg  ax
        jmp  k_add
k_right:
        call step_hz
k_add:  mov  byte [mode], 0
        add  ax, [hz]
        jmp  set_hz
step_hz:
        mov  bx, [step]
        shl  bx, 1
        mov  ax, [step_tab + bx]
        ret
k_up:   cmp  word [step], STEPS - 1
        jae  k_ret
        inc  word [step]
k_ret:  ret
k_down: cmp  word [step], 0
        je   k_ret
        dec  word [step]
        ret
k_space:
        cmp  byte [mode], 0
        jne  .stop
        cmp  byte [playing], 0
        jne  .stop
        jmp  play
.stop:  mov  byte [mode], 0
        jmp  stop
k_octdn:
        cmp  byte [octave], 2
        jbe  k_ret
        dec  byte [octave]
        ret
k_octup:
        cmp  byte [octave], 7
        jae  k_ret
        inc  byte [octave]
        ret
k_fx:   mov  ax, [fx]
        inc  ax
        cmp  ax, FX_COUNT
        jb   .s
        xor  ax, ax
.s:     mov  [fx], ax
k_restart:                      ; hear the change if a tone is on
        cmp  byte [playing], 0
        je   k_ret
        jmp  play
k_speed:
        mov  ax, [speed]
        inc  ax
        cmp  ax, SPEEDS
        jb   .s
        xor  ax, ax
.s:     mov  [speed], ax
        ret
k_len:  mov  ax, [len]
        inc  ax
        cmp  ax, LENGTHS
        jb   .s
        xor  ax, ax
.s:     mov  [len], ax
        jmp  k_restart
k_scan: mov  ax, SCAN_FROM
        call set_hz
        mov  word [auto_wait], SCAN_TICKS
        mov  ax, [ticks]
        mov  [auto_t], ax
        mov  byte [mode], 1
        jmp  play
k_list: cmp  word [n_marks], 0
        je   k_ret2
        mov  word [list_i], 0
        mov  byte [gap], 1
        mov  word [auto_wait], 0
        mov  byte [mode], 2
k_ret2: ret
k_mark: mov  ax, [n_marks]
        cmp  ax, MARKS
        jae  k_ret2
        call mark_si
        mov  ax, [div_]
        mov  [si], ax
        mov  ax, [fx]
        mov  [si + 2], ax
        mov  ax, [speed]
        mov  [si + 4], ax
        mov  ax, [len]
        mov  [si + 6], ax
        inc  word [n_marks]
        ret
k_undo: cmp  word [n_marks], 0
        je   k_ret2
        dec  word [n_marks]
        ret

; F9: list -> TONES.TXT in the current directory
k_save: mov  byte [mode], 0
        call stop
        mov  word [msg], m_err
        mov  ah, 3Ch
        xor  cx, cx
        mov  dx, fname
        int  21h
        jc   .r
        mov  [file], ax
        mov  byte [io_err], 0
        mov  byte [to_file], 1
        xor  ax, ax
.line:  cmp  ax, [n_marks]
        jae  .done
        push ax
        call put_mark
        mov  si, crlf
        call puts
        pop  ax
        inc  ax
        jmp  .line
.done:  mov  byte [to_file], 0
        mov  ah, 3Eh
        mov  bx, [file]
        int  21h
        jc   .r
        cmp  byte [io_err], 0
        jne  .r
        mov  word [msg], m_ok
.r:     mov  byte [dirty], 1
        ret

; ---- output -----------------------------------------------------------------
; AL = character -> screen or file (all other registers kept)
putc:   push ax
        push bx
        push cx
        push dx
        cmp  byte [to_file], 0
        jne  .file
        mov  ah, 0Eh
        mov  bx, 7
        push si
        push di
        push bp
        int  10h
        pop  bp
        pop  di
        pop  si
        jmp  .r
.file:  mov  [char], al
        mov  ah, 40h
        mov  bx, [file]
        mov  cx, 1
        mov  dx, char
        int  21h
        jc   .err
        cmp  ax, 1
        je   .r
.err:   mov  byte [io_err], 1
.r:     pop  dx
        pop  cx
        pop  bx
        pop  ax
        ret

puts:   lodsb
        test al, al
        jz   .r
        call putc
        jmp  puts
.r:     ret

; AX = number, right-aligned in 5 columns
putn:   mov  bx, 10
        mov  cx, 5
        mov  di, num + 5
.d:     xor  dx, dx
        div  bx
        dec  di
        add  dl, '0'
        mov  [di], dl
        test ax, ax
        jnz  .n
        dec  cx
        jz   .out
.pad:   dec  di
        mov  byte [di], ' '
        loop .pad
        jmp  .out
.n:     loop .d
.out:   mov  si, num
        jmp  puts

; DH = row, DL = column
goto_xy:
        push ax
        mov  ah, 2
        xor  bh, bh
        int  10h
        pop  ax
        ret

; BX = index, SI = table of string pointers
put_name:
        shl  bx, 1
        mov  si, [si + bx]
        jmp  puts

; AX = mark index
put_mark:
        push ax
        inc  ax
        call putn
        mov  si, s_dot
        call puts
        pop  ax
        call mark_si
        push si
        mov  ax, [si]
        call hz_div
        call putn
        pop  si
        push si
        push si
        mov  si, s_hz
        call puts
        pop  si
        mov  bx, [si + 2]
        mov  si, fx_names
        call put_name
        pop  si
        push si
        mov  bx, [si + 6]
        mov  si, len_names
        call put_name
        mov  si, s_sp
        call puts
        pop  si
        mov  ax, [si + 4]
        inc  ax
        add  al, '0'
        jmp  putc

draw:   mov  dx, 0210h
        call goto_xy
        mov  ax, [hz]
        call putn
        mov  dx, 0229h
        call goto_xy
        mov  ax, [div_]
        call putn
        mov  dx, 023Ch
        call goto_xy
        mov  bl, [playing]
        xor  bh, bh
        mov  si, on_names
        call put_name
        mov  dx, 0310h
        call goto_xy
        call step_hz
        call putn
        mov  dx, 0329h
        call goto_xy
        mov  al, [octave]
        xor  ah, ah
        call putn
        mov  dx, 033Ch
        call goto_xy
        mov  bl, [mode]
        xor  bh, bh
        mov  si, mode_names
        call put_name
        mov  dx, 0410h
        call goto_xy
        mov  bx, [fx]
        mov  si, fx_names
        call put_name
        mov  dx, 0429h
        call goto_xy
        mov  ax, [speed]
        inc  ax
        call putn
        mov  dx, 043Ch
        call goto_xy
        mov  bx, [len]
        mov  si, len_names
        call put_name
        mov  dx, 0608h          ; bar: 1 column = 100 Hz, up to 6 kHz
        call goto_xy
        mov  ax, [hz]
        xor  dx, dx
        mov  bx, 100
        div  bx
        mov  bx, ax
        mov  cx, 60
.bar:   mov  al, 0DBh
        test bx, bx
        jz   .empty
        dec  bx
        jmp  .cell
.empty: mov  al, 0FAh
.cell:  call putc
        loop .bar
        mov  dx, 1702h
        call goto_xy
        mov  si, [msg]
        call puts
        mov  word [msg], m_none
        mov  ax, [n_marks]      ; the list only when it changed
        cmp  ax, [drawn]
        je   .r
        mov  [drawn], ax
        xor  ax, ax
.row:   mov  dh, al
        and  dh, 7
        add  dh, 15
        mov  dl, 1
        cmp  al, 8
        jb   .col
        mov  dl, 40
.col:   call goto_xy
        push ax
        cmp  ax, [n_marks]
        jae  .blank
        call put_mark
        jmp  .nextm
.blank: mov  si, m_none
        call puts
.nextm: pop  ax
        inc  ax
        cmp  ax, MARKS
        jb   .row
.r:     ret

; ---- data ---------------------------------------------------------------------
        ALIGN 2
; Divisors of octave 1 (C1 = 32.70 Hz), higher octaves by shifting
notes   dw 36485,34437,32505,30680,28958,27333,25799,24351,22984,21694,20477,19327
arp_tab dw 0, 52429, 43691, 32768
speed_tab dw 1, 2, 4, 8, 16, 32
len_tab dw 0, 3, 6, 12, 24, 48, 96
step_tab dw 1, 10, 50, 100, 500
fx_tab  dw fx_flat, fx_vib, fx_pulse, fx_two, fx_arp, fx_up, fx_down, fx_noise
fx_names dw n0, n1, n2, n3, n4, n5, n6, n7
len_names dw l0, l1, l2, l3, l4, l5, l6
on_names dw o0, o1
mode_names dw a0, a1, a2
n0 db 'Dauerton    ',0
n1 db 'Vibrato     ',0
n2 db 'Impulse     ',0
n3 db 'Zweiton     ',0
n4 db 'Arpeggio    ',0
n5 db 'Sweep hoch  ',0
n6 db 'Sweep runter',0
n7 db 'Rauschen    ',0
l0 db ' halten',0
l1 db '  25 ms',0
l2 db '  50 ms',0
l3 db ' 100 ms',0
l4 db ' 200 ms',0
l5 db ' 400 ms',0
l6 db ' 800 ms',0
o0 db 'aus',0
o1 db 'AN ',0
a0 db 'manuell',0
a1 db 'Scan   ',0
a2 db 'Liste  ',0
s_dot db '. ',0
s_hz db ' Hz ',0
s_sp db ' T',0
crlf db 13,10,0
m_ok db 'Liste in TONES.TXT gespeichert.       ',0
m_err db 'Fehler beim Speichern!                ',0
m_none times 38 db ' '
        db 0
fname db 'TONES.TXT',0
; Scancodes: Y S X D C V G B H N J M , then Q 2 W 3 E R 5 T 6 Z 7 U I (QWERTZ)
piano db 2Ch,1Fh,2Dh,20h,2Eh,2Fh,22h,30h,23h,31h,24h,32h
      db 10h,03h,11h,04h,12h,13h,06h,14h,07h,15h,08h,16h,17h,0
%macro CMD 2
        db %1
        dw %2
%endmacro
commands:
        CMD 01h, k_esc
        CMD 4Bh, k_left
        CMD 4Dh, k_right
        CMD 48h, k_up
        CMD 50h, k_down
        CMD 39h, k_space
        CMD 3Bh, k_octdn
        CMD 3Ch, k_octup
        CMD 3Dh, k_fx
        CMD 3Eh, k_speed
        CMD 3Fh, k_len
        CMD 41h, k_scan
        CMD 42h, k_list
        CMD 43h, k_save
        CMD 1Ch, k_mark
        CMD 0Eh, k_undo
        db 0
screen: db '  PIEZO-SYNTH',13,10,13,10
        db '  Frequenz                Hz  Teiler               Ton',13,10
        db '  Schritt                 Hz  Oktave               Modus',13,10
        db '  Effekt                      Tempo (1-6)          L',84h,'nge',13,10,13,10
        db 13,10
        db '        0         1         2         3         4         5         6 kHz',13,10,13,10
        db '  Klavier  oben:   2 3   5 6 7       unten:   S D   G H J',13,10
        db '                  Q W E R T Z U I            Y X C V B N M',13,10
        db '  Links/Rechts Frequenz  Hoch/Runter Schritt  Leertaste Ton an/aus  ESC Ende',13,10
        db '  F1/F2 Oktave  F3 Effekt  F4 Tempo  F5 L',84h,'nge  F7 Scan  F8 Liste abspielen',13,10
        db '  Enter Ton merken  R',81h,'cktaste letzten l',94h,'schen  F9 Liste speichern',13,10
        db '  Gemerkte T',94h,'ne:',0
        ALIGN 2
msg     dw m_none
octave  db 4
vmode   db 3
quit    db 0
dirty   db 1
playing db 0
held    db 0
last    db 0                    ; last scancode pressed
mode    db 0                    ; 0 manual, 1 scan, 2 list
gap     db 0
to_file db 0
io_err  db 0
char    db 0
num     db '     ',0
        ALIGN 2
hz      dw 0
div_    dw 0
fx_div  dw 0
cur_div dw 0
fx      dw 0
speed   dw 2
len     dw 0
step    dw 3
left    dw 0
fx_wait dw 1
phase   dw 0
lfsr    dw 0ACE1h
ticks   dw 0
accum   dw 0
auto_t  dw 0
auto_wait dw 0
list_i  dw 0
n_marks dw 0
drawn   dw 0
file    dw 0
q_in    dw 0
q_out   dw 0
old08   dd 0
old09   dd 0
queue   times 32 db 0
marks   times MARKS * MARK_SIZE db 0
