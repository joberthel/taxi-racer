; =============================================================================
;  LZ4 raw block decoder (8086 / V30)
; -----------------------------------------------------------------------------
;  In:  DS:SI = block, CX = block length (bytes), ES:DI = output
;  Out: DI = end of the output, SI = end of the block
;  Clobbers AX, BX, CX, DX. DS and ES are preserved. CLD must be set.
;
;  A sequence: token (high nibble = literal count, low nibble = match
;  length - 4; 15 = extra bytes follow, added up until one is < 255),
;  literals, 16-bit offset back into the output, extra match length bytes.
;  The last sequence has literals only and ends the block.
;
;  Literals are copied DS:SI -> ES:DI with REP MOVSB; a match is copied
;  within the output with DS temporarily = ES (no segment override on a
;  REP string instruction: the 8086 loses it when interrupted). REP MOVSB
;  copies byte by byte, so overlapping matches (offset < length) repeat
;  their pattern exactly as LZ4 requires. The output must not cross a 64 KB
;  boundary of ES. For in-place decoding the block may lie at the end of
;  the output area (see tools/lz4pack.py, margin()).
; =============================================================================
lz4_unpack:
        mov  dx, si
        add  dx, cx                     ; DX = end of the block
        xor  ah, ah
.token: lodsb
        mov  bl, al                     ; BL = token
        mov  cl, 4
        shr  al, cl
        mov  cx, ax                     ; CX = literal count (AH = 0)
        cmp  al, 15
        je   .lext
.lit:   rep  movsb                      ; literals (CX = 0: nothing)
        cmp  si, dx
        jae  .done                      ; last sequence: literals only
        lodsw
        xchg ax, bx                     ; BX = offset, AL = token
        and  ax, 0Fh                    ; AX = match length - 4
        mov  cx, ax
        cmp  al, 15
        je   .mext
.match: add  cx, 4
        push si
        push ds
        mov  ax, es
        mov  ds, ax
        mov  si, di
        sub  si, bx                     ; source = output - offset
        rep  movsb
        pop  ds
        pop  si
        xor  ah, ah
        jmp  .token
.done:  ret

.lext:  lodsb                           ; literal count >= 15: add the extra bytes
        add  cx, ax
        cmp  al, 255
        je   .lext
        jmp  .lit
.mext:  lodsb                           ; match length >= 19
        xor  ah, ah
        add  cx, ax
        cmp  al, 255
        je   .mext
        jmp  .match
