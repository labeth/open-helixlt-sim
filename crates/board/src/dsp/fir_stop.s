// ENGMODEL-OWNER-UNIT: FU-BOARD
// What a run of the FIR unit leaves behind that is stopped before its end (64 taps, 512 outputs).
// Nine runs, stopped later and later, the last one after its end. Of each: how many outputs came, and by
// how much the unit moved the input and the output index in its list. No pin is driven.
    .section .text;
    .global _start;
_start:
    M5 = 0;
    M6 = 1;
    L1 = 0;
    L4 = 0;
    L5 = 0;
    I4 = _coef;
    R0 = 0x3F800000;                    // 1.0 everywhere, so each output is 64.0
    LCNTR = 1151, DO _ones UNTIL LCE;
_ones:
    DM(I4, M6) = R0;
    I1 = _result;
    R8 = 100;
    LCNTR = 9, DO _all UNTIL LCE;
    I4 = _out;
    R0 = 0;
    LCNTR = 512, DO _clear UNTIL LCE;
_clear:
    DM(I4, M6) = R0;
    // the list as it is loaded, for the unit changes it
    I4 = _list;
    I5 = _tcb;
    LCNTR = 13, DO _copy UNTIL LCE;
    R0 = DM(I4, M6);
_copy:
    DM(I5, M6) = R0;
    R0 = _tcb;
    R1 = 12;
    R0 = R0 + R1;
    R1 = 0x7FFFF;
    R0 = R0 AND R1;
    DM(0x501C) = R0;                    // CPFIR
    R0 = 0x101;                         // FIRCTL1: FIR_EN, FIR_DMAEN, one channel
    DM(0x5000) = R0;
    LCNTR = R8, DO _run UNTIL LCE;
_run:
    NOP;
// in question
    R0 = 0;
    DM(0x5000) = R0;
// up to here
    LCNTR = 30000, DO _rest UNTIL LCE;
_rest:
    NOP;
    I4 = _out;
    R1 = 0;
    R2 = 0;
    LCNTR = 512, DO _count UNTIL LCE;
    R0 = DM(I4, M6);
    R0 = PASS R0;
    IF NE R2 = R2 + 1;
_count:
    NOP;
    DM(I1, M6) = R2;
    R0 = DM(_tcb + 11);
    R1 = DM(_list + 11);
    R0 = R0 - R1;
    R3 = 0x7FFFF;
    R0 = R0 AND R3;
    DM(I1, M6) = R0;
    R0 = DM(_tcb + 7);
    R1 = DM(_list + 7);
    R0 = R0 - R1;
    R0 = R0 AND R3;
    DM(I1, M6) = R0;
    R0 = 0;
    DM(0x5000) = R0;
    R0 = DM(0x5001);                    // FIRDMASTAT: read to clear
    R1 = 2500;
_all:
    R8 = R8 + R1;
_halt:
    IDLE;
    JUMP _halt;
    .section .data;
    .global _result;
_result:
    .space 27;
_list:
    .word 0, 64, 1, _coef, _out, 1023, 1, _out, _in, 1087, 1, _in, 0x80003F;
_tcb:
    .space 13;
_coef:
    .space 64;
_in:
    .space 1087;
_out:
    .space 1023;
