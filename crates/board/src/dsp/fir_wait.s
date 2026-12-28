// ENGMODEL-OWNER-UNIT: FU-BOARD
// How long the core waits for the FIR unit's memory accesses: the cycles of 4096 loads from one memory
// block, first alone, then while the unit runs in the same block. No pin is driven.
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
    CALL _loads;
    DM(_result) = R7;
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
    CALL _loads;
    DM(_result + 1) = R7;
    JUMP _halt;
_loads:
    I4 = _coef;
    R6 = EMUCLK;
    LCNTR = 4096, DO _load UNTIL LCE;
_load:
    R0 = DM(I4, M5);
    R7 = EMUCLK;
    R7 = R7 - R6;
    RTS;
_halt:
    IDLE;
    JUMP _halt;
    .section .data;
    .global _result;
_result:
    .space 2;
_list:
    .word 0, 64, 1, _coef, _out, 1023, 1, _out, _in, 1087, 1, _in, 0xFFC03F;
_tcb:
    .space 13;
_coef:
    .space 64;
_in:
    .space 1087;
_out:
    .space 1023;
