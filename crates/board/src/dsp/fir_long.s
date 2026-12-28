// ENGMODEL-OWNER-UNIT: FU-BOARD
// What stands in the output of a FIR run of more than 1024 taps before its end, and how long it takes
// (2048 taps, 32 outputs). The result: the first output as it is seen first, as it is at the end, and the
// cycles from the start to each of the two. No pin is driven.
    .section .text;
    .global _start;
_start:
    M5 = 0;
    M6 = 1;
    L4 = 0;
    L5 = 0;
    I4 = _coef;
    R0 = 0x3F800000;                    // 1.0 everywhere: 1024.0 after one pass, 2048.0 after both
    LCNTR = 4127, DO _ones UNTIL LCE;
_ones:
    DM(I4, M6) = R0;
    R8 = EMUCLK;
// in question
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
// up to here
_first:
    R1 = DM(_out);
    R1 = PASS R1;
    IF EQ JUMP _first;
    R2 = EMUCLK;
    DM(_result) = R1;
    R2 = R2 - R8;
    DM(_result + 2) = R2;
    R3 = 0x60;                          // FIRDMASTAT: window done, all channels done
_wait:
    R1 = DM(0x5001);
    R1 = R1 AND R3;
    IF EQ JUMP _wait;
    R2 = EMUCLK;
    R2 = R2 - R8;
    DM(_result + 3) = R2;
    R1 = DM(_out);
    DM(_result + 1) = R1;
_halt:
    IDLE;
    JUMP _halt;
    .section .data;
    .global _result;
_result:
    .space 4;
_list:
    .word 0, 2048, 1, _coef, _out, 32, 1, _out, _in, 2079, 1, _in, 0x807FF;
_tcb:
    .space 13;
_coef:
    .space 2048;
_in:
    .space 2079;
_out:
    .space 32;
