# Readings to confirm on a chip

The simulator, the compiler, the SDK and the engine rest on the same reading of the manuals. Where a
manual is silent, or was hard to read, a false reading passes every test here, for the tests share it.
This list names such points of the DSP in the order of the harm that a false reading would do. PGR is the
SHARC Processor Programming Reference, 82-000500-01, revision 2.4; HWR the ADSP-214xx Hardware
Reference, 82-000469-01, revision 1.1. All other choices are in [open-questions.md](open-questions.md) and in
the file of that name of `open-sharc-toolchain`.

**None of the programs has run on a chip.** Each drives no pin, writes no flash, runs from internal memory
and leaves its result there. The tests run each of them with both readings (for the seeds: with a shorter
table), so it is shown that the results differ. Whether and when one runs on a unit is the owner's decision.

| | Question | Our reading | If it is false | Without relying on it | Measured by |
|---|---|---|---|---|---|
| 1 | Does an index that reaches base + length wrap? | yes: PGR 6-23 prints it | every circular buffer writes one word past its end | - | `wrap.s`: 0, 3 |
| 2 | What does a FIR run write that is stopped before its end? | nothing (HWR silent; 3-31 and 7-68 are nearest) | it writes into memory that is in use for something else | let a run finish before its memory is used again | `fir_stop.s`: 8 times 0, 0, 0, then 512, 512, 512 |
| 3 | What is CLIP of 0x80000000 by y? | -y (PGR 11-22 silent) | the most negative sample passes a limiter as it is | limit with MIN and MAX | `clip.s`: 0xFFFFFFFB |
| 4 | How long does the core wait for a word of the FIR unit in the same memory block? | one cycle for each access that meets it, at most two for a word (PGR 7-20: "two or three" cycles for the instruction) | a block of sound that is reckoned to be in time is late | keep the unit's buffers in a block that the core seldom uses; leave a reserve | `fir_wait.s`: cycles alone and beside a run |
| 5 | One instruction loads and stores the same word through DM and PM. Which access is first? | DM's: PGR 7-20 and 4-110 print the order, not what the load gets; for the ADSP-2156x it follows from the priorities on pages 7-13 and 7-14 of its manual | a load gets the new word instead of the old one, or the other way round, in a copy between places that overlap | keep the load and the store in two instructions | `dual.s`: 1099, 1100 |
| 6 | Does `Rx = Ry` between data registers carry all 40 bits? | yes (PGR 9-22 and 9-23 give no width; the swap on 2-7 has 40) | `__f40` loses its low 8 bits, and an integer may become a `float` that is one step off | 40-bit values through memory with PX | `move40.s`: 0x3F800000 |
| 7 | Does RND read all 40 bits of its operand while RND32 is set? | yes (PGR 3-37 and 11-33 leave it open) | an integer of more than 24 bits becomes a `float` that is cut, not rounded | RND with RND32 clear | `rnd.s`: 0x4B800002 |
| 8 | How long does a FIR run of more than 1024 taps take, and what stands in its output before the end? | the formula of HWR 7-50; nothing | the manual says that sums of each pass stand there (HWR 7-33, 7-45), so a changed word is not a finished one | wait for the unit's status, never for a changed output | `fir_long.s`: 0x45000000 as seen first and at the end, and the cycles to each |
| 9 | Which seeds does RECIPS give? | the middle of each interval (PGR 11-41 gives only the accuracy) | `-ffast-math` division differs in the last bits; the default division does not | default division | `recips.s`: 128 seeds |
| 10 | Where do ties of the fixed-point multiplier go? | to the even value: PGR 3-39 prints it | the last bit differs | - | `ties.s`: 0, 2 |

The programs are in `crates/sharc/tests/readings` and, with the FIR unit, in `crates/board/src/dsp`.

## Settled by the printed page

Which interrupts save MODE1, ASTATx and ASTATy on the status stack? This was not open, but our simulator had it
wrong for the ADSP-2156x, so the places are kept here:

- ADSP-2156x: every interrupt except EMUI and RSTI, also one that interrupts another. RTI and JUMP (CI) always
  give them back. SHARC+ Core Programming Reference, 82-100131-01, revision 1.5, pages 4-9, 4-29, 4-73 and
  4-74; revision 1.4 has the same text on the same pages.
- ADSP-2146x: only IRQ0 to IRQ2 and the two interrupts of the core timer. Every other handler has to save them
  itself, or with PUSH STS and POP STS. PGR 4-14, 4-15 and 4-40.

Neither manual names nested interrupts here; the rule is the same at each entry, and the stack holds fifteen.
