// ENGMODEL-OWNER-UNIT: FU-BOARD
//! Programs that ask the DSP what its manual does not say about the FIR unit. Like those of the crate
//! `sharc` (`tests/readings`) they drive no pin and leave their result in memory. Each runs with both
//! readings here, so that a run on a chip tells them apart. The sources and the open points stand in
//! docs/readings.md (PGR ch. 7).

#[path = "../../../sharc/tests/common/elf.rs"]
mod elf;

use super::tests::dsp_board;
use super::DspChip;
use sim_core::PS_PER_US;

/// `src` with the lines between its two marks changed by `other`.
// TRLC-LINKS: REQ-SIM-008
fn with(src: &str, other: impl Fn(&str) -> String) -> String {
    let (before, rest) = src.split_once("// in question\n").unwrap();
    let (lines, after) = rest.split_once("// up to here\n").unwrap();
    format!("{before}{}{after}", other(lines))
}

/// The result of `src` on a DSP whose accelerators and core wait for each other, or do not.
// TRLC-LINKS: REQ-SIM-008
fn run(src: &str, waits: bool, words: u32) -> Vec<u32> {
    let (mut b, d) = dsp_board(&[]);
    let c = b.get_mut::<DspChip>(d).unwrap();
    c.per.set_accelerator_waits(waits);
    let info = sharc::elf::load_elf(&mut c.sharc, &elf::build(src)).unwrap();
    b.run_until(3_000 * PS_PER_US);
    let c = b.get_mut::<DspChip>(d).unwrap();
    assert!(c.sharc.core.idle, "still running");
    let at = info.lookup_symbol("_result").unwrap();
    (0..words)
        .map(|k| c.sharc.read_dm32(at + k).unwrap())
        .collect()
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn a_stopped_run_drops_its_results_or_goes_on() {
    let src = include_str!("fir_stop.s");
    let stopped = run(src, true, 27);
    let (whole, cut) = ([512, 512, 512], [0, 0, 0]);
    let mut ours = [cut; 9];
    ours[8] = whole;
    assert_eq!(stopped, ours.concat());
    // the other reading: the run goes on to its end
    let on = run(&with(src, |_| String::new()), true, 27);
    assert_eq!(on, [whole; 9].concat());
}

// TRLC-LINKS: REQ-SIM-011
#[test]
fn the_core_waits_for_the_unit_in_one_block() {
    let src = include_str!("fir_wait.s");
    let with = run(src, true, 2);
    let without = run(src, false, 2);
    assert_eq!(with[0], without[0]);
    assert_eq!(without[1], without[0]);
    // a word costs two loads one cycle each, and there are more words than one in ten loads
    assert!(with[1] > with[0] + with[0] / 10, "{with:?}");
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn a_long_run_shows_the_sum_of_each_pass_or_only_the_last() {
    let src = include_str!("fir_long.s");
    let (one_pass, both) = (1024f32.to_bits(), 2048f32.to_bits());
    assert_eq!(run(src, true, 2), [both, both]);
    // the other reading: a run of 1024 taps comes first
    let two = with(src, |start| {
        let first = start.replace("_list", "_pass").replace("_copy", "_copy1");
        let wait = "_pass1:\n    R1 = DM(0x5001);\n    R3 = 0x60;\n    R1 = R1 AND R3;\n    IF EQ JUMP _pass1;\n    R0 = 0;\n    DM(0x5000) = R0;\n";
        format!("{first}{wait}{start}")
    });
    let pass = "    .word 0, 1024, 1, _coef, _out, 32, 1, _out, _in, 2079, 1, _in, 0x803FF;";
    let two = two.replace("_tcb:\n", &format!("_pass:\n{pass}\n_tcb:\n"));
    assert_eq!(run(&two, true, 2), [one_pass, both]);
}
