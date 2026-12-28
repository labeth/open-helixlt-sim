# Contributing

## Provenance (non-negotiable)

Every fact on the hardware or a protocol names the kind of its origin: public manual (with the
section), specification (with the section), measured on a unit, seen in the maker's firmware, package
or program, own choice, or origin not known any more. Nobody guesses one (ADR-SIM-FACT-ORIGINS).

The public documents and specifications in use:

- Arm: Armv7-M Architecture Reference Manual, Cortex-M4/M0 technical reference manuals.
- NXP: UM10503 (LPC43xx), UM10562 / UM10470 (LPC40xx / LPC178x), data sheets.
- Analog Devices: SHARC Processor Programming Reference rev 2.4, ADSP-214xx Hardware Reference
  rev 1.1, ADSP-21467/21469 data sheet, loader manual.
- JEDEC eMMC, USB 2.0, USB Audio 2.0, USB MIDI, USB/IP protocol, and the `open-helixlt` specs.

Never in this repository: vendor firmware or any part of it (code, data, strings), vendor symbol,
function or source-file names, codenames, addresses that only the vendor firmware defines,
descriptions of how its code is built inside (threads, loops, polls), and test data derived from
vendor images.

A fact on the hardware or an interface that was learnt from the maker's firmware, update package or
program may stand here, in our own words and as far as our programs need it. It names its origin: how
it was learnt, and that it is not verified on a unit, unless it is. Where the origin is not known any
more, the text says so; nobody guesses one.

The simulator models **hardware**. It runs whatever firmware the user supplies (an update package
they own, or their own build), the way QEMU or MAME do; it never ships or requires vendor files.

Tests use only manual examples, synthetic programs and code we write ourselves. Checks that
run vendor firmware live outside this repository.

Every behaviour cites its source document and section in a comment (e.g. `// PGR 9-12`,
`// UM10503 §20.6.4`). Unknown behaviour is reported loudly (`unimpl!`) rather than guessed;
ambiguities go to `docs/open-questions.md` with the page.

## Dependencies and licences

- This repository is GPL-3.0-or-later (`LICENSE`, ADR-SIM-LICENCE-ONE), as every repository of the
  project: every package and every file of ours. `crates/repo-policy` checks this.
- Any dependency under a licence compatible with GPL-3.0-or-later may be used when it gives a
  clear advantage: MIT, BSD, Apache-2.0 (with or without LLVM exception), ISC, zlib, Unicode, CC0,
  GPL-3.0, GPL-2.0-or-later, LGPL, MPL-2.0 (the allow-list is `deny.toml`). Record it in
  `docs/third-party.md` (name, version, licence, why). Third-party code that is copied
  in keeps its own licence and notices and is listed with its reason in `EXCEPTIONS`
  (`crates/repo-policy/src/licence.rs`) and in the README. GPL-2.0-only, AGPL (without a decision) and non-free code stay out.
- Where a source file carries an SPDX licence header, it names GPL-3.0-or-later.

## Conventions

- Rust stable, `cargo fmt`, `cargo clippy -D warnings`, `cargo test` green at every step.
- No `unsafe` outside clearly marked hot paths with a safety comment.
- Every architectural choice with a reasonable alternative is a decision in `model/decisions.yml`.
- Comments hold durable reasons, not progress notes or dates.
