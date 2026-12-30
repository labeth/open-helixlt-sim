# open-helix-sim

> **WARNING: PASSING IN THIS SIMULATOR DOES NOT PROVE THAT A FIRMWARE IS SAFE ON A REAL UNIT.** The
> simulator is a model made mostly from public documents, and what it leaves out or gets wrong shows
> only on the hardware. Nothing here writes to a unit. Our records name no firmware or sound of this
> project that was loaded onto a real unit, and nothing here counts as tested on one. No Helix LT
> and no HX Stomp was ever compared with this simulator. For one command to
> a real unit they do not say which program sent it. You use it at your own risk.
>
> This is an independent, unofficial project for the Line 6 Helix LT. It is not affiliated with,
> endorsed by or approved by Line 6 or Yamaha Guitar Group. Line 6 and Helix are trademarks of their
> owners and are used here only to say which unit this is for. Everything here is delivered as is,
> without any warranty; see the LICENSE file. None of this firmware has ever run on a real unit. It may
> damage a unit, and sound can suddenly be very loud.

A simulator of two units — the **Helix LT** and the **HX Stomp** — for developing and testing your
own firmware and sound modules before anything touches a real unit. It models the chips from their
public manuals and the boards from the `open-helixlt` specifications (for Helix LT) and documented
hardware differences (for HX Stomp, see `docs/stomp-sim.md`), and runs whatever firmware you give
it. No vendor files are included or needed.

## Two simulated units

- **Helix LT** (`helixlt-sim run`): LPC4350 (Cortex-M4F and Cortex-M0), two ADSP-21469 SHARC DSPs
  with Link Ports, separate panel MCU, 16-partition eMMC, 800×480 LCD, converters, controls and
  USB/IP.
- **HX Stomp** (`helixlt-sim stomp-dsp` for Stage a DSP-only; `helixlt-sim stomp` for Stages b and
  c full board): LPC4350 (Cortex-M4F and Cortex-M0, 32 MiB SDRAM), single ADSP-21469 SHARC DSP,
  15-partition eMMC, 320×240 LCD and DAI/I2S0 audio tap. **No HX Stomp unit was ever compared with
  this simulator.** Active stand-ins (`StompHostStandIn`, `Resident loader HLE` / `RamPlan loader
  HLE`, `StompPanelStandIn`, `DaiTap`, `DspClocks`, SPIFI NOR JEDEC stand-in, and strap pull-ups)
  are printed at startup and listed with every `UNKNOWN` / `UNVERIFIED` hardware detail (converter
  ICs, flash/eMMC/DDR2 part numbers, PCB DAI/GPIO/MIDI pin wiring, front-panel coprocessor and LCD
  controller) in `docs/stomp-sim.md`.

Status: early. The tests on GitHub are new and have not had a complete green run yet.
An earlier history of this repository exists and is kept private. See
`docs/architecture.md`, `docs/user-guide.md`, `docs/stomp-sim.md` and the engineering model in
`model/`.

## Engineering model

`model/` is an engineering-model-go (schema v3) model of the simulator: functional units (one
per crate, plus the co-simulation loop and the GDB stubs), requirements in EARS form, decisions
(ADRs), the verification strategy and the simulated board. The rendered documentation (`ARCHITECTURE.adoc`, `DECISIONS.adoc`, views as Mermaid and SVG,
`TRACE-MATRIX.json`) is the CI artifact `model-docs` of each run; `model/generate.sh` validates
the model and renders the same files into `model/generated/` locally.

Code traces to the model through comments in the crates:

```rust
// ENGMODEL-OWNER-UNIT: FU-ARMV7M     (once per source file)
// TRLC-LINKS: REQ-SIM-004            (on functions and tests that implement or verify it)
```

Provenance rules: `CONTRIBUTING.md`. License: GPL-3.0-or-later (`LICENSE`), as every repository of the project, for all packages and files; there are no exceptions.
