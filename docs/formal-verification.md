# Formal verification

A Quint specification of the co-simulation scheduler, under `formal/`, checked by
`formal/check.sh` (CI: `.github/workflows/formal.yml`). Set-up, tool pinning and how to add a
specification: open-helixlt-sdk `docs/formal-verification.md` (the same tooling).

    formal/tools/setup.sh && formal/check.sh

`formal/cosim/cosim.qnt` models crates/board/src/cosim.rs: quanta in board order, `Io::call`
(the callee caught up to the call's time; a lockstep partner answering at its own time, a
callee's partner brought along by `advance_pair`), asynchronous signals, and the alternating
advance of the DSP pair within the lockstep bound. Properties: `lateWithinQuantum` (nothing
reaches its receiver more than one quantum late), `pairWithinBound` (calls and signals between
the DSPs, and their time difference, within the lockstep bound), `noLateCall` (nothing later
than the 100 ns threshold). `cosimExact` (100 ns steps, lockstep 1 word) satisfies all three,
exhaustively; `cosimDefault` (steps longer than the threshold, no lockstep) satisfies the first
and violates `noLateCall`, as docs/user-guide.md §3 says of the default and fast modes.

Not modelled: the chips themselves (overshoot by part of an instruction is taken as 0) and the
idle-time jump (it only happens when no chip has an event before its target).

## Behavior machines (engquint)

The engineering model's state machines (`model/behavior.yml`, `behavior.machines`: SM-SIM-RUN,
SM-SIM-CHECKPOINT, SM-SIM-USBIP, SM-SIM-DSP, SM-SIM-HOST-CORE) are projected to Quint modules in
`model/generated/quint/` by engineering-model-go's `engquint` and their invariants are checked:
`scripts/quint.sh generate` rewrites the modules (commit them), `scripts/quint.sh check run` runs the
bounded simulation (every push in the CI model job), `scripts/quint.sh check both` adds Apalache's
bounded model checking (weekly and on manual dispatch). Extra bounds go in `QUINT_CHECK_ARGS`, for example
`--max-samples 2000`. The tools are the engine's pinned Quint and Apalache
(`scripts/install-quint-toolchain.sh` of engineering-model-go; `ENGMOD_QUINT`, `QUINT_HOME`).
