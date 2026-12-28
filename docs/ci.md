# Continuous integration

`.github/workflows/ci.yml` runs on every push to `main` and on pull requests, with
`permissions: contents: read`. Jobs:

| job | what |
|---|---|
| `rust` | `cargo fmt --check` on this workspace's own packages (not the siblings' path dependencies), `cargo clippy --workspace --all-targets -- -D warnings`, `cargo test --workspace` on Rust 1.94.0 (`RUST_VERSION`) |
| `deny` | cargo-deny (`DENY_VERSION`): `cargo deny check` (advisories, licences, bans, sources) against `deny.toml` (this repository's licence allow-list), and the licences of `fuzz/` |
| `model` | builds the engineering-model-go CLIs at a pinned commit (`EMG_COMMIT`) and runs `model/generate.sh` (validation at the model's tier), the code health scan at tier product against `model/health-baseline.json` and `enghealth check` of the changed files against the base revision, and uploads the rendered documentation as the artifact `model-docs` with the sibling models in a workspace file |
| `kani` | weekly and on manual dispatch: installs kani-verifier (`KANI_VERSION`) and engkani, runs `scripts/kani.sh --check` (every Kani harness, recorded with `engkani record`) and fails when the committed `model/generated/kani/results.json` differs from the run |

## Sibling repositories

The workspace and the model depend on the sibling repositories, which are public. Every job checks
them out next to this repository with `actions/checkout`, without a key or another secret:
`open-sharc-toolchain`, `open-helixlt-sdk`,
`open-helixlt-sounds`, `open-helixlt-firmware`.

The compiler is checked out at `TOOLCHAIN_REF`, the commit in the firmware's
`dsp/TOOLCHAIN_PIN`; change both together. Actions of others are named by commit, with the version
beside it, and every job has a time limit of at least twice what it took on our own computer.

Credentials are not persisted in the checkouts (`persist-credentials: false`). Cargo builds are
cached with `Swatinem/rust-cache`.

## Per push and weekly

Pushes and pull requests run lint, unit tests, policy, licences and the model. The heavy jobs (Miri,
Kani, fuzz, coverage and the formal checks) run on the weekly schedule and by hand on a branch
(`workflow_dispatch`), before a piece goes to `main` (ADR-SIM-CI-MINUTES).
`scripts/test_reachable.py` fails when no job calls one of the scripts, or runs the tests of one of
the Rust workspaces; it names the scripts that a person runs, with the reason. The policy test
`workflow_files_parse` fails if a workflow file is not valid YAML, because GitHub then runs nothing.

## Known to fail

On 28 December 2026 these are red.

| Check | Where it runs | Why |
|---|---|---|
| `model`, validation | every push | terms and events that the catalogue does not know, requirements with more than one "shall" |
| `model`, code health | every push | files below the floor of 10.0 |
| `lint`, the ratchet | every push | 8 casts more than the baseline allows, 5 in `adsp2146x` and 3 in `sharc`; they came with corrections of the DSP model |
