# repo-policy

Tests that check this repository against its own rules (`CONTRIBUTING.md`), run by `cargo test`
in CI. Functional unit `FU-SIM-POLICY` in the engineering model.

| test | rule |
|---|---|
| `everything_is_under_the_repository_licence` (`tests/licence.rs`) | every package (Cargo and npm manifests), SPDX header and licence named at the head of a source file is GPL-3.0-or-later, except what `EXCEPTIONS` in `src/licence.rs` lists (nothing at present) |
| `licence_text_and_readme` | `LICENSE` is the text all repositories of the project share; the README names the licence and every exception with its reason |
| `dependencies_recorded` | every registry crate in `Cargo.lock` is listed in `docs/third-party.md` here or, when a sibling repository's path dependency brings it in, in that sibling's |
| `no_vendor_names` | no tracked text file contains a vendor or vendor-product name (checked by hash, so the names do not appear here either), except the notice on affiliation and trademarks, word for word |
| `no_firmware_or_content_files` | no tracked firmware images, vendor tool output, captures, impulse responses or build directories |
| `no_private_matter_in_a_file` (`tests/private.rs`) | no tracked text file quotes the owner, holds a mail address or a path of somebody's computer; a reader has to look for the rest |
| `behaviour_files_cite_sources` | every source file of the modelling crates cites its source document (exempt list in the test, each with its reason) |

A failure names the file and the rule. Fix the file, not the rule.
