// ENGMODEL-OWNER-UNIT: FU-DEVICES
//! Faults of the eMMC that strike one sector a given number of times, and then are gone
//! ([`crate::emmc::Emmc::inject`]). Each shows where a real card shows it, which is often not at the
//! block that failed: so they test whether a driver looks in the right place.
use sim_core::Ps;

/// What goes wrong at the sector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum FaultKind {
    /// The block of a read arrives damaged, and its CRC says so.
    ReadCrc,
    /// The block of a read never comes.
    Silent,
    /// The block of a write arrives damaged: the card answers with a negative CRC status and
    /// keeps the old content.
    WriteCrc,
    /// The card takes the block and then cannot program it: old content, and ERROR in the
    /// answer to the next command only (JEDEC JESD84-A43 p. 61, "X" mode).
    Program,
    /// The answer to the command that starts an access at the sector is disturbed on the way
    /// to the host. The card has taken the command all the same.
    Answer,
    /// The card is busy for this time after the block instead of its normal time.
    Busy(Ps),
    /// The block of a read is good, and ERROR is in the answer to the next command.
    ReadStatus,
    /// The CRC status of a written block gets lost on the way: the host sees an error, and the
    /// card has the new content.
    WriteCrcStored,
    /// ERROR in the answer to the next command as with [`FaultKind::Program`], but the card has
    /// the new content.
    ProgramStored,
    /// After the block of a read the card is busy until its power is cut.
    StuckRead,
    /// The same after the block of a write, which is stored.
    StuckWrite,
    /// A fault of the command with this index, wherever it goes.
    Command(u8, CommandFault),
}

/// What goes wrong with a command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum CommandFault {
    /// Its answer arrives with a wrong CRC. The card has carried it out.
    Answer,
    /// It does not reach the card: no answer.
    Lost,
    /// It is carried out, and ERROR is in its own answer.
    Status,
    /// It is carried out, and then the card is busy until its power is cut.
    Stuck,
}

impl CommandFault {
    // TRLC-LINKS: REQ-SIM-118
    /// Err: command `index` has no answer in which this could show (JESD84-B50 §6.10.4).
    pub fn fits(self, index: u8) -> Result<(), String> {
        let has_none: &[u8] = match self {
            CommandFault::Answer => &[0, 4, 15],
            CommandFault::Status => &[0, 1, 2, 4, 9, 10, 15],
            _ => &[],
        };
        if index > 63 || has_none.contains(&index) {
            return Err(format!("CMD{index} cannot show the fault {self:?}"));
        }
        Ok(())
    }
}

/// The kinds that strike a sector, by the names that scripts use; `busy` has a time besides.
pub const SECTOR_KINDS: [(&str, FaultKind); 10] = [
    ("read-crc", FaultKind::ReadCrc),
    ("silent", FaultKind::Silent),
    ("write-crc", FaultKind::WriteCrc),
    ("program", FaultKind::Program),
    ("answer", FaultKind::Answer),
    ("read-status", FaultKind::ReadStatus),
    ("write-crc-stored", FaultKind::WriteCrcStored),
    ("program-stored", FaultKind::ProgramStored),
    ("stuck-read", FaultKind::StuckRead),
    ("stuck-write", FaultKind::StuckWrite),
];

/// The kinds that strike a command.
pub const COMMAND_KINDS: [(&str, CommandFault); 4] = [
    ("answer", CommandFault::Answer),
    ("lost", CommandFault::Lost),
    ("status", CommandFault::Status),
    ("stuck", CommandFault::Stuck),
];

impl FaultKind {
    // TRLC-LINKS: REQ-SIM-118
    /// Its name in scripts and in the log.
    pub fn name(self) -> &'static str {
        if let FaultKind::Command(_, c) = self {
            return COMMAND_KINDS.iter().find(|k| k.1 == c).map_or("", |k| k.0);
        }
        let known = SECTOR_KINDS.iter().find(|k| k.1 == self);
        known.map_or("busy", |k| k.0)
    }
}

/// How a write that a fault struck went, where its result does not tell.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum OddWrite {
    /// Taken without an error, but the old content stays.
    Lost,
    /// Refused with an error, but stored.
    Stored,
}

/// Bus modes in which every block of data fails with a CRC error, both ways: the lines do not
/// carry them. Commands are not touched.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct BusModes {
    pub four_bits: bool,
    pub eight_bits: bool,
    pub high_speed: bool,
}

impl BusModes {
    // TRLC-LINKS: REQ-SIM-118
    /// `4bit`, `8bit`, `hs`, joined by commas, or `none`.
    pub fn parse(s: &str) -> Result<Self, String> {
        let mut b = BusModes::default();
        for m in s.split(',').filter(|_| s != "none") {
            match m {
                "4bit" => b.four_bits = true,
                "8bit" => b.eight_bits = true,
                "hs" => b.high_speed = true,
                _ => return Err(format!("{s}: none, or 4bit|8bit|hs[,...]")),
            }
        }
        Ok(b)
    }

    // TRLC-LINKS: REQ-SIM-118
    /// Why data does not get through with `width` lines and this HS_TIMING.
    pub fn fails(self, (width, hs): (u8, u8)) -> Option<&'static str> {
        match (width, hs) {
            (4, _) if self.four_bits => Some("4-bit bus"),
            (8, _) if self.eight_bits => Some("8-bit bus"),
            (_, 1..) if self.high_speed => Some("high speed"),
            _ => None,
        }
    }
}

impl std::fmt::Display for BusModes {
    // TRLC-LINKS: REQ-SIM-118
    /// As [`BusModes::parse`] takes it.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let all = [
            (self.four_bits, "4bit"),
            (self.eight_bits, "8bit"),
            (self.high_speed, "hs"),
        ];
        let on: Vec<_> = all.iter().filter(|m| m.0).map(|m| m.1).collect();
        f.write_str(
            if on.is_empty() {
                "none".into()
            } else {
                on.join(",")
            }
            .as_str(),
        )
    }
}

/// In place of a sector: whichever is accessed next.
pub const ANY_SECTOR: u64 = u64::MAX;

/// A fault at a sector of the user area, or at [`ANY_SECTOR`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Fault {
    pub kind: FaultKind,
    pub sector: u64,
    /// How many accesses it strikes.
    pub times: u32,
    /// Accesses that it could strike and lets pass first.
    pub after: u32,
}

/// The faults that are still to strike.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Faults {
    set: Vec<Fault>,
    /// [`Fault::times`] as each was given.
    asked: Vec<u32>,
    pub(crate) modes: BusModes,
    /// Data blocks that failed because of `modes`.
    pub(crate) mode_strikes: u64,
    /// Those that struck, until somebody takes them: time and text.
    pub(crate) struck: Vec<(Ps, String)>,
    pub(crate) odd_write: Option<OddWrite>,
}

/// Entries of [`Faults::struck`] that nobody took.
const STRUCK_MAX: usize = 100_000;

impl Faults {
    // TRLC-LINKS: REQ-SIM-118
    pub(crate) fn add(&mut self, f: Fault) {
        self.set.push(f);
        self.asked.push(f.times);
    }

    // TRLC-LINKS: REQ-SIM-042, REQ-SIM-118
    /// How often fault `n` struck, of how many times it was to.
    pub(crate) fn strikes(&self, n: usize) -> Option<(u32, u32)> {
        let (f, &asked) = (self.set.get(n)?, self.asked.get(n)?);
        Some((asked - f.times, asked))
    }

    // TRLC-LINKS: REQ-SIM-042
    pub(crate) fn given(&self) -> usize {
        self.set.len()
    }

    // TRLC-LINKS: REQ-SIM-042, REQ-SIM-118
    pub(crate) fn note(&mut self, at: Ps, text: String) {
        if self.struck.len() < STRUCK_MAX {
            self.struck.push((at, text));
        }
    }

    // TRLC-LINKS: REQ-SIM-118
    /// Strike `sector` with a fault that `which` accepts; one time less remains. Every such
    /// fault sees the access, the first that is due acts.
    pub(crate) fn strike(
        &mut self,
        sector: u64,
        which: impl Fn(FaultKind) -> bool,
    ) -> Option<FaultKind> {
        let mut struck = None;
        for f in &mut self.set {
            let fits = [sector, ANY_SECTOR].contains(&f.sector) && which(f.kind);
            if !fits || f.times == 0 {
                continue;
            }
            if f.after > 0 {
                f.after -= 1;
            } else if struck.is_none() {
                f.times -= 1;
                struck = Some(f.kind);
            }
        }
        struck
    }
}
