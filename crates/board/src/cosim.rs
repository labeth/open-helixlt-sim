// ENGMODEL-OWNER-UNIT: FU-COSIM
//! Deterministic quantum co-simulation of several chips on picosecond global time
//! (docs/architecture.md "Co-simulation").
//!
//! - Every participant implements [`Chip`]. The board advances all of them to the end of each
//!   quantum in a fixed order (the order they were added), so a run is a pure function of its
//!   inputs (REQ-SIM-020, REQ-SIM-021). No hash map is iterated, no wall-clock time is read
//!   except for the speed statistics, which never feed back into the simulation (REQ-SIM-022).
//! - Chips talk through ports. An asynchronous [`Signal`] (pin level, UART character, audio
//!   frame, word block) sent at time `t` is routed over a [`Net`] to the inboxes of the other
//!   members and applied to each receiver exactly at `t` if the receiver has not passed `t`
//!   yet (receivers later in the order), otherwise at the start of its next slice (a "late"
//!   delivery, at most one quantum, counted in [`Stats`]).
//! - A synchronous call (SPI word exchange, I2C byte, audio frame exchange) reaches the peer
//!   directly through [`Io::call`]: the board first brings the peer up to the caller's time,
//!   then calls it, so the peer is never behind the caller when it answers.
//! - [`Board::snapshot`] clones the whole state (every chip, every inbox, time); restoring it
//!   and running again gives the same results as the first run.

use sim_core::signal::{AudioFrame, I2cEvent, SpiMode, UartChar};
use sim_core::Ps;
use std::any::Any;
use std::fmt;
use std::time::{Duration, Instant};

pub type ChipId = usize;

/// Kind of a chip port; together with an index it names one port of one chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum PortKind {
    /// A pin or a pad; the index is chip specific (e.g. `port * 32 + bit` for a GPIO port).
    Pin,
    Uart,
    Spi,
    I2c,
    /// Serial audio (I2S/TDM/SPORT) at frame level.
    Audio,
    /// Word streams (link ports, DMA-level transfers).
    Link,
    Usb,
    /// Anything else, chip specific.
    Other,
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Port {
    pub kind: PortKind,
    pub index: u32,
}

impl Port {
    // TRLC-LINKS: REQ-SIM-017
    pub const fn new(kind: PortKind, index: u32) -> Self {
        Port { kind, index }
    }
    // TRLC-LINKS: REQ-SIM-017
    pub const fn pin(index: u32) -> Self {
        Port {
            kind: PortKind::Pin,
            index,
        }
    }
}

impl fmt::Debug for Port {
    // TRLC-LINKS: REQ-SIM-017
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:?}{}", self.kind, self.index)
    }
}

/// An asynchronous inter-chip signal. The time is carried by the delivery, not the payload.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Signal {
    /// A wire as a receiver sees the other members: driven high/low by another member's
    /// output, or released (None = floating, no pull anywhere).
    Level(Option<bool>),
    /// A wire held only by a pull (a pad pull of another member or the board pull). Chip models
    /// with their own pad pulls treat it as released; logic inputs take the level.
    Weak(bool),
    Uart(UartChar),
    Audio(AudioFrame),
    Words(Vec<u32>),
    Bytes(Vec<u8>),
}

/// A synchronous request from one chip to a peer.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Request {
    SpiSelect(bool),
    SpiExchange {
        mosi: u32,
        bits: u8,
        mode: SpiMode,
    },
    I2c(I2cEvent),
    /// One frame of a full-duplex serial audio link: the caller's transmit slots; the answer
    /// carries the peer's slots for the same frame.
    AudioFrame(AudioFrame),
    Words(Vec<u32>),
    /// A run of SPI frames from a master that knows them in advance (each at the time of its
    /// last clock edge); the answer is `Response::Words` with the MISO word of each frame.
    SpiBlock {
        frames: Vec<(Ps, u32)>,
        bits: u8,
        mode: SpiMode,
    },
}

#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Response {
    /// Nobody answered (unconnected port or peer does not implement the request).
    None,
    Word(u32),
    /// I2C: ACK flag and the byte read.
    I2c {
        ack: bool,
        byte: u8,
    },
    Audio(AudioFrame),
    Words(Vec<u32>),
}

/// Counters a chip reports for the speed statistics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ChipCounters {
    /// Instructions retired (0 for chips without a core).
    pub instructions: u64,
    /// Core cycles (including stalls and sleep).
    pub cycles: u64,
}

/// An asynchronous signal delivered to a chip ([`Chip::input`]): `sig` sent at `at` on `port`.
#[derive(Clone, Copy, Debug)]
pub struct SignalIn<'a> {
    pub at: Ps,
    pub port: Port,
    pub sig: &'a Signal,
}

/// A synchronous request to a chip ([`Chip::call`]): `req` on `port` at the caller's time `at`.
#[derive(Clone, Copy, Debug)]
pub struct CallIn<'a> {
    pub at: Ps,
    pub port: Port,
    pub req: &'a Request,
}

/// One participant of the co-simulation: a chip (cores + peripherals + local memory) or an
/// off-chip device that needs time of its own (converters, scripted inputs, a stand-in peer).
pub trait Chip: Send {
    fn name(&self) -> &str;
    /// Local time: everything up to this instant has been simulated.
    fn now(&self) -> Ps;
    /// Simulate up to `until` (never beyond). May return early (e.g. after a breakpoint or a
    /// yield); must make progress whenever `until > now()` unless it is halted.
    fn run(&mut self, until: Ps, io: &mut Io<'_>);
    /// Earliest time at which the chip has something to do on its own: `Some(now)` while a
    /// core is executing, the next timer/peripheral event while asleep, None if only an input
    /// can wake it. Used to skip idle time.
    fn next_event(&self) -> Option<Ps>;
    /// An asynchronous signal arrives on `port`. `at` is the time it was sent; the chip has
    /// `now() >= at` (equal unless the delivery is late).
    fn input(&mut self, sig: SignalIn<'_>, io: &mut Io<'_>);
    // TRLC-LINKS: REQ-SIM-021
    /// A synchronous request on `port` at the caller's time `at`; the board has already run
    /// this chip up to `at` (or it was already further).
    fn call(&mut self, _: CallIn<'_>, _io: &mut Io<'_>) -> Response {
        Response::None
    }
    // TRLC-LINKS: REQ-SIM-017
    /// The port a board netlist name refers to (`"P9_0"`, `"USART0"`, `"RESET"` ...), see
    /// `wiring`. None = this chip has no such port (the board reports it).
    fn port_by_name(&self, _name: &str) -> Option<Port> {
        None
    }
    // TRLC-LINKS: REQ-SIM-044
    /// True while the chip is stopped for a debugger: the board does not advance time.
    fn halted(&self) -> bool {
        false
    }
    // TRLC-LINKS: REQ-SIM-013
    /// While Some(l) here or at its lockstep partner ([`Board::set_lockstep`]), the two exchange
    /// timed words and must never be more than `l` apart, so that no word reaches a partner that
    /// is already past it by more than `l`. None: no bound (the normal quantum applies).
    fn lockstep_bound(&self) -> Option<Ps> {
        None
    }
    // TRLC-LINKS: REQ-SIM-013
    /// False while the chip cannot exchange words with its lockstep partner at all (held in
    /// reset): the pair then does not run in lockstep.
    fn lockstep_ready(&self) -> bool {
        true
    }
    // TRLC-LINKS: REQ-SIM-013
    /// True if this chip's answers and input handling do not depend on when, relative to its own
    /// time, a call or signal arrives (state kept per caller and pin, time carried in the
    /// request or signal): such a chip is not counted as reached late.
    fn order_free_calls(&self) -> bool {
        false
    }
    // TRLC-LINKS: REQ-SIM-013
    /// How far past a synchronous call's time this chip may already be without the call
    /// counting as late (the chip handles it at the call's own time anyway, e.g. a peripheral
    /// that runs while the core is inside one long instruction).
    fn late_tolerance(&self, _kind: PortKind) -> Ps {
        LATE_CALL_PS
    }
    // TRLC-LINKS: REQ-SIM-013
    /// The longest a core of this chip can run past the time it was asked to run to, ending
    /// its last instruction or exception entry (at its current clock). Inputs in that window
    /// are not late. Default [`LATE_CALL_PS`].
    fn max_overrun(&self) -> Ps {
        LATE_CALL_PS
    }
    // TRLC-LINKS: REQ-SIM-013
    /// When the last step (instruction or exception entry) the chip executed started, if it
    /// knows. Then an overrun past the asked time counts as finishing that step exactly when
    /// the step started at or before the asked time, with no allowance ([`Fabric::reached`]);
    /// None: [`Chip::max_overrun`] bounds it instead.
    fn last_step_start(&self) -> Option<Ps> {
        None
    }
    // TRLC-LINKS: REQ-SIM-021
    /// True for a chip that only follows time between its inputs: `run` does nothing but set
    /// its time, it has no event of its own (`next_event` None), never halts or overruns and
    /// has no lockstep partner. The board then brings it to the end of a step with the one
    /// `run` call the catch-up would end in (most of the board's chips are like this, and a
    /// step is 100 ns in the exact mode).
    fn time_only(&self) -> bool {
        false
    }
    fn counters(&self) -> ChipCounters {
        ChipCounters::default()
    }
    // TRLC-LINKS: REQ-SIM-020
    /// [`Chip::snapshot`] for a speculative span, which may reuse the allocations of `old`, an
    /// earlier copy of this chip that is no longer needed (large memories copied into its
    /// buffers instead of freshly allocated ones).
    fn snapshot_reuse(&mut self, old: Option<Box<dyn Chip>>) -> Option<Box<dyn Chip>> {
        drop(old);
        self.snapshot()
    }
    // TRLC-LINKS: REQ-SIM-020
    /// Called on every chip after the board returned to a snapshot ([`Board::restore`], a
    /// speculative span run again): undo what the discarded run left in state shared with the
    /// copy (e.g. a diagnostics sink behind an `Arc`).
    fn after_restore(&mut self) {}
    /// A copy of the chip's whole state for a board snapshot; None if the chip cannot be copied
    /// (then the board cannot be snapshot).
    fn snapshot(&self) -> Option<Box<dyn Chip>>;
    // TRLC-LINKS: REQ-SIM-020
    /// The chip's state as bytes for a snapshot file (feature `snapshot`).
    #[cfg(feature = "snapshot")]
    fn save(&self) -> Result<Vec<u8>, String> {
        Err("this chip cannot be saved to a file".into())
    }
    // TRLC-LINKS: REQ-SIM-020
    /// What [`Chip::save`] has, as lines ([`sim_core::snaptext`]).
    #[cfg(feature = "snapshot")]
    fn save_text(&self) -> Result<String, String> {
        Err("this chip has no text form".into())
    }
    // TRLC-LINKS: REQ-SIM-020
    /// Replace the chip's state with one from [`Chip::save`] of the same chip type, built with
    /// the same firmware and options (feature `snapshot`).
    #[cfg(feature = "snapshot")]
    fn load(&mut self, _data: &[u8]) -> Result<(), String> {
        Err("this chip cannot be loaded from a file".into())
    }
    fn as_any(&self) -> &dyn Any;
    fn as_any_mut(&mut self) -> &mut dyn Any;
}

/// Helper for the boilerplate of [`Chip`]: `impl_chip_any!()` inside an `impl Chip for T`
/// where `T: Clone + 'static`.
#[macro_export]
macro_rules! impl_chip_any {
    () => {
        fn snapshot(&self) -> Option<Box<dyn $crate::cosim::Chip>> {
            Some(Box::new(self.clone()))
        }
        fn as_any(&self) -> &dyn std::any::Any {
            self
        }
        fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
            self
        }
    };
}

/// [`Chip::save`] / [`Chip::load`] through the chip's serde derives: `impl_chip_save!()` inside
/// an `impl Chip for T` where `T: Serialize + DeserializeOwned` (feature `snapshot`).
#[macro_export]
macro_rules! impl_chip_save {
    () => {
        #[cfg(feature = "snapshot")]
        fn save(&self) -> Result<Vec<u8>, String> {
            $crate::cosim::save_state(self)
        }
        #[cfg(feature = "snapshot")]
        fn save_text(&self) -> Result<String, String> {
            $crate::cosim::state_text($crate::cosim::Chip::name(self), self)
        }
        #[cfg(feature = "snapshot")]
        fn load(&mut self, data: &[u8]) -> Result<(), String> {
            *self = $crate::cosim::load_state(data)?;
            Ok(())
        }
    };
}

// TRLC-LINKS: REQ-SIM-020
/// Encode a state for a snapshot file (postcard: compact, stable wire format; files are read
/// back by the same build, see the layout fingerprint in `helix`).
#[cfg(feature = "snapshot")]
pub fn save_state<T: serde::Serialize + ?Sized>(t: &T) -> Result<Vec<u8>, String> {
    postcard::to_allocvec(t).map_err(|e| format!("snapshot encode: {e}"))
}

// TRLC-LINKS: REQ-SIM-020
/// The state `t` of `name` as lines.
#[cfg(feature = "snapshot")]
pub fn state_text<T: serde::Serialize + ?Sized>(name: &str, t: &T) -> Result<String, String> {
    sim_core::snaptext::text(name, t).map_err(|e| format!("{name}: {e}"))
}

// TRLC-LINKS: REQ-SIM-020
/// Decode a state written by [`save_state`].
#[cfg(feature = "snapshot")]
pub fn load_state<T: serde::de::DeserializeOwned>(d: &[u8]) -> Result<T, String> {
    postcard::from_bytes(d).map_err(|e| format!("snapshot decode: {e}"))
}

/// Pull or keeper of a wire net when nobody drives it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Pull {
    None,
    Up,
    Down,
}

/// What one member does to a wire.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Drive {
    /// High impedance.
    Release,
    /// A pull resistor (an on-chip pad pull or keeper): loses against any strong driver.
    Pull(bool),
    /// An output driver.
    Strong(bool),
}

/// Which kinds of drive a set of net members applies.
#[derive(Default)]
struct Tally {
    hi: bool,
    lo: bool,
    pull_hi: bool,
    pull_lo: bool,
}

impl Tally {
    // TRLC-LINKS: REQ-SIM-017
    fn of<'d>(drives: impl Iterator<Item = &'d Drive>) -> Self {
        let mut t = Tally::default();
        for d in drives {
            match d {
                Drive::Strong(true) => t.hi = true,
                Drive::Strong(false) => t.lo = true,
                Drive::Pull(true) => t.pull_hi = true,
                Drive::Pull(false) => t.pull_lo = true,
                Drive::Release => {}
            }
        }
        t
    }
    // TRLC-LINKS: REQ-SIM-017
    /// The strong level: low wins (a short reads low).
    fn strong(&self) -> Option<bool> {
        if self.lo {
            Some(false)
        } else if self.hi {
            Some(true)
        } else {
            None
        }
    }
    // TRLC-LINKS: REQ-SIM-017
    /// The level of the pulls if any pull: opposing pulls leave it undecided (inner None).
    fn pulled(&self) -> Option<Option<bool>> {
        (self.pull_hi || self.pull_lo)
            .then(|| (self.pull_hi != self.pull_lo).then_some(self.pull_hi))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum NetKind {
    /// A digital wire: members drive, pull or release it ([`Drive`]); the resolved level goes
    /// to every member whenever it changes. Two members driving opposite levels is a short:
    /// it is reported and resolves to low. Opposite pulls without a driver resolve to None
    /// (undefined). With no driver and no member pull the net's own board pull applies.
    Wire(Pull),
    /// A point-to-point or broadcast channel: a signal sent by one member goes to every other.
    Channel,
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Net {
    pub name: String,
    pub kind: NetKind,
    pub members: Vec<(ChipId, Port)>,
    drive: Vec<Drive>,
    level: Option<bool>,
    /// What each member last saw of the others (see [`Net::view`]).
    seen: Vec<Option<Signal>>,
}

impl Net {
    // TRLC-LINKS: REQ-SIM-017
    /// The net as member `m` sees it from outside: the strong drive of the other members if
    /// any (a short among them reads low); otherwise, if `m` itself drives, nothing (its own
    /// driver decides); otherwise the pulls of the others or the board pull. Chip models take
    /// this as the external drive of the pad, so a pull never shows up as contention.
    pub fn view(&self, m: usize) -> Signal {
        let t = Tally::of(
            self.drive
                .iter()
                .enumerate()
                .filter(|&(i, _)| i != m)
                .map(|(_, d)| d),
        );
        if let Some(l) = t.strong() {
            return Signal::Level(Some(l));
        }
        if matches!(self.drive[m], Drive::Strong(_)) {
            return Signal::Level(None);
        }
        match t.pulled() {
            Some(p) => p.map_or(Signal::Level(None), Signal::Weak),
            None => self.board_pull().map_or(Signal::Level(None), Signal::Weak),
        }
    }
    // TRLC-LINKS: REQ-SIM-017
    /// The resolved level of the net and whether two members drive it against each other.
    fn resolve(&self) -> (Option<bool>, bool) {
        let t = Tally::of(self.drive.iter());
        let lvl = match (t.strong(), t.pulled()) {
            (Some(l), _) => Some(l),
            (None, Some(p)) => p,
            (None, None) => self.board_pull(),
        };
        (lvl, t.hi && t.lo)
    }
    // TRLC-LINKS: REQ-SIM-017
    /// The level of the board pull of a wire net, if it has one.
    fn board_pull(&self) -> Option<bool> {
        match self.kind {
            NetKind::Wire(Pull::Up) => Some(true),
            NetKind::Wire(Pull::Down) => Some(false),
            _ => None,
        }
    }
    // TRLC-LINKS: REQ-SIM-017
    pub fn level(&self) -> Option<bool> {
        self.level
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Delivery {
    at: Ps,
    seq: u64,
    port: Port,
    sig: Signal,
}

/// Time-ordered inbox (stable for equal times).
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Inbox {
    q: std::collections::VecDeque<Delivery>,
}

impl Inbox {
    // TRLC-LINKS: REQ-SIM-021
    fn push(&mut self, d: Delivery) {
        // Usually appended in time order; insert from the back otherwise.
        let mut i = self.q.len();
        while i > 0 && (self.q[i - 1].at, self.q[i - 1].seq) > (d.at, d.seq) {
            i -= 1;
        }
        self.q.insert(i, d);
    }
    // TRLC-LINKS: REQ-SIM-021
    fn next_time(&self) -> Option<Ps> {
        self.q.front().map(|d| d.at)
    }
    // TRLC-LINKS: REQ-SIM-021
    fn pop_due(&mut self, now: Ps) -> Option<Delivery> {
        if self.q.front().is_some_and(|d| d.at <= now) {
            self.q.pop_front()
        } else {
            None
        }
    }
}

/// One line of the signal trace (REQ-SIM-042).
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct TraceEntry {
    pub at: Ps,
    pub net: String,
    pub from: String,
    pub what: String,
}

/// A diagnostic from the board itself (shorts, unrouted ports, re-entrant calls).
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct BoardNote {
    pub at: Ps,
    pub msg: String,
}

#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Stats {
    pub quanta: u64,
    pub signals: u64,
    pub late_signals: u64,
    /// Largest lateness of a delivery seen (ps).
    pub max_late: Ps,
    /// Synchronous calls that found the callee more than [`LATE_CALL_PS`] past the call time (it
    /// then answers at its own, later time): per ("callee from caller", port kind), (count,
    /// largest lateness).
    pub late_calls: std::collections::BTreeMap<(String, String), (u64, Ps)>,
    /// The first few late calls in detail (for tracing them).
    pub late_examples: Vec<String>,
    pub sync_calls: u64,
    /// Speculative spans run with the long quantum and kept ([`Speculate`]).
    #[cfg_attr(feature = "snapshot", serde(default))]
    pub spec_kept: u64,
    /// Speculative spans that had a late delivery and were run again with the fine quantum.
    #[cfg_attr(feature = "snapshot", serde(default))]
    pub spec_replayed: u64,
    /// Time of the earliest late call or signal since this was last cleared (a speculative
    /// span run again needs the fine quantum only up to there).
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub first_late: Option<Ps>,
    /// Per chip: the largest run past the time it was asked to run to (finishing its last
    /// step), with the chip's allowance at that moment ([`Chip::max_overrun`]): (overrun,
    /// allowance), kept for the largest share of the allowance; allowance 0 for a chip judged
    /// by the start of its last step ([`Chip::last_step_start`]), which has none.
    #[cfg_attr(feature = "snapshot", serde(default))]
    pub overrun: Vec<(Ps, Ps)>,
    /// Wall time spent taking the speculative snapshots.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub spec_snapshot_wall: Duration,
    /// Wall-clock time spent inside each chip's `run`, by chip id. Wall-clock figures are not
    /// part of a snapshot file (they would make equal states differ).
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub wall: Vec<Duration>,
    /// Total wall time of `run_until` calls.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub wall_total: Duration,
}

/// The routing and delivery state shared by all chips (everything except the chips).
#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Fabric {
    nets: Vec<Net>,
    /// (chip, port) -> net index, sorted for binary search.
    index: Vec<((ChipId, Port), usize)>,
    inbox: Vec<Inbox>,
    seq: u64,
    names: Vec<String>,
    pub notes: Vec<BoardNote>,
    pub trace: Option<Vec<TraceEntry>>,
    pub stats: Stats,
    /// Lockstep partner of each chip (see [`Chip::lockstep_bound`]).
    #[cfg_attr(feature = "snapshot", serde(default))]
    partner: Vec<Option<ChipId>>,
    /// Whether each chip's pair is currently running in lockstep.
    #[cfg_attr(feature = "snapshot", serde(default))]
    in_lockstep: Vec<bool>,
    /// The time each chip was last asked to run to ([`Fabric::reached`]).
    #[cfg_attr(feature = "snapshot", serde(default))]
    asked: Vec<Ps>,
    /// Wires that two chips drove at once (also to the same level): net, first time, chips.
    fights: Vec<(String, Ps, String)>,
}

impl Fabric {
    // TRLC-LINKS: REQ-SIM-013
    /// How far the board has run chip `id`, for lateness: its own time, except that a core
    /// may finish its last instruction (or exception entry) past the time it was asked to run
    /// to. That overrun is the core's atomic granularity, not scheduling: an input in it
    /// arrives during that instruction. With `step_start` ([`Chip::last_step_start`]) the
    /// overrun counts exactly when the last step started at or before the asked time;
    /// without, when it is at most `max_overrun` ([`Chip::max_overrun`]).
    pub fn reached(&self, id: ChipId, now: Ps, (max_overrun, step_start): (Ps, Option<Ps>)) -> Ps {
        let Some(&a) = self.asked.get(id).filter(|&&a| a > 0 && now > a) else {
            return now;
        };
        let ok = match step_start {
            Some(s) => s <= a,
            None => now - a <= max_overrun.max(LATE_CALL_PS),
        };
        if ok {
            a
        } else {
            now
        }
    }
    // TRLC-LINKS: REQ-SIM-021
    fn net_of(&self, chip: ChipId, port: Port) -> Option<usize> {
        self.index
            .binary_search_by(|e| e.0.cmp(&(chip, port)))
            .ok()
            .map(|i| self.index[i].1)
    }
    // TRLC-LINKS: REQ-SIM-021
    fn deliver(&mut self, to: ChipId, at: Ps, (port, sig): (Port, Signal)) {
        self.seq += 1;
        let seq = self.seq;
        self.stats.signals += 1;
        self.inbox[to].push(Delivery { at, seq, port, sig });
    }
    // TRLC-LINKS: REQ-SIM-009
    fn note(&mut self, at: Ps, msg: String) {
        if self.notes.len() < 10_000 {
            self.notes.push(BoardNote { at, msg });
        }
    }

    // TRLC-LINKS: REQ-SIM-017, REQ-SIM-042
    /// `chip` sets its drive of the wire on `port` at `at`.
    fn drive(&mut self, (chip, port): (ChipId, Port), at: Ps, d: Drive) {
        let Some(n) = self.net_of(chip, port) else {
            return;
        };
        let net = &mut self.nets[n];
        let NetKind::Wire(_) = net.kind else {
            let msg = format!(
                "{} {:?}: level on channel net {}",
                self.names[chip], port, net.name
            );
            self.note(at, msg);
            return;
        };
        let m = net.members.iter().position(|&x| x == (chip, port)).unwrap();
        net.drive[m] = d;
        let (lvl, short) = net.resolve();
        if short {
            let msg = format!("short on net {}", net.name);
            self.note(at, msg);
        }
        self.note_fight(n, at);
        self.set_level(n, (chip, at), lvl);
        self.tell_views(n, at, (m, matches!(d, Drive::Strong(_))));
    }

    // TRLC-LINKS: REQ-SIM-110
    /// Remember net `n` if more than one member drives it.
    fn note_fight(&mut self, n: usize, at: Ps) {
        let net = &self.nets[n];
        let strong = |d: &Drive| matches!(d, Drive::Strong(_));
        if net.drive.iter().filter(|d| strong(d)).count() < 2
            || self.fights.iter().any(|f| f.0 == net.name)
        {
            return;
        }
        let who = net
            .members
            .iter()
            .zip(&net.drive)
            .filter(|(_, d)| strong(d));
        let who: Vec<&str> = who.map(|(m, _)| self.names[m.0].as_str()).collect();
        self.fights.push((net.name.clone(), at, who.join(", ")));
    }

    // TRLC-LINKS: REQ-SIM-110
    /// The wires that two chips drove at once: net, first time, chips.
    pub fn fights(&self) -> &[(String, Ps, String)] {
        &self.fights
    }

    // TRLC-LINKS: REQ-SIM-042
    /// Set the resolved level of net `n`, tracing a change made by `chip` at `at`.
    fn set_level(&mut self, n: usize, (chip, at): (ChipId, Ps), lvl: Option<bool>) {
        let net = &mut self.nets[n];
        let changed = lvl != net.level;
        net.level = lvl;
        if !changed {
            return;
        }
        if let Some(t) = self.trace.as_mut() {
            t.push(TraceEntry {
                at,
                net: self.nets[n].name.clone(),
                from: self.names[chip].clone(),
                what: format!("{lvl:?}"),
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    /// Tell every member of net `n` whose outside view changed (including the driver `m`: when
    /// it releases the line, the others' level or the pull becomes visible to it). A member
    /// driving the net strongly itself (`strong`) reads its own output: no need to tell it.
    fn tell_views(&mut self, n: usize, at: Ps, (m, strong): (usize, bool)) {
        let net = &self.nets[n];
        let updates: Vec<(usize, Signal)> = (0..net.members.len())
            .map(|i| (i, net.view(i)))
            .filter(|(i, v)| net.seen[*i].as_ref() != Some(v))
            .collect();
        for (i, v) in updates {
            self.nets[n].seen[i] = Some(v.clone());
            if i == m && strong {
                continue;
            }
            let (c, p) = self.nets[n].members[i];
            self.deliver(c, at, (p, v));
        }
    }

    // TRLC-LINKS: REQ-SIM-042
    fn send(&mut self, (chip, port): (ChipId, Port), at: Ps, sig: Signal) {
        let Some(n) = self.net_of(chip, port) else {
            return;
        };
        let members = self.nets[n].members.clone();
        if let Some(t) = self.trace.as_mut() {
            t.push(TraceEntry {
                at,
                net: self.nets[n].name.clone(),
                from: self.names[chip].clone(),
                what: format!("{sig:?}"),
            });
        }
        for (c, p) in members {
            if (c, p) != (chip, port) {
                self.deliver(c, at, (p, sig.clone()));
            }
        }
    }
}

/// What a running chip sees of the rest of the board.
pub struct Io<'a> {
    me: ChipId,
    fabric: &'a mut Fabric,
    chips: &'a mut [Option<Box<dyn Chip>>],
}

impl<'a> Io<'a> {
    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-117
    /// The state of the whole board now, in the middle of a step: that of the running chip is
    /// `mine`. The chips after it are where the step before left them.
    #[cfg(feature = "snapshot")]
    pub fn board_text(&self, mine: String) -> Result<String, String> {
        let mut t = mine;
        for (id, c) in self.chips.iter().enumerate().filter(|c| c.0 != self.me) {
            let c = c.as_ref().ok_or_else(|| format!("chip {id} is in use"))?;
            t += &c.save_text()?;
        }
        t += &state_text("fabric", &*self.fabric)?;
        Ok(t)
    }
    // TRLC-LINKS: REQ-SIM-021
    pub fn me(&self) -> ChipId {
        self.me
    }
    // TRLC-LINKS: REQ-SIM-017
    /// Drive (Some) or release (None) a wire port at time `at`.
    pub fn drive(&mut self, port: Port, at: Ps, level: Option<bool>) {
        let d = level.map_or(Drive::Release, Drive::Strong);
        self.fabric.drive((self.me, port), at, d)
    }
    // TRLC-LINKS: REQ-SIM-017
    /// Set the full drive state (including a pad pull) of a wire port at time `at`.
    pub fn set_drive(&mut self, port: Port, at: Ps, d: Drive) {
        self.fabric.drive((self.me, port), at, d)
    }
    // TRLC-LINKS: REQ-SIM-017
    /// Send an asynchronous signal on a channel port.
    pub fn send(&mut self, port: Port, at: Ps, sig: Signal) {
        self.fabric.send((self.me, port), at, sig)
    }
    // TRLC-LINKS: REQ-SIM-017
    /// Current resolved level of the wire on `port` (None if floating or unconnected).
    pub fn level(&self, port: Port) -> Option<bool> {
        self.fabric
            .net_of(self.me, port)
            .and_then(|n| self.fabric.nets[n].level)
    }
    // TRLC-LINKS: REQ-SIM-017
    pub fn connected(&self, port: Port) -> bool {
        self.fabric.net_of(self.me, port).is_some()
    }
    // TRLC-LINKS: REQ-SIM-009
    /// Report a board-level diagnostic.
    pub fn note(&mut self, at: Ps, msg: impl Into<String>) {
        self.fabric.note(at, msg.into())
    }

    // TRLC-LINKS: REQ-SIM-013, REQ-SIM-021
    /// Synchronous request to whoever else is on the net of `port`. The peer is first run up
    /// to `at`. A peer that is itself the caller of the current call chain (re-entrant) cannot
    /// answer: that is reported and answered with [`Response::None`].
    pub fn call(&mut self, port: Port, at: Ps, req: &Request) -> Response {
        let Some((pc, pp)) = self.peer(port) else {
            return Response::None;
        };
        self.fabric.stats.sync_calls += 1;
        self.advance_callee_pair(pc, at);
        let Some(mut chip) = self.chips[pc].take() else {
            let msg = format!("re-entrant call into {} on {:?}", self.fabric.names[pc], pp);
            self.fabric.note(at, msg);
            return Response::None;
        };
        let r = {
            let caller = self.me;
            let mut io = Io {
                me: pc,
                fabric: &mut *self.fabric,
                chips: &mut *self.chips,
            };
            // A lockstep partner in an active pair is already within the bound of the caller: it
            // answers at its own time, without running (running it could make it call back into
            // the caller, which is busy).
            if !io.fabric.in_step_with(caller, (pc, &*chip)) {
                catch_up((&mut *chip, pc), at, &mut io);
            }
            // a callee may overshoot by part of an instruction; more than LATE_CALL_PS is late
            let ahead = chip.now().saturating_sub(at);
            if ahead > chip.late_tolerance(pp.kind) && !chip.order_free_calls() {
                io.fabric
                    .record_late_call((caller, (pc, pp)), (at, ahead), chip.now());
            }
            chip.call(CallIn { at, port: pp, req }, &mut io)
        };
        self.chips[pc] = Some(chip);
        r
    }

    // TRLC-LINKS: REQ-SIM-013, REQ-SIM-021
    /// A callee `pc` with an active lockstep partner is brought to `at` together with it.
    fn advance_callee_pair(&mut self, pc: ChipId, at: Ps) {
        let Some(p) = self.fabric.partner.get(pc).copied().flatten() else {
            return;
        };
        if p != self.me && self.chips[p].is_some() && self.chips[pc].is_some() {
            advance_pair(self.world(), (pc, at), (p, 0));
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    /// The first other member of the net on `port`, if connected.
    fn peer(&self, port: Port) -> Option<(ChipId, Port)> {
        let n = self.fabric.net_of(self.me, port)?;
        self.fabric.nets[n]
            .members
            .iter()
            .copied()
            .find(|&(c, _)| c != self.me)
    }

    // TRLC-LINKS: REQ-SIM-021
    /// The fabric and the chips, without the identity of the running chip.
    fn world(&mut self) -> World<'_> {
        World {
            fabric: &mut *self.fabric,
            chips: &mut *self.chips,
        }
    }
}

/// The routing and the chips of a board, borrowed to advance some of them.
struct World<'a> {
    fabric: &'a mut Fabric,
    chips: &'a mut [Option<Box<dyn Chip>>],
}

impl Fabric {
    // TRLC-LINKS: REQ-SIM-013
    /// Whether callee `pc` is the lockstep partner of `caller` in an active pair.
    fn in_step_with(&self, caller: ChipId, (pc, chip): (ChipId, &dyn Chip)) -> bool {
        self.partner.get(caller).copied().flatten() == Some(pc)
            && (self.in_lockstep[caller] || chip.lockstep_bound().is_some())
    }

    // TRLC-LINKS: REQ-SIM-013
    /// Count a synchronous call from `caller` to `callee` at `at` that found the callee `ahead`
    /// ps past it (at `callee_now`), keeping the first few as examples.
    fn record_late_call(
        &mut self,
        (caller, (pc, pp)): (ChipId, (ChipId, Port)),
        (at, ahead): (Ps, Ps),
        callee_now: Ps,
    ) {
        let fl = &mut self.stats.first_late;
        *fl = Some(fl.map_or(at, |x| x.min(at)));
        let e = self
            .stats
            .late_calls
            .entry((
                format!("{} from {}", self.names[pc], self.names[caller]),
                format!("{:?}", pp.kind),
            ))
            .or_default();
        e.0 += 1;
        e.1 = e.1.max(ahead);
        let n_call = self
            .stats
            .late_examples
            .iter()
            .filter(|e| e.contains(" call "))
            .count();
        if n_call < 12 {
            let ex = format!(
                "{:?} call at {at} ps from {} reached {} at {} ps",
                pp.kind, self.names[caller], self.names[pc], callee_now
            );
            self.stats.late_examples.push(ex);
        }
    }
}

// TRLC-LINKS: REQ-SIM-013
/// The bound a lockstep pair runs at now: either side's (the smaller if both), while both
/// can exchange words.
fn pair_bound(a: &dyn Chip, b: &dyn Chip) -> Option<Ps> {
    if !a.lockstep_ready() || !b.lockstep_ready() {
        return None;
    }
    match (a.lockstep_bound(), b.lockstep_bound()) {
        (Some(x), Some(y)) => Some(x.min(y)),
        (x, y) => x.or(y),
    }
}

// TRLC-LINKS: REQ-SIM-013, REQ-SIM-021
/// Bring chip `a` to `ta` and its lockstep partner `b` (both in `chips`) to at least `tb`.
/// While either reports a lockstep bound `l`, they advance alternately, the one behind first
/// and never more than `l` past the other, so every timed word between them arrives within
/// `l` of its time; `b` is taken no further than its goal unless `a` needs it (it may still
/// have to answer other callers at earlier times, such as the host's SPI frames).
fn advance_pair(mut w: World<'_>, (a, ta): (ChipId, Ps), (b, tb): (ChipId, Ps)) {
    for _ in 0..10_000_000u32 {
        let (Some(ca), Some(cb)) = (w.chips[a].as_ref(), w.chips[b].as_ref()) else {
            return;
        };
        let (na, nb) = (ca.now(), cb.now());
        let bound = pair_bound(&**ca, &**cb);
        w.fabric.in_lockstep[a] = bound.is_some();
        w.fabric.in_lockstep[b] = bound.is_some();
        let Some(l) = bound else {
            // no lockstep: only `a` has to move (the caller handles it)
            return;
        };
        // `b` must stay within `l` of `a` while `a` runs to ta
        let goal_b = tb.max(ta.saturating_sub(l));
        if na >= ta && nb >= goal_b {
            return;
        }
        let (x, nx, goal, other) = behind_first((a, na, ta), (b, nb, goal_b));
        if !w.advance_one((x, nx), goal.min(other + l).max(nx + 1)) {
            return;
        }
    }
}

// TRLC-LINKS: REQ-SIM-013
/// Which of a lockstep pair `(id, now, goal)` moves next: `a` while it is not ahead of `b` and
/// short of its goal, or once `b` has reached its own; returns the mover, its time, its goal
/// and the other's time.
fn behind_first(
    (a, na, ta): (ChipId, Ps, Ps),
    (b, nb, goal_b): (ChipId, Ps, Ps),
) -> (ChipId, Ps, Ps, Ps) {
    if (na <= nb && na < ta) || nb >= goal_b {
        (a, na, ta, nb)
    } else {
        (b, nb, goal_b, na)
    }
}

impl World<'_> {
    // TRLC-LINKS: REQ-SIM-021
    /// Run chip `x` (now at `nx`) to `target`; false if it made no progress or halted.
    fn advance_one(&mut self, (x, nx): (ChipId, Ps), target: Ps) -> bool {
        let mut chip = self.chips[x].take().expect("pair member");
        {
            let mut io = Io {
                me: x,
                fabric: &mut *self.fabric,
                chips: &mut *self.chips,
            };
            catch_up((&mut *chip, x), target, &mut io);
        }
        let stuck = chip.now() == nx || chip.halted();
        self.chips[x] = Some(chip);
        !stuck
    }
}

/// Lateness of a synchronous call or signal beyond which it is counted as late
/// (instruction-level overshoot of the receiver, and GPIO input synchronisers, are below it).
pub const LATE_CALL_PS: Ps = 100_000;

/// One quantum in this many is timed for the per-chip wall statistics.
const WALL_SAMPLE: u64 = 32;

// TRLC-LINKS: REQ-SIM-013, REQ-SIM-021
/// Run `chip` up to `t`, delivering its inbox at the exact times.
fn catch_up((chip, id): (&mut dyn Chip, ChipId), t: Ps, io: &mut Io<'_>) {
    if follow_time((&mut *chip, id), t, io) {
        return;
    }
    let mut guard = 0u32;
    loop {
        deliver_due((&mut *chip, id), io);
        let now = chip.now();
        if now >= t || chip.halted() {
            return;
        }
        let lim = io.fabric.inbox[id]
            .next_time()
            .map_or(t, |x| x.min(t))
            .max(now);
        if lim == now {
            continue;
        }
        run_timed((&mut *chip, id), lim, io);
        record_overrun((&*chip, id), lim, io);
        guard = if chip.now() == now { guard + 1 } else { 0 };
        if guard > 1000 {
            let msg = format!("{} makes no progress at {now} ps", chip.name());
            io.fabric.note(now, msg);
            return;
        }
    }
}

// TRLC-LINKS: REQ-SIM-013, REQ-SIM-021
/// Run a chip that only follows time, with no input due by `t`, up to `t`; false (nothing
/// done) for any other. The loop of [`catch_up`] would end in the same single `run`: an equal
/// shortcut, not a different schedule.
#[inline]
fn follow_time((chip, id): (&mut dyn Chip, ChipId), t: Ps, io: &mut Io<'_>) -> bool {
    if !chip.time_only() || io.fabric.inbox[id].next_time().is_some_and(|x| x <= t) {
        return false;
    }
    if chip.now() < t {
        if let Some(a) = io.fabric.asked.get_mut(id) {
            *a = t;
        }
        chip.run(t, io);
    }
    true
}

// TRLC-LINKS: REQ-SIM-013, REQ-SIM-021
/// Deliver every inbox entry of `id` that is due at the chip's current time, counting late ones.
fn deliver_due((chip, id): (&mut dyn Chip, ChipId), io: &mut Io<'_>) {
    while let Some(d) = io.fabric.inbox[id].pop_due(chip.now()) {
        let late = io
            .fabric
            .reached(id, chip.now(), (chip.max_overrun(), chip.last_step_start()))
            .saturating_sub(d.at);
        // power-on levels (time 0) reaching a chip that starts later are not late, nor are
        // inputs of an order-free chip (it keeps per-input state, time in the signal)
        if late > LATE_CALL_PS && d.at > 0 && !chip.order_free_calls() {
            record_late_signal((&*chip, id), (&d, late), io);
        }
        chip.input(
            SignalIn {
                at: d.at,
                port: d.port,
                sig: &d.sig,
            },
            io,
        );
    }
}

// TRLC-LINKS: REQ-SIM-013
/// Count a signal `late` ps past its time and keep the first few as examples.
fn record_late_signal(
    (chip, id): (&dyn Chip, ChipId),
    (d, late): (&Delivery, Ps),
    io: &mut Io<'_>,
) {
    io.fabric.stats.late_signals += 1;
    let fl = &mut io.fabric.stats.first_late;
    *fl = Some(fl.map_or(d.at, |x| x.min(d.at)));
    io.fabric.stats.max_late = io.fabric.stats.max_late.max(late);
    let n_sig = io
        .fabric
        .stats
        .late_examples
        .iter()
        .filter(|e| e.contains(" signal "))
        .count();
    if n_sig < 12 && late > LATE_CALL_PS {
        let ex = format!(
            "{:?} signal at {} ps on {:?} reached {} at {} ps (run to {} ps)",
            d.sig,
            d.at,
            d.port,
            io.fabric.names[id],
            chip.now(),
            io.fabric.asked.get(id).copied().unwrap_or(0)
        );
        io.fabric
            .stats
            .late_examples
            .push(ex.chars().take(200).collect());
    }
}

// TRLC-LINKS: REQ-SIM-021
/// Run `chip` to `lim`. Per-chip wall time is sampled (one quantum in WALL_SAMPLE, scaled):
/// reading the clock around every run call costs more than many chips' work per quantum.
fn run_timed((chip, id): (&mut dyn Chip, ChipId), lim: Ps, io: &mut Io<'_>) {
    if let Some(a) = io.fabric.asked.get_mut(id) {
        *a = lim;
    }
    if !io.fabric.stats.quanta.is_multiple_of(WALL_SAMPLE) {
        chip.run(lim, io);
        return;
    }
    let w0 = Instant::now();
    chip.run(lim, io);
    let dt = w0.elapsed() * WALL_SAMPLE as u32;
    if let Some(w) = io.fabric.stats.wall.get_mut(id) {
        *w += dt;
    }
}

// TRLC-LINKS: REQ-SIM-013
/// Keep the largest overrun of `chip` past `lim` (or its largest share of the allowance).
fn record_overrun((chip, id): (&dyn Chip, ChipId), lim: Ps, io: &mut Io<'_>) {
    let ov = chip.now().saturating_sub(lim);
    if ov == 0 {
        return;
    }
    let Some(e) = io.fabric.stats.overrun.get_mut(id) else {
        return;
    };
    if chip.last_step_start().is_some() {
        // exact rule (the step's start is known): no allowance, keep the largest
        // (allowance 0 marks it)
        if ov > e.0 {
            *e = (ov, 0);
        }
        return;
    }
    let a = chip.max_overrun().max(LATE_CALL_PS);
    // keep the largest share of the allowance
    if e.1 == 0 || ov as u128 * e.1 as u128 > e.0 as u128 * a as u128 {
        *e = (ov, a);
    }
}

/// Why `run_until` returned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum StopReason {
    /// Reached the requested time.
    Time,
    /// A chip is halted (debugger) or asked to stop.
    Halted(ChipId),
    /// The stop predicate fired.
    Predicate,
    /// Every chip is idle with nothing scheduled.
    Idle,
}

// ENGMODEL-LINKS: FLOW-BOARD-STEP, DO-SIGNAL, DO-BUS-ACCESS, DO-TRACE
/// The co-simulation: chips plus their wiring.
// ENGMODEL-LINKS: IF-COSIM-RUN, IF-TRACE
pub struct Board {
    chips: Vec<Option<Box<dyn Chip>>>,
    pub fabric: Fabric,
    now: Ps,
    /// Quantum length (default 1 µs).
    pub quantum: Ps,
    /// Run [`Board::run_until`] speculatively with a longer quantum (see [`Speculate`]).
    pub speculate: Option<Speculate>,
    /// Output that leaves the simulator while a speculative span runs (see [`SpanIo`]).
    pub span_io: Option<Box<dyn SpanIo>>,
    /// Current speculative span length (grows while spans are kept, see [`Speculate`]).
    spec_span: Ps,
}

/// Whatever a chip sends out of the simulator during [`Chip::run`] (diagnostics printed to
/// stderr, a socket, a file) must not happen twice when a speculative span is run again: the
/// board calls `begin` before a speculative span, then `commit` (release what was held back)
/// if the span is kept or `abort` (drop it) before the span is run again. Chip state, including
/// USB endpoint queues, eMMC contents and fault counters, is rolled back with the snapshot;
/// the CLI exchanges USB/IP packets, script events and console output with the board only
/// between `run_until` calls, never inside a span.
pub trait SpanIo: Send {
    fn begin(&mut self);
    fn commit(&mut self);
    fn abort(&mut self);
}

/// Speculative long quanta with the timing of the fine quantum: a span of time is run with
/// `quantum` from a snapshot; if any synchronous call or signal in it was late (the same
/// count [`Stats`] reports), the board returns to the snapshot and runs the span again with
/// [`Board::quantum`]. A kept span has no late delivery at all, so the run is exactly as
/// strict as one with the fine quantum throughout, only fewer quanta are spent where no
/// chip later in the order talks to one before it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Speculate {
    /// Quantum inside a speculative span.
    pub quantum: Ps,
    /// Length of one span (one snapshot each).
    pub span: Ps,
}

impl Default for Board {
    // TRLC-LINKS: REQ-SIM-017
    fn default() -> Self {
        Self::new()
    }
}

impl Board {
    // TRLC-LINKS: REQ-SIM-017
    pub fn new() -> Self {
        Board {
            chips: Vec::new(),
            fabric: Fabric::default(),
            now: 0,
            quantum: sim_core::PS_PER_US,
            speculate: None,
            span_io: None,
            spec_span: 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    /// Add a chip; chips run in the order they were added.
    pub fn add(&mut self, chip: Box<dyn Chip>) -> ChipId {
        self.fabric.names.push(chip.name().to_string());
        self.chips.push(Some(chip));
        self.fabric.inbox.push(Inbox::default());
        self.fabric.stats.wall.push(Duration::ZERO);
        self.fabric.stats.overrun.push((0, 0));
        self.fabric.partner.push(None);
        self.fabric.in_lockstep.push(false);
        self.fabric.asked.push(0);
        self.chips.len() - 1
    }

    // TRLC-LINKS: REQ-SIM-013
    /// Make `a` and `b` lockstep partners: while either reports [`Chip::lockstep_bound`], they
    /// advance interleaved, never more than that bound apart (e.g. two DSPs joined by link
    /// ports, whose words would otherwise reach a partner that has already run past them).
    pub fn set_lockstep(&mut self, a: ChipId, b: ChipId) {
        self.fabric.partner[a] = Some(b);
        self.fabric.partner[b] = Some(a);
    }
    // TRLC-LINKS: REQ-SIM-013
    /// Remove all lockstep pairs (faster; words between former partners may then be late).
    pub fn clear_lockstep(&mut self) {
        self.fabric.partner.iter_mut().for_each(|p| *p = None);
        self.fabric.in_lockstep.iter_mut().for_each(|p| *p = false);
    }

    // TRLC-LINKS: REQ-SIM-021
    pub fn now(&self) -> Ps {
        self.now
    }
    // TRLC-LINKS: REQ-SIM-017
    pub fn chip_count(&self) -> usize {
        self.chips.len()
    }
    // TRLC-LINKS: REQ-SIM-017
    pub fn name(&self, id: ChipId) -> &str {
        &self.fabric.names[id]
    }
    // TRLC-LINKS: REQ-SIM-017
    pub fn find(&self, name: &str) -> Option<ChipId> {
        self.fabric.names.iter().position(|n| n == name)
    }

    // TRLC-LINKS: REQ-SIM-017
    /// Connect ports into a net. A port can be on one net only.
    pub fn connect(&mut self, name: &str, kind: NetKind, members: &[(ChipId, Port)]) -> usize {
        let n = self.fabric.nets.len();
        for &m in members {
            assert!(
                self.fabric.net_of(m.0, m.1).is_none(),
                "port {:?} of chip {} already on a net",
                m.1,
                m.0
            );
            let i = self.fabric.index.partition_point(|e| e.0 < m);
            self.fabric.index.insert(i, (m, n));
        }
        let (level, _) = Net {
            name: String::new(),
            kind,
            members: vec![],
            drive: vec![],
            level: None,
            seen: vec![],
        }
        .resolve();
        self.fabric.nets.push(Net {
            name: name.to_string(),
            kind,
            members: members.to_vec(),
            drive: vec![Drive::Release; members.len()],
            seen: vec![None; members.len()],
            level,
        });
        n
    }

    // TRLC-LINKS: REQ-SIM-017
    pub fn net(&self, name: &str) -> Option<&Net> {
        self.fabric.nets.iter().find(|n| n.name == name)
    }
    // TRLC-LINKS: REQ-SIM-017
    pub fn nets(&self) -> &[Net] {
        &self.fabric.nets
    }

    // TRLC-LINKS: REQ-SIM-017
    /// Deliver the initial (pull) level of every wire net to its members at time 0, so chips
    /// start from the board's idle levels.
    pub fn power_on(&mut self) {
        for n in 0..self.fabric.nets.len() {
            if let NetKind::Wire(_) = self.fabric.nets[n].kind {
                self.power_on_net(n);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    /// Deliver the idle view of wire net `n` to each of its members.
    fn power_on_net(&mut self, n: usize) {
        for i in 0..self.fabric.nets[n].members.len() {
            let v = self.fabric.nets[n].view(i);
            self.fabric.nets[n].seen[i] = Some(v.clone());
            let (c, p) = self.fabric.nets[n].members[i];
            self.fabric.deliver(c, self.now, (p, v));
        }
    }

    // TRLC-LINKS: REQ-SIM-017
    pub fn chip(&self, id: ChipId) -> &dyn Chip {
        self.chips[id].as_deref().expect("chip in use")
    }
    // TRLC-LINKS: REQ-SIM-017
    pub fn chip_mut(&mut self, id: ChipId) -> &mut dyn Chip {
        self.chips[id].as_deref_mut().expect("chip in use")
    }
    // TRLC-LINKS: REQ-SIM-017
    pub fn get<T: 'static>(&self, id: ChipId) -> Option<&T> {
        self.chips[id].as_ref()?.as_any().downcast_ref()
    }
    // TRLC-LINKS: REQ-SIM-017
    pub fn get_mut<T: 'static>(&mut self, id: ChipId) -> Option<&mut T> {
        self.chips[id].as_mut()?.as_any_mut().downcast_mut()
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Inject a signal from outside the board (scripted inputs, live audio) into a chip's
    /// port at time `at` (REQ-SIM-023: inputs are applied at simulated time).
    pub fn inject(&mut self, (chip, port): (ChipId, Port), at: Ps, sig: Signal) {
        self.fabric.deliver(chip, at.max(self.now), (port, sig));
    }

    // TRLC-LINKS: REQ-SIM-023
    /// Drive a wire net from outside the board, as a virtual member: the level goes to every
    /// member at `at` (or now if earlier).
    pub fn force_net(&mut self, net: usize, at: Ps, level: Option<bool>) {
        let at = at.max(self.now);
        let n = &mut self.fabric.nets[net];
        n.level = level;
        n.seen
            .iter_mut()
            .for_each(|x| *x = Some(Signal::Level(level)));
        for (c, p) in n.members.clone() {
            self.fabric.deliver(c, at, (p, Signal::Level(level)));
        }
    }

    // TRLC-LINKS: REQ-SIM-043, REQ-SIM-060
    /// Run with access to one chip and the routing, as if that chip were running (for
    /// front-ends that poke a chip between quanta, e.g. a USB/IP server or a GDB stub).
    pub fn with_chip<R>(
        &mut self,
        id: ChipId,
        f: impl FnOnce(&mut dyn Chip, &mut Io<'_>) -> R,
    ) -> R {
        let mut chip = self.chips[id].take().expect("chip in use");
        let r = {
            let mut io = Io {
                me: id,
                fabric: &mut self.fabric,
                chips: &mut self.chips,
            };
            f(&mut *chip, &mut io)
        };
        self.chips[id] = Some(chip);
        r
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Advance every chip to `t` (one quantum at a time; speculative spans with
    /// [`Board::speculate`]).
    pub fn run_until(&mut self, t: Ps) -> StopReason {
        match self.speculate {
            Some(sp) if sp.quantum > self.quantum => self.run_speculative(t, sp),
            _ => self.run_until_with(t, &mut |_| false),
        }
    }

    // TRLC-LINKS: REQ-SIM-013
    /// Late calls and signals counted so far, plus the signals still waiting in an inbox that
    /// will be late when delivered (sent near the end of a span to a chip already past them).
    fn late_count(&mut self) -> u64 {
        let s = &self.fabric.stats;
        let mut n = s.late_signals + s.late_calls.values().map(|v| v.0).sum::<u64>();
        let mut first = s.first_late;
        for id in 0..self.fabric.inbox.len() {
            let c = self.chip(id);
            if c.order_free_calls() {
                continue;
            }
            let now = self
                .fabric
                .reached(id, c.now(), (c.max_overrun(), c.last_step_start()));
            let late = self.fabric.inbox[id]
                .q
                .iter()
                .filter(|d| d.at > 0 && now.saturating_sub(d.at) > LATE_CALL_PS);
            for d in late {
                n += 1;
                first = Some(first.map_or(d.at, |x| x.min(d.at)));
            }
        }
        self.fabric.stats.first_late = first;
        n
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    fn run_speculative(&mut self, t: Ps, sp: Speculate) -> StopReason {
        let base = sp.span.max(sp.quantum);
        // the snapshot of the last kept span: its buffers take the next snapshot
        let mut spare: Option<Board> = None;
        loop {
            if self.now >= t {
                return StopReason::Time;
            }
            if self.spec_span < base {
                self.spec_span = base;
            }
            // a short call (a USB host or a debugger stepping the board) is not worth a
            // snapshot: fine quanta
            if t - self.now < base / 2 {
                return self.run_until_with(t, &mut |_| false);
            }
            if let Some(r) = self.speculative_span(t, (sp.quantum, base), &mut spare) {
                return r;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    /// One speculative span towards `t` with the coarse `quantum` (`base` is the configured
    /// span): kept if it adds no late delivery, else replayed with the fine quantum up to just
    /// past the first one. `spare` holds the snapshot buffers for the next span. Some when the
    /// run has to stop.
    fn speculative_span(
        &mut self,
        t: Ps,
        (quantum, base): (Ps, Ps),
        spare: &mut Option<Board>,
    ) -> Option<StopReason> {
        let span_end = (self.now + self.spec_span).min(t);
        let w0 = Instant::now();
        let Some(snap) = self.snapshot_reuse(spare.take()) else {
            // a chip cannot be copied: fine quanta from here on
            self.speculate = None;
            return Some(self.run_until_with(t, &mut |_| false));
        };
        self.fabric.stats.spec_snapshot_wall += w0.elapsed();
        self.fabric.stats.first_late = None;
        let late0 = self.late_count();
        let fine = self.quantum;
        self.quantum = quantum;
        if let Some(o) = self.span_io.as_mut() {
            o.begin();
        }
        let r = self.run_until_with(span_end, &mut |_| false);
        self.quantum = fine;
        if self.late_count() == late0 {
            if let Some(o) = self.span_io.as_mut() {
                o.commit();
            }
            self.fabric.stats.spec_kept += 1;
            // quiet: longer spans, fewer snapshots (up to 16 times the configured span)
            self.spec_span = (self.spec_span * 2).min(base * 16);
            *spare = Some(snap);
            return (r != StopReason::Time).then_some(r);
        }
        // Discard the attempt: its output never leaves the simulator.
        if let Some(o) = self.span_io.as_mut() {
            o.abort();
        }
        let first_late = self.fabric.stats.first_late.unwrap_or(span_end);
        *spare = Some(self.roll_back(snap));
        self.spec_span = base;
        // the fine quantum up to just past the first late delivery; speculative again after
        let fine_end = (first_late + quantum)
            .div_ceil(self.quantum)
            .saturating_mul(self.quantum)
            .clamp(self.now + 1, span_end);
        let r = self.run_until_with(fine_end, &mut |_| false);
        (r != StopReason::Time).then_some(r)
    }

    // TRLC-LINKS: REQ-SIM-020
    /// Return to `snap`, keeping the I/O and the wall-clock figures (they measure the cost of
    /// the discarded attempt); returns the discarded board.
    fn roll_back(&mut self, snap: Board) -> Board {
        let wall = std::mem::take(&mut self.fabric.stats.wall);
        let wall_total = self.fabric.stats.wall_total;
        let snap_wall = self.fabric.stats.spec_snapshot_wall;
        let io = self.span_io.take();
        let discarded = std::mem::replace(self, snap);
        self.span_io = io;
        self.after_restore_all();
        self.fabric.stats.wall = wall;
        self.fabric.stats.wall_total = wall_total;
        self.fabric.stats.spec_snapshot_wall = snap_wall;
        self.fabric.stats.spec_replayed += 1;
        discarded
    }

    // TRLC-LINKS: REQ-SIM-020
    /// Tell every chip that the board was restored from a snapshot.
    fn after_restore_all(&mut self) {
        for c in self.chips.iter_mut().flatten() {
            c.after_restore();
        }
    }

    // TRLC-LINKS: REQ-SIM-021, REQ-SIM-022, REQ-SIM-044
    /// Advance to `t`, checking `stop` after every quantum.
    pub fn run_until_with(&mut self, t: Ps, stop: &mut dyn FnMut(&Board) -> bool) -> StopReason {
        let w0 = Instant::now();
        let r = loop {
            if let Some(h) = (0..self.chips.len()).find(|&i| self.chip(i).halted()) {
                break StopReason::Halted(h);
            }
            if self.now >= t {
                break StopReason::Time;
            }
            let Some(end) = self.quantum_end(t) else {
                // Nothing will ever happen: every chip waits for an input from outside.
                self.set_all_time(t);
                break StopReason::Idle;
            };
            self.step_to(end);
            if stop(self) {
                break StopReason::Predicate;
            }
        };
        self.fabric.stats.wall_total += w0.elapsed();
        r
    }

    // TRLC-LINKS: REQ-SIM-021
    /// The end of the next quantum towards `t`, or None if nothing will ever happen. Steps end
    /// on the absolute grid of the quantum (not `now + quantum`), so that runs with different
    /// step lengths cut time at common points. Idle time is skipped: if nothing happens before
    /// the grid point anywhere, the step jumps to the next event (no grid alignment needed).
    fn quantum_end(&self, t: Ps) -> Option<Ps> {
        let q = self.quantum.max(1);
        let end = ((self.now / q + 1) * q).min(t);
        let mut next: Option<Ps> = None;
        for i in 0..self.chips.len() {
            let own = self.chip(i).next_event();
            for x in [own, self.fabric.inbox[i].next_time()]
                .into_iter()
                .flatten()
            {
                // one thing to do in this quantum is enough to know its end
                if x <= end {
                    return Some(end);
                }
                next = Some(next.map_or(x, |n| n.min(x)));
            }
        }
        Some(next?.min(t))
    }

    // TRLC-LINKS: REQ-SIM-021
    fn set_all_time(&mut self, t: Ps) {
        self.step_to(t);
    }

    // TRLC-LINKS: REQ-SIM-013, REQ-SIM-021
    /// Mark whether chip `id` and its partner `p` are in lockstep, and if so bring both to `end`.
    fn step_pair(&mut self, (id, p): (ChipId, ChipId), end: Ps) {
        let active = pair_bound(self.chip(id), self.chip(p)).is_some();
        self.fabric.in_lockstep[id] = active;
        self.fabric.in_lockstep[p] = active;
        if active {
            let w = World {
                fabric: &mut self.fabric,
                chips: &mut self.chips,
            };
            advance_pair(w, (id, end), (p, end));
        }
    }

    // TRLC-LINKS: REQ-SIM-021
    /// One quantum: every chip in order up to `end`.
    fn step_to(&mut self, end: Ps) {
        for id in 0..self.chips.len() {
            if let Some(p) = self.fabric.partner[id] {
                self.step_pair((id, p), end);
            }
            let mut chip = self.chips[id].take().expect("chip in use");
            {
                let mut io = Io {
                    me: id,
                    fabric: &mut self.fabric,
                    chips: &mut self.chips,
                };
                catch_up((&mut *chip, id), end, &mut io);
            }
            self.chips[id] = Some(chip);
        }
        self.now = end;
        self.fabric.stats.quanta += 1;
    }

    // TRLC-LINKS: REQ-SIM-017
    /// Chip names in board order.
    pub fn chip_names(&self) -> Vec<String> {
        self.chips
            .iter()
            .map(|c| c.as_ref().map(|c| c.name().to_string()).unwrap_or_default())
            .collect()
    }

    // TRLC-LINKS: REQ-SIM-020
    /// The whole board state as bytes (time, nets, inboxes, every chip's [`Chip::save`]).
    #[cfg(feature = "snapshot")]
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let mut chips = Vec::with_capacity(self.chips.len());
        for c in &self.chips {
            let c = c.as_ref().ok_or("chip in use")?;
            chips.push(c.save().map_err(|e| format!("{}: {e}", c.name()))?);
        }
        save_state(&(self.now, self.quantum, &self.fabric, chips))
    }

    // TRLC-LINKS: REQ-SIM-020
    /// Restore a state from [`Board::save`] into a board built the same way (same chips in the
    /// same order, same firmware and options).
    #[cfg(feature = "snapshot")]
    pub fn load(&mut self, data: &[u8]) -> Result<(), String> {
        let (now, quantum, fabric, chips): (Ps, Ps, Fabric, Vec<Vec<u8>>) = load_state(data)?;
        if chips.len() != self.chips.len() || fabric.nets.len() != self.fabric.nets.len() {
            return Err("snapshot is from a board with other chips or nets".into());
        }
        for (c, d) in self.chips.iter_mut().zip(&chips) {
            let c = c.as_mut().ok_or("chip in use")?;
            c.load(d).map_err(|e| format!("{}: {e}", c.name()))?;
        }
        self.now = now;
        self.quantum = quantum;
        let wall = std::mem::take(&mut self.fabric.stats.wall);
        let wall_total = self.fabric.stats.wall_total;
        self.fabric = fabric;
        self.fabric.stats.wall = wall;
        self.fabric.stats.wall_total = wall_total;
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-020
    /// A copy of the whole board state (all chips, inboxes, nets, time); None if a chip
    /// cannot be copied ([`Chip::snapshot`]).
    pub fn snapshot(&self) -> Option<Board> {
        let mut chips = Vec::with_capacity(self.chips.len());
        for c in &self.chips {
            chips.push(Some(c.as_ref()?.snapshot()?));
        }
        Some(Board {
            chips,
            fabric: self.fabric.clone(),
            now: self.now,
            quantum: self.quantum,
            speculate: self.speculate,
            span_io: None,
            spec_span: self.spec_span,
        })
    }
    // TRLC-LINKS: REQ-SIM-020
    /// [`Board::snapshot`] reusing an older snapshot's allocations ([`Chip::snapshot_reuse`]).
    fn snapshot_reuse(&mut self, spare: Option<Board>) -> Option<Board> {
        let mut old: Vec<Option<Box<dyn Chip>>> = match spare {
            Some(b) if b.chips.len() == self.chips.len() => b.chips,
            _ => (0..self.chips.len()).map(|_| None).collect(),
        };
        let mut chips = Vec::with_capacity(self.chips.len());
        for (i, c) in self.chips.iter_mut().enumerate() {
            chips.push(Some(c.as_mut()?.snapshot_reuse(old[i].take())?));
        }
        Some(Board {
            chips,
            fabric: self.fabric.clone(),
            now: self.now,
            quantum: self.quantum,
            speculate: self.speculate,
            span_io: None,
            spec_span: self.spec_span,
        })
    }

    // TRLC-LINKS: REQ-SIM-020
    /// Return to a snapshot (the snapshot stays usable for further restores).
    pub fn restore(&mut self, s: &Board) -> bool {
        let Some(b) = s.snapshot() else {
            return false;
        };
        let io = self.span_io.take();
        *self = b;
        self.span_io = io;
        self.after_restore_all();
        true
    }

    /// Speed report: simulated time per wall time, per chip and in total.
    pub fn speed_report(&self) -> SpeedReport {
        let total = self.fabric.stats.wall_total.as_secs_f64();
        let sim = self.now as f64 / sim_core::PS_PER_S as f64;
        let chips = (0..self.chips.len())
            .map(|i| {
                let c = self.chip(i).counters();
                let w = self.fabric.stats.wall[i].as_secs_f64();
                ChipSpeed {
                    name: self.fabric.names[i].clone(),
                    wall_s: w,
                    instructions: c.instructions,
                    mips: if w > 0.0 {
                        c.instructions as f64 / w / 1e6
                    } else {
                        0.0
                    },
                }
            })
            .collect();
        SpeedReport {
            sim_s: sim,
            wall_s: total,
            ratio: if total > 0.0 { sim / total } else { 0.0 },
            chips,
        }
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ChipSpeed {
    pub name: String,
    pub wall_s: f64,
    pub instructions: u64,
    pub mips: f64,
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct SpeedReport {
    pub sim_s: f64,
    pub wall_s: f64,
    /// Simulated seconds per wall second (1.0 = real time).
    pub ratio: f64,
    pub chips: Vec<ChipSpeed>,
}

impl fmt::Display for SpeedReport {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "simulated {:.6} s in {:.3} s wall: {:.4}x real time",
            self.sim_s, self.wall_s, self.ratio
        )?;
        for c in &self.chips {
            writeln!(
                f,
                "  {:<8} {:>9.3} s wall {:>14} instr {:>9.2} MIPS",
                c.name, c.wall_s, c.instructions, c.mips
            )?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::PS_PER_US;

    /// Toggles its pin every `period` and counts edges seen on its input pin; as SPI master
    /// it exchanges a word with its peer at every toggle.
    #[derive(Clone)]
    struct Toy {
        name: String,
        now: Ps,
        period: Option<Ps>,
        next: Ps,
        level: bool,
        seen: Vec<(Ps, Option<bool>)>,
        answers: Vec<u32>,
        counter: u32,
        /// Declares itself [`Chip::time_only`] when it has no period.
        time_only: bool,
    }

    impl Toy {
        fn new(name: &str, period: Option<Ps>) -> Self {
            Toy {
                name: name.into(),
                now: 0,
                period,
                next: period.unwrap_or(0),
                level: false,
                seen: vec![],
                answers: vec![],
                counter: 0,
                time_only: false,
            }
        }
    }

    impl Chip for Toy {
        fn name(&self) -> &str {
            &self.name
        }
        fn now(&self) -> Ps {
            self.now
        }
        fn run(&mut self, until: Ps, io: &mut Io<'_>) {
            while let Some(p) = self.period {
                if self.next > until {
                    break;
                }
                self.now = self.next;
                self.level = !self.level;
                io.drive(Port::pin(0), self.now, Some(self.level));
                if let Response::Word(w) = io.call(
                    Port::new(PortKind::Spi, 0),
                    self.now,
                    &Request::SpiExchange {
                        mosi: self.counter,
                        bits: 16,
                        mode: SpiMode {
                            cpol: true,
                            cpha: true,
                            lsb_first: false,
                            hz: 1,
                        },
                    },
                ) {
                    self.answers.push(w);
                }
                self.counter += 1;
                self.next += p;
            }
            self.now = until;
        }
        fn next_event(&self) -> Option<Ps> {
            self.period.map(|_| self.next)
        }
        fn time_only(&self) -> bool {
            self.time_only && self.period.is_none()
        }
        fn input(&mut self, SignalIn { at, sig, .. }: SignalIn<'_>, _io: &mut Io<'_>) {
            match sig {
                Signal::Level(l) => self.seen.push((at, *l)),
                Signal::Weak(v) => self.seen.push((at, Some(*v))),
                _ => {}
            }
        }
        fn call(&mut self, CallIn { at, req, .. }: CallIn<'_>, _io: &mut Io<'_>) -> Response {
            assert!(self.now >= at, "peer behind caller");
            match req {
                Request::SpiExchange { mosi, .. } => Response::Word(!mosi & 0xFFFF),
                _ => Response::None,
            }
        }
        impl_chip_any!();
    }

    fn board() -> (Board, ChipId, ChipId) {
        let mut b = Board::new();
        let a = b.add(Box::new(Toy::new("a", Some(3 * PS_PER_US / 2))));
        let c = b.add(Box::new(Toy::new("c", None)));
        b.connect(
            "wire",
            NetKind::Wire(Pull::Up),
            &[(a, Port::pin(0)), (c, Port::pin(0))],
        );
        b.connect(
            "spi",
            NetKind::Channel,
            &[
                (a, Port::new(PortKind::Spi, 0)),
                (c, Port::new(PortKind::Spi, 0)),
            ],
        );
        b.power_on();
        (b, a, c)
    }

    /// A receiver whose core stops only on its own clock grid.
    #[derive(Clone)]
    struct Coarse {
        now: Ps,
        seen: Vec<Ps>,
        /// Its instruction length (it stops only on this grid).
        cycle: Ps,
        /// What it declares as its longest overrun (0: the default).
        overrun: Ps,
        /// Its last step start ([`Chip::last_step_start`]): 0 none, 1 the start of its
        /// last instruction, 2 one past the asked time (a step begun after it).
        step: u8,
        asked: Ps,
    }
    impl Chip for Coarse {
        fn name(&self) -> &str {
            "coarse"
        }
        fn now(&self) -> Ps {
            self.now
        }
        fn run(&mut self, until: Ps, _: &mut Io<'_>) {
            // whole instructions, never short of `until`
            self.now = until.div_ceil(self.cycle) * self.cycle;
            self.asked = until;
        }
        fn last_step_start(&self) -> Option<Ps> {
            match self.step {
                1 => Some(self.now.saturating_sub(self.cycle)),
                2 => Some(self.asked + 1),
                _ => None,
            }
        }
        fn max_overrun(&self) -> Ps {
            if self.overrun > 0 {
                self.overrun
            } else {
                LATE_CALL_PS
            }
        }
        fn next_event(&self) -> Option<Ps> {
            Some(self.now)
        }
        fn input(&mut self, SignalIn { at, .. }: SignalIn<'_>, _: &mut Io<'_>) {
            self.seen.push(at);
        }
        impl_chip_any!();
    }
    /// A chip that toggles a wire 1 ps into every 100 ns step.
    #[derive(Clone)]
    struct Edges {
        now: Ps,
        level: bool,
    }
    impl Chip for Edges {
        fn name(&self) -> &str {
            "edges"
        }
        fn now(&self) -> Ps {
            self.now
        }
        fn run(&mut self, until: Ps, io: &mut Io<'_>) {
            // an edge 1 ps after the start of every 100 ns step
            let t = self.now / 100_000 * 100_000 + 1;
            if t > self.now && t <= until {
                self.level = !self.level;
                io.drive(Port::pin(0), t, Some(self.level));
            }
            self.now = until;
        }
        fn next_event(&self) -> Option<Ps> {
            Some(self.now)
        }
        fn input(&mut self, _: SignalIn<'_>, _: &mut Io<'_>) {}
        impl_chip_any!();
    }

    // TRLC-LINKS: REQ-SIM-021
    /// A receiver whose core stops on its own clock grid (here 7 ns) ends a little past the time
    /// it was run to; a wire edge from a chip later in the order is late by the quantum at
    /// most, measured from that time, not by the quantum plus the overshoot. Real lateness (a
    /// longer quantum) is still counted.
    #[test]
    fn lateness_is_measured_from_the_asked_time_not_the_core_overshoot() {
        // (quantum, instruction length, declared overrun, late expected): 7 ns cycles; a slow
        // core whose 230 ns instruction ends past `until` is late unless it declares that
        // overrun (Chip::max_overrun), or reports that its last step started at or before the
        // asked time (Chip::last_step_start: no allowance), and is late when that step started
        // after it, whatever it declares
        for (q, cycle, overrun, step, late) in [
            (LATE_CALL_PS, 7_000, 0, 0, false),
            (PS_PER_US, 7_000, 0, 0, true),
            (LATE_CALL_PS, 230_000, 0, 0, true),
            (LATE_CALL_PS, 230_000, 240_000, 0, false),
            (LATE_CALL_PS, 230_000, 0, 1, false),
            (LATE_CALL_PS, 1_000_000, 0, 1, false),
            (LATE_CALL_PS, 230_000, 240_000, 2, true),
        ] {
            let mut b = Board::new();
            let c = b.add(Box::new(Coarse {
                now: 0,
                seen: vec![],
                cycle,
                overrun,
                step,
                asked: 0,
            }));
            let e = b.add(Box::new(Edges {
                now: 0,
                level: false,
            }));
            b.connect(
                "w",
                NetKind::Wire(Pull::None),
                &[(c, Port::pin(0)), (e, Port::pin(0))],
            );
            b.quantum = q;
            b.run_until(20 * PS_PER_US);
            let cc: &Coarse = b.get(c).unwrap();
            assert!(cc.seen.len() >= 19, "{}", cc.seen.len());
            assert_eq!(
                b.fabric.stats.late_signals > 0,
                late,
                "quantum {q}, instruction {cycle}, overrun {overrun}, step {step}"
            );
        }
    }

    /// External output of a chip (stands for stderr): held back during a speculative span.
    #[derive(Default)]
    struct Tap {
        held: bool,
        pending: Vec<u32>,
        out: Vec<u32>,
    }
    type SharedTap = std::sync::Arc<std::sync::Mutex<Tap>>;
    struct TapIo(SharedTap);
    impl SpanIo for TapIo {
        fn begin(&mut self) {
            self.0.lock().unwrap().held = true;
        }
        fn commit(&mut self) {
            let mut t = self.0.lock().unwrap();
            t.held = false;
            let p = std::mem::take(&mut t.pending);
            t.out.extend(p);
        }
        fn abort(&mut self) {
            let mut t = self.0.lock().unwrap();
            t.held = false;
            t.pending.clear();
        }
    }

    // TRLC-LINKS: REQ-SIM-020, REQ-SIM-021
    /// Nothing leaves the simulator twice when a speculative span is run again: packets a chip
    /// queues for the outside (a USB endpoint) are taken between `run_until` calls and come
    /// out once and in order, a fault counter (eMMC cut after N writes) counts each write once,
    /// and output a chip sends out during its run (a diagnostic) is held until the span is kept.
    #[test]
    fn speculative_rollback_sends_external_output_exactly_once() {
        #[derive(Clone)]
        struct Dev {
            now: Ps,
            next: Ps,
            k: u32,
            queue: Vec<u32>,
            writes: u64,
            cut_at: Option<Ps>,
            tap: SharedTap,
        }
        impl Chip for Dev {
            fn name(&self) -> &str {
                "dev"
            }
            fn now(&self) -> Ps {
                self.now
            }
            fn run(&mut self, until: Ps, _: &mut Io<'_>) {
                while self.next <= until {
                    self.now = self.next;
                    self.queue.push(self.k);
                    self.writes += 1;
                    if self.writes == 10 && self.cut_at.is_none() {
                        self.cut_at = Some(self.now);
                    }
                    let mut t = self.tap.lock().unwrap();
                    if t.held {
                        t.pending.push(self.k);
                    } else {
                        t.out.push(self.k);
                    }
                    drop(t);
                    self.k += 1;
                    self.next += 3 * PS_PER_US;
                }
                self.now = until;
            }
            fn next_event(&self) -> Option<Ps> {
                Some(self.next)
            }
            fn input(&mut self, _: SignalIn<'_>, _: &mut Io<'_>) {}
            impl_chip_any!();
        }
        #[derive(Clone)]
        struct Pulse {
            now: Ps,
            done: bool,
        }
        impl Chip for Pulse {
            fn name(&self) -> &str {
                "pulse"
            }
            fn now(&self) -> Ps {
                self.now
            }
            fn run(&mut self, until: Ps, io: &mut Io<'_>) {
                let at = 25 * PS_PER_US + 50_000;
                if !self.done && until >= at {
                    io.drive(Port::pin(0), at, Some(false));
                    self.done = true;
                }
                self.now = until;
            }
            fn next_event(&self) -> Option<Ps> {
                (!self.done).then_some(25 * PS_PER_US + 50_000)
            }
            fn input(&mut self, _: SignalIn<'_>, _: &mut Io<'_>) {}
            impl_chip_any!();
        }
        let run = |spec: Option<Speculate>| {
            let tap: SharedTap = Default::default();
            let (mut b, a, _c) = board();
            let d = b.add(Box::new(Dev {
                now: 0,
                next: 1_000_000,
                k: 0,
                queue: vec![],
                writes: 0,
                cut_at: None,
                tap: tap.clone(),
            }));
            let p = b.add(Box::new(Pulse {
                now: 0,
                done: false,
            }));
            b.connect(
                "pulse",
                NetKind::Wire(Pull::Up),
                &[(a, Port::pin(1)), (p, Port::pin(0))],
            );
            b.quantum = LATE_CALL_PS;
            b.speculate = spec;
            b.span_io = Some(Box::new(TapIo(tap.clone())));
            // the "outside" (a USB host) takes the queued packets between calls
            let mut taken = vec![];
            for chunk in 1..=4 {
                b.run_until(chunk * 25 * PS_PER_US);
                let dev: &mut Dev = b.get_mut(d).unwrap();
                taken.append(&mut dev.queue);
            }
            let dev: &Dev = b.get(d).unwrap();
            let out = tap.lock().unwrap().out.clone();
            (taken, out, dev.writes, dev.cut_at, b.fabric.stats.clone())
        };
        let fine = run(None);
        let spec = run(Some(Speculate {
            quantum: 10 * PS_PER_US,
            span: 20 * PS_PER_US,
        }));
        let want: Vec<u32> = (0..34).collect();
        assert_eq!(fine.0, want);
        assert_eq!(spec.0, want, "packets once, in order");
        assert_eq!(spec.1, want, "external output once, in order");
        assert_cut_once_and_replayed(&fine, &spec);
    }

    /// What a run of the rollback test saw: packets taken, external output, writes, the cut
    /// time and the board statistics.
    type TapRun = (Vec<u32>, Vec<u32>, u64, Option<Ps>, Stats);

    /// The speculative run cut the eMMC at the same write as the fine one, ran a span again,
    /// and delivered nothing late.
    fn assert_cut_once_and_replayed(fine: &TapRun, spec: &TapRun) {
        assert_eq!((spec.2, spec.3), (fine.2, fine.3), "cut counter");
        assert_eq!(spec.3, Some(28 * PS_PER_US));
        assert!(spec.4.spec_replayed >= 1, "a span was run again");
        assert_eq!(spec.4.late_signals, 0);
    }

    // TRLC-LINKS: REQ-SIM-021
    /// Speculative long spans: a span in which a chip later in the order drives a wire of an
    /// earlier one (a late delivery with the long quantum) is run again with the fine quantum;
    /// quiet spans are kept. The result has the fine quantum's timing.
    #[test]
    fn speculative_spans_keep_the_fine_timing() {
        #[derive(Clone)]
        struct Pulse {
            now: Ps,
            at: Ps,
            done: bool,
        }
        impl Chip for Pulse {
            fn name(&self) -> &str {
                "pulse"
            }
            fn now(&self) -> Ps {
                self.now
            }
            fn run(&mut self, until: Ps, io: &mut Io<'_>) {
                if !self.done && until >= self.at {
                    io.drive(Port::pin(0), self.at, Some(false));
                    self.done = true;
                }
                self.now = until;
            }
            fn next_event(&self) -> Option<Ps> {
                (!self.done).then_some(self.at)
            }
            fn input(&mut self, _: SignalIn<'_>, _: &mut Io<'_>) {}
            impl_chip_any!();
        }
        // 25.05 us: late inside its span; 35.05 us: in the span's last quantum, so the late
        // delivery would only happen in the next span
        for at in [25 * PS_PER_US + 50_000, 35 * PS_PER_US + 50_000] {
            let run = |spec: Option<Speculate>| {
                let (mut b, a, _c) = board();
                let p = b.add(Box::new(Pulse {
                    now: 0,
                    at,
                    done: false,
                }));
                b.connect(
                    "pulse",
                    NetKind::Wire(Pull::Up),
                    &[(a, Port::pin(1)), (p, Port::pin(0))],
                );
                b.quantum = LATE_CALL_PS;
                b.speculate = spec;
                b.run_until(100 * PS_PER_US);
                let aa: &Toy = b.get(a).unwrap();
                (aa.seen.clone(), aa.answers.clone(), b.fabric.stats.clone())
            };
            let fine = run(None);
            let (seen1, ans1, st1) = run(Some(Speculate {
                quantum: 10 * PS_PER_US,
                span: 20 * PS_PER_US,
            }));
            let st0 = fine.2.clone();
            assert_same_as_fine(at, fine, (seen1, ans1, st1.clone()));
            // the span with the pulse ran again (in part), the others were kept
            assert_eq!(st1.spec_replayed, 1, "pulse at {at}");
            assert!(st1.spec_kept >= 2, "pulse at {at}: {} kept", st1.spec_kept);
            assert!(
                st1.quanta < st0.quanta / 2,
                "{} vs {}",
                st1.quanta,
                st0.quanta
            );
        }
    }

    /// What a run of the fine-timing test saw: the toy's inputs and answers and the statistics.
    type ToyRun = (Vec<(Ps, Option<bool>)>, Vec<u32>, Stats);

    /// The speculative run of the fine-timing test saw what the fine one saw, the pulse at `at`
    /// among it, with nothing late in either.
    fn assert_same_as_fine(at: Ps, fine: ToyRun, spec: ToyRun) {
        assert_eq!(
            (fine.2.late_signals, spec.2.late_signals),
            (0, 0),
            "pulse at {at}"
        );
        assert_eq!(fine.0, spec.0);
        assert_eq!(fine.1, spec.1);
        assert!(spec.0.contains(&(at, Some(false))));
    }

    // TRLC-LINKS: REQ-SIM-021
    #[test]
    fn exact_delivery_and_sync_calls() {
        let (mut b, a, c) = board();
        b.run_until(10 * PS_PER_US);
        let cc: &Toy = b.get(c).unwrap();
        // power-on pull level, then a toggle every 1.5 µs, delivered at the exact time
        assert_eq!(cc.seen[0], (0, Some(true)));
        // the receiver sees the pull first, then the other member's driver (high at 1.5 µs:
        // a change from a pull to a drive), then each toggle
        assert_eq!(cc.seen[1], (3 * PS_PER_US / 2, Some(true)));
        assert_eq!(cc.seen[2], (3 * PS_PER_US, Some(false)));
        let aa: &Toy = b.get(a).unwrap();
        assert_eq!(aa.answers.len(), 6);
        assert_eq!(aa.answers[0], 0xFFFF);
        assert_eq!(b.fabric.stats.late_signals, 0);
    }

    // TRLC-LINKS: REQ-SIM-021
    /// The board's shortcut for a chip that only follows time (`Chip::time_only`) gives the
    /// same run as the full catch-up: inputs on time and late, synchronous calls, at several
    /// quanta.
    #[test]
    fn time_only_shortcut_changes_nothing() {
        type Run = (
            Vec<u32>,
            Vec<(Ps, Option<bool>)>,
            Ps,
            Ps,
            u64,
            u64,
            u64,
            u64,
        );
        let run = |shortcut: bool, rx_first: bool, quantum: Ps| -> Run {
            let mut b = Board::new();
            let mut rx = Toy::new("rx", None);
            rx.time_only = shortcut;
            let tx = Toy::new("tx", Some(3 * PS_PER_US / 2));
            let (t, r) = if rx_first {
                let r = b.add(Box::new(rx));
                (b.add(Box::new(tx)), r)
            } else {
                (b.add(Box::new(tx)), b.add(Box::new(rx)))
            };
            b.connect(
                "wire",
                NetKind::Wire(Pull::Up),
                &[(t, Port::pin(0)), (r, Port::pin(0))],
            );
            b.connect(
                "spi",
                NetKind::Channel,
                &[
                    (t, Port::new(PortKind::Spi, 0)),
                    (r, Port::new(PortKind::Spi, 0)),
                ],
            );
            b.power_on();
            b.quantum = quantum;
            b.run_until(20 * PS_PER_US + 1);
            let (tt, rr): (&Toy, &Toy) = (b.get(t).unwrap(), b.get(r).unwrap());
            let st = &b.fabric.stats;
            (
                tt.answers.clone(),
                rr.seen.clone(),
                rr.now,
                b.now(),
                st.late_signals,
                st.max_late,
                st.sync_calls,
                st.quanta,
            )
        };
        for rx_first in [false, true] {
            for q in [LATE_CALL_PS, PS_PER_US, 7 * PS_PER_US] {
                let full = run(false, rx_first, q);
                assert!(full.1.len() > 10 && !full.0.is_empty());
                assert_eq!(
                    run(true, rx_first, q),
                    full,
                    "rx_first {rx_first}, quantum {q}"
                );
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-013
    #[test]
    fn late_delivery_goes_backwards_in_order() {
        // c (second) drives a wire seen by a (first): a has already reached the quantum end.
        #[derive(Clone)]
        struct Pulse {
            now: Ps,
            done: bool,
        }
        impl Chip for Pulse {
            fn name(&self) -> &str {
                "pulse"
            }
            fn now(&self) -> Ps {
                self.now
            }
            fn run(&mut self, until: Ps, io: &mut Io<'_>) {
                if !self.done && until >= 500_000 {
                    io.drive(Port::pin(0), 500_000, Some(false));
                    self.done = true;
                }
                self.now = until;
            }
            fn next_event(&self) -> Option<Ps> {
                (!self.done).then_some(500_000)
            }
            fn input(&mut self, _: SignalIn<'_>, _: &mut Io<'_>) {}
            impl_chip_any!();
        }
        let mut b = Board::new();
        let a = b.add(Box::new(Toy::new("a", None)));
        let p = b.add(Box::new(Pulse {
            now: 0,
            done: false,
        }));
        b.connect(
            "w",
            NetKind::Wire(Pull::Up),
            &[(a, Port::pin(0)), (p, Port::pin(0))],
        );
        b.run_until(3 * PS_PER_US);
        let aa: &Toy = b.get(a).unwrap();
        assert_eq!(aa.seen, vec![(500_000, Some(false))]);
        assert_eq!(b.fabric.stats.late_signals, 1);
        assert!(b.fabric.stats.max_late <= PS_PER_US);
    }

    // TRLC-LINKS: REQ-SIM-020
    #[test]
    fn snapshot_restore_is_deterministic() {
        let (mut b, a, _) = board();
        b.run_until(4 * PS_PER_US);
        let s = b.snapshot().unwrap();
        b.run_until(20 * PS_PER_US);
        let first: Toy = b.get::<Toy>(a).unwrap().clone();
        assert!(b.restore(&s));
        b.run_until(20 * PS_PER_US);
        let second: &Toy = b.get(a).unwrap();
        assert_eq!(first.answers, second.answers);
        assert_eq!(first.seen, second.seen);
        assert_eq!(b.now(), 20 * PS_PER_US);
    }

    // TRLC-LINKS: REQ-SIM-042
    #[test]
    fn signal_trace_records_net_changes() {
        let (mut b, _, _) = board();
        b.fabric.trace = Some(Vec::new());
        b.run_until(4 * PS_PER_US);
        let t = b.fabric.trace.as_ref().unwrap();
        assert!(t
            .iter()
            .any(|e| e.net == "wire" && e.from == "a" && e.at == 3 * PS_PER_US));
    }

    // TRLC-LINKS: REQ-SIM-021
    #[test]
    fn idle_board_skips_time() {
        let mut b = Board::new();
        b.add(Box::new(Toy::new("idle", None)));
        assert_eq!(b.run_until(sim_core::PS_PER_S), StopReason::Idle);
        assert_eq!(b.now(), sim_core::PS_PER_S);
        assert!(b.fabric.stats.quanta < 5);
    }

    // TRLC-LINKS: REQ-SIM-017
    #[test]
    fn short_is_reported() {
        let mut b = Board::new();
        let x = b.add(Box::new(Toy::new("x", None)));
        let y = b.add(Box::new(Toy::new("y", None)));
        b.connect(
            "n",
            NetKind::Wire(Pull::None),
            &[(x, Port::pin(1)), (y, Port::pin(1))],
        );
        b.with_chip(x, |_, io| io.drive(Port::pin(1), 0, Some(true)));
        b.with_chip(y, |_, io| io.drive(Port::pin(1), 0, Some(false)));
        assert!(b.fabric.notes.iter().any(|n| n.msg.contains("short")));
        let f = b.fabric.fights();
        assert_eq!((f.len(), f[0].0.as_str()), (1, "n"), "{f:?}");
        assert_eq!(b.net("n").unwrap().level(), Some(false));
    }

    // TRLC-LINKS: REQ-SIM-017
    #[test]
    fn pulls_lose_to_drivers() {
        let mut b = Board::new();
        let x = b.add(Box::new(Toy::new("x", None)));
        let y = b.add(Box::new(Toy::new("y", None)));
        b.connect(
            "n",
            NetKind::Wire(Pull::Down),
            &[(x, Port::pin(1)), (y, Port::pin(1))],
        );
        assert_eq!(b.net("n").unwrap().level(), Some(false));
        b.with_chip(x, |_, io| io.set_drive(Port::pin(1), 0, Drive::Pull(true)));
        assert_eq!(b.net("n").unwrap().level(), Some(true));
        b.with_chip(y, |_, io| io.drive(Port::pin(1), 0, Some(false)));
        assert_eq!(b.net("n").unwrap().level(), Some(false));
        b.with_chip(y, |_, io| io.set_drive(Port::pin(1), 0, Drive::Pull(false)));
        assert_eq!(b.net("n").unwrap().level(), None);
    }

    /// A DSP-like chip that sends a timed word to its partner every `period` (a link port) and,
    /// while `bound` is set, asks for lockstep.
    #[derive(Clone)]
    struct Linker {
        name: String,
        now: Ps,
        next: Ps,
        period: Ps,
        bound: Option<Ps>,
        /// (word time, receiver time when it arrived)
        got: Vec<(Ps, Ps)>,
    }
    impl Chip for Linker {
        fn name(&self) -> &str {
            &self.name
        }
        fn now(&self) -> Ps {
            self.now
        }
        fn run(&mut self, until: Ps, io: &mut Io<'_>) {
            while self.next <= until {
                self.now = self.next;
                let _ = io.call(
                    Port::new(PortKind::Link, 0),
                    self.next,
                    &Request::Words(vec![1]),
                );
                self.next += self.period;
            }
            self.now = until;
        }
        fn next_event(&self) -> Option<Ps> {
            Some(self.next)
        }
        fn input(&mut self, _: SignalIn<'_>, _io: &mut Io<'_>) {}
        fn call(&mut self, CallIn { at, .. }: CallIn<'_>, _io: &mut Io<'_>) -> Response {
            self.got.push((at, self.now));
            Response::Word(1)
        }
        fn lockstep_bound(&self) -> Option<Ps> {
            self.bound
        }
        crate::impl_chip_any!();
    }

    fn link_pair(bound: Option<Ps>) -> Board {
        let mut b = Board::new();
        let mk = |n: &str, first: Ps, period: Ps| Linker {
            name: n.into(),
            now: 0,
            next: first,
            period,
            bound,
            got: vec![],
        };
        // word times (37 ns and 53 ns apart) that do not line up with the 1 us quantum
        let a = b.add(Box::new(mk("a", 101_000, 37_000)));
        let c = b.add(Box::new(mk("b", 205_000, 53_000)));
        b.connect(
            "lp",
            NetKind::Channel,
            &[
                (a, Port::new(PortKind::Link, 0)),
                (c, Port::new(PortKind::Link, 0)),
            ],
        );
        b.set_lockstep(a, c);
        b.power_on();
        b.run_until(200 * PS_PER_US);
        b
    }

    // TRLC-LINKS: REQ-SIM-013, REQ-SIM-021
    /// Lockstep partners exchanging link words both ways: with the bound active no word
    /// arrives more than one bound late (and none counts as a late call); without it, words
    /// in one direction arrive up to a quantum late.
    #[test]
    fn lockstep_pair_link_words_are_on_time() {
        let bound = 30_000;
        let b = link_pair(Some(bound));
        assert!(
            b.fabric.stats.late_calls.is_empty(),
            "{:?}",
            b.fabric.stats.late_calls
        );
        for id in 0..2 {
            let l: &Linker = b.get(id).unwrap();
            assert!(l.got.len() > 3000, "{} words", l.got.len());
            let worst = l
                .got
                .iter()
                .map(|&(t, r)| r.saturating_sub(t))
                .max()
                .unwrap();
            assert!(worst <= bound, "{}: {worst} ps late", l.name);
        }
        // without the lockstep, words sent while the partner runs are refused (re-entrant)
        let free = link_pair(None);
        let received: usize = (0..2)
            .map(|id| free.get::<Linker>(id).unwrap().got.len())
            .sum();
        let lockstep: usize = (0..2)
            .map(|id| b.get::<Linker>(id).unwrap().got.len())
            .sum();
        assert!(received < lockstep, "{received} vs {lockstep}");
    }
}
