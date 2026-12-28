// ENGMODEL-OWNER-UNIT: FU-BOARD
//! A part of a chip that remembers its next event until somebody can have changed it.
//!
//! The board asks every chip for its next event in each step of 100 ns, and most steps change
//! nothing in most peripherals. Every way to change the part goes through `DerefMut`, which
//! forgets what was known, so nobody has to remember to say that something changed. In a
//! build with debug assertions every remembered time is compared with a new one.

use sim_core::Ps;
use std::cell::Cell;
use std::ops::{Deref, DerefMut};

/// What [`Tracked`] asks its part.
pub trait NextEvent {
    /// The next event, a function of the part's own state alone.
    fn next_event(&self) -> Option<Ps>;
}

impl NextEvent for lpc40xx::Lpc40xx {
    // TRLC-LINKS: REQ-SIM-021
    fn next_event(&self) -> Option<Ps> {
        lpc40xx::Lpc40xx::next_event(self)
    }
}

impl NextEvent for crate::panel_parts::PanelParts {
    // TRLC-LINKS: REQ-SIM-021
    fn next_event(&self) -> Option<Ps> {
        crate::panel_parts::PanelParts::next_event(self)
    }
}

/// `T` with its next event and whether its owner has taken everything it gave out. In a
/// snapshot it is just `T`.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "snapshot", serde(transparent))]
pub struct Tracked<T> {
    part: T,
    #[cfg_attr(feature = "snapshot", serde(skip))]
    next: Cell<Option<Option<Ps>>>,
    #[cfg_attr(feature = "snapshot", serde(skip))]
    settled: bool,
}

impl<T> Tracked<T> {
    // TRLC-LINKS: REQ-SIM-021
    pub fn new(part: T) -> Self {
        Tracked {
            part,
            next: Cell::new(None),
            settled: false,
        }
    }
    // TRLC-LINKS: REQ-SIM-021
    /// Nothing can have changed since the owner called [`Tracked::settle`].
    pub fn settled(&self) -> bool {
        self.settled
    }
    // TRLC-LINKS: REQ-SIM-021
    /// The owner has taken all outputs of the part as it is now.
    pub fn settle(&mut self) {
        self.settled = true;
    }
    // TRLC-LINKS: REQ-SIM-021
    /// The part for a change that can neither move its next event nor give an output (its
    /// plain memory): what is known stays known.
    pub fn quietly(&mut self) -> &mut T {
        &mut self.part
    }
}

impl<T: NextEvent> Tracked<T> {
    // TRLC-LINKS: REQ-SIM-021
    pub fn next_event(&self) -> Option<Ps> {
        if let Some(n) = self.next.get() {
            debug_assert_eq!(n, self.part.next_event(), "changed without DerefMut");
            return n;
        }
        let n = self.part.next_event();
        self.next.set(Some(n));
        n
    }
}

impl<T> Deref for Tracked<T> {
    type Target = T;
    // TRLC-LINKS: REQ-SIM-021
    fn deref(&self) -> &T {
        &self.part
    }
}

impl<T> DerefMut for Tracked<T> {
    // TRLC-LINKS: REQ-SIM-021
    fn deref_mut(&mut self) -> &mut T {
        self.next.set(None);
        self.settled = false;
        &mut self.part
    }
}
