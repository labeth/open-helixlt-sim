// ENGMODEL-OWNER-UNIT: FU-ARMV7M
//! The interface between a core and the memory system of the chip it sits in.
//!
//! The board (or chip crate) implements [`Bus`]. The core handles the Private Peripheral Bus
//! (0xE000_0000..0xE004_0000: ITM, DWT, FPB, SCS with NVIC/SCB/SysTick/MPU) and the bit-band
//! aliases itself; every other access reaches the bus exactly once per architectural access
//! (no access is ever replayed).

/// Access width.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Size {
    B8,
    B16,
    B32,
}

impl Size {
    // TRLC-LINKS: REQ-SIM-001
    #[inline]
    pub const fn bytes(self) -> u32 {
        match self {
            Size::B8 => 1,
            Size::B16 => 2,
            Size::B32 => 4,
        }
    }
}

/// What caused an access (Armv7-M ARM B3.5 AccType).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Kind {
    /// Instruction fetch.
    Fetch,
    /// Explicit load/store by an instruction.
    Data,
    /// Exception entry/return stacking, or lazy FP state preservation.
    Stack,
    /// Vector table read on exception entry or reset.
    Vector,
    /// Debugger access (GDB stub); peripherals should not apply read side effects if they can.
    Debug,
}

/// Attributes of one access.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Attr {
    pub kind: Kind,
    /// Privileged access (false for unprivileged Thread code and LDRT/STRT).
    pub privileged: bool,
    /// LDREX*/STREX* access (a hint for a global exclusive monitor).
    pub exclusive: bool,
    /// The access was generated from a bit-band alias access (Cortex-M4 TRM 3.7).
    pub bitband: bool,
    /// The core's cycle counter (`Cpu::cycles`) when the access is issued, including the
    /// cycles of the current instruction so far: lets the bus timestamp peripheral accesses.
    pub cycle: u64,
    /// Address of the instruction that issued the access (0 for reset, debugger and other
    /// accesses not made by an instruction): lets the bus attribute accesses to code sites.
    pub pc: u32,
}

impl Attr {
    // TRLC-LINKS: REQ-SIM-001
    pub const fn new(kind: Kind, privileged: bool) -> Self {
        Attr {
            kind,
            privileged,
            exclusive: false,
            bitband: false,
            cycle: 0,
            pc: 0,
        }
    }
}

/// A bus error response (AHB ERROR). The core turns it into a BusFault (precise for loads and
/// fetches, imprecise for buffered stores) or a HardFault on a vector read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct BusFault;

/// Result of a read: the value (zero-extended to 32 bits) and the number of wait cycles the
/// access took beyond the zero-wait-state timing of the TRM.
pub type ReadResult = Result<(u32, u32), BusFault>;
/// Result of a write: wait cycles.
pub type WriteResult = Result<u32, BusFault>;

/// Kind of reset a core requests from the system.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum ResetRequest {
    /// AIRCR.SYSRESETREQ (Armv7-M ARM B3.2.6): asks the system for a reset of the whole SoC.
    System,
}

/// The memory system and the signals a core drives outward.
///
/// Addresses are byte addresses; `read`/`write` are always naturally aligned (the core splits
/// unaligned accesses the way the Cortex-M4 does: TRM 3.3.2).
pub trait Bus {
    fn read(&mut self, addr: u32, size: Size, attr: Attr) -> ReadResult;
    /// Write `w.2` (`w.1` wide) at address `w.0`.
    fn write(&mut self, w: (u32, Size, u32), attr: Attr) -> WriteResult;

    // TRLC-LINKS: REQ-SIM-001
    /// Instruction fetch of one halfword. Default: a 16-bit read with `Kind::Fetch`.
    fn fetch16(&mut self, addr: u32, privileged: bool) -> Result<(u16, u32), BusFault> {
        self.read(addr, Size::B16, Attr::new(Kind::Fetch, privileged))
            .map(|(v, w)| (v as u16, w))
    }

    // TRLC-LINKS: REQ-SIM-001
    /// True if the memory at `addr` holds code that only changes through writes the core sees
    /// (its own stores) or that the board reports with `Cpu::invalidate_code`. Such code is
    /// decoded once and cached. Return false for anything else (MMIO, remappable windows).
    fn code_stable(&self, _addr: u32) -> bool {
        false
    }

    // TRLC-LINKS: REQ-SIM-001
    /// Global exclusive monitor check for STREX (after the local monitor passed). Return false
    /// to make the STREX fail. Default: no global monitor (always passes).
    fn exclusive_store_ok(&mut self, _addr: u32, _size: Size) -> bool {
        true
    }

    // TRLC-LINKS: REQ-SIM-006
    /// TXEV: the core executed SEV (Armv7-M ARM B1.5.18). On the LPC4350 this feeds the other
    /// core's event input through CREG.
    fn send_event(&mut self) {}

    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
    /// The core requests a reset (AIRCR.SYSRESETREQ). The system decides what to reset.
    fn reset_request(&mut self, _kind: ResetRequest) {}

    // TRLC-LINKS: REQ-SIM-005
    /// The core entered (true) or left (false) Lockup state (B1.5.15): the LOCKUP output.
    fn lockup(&mut self, _locked: bool) {}

    // TRLC-LINKS: REQ-SIM-001, REQ-SIM-006
    /// The core entered (Some(deep)) or left (None) a sleep state (WFI/WFE/sleep-on-exit):
    /// SLEEPING / SLEEPDEEP outputs.
    fn sleep(&mut self, _deep: Option<bool>) {}

    // TRLC-LINKS: REQ-SIM-021
    /// Checked after every data access the core makes on the bus: return true to end the
    /// current `step` slice after the instruction completes (`StopReason::Yield`), e.g. when a
    /// peripheral write changed an interrupt line or needs a cross-chip synchronisation.
    fn yield_requested(&mut self) -> bool {
        false
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A write to an ITM stimulus port (ARM DDI 0403 C1.7). Default: dropped.
    fn itm_write(&mut self, _port: u8, _value: u32, _size: Size) {}

    // TRLC-LINKS: REQ-SIM-001
    /// Plain memory containing `addr` that the core may read and write directly, without
    /// `read`/`write` calls (the fast path for SRAM/SDRAM). Default: none. Regions must not
    /// overlap the PPB (0xE000_0000..) or the bit-band alias windows. See [`DirectRegion`].
    fn direct_region(&mut self, _addr: u32) -> Option<DirectRegion> {
        None
    }
}

/// A block of plain little-endian memory handed to the core by [`Bus::direct_region`].
///
/// The core uses a region only during the `Cpu::step`/`step_instruction` call in which it was
/// obtained, and only until it next calls any other method of the bus; after that it asks
/// again. Accesses through a region have no side effects beyond changing the bytes, cost
/// `wait` wait cycles each, and are never seen by `read`/`write`.
#[derive(Clone, Copy, Debug)]
pub struct DirectRegion {
    pub(crate) base: u32,
    pub(crate) len: u32,
    pub(crate) ptr: *mut u8,
    pub(crate) writable: bool,
    pub(crate) wait: u32,
}

// SAFETY: a region is only dereferenced inside the `Cpu::step`/`step_instruction` call whose
// bus provided it (the core forgets its regions when the call returns); between calls the
// pointer is never used, so moving the core to another thread is sound.
unsafe impl Send for DirectRegion {}

impl DirectRegion {
    // TRLC-LINKS: REQ-SIM-001
    /// # Safety
    /// `ptr` must be valid for reads (and for writes if `writable`) of `len` bytes, and those
    /// bytes must not be accessed through any other reference, from the time the region is
    /// returned until the bus is next used through `&mut self` (any `Bus` method call other
    /// than `direct_region`, which must not touch the memory of regions it returned before) or
    /// the enclosing `Cpu::step` call returns. `base + len` must not exceed 2^32.
    pub unsafe fn new(
        (base, len): (u32, u32),
        ptr: *mut u8,
        (writable, wait): (bool, u32),
    ) -> Self {
        DirectRegion {
            base,
            len,
            ptr,
            writable,
            wait,
        }
    }
    // TRLC-LINKS: REQ-SIM-001
    pub fn base(&self) -> u32 {
        self.base
    }
    // TRLC-LINKS: REQ-SIM-001
    /// The host address of `base`.
    pub fn host_ptr(&self) -> *mut u8 {
        self.ptr
    }
    // TRLC-LINKS: REQ-SIM-001
    pub fn len(&self) -> u32 {
        self.len
    }
    // TRLC-LINKS: REQ-SIM-001
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}

/// A flat little-endian RAM bus, useful for tests and smoke runs. All memory is code-stable.
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct FlatBus {
    pub base: u32,
    pub mem: Vec<u8>,
    /// Wait cycles added to every access.
    pub wait: u32,
    pub events_sent: u64,
    pub resets_requested: u64,
    pub itm: Vec<u8>,
}

impl FlatBus {
    // TRLC-LINKS: REQ-SIM-001
    pub fn new(base: u32, len: usize) -> Self {
        FlatBus {
            base,
            mem: vec![0; len],
            wait: 0,
            events_sent: 0,
            resets_requested: 0,
            itm: vec![],
        }
    }
    // TRLC-LINKS: REQ-SIM-001
    #[inline]
    fn off(&self, addr: u32, n: u32) -> Option<usize> {
        let o = addr.wrapping_sub(self.base) as usize;
        if o.checked_add(n as usize)? <= self.mem.len() {
            Some(o)
        } else {
            None
        }
    }
    // TRLC-LINKS: REQ-SIM-001
    pub fn load(&mut self, addr: u32, data: &[u8]) {
        let o = self
            .off(addr, data.len() as u32)
            .expect("load outside FlatBus");
        self.mem[o..o + data.len()].copy_from_slice(data);
    }
    // TRLC-LINKS: REQ-SIM-001
    pub fn read32(&self, addr: u32) -> u32 {
        let o = self.off(addr, 4).expect("read32 outside FlatBus");
        u32::from_le_bytes(self.mem[o..o + 4].try_into().unwrap())
    }
    // TRLC-LINKS: REQ-SIM-001
    pub fn write32(&mut self, addr: u32, v: u32) {
        let o = self.off(addr, 4).expect("write32 outside FlatBus");
        self.mem[o..o + 4].copy_from_slice(&v.to_le_bytes());
    }
}

impl Bus for FlatBus {
    // TRLC-LINKS: REQ-SIM-001
    fn direct_region(&mut self, addr: u32) -> Option<DirectRegion> {
        // Only the part below the PPB and outside the bit-band alias windows.
        let end = (self.base as u64 + self.mem.len() as u64)
            .min(0x2200_0000.max(self.base as u64 + 1).min(0xE000_0000));
        if (addr as u64) < self.base as u64 || addr as u64 >= end || self.wait != 0 {
            return None;
        }
        let len = (end - self.base as u64) as u32;
        // SAFETY: the Vec is not reallocated while the region is in use (FlatBus never resizes
        // `mem`), and FlatBus methods are the only other users, which the contract excludes.
        Some(unsafe { DirectRegion::new((self.base, len), self.mem.as_mut_ptr(), (true, 0)) })
    }
    // TRLC-LINKS: REQ-SIM-001
    #[inline]
    fn read(&mut self, addr: u32, size: Size, _attr: Attr) -> ReadResult {
        let n = size.bytes();
        let o = self.off(addr, n).ok_or(BusFault)?;
        let m = &self.mem[o..o + n as usize];
        let v = match size {
            Size::B8 => m[0] as u32,
            Size::B16 => u16::from_le_bytes([m[0], m[1]]) as u32,
            Size::B32 => u32::from_le_bytes([m[0], m[1], m[2], m[3]]),
        };
        Ok((v, self.wait))
    }
    // TRLC-LINKS: REQ-SIM-001
    #[inline]
    fn write(&mut self, (addr, size, value): (u32, Size, u32), _attr: Attr) -> WriteResult {
        let n = size.bytes();
        let o = self.off(addr, n).ok_or(BusFault)?;
        match size {
            Size::B8 => self.mem[o] = value as u8,
            Size::B16 => self.mem[o..o + 2].copy_from_slice(&(value as u16).to_le_bytes()),
            Size::B32 => self.mem[o..o + 4].copy_from_slice(&value.to_le_bytes()),
        }
        Ok(self.wait)
    }
    // TRLC-LINKS: REQ-SIM-001
    #[inline]
    fn fetch16(&mut self, addr: u32, _p: bool) -> Result<(u16, u32), BusFault> {
        let o = self.off(addr, 2).ok_or(BusFault)?;
        Ok((
            u16::from_le_bytes([self.mem[o], self.mem[o + 1]]),
            self.wait,
        ))
    }
    // TRLC-LINKS: REQ-SIM-001
    fn code_stable(&self, addr: u32) -> bool {
        self.off(addr, 2).is_some()
    }
    // TRLC-LINKS: REQ-SIM-006
    fn send_event(&mut self) {
        self.events_sent += 1;
    }
    // TRLC-LINKS: REQ-SIM-005, REQ-SIM-008
    fn reset_request(&mut self, _k: ResetRequest) {
        self.resets_requested += 1;
    }
    // TRLC-LINKS: REQ-SIM-008
    fn itm_write(&mut self, _port: u8, value: u32, size: Size) {
        self.itm
            .extend_from_slice(&value.to_le_bytes()[..size.bytes() as usize]);
    }
}
