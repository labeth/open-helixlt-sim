// ENGMODEL-OWNER-UNIT: FU-LPC43XX
//! Boot ROM behaviour as high-level emulation (UM10503 ch. 5; the ROM code is not public).
//!
//! What is emulated is the observable effect of the flashless-part boot flow (§5.3.2, Fig. 14):
//! boot source from OTP BOOT_SRC or the boot pins (Tables 20, 21), the CPU clock raised to
//! 96 MHz, the boot interface set up, the image header checked (Table 23), the image copied to
//! 0x1000_0000 or run in place from a memory-mapped source (Table 22), and the shadow pointer
//! (M4MEMMAP) set. The board then starts the M4 with the returned SP/PC. Boot sources other than
//! SPIFI are reported as not modelled. On boot failure the ROM toggles P1_1 at 1 Hz for 60 s and
//! resets the part (§5.3.2 remark): [`BootOutcome::Failed`] tells the board to do that.

use crate::bootrom_dfu::DfuBootDevice;
use crate::bus::DmaBus;
use crate::chip::{Ext, Lpc4350};
use crate::clocks::Base;
use crate::pins;
use sim_core::signal::UartChar;
use sim_core::Ps;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum BootSource {
    Usart0,
    Spifi,
    Emc8,
    Emc16,
    Emc32,
    Usb0,
    Usb1,
    Ssp0,
    Usart3,
}

/// BOOT_SRC values 1..9 in order (Table 20).
const BY_OTP: [BootSource; 9] = [
    BootSource::Usart0,
    BootSource::Spifi,
    BootSource::Emc8,
    BootSource::Emc16,
    BootSource::Emc32,
    BootSource::Usb0,
    BootSource::Usb1,
    BootSource::Ssp0,
    BootSource::Usart3,
];

// TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
/// A failed SPIFI boot (P1_1 blinks, then reset).
fn spifi_failed(reason: String) -> BootOutcome {
    BootOutcome::Failed {
        source: Some(BootSource::Spifi),
        reason,
    }
}

impl BootSource {
    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// OTP BOOT_SRC values 1..9 (Table 20).
    pub fn from_otp(v: u32) -> Option<BootSource> {
        BY_OTP.get((v as usize).wrapping_sub(1)).copied()
    }
    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// Boot pin value P2_9 P2_8 P1_2 P1_1 (bit 3 = P2_9 ... bit 0 = P1_1), Table 21.
    pub fn from_pins(v: u32) -> Option<BootSource> {
        BootSource::from_otp(v + 1)
    }
}

/// The 16-byte boot image header (Table 23).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ImageHeader {
    pub aes_active: u8,
    pub hash_active: u8,
    pub hash_size: u16,
    pub hash_value: u64,
}

impl ImageHeader {
    // TRLC-LINKS: REQ-SIM-014
    pub fn parse(b: &[u8; 16]) -> ImageHeader {
        let w0 = u32::from_le_bytes(b[0..4].try_into().unwrap());
        ImageHeader {
            aes_active: (w0 & 0x3F) as u8,
            hash_active: ((w0 >> 6) & 3) as u8,
            hash_size: (w0 >> 16) as u16,
            hash_value: u64::from_le_bytes(b[4..12].try_into().unwrap()),
        }
    }
    // TRLC-LINKS: REQ-SIM-014
    /// A plain-text header without hash is the only valid kind on a non-AES part (Table 23
    /// note 1: AES or CMAC fields "can only be active if device is AES capable").
    pub fn valid_plain(&self) -> bool {
        self.aes_active == 0x1A && self.hash_active == 3
    }
    // TRLC-LINKS: REQ-SIM-014
    /// Bytes copied to SRAM: HASH_SIZE x 512 (the image after the 16 header bytes).
    pub fn image_bytes(&self) -> u32 {
        self.hash_size as u32 * 512
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum BootOutcome {
    /// Start the M4 at `pc` with `sp`; M4MEMMAP has been set to `memmap`.
    Run {
        source: BootSource,
        memmap: u32,
        sp: u32,
        pc: u32,
        header: Option<ImageHeader>,
    },
    /// Boot failed: P1_1 toggles at 1 Hz for 60 s, then the part resets.
    Failed {
        source: Option<BootSource>,
        reason: String,
    },
    /// USB boot: attach this DFU device to the USB0 (or USB1) host port; when it yields a
    /// validated image (`DfuBootDevice::take_boot`), copy it to 0x1000_0000, set M4MEMMAP to
    /// 0x1000_0000 and start the M4 (§5.3.6.5).
    UsbDfu {
        source: BootSource,
        device: Box<DfuBootDevice>,
    },
    /// UART boot: feed received characters to the session, send its output (§5.3.6.1).
    Uart {
        source: BootSource,
        session: UartBoot,
    },
    /// The source is not modelled.
    Unsupported(BootSource),
}

/// (SP, PC, image bytes for 0x1000_0000) of an accepted UART boot image.
pub type UartImage = (u32, u32, Vec<u8>);

/// UART boot protocol (UM10503 §5.3.6.1, Fig. 17): auto-baud on '?' (0x3F), answer "OK", then
/// receive header + image without flow control, answer "OK" or "FAILED" + CR LF.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct UartBoot {
    pub uart: u8,
    /// Bit period found by auto-baud (from the '?' character).
    pub bit_ps: Option<Ps>,
    rx: Vec<u8>,
    tx: Vec<u8>,
    done: Option<Result<UartImage, ()>>,
}

impl UartBoot {
    // TRLC-LINKS: REQ-SIM-014
    fn new(uart: u8) -> Self {
        UartBoot {
            uart,
            bit_ps: None,
            rx: vec![],
            tx: vec![],
            done: None,
        }
    }
    // TRLC-LINKS: REQ-SIM-014
    /// The boot ROM accepts 115200, 57600, 38400, 19200 or 9600 baud (§5.3.6.1).
    fn baud_ok(bit_ps: Ps) -> bool {
        [115_200u64, 57_600, 38_400, 19_200, 9_600]
            .iter()
            .any(|&b| {
                let want = sim_core::PS_PER_S / b;
                want.abs_diff(bit_ps) * 100 < want * 3
            })
    }
    // TRLC-LINKS: REQ-SIM-014
    /// A character from the host. Before auto-baud only '?' at a supported rate counts.
    pub fn receive(&mut self, c: UartChar) {
        if self.done.is_some() {
            return;
        }
        let Some(bit) = self.bit_ps else {
            self.autobaud(&c);
            return;
        };
        if bit.abs_diff(c.bit_ps) * 100 > bit * 3 || c.framing_error {
            return; // garbage at a different rate; the ROM has no recovery for it
        }
        self.rx.push(c.data as u8);
        self.check_image();
    }
    // TRLC-LINKS: REQ-SIM-014
    /// Auto-baud: an 8N1 '?' at a supported rate fixes the bit period; the ROM answers "OK".
    fn autobaud(&mut self, c: &UartChar) {
        let question = c.data == 0x3F && c.bits == 8 && c.parity.is_none();
        if question && Self::baud_ok(c.bit_ps) {
            self.bit_ps = Some(c.bit_ps);
            self.tx.extend_from_slice(b"OK\r\n");
        }
    }
    // TRLC-LINKS: REQ-SIM-014
    /// Once the header is in: refuse a bad header, or accept the image when complete.
    fn check_image(&mut self) {
        if self.rx.len() < 16 {
            return;
        }
        let h = ImageHeader::parse(self.rx[..16].try_into().unwrap());
        let n = h.image_bytes() as usize;
        let fits = n != 0 && n <= BOOT_SRAM_SIZE as usize;
        if !(h.valid_plain() && fits) {
            self.tx.extend_from_slice(b"FAILED\r\n");
            self.done = Some(Err(()));
        } else if self.rx.len() >= 16 + n {
            let img = self.rx[16..16 + n].to_vec();
            let w = |o: usize| u32::from_le_bytes(img[o..o + 4].try_into().unwrap());
            self.tx.extend_from_slice(b"OK\r\n");
            self.done = Some(Ok((w(0), w(4), img)));
        }
    }
    // TRLC-LINKS: REQ-SIM-014
    /// Bytes the ROM sends (8N1 at the auto-detected rate).
    pub fn take_tx(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.tx)
    }
    // TRLC-LINKS: REQ-SIM-014
    /// Ok((sp, pc, image for 0x1000_0000)) once a valid image is in; Err if it was refused.
    pub fn result(&self) -> Option<&Result<UartImage, ()>> {
        self.done.as_ref()
    }
}

/// SRAM the boot ROM copies headed images to (§5.3.2).
pub const BOOT_SRAM: u32 = 0x1000_0000;
/// Local SRAM size at 0x1000_0000 on the LPC4350 (128 KiB; data sheet Table 4).
pub const BOOT_SRAM_SIZE: u32 = 128 * 1024;

impl Lpc4350 {
    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// Sampled level of the boot pins as the ROM sees them after reset (pad level through the
    /// pull-ups unless the board drives them).
    pub fn boot_pins(&self) -> u32 {
        let lvl = |n: &str| {
            let id = pins::pin(n).unwrap();
            self.p.gpio.pad_level(&self.p.scu, id).unwrap_or(false) as u32
        };
        (lvl("P2_9") << 3) | (lvl("P2_8") << 2) | (lvl("P1_2") << 1) | lvl("P1_1")
    }

    // TRLC-LINKS: REQ-SIM-014
    /// Run the boot ROM. `otp_boot_src` is OTP bank 3 word 0 bits 28:25 (0 = unprogrammed).
    pub fn boot_rom_hle(
        &mut self,
        (now, otp_boot_src): (Ps, u32),
        ext: &mut dyn Ext,
        mem: &mut dyn DmaBus,
    ) -> BootOutcome {
        let source = match self.boot_source(now, otp_boot_src) {
            Ok(s) => s,
            Err(failed) => return failed,
        };
        self.raise_cpu_clock(now);
        let d = self.p.diag.clone();
        d.info(now, "BOOTROM", format!("boot source {source:?}"));
        match source {
            BootSource::Spifi => self.boot_spifi(now, ext, mem),
            BootSource::Usb0 | BootSource::Usb1 => self.boot_usb(now, source),
            BootSource::Usart0 | BootSource::Usart3 => self.boot_uart(source),
            s => {
                d.unimpl(now, "BOOTROM", format!("boot from {s:?} not modelled"));
                BootOutcome::Unsupported(s)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// Boot source from OTP BOOT_SRC when programmed, else from the boot pins (Tables 20, 21).
    fn boot_source(&self, now: Ps, otp_boot_src: u32) -> Result<BootSource, BootOutcome> {
        let source = if otp_boot_src != 0 {
            BootSource::from_otp(otp_boot_src)
        } else {
            BootSource::from_pins(self.boot_pins())
        };
        source.ok_or_else(|| {
            let reason = format!(
                "no boot source for OTP {otp_boot_src} / pins {:#06b}",
                self.boot_pins()
            );
            self.p.diag.misuse(now, "BOOTROM", reason.clone());
            BootOutcome::Failed {
                source: None,
                reason,
            }
        })
    }

    // TRLC-LINKS: REQ-SIM-014
    /// CPU clock to 96 MHz: PLL1 from the IRC, M = 8, N = 1, integer mode with P = 1
    /// (Fcco = 192 MHz), BASE_M4_CLK from PLL1 (Fig. 14 "CPU clock = 96MHz").
    fn raise_cpu_clock(&mut self, now: Ps) {
        let cgu = &mut self.p.clocks.cgu;
        cgu.preset(0x044, (1 << 24) | (7 << 16) | (1 << 6));
        cgu.preset(Base::M4.offset(), 9 << 24);
        self.p.clocks.bump();
        self.sync_clocks(now);
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// UART boot: the ROM sets the UART pins (P2_0/P2_1 or P2_3/P2_4, Table 20) and assumes
    /// PCLK = 12 MHz (Fig. 17); the protocol runs in the returned session.
    fn boot_uart(&mut self, source: BootSource) -> BootOutcome {
        let (n, pp) = if source == BootSource::Usart0 {
            (0u8, ["P2_0", "P2_1"])
        } else {
            (3, ["P2_3", "P2_4"])
        };
        let pre = format!("U{n}_");
        for p in pp {
            let id = pins::pin(p).unwrap();
            let f = pins::def(id)
                .funcs
                .iter()
                .position(|f| f.starts_with(&pre))
                .unwrap_or(1) as u32;
            self.p.scu.set_sfs(id, f | (1 << 6));
        }
        BootOutcome::Uart {
            source,
            session: UartBoot::new(n),
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    fn boot_usb(&mut self, now: Ps, source: BootSource) -> BootOutcome {
        let d = self.p.diag.clone();
        // "This boot mode requires that a 12 MHz external crystal is connected" (§5.3.6.5).
        if self.p.clocks.cgu.ext.xtal_hz != 12_000_000 {
            let reason = format!(
                "USB boot needs a 12 MHz crystal, board has {} Hz",
                self.p.clocks.cgu.ext.xtal_hz
            );
            d.misuse(now, "BOOTROM", reason.clone());
            return BootOutcome::Failed {
                source: Some(source),
                reason,
            };
        }
        let cgu = &mut self.p.clocks.cgu;
        cgu.preset(0x018, 0); // crystal on
                              // PLL0USB mode 1a: 2 x M x 12 MHz = 480 MHz with M = 20.
        cgu.preset(0x024, crate::clocks::encode_m(20));
        cgu.preset(0x020, (6 << 24) | (1 << 4) | (1 << 3) | (1 << 2));
        if source == BootSource::Usb0 {
            cgu.preset(Base::Usb0.offset(), 7 << 24);
            // Enable the USB0 PHY (CREG0 USB0PHY = 0; §5.3.6.5 "after it is enabled").
            self.p.creg.creg0 &= !(1 << 5);
        } else {
            // USB1 at 60 MHz: PLL0USB / IDIVA 8 -> BASE_USB1 (the ROM's way is not documented).
            cgu.preset(0x048, (7 << 24) | (3 << 2));
            cgu.preset(Base::Usb1.offset(), 0x0C << 24);
            // VBUS pin P2_5 set up (Fig. 21); USB1 PHY enabled in SFSUSB (ESEA, EPWR).
            let id = pins::pin("P2_5").unwrap();
            let f = pins::def(id)
                .funcs
                .iter()
                .position(|f| *f == "USB1_VBUS")
                .unwrap_or(2) as u32;
            self.p.scu.set_sfs(id, f | (1 << 6));
            self.p.scu.sfsusb |= 0x12;
        }
        self.p.clocks.bump();
        self.sync_clocks(now);
        let mut dev = DfuBootDevice::new(None);
        dev.hs_capable = source == BootSource::Usb0;
        d.info(
            now,
            "BOOTROM",
            format!(
                "USB DFU boot on {source:?} as {:04x}:{:04x}",
                dev.vid, dev.pid
            ),
        );
        BootOutcome::UsbDfu {
            source,
            device: Box::new(dev),
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    fn boot_spifi(&mut self, now: Ps, ext: &mut dyn Ext, mem: &mut dyn DmaBus) -> BootOutcome {
        self.spifi_boot_setup(now, ext);
        let mut hb = [0u8; 16];
        if self.spifi_read((now, 0x1400_0000), &mut hb, ext).is_err() {
            return spifi_failed("SPIFI read failed".into());
        }
        let h = ImageHeader::parse(&hb);
        let (memmap, header) = if h.valid_plain() {
            if let Err(failed) = self.spifi_copy_image(now, h, (&mut *ext, &mut *mem)) {
                return failed;
            }
            (BOOT_SRAM, Some(h))
        } else {
            // No valid header: execute in place from the memory-mapped flash (Table 22).
            (0x1400_0000, None)
        };
        self.p.creg.set_m4_memmap(memmap);
        let Some((sp, pc)) = self.boot_vectors(now, memmap, (ext, mem)) else {
            return spifi_failed("vector table not readable".into());
        };
        self.p.diag.info(now, "BOOTROM", format!("SPIFI boot: memmap {memmap:#010x}, SP {sp:#010x}, PC {pc:#010x}, header {header:?}"));
        BootOutcome::Run {
            source: BootSource::Spifi,
            memmap,
            sp,
            pc,
            header,
        }
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// SPIFI pins, the flash out of continuous modes and memory mode with a serial read.
    fn spifi_boot_setup(&mut self, now: Ps, ext: &mut dyn Ext) {
        // Pins P3_3..P3_8 to their SPIFI functions (MODE 3), input buffers on (Table 21 note 1).
        for n in ["P3_3", "P3_4", "P3_5", "P3_6", "P3_7", "P3_8"] {
            let id = pins::pin(n).unwrap();
            self.p
                .scu
                .set_sfs(id, 3 | (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7));
        }
        // SPIFI clock: BASE_SPIFI_CLK left on the IRC; memory mode with a serial read (0x03,
        // three address bytes), which every SPI NOR answers. The real ROM's choice is not
        // documented (see open questions).
        // The ROM sends 0xFF (leave continuous/quad modes) and then reads with the serial 0x03
        // command: "any device that can accept a 03 read serial opcode after receiving an FF
        // opcode is expected to boot" (§5.3.6.4).
        if let Some(f) = ext.spifi_flash() {
            let x = crate::ext::FlashXfer {
                opcode: Some(0xFF),
                opcode_lanes: 1,
                addr: None,
                addr_lanes: 1,
                intermediate: None,
                dummy_cycles: 0,
                data_lanes: 1,
                data: crate::ext::FlashData::None,
            };
            f.transfer(now, x);
        }
        self.p.spifi.preset_memory_mode((0x03 << 24) | (4 << 21), 0);
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// Headed image: copy HASH_SIZE x 512 bytes after the header to the boot SRAM (Table 22).
    fn spifi_copy_image(
        &mut self,
        now: Ps,
        h: ImageHeader,
        (ext, mem): (&mut dyn Ext, &mut dyn DmaBus),
    ) -> Result<(), BootOutcome> {
        let n = h.image_bytes();
        if n == 0 || n > BOOT_SRAM_SIZE {
            let reason = format!("header image size {n} bytes does not fit the boot SRAM");
            self.p.diag.misuse(now, "BOOTROM", reason.clone());
            return Err(spifi_failed(reason));
        }
        let mut img = vec![0u8; n as usize];
        let ok = self.spifi_read((now, 0x1400_0010), &mut img, ext).is_ok()
            && mem.dma_write(BOOT_SRAM, &img).is_ok();
        if !ok {
            return Err(spifi_failed("image copy failed".into()));
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-014, REQ-SIM-031
    /// (SP, PC) from the vector table at the shadow-mapped image.
    fn boot_vectors(
        &mut self,
        now: Ps,
        memmap: u32,
        (ext, mem): (&mut dyn Ext, &mut dyn DmaBus),
    ) -> Option<(u32, u32)> {
        let mut v = [0u8; 8];
        let ok = if memmap == BOOT_SRAM {
            mem.dma_read(BOOT_SRAM, &mut v).is_ok()
        } else {
            self.spifi_read((now, 0x1400_0000), &mut v, ext).is_ok()
        };
        let w = |o: usize| u32::from_le_bytes(v[o..o + 4].try_into().unwrap());
        ok.then(|| (w(0), w(4)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::FlatMem;
    use crate::clocks::ExtClocks;
    use crate::ext::{FlashData, FlashXfer, SerialFlash};

    struct Flash(Vec<u8>);
    impl SerialFlash for Flash {
        fn transfer(&mut self, _at: Ps, x: FlashXfer<'_>) {
            if let (Some(0x03), Some((a, 3)), FlashData::Read(b)) = (x.opcode, x.addr, x.data) {
                let a = a as usize;
                b.copy_from_slice(&self.0[a..a + b.len()]);
            }
        }
        fn busy(&self, _at: Ps) -> bool {
            false
        }
    }
    struct E(Flash);
    impl Ext for E {
        fn spifi_flash(&mut self) -> Option<&mut dyn SerialFlash> {
            Some(&mut self.0)
        }
    }

    fn chip_with_pins(v: u32) -> Lpc4350 {
        let mut c = Lpc4350::new(ExtClocks::default());
        for (i, n) in ["P1_1", "P1_2", "P2_8", "P2_9"].iter().enumerate() {
            c.set_pin_input(0, pins::pin(n).unwrap(), Some(v >> i & 1 != 0));
        }
        c
    }

    // TRLC-LINKS: REQ-SIM-014
    #[test]
    fn boot_source_decoding() {
        assert_eq!(BootSource::from_pins(0b0001), Some(BootSource::Spifi));
        assert_eq!(BootSource::from_pins(0b0101), Some(BootSource::Usb0));
        assert_eq!(BootSource::from_pins(0b1000), Some(BootSource::Usart3));
        assert_eq!(BootSource::from_otp(2), Some(BootSource::Spifi));
        // Unstrapped pins read high through the pull-ups: no documented source.
        let c = Lpc4350::new(ExtClocks::default());
        assert_eq!(c.boot_pins(), 0b1111);
    }

    // TRLC-LINKS: REQ-SIM-014
    #[test]
    fn spifi_boot_with_header_copies_to_sram() {
        let mut c = chip_with_pins(0b0001);
        let mut img = vec![0xFFu8; 0x2000];
        // Header: AES_ACTIVE 0x1A, HASH_ACTIVE 3, reserved 1s, HASH_SIZE 2 (1 KiB).
        let w0: u32 = 0x1A | (3 << 6) | (0x3F << 8) | (2 << 16);
        img[0..4].copy_from_slice(&w0.to_le_bytes());
        img[16..20].copy_from_slice(&0x1000_8000u32.to_le_bytes());
        img[20..24].copy_from_slice(&0x0000_0101u32.to_le_bytes());
        let mut e = E(Flash(img));
        let mut m = FlatMem::new(0x1000_0000, 0x2_0000);
        let r = c.boot_rom_hle((0, 0), &mut e, &mut m);
        match r {
            BootOutcome::Run {
                memmap,
                sp,
                pc,
                header: Some(h),
                ..
            } => {
                assert_eq!(
                    (memmap, sp, pc, h.image_bytes()),
                    (0x1000_0000, 0x1000_8000, 0x101, 1024)
                );
            }
            other => panic!("{other:?}"),
        }
        assert_eq!(c.m4_memmap(), 0x1000_0000);
        assert_eq!(c.p.clocks.base_hz(Base::M4), Some(96_000_000));
        assert_eq!(&m.data[0..4], &0x1000_8000u32.to_le_bytes());
    }

    // TRLC-LINKS: REQ-SIM-014
    #[test]
    fn spifi_boot_headerless_runs_in_place() {
        let mut c = chip_with_pins(0b0001);
        let mut img = vec![0u8; 64];
        img[0..4].copy_from_slice(&0x1008_0000u32.to_le_bytes());
        img[4..8].copy_from_slice(&0x1400_0201u32.to_le_bytes());
        let mut e = E(Flash(img));
        let mut m = FlatMem::new(0x1000_0000, 0x100);
        match c.boot_rom_hle((0, 0), &mut e, &mut m) {
            BootOutcome::Run {
                memmap,
                pc,
                header: None,
                ..
            } => assert_eq!((memmap, pc), (0x1400_0000, 0x1400_0201)),
            other => panic!("{other:?}"),
        }
        // The flash stays readable through the window.
        let mut b = [0u8; 4];
        c.spifi_read((0, 0x8000_0004), &mut b, &mut e).unwrap();
        assert_eq!(u32::from_le_bytes(b), 0x1400_0201);
    }

    // TRLC-LINKS: REQ-SIM-014
    #[test]
    fn usb0_boot_sets_up_dfu_at_480mhz() {
        let mut c = chip_with_pins(0b0101);
        let mut e = E(Flash(vec![]));
        let mut m = FlatMem::new(0x1000_0000, 0x100);
        match c.boot_rom_hle((0, 0), &mut e, &mut m) {
            BootOutcome::UsbDfu {
                source: BootSource::Usb0,
                device,
            } => {
                assert_eq!((device.vid, device.pid), (0x1FC9, 0x000C));
            }
            other => panic!("{other:?}"),
        }
        assert_eq!(c.p.clocks.base_hz(Base::Usb0), Some(480_000_000));
        assert!(c.p.creg.usb0_phy_powered());
    }

    // TRLC-LINKS: REQ-SIM-014
    #[test]
    fn uart0_boot_protocol() {
        let mut c = chip_with_pins(0b0000);
        let mut e = E(Flash(vec![]));
        let mut m = FlatMem::new(0x1000_0000, 0x100);
        let BootOutcome::Uart { session: mut s, .. } = c.boot_rom_hle((0, 0), &mut e, &mut m)
        else {
            panic!()
        };
        let bit = sim_core::PS_PER_S / 57_600;
        let ch = |d: u8| UartChar {
            at: 0,
            data: d as u16,
            bits: 8,
            framing_error: false,
            bit_ps: bit,
            parity: None,
            stop_bits: 1,
        };
        s.receive(ch(b'A'));
        assert!(s.take_tx().is_empty(), "auto-baud waits for '?'");
        s.receive(ch(0x3F));
        assert_eq!(s.take_tx(), b"OK\r\n");
        let w0: u32 = 0x1A | (3 << 6) | (0x3F << 8) | (1 << 16);
        let mut img = w0.to_le_bytes().to_vec();
        img.extend([0xFF; 12]);
        img.extend(0x1000_2000u32.to_le_bytes());
        img.extend(0x1000_0041u32.to_le_bytes());
        img.resize(16 + 512, 0);
        for b in &img {
            s.receive(ch(*b));
        }
        assert_eq!(s.take_tx(), b"OK\r\n");
        let Some(Ok((sp, pc, data))) = s.result() else {
            panic!()
        };
        assert_eq!((*sp, *pc, data.len()), (0x1000_2000, 0x1000_0041, 512));
    }

    // TRLC-LINKS: REQ-SIM-014
    #[test]
    fn other_sources_unsupported() {
        let mut c = chip_with_pins(0b0010);
        let mut e = E(Flash(vec![]));
        let mut m = FlatMem::new(0x1000_0000, 0x100);
        assert_eq!(
            c.boot_rom_hle((0, 0), &mut e, &mut m),
            BootOutcome::Unsupported(BootSource::Emc8)
        );
    }
}
