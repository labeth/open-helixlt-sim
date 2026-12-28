# devices

Off-chip parts of the Helix LT, modelled at the interface the board connects them to.
Depends only on `sim-core`. No vendor values: identification codes are placeholders.

## Storage, memory, display, flash

| module | what | interface | sources |
|---|---|---|---|
| `emmc` | eMMC 5.0 device: state machine, CMD0 (incl. pre-idle and boot initiation), CMD1 OCR busy, CMD2/3/5/6/7/8/9/10/12/13/14/15/16/17/18/19/23/24/25/28/29/30/31/35/36/38/55; R1 status bits with clear-by-read; CID/CSD with CRC7; EXT_CSD (rev 7) with SWITCH modes 0-3 and field checks (BUS_WIDTH, HS_TIMING, PARTITION_CONFIG); byte vs sector addressing (> 2 GiB); boot 1/2 partitions with BOOT_WP; temporary/power-on/permanent user WP groups; erase/trim/discard by erase group or sector; alternative boot; sleep; RPMB stub (key never programmed) | `sim_core::sd::SdCard` | JESD84-B50 (§6.3-6.6, 6.13, 7.1-7.4), field layout also in public eMMC data sheets |
| `store` | copy-on-write block store over a read-only image file; save full image or overlay only | `CowStore` | — |
| `sdram` | SDR SDRAM array; JEDEC init sequence (power-up wait, PRECHARGE ALL, >= 2 AUTO REFRESH, LOAD MODE) and mode-register decode checked; refresh period check; strict mode refuses data before init | `Sdram::command`, `read*/write*`, `data()` | JESD21-C SDR SDRAM; public SDR data sheet "Initialization"/"Mode register" sections |
| `lcd_panel` | TFT panel that receives whole RGB888 frames with the driven timing, checks them against panel limits, keeps the last frame, PNG export | `LcdPanel::accept_frame`, `png()`, `save_png()` | panel data-sheet AC timing tables (generic) |
| `png` | dependency-free PNG (RGB8, stored deflate, CRC-32, Adler-32) | `encode_rgb` | PNG spec, RFC 1950/1951 |
| `spi_nor` | 25-series quad SPI NOR: 03/13/0B/0C/3B/3C/BB/BC/6B/6C/EB/EC reads, 5A SFDP (JESD216 9-DWORD basic table), 9F ID, 05/35/01/31 status, 06/04, 02/12/32/34 program (AND, page wrap), 20/21/52/D8/DC/C7/60 erase, B7/E9 4-byte mode, 66/99 reset, B9/AB power-down, continuous read (mode 0xAx), QE gating, busy times, BP bits | `sim_core::serial_flash::SerialFlash` (SPIFI), `sim_core::signal::SpiPeer` (1-bit SPI) | JESD216, common 25-series data-sheet command sets |

Not modelled: eMMC HS200/HS400 tuning, CMDQ, cache, BKOPS, HPI, FFU, GP/enhanced partition
creation, CMD42 lock, CRC faults; SDRAM bank/row timing (tRCD, tRP, CAS) beyond the mode-register
decode; SPI NOR QPI mode, OTP/security registers, suspend/resume, per-region BP protection
(any BP bit protects the whole array).

## Front panel parts

| module | what | interface | sources |
|---|---|---|---|
| `panel` | contact switches (active-low, optional bounce) and quadrature encoders (2-bit Gray code, +1 = 00→10→11→01→00); scripted input queue: press / release / hold / turn with times | `Panel::press/release/hold/turn`, `advance`, `take_changes() -> LineChange`, `level(Line)` | spec 06 §5.1, §5.3 |
| `panel_touch` | 12-key capacitive touch controller, AT42QT2120 register map and I2C protocol: defaults, pointer rules, write range 6-51, 16 ms acquisitions with DI integrator, AKS/GUARD/EN, CHANGE line, hardware/soft reset and calibration timing; idealised analog (signal = reference + delta when touched) | `sim_core::signal::I2cTarget`, `touch(at, key, on)`, `set_reset`, `change_asserted` | Microchip AT42QT2120 data sheet 9634E (06/2012) §2, §4, §5, §6; spec 06 §5.2 |
| `leds` | row-multiplexed RGB LED observer: integrates channel drives (level or PWM duty) per slot, driver enable, reports per-LED channel brightness normalised to the multiplex duty | `LedMux::row_line/enable_line/channel`, `take_window(now) -> Vec<LedState>` | spec 06 §1.2 (driver enable), §6 |

Not modelled: touch drift compensation (TTD/ATD/DHT), recalibration timeouts (TRD), slider/wheel
position, pulse/scale effects on signal levels, I2C clock stretching by the touch controller;
LED optics (brightness is the electrical on-time fraction; colour mapping and polarity are
configuration, UNVERIFIED in spec 06).
