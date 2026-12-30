// ENGMODEL-OWNER-UNIT: FU-CLI
//! ELF overlay and DM/VISA patching helpers for `helixlt-sim stomp-dsp`.

use super::{parse_u32_auto, StompDspArgs};
use board::stomp::StompBoard;
use sharc::elf::DebugInfo;
use std::path::Path;

// TRLC-LINKS: REQ-SIM-121
pub(super) fn load_optional_elf(
    sb: &mut StompBoard,
    elf_path: Option<&Path>,
    after_ldr: bool,
) -> Result<Option<DebugInfo>, String> {
    let Some(path) = elf_path else {
        return Ok(None);
    };
    let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let info = if after_ldr {
        let sharc = &mut sb.dsp_mut().sharc;
        let (saved_pc, saved_idle) = (sharc.core.pc, sharc.core.idle);
        let info = sharc::elf::load_elf(sharc, &bytes)?;
        sharc.core.pc = saved_pc;
        sharc.core.idle = saved_idle;
        info
    } else {
        let info = sb.load_dsp_elf(&bytes)?;
        if let Some(entry) = info.lookup_symbol("_start") {
            sb.dsp_mut().sharc.core.pc = entry;
        }
        info
    };
    eprintln!(
        "stomp-dsp: loaded ELF {} ({} symbols)",
        path.display(),
        info.symbols().count()
    );
    Ok(Some(info))
}

// TRLC-LINKS: REQ-SIM-121
fn resolve_addr_or_sym(sym: &str, elf_info: Option<&DebugInfo>) -> Result<u32, String> {
    if let Ok(v) = parse_u32_auto(sym) {
        return Ok(v);
    }
    elf_info
        .and_then(|i| i.lookup_symbol(sym))
        .ok_or_else(|| format!("symbol '{sym}' not found in --elf"))
}

// TRLC-LINKS: REQ-SIM-121
fn patch_registry_prim(
    sb: &mut StompBoard,
    prim_id: u32,
    new_addr: u32,
) -> Result<(u32, u32), String> {
    const REG_BASE: u32 = 0x20_0000;
    const REG_ENTRIES: u32 = 282;
    let sharc = &mut sb.dsp_mut().sharc;
    for i in 0..REG_ENTRIES {
        let base = REG_BASE + 8 * i;
        let id = sharc
            .read_dm32(base)
            .ok_or_else(|| format!("read registry @ {base:#x}: unmapped"))?;
        if id == prim_id {
            let slot = base + 5;
            let old = sharc
                .read_dm32(slot)
                .ok_or_else(|| format!("read proc @ {slot:#x}: unmapped"))?;
            sharc
                .write_dm32(slot, &[new_addr])
                .map_err(|e| format!("write proc @ {slot:#x}: {e:?}"))?;
            return Ok((slot, old));
        }
    }
    Err(format!(
        "primitive {prim_id:#x} not found in DM 0x200000..0x2008d0"
    ))
}

// TRLC-LINKS: REQ-SIM-121
fn apply_prim_patches(
    sb: &mut StompBoard,
    specs: &[String],
    elf_info: Option<&DebugInfo>,
) -> Result<(), String> {
    for spec in specs {
        let (prim_s, sym) = spec
            .split_once(':')
            .ok_or_else(|| format!("--patch-prim expects ID:SYMBOL, got '{spec}'"))?;
        let prim_id = parse_u32_auto(prim_s)?;
        let addr = resolve_addr_or_sym(sym, elf_info)?;
        let (slot, old) = patch_registry_prim(sb, prim_id, addr)?;
        eprintln!(
            "stomp-dsp: patched primitive {prim_id:#x} (DM {slot:#x}): {old:#x} -> {addr:#x} ({sym})"
        );
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
fn apply_visa_cjump_patches(
    sb: &mut StompBoard,
    specs: &[String],
    elf_info: Option<&DebugInfo>,
) -> Result<(), String> {
    for spec in specs {
        let (sw_s, sym) = spec
            .split_once(':')
            .ok_or_else(|| format!("--patch-visa-cjump expects SW_ADDR:SYMBOL, got '{spec}'"))?;
        let sw_addr = parse_u32_auto(sw_s)?;
        let target = resolve_addr_or_sym(sym, elf_info)?;
        let side = &mut sb.dsp_mut().sharc.side;
        let op = side
            .dma_read(sw_addr, sharc::Width::W16)
            .ok_or_else(|| format!("read VISA parcel @ {sw_addr:#x} failed"))?
            as u16;
        if op != 0x1804 {
            return Err(format!(
                "expected VISA CJUMP (0x1804) at {sw_addr:#x}, found {op:#06x}"
            ));
        }
        let old_hi = side.dma_read(sw_addr + 1, sharc::Width::W16).unwrap_or(0) as u32;
        let old_lo = side.dma_read(sw_addr + 2, sharc::Width::W16).unwrap_or(0) as u32;
        let ok = side.dma_write(
            sw_addr + 1,
            sharc::Width::W16,
            ((target >> 16) & 0xFFFF) as u64,
        ) && side.dma_write(sw_addr + 2, sharc::Width::W16, (target & 0xFFFF) as u64);
        if !ok {
            return Err(format!("write VISA CJUMP target at {sw_addr:#x} failed"));
        }
        eprintln!(
            "stomp-dsp: patched VISA CJUMP @ {sw_addr:#x}: {:#x} -> {target:#x} ({sym})",
            (old_hi << 16) | old_lo
        );
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
fn write_visa_nops(sb: &mut StompBoard, sw_addr: u32, cnt: u32) -> Result<(), String> {
    let side = &mut sb.dsp_mut().sharc.side;
    for k in 0..cnt {
        if !side.dma_write(sw_addr + k, sharc::Width::W16, 0x0001) {
            return Err(format!("write VISA NOP at {:#x} failed", sw_addr + k));
        }
    }
    eprintln!("stomp-dsp: patched {cnt} VISA NOPs @ {sw_addr:#x}");
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
fn apply_visa_nops(sb: &mut StompBoard, specs: &[String]) -> Result<(), String> {
    for spec in specs {
        let (sw_s, cnt_s) = spec
            .split_once(':')
            .ok_or_else(|| format!("--nop-visa expects SW_ADDR:COUNT, got '{spec}'"))?;
        write_visa_nops(sb, parse_u32_auto(sw_s)?, parse_u32_auto(cnt_s)?)?;
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
fn apply_dm_addrs(sb: &mut StompBoard, dm_specs: &[String]) -> Result<(), String> {
    for spec in dm_specs {
        let (addr_s, val_s) = spec
            .split_once('=')
            .ok_or_else(|| format!("--set-dm expects ADDR=VAL, got '{spec}'"))?;
        let (addr, val) = (parse_u32_auto(addr_s)?, parse_u32_auto(val_s)?);
        sb.dsp_mut()
            .sharc
            .write_dm32(addr, &[val])
            .map_err(|e| format!("write DM {addr:#x}: {e:?}"))?;
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
fn apply_dm_syms(
    sb: &mut StompBoard,
    sym_specs: &[String],
    elf_info: Option<&DebugInfo>,
) -> Result<(), String> {
    for spec in sym_specs {
        let (lhs, val_s) = spec
            .split_once('=')
            .ok_or_else(|| format!("--set-sym expects SYMBOL[+OFF]=VAL, got '{spec}'"))?;
        let (sym, off) = match lhs.split_once('+') {
            Some((s, o)) => (s, parse_u32_auto(o)?),
            None => (lhs, 0),
        };
        let base = elf_info
            .and_then(|i| i.lookup_symbol(sym))
            .ok_or_else(|| format!("symbol '{sym}' not found in --elf"))?;
        let val = parse_u32_auto(val_s)?;
        sb.dsp_mut()
            .sharc
            .write_dm32(base + off, &[val])
            .map_err(|e| format!("write DM {sym}+{off} ({:#x}): {e:?}", base + off))?;
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
pub(super) fn apply_all(
    sb: &mut StompBoard,
    a: &StompDspArgs,
    elf_info: Option<&DebugInfo>,
) -> Result<(), String> {
    apply_prim_patches(sb, &a.patch_prim, elf_info)?;
    apply_visa_cjump_patches(sb, &a.patch_visa_cjump, elf_info)?;
    apply_visa_nops(sb, &a.nop_visa)?;
    apply_dm_addrs(sb, &a.set_dm)?;
    apply_dm_syms(sb, &a.set_sym, elf_info)
}
