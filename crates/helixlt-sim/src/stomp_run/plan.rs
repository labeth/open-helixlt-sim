// ENGMODEL-OWNER-UNIT: FU-CLI
//! Minimal `plan.json` manifest reader for `helixlt-sim stomp --ram-plan`.

use std::path::Path;

pub(super) type RamPlanData = (Vec<(u32, Vec<u8>)>, u32);

// TRLC-LINKS: REQ-SIM-121
fn extract_json_u32(obj: &str, key: &str) -> Option<u32> {
    let needle = format!("\"{key}\"");
    let pos = obj.find(&needle)?;
    let rest = &obj[pos + needle.len()..];
    let colon = rest.find(':')?;
    let val = rest[colon + 1..].trim_start();
    let digits: String = val.chars().take_while(|c| c.is_ascii_digit()).collect();
    digits.parse::<u32>().ok()
}

// TRLC-LINKS: REQ-SIM-121
fn extract_json_str(obj: &str, key: &str) -> Option<String> {
    let needle = format!("\"{key}\"");
    let pos = obj.find(&needle)?;
    let rest = &obj[pos + needle.len()..];
    let colon = rest.find(':')?;
    let val = rest[colon + 1..].trim_start();
    let after_q = val.strip_prefix('"')?;
    let end_q = after_q.find('"')?;
    Some(after_q[..end_q].to_string())
}

// TRLC-LINKS: REQ-SIM-121
fn parse_region_obj(obj: &str, dir: &Path) -> Result<Option<(u32, Vec<u8>, bool)>, String> {
    let (Some(addr), Some(file)) = (extract_json_u32(obj, "addr"), extract_json_str(obj, "file"))
    else {
        return Ok(None);
    };
    let fpath = dir.join(&file);
    let data = std::fs::read(&fpath).map_err(|e| format!("{}: {e}", fpath.display()))?;
    let is_desc = extract_json_str(obj, "label").is_some_and(|l| l.contains("boot descriptor"));
    Ok(Some((addr, data, is_desc)))
}

// TRLC-LINKS: REQ-SIM-121
fn push_parsed_region(
    obj: &str,
    dir: &Path,
    out: &mut (Vec<(u32, Vec<u8>)>, u32),
) -> Result<(), String> {
    let Some((addr, data, is_desc)) = parse_region_obj(obj, dir)? else {
        return Ok(());
    };
    if is_desc {
        out.1 = addr;
    }
    out.0.push((addr, data));
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
/// Minimal dependency-free parser for `plan.json` written by `hxtra/tools/hxf_ram.py plan --out DIR`.
pub(super) fn load_ram_plan(dir: &Path) -> Result<RamPlanData, String> {
    let plan_path = dir.join("plan.json");
    let text =
        std::fs::read_to_string(&plan_path).map_err(|e| format!("{}: {e}", plan_path.display()))?;
    let reg_pos = text
        .find("\"regions\"")
        .ok_or_else(|| format!("{}: missing \"regions\"", plan_path.display()))?;
    let rest = &text[reg_pos..];
    let arr_start = rest
        .find('[')
        .ok_or_else(|| format!("{}: missing '[' after regions", plan_path.display()))?;
    let mut out = (Vec::new(), 0x29EF_F000u32);
    let mut slice = &rest[arr_start + 1..];
    while let Some(obj_start) = slice.find('{') {
        let after = &slice[obj_start + 1..];
        let Some(obj_end) = after.find('}') else {
            break;
        };
        push_parsed_region(&after[..obj_end], dir, &mut out)?;
        let tail = &after[obj_end + 1..];
        if tail.find(']').unwrap_or(usize::MAX) < tail.find('{').unwrap_or(usize::MAX) {
            break;
        }
        slice = tail;
    }
    if out.0.is_empty() {
        return Err(format!("{}: no regions parsed", plan_path.display()));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-121
    #[test]
    fn extract_json_helpers_parse_fields() {
        let obj = r#""addr": 703590400, "file": "desc.bin", "label": "boot descriptor""#;
        assert_eq!(extract_json_u32(obj, "addr"), Some(0x29EF_F000));
        assert_eq!(extract_json_str(obj, "file").as_deref(), Some("desc.bin"));
        assert_eq!(
            extract_json_str(obj, "label").as_deref(),
            Some("boot descriptor")
        );
    }
}
