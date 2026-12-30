// ENGMODEL-OWNER-UNIT: FU-CLI
//! CLI option and front-panel event parsers for `helixlt-sim stomp`.

use super::StompRunArgs;
use board::script;
use board::stomp::{StompOptions, StompPanelEvent};
use sim_core::{Ps, PS_PER_MS};
use std::path::PathBuf;

const BUTTON_NAMES: &[(&str, u8)] = &[
    ("knob1", 0),
    ("knob2", 1),
    ("knob3", 2),
    ("knob4", 3),
    ("upper", 3),
    ("knob5", 4),
    ("lower", 4),
    ("page_left", 5),
    ("pagel", 5),
    ("view", 6),
    ("action", 7),
    ("page_right", 8),
    ("pager", 8),
    ("fs1", 9),
    ("fs2", 10),
    ("fs3", 11),
    ("touch1", 12),
    ("touch2", 13),
    ("touch3", 14),
];

const ENCODER_NAMES: &[(&str, u8)] = &[
    ("knob1", 0),
    ("knob2", 1),
    ("knob3", 2),
    ("knob4", 3),
    ("upper", 3),
    ("knob5", 4),
    ("lower", 4),
];

// TRLC-LINKS: REQ-SIM-121
fn button_code(name: &str) -> Result<u8, String> {
    BUTTON_NAMES
        .iter()
        .find(|(k, _)| *k == name)
        .map(|(_, c)| *c)
        .ok_or_else(|| format!("unknown HX Stomp button '{name}'"))
}

// TRLC-LINKS: REQ-SIM-121
fn encoder_code(name: &str) -> Result<u8, String> {
    ENCODER_NAMES
        .iter()
        .find(|(k, _)| *k == name)
        .map(|(_, c)| *c)
        .ok_or_else(|| format!("unknown HX Stomp encoder '{name}'"))
}

// TRLC-LINKS: REQ-SIM-121
fn parse_one_panel(spec: &str, out: &mut Vec<StompPanelEvent>) -> Result<(), String> {
    let (t_s, act) = spec
        .split_once(':')
        .ok_or_else(|| format!("--panel expects TIME:ACTION, got '{spec}'"))?;
    let at = script::parse_time(t_s).map_err(|e| format!("bad time '{t_s}': {e}"))?;
    if let Some(v_s) = act.strip_prefix("vol=") {
        let level: u8 = v_s
            .parse()
            .map_err(|_| format!("bad volume level '{v_s}' (0..=100)"))?;
        if level > 100 {
            return Err(format!("volume level {level} > 100"));
        }
        out.push(StompPanelEvent::Volume { at, level });
    } else if let Some(b_s) = act.strip_prefix("press=") {
        let code = button_code(b_s)?;
        out.push(StompPanelEvent::Button {
            at,
            code,
            pressed: true,
        });
        out.push(StompPanelEvent::Button {
            at: at + 80 * PS_PER_MS,
            code,
            pressed: false,
        });
    } else if let Some(t_spec) = act.strip_prefix("turn=") {
        let (k_s, d_s) = t_spec
            .split_once(':')
            .ok_or_else(|| format!("turn expects turn=KNOB:DELTA, got '{act}'"))?;
        let code = encoder_code(k_s)?;
        let delta: i8 = d_s.parse().map_err(|_| format!("bad turn delta '{d_s}'"))?;
        out.push(StompPanelEvent::Encoder { at, code, delta });
    } else {
        return Err(format!(
            "unknown --panel action '{act}' (expected vol=, press=, or turn=)"
        ));
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-121
pub(super) fn parse_panel_specs(specs: &[String]) -> Result<Vec<StompPanelEvent>, String> {
    let mut out = Vec::new();
    for spec in specs {
        parse_one_panel(spec, &mut out)?;
    }
    Ok(out)
}

// TRLC-LINKS: REQ-SIM-121
pub(super) fn build_options(a: &StompRunArgs) -> Result<StompOptions, String> {
    let jedec = u32::from_str_radix(a.spifi_jedec.trim_start_matches("0x"), 16)
        .map_err(|e| format!("bad --spifi-jedec '{}': {e}", a.spifi_jedec))?;
    Ok(StompOptions {
        dsp_cs_pin: a.dsp_cs_pin.clone(),
        dsp_reset_pin: a.dsp_reset_pin.clone(),
        dsp_ready_pin: a.dsp_ready_pin.clone(),
        spifi_jedec_id: [
            ((jedec >> 16) & 0xFF) as u8,
            ((jedec >> 8) & 0xFF) as u8,
            (jedec & 0xFF) as u8,
        ],
        ssp_burst: a.ssp_burst,
        panel_events: parse_panel_specs(&a.panel)?,
        ..StompOptions::default()
    })
}

// TRLC-LINKS: REQ-SIM-121
pub(super) fn parse_lcd_snaps(specs: &[String]) -> Result<Vec<(Ps, PathBuf)>, String> {
    let mut snaps = Vec::new();
    for spec in specs {
        let (t_s, p_s) = spec
            .split_once('=')
            .ok_or_else(|| format!("--lcd-at expects TIME=FILE.png, got '{spec}'"))?;
        let at = script::parse_time(t_s).map_err(|e| format!("bad time '{t_s}': {e}"))?;
        snaps.push((at, PathBuf::from(p_s)));
    }
    snaps.sort_by_key(|(t, _)| *t);
    Ok(snaps)
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-121
    #[test]
    fn parse_panel_specs_handles_vol_press_and_turn() {
        let specs = vec![
            "10ms:vol=75".to_string(),
            "20ms:press=view".to_string(),
            "30ms:turn=knob1:-2".to_string(),
        ];
        let evs = parse_panel_specs(&specs).unwrap();
        assert_eq!(evs.len(), 4);
        assert_eq!(
            evs[0],
            StompPanelEvent::Volume {
                at: 10 * PS_PER_MS,
                level: 75
            }
        );
        assert_eq!(
            evs[1],
            StompPanelEvent::Button {
                at: 20 * PS_PER_MS,
                code: 6,
                pressed: true
            }
        );
        assert_eq!(
            evs[3],
            StompPanelEvent::Encoder {
                at: 30 * PS_PER_MS,
                code: 0,
                delta: -2
            }
        );
    }
}
