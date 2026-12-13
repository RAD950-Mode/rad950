//! ADIF log reader and writer for RAD950 / RAD950-60 (accepting legacy SOL950 on read).

use std::fs::{self, OpenOptions};
use std::io::Write;
use std::path::Path;

use crate::engine::{Band, CompletedQso, DigitalMode, NodeEngine};

/// Format a single `CompletedQso` as a complete standalone ADIF 3.1.4 document
/// (used for live single-QSO upload to `rad950.org/api/upload`).
pub fn format_single_adif_qso(qso: &CompletedQso, my_call: &str, my_grid: &str) -> String {
    let mut s = String::from("RAD950 ADIF Log\n<adif_ver:5>3.1.4\n<programid:6>RAD950\n<eoh>\n");
    s.push_str(&format_adif_record(qso, my_call, my_grid));
    s.push('\n');
    s
}

fn format_adif_record(qso: &CompletedQso, my_call: &str, my_grid: &str) -> String {
    let (date, time) = format_adif_utc(qso.utc_sec);
    let freq_mhz = format!("{:.6}", qso.dial_hz as f64 / 1_000_000.0);
    let band = qso.band.label();
    let mode = qso.digital_mode.adif_mode();
    let rst_sent = format!("{:+03}", qso.rx_snr);
    let rst_rcvd = format!("{:+03}", qso.tx_snr);

    let mut rec = format!(
        "<call:{}>{} <qso_date:8>{} <time_on:6>{} <band:{}>{} <freq:{}>{} <mode:{}>{} <rst_sent:{}>{} <rst_rcvd:{}>{}",
        qso.peer.len(), qso.peer,
        date, time,
        band.len(), band,
        freq_mhz.len(), freq_mhz,
        mode.len(), mode,
        rst_sent.len(), rst_sent,
        rst_rcvd.len(), rst_rcvd,
    );
    if qso.grid.len() == 4 && qso.grid != "----" {
        rec.push_str(&format!(" <gridsquare:4>{}", qso.grid));
    }
    if !my_call.is_empty() {
        rec.push_str(&format!(" <station_callsign:{}>{}", my_call.len(), my_call));
    }
    if my_grid.len() == 4 && my_grid != "----" {
        rec.push_str(&format!(" <my_gridsquare:4>{}", my_grid));
    }
    rec.push_str(" <eor>");
    rec
}

pub fn append_adif_qso(path: &Path, qso: &CompletedQso, my_call: &str, my_grid: &str) -> std::io::Result<()> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            let _ = fs::create_dir_all(parent);
        }
    }
    let need_header = !path.exists() || fs::metadata(path).map(|m| m.len() == 0).unwrap_or(true);
    let mut f = OpenOptions::new().create(true).append(true).open(path)?;
    if need_header {
        writeln!(f, "RAD950 ADIF Log\n<adif_ver:5>3.1.4\n<programid:6>RAD950\n<eoh>")?;
    }
    writeln!(f, "{}", format_adif_record(qso, my_call, my_grid))?;
    Ok(())
}

pub fn load_adif_into_engine(path: &Path, engine: &mut NodeEngine) -> usize {
    load_adif_records(path, engine).len()
}

/// Load RAD950 / RAD950-60 (and legacy SOL950) QSOs from an ADIF file,
/// populating `engine`'s worked sets and returning records newest-first for the Log tab.
pub fn load_adif_records(path: &Path, engine: &mut NodeEngine) -> Vec<CompletedQso> {
    let Ok(content) = fs::read_to_string(path) else {
        return Vec::new();
    };
    parse_adif_records(&content, engine)
}

pub fn parse_adif_worked(adif: &str, engine: &mut NodeEngine) -> usize {
    parse_adif_records(adif, engine)
        .into_iter()
        .filter(|q| matches!(q.digital_mode, DigitalMode::Rad950 | DigitalMode::Rad950_60))
        .count()
}

pub fn parse_adif_records(adif: &str, engine: &mut NodeEngine) -> Vec<CompletedQso> {
    let bytes = adif.as_bytes();
    let n = bytes.len();
    let mut pos = 0usize;

    if let Some(eoh) = adif.to_ascii_uppercase().find("<EOH>") {
        pos = eoh + 5;
    }

    let mut records = Vec::new();
    let mut call = String::new();
    let mut grid = String::new();
    let mut band_s = String::new();
    let mut freq_s = String::new();
    let mut mode_s = String::new();
    let mut date_s = String::new();
    let mut time_s = String::new();
    let mut rst_sent_s = String::new();
    let mut rst_rcvd_s = String::new();

    while pos < n {
        let Some(lt_rel) = adif[pos..].find('<') else {
            break;
        };
        let lt = pos + lt_rel;
        let Some(gt_rel) = adif[lt + 1..].find('>') else {
            break;
        };
        let gt = lt + 1 + gt_rel;
        let tag = &adif[lt + 1..gt];
        pos = gt + 1;

        let mut parts = tag.split(':');
        let name = parts.next().unwrap_or("").trim().to_ascii_uppercase();
        if name == "EOR" {
            if !call.is_empty() {
                let m = mode_s.trim().to_ascii_uppercase();
                let is_rad950 = m.is_empty() || m == "RAD950" || m == "RAD950-60" || m == "SOL950";
                let is_ft8 = m == "FT8";
                if is_rad950 || is_ft8 {
                    let dial_hz = freq_s
                        .trim()
                        .parse::<f64>()
                        .ok()
                        .map(|mhz| (mhz * 1_000_000.0).round() as u64)
                        .or_else(|| Band::parse(&band_s).map(|(_, hz)| hz))
                        .unwrap_or(0);
                    let band = Band::parse(&band_s)
                        .map(|(b, _)| b)
                        .unwrap_or_else(|| Band::from_dial_hz(dial_hz));
                    let g_disp = if grid.trim().is_empty() {
                        "----".to_string()
                    } else {
                        grid.trim().to_ascii_uppercase()
                    };
                    if is_rad950 {
                        engine.record_worked(&call, &g_disp, band);
                    }
                    records.push(CompletedQso {
                        utc_sec: parse_adif_utc(&date_s, &time_s),
                        dial_hz,
                        band,
                        peer: call.trim().to_ascii_uppercase(),
                        grid: g_disp,
                        rx_snr: rst_sent_s.trim().parse::<i8>().unwrap_or(0),
                        tx_snr: rst_rcvd_s.trim().parse::<i8>().unwrap_or(0),
                        mode60: m == "RAD950-60",
                        digital_mode: if m == "RAD950-60" {
                            DigitalMode::Rad950_60
                        } else if m == "FT8" {
                            DigitalMode::Ft8
                        } else if m == "WSPR" {
                            DigitalMode::Wspr
                        } else {
                            DigitalMode::Rad950
                        },
                    });
                }
            }
            call.clear();
            grid.clear();
            band_s.clear();
            freq_s.clear();
            mode_s.clear();
            date_s.clear();
            time_s.clear();
            rst_sent_s.clear();
            rst_rcvd_s.clear();
            continue;
        }
        let Some(len_str) = parts.next() else {
            continue;
        };
        let Ok(flen) = len_str.trim().parse::<usize>() else {
            continue;
        };
        let end = (pos + flen).min(n);
        let val = &adif[pos..end];
        pos = end;

        match name.as_str() {
            "CALL" => call = val.to_string(),
            "GRIDSQUARE" => grid = val.to_string(),
            "BAND" => band_s = val.to_string(),
            "FREQ" => freq_s = val.to_string(),
            "MODE" => mode_s = val.to_string(),
            "QSO_DATE" => date_s = val.to_string(),
            "TIME_ON" => time_s = val.to_string(),
            "RST_SENT" => rst_sent_s = val.to_string(),
            "RST_RCVD" => rst_rcvd_s = val.to_string(),
            _ => {}
        }
    }
    records.reverse(); // newest-first for the GUI Log tab
    records
}

fn parse_adif_utc(date_s: &str, time_s: &str) -> u64 {
    let d = date_s.trim();
    let t = time_s.trim();
    let (y, m, day) = if d.len() == 8 {
        (
            d[0..4].parse::<i64>().unwrap_or(1970),
            d[4..6].parse::<u32>().unwrap_or(1),
            d[6..8].parse::<u32>().unwrap_or(1),
        )
    } else {
        (1970, 1, 1)
    };
    let (hh, mm, ss) = if t.len() >= 6 {
        (
            t[0..2].parse::<u64>().unwrap_or(0),
            t[2..4].parse::<u64>().unwrap_or(0),
            t[4..6].parse::<u64>().unwrap_or(0),
        )
    } else if t.len() >= 4 {
        (
            t[0..2].parse::<u64>().unwrap_or(0),
            t[2..4].parse::<u64>().unwrap_or(0),
            0,
        )
    } else {
        (0, 0, 0)
    };
    // Howard Hinnant days-from-civil
    let yr = if m <= 2 { y - 1 } else { y };
    let era = if yr >= 0 { yr } else { yr - 399 } / 400;
    let yoe = (yr - era * 400) as u64;
    let mp = if m > 2 { m - 3 } else { m + 9 } as u64;
    let doy = (153 * mp + 2) / 5 + (day as u64) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    let days = era * 146_097 + (doe as i64) - 719_468;
    let day_secs = (days.max(0) as u64) * 86_400;
    day_secs + hh * 3600 + mm * 60 + ss
}

fn format_adif_utc(utc_sec: u64) -> (String, String) {
    // Civil date from Unix days (Howard Hinnant algorithm)
    let days = (utc_sec / 86_400) as i64;
    let tod = utc_sec % 86_400;
    let z = days + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = if m <= 2 { y + 1 } else { y };
    let hh = tod / 3600;
    let mm = (tod % 3600) / 60;
    let ss = tod % 60;
    (format!("{y:04}{m:02}{d:02}"), format!("{hh:02}{mm:02}{ss:02}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::{parse_call_and_suffix, parse_grid};

    #[test]
    fn adif_loads_rad950_and_skips_ft8() {
        let (c, s, d) = parse_call_and_suffix("NQ6N").unwrap();
        let (g, gs) = parse_grid("EN61").unwrap();
        let mut eng = NodeEngine::new(c, s, d, g, gs, 18_104_000);
        let sample = "Header<eoh>\n\
            <call:5>K1ABC <gridsquare:4>FN42 <mode:6>RAD950 <band:3>17m <eor>\n\
            <call:5>W9FT8 <gridsquare:4>EM79 <mode:3>FT8 <band:3>17m <eor>\n\
            <call:5>W2OLD <gridsquare:4>DM13 <mode:6>SOL950 <freq:6>21.078 <eor>\n";
        assert_eq!(parse_adif_worked(sample, &mut eng), 2);
        assert!(eng.worked_grids_all.contains("FN42"));
        assert!(eng.worked_grids_all.contains("DM13"));
        assert!(!eng.worked_grids_all.contains("EM79"));
    }
}
