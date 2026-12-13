//! Clean-room MIT FT8 codec, streaming receiver, 8-GFSK audio synthesizer, and QSO sequencer.

use std::f64::consts::{PI, TAU};

pub mod crc;
pub mod ldpc;
pub mod msg;
pub mod rx;
pub mod tables;

pub use ldpc::{encode_tones, N_SYMBOLS};
pub use msg::{pack_free_text, pack_standard, unpack, Ft8Msg};
pub use rx::{Decoded, Ft8Receiver, MAX_DECODED};
pub use tables::{COSTAS, GFSK_PULSE, GRAY_MAP};

pub const N_BITS: usize = 174;

/// Standard worldwide FT8 USB dial frequencies (Hz).
pub const FT8_BANDS: &[(&str, u64)] = &[
    ("10m", 28_074_000),
    ("12m", 24_915_000),
    ("15m", 21_074_000),
    ("17m", 18_100_000),
    ("20m", 14_074_000),
    ("30m", 10_136_000),
    ("40m", 7_074_000),
    ("80m", 3_573_000),
];

pub fn ft8_dial_for_band(band: &str) -> Option<u64> {
    FT8_BANDS
        .iter()
        .find(|(b, _)| b.eq_ignore_ascii_case(band.trim()))
        .map(|(_, hz)| *hz)
}

/// Compute the BT=2.0 GFSK smoothed tone value (in Q16, `0 ..= 7 * 65535`) at 2 ms update index `j`
/// (`0 .. 79 * 80 = 6320`), extending the first and last symbols smoothly at message boundaries.
#[inline]
pub fn gfsk_tone_q16(tones: &[u8; N_SYMBOLS], j: usize) -> u32 {
    const UPD_PER: usize = 80;
    let s = (j / UPD_PER) as i32;
    let r = j % UPD_PER;
    let mut acc: u32 = 0;
    for d in -1..=1i32 {
        let k = (s + d).clamp(0, (N_SYMBOLS - 1) as i32) as usize;
        let pi = r + ((1 - d) as usize) * UPD_PER;
        acc += tones[k] as u32 * GFSK_PULSE[pi] as u32;
    }
    acc
}

/// Synthesize continuous-phase BT=2.0 8-GFSK FT8 mono `f32` audio (`79` symbols × `160 ms` = `12.640 s`,
/// `6.25 Hz` tone spacing) with smooth `10 ms` raised-cosine start/end ramps.
pub fn synth_ft8_f32(tones: &[u8; N_SYMBOLS], audio_hz: f64, sample_rate: u32, gain: f32) -> Vec<f32> {
    let fs = sample_rate as f64;
    let total = (12.640 * fs).round() as usize;
    let nramp = ((0.010 * fs).round() as usize).max(1);
    let mut out = Vec::with_capacity(total);
    let mut phase = 0.0f64;

    for i in 0..total {
        // Map sample index `i` to 2 ms GFSK update index `0..6320`
        let j = ((i as f64 * 500.0) / fs).floor() as usize;
        let t_q16 = gfsk_tone_q16(tones, j.min(N_SYMBOLS * 80 - 1)) as f64 / 65536.0;
        let f_inst = audio_hz + t_q16 * 6.25;
        let env = if i < nramp {
            0.5 * (1.0 - (PI * i as f64 / nramp as f64).cos())
        } else if i >= total - nramp {
            0.5 * (1.0 + (PI * (i - (total - nramp)) as f64 / nramp as f64).cos())
        } else {
            1.0
        };
        phase = (phase + TAU * f_inst / fs) % TAU;
        out.push((env * phase.sin()) as f32 * gain);
    }
    out
}

/// FT8 QSO state machine stages.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ft8Stage {
    Idle,
    Cq,
    Call,
    Report,
    RReport,
    Rr73,
    Send73,
    FreeText,
}

impl Ft8Stage {
    pub fn label(self) -> &'static str {
        match self {
            Self::Idle => "Monitor",
            Self::Cq => "CQ",
            Self::Call => "Calling",
            Self::Report => "Report",
            Self::RReport => "R-Report",
            Self::Rr73 => "RR73",
            Self::Send73 => "73",
            Self::FreeText => "Free-Text",
        }
    }
}

/// Completed FT8 QSO ready for ADIF logging.
#[derive(Clone, Debug)]
pub struct Ft8CompletedQso {
    pub peer: String,
    pub grid: String,
    pub rx_snr: i8,
    pub tx_snr: i8,
}

/// Desktop FT8 QSO sequencer (supports Even/Odd Run CQ, Pounce, Auto-Answer, 13-char Free-Text/SOS, QRM dodge).
#[derive(Clone, Debug)]
pub struct Ft8Sequencer {
    pub stage: Ft8Stage,
    pub tx_parity: u8, // 0 = even (:00/:30), 1 = odd (:15/:45)
    pub tx_audio_hz: u16,
    pub peer_call: String,
    pub peer_grid: String,
    pub peer_rx_snr: i8,
    pub my_tx_snr: i8,
    pub tries: u8,
    pub free_text: String,
    pub last_tx_text: String,
}

impl Default for Ft8Sequencer {
    fn default() -> Self {
        Self {
            stage: Ft8Stage::Idle,
            tx_parity: 0,
            tx_audio_hz: 1200,
            peer_call: String::new(),
            peer_grid: "----".to_string(),
            peer_rx_snr: -10,
            my_tx_snr: -10,
            tries: 0,
            free_text: String::new(),
            last_tx_text: String::new(),
        }
    }
}

impl Ft8Sequencer {
    pub fn stop(&mut self) {
        self.stage = Ft8Stage::Idle;
        self.tries = 0;
    }

    pub fn start_cq(&mut self, parity: u8) {
        self.stage = Ft8Stage::Cq;
        self.tx_parity = parity & 1;
        self.peer_call.clear();
        self.peer_grid = "----".to_string();
        self.tries = 0;
    }

    pub fn start_free_text(&mut self, text: &str, parity: u8) {
        self.free_text = text.trim().to_ascii_uppercase().chars().take(13).collect();
        self.stage = Ft8Stage::FreeText;
        self.tx_parity = parity & 1;
        self.tries = 0;
    }

    pub fn pounce(&mut self, peer_call: &str, peer_grid: &str, snr_db: i8, rx_slot_parity: u8) {
        self.peer_call = peer_call.trim().to_ascii_uppercase();
        self.peer_grid = if peer_grid.len() == 4 {
            peer_grid.to_ascii_uppercase()
        } else {
            "----".to_string()
        };
        self.peer_rx_snr = snr_db;
        self.tx_parity = (rx_slot_parity ^ 1) & 1;
        self.stage = Ft8Stage::Call;
        self.tries = 0;
    }

    /// Process a decoded FT8 message addressed to `my_call`. Returns a completed QSO if logged.
    pub fn on_rx(
        &mut self,
        msg: &Ft8Msg,
        snr_db: i8,
        rx_slot_parity: u8,
        my_call: &str,
    ) -> Option<Ft8CompletedQso> {
        let Ft8Msg::Standard { to, to_len, de, de_len, extra, extra_len, .. } = msg else {
            return None;
        };
        let to_s = std::str::from_utf8(&to[..*to_len as usize]).unwrap_or("").trim();
        let de_s = std::str::from_utf8(&de[..*de_len as usize]).unwrap_or("").trim();
        let ex_s = std::str::from_utf8(&extra[..*extra_len as usize]).unwrap_or("").trim();

        let my_base = my_call.split('/').next().unwrap_or(my_call);
        if !to_s.eq_ignore_ascii_case(my_base) || de_s.eq_ignore_ascii_case(my_base) {
            return None;
        }
        // If we're idle or CQing and someone calls us, engage — except ignore late RR73/RRR/73 when already Idle
        // so repeated sign-offs never double-log a completed QSO!
        if self.stage == Ft8Stage::Idle && matches!(ex_s, "RR73" | "RRR" | "73") {
            return None;
        }
        if self.stage == Ft8Stage::Cq || (self.stage == Ft8Stage::Idle && !de_s.is_empty()) {
            self.peer_call = de_s.to_string();
            self.tx_parity = (rx_slot_parity ^ 1) & 1;
        }
        if !self.peer_call.eq_ignore_ascii_case(de_s) {
            return None;
        }
        self.peer_rx_snr = snr_db;
        self.tries = 0;

        if ex_s == "RR73" || ex_s == "RRR" {
            self.stage = Ft8Stage::Send73;
            return Some(Ft8CompletedQso {
                peer: self.peer_call.clone(),
                grid: self.peer_grid.clone(),
                rx_snr: self.peer_rx_snr,
                tx_snr: self.my_tx_snr,
            });
        } else if ex_s == "73" {
            self.stage = Ft8Stage::Idle;
            return None;
        } else if let Some(rest) = ex_s.strip_prefix('R') {
            if let Ok(v) = rest.parse::<i8>() {
                self.my_tx_snr = v;
                self.stage = Ft8Stage::Rr73;
                return Some(Ft8CompletedQso {
                    peer: self.peer_call.clone(),
                    grid: self.peer_grid.clone(),
                    rx_snr: self.peer_rx_snr,
                    tx_snr: self.my_tx_snr,
                });
            }
        } else if ex_s.starts_with('+') || ex_s.starts_with('-') {
            if let Ok(v) = ex_s.parse::<i8>() {
                self.my_tx_snr = v;
                self.stage = Ft8Stage::RReport;
                return None;
            }
        } else if ex_s.len() == 4
            && ex_s.as_bytes()[0].is_ascii_alphabetic()
            && ex_s.as_bytes()[1].is_ascii_alphabetic()
            && ex_s.as_bytes()[2].is_ascii_digit()
            && ex_s.as_bytes()[3].is_ascii_digit()
        {
            self.peer_grid = ex_s.to_string();
            self.stage = Ft8Stage::Report;
            return None;
        }
        None
    }

    /// Build the 79-symbol FT8 tones for the current TX slot if `slot_parity == self.tx_parity`.
    pub fn plan_tx(&mut self, slot_parity: u8, my_call: &str, my_grid: &str) -> Option<([u8; N_SYMBOLS], String)> {
        if self.stage == Ft8Stage::Idle || (slot_parity & 1) != self.tx_parity {
            return None;
        }
        let my_base = my_call.split('/').next().unwrap_or(my_call).trim();
        let grid4 = if my_grid.len() >= 4 { &my_grid[..4] } else { "AA00" };
        let (payload, text) = match self.stage {
            Ft8Stage::Idle => return None,
            Ft8Stage::Cq => {
                let p = pack_standard(b"CQ", my_base.as_bytes(), grid4.as_bytes())?;
                (p, format!("CQ {my_base} {grid4}"))
            }
            Ft8Stage::Call => {
                let p = pack_standard(self.peer_call.as_bytes(), my_base.as_bytes(), grid4.as_bytes())?;
                (p, format!("{} {my_base} {grid4}", self.peer_call))
            }
            Ft8Stage::Report => {
                let rpt = format!("{:+03}", self.peer_rx_snr.clamp(-30, 30));
                let p = pack_standard(self.peer_call.as_bytes(), my_base.as_bytes(), rpt.as_bytes())?;
                (p, format!("{} {my_base} {rpt}", self.peer_call))
            }
            Ft8Stage::RReport => {
                let rpt = format!("R{:+03}", self.peer_rx_snr.clamp(-30, 30));
                let p = pack_standard(self.peer_call.as_bytes(), my_base.as_bytes(), rpt.as_bytes())?;
                (p, format!("{} {my_base} {rpt}", self.peer_call))
            }
            Ft8Stage::Rr73 => {
                let p = pack_standard(self.peer_call.as_bytes(), my_base.as_bytes(), b"RR73")?;
                (p, format!("{} {my_base} RR73", self.peer_call))
            }
            Ft8Stage::Send73 => {
                let p = pack_standard(self.peer_call.as_bytes(), my_base.as_bytes(), b"73")?;
                (p, format!("{} {my_base} 73", self.peer_call))
            }
            Ft8Stage::FreeText => {
                let p = pack_free_text(self.free_text.as_bytes());
                (p, self.free_text.clone())
            }
        };
        self.last_tx_text = text.clone();
        self.tries = self.tries.saturating_add(1);
        if matches!(self.stage, Ft8Stage::Rr73 | Ft8Stage::Send73 | Ft8Stage::FreeText) || self.tries >= 8 {
            if self.stage != Ft8Stage::Cq {
                self.stage = Ft8Stage::Idle;
            }
        }
        Some((encode_tones(&payload), text))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn desktop_ft8_synth_and_rx_roundtrip() {
        let p = pack_standard(b"CQ", b"N6RO", b"CM87").unwrap();
        let tones = encode_tones(&p);
        let tx = synth_ft8_f32(&tones, 1250.0, 24_000, 0.35);
        // 0.5 s lead-in + 12.64 s signal + 1.4 s tail at 24 kHz with realistic -10 dB noise floor
        let mut buf = vec![0i16; 14 * 24_000];
        let mut rng: u64 = 0x1234_5678_9ABC_DEF0;
        for s in buf.iter_mut() {
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            let u1 = ((rng >> 33) as i32 - (1 << 30)) as f32 / (1u32 << 30) as f32;
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            let u2 = ((rng >> 33) as i32 - (1 << 30)) as f32 / (1u32 << 30) as f32;
            *s = ((u1 + u2) * 3000.0) as i16;
        }
        let lead = 12_000usize;
        for (i, &s) in tx.iter().enumerate() {
            if lead + i < buf.len() {
                buf[lead + i] = buf[lead + i].saturating_add((s * 4_000.0).clamp(-28000.0, 28000.0) as i16);
            }
        }
        let mut rx = Box::new(Ft8Receiver::new());
        for ch in buf.chunks(480) {
            rx.push_samples(ch);
        }
        let mut out = [Decoded::EMPTY; MAX_DECODED];
        let n = rx.finish_slot(&mut out);
        assert_eq!(n, 1, "expected 1 FT8 decode from synth_ft8_f32");
        let m = unpack(&out[0].payload);
        let mut tb = [0u8; 32];
        let len = m.format(&mut tb);
        assert_eq!(std::str::from_utf8(&tb[..len]).unwrap(), "CQ N6RO CM87");
    }

    #[test]
    fn ft8_golden_symbols_and_sequencer_edge_cases() {
        // Golden WSJT-X 2.7.0 channel symbols for "CQ K2LAB EN61"
        let p = pack_standard(b"CQ", b"K2LAB", b"EN61").unwrap();
        let tones = encode_tones(&p);
        let exp = b"3140652000000001005705611705125324313140652077716107411077563605151172163140652";
        for (i, &ch) in exp.iter().enumerate() {
            assert_eq!(tones[i], ch - b'0', "FT8 symbol mismatch at {i}");
        }

        // FreeText transmits once and returns to Idle
        let mut seq = Ft8Sequencer::default();
        seq.start_free_text("HELLO WORLD", 0);
        assert!(seq.plan_tx(0, "NQ6N", "CM87").is_some());
        assert_eq!(seq.stage, Ft8Stage::Idle);
        assert!(seq.plan_tx(0, "NQ6N", "CM87").is_none());

        // Late RR73 while already Idle must NOT double-log a QSO
        let rr73 = unpack(&pack_standard(b"NQ6N", b"K2LAB", b"RR73").unwrap());
        assert!(seq.on_rx(&rr73, -5, 1, "NQ6N").is_none());
        assert_eq!(seq.stage, Ft8Stage::Idle);
    }

    #[test]
    fn desktop_ft8_strong_high_freq_and_wide_dt_multi_signal() {
        // Verify full desktop FT8 passband (200..3000 Hz), unclipped strong (+15 dB) signals,
        // wide DT (+1.0 s), and simultaneous multi-signal SIC decoding.
        let p_strong = pack_standard(b"CQ", b"K2LAB", b"EN61").unwrap();
        let p_high = pack_standard(b"CQ", b"W1AW", b"FN31").unwrap();
        let tx_strong = synth_ft8_f32(&encode_tones(&p_strong), 1400.0, 24_000, 1.0);
        let tx_high = synth_ft8_f32(&encode_tones(&p_high), 2450.0, 24_000, 0.25);

        let mut buf = vec![0i16; 15 * 24_000];
        let mut rng: u64 = 0xCAFE_BABE_1234_5678;
        for s in buf.iter_mut() {
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            let u1 = ((rng >> 33) as i32 - (1 << 30)) as f32 / (1u32 << 30) as f32;
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            let u2 = ((rng >> 33) as i32 - (1 << 30)) as f32 / (1u32 << 30) as f32;
            *s = ((u1 + u2) * 800.0) as i16; // low noise floor -> strong signal is +15 dB+
        }
        // Strong signal at 1400 Hz, DT=+0.2 s (0.7 s from slot start)
        let lead1 = (0.7 * 24_000.0) as usize;
        for (i, &x) in tx_strong.iter().enumerate() {
            if lead1 + i < buf.len() {
                buf[lead1 + i] = buf[lead1 + i].saturating_add((x * 16_000.0) as i16);
            }
        }
        // Weaker high-band signal at 2450 Hz (> 1900 Hz!), DT=+1.0 s (1.5 s from slot start)
        let lead2 = (1.5 * 24_000.0) as usize;
        for (i, &x) in tx_high.iter().enumerate() {
            if lead2 + i < buf.len() {
                buf[lead2 + i] = buf[lead2 + i].saturating_add((x * 4_000.0) as i16);
            }
        }
        let mut rx = Box::new(Ft8Receiver::new());
        rx.push_samples(&buf);
        let mut out = [Decoded::EMPTY; MAX_DECODED];
        let n = rx.finish_slot(&mut out);
        let texts: Vec<String> = out[..n]
            .iter()
            .map(|d| {
                let m = unpack(&d.payload);
                let mut tb = [0u8; 32];
                let len = m.format(&mut tb);
                std::str::from_utf8(&tb[..len]).unwrap().to_string()
            })
            .collect();
        assert!(texts.iter().any(|t| t == "CQ K2LAB EN61"), "missed strong 1400 Hz FT8: {texts:?}");
        assert!(texts.iter().any(|t| t == "CQ W1AW FN31"), "missed high-band 2450 Hz DT=+1.0s FT8: {texts:?}");
    }
}
