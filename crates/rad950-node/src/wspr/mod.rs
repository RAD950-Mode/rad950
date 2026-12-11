//! Clean-room MIT WSPR-2 codec, streaming receiver, 4-FSK audio synthesizer, and beacon scheduler.

use std::f64::consts::{PI, TAU};

pub mod fano;
pub mod rx;

pub use fano::N_SYMBOLS;
pub use rx::{Decoded, WsprReceiver, BASEBAND_RATE_HZ, INPUT_RATE_HZ, MAX_DECODED};

/// Standard 162-bit WSPR-2 pseudo-random synchronization vector.
pub const SYNC: [u8; N_SYMBOLS] = [
    1, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1, 1, 1, 0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 1, 0, 0,
    0, 0, 0, 0, 1, 0, 1, 1, 0, 0, 1, 1, 0, 1, 0, 0, 0, 1, 1, 0, 1, 0, 0, 0, 0, 1, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 0, 1, 0, 0, 1, 0,
    1, 1, 0, 0, 0, 1, 1, 0, 1, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 1, 1, 1, 0, 1, 1, 0, 0, 1, 1, 0, 1, 0, 0, 0, 1,
    1, 1, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 1, 0, 1, 1, 0, 0, 0, 1, 1, 0, 0, 0,
];

/// Valid WSPR-2 reported power levels in dBm (`0..=60`).
pub const VALID_DBM: [u8; 19] = [0, 3, 7, 10, 13, 17, 20, 23, 27, 30, 33, 37, 40, 43, 47, 50, 53, 57, 60];

/// Standard worldwide WSPR-2 USB dial frequencies (Hz).
pub const WSPR_BANDS: &[(&str, u64)] = &[
    ("10m", 28_124_600),
    ("12m", 24_924_600),
    ("15m", 21_094_600),
    ("17m", 18_104_600),
    ("20m", 14_095_600),
    ("30m", 10_138_700),
    ("40m", 7_038_600),
    ("80m", 3_568_600),
];

pub fn wspr_dial_for_band(band: &str) -> Option<u64> {
    WSPR_BANDS
        .iter()
        .find(|(b, _)| b.eq_ignore_ascii_case(band.trim()))
        .map(|(_, hz)| *hz)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WsprMsg {
    pub call: [u8; 6],
    pub call_len: u8,
    pub grid: [u8; 4],
    pub dbm: u8,
}

impl WsprMsg {
    pub const EMPTY: Self = Self {
        call: [0; 6],
        call_len: 0,
        grid: *b"----",
        dbm: 0,
    };

    pub fn call_bytes(&self) -> &[u8] {
        &self.call[..self.call_len as usize]
    }
}

pub fn snap_dbm(dbm: u8) -> u8 {
    let mut best = VALID_DBM[0];
    let mut best_d = u8::MAX;
    for &v in &VALID_DBM {
        let d = v.abs_diff(dbm);
        if d < best_d {
            best_d = d;
            best = v;
        }
    }
    best
}

fn enc_alnum(c: u8) -> Option<u32> {
    match c.to_ascii_uppercase() {
        b'0'..=b'9' => Some((c - b'0') as u32),
        b'A'..=b'Z' => Some((c.to_ascii_uppercase() - b'A') as u32 + 10),
        b' ' => Some(36),
        _ => None,
    }
}

fn enc_alpha(c: u8) -> Option<u32> {
    match c.to_ascii_uppercase() {
        b'A'..=b'Z' => Some((c.to_ascii_uppercase() - b'A') as u32),
        b' ' => Some(26),
        _ => None,
    }
}

fn dec_alnum(v: u32) -> Option<u8> {
    match v {
        0..=9 => Some(b'0' + v as u8),
        10..=35 => Some(b'A' + (v - 10) as u8),
        36 => Some(b' '),
        _ => None,
    }
}

fn dec_alpha(v: u32) -> Option<u8> {
    match v {
        0..=25 => Some(b'A' + v as u8),
        26 => Some(b' '),
        _ => None,
    }
}

pub fn pack_wspr(call: &[u8], grid: &[u8; 4], dbm: u8) -> Option<u64> {
    let mut trimmed = [0u8; 6];
    let mut len = 0usize;
    for &b in call {
        let c = b.to_ascii_uppercase();
        if c.is_ascii_alphanumeric() {
            if len >= 6 {
                return None;
            }
            trimmed[len] = c;
            len += 1;
        }
    }
    if len < 3 {
        return None;
    }
    let mut padded = [b' '; 6];
    if trimmed[1].is_ascii_digit() {
        if len > 5 {
            return None;
        }
        padded[1..1 + len].copy_from_slice(&trimmed[..len]);
    } else if trimmed[2].is_ascii_digit() {
        padded[..len].copy_from_slice(&trimmed[..len]);
    } else {
        return None;
    }

    let c0 = enc_alnum(padded[0])?;
    let c1 = enc_alnum(padded[1])?;
    if c1 >= 36 {
        return None;
    }
    let c2 = padded[2].checked_sub(b'0')? as u32;
    if c2 >= 10 {
        return None;
    }
    let c3 = enc_alpha(padded[3])?;
    let c4 = enc_alpha(padded[4])?;
    let c5 = enc_alpha(padded[5])?;
    let n = (((((c0 * 36 + c1) * 10 + c2) * 27 + c3) * 27 + c4) * 27 + c5) as u64;

    let g0 = grid[0].to_ascii_uppercase();
    let g1 = grid[1].to_ascii_uppercase();
    let g2 = grid[2];
    let g3 = grid[3];
    if !(b'A'..=b'R').contains(&g0) || !(b'A'..=b'R').contains(&g1) || !g2.is_ascii_digit() || !g3.is_ascii_digit() {
        return None;
    }
    let m1 = (179 - 10 * (g0 - b'A') as u32 - (g2 - b'0') as u32) * 180
        + 10 * (g1 - b'A') as u32
        + (g3 - b'0') as u32;
    let pwr = snap_dbm(dbm) as u32;
    let m = (m1 * 128 + pwr + 64) as u64;

    Some((n << 22) | m)
}

pub fn unpack_wspr(bits50: u64) -> Option<WsprMsg> {
    let mut n = ((bits50 >> 22) & ((1 << 28) - 1)) as u32;
    let m = (bits50 & ((1 << 22) - 1)) as u32;

    if n >= 262_177_560 {
        return None;
    }
    let c5 = dec_alpha(n % 27)?;
    n /= 27;
    let c4 = dec_alpha(n % 27)?;
    n /= 27;
    let c3 = dec_alpha(n % 27)?;
    n /= 27;
    let c2 = b'0' + (n % 10) as u8;
    n /= 10;
    let c1 = dec_alnum(n % 36)?;
    n /= 36;
    let c0 = dec_alnum(n)?;

    let raw = [c0, c1, c2, c3, c4, c5];
    let mut call = [0u8; 6];
    let mut call_len = 0usize;
    let mut seen_non_space = false;
    let mut ended = false;
    for &ch in &raw {
        if ch == b' ' {
            if seen_non_space {
                ended = true;
            }
        } else {
            if ended {
                return None;
            }
            seen_non_space = true;
            call[call_len] = ch;
            call_len += 1;
        }
    }
    if call_len < 3 || !call[..call_len].iter().any(|b| b.is_ascii_alphabetic()) {
        return None;
    }

    let pwr_raw = m & 127;
    if !(64..=124).contains(&pwr_raw) {
        return None;
    }
    let dbm = (pwr_raw - 64) as u8;
    if !VALID_DBM.contains(&dbm) {
        return None;
    }

    let m1 = m >> 7;
    if m1 >= 32_400 {
        return None;
    }
    let lon_idx = m1 / 180;
    let lat_idx = m1 % 180;
    let lon_val = 179u32.checked_sub(lon_idx)?;
    let g0 = b'A' + (lon_val / 10) as u8;
    let g2 = b'0' + (lon_val % 10) as u8;
    let g1 = b'A' + (lat_idx / 10) as u8;
    let g3 = b'0' + (lat_idx % 10) as u8;
    if !(b'A'..=b'R').contains(&g0) || !(b'A'..=b'R').contains(&g1) {
        return None;
    }

    Some(WsprMsg {
        call,
        call_len: call_len as u8,
        grid: [g0, g1, g2, g3],
        dbm,
    })
}

pub fn interleave(conv: &[u8; N_SYMBOLS]) -> [u8; N_SYMBOLS] {
    let mut out = [0u8; N_SYMBOLS];
    let mut p = 0usize;
    for i in 0..256usize {
        let j = (i as u8).reverse_bits() as usize;
        if j < N_SYMBOLS {
            out[j] = conv[p];
            p += 1;
        }
    }
    out
}

pub fn deinterleave(interleaved: &[i8; N_SYMBOLS], out: &mut [i8; N_SYMBOLS]) {
    let mut p = 0usize;
    for i in 0..256usize {
        let j = (i as u8).reverse_bits() as usize;
        if j < N_SYMBOLS {
            out[p] = interleaved[j];
            p += 1;
        }
    }
}

pub fn encode_tones(bits50: u64) -> [u8; N_SYMBOLS] {
    let conv = fano::conv_encode(bits50);
    let inter = interleave(&conv);
    let mut tones = [0u8; N_SYMBOLS];
    for i in 0..N_SYMBOLS {
        tones[i] = SYNC[i] + 2 * inter[i];
    }
    tones
}

pub fn encode_wspr(call: &[u8], grid: &[u8; 4], dbm: u8) -> Option<[u8; N_SYMBOLS]> {
    Some(encode_tones(pack_wspr(call, grid, dbm)?))
}

/// Synthesize continuous-phase WSPR-2 4-FSK mono `f32` audio (`162` symbols × `8192/12000 s` = `110.592 s`,
/// `1.46484375 Hz` tone spacing) with smooth `10 ms` raised-cosine start/end ramps.
pub fn synth_wspr_f32(tones: &[u8; N_SYMBOLS], audio_hz: f64, sample_rate: u32, gain: f32) -> Vec<f32> {
    let fs = sample_rate as f64;
    let sym_sec = 8192.0 / 12_000.0;
    let total = (N_SYMBOLS as f64 * sym_sec * fs).round() as usize;
    let nramp = ((0.010 * fs).round() as usize).max(1);
    let df = 12_000.0 / 8192.0; // exact 1.46484375 Hz
    let mut out = Vec::with_capacity(total);
    let mut phase = 0.0f64;

    for i in 0..total {
        let sym = (((i as f64) / fs) / sym_sec).floor() as usize;
        let tone = tones[sym.min(N_SYMBOLS - 1)] as f64;
        let f_inst = audio_hz + tone * df;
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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WsprDuty {
    Pct20,
    Pct33,
    Pct50,
    Pct100,
}

impl WsprDuty {
    pub fn label(self) -> &'static str {
        match self {
            Self::Pct20 => "20%",
            Self::Pct33 => "33%",
            Self::Pct50 => "50%",
            Self::Pct100 => "100%",
        }
    }

    pub fn gap(self) -> u8 {
        match self {
            Self::Pct20 => 4,
            Self::Pct33 => 2,
            Self::Pct50 => 1,
            Self::Pct100 => 0,
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s.trim().trim_end_matches('%') {
            "20" => Some(Self::Pct20),
            "33" => Some(Self::Pct33),
            "50" => Some(Self::Pct50),
            "100" => Some(Self::Pct100),
            _ => None,
        }
    }

    pub fn next(self) -> Self {
        match self {
            Self::Pct20 => Self::Pct33,
            Self::Pct33 => Self::Pct50,
            Self::Pct50 => Self::Pct100,
            Self::Pct100 => Self::Pct20,
        }
    }
}

#[derive(Clone, Debug)]
pub struct WsprSequencer {
    pub beacon_on: bool,
    pub duty: WsprDuty,
    pub tx_dbm: u8,
    pub tx_audio_hz: u16,
    pub slots_until_tx: u8,
    pub tx_count: u32,
}

impl Default for WsprSequencer {
    fn default() -> Self {
        Self {
            beacon_on: false,
            duty: WsprDuty::Pct50,
            tx_dbm: 27,
            tx_audio_hz: 1500,
            slots_until_tx: 0,
            tx_count: 0,
        }
    }
}

impl WsprSequencer {
    pub fn plan_tx(&mut self, my_call: &str, my_grid: &str) -> Option<([u8; N_SYMBOLS], String)> {
        if !self.beacon_on {
            return None;
        }
        if self.slots_until_tx > 0 {
            self.slots_until_tx -= 1;
            return None;
        }
        let my_base = my_call.split('/').next().unwrap_or(my_call).trim();
        let grid4: [u8; 4] = if my_grid.len() >= 4 {
            let b = my_grid.as_bytes();
            [b[0], b[1], b[2], b[3]]
        } else {
            return None;
        };
        let tones = encode_wspr(my_base.as_bytes(), &grid4, self.tx_dbm)?;
        self.slots_until_tx = self.duty.gap();
        self.tx_count = self.tx_count.saturating_add(1);
        let summary = format!("WSPR {my_base} {} {}dBm @ {}Hz", &my_grid[..4], self.tx_dbm, self.tx_audio_hz);
        Some((tones, summary))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn desktop_wspr_synth_and_rx_roundtrip() {
        let tones = encode_wspr(b"WP2Z", b"FN31", 27).unwrap();
        let tx = synth_wspr_f32(&tones, 1510.0, 24_000, 0.35);
        let mut buf = vec![0i16; 115 * 24_000];
        let lead = 24_000usize; // +1.0 s nominal start
        for (i, &s) in tx.iter().enumerate() {
            if lead + i < buf.len() {
                buf[lead + i] = (s * 24_000.0).clamp(-32767.0, 32767.0) as i16;
            }
        }
        let mut rx = Box::new(WsprReceiver::new());
        for ch in buf.chunks(960) {
            rx.push_24k(ch);
        }
        let mut out = [Decoded::EMPTY; MAX_DECODED];
        let n = rx.finish_slot(&mut out);
        assert_eq!(n, 1, "expected 1 WSPR-2 decode from synth_wspr_f32");
        assert_eq!(out[0].msg.call_bytes(), b"WP2Z");
        assert_eq!(&out[0].msg.grid, b"FN31");
        assert_eq!(out[0].msg.dbm, 27);
    }
}
