//! Streaming desktop FT8 receiver (`24 kHz -> 6.4 kHz` exact rational polyphase decimator,
//! 1024-pt Sine-windowed real FFT = 6.25 Hz/bin, full 8-bit linear-dB `186 x 448` half-symbol
//! waterfall covering `200..3,000 Hz` and `14.88 s`, Costas sync search, LDPC(174, 91) BP +
//! OSD-1/2 + CRC-14 decoding, and multi-pass SIC).

use super::ldpc::{decode_bp, decode_osd, encode_tones, BpScratch, OsdScratch, N_BITS, N_SYMBOLS};
use super::tables::{COSTAS, POLY_24K_TO_6K4};
use crate::dsp_math::{cfft, log2_q8, real_power};

pub const INPUT_RATE_HZ: u32 = 24_000;
pub const SAMPLE_RATE_HZ: u32 = 6_400;
pub const FFT_M: usize = 512; // 1024-pt real FFT -> exact 6.25 Hz/bin
pub const FFT_N: usize = FFT_M * 2;
pub const HALF_SYM: usize = FFT_N / 2; // 512 samples = 80 ms

/// First bin: `32 * 6.25 Hz = 200.0 Hz`.
pub const FIRST_BIN: usize = 32;
/// Number of `6.25 Hz` bins: `448 * 6.25 Hz = 2,800 Hz` (`200..3,000 Hz` full SSB passband).
pub const N_BINS: usize = 448;
/// Number of `80 ms` half-symbol rows (`186 * 80 ms = 14.88 s`, `30` start positions covering `-0.48..+1.84 s` DT).
pub const N_ROWS: usize = 186;
const WF_CELLS: usize = N_ROWS * N_BINS; // 83,328 bytes (81 KB)
/// Waterfall cell baseline corresponding to the per-row passband median noise floor (`0.376 dB/LSB`, `+90 dB` headroom).
const WF_FLOOR: i32 = 16;

pub const MAX_DECODED: usize = 32;

/// One decoded FT8 frame from a 15-second UTC slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Decoded {
    /// Raw 77-bit MSB-first FT8 payload (`payload[0..10]`).
    pub payload: [u8; 10],
    /// Base tone frequency in Hz above USB dial (`200..2,950 Hz`).
    pub audio_hz: u16,
    /// Estimated time offset relative to nominal `+0.50 s` FT8 start, in tenths of a second (`-5..+20`).
    pub dt_ds: i8,
    /// Estimated SNR in dB (`-24..+25`, 2500 Hz reference).
    pub snr_db: i8,
}

impl Decoded {
    pub const EMPTY: Self = Self {
        payload: [0; 10],
        audio_hz: 0,
        dt_ds: 0,
        snr_db: -24,
    };
}

/// Exact `24,000 Hz -> 6,400 Hz` (`x4 / 15`) polyphase lowpass decimator.
struct PolyResampler {
    hist: [i16; 15],
    pos: u8,
    step: u8, // 0..15 input counter
}

impl PolyResampler {
    const fn new() -> Self {
        Self { hist: [0; 15], pos: 0, step: 0 }
    }

    fn reset(&mut self) {
        self.hist = [0; 15];
        self.pos = 0;
        self.step = 0;
    }

    #[inline]
    fn push(&mut self, s: i16) -> Option<i16> {
        self.hist[self.pos as usize] = s;
        let phase = match self.step {
            0 => Some(0usize),
            3 => Some(3usize),
            7 => Some(2usize),
            11 => Some(1usize),
            _ => None,
        };
        let out = phase.map(|ph| {
            let taps = &POLY_24K_TO_6K4[ph];
            let mut acc: i32 = 0;
            let mut idx = self.pos as usize;
            for &c in taps {
                acc += self.hist[idx] as i32 * c as i32;
                idx = if idx == 0 { 14 } else { idx - 1 };
            }
            ((acc + (1 << 14)) >> 15).clamp(i16::MIN as i32, i16::MAX as i32) as i16
        });
        self.pos = if self.pos == 14 { 0 } else { self.pos + 1 };
        self.step = if self.step == 14 { 0 } else { self.step + 1 };
        out
    }
}

pub struct Ft8Receiver {
    resamp: PolyResampler,
    pcm: [i16; FFT_N],
    pcm_pos: u16,
    sample_count: u32,
    rows: u16,
    wf_col: [u8; 12],
    wf_ready: bool,
    cur: [u8; N_BINS],
    llr: [i8; N_BITS],
    fft_z: [i16; FFT_N],
    bp: Box<BpScratch>,
    osd: Box<OsdScratch>,
    /// Uncompressed 8-bit linear-dB waterfall (`N_ROWS * N_BINS` cells, `0.376 dB/LSB`, median = `WF_FLOOR`).
    wf: Box<[u8]>,
}

impl Default for Ft8Receiver {
    fn default() -> Self {
        Self::new()
    }
}

impl Ft8Receiver {
    pub fn new() -> Self {
        Self {
            resamp: PolyResampler::new(),
            pcm: [0; FFT_N],
            pcm_pos: 0,
            sample_count: 0,
            rows: 0,
            wf_col: [0; 12],
            wf_ready: false,
            cur: [0; N_BINS],
            llr: [0; N_BITS],
            fft_z: [0; FFT_N],
            bp: Box::new(BpScratch::new()),
            osd: Box::new(OsdScratch::new()),
            wf: vec![WF_FLOOR as u8; WF_CELLS + 1].into_boxed_slice(),
        }
    }

    pub fn reset(&mut self) {
        self.resamp.reset();
        self.pcm.fill(0);
        self.pcm_pos = 0;
        self.sample_count = 0;
        self.rows = 0;
        self.wf_ready = false;
        self.wf.fill(WF_FLOOR as u8);
    }

    pub fn take_wf_col(&mut self) -> Option<[u8; 12]> {
        if self.wf_ready {
            self.wf_ready = false;
            Some(self.wf_col)
        } else {
            None
        }
    }

    pub fn rows_captured(&self) -> u16 {
        self.rows
    }

    #[inline(always)]
    fn get_cell(&self, row: usize, bin: usize) -> i32 {
        self.wf[row * N_BINS + bin] as i32
    }

    /// Read 9 consecutive linear-dB cells `[bin..bin+9]`.
    #[inline(always)]
    fn get_9_qdb(&self, row: usize, bin: usize) -> [i32; 9] {
        let base = row * N_BINS + bin;
        let s = &self.wf[base..base + 9];
        [
            s[0] as i32,
            s[1] as i32,
            s[2] as i32,
            s[3] as i32,
            s[4] as i32,
            s[5] as i32,
            s[6] as i32,
            s[7] as i32,
            s[8] as i32,
        ]
    }

    #[inline(always)]
    fn set_cell(&mut self, row: usize, bin: usize, val: u8) {
        self.wf[row * N_BINS + bin] = val;
    }

    /// Push a chunk of `24,000 Hz` signed 16-bit audio samples.
    pub fn push_samples(&mut self, samples: &[i16]) {
        for &s in samples {
            if let Some(y) = self.resamp.push(s) {
                self.pcm[self.pcm_pos as usize] = y;
                self.pcm_pos = if self.pcm_pos as usize + 1 == FFT_N {
                    0
                } else {
                    self.pcm_pos + 1
                };
                self.sample_count = self.sample_count.wrapping_add(1);
                if self.sample_count >= FFT_N as u32
                    && (self.sample_count - FFT_N as u32) % (HALF_SYM as u32) == 0
                {
                    let row = self.rows as usize;
                    if row < N_ROWS {
                        self.on_half_symbol(row);
                        self.rows += 1;
                    }
                }
            }
        }
    }

    #[inline(never)]
    fn on_half_symbol(&mut self, row: usize) {
        // 1024-point Sine-windowed (`sin(pi*i/1024)`, ENBW = 1.23 bins) real FFT (`6.25 Hz/bin`).
        let mut idx = self.pcm_pos as usize;
        for i in 0..FFT_N {
            // sin(pi * i / 1024): trig period is 4096 = 2*pi, so pi * i / 1024 -> index i * 2
            let (_, w) = crate::dsp_math::cos_sin(i * 2);
            self.fft_z[i] = ((self.pcm[idx] as i32 * w.max(0)) >> 15) as i16;
            idx = if idx + 1 == FFT_N { 0 } else { idx + 1 };
        }
        let shift = cfft(&mut self.fft_z, FFT_M);

        let cur = &mut self.cur;
        let mut out_i = 0usize;
        let mut hist = [0u16; 32];
        real_power(&self.fft_z, FFT_M, FIRST_BIN, 1, N_BINS, |_, pwr| {
            // `log2_q8(pwr) >> 5` gives ~0.376 dB/LSB (8 units = 3.01 dB)
            let lp = (log2_q8(pwr.max(1)) + ((2 * shift as i32 - 14) << 8)) >> 5;
            let v = lp.clamp(0, 255) as u8;
            cur[out_i] = v;
            hist[(v >> 3) as usize] += 1;
            out_i += 1;
        });

        // Estimate noise floor as 50th percentile (median) of passband bins
        let target_lo = N_BINS / 2;
        let mut seen = 0usize;
        let mut floor = 0i32;
        for (b, &cnt) in hist.iter().enumerate() {
            seen += cnt as usize;
            if seen >= target_lo {
                floor = (b * 8 + 4) as i32;
                break;
            }
        }
        // Store full 8-bit unclipped dB-above-median (`0.376 dB/LSB`, `+90 dB` headroom above median)
        // so +20 dB local signals never clip adjacent sidelobes into a flat mesa!
        let row_base = row * N_BINS;
        for b in 0..N_BINS {
            let d = self.cur[b] as i32 - floor + WF_FLOOR;
            self.wf[row_base + b] = d.clamp(0, 255) as u8;
        }

        // Emit a 24-bin panafall column every 3 half-symbols (~240 ms)
        if row % 3 == 0 {
            let mut col = [0u8; 12];
            for r in 0..24usize {
                let lo = r * N_BINS / 24;
                let hi = ((r + 1) * N_BINS / 24).max(lo + 1);
                let mut pk = 0u8;
                for &v in &self.cur[lo..hi] {
                    if v > pk {
                        pk = v;
                    }
                }
                let lvl = (((pk as i32 - floor + 2).max(0) * 15) / 48).clamp(0, 15) as u8;
                if (r & 1) == 0 {
                    col[r >> 1] = lvl;
                } else {
                    col[r >> 1] |= lvl << 4;
                }
            }
            self.wf_col = col;
            self.wf_ready = true;
        }
    }

    /// Costas 3x7 sync score at `(start_row, f0_bin)`, returning `(best_score, is_half_bin)`
    /// so signals sitting halfway between FFT bins (`+3.125 Hz`) are detected at full sensitivity.
    fn costas_score(&self, start_row: usize, f0: usize) -> (i32, bool) {
        let mut s0 = 0i32;
        let mut s_half = 0i32;
        let can_half = f0 + 8 < N_BINS;
        for &blk in &[0usize, 36, 72] {
            for (k, &tone) in COSTAS.iter().enumerate() {
                let r = start_row + (blk + k) * 2;
                if r >= N_ROWS {
                    return (i32::MIN, false);
                }
                let t = tone as usize;
                let c = self.get_9_qdb(r, f0);
                let sum8 = c[0] + c[1] + c[2] + c[3] + c[4] + c[5] + c[6] + c[7];

                // On-bin score: contrast `2*c[t]` against the 7 other tones + ±1 symbol in time
                let sig0 = c[t] * 2;
                let mut bg0 = (sum8 - c[t]) * 2;
                let mut cnt0 = 7i32;
                let mut bg_h = 0i32;
                let mut cnt_h = 0i32;

                if r >= 2 {
                    let prev_t = self.get_cell(r - 2, f0 + t);
                    bg0 += prev_t * 2;
                    cnt0 += 1;
                    if can_half {
                        bg_h += prev_t + self.get_cell(r - 2, f0 + t + 1);
                        cnt_h += 1;
                    }
                }
                if r + 2 < N_ROWS {
                    let next_t = self.get_cell(r + 2, f0 + t);
                    bg0 += next_t * 2;
                    cnt0 += 1;
                    if can_half {
                        bg_h += next_t + self.get_cell(r + 2, f0 + t + 1);
                        cnt_h += 1;
                    }
                }
                s0 += sig0 * cnt0 - bg0;

                // Half-bin (`+3.125 Hz`) score: O(1) algebraic sum of non-adjacent straddled pairs `c[dt]+c[dt+1]`
                if can_half {
                    let sig_h = c[t] + c[t + 1];
                    let all_pairs = 2 * sum8 - c[0] + c[8];
                    let (excl, n_excl) = if t == 0 {
                        (c[0] + 2 * c[1] + c[2], 2)
                    } else if t == 7 {
                        (c[6] + 2 * c[7] + c[8], 2)
                    } else {
                        (c[t - 1] + 2 * sig_h + c[t + 2], 3)
                    };
                    bg_h += all_pairs - excl;
                    cnt_h += 8 - n_excl;
                    s_half += sig_h * cnt_h - bg_h;
                }
            }
        }
        // Normalize half-bin (`cnt_h` ≈ 7 vs `cnt0` ≈ 9 -> `*9/8` mild boost so on-bin peaks stay accurate)
        let s_half_norm = (s_half * 9) >> 3;
        if can_half && s_half_norm > s0 {
            (s_half_norm, true)
        } else {
            (s0, false)
        }
    }

    /// Extract MAD-normalized 174-bit soft LLRs (`positive => bit 0`, `negative => bit 1`) into `self.llr`
    /// for candidate `(start_row, f0)` with optional `+0.5` bin (`+3.125 Hz`) interpolation.
    fn extract_llrs(&mut self, start_row: usize, f0: usize, half_bin: bool) {
        let mut raw = [0i32; N_BITS];
        let mut sum_abs = 0i32;
        let mut data_sym = 0usize;

        for k in 0..N_SYMBOLS {
            if k < 7 || (36..43).contains(&k) || k >= 72 {
                continue;
            }
            let r = start_row + k * 2;
            let mut s = [0i32; 8];
            for t in 0..8 {
                let a = self.get_cell(r, f0 + t);
                s[t] = if half_bin && f0 + t + 1 < N_BINS {
                    a + self.get_cell(r, f0 + t + 1)
                } else {
                    a * 2
                };
            }
            // Gray map: 000->0, 001->1, 010->3, 011->2, 100->5, 101->6, 110->4, 111->7
            let b0 = s[0].max(s[1]).max(s[3]).max(s[2]) - s[5].max(s[6]).max(s[4]).max(s[7]);
            let b1 = s[0].max(s[1]).max(s[5]).max(s[6]) - s[3].max(s[2]).max(s[4]).max(s[7]);
            let b2 = s[0].max(s[3]).max(s[5]).max(s[4]) - s[1].max(s[2]).max(s[6]).max(s[7]);
            let base = data_sym * 3;
            raw[base] = b0;
            raw[base + 1] = b1;
            raw[base + 2] = b2;
            sum_abs += b0.abs() + b1.abs() + b2.abs();
            data_sym += 1;
        }

        // Normalize by mean(|llr|) (immune to single-symbol QRN spikes!) targeting mean(|llr|) ≈ 28
        let den = sum_abs.max(1);
        for i in 0..N_BITS {
            self.llr[i] = ((raw[i] * (28 * N_BITS as i32)) / den).clamp(-100, 100) as i8;
        }
    }

    /// Estimate 2500 Hz reference SNR (dB) directly from the 79 decoded tone bins vs passband noise floor.
    fn estimate_snr_db(&self, start_row: usize, f0: usize, half_bin: bool, tones: &[u8; N_SYMBOLS]) -> i8 {
        let mut sum_above = 0i32;
        for (k, &tone) in tones.iter().enumerate() {
            let r = start_row + k * 2;
            let b = f0 + tone as usize;
            let sig = if half_bin && b + 1 < N_BINS {
                // Half-bin tone splits energy ~-1.1 dB across two adjacent bins; add +3 units (~1.1 dB)
                self.get_cell(r, b).max(self.get_cell(r, b + 1)) + 3
            } else {
                self.get_cell(r, b)
            };
            sum_above += (sig - WF_FLOOR).max(0);
        }
        // `sum_above / 79` is mean dB-above-median in `0.376287 dB` units; convert Sine-window
        // 7.69 Hz ENBW to 2500 Hz reference bandwidth (-25.1 dB) minus median-vs-mean (-1.6 dB) ≈ -26.7 dB.
        let mean_bin_db = (sum_above as f32 / N_SYMBOLS as f32) * 0.376_287;
        (mean_bin_db - 26.7).round().clamp(-24.0, 25.0) as i8
    }

    /// Attenuate a decoded signal's 79-symbol tone footprint in `wf` (Successive Interference Cancellation)
    /// so weaker overlapping/adjacent signals pop cleanly out on subsequent passes.
    fn subtract_signal(&mut self, start_row: usize, f0: usize, half_bin: bool, tones: &[u8; N_SYMBOLS]) {
        for (k, &tone) in tones.iter().enumerate() {
            let r = start_row + k * 2;
            let b = f0 + tone as usize;
            for dr in 0..=1usize {
                if r + dr < N_ROWS && b < N_BINS {
                    self.set_cell(r + dr, b, WF_FLOOR as u8);
                    if half_bin && b + 1 < N_BINS {
                        self.set_cell(r + dr, b + 1, WF_FLOOR as u8);
                    }
                    // Also damp immediate ±1 sidelobes of very strong signals so adjacent weak DX pops out
                    if b > 0 && self.get_cell(r + dr, b - 1) > WF_FLOOR + 8 {
                        self.set_cell(r + dr, b - 1, (WF_FLOOR + 4) as u8);
                    }
                    let right = b + if half_bin { 2 } else { 1 };
                    if right < N_BINS && self.get_cell(r + dr, right) > WF_FLOOR + 8 {
                        self.set_cell(r + dr, right, (WF_FLOOR + 4) as u8);
                    }
                }
            }
        }
    }

    /// Run one Costas + LDPC(BP + OSD-1/2) decode pass, appending unique messages to `out`.
    fn decode_pass(&mut self, max_start: usize, out: &mut [Decoded; MAX_DECODED], n_out: &mut usize, max_cand: usize, osd_limit: usize) -> usize {
        const CAP_CAND: usize = 48;
        let max_cand = max_cand.min(CAP_CAND);
        let mut best: [(i32, u8, u16, bool); CAP_CAND] = [(i32::MIN, 0, 0, false); CAP_CAND];
        let mut n_best = 0usize;

        for start_row in 0..=max_start {
            for f0 in 0..=(N_BINS - 8) {
                let (score, is_half) = self.costas_score(start_row, f0);
                if score <= 0 || (n_best == max_cand && score <= best[max_cand - 1].0) {
                    continue;
                }
                let mut dup = None;
                for (i, item) in best.iter().enumerate().take(n_best) {
                    if item.1.abs_diff(start_row as u8) <= 2 && item.2.abs_diff(f0 as u16) <= 2 {
                        dup = Some(i);
                        break;
                    }
                }
                if let Some(di) = dup {
                    if score > best[di].0 {
                        best[di] = (score, start_row as u8, f0 as u16, is_half);
                    } else {
                        continue;
                    }
                } else if n_best < max_cand {
                    best[n_best] = (score, start_row as u8, f0 as u16, is_half);
                    n_best += 1;
                } else {
                    best[max_cand - 1] = (score, start_row as u8, f0 as u16, is_half);
                }
                for i in 1..n_best {
                    let mut j = i;
                    while j > 0 && best[j].0 > best[j - 1].0 {
                        best.swap(j, j - 1);
                        j -= 1;
                    }
                }
            }
        }

        let mut added = 0usize;
        for (cand_i, &(_score, start_row, f0, pref_half)) in best.iter().take(n_best).enumerate() {
            if *n_out >= MAX_DECODED {
                break;
            }
            let mut decoded_a91 = None;
            let mut hit_f0 = f0 as usize;
            let mut half_hit = pref_half;
            // Try preferred (f0, pref_half) first, then both ±0.5-bin neighbors if needed!
            let attempts: [(usize, bool); 3] = if pref_half {
                [(f0 as usize, true), (f0 as usize, false), ((f0 as usize + 1).min(N_BINS - 8), false)]
            } else {
                [(f0 as usize, false), (f0 as usize, true), ((f0 as usize).saturating_sub(1), true)]
            };
            let max_try = if cand_i < 16 { 3 } else { 1 };
            for &(try_f0, try_half) in &attempts[..max_try] {
                self.extract_llrs(start_row as usize, try_f0, try_half);
                let llr = &self.llr;
                let r = decode_bp(llr, &mut self.bp, 18);
                let r = if r.is_some() {
                    r
                } else if cand_i < osd_limit && self.bp.best_errs() <= 26 {
                    decode_osd(self.bp.best_post(), llr, &mut self.osd)
                } else {
                    None
                };
                if let Some(a91) = r {
                    decoded_a91 = Some(a91);
                    hit_f0 = try_f0;
                    half_hit = try_half;
                    break;
                }
            }
            if let Some(a91) = decoded_a91 {
                let mut payload = [0u8; 10];
                payload.copy_from_slice(&a91[..10]);
                payload[9] &= 0xF8;
                if out[..*n_out].iter().any(|d| d.payload == payload) {
                    continue;
                }
                let tones = encode_tones(&payload);
                let dt_ds = (((start_row as i32 - 6) * 8) / 10).clamp(-15, 25) as i8;
                let audio_hz = (((FIRST_BIN + hit_f0) * 25) / 4 + if half_hit { 3 } else { 0 }) as u16;
                let snr_db = self.estimate_snr_db(start_row as usize, hit_f0, half_hit, &tones);
                out[*n_out] = Decoded { payload, audio_hz, dt_ds, snr_db };
                *n_out += 1;
                added += 1;
                self.subtract_signal(start_row as usize, hit_f0, half_hit, &tones);
            }
        }
        added
    }

    /// Run end-of-slot multi-pass Costas + LDPC(BP + OSD-1/2) + SIC decoding, writing up to
    /// `MAX_DECODED` unique messages into `out` and returning the count.
    #[inline(never)]
    pub fn finish_slot(&mut self, out: &mut [Decoded; MAX_DECODED]) -> usize {
        let captured = self.rows as usize;
        if captured < 157 {
            return 0;
        }
        let max_start = captured - 157;
        let mut n_out = 0usize;
        let added1 = self.decode_pass(max_start, out, &mut n_out, 40, 16);
        // Pass 2 (SIC): if Pass 1 decoded and subtracted any strong signals, re-scan for hidden weaker ones!
        if added1 > 0 && n_out < MAX_DECODED {
            let added2 = self.decode_pass(max_start, out, &mut n_out, 24, 10);
            if added2 > 0 && n_out < MAX_DECODED {
                let _ = self.decode_pass(max_start, out, &mut n_out, 12, 6);
            }
        }
        n_out
    }
}
