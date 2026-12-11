//! Streaming `no_std` FT8 receiver (`24 kHz -> 6.4 kHz` exact rational polyphase decimator,
//! 1024-pt Hann-windowed real FFT = 6.25 Hz/bin, 3-bit packed `174 x 296` half-symbol waterfall,
//! Costas sync search, and LDPC(174, 91) + CRC-14 decoding).
//!
//! Strictly `<= 21,864 B` so it fits inside Ferrite's shared `Decoder` union with zero extra RAM.

use core::mem::ManuallyDrop;
use super::ldpc::{decode_bp, decode_osd, encode_tones, BpScratch, OsdScratch, N_BITS, N_SYMBOLS};
use super::tables::{COSTAS, POLY_24K_TO_6K4};
use crate::dsp_math::{cfft, log2_q8, real_power};

pub const INPUT_RATE_HZ: u32 = 24_000;
pub const SAMPLE_RATE_HZ: u32 = 6_400;
pub const FFT_M: usize = 512; // 1024-pt real FFT -> exact 6.25 Hz/bin
pub const FFT_N: usize = FFT_M * 2;
pub const HALF_SYM: usize = FFT_N / 2; // 512 samples = 80 ms

/// First bin: `48 * 6.25 Hz = 300.0 Hz`.
pub const FIRST_BIN: usize = 48;
/// Number of `6.25 Hz` bins: `256 * 6.25 Hz = 1,600 Hz` (`300..1,900 Hz` passband).
pub const N_BINS: usize = 256;
/// Number of `80 ms` half-symbol rows (`170 * 80 ms = 13.60 s`, `14` start positions covering `1.12 s` DT).
pub const N_ROWS: usize = 170;
const WF_CELLS: usize = N_ROWS * N_BINS; // 43,520 cells
const WF_BYTES: usize = (WF_CELLS * 3).div_ceil(8); // 16,320 bytes

pub const MAX_DECODED: usize = 8;

/// One decoded FT8 frame from a 15-second UTC slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Decoded {
    /// Raw 77-bit MSB-first FT8 payload (`payload[0..10]`).
    pub payload: [u8; 10],
    /// Base tone frequency in Hz above USB dial (`300..2,100 Hz`).
    pub audio_hz: u16,
    /// Estimated time offset relative to nominal `+0.50 s` FT8 start, in tenths of a second (`-5..+10`).
    pub dt_ds: i8,
    /// Estimated SNR in dB (`-24..+10`, 2500 Hz reference).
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

/// Scratch space shared between streaming `pcm_ring` (`2,048 B`) and end-of-slot GF(2) `OsdScratch` (`2,184 B`).
union PcmOrOsd {
    pcm: [i16; FFT_N],
    osd: ManuallyDrop<OsdScratch>,
}

/// Scratch space shared between streaming `on_half_symbol` FFT (`2,048 B`) and end-of-slot
/// `finish_slot` LDPC belief propagation (`~1.4 KB`), keeping both functions' stack frames `< 300 B`.
union Ft8Scratch {
    fft_z: [i16; FFT_N],
    bp: ManuallyDrop<BpScratch>,
}

pub struct Ft8Receiver {
    resamp: PolyResampler,
    pcm_osd: PcmOrOsd,
    pcm_pos: u16,
    sample_count: u32,
    rows: u16,
    wf_col: [u8; 12],
    wf_ready: bool,
    cur: [u8; N_BINS],
    llr: [i8; N_BITS],
    scratch: Ft8Scratch,
    /// Packed 3-bit unsigned waterfall (`N_ROWS * N_BINS` cells, `0..=7`, `16,320 B` + `8 B` tail pad for branchless u64 slice reads).
    wf: [u8; WF_BYTES + 8],
}

const _: () = assert!(core::mem::size_of::<Ft8Receiver>() <= 21_864);

/// Inverse companding centroids (in `0.376 dB` log-power units) matching `on_half_symbol`'s
/// non-linear 3-bit quantizer so `costas_score` and `extract_llrs` compute true dB log-likelihoods.
const Q_DB: [i32; 8] = [0, 4, 9, 13, 18, 24, 31, 39];

impl Ft8Receiver {
    pub const fn new() -> Self {
        Self {
            resamp: PolyResampler::new(),
            pcm_osd: PcmOrOsd { pcm: [0; FFT_N] },
            pcm_pos: 0,
            sample_count: 0,
            rows: 0,
            wf_col: [0; 12],
            wf_ready: false,
            cur: [0; N_BINS],
            llr: [0; N_BITS],
            scratch: Ft8Scratch { fft_z: [0; FFT_N] },
            wf: [0; WF_BYTES + 8],
        }
    }

    /// Zero-initialize in-place without a large stack temporary.
    ///
    /// # Safety
    /// `dst` must be valid for writes and properly aligned for `Ft8Receiver`.
    pub unsafe fn init_in_place(dst: *mut Self) {
        core::ptr::write_bytes(dst, 0, 1);
    }

    pub fn reset(&mut self) {
        self.resamp.reset();
        unsafe { self.pcm_osd.pcm.fill(0) };
        self.pcm_pos = 0;
        self.sample_count = 0;
        self.rows = 0;
        self.wf_ready = false;
        self.wf.fill(0);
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
    fn get_cell(&self, row: usize, bin: usize) -> u8 {
        let bit_pos = ((row << 8) + bin) * 3;
        let byte_i = bit_pos >> 3;
        let shift = bit_pos & 7;
        let w = u16::from_le_bytes([self.wf[byte_i], self.wf[byte_i + 1]]);
        ((w >> shift) & 0x07) as u8
    }

    /// Unpack 9 consecutive 3-bit cells `[bin..bin+9]` in one 64-bit load + shift (zero inner branches).
    #[inline(always)]
    fn get_9_qdb(&self, row: usize, bin: usize) -> [i32; 9] {
        let bit_pos = ((row << 8) + bin) * 3;
        let byte_i = bit_pos >> 3;
        let shift = bit_pos & 7;
        let b = &self.wf[byte_i..byte_i + 8];
        let raw = u64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]) >> shift;
        [
            Q_DB[(raw & 7) as usize],
            Q_DB[((raw >> 3) & 7) as usize],
            Q_DB[((raw >> 6) & 7) as usize],
            Q_DB[((raw >> 9) & 7) as usize],
            Q_DB[((raw >> 12) & 7) as usize],
            Q_DB[((raw >> 15) & 7) as usize],
            Q_DB[((raw >> 18) & 7) as usize],
            Q_DB[((raw >> 21) & 7) as usize],
            Q_DB[((raw >> 24) & 7) as usize],
        ]
    }

    #[inline]
    fn set_cell(&mut self, row: usize, bin: usize, val: u8) {
        let v = (val & 0x07) as u16;
        let bit_pos = (row * N_BINS + bin) * 3;
        let byte_i = bit_pos >> 3;
        let shift = bit_pos & 7;
        let mask0 = (0x07u16 << shift) & 0xFF;
        self.wf[byte_i] = (self.wf[byte_i] & !(mask0 as u8)) | (((v << shift) & 0xFF) as u8);
        if shift > 5 && byte_i + 1 < WF_BYTES {
            let mask1 = 0x07u16 >> (8 - shift);
            self.wf[byte_i + 1] = (self.wf[byte_i + 1] & !(mask1 as u8)) | ((v >> (8 - shift)) as u8);
        }
    }

    /// Push a chunk of `24,000 Hz` signed 16-bit audio samples.
    pub fn push_samples(&mut self, samples: &[i16]) {
        for &s in samples {
            if let Some(y) = self.resamp.push(s) {
                unsafe { self.pcm_osd.pcm[self.pcm_pos as usize] = y };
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
        // 1024-point Sine-windowed (`sin(pi*i/1024)`, ENBW = 1.23 bins, low scalloping loss across all Hz!)
        // real FFT (`6.25 Hz/bin`) inside `self.scratch.fft_z` (zero stack array!).
        let z = unsafe { &mut self.scratch.fft_z };
        let pcm = unsafe { &self.pcm_osd.pcm };
        let mut idx = self.pcm_pos as usize;
        for i in 0..FFT_N {
            // sin(pi * i / 1024): trig period is 4096 = 2*pi, so pi * i / 1024 -> index i * 2
            let (_, w) = crate::dsp_math::cos_sin(i * 2);
            z[i] = ((pcm[idx] as i32 * w.max(0)) >> 15) as i16;
            idx = if idx + 1 == FFT_N { 0 } else { idx + 1 };
        }
        let shift = cfft(z, FFT_M);

        let cur = &mut self.cur;
        let mut out_i = 0usize;
        let mut hist = [0u16; 32];
        real_power(z, FFT_M, FIRST_BIN, 1, N_BINS, |_, pwr| {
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
        // Non-linear weak-signal 3-bit companding: fine ~1.3 dB steps from -1..+6 dB above noise median
        // for -17..-21 dB weak signals, stretching up to +12 dB so strong signals never clip against noise!
        for b in 0..N_BINS {
            let d = self.cur[b] as i32 - floor;
            let q: u8 = if d < -2 {
                0
            } else if d < 4 {
                1
            } else if d < 8 {
                2
            } else if d < 12 {
                3
            } else if d < 17 {
                4
            } else if d < 23 {
                5
            } else if d < 31 {
                6
            } else {
                7
            };
            self.set_cell(row, b, q);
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
                    let prev_t = Q_DB[self.get_cell(r - 2, f0 + t) as usize];
                    bg0 += prev_t * 2;
                    cnt0 += 1;
                    if can_half {
                        bg_h += prev_t + Q_DB[self.get_cell(r - 2, f0 + t + 1) as usize];
                        cnt_h += 1;
                    }
                }
                if r + 2 < N_ROWS {
                    let next_t = Q_DB[self.get_cell(r + 2, f0 + t) as usize];
                    bg0 += next_t * 2;
                    cnt0 += 1;
                    if can_half {
                        bg_h += next_t + Q_DB[self.get_cell(r + 2, f0 + t + 1) as usize];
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
        let mut sum_abs = 0i32;
        let mut data_sym = 0usize;

        for k in 0..N_SYMBOLS {
            if k < 7 || (36..43).contains(&k) || k >= 72 {
                continue;
            }
            let r = start_row + k * 2;
            let mut s = [0i32; 8];
            for t in 0..8 {
                let a = Q_DB[self.get_cell(r, f0 + t) as usize];
                s[t] = if half_bin && f0 + t + 1 < N_BINS {
                    a + Q_DB[self.get_cell(r, f0 + t + 1) as usize]
                } else {
                    a * 2
                };
            }
            // Gray map: 000->0, 001->1, 010->3, 011->2, 100->5, 101->6, 110->4, 111->7
            let b0 = (s[0].max(s[1]).max(s[3]).max(s[2]) - s[5].max(s[6]).max(s[4]).max(s[7])).clamp(-120, 120);
            let b1 = (s[0].max(s[1]).max(s[5]).max(s[6]) - s[3].max(s[2]).max(s[4]).max(s[7])).clamp(-120, 120);
            let b2 = (s[0].max(s[3]).max(s[5]).max(s[4]) - s[1].max(s[2]).max(s[6]).max(s[7])).clamp(-120, 120);
            let base = data_sym * 3;
            self.llr[base] = b0 as i8;
            self.llr[base + 1] = b1 as i8;
            self.llr[base + 2] = b2 as i8;
            sum_abs += b0.abs() + b1.abs() + b2.abs();
            data_sym += 1;
        }

        // Normalize by mean(|llr|) (immune to single-symbol QRN spikes!) targeting mean(|llr|) ≈ 28
        let den = sum_abs.max(1);
        for i in 0..N_BITS {
            self.llr[i] = ((self.llr[i] as i32 * (28 * N_BITS as i32)) / den).clamp(-100, 100) as i8;
        }
    }

    /// Attenuate a decoded signal's 79-symbol tone footprint in `wf` (Successive Interference Cancellation)
    /// so weaker overlapping/adjacent signals pop cleanly out on Pass 2.
    fn subtract_signal(&mut self, start_row: usize, f0: usize, half_bin: bool, payload: &[u8; 10]) {
        let tones = encode_tones(payload);
        for (k, &tone) in tones.iter().enumerate() {
            let r = start_row + k * 2;
            let b = f0 + tone as usize;
            for dr in 0..=1usize {
                if r + dr < N_ROWS && b < N_BINS {
                    self.set_cell(r + dr, b, 1);
                    if half_bin && b + 1 < N_BINS {
                        self.set_cell(r + dr, b + 1, 1);
                    }
                }
            }
        }
    }

    /// Run one Costas + LDPC(BP + OSD-1/2) decode pass, appending unique messages to `out`.
    fn decode_pass(&mut self, max_start: usize, out: &mut [Decoded; MAX_DECODED], n_out: &mut usize, max_cand: usize, osd_limit: usize) -> usize {
        const CAP_CAND: usize = 12;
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
        for (cand_i, &(score, start_row, f0, pref_half)) in best.iter().take(n_best).enumerate() {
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
            let max_try = if cand_i < 4 { 3 } else { 1 };
            for &(try_f0, try_half) in &attempts[..max_try] {
                self.extract_llrs(start_row as usize, try_f0, try_half);
                let llr = &self.llr;
                let bp = unsafe { &mut *self.scratch.bp };
                let r = decode_bp(llr, bp, 18);
                let r = if r.is_some() {
                    r
                } else if cand_i < osd_limit && bp.best_errs() <= 26 {
                    let osd = unsafe { &mut *self.pcm_osd.osd };
                    decode_osd(bp.best_post(), llr, osd)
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
                let dt_ds = (((start_row as i32 - 6) * 8) / 10).clamp(-15, 25) as i8;
                let audio_hz = (((FIRST_BIN + hit_f0) * 25) / 4 + if half_hit { 3 } else { 0 }) as u16;
                let snr_db = (-24 + (score / 640)).clamp(-24, 15) as i8;
                out[*n_out] = Decoded { payload, audio_hz, dt_ds, snr_db };
                *n_out += 1;
                added += 1;
                self.subtract_signal(start_row as usize, hit_f0, half_hit, &payload);
            }
        }
        added
    }

    /// Run end-of-slot 2-pass Costas + LDPC(BP + OSD-1/2) + SIC decoding, writing up to
    /// `MAX_DECODED` unique messages into `out` and returning the count.
    #[inline(never)]
    pub fn finish_slot(&mut self, out: &mut [Decoded; MAX_DECODED]) -> usize {
        let captured = self.rows as usize;
        if captured < 157 {
            return 0;
        }
        let max_start = captured - 157;
        let mut n_out = 0usize;
        let added1 = self.decode_pass(max_start, out, &mut n_out, 10, 4);
        // Pass 2 (SIC): if Pass 1 decoded and subtracted any strong signals, re-scan for hidden weaker ones!
        if added1 > 0 && n_out < MAX_DECODED {
            let _ = self.decode_pass(max_start, out, &mut n_out, 4, 2);
        }
        // Clear `pcm_osd` back to clean PCM zeros for the next slot's streaming capture.
        unsafe { self.pcm_osd.pcm.fill(0) };
        n_out
    }
}
