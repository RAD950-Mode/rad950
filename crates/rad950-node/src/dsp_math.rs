//! Clean-room MIT radix-2 FFT, trig, and Q8 log2 helpers for desktop FT8/WSPR-2 DSP.

use std::f64::consts::{PI, TAU};

/// Fixed-point Q15 `(cos(2*pi*idx/4096), sin(2*pi*idx/4096))`.
#[inline]
pub fn cos_sin(idx: usize) -> (i32, i32) {
    let ang = TAU * ((idx & 4095) as f64) / 4096.0;
    let c = (ang.cos() * 32767.0).round().clamp(-32767.0, 32767.0) as i32;
    let s = (ang.sin() * 32767.0).round().clamp(-32767.0, 32767.0) as i32;
    (c, s)
}

/// Fixed-point Q8 `log2(x)` (`256 * log2(x)`).
#[inline]
pub fn log2_q8(x: u64) -> i32 {
    if x == 0 {
        return 0;
    }
    ((x as f64).log2() * 256.0).round() as i32
}

/// In-place radix-2 Cooley-Tukey complex FFT on interleaved `[re, im]` `i16` pairs.
/// Returns the right-shift exponent `shift` applied to keep values within `i16` range.
pub fn cfft(z: &mut [i16], n: usize) -> u8 {
    debug_assert!(n.is_power_of_two() && z.len() >= 2 * n);
    let mut re = vec![0.0f64; n];
    let mut im = vec![0.0f64; n];
    for i in 0..n {
        re[i] = z[2 * i] as f64;
        im[i] = z[2 * i + 1] as f64;
    }
    // Bit-reversal permutation
    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while (j & bit) != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    // Decimation-in-time butterflies
    let mut len = 2usize;
    while len <= n {
        let half = len >> 1;
        let ang = -TAU / (len as f64);
        let wlen_r = ang.cos();
        let wlen_i = ang.sin();
        let mut i = 0usize;
        while i < n {
            let (mut wr, mut wi) = (1.0f64, 0.0f64);
            for k in 0..half {
                let u_r = re[i + k];
                let u_i = im[i + k];
                let v_r = re[i + k + half] * wr - im[i + k + half] * wi;
                let v_i = re[i + k + half] * wi + im[i + k + half] * wr;
                re[i + k] = u_r + v_r;
                im[i + k] = u_i + v_i;
                re[i + k + half] = u_r - v_r;
                im[i + k + half] = u_i - v_i;
                let nwr = wr * wlen_r - wi * wlen_i;
                wi = wr * wlen_i + wi * wlen_r;
                wr = nwr;
            }
            i += len;
        }
        len <<= 1;
    }
    // Normalize into i16 with exact power-of-two shift so `log2_q8(pwr) + ((2*shift - ...) << 8)` is exact
    let mut peak = 0.0f64;
    for i in 0..n {
        peak = peak.max(re[i].abs()).max(im[i].abs());
    }
    let mut shift = 0u8;
    let mut scale = 1.0f64;
    while peak / scale > 30000.0 && shift < 16 {
        shift += 1;
        scale *= 2.0;
    }
    let inv = 1.0 / scale;
    for i in 0..n {
        z[2 * i] = (re[i] * inv).round().clamp(-32767.0, 32767.0) as i16;
        z[2 * i + 1] = (im[i] * inv).round().clamp(-32767.0, 32767.0) as i16;
    }
    shift
}

/// Real FFT on `n` real `i16` samples (`n` power of two), writing packed `[re0, re_{n/2}, re1, im1, ...]`
/// matching standard real-FFT layout (`z[2*k] = re[k], z[2*k+1] = im[k]` for `1 <= k < n/2`).
pub fn rfft(z: &mut [i16], n: usize) -> u8 {
    debug_assert!(n.is_power_of_two() && z.len() >= n);
    let mut c = vec![0i16; 2 * n];
    for i in 0..n {
        c[2 * i] = z[i];
    }
    let shift = cfft(&mut c, n);
    // Pack DC + Nyquist in [0, 1], then bins 1..n/2 in [2*k, 2*k+1]
    z[0] = c[0];
    z[1] = c[n]; // re[n/2]
    for k in 1..(n / 2) {
        z[2 * k] = c[2 * k];
        z[2 * k + 1] = c[2 * k + 1];
    }
    // Note: in half-size complex-pack rfft, shift is relative to n/2 or n; cfft scaled full n
    let _ = PI;
    shift
}

/// Unpack real-input power spectrum `|X[k]|^2` from a half-size `m`-point complex FFT
/// `z[0..2*m]` of `2*m` real samples (`z[2*i] = x[2*i]`, `z[2*i+1] = x[2*i+1]`).
pub fn real_power(
    z: &[i16],
    m: usize,
    first: usize,
    stride: usize,
    count: usize,
    mut f: impl FnMut(usize, u64),
) {
    let n = 2 * m;
    for idx in 0..count {
        let k = first + idx * stride;
        let (re, im) = if k == 0 {
            (z[0] as f64 + z[1] as f64, 0.0)
        } else if k == m {
            (z[0] as f64 - z[1] as f64, 0.0)
        } else {
            let zr = z[2 * k] as f64;
            let zi = z[2 * k + 1] as f64;
            let mk = m - k;
            let mr = z[2 * mk] as f64;
            let mi = z[2 * mk + 1] as f64;
            let er = 0.5 * (zr + mr);
            let ei = 0.5 * (zi - mi);
            let or = 0.5 * (zi + mi);
            let oi = -0.5 * (zr - mr);
            let ang = -TAU * (k as f64) / (n as f64);
            let wr = ang.cos();
            let wi = ang.sin();
            (er + or * wr - oi * wi, ei + or * wi + oi * wr)
        };
        let pwr = (re * re + im * im).round().max(0.0) as u64;
        f(k, pwr);
    }
}
