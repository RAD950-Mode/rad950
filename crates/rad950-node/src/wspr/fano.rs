//! Clean-room `no_std` Fano sequential decoder for the WSPR-2 rate-1/2, K=32 convolutional code
//! (`G0 = 0xF2D05351`, `G1 = 0xE4613C47`, 50 message bits + 31 zero tail bits -> 162 coded bits).
//!
//! Fixed-size `FanoScratch` (`1,312 B`), zero heap, zero recursion, safe on Cortex-M4F.

pub const G0: u32 = 0xF2D0_5351;
pub const G1: u32 = 0xE461_3C47;
pub const N_MSG_BITS: usize = 50;
pub const N_TAIL_BITS: usize = 31;
pub const N_TOTAL_BITS: usize = N_MSG_BITS + N_TAIL_BITS; // 81
pub const N_SYMBOLS: usize = N_TOTAL_BITS * 2; // 162

#[derive(Clone, Copy)]
struct FanoNode {
    encstate: u32,
    gamma: i32,
    tm: [i16; 2],
    best_bit: u8,
    branch: u8,
}

impl FanoNode {
    const EMPTY: Self = Self {
        encstate: 0,
        gamma: 0,
        tm: [0; 2],
        best_bit: 0,
        branch: 0,
    };
}

/// Reusable scratchpad (`1,312 B`), shared in a union with `WsprReceiver`'s complex IQ buffer.
pub struct FanoScratch {
    nodes: [FanoNode; N_TOTAL_BITS + 1],
}

impl FanoScratch {
    pub const fn new() -> Self {
        Self { nodes: [FanoNode::EMPTY; N_TOTAL_BITS + 1] }
    }
}

#[inline(always)]
fn parity(x: u32) -> u8 {
    (x.count_ones() & 1) as u8
}

#[inline(always)]
fn branch_metric(s0: i8, s1: i8, b0: u8, b1: u8, bias: i32) -> i16 {
    let m0 = if b0 != 0 { s0 as i32 } else { -(s0 as i32) };
    let m1 = if b1 != 0 { s1 as i32 } else { -(s1 as i32) };
    (m0 + m1 - 2 * bias).clamp(i16::MIN as i32 / 2, i16::MAX as i32 / 2) as i16
}

#[inline(always)]
fn init_node(node: &mut FanoNode, prev_state: u32, gamma: i32, s0: i8, s1: i8, tail: bool, bias: i32) {
    let st0 = prev_state << 1;
    let m0 = branch_metric(s0, s1, parity(st0 & G0), parity(st0 & G1), bias);
    if tail {
        node.encstate = st0;
        node.gamma = gamma;
        node.tm = [m0, i16::MIN / 2];
        node.best_bit = 0;
        node.branch = 0;
    } else {
        let st1 = st0 | 1;
        let m1 = branch_metric(s0, s1, parity(st1 & G0), parity(st1 & G1), bias);
        if m0 >= m1 {
            node.encstate = st0;
            node.tm = [m0, m1];
            node.best_bit = 0;
        } else {
            node.encstate = st1;
            node.tm = [m1, m0];
            node.best_bit = 1;
        }
        node.gamma = gamma;
        node.branch = 0;
    }
}

/// Encode 50 message bits (MSB-first in `bits50 & ((1<<50)-1)`) + 31 zero tail bits into 162 coded bits.
pub fn conv_encode(bits50: u64) -> [u8; N_SYMBOLS] {
    let mut out = [0u8; N_SYMBOLS];
    let mut reg = 0u32;
    for k in 0..N_TOTAL_BITS {
        let bit = if k < N_MSG_BITS {
            ((bits50 >> (N_MSG_BITS - 1 - k)) & 1) as u32
        } else {
            0
        };
        reg = (reg << 1) | bit;
        out[2 * k] = parity(reg & G0);
        out[2 * k + 1] = parity(reg & G1);
    }
    out
}

/// Fano sequential decoder over 162 de-interleaved soft channel bits (`+` => bit 1, `-` => bit 0),
/// scaled around `mean(|llr|) ≈ 28`. Returns `Some((bits50, final_metric))` on success.
#[inline(never)]
pub fn decode_fano(
    deint_llr: &[i8; N_SYMBOLS],
    scratch: &mut FanoScratch,
    delta: i32,
    bias: i32,
    max_cycles: u32,
) -> Option<(u64, i32)> {
    let nodes = &mut scratch.nodes;
    init_node(&mut nodes[0], 0, 0, deint_llr[0], deint_llr[1], false, bias);

    let mut np = 0usize;
    let mut thresh = 0i32;

    for _ in 0..max_cycles {
        let cur = nodes[np];
        let ngamma = cur.gamma + cur.tm[cur.branch as usize] as i32;
        if ngamma >= thresh {
            if cur.gamma < thresh + delta {
                while ngamma >= thresh + delta {
                    thresh += delta;
                }
            }
            np += 1;
            if np == N_TOTAL_BITS {
                let mut bits50 = 0u64;
                for k in 0..N_MSG_BITS {
                    let b = (nodes[k].encstate & 1) as u64;
                    bits50 = (bits50 << 1) | b;
                }
                return Some((bits50, ngamma));
            }
            let prev_state = nodes[np - 1].encstate;
            init_node(
                &mut nodes[np],
                prev_state,
                ngamma,
                deint_llr[2 * np],
                deint_llr[2 * np + 1],
                np >= N_MSG_BITS,
                bias,
            );
        } else {
            loop {
                if np == 0 || nodes[np - 1].gamma < thresh {
                    thresh -= delta;
                    if nodes[np].branch != 0 {
                        nodes[np].branch = 0;
                        nodes[np].encstate = (nodes[np].encstate & !1) | (nodes[np].best_bit as u32);
                    }
                    break;
                }
                np -= 1;
                if np < N_MSG_BITS && nodes[np].branch == 0 {
                    nodes[np].branch = 1;
                    nodes[np].encstate ^= 1;
                    break;
                }
            }
        }
    }
    None
}
