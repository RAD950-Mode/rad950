//! FT8 CRC-14 (`0x2757`) over 82 bits (77-bit payload padded with 5 trailing zeros).

pub const CRC_POLY: u16 = 0x2757;
const TOPBIT: u16 = 1 << 13;

/// Compute 14-bit FT8 CRC over the MSB-first `num_bits` of `data`.
pub fn crc14_bits(data: &[u8], num_bits: usize) -> u16 {
    let mut rem: u16 = 0;
    let mut byte_idx = 0usize;
    for bit_idx in 0..num_bits {
        if (bit_idx & 7) == 0 {
            rem ^= (data[byte_idx] as u16) << 6;
            byte_idx += 1;
        }
        if (rem & TOPBIT) != 0 {
            rem = (rem << 1) ^ CRC_POLY;
        } else {
            rem <<= 1;
        }
    }
    rem & 0x3FFF
}

/// Append FT8 CRC-14 to a 77-bit MSB-first payload (`payload[0..10]`), returning 91 bits (`a91[0..12]`).
pub fn add_crc(payload: &[u8; 10]) -> [u8; 12] {
    let mut a91 = [0u8; 12];
    a91[..10].copy_from_slice(payload);
    a91[9] &= 0xF8; // clear bottom 3 bits -> 77 payload + 5 zero bits = 82 bits
    let crc = crc14_bits(&a91, 82);
    a91[9] |= (crc >> 11) as u8;
    a91[10] = (crc >> 3) as u8;
    a91[11] = (crc << 5) as u8;
    a91
}

/// Extract the 14-bit CRC stored in bits `77..91` of `a91`.
#[inline]
pub fn extract_crc(a91: &[u8; 12]) -> u16 {
    (((a91[9] & 0x07) as u16) << 11) | ((a91[10] as u16) << 3) | ((a91[11] >> 5) as u16)
}

/// Verify the embedded 14-bit CRC of a 91-bit decoded codeword.
pub fn check_crc(a91: &[u8; 12]) -> bool {
    let mut tmp = [0u8; 12];
    tmp[..10].copy_from_slice(&a91[..10]);
    tmp[9] &= 0xF8;
    crc14_bits(&tmp, 82) == extract_crc(a91)
}
