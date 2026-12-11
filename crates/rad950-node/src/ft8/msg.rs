//! Clean-room FT8 77-bit message packing & unpacking (standard QSO `i3 = 1/2`, free text `i3 = 0, n3 = 0`).

const NTOKENS: u32 = 2_063_592;
const MAX22: u32 = 4_194_304;
const MAXGRID4: u16 = 32_400;

/// Unpacked FT8 message representation (fixed-size, zero heap).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ft8Msg {
    /// Standard QSO message (`i3 = 1` or `2`): `to`, `de`, `extra` (grid / report / RRR / RR73 / 73).
    Standard {
        to: [u8; 11],
        to_len: u8,
        de: [u8; 11],
        de_len: u8,
        extra: [u8; 6],
        extra_len: u8,
        is_cq: bool,
        snr_report: Option<i8>,
        is_roger: bool,
    },
    /// 13-character free text (`i3 = 0, n3 = 0`).
    FreeText { text: [u8; 13], len: u8 },
    /// Unsupported / telemetry / contest / hashed message (formatted as raw `i3` summary).
    Other { i3: u8 },
}

impl Ft8Msg {
    pub fn format(&self, out: &mut [u8]) -> usize {
        let mut n = 0usize;
        let mut push = |s: &[u8]| {
            let take = s.len().min(out.len().saturating_sub(n));
            out[n..n + take].copy_from_slice(&s[..take]);
            n += take;
        };
        match *self {
            Ft8Msg::Standard { to, to_len, de, de_len, extra, extra_len, .. } => {
                push(&to[..to_len as usize]);
                if de_len > 0 {
                    push(b" ");
                    push(&de[..de_len as usize]);
                }
                if extra_len > 0 {
                    push(b" ");
                    push(&extra[..extra_len as usize]);
                }
            }
            Ft8Msg::FreeText { text, len } => {
                push(&text[..len as usize]);
            }
            Ft8Msg::Other { i3 } => {
                push(b"<i3=");
                let d = [b'0' + (i3 & 7), b'>'];
                push(&d);
            }
        }
        n
    }

    pub fn to_bytes(&self) -> &[u8] {
        match self {
            Ft8Msg::Standard { to, to_len, .. } => &to[..*to_len as usize],
            _ => &[],
        }
    }

    pub fn de_bytes(&self) -> &[u8] {
        match self {
            Ft8Msg::Standard { de, de_len, .. } => &de[..*de_len as usize],
            _ => &[],
        }
    }

    pub fn extra_bytes(&self) -> &[u8] {
        match self {
            Ft8Msg::Standard { extra, extra_len, .. } => &extra[..*extra_len as usize],
            _ => &[],
        }
    }
}

/// Character table indices per the FT8 specification:
/// - `A1` (37): `' '`, `'0'..'9'`, `'A'..'Z'`
/// - `A2` (36): `'0'..'9'`, `'A'..'Z'`
/// - `A3` (10): `'0'..'9'`
/// - `A4` (27): `' '`, `'A'..'Z'`
fn idx_a1(c: u8) -> Option<u32> {
    match c {
        b' ' => Some(0),
        b'0'..=b'9' => Some((c - b'0') as u32 + 1),
        b'A'..=b'Z' => Some((c - b'A') as u32 + 11),
        _ => None,
    }
}
fn idx_a2(c: u8) -> Option<u32> {
    match c {
        b'0'..=b'9' => Some((c - b'0') as u32),
        b'A'..=b'Z' => Some((c - b'A') as u32 + 10),
        _ => None,
    }
}
fn idx_a3(c: u8) -> Option<u32> {
    (b'0'..=b'9').contains(&c).then(|| (c - b'0') as u32)
}
fn idx_a4(c: u8) -> Option<u32> {
    match c {
        b' ' => Some(0),
        b'A'..=b'Z' => Some((c - b'A') as u32 + 1),
        _ => None,
    }
}
fn ch_a1(i: u32) -> u8 {
    match i {
        0 => b' ',
        1..=10 => b'0' + (i - 1) as u8,
        11..=36 => b'A' + (i - 11) as u8,
        _ => b'?',
    }
}
fn ch_a2(i: u32) -> u8 {
    match i {
        0..=9 => b'0' + i as u8,
        10..=35 => b'A' + (i - 10) as u8,
        _ => b'?',
    }
}
fn ch_a4(i: u32) -> u8 {
    match i {
        0 => b' ',
        1..=26 => b'A' + (i - 1) as u8,
        _ => b'?',
    }
}

/// Pack a standard amateur callsign (up to 6 chars, optional `/R` or `/P` suffix handled via `ip`)
/// or special token (`DE`, `QRZ`, `CQ`, `CQ DX`, `CQ POTA`, `CQ 000..999`) into 28 bits.
pub fn pack28(raw: &[u8]) -> Option<(u32, u8)> {
    let mut up = [0u8; 16];
    let mut len = 0usize;
    for &b in raw {
        if len < up.len() {
            up[len] = b.to_ascii_uppercase();
            len += 1;
        }
    }
    let s = &up[..len];
    if s == b"DE" {
        return Some((0, 0));
    }
    if s == b"QRZ" {
        return Some((1, 0));
    }
    if s == b"CQ" {
        return Some((2, 0));
    }
    if s.starts_with(b"CQ ") {
        let rest = &s[3..];
        // Directed numeric CQ: `CQ 000` .. `CQ 999`
        if rest.len() == 3 && rest.iter().all(|b| b.is_ascii_digit()) {
            let n = (rest[0] - b'0') as u32 * 100 + (rest[1] - b'0') as u32 * 10 + (rest[2] - b'0') as u32;
            return Some((3 + n, 0));
        }
        // Directed alpha CQ: 1..=4 letters (e.g. `CQ DX`, `CQ POTA`, `CQ SOTA`)
        if (1..=4).contains(&rest.len()) && rest.iter().all(|b| b.is_ascii_uppercase()) {
            let mut m = 0u32;
            for &c in rest {
                m = m * 27 + (c - b'A') as u32 + 1;
            }
            return Some((1003 + m, 0));
        }
        return None;
    }

    // Optional `/R` or `/P` suffix
    let (base, ip) = if s.ends_with(b"/R") || s.ends_with(b"/P") {
        (&s[..s.len() - 2], 1u8)
    } else {
        (s, 0u8)
    };
    if base.len() < 3 || base.len() > 6 {
        return None;
    }
    // Align the last numeral of the prefix to position 2 (`c6[2]` must be a digit)
    let mut c6 = [b' '; 6];
    if base[1].is_ascii_digit() {
        // e.g. `K1ABC` -> ` K1ABC`
        if base.len() > 5 {
            return None;
        }
        c6[1..1 + base.len()].copy_from_slice(base);
    } else if base.len() >= 3 && base[2].is_ascii_digit() {
        c6[..base.len()].copy_from_slice(base);
    } else {
        return None;
    }
    let i0 = idx_a1(c6[0])?;
    let i1 = idx_a2(c6[1])?;
    let i2 = idx_a3(c6[2])?;
    let i3 = idx_a4(c6[3])?;
    let i4 = idx_a4(c6[4])?;
    let i5 = idx_a4(c6[5])?;
    let n = ((((i0 * 36 + i1) * 10 + i2) * 27 + i3) * 27 + i4) * 27 + i5;
    Some((NTOKENS + MAX22 + n, ip))
}

/// Unpack a 28-bit callsign or special token into `out`, returning `(len, is_cq)`.
pub fn unpack28(n28: u32, ip: u8, i3: u8, out: &mut [u8; 11]) -> (u8, bool) {
    let mut len = 0usize;
    let mut push = |b: u8| {
        if len < out.len() {
            out[len] = b;
            len += 1;
        }
    };
    if n28 < NTOKENS {
        if n28 == 0 {
            for &b in b"DE" { push(b); }
            return (len as u8, false);
        }
        if n28 == 1 {
            for &b in b"QRZ" { push(b); }
            return (len as u8, false);
        }
        if n28 == 2 {
            for &b in b"CQ" { push(b); }
            return (len as u8, true);
        }
        if n28 <= 1002 {
            let v = n28 - 3;
            for &b in b"CQ " { push(b); }
            push(b'0' + (v / 100) as u8);
            push(b'0' + ((v / 10) % 10) as u8);
            push(b'0' + (v % 10) as u8);
            return (len as u8, true);
        }
        if n28 <= 532_443 {
            let mut v = n28 - 1003;
            let mut tmp = [0u8; 4];
            let mut k = 0usize;
            while v > 0 && k < 4 {
                let r = v % 27;
                v /= 27;
                if r > 0 {
                    tmp[k] = b'A' + (r - 1) as u8;
                    k += 1;
                }
            }
            for &b in b"CQ " { push(b); }
            for i in (0..k).rev() {
                push(tmp[i]);
            }
            return (len as u8, true);
        }
        for &b in b"<TOK>" { push(b); }
        return (len as u8, false);
    }
    if n28 < NTOKENS + MAX22 {
        for &b in b"<...>" { push(b); }
        return (len as u8, false);
    }
    let mut n = n28 - NTOKENS - MAX22;
    let c5 = ch_a4(n % 27); n /= 27;
    let c4 = ch_a4(n % 27); n /= 27;
    let c3 = ch_a4(n % 27); n /= 27;
    let c2 = b'0' + (n % 10) as u8; n /= 10;
    let c1 = ch_a2(n % 36); n /= 36;
    let c0 = ch_a1(n);
    for c in [c0, c1, c2, c3, c4, c5] {
        if c != b' ' {
            push(c);
        }
    }
    if ip != 0 {
        push(b'/');
        push(if i3 == 2 { b'P' } else { b'R' });
    }
    (len as u8, false)
}

/// Pack the 15-bit `g15` + 1-bit `ir` field (`extra`: 4-char grid, `"-12"`, `"R-12"`, `"RRR"`, `"RR73"`, `"73"`, or `""`).
pub fn pack_extra(raw: &[u8]) -> Option<(u16, u8)> {
    let mut up = [0u8; 8];
    let mut len = 0usize;
    for &b in raw {
        if len < up.len() {
            up[len] = b.to_ascii_uppercase();
            len += 1;
        }
    }
    let s = &up[..len];
    if s.is_empty() {
        return Some((MAXGRID4 + 1, 0));
    }
    if s == b"RRR" {
        return Some((MAXGRID4 + 2, 0));
    }
    if s == b"RR73" {
        return Some((MAXGRID4 + 3, 0));
    }
    if s == b"73" {
        return Some((MAXGRID4 + 4, 0));
    }
    // 4-char Maidenhead grid (`AA00`..`RR99`)
    if s.len() == 4
        && (b'A'..=b'R').contains(&s[0])
        && (b'A'..=b'R').contains(&s[1])
        && s[2].is_ascii_digit()
        && s[3].is_ascii_digit()
    {
        let g = (s[0] - b'A') as u16 * 1800
            + (s[1] - b'A') as u16 * 100
            + (s[2] - b'0') as u16 * 10
            + (s[3] - b'0') as u16;
        return Some((g, 0));
    }
    // Signal report: `-30`..`+99` or `R-30`..`R+99`
    let (ir, rpt) = if s.starts_with(b"R") { (1u8, &s[1..]) } else { (0u8, s) };
    if rpt.len() >= 2 && (rpt[0] == b'+' || rpt[0] == b'-') && rpt[1..].iter().all(|b| b.is_ascii_digit()) {
        let mut mag = 0i32;
        for &d in &rpt[1..] {
            mag = mag * 10 + (d - b'0') as i32;
        }
        let val = if rpt[0] == b'-' { -mag } else { mag };
        if (-30..=99).contains(&val) {
            return Some(((MAXGRID4 as i32 + 35 + val) as u16, ir));
        }
    }
    None
}

fn unpack_extra(igrid4: u16, ir: u8, out: &mut [u8; 6]) -> (u8, Option<i8>, bool) {
    if igrid4 < MAXGRID4 {
        let mut g = igrid4;
        let d3 = (g % 10) as u8; g /= 10;
        let d2 = (g % 10) as u8; g /= 10;
        let d1 = (g % 18) as u8; g /= 18;
        let d0 = g as u8;
        let mut n = 0usize;
        if ir != 0 {
            out[n] = b'R';
            n += 1;
        }
        out[n] = b'A' + d0;
        out[n + 1] = b'A' + d1;
        out[n + 2] = b'0' + d2;
        out[n + 3] = b'0' + d3;
        return ((n + 4) as u8, None, ir != 0);
    }
    let k = igrid4 - MAXGRID4;
    match k {
        1 => (0, None, false),
        2 => {
            out[..3].copy_from_slice(b"RRR");
            (3, None, true)
        }
        3 => {
            out[..4].copy_from_slice(b"RR73");
            (4, None, true)
        }
        4 => {
            out[..2].copy_from_slice(b"73");
            (2, None, false)
        }
        5..=134 => {
            let db = k as i32 - 35;
            let mut n = 0usize;
            if ir != 0 {
                out[n] = b'R';
                n += 1;
            }
            out[n] = if db < 0 { b'-' } else { b'+' };
            let mag = db.unsigned_abs() as u8;
            out[n + 1] = b'0' + (mag / 10);
            out[n + 2] = b'0' + (mag % 10);
            ((n + 3) as u8, Some(db as i8), ir != 0)
        }
        _ => (0, None, false),
    }
}

/// Pack a standard FT8 QSO message (`to`, `de`, `extra`) into a 77-bit MSB-first payload (`[u8; 10]`).
pub fn pack_standard(to: &[u8], de: &[u8], extra: &[u8]) -> Option<[u8; 10]> {
    let (n28a, ipa) = pack28(to)?;
    let (n28b, ipb) = pack28(de)?;
    let (igrid4, ir) = pack_extra(extra)?;
    let i3: u8 = if to.ends_with(b"/P") || to.ends_with(b"/p") || de.ends_with(b"/P") || de.ends_with(b"/p") {
        2
    } else {
        1
    };
    let n29a = (n28a << 1) | (ipa as u32);
    let n29b = (n28b << 1) | (ipb as u32);
    let mut p = [0u8; 10];
    // Bits 0..29: n29a
    p[0] = (n29a >> 21) as u8;
    p[1] = (n29a >> 13) as u8;
    p[2] = (n29a >> 5) as u8;
    p[3] = ((n29a << 3) as u8) | ((n29b >> 26) as u8);
    // Bits 29..58: n29b
    p[4] = (n29b >> 18) as u8;
    p[5] = (n29b >> 10) as u8;
    p[6] = (n29b >> 2) as u8;
    p[7] = ((n29b << 6) as u8) | ((ir & 1) << 5) | ((igrid4 >> 10) as u8);
    // Bits 59..74: igrid4 (15 bits), bits 74..77: i3 (3 bits)
    p[8] = (igrid4 >> 2) as u8;
    p[9] = ((igrid4 << 6) as u8) | ((i3 & 7) << 3);
    Some(p)
}

const FREE_CHARS: &[u8; 42] = b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ+-./?";

/// Pack up to 13 characters of FT8 free text (`i3 = 0, n3 = 0`) into a 77-bit payload.
pub fn pack_free_text(raw: &[u8]) -> [u8; 10] {
    // Base-42 encoding across 71 bits (stored in u128, MSB-aligned into bits 0..71)
    let mut v: u128 = 0;
    for i in 0..13 {
        let c = raw.get(i).copied().unwrap_or(b' ').to_ascii_uppercase();
        let idx = FREE_CHARS.iter().position(|&x| x == c).unwrap_or(0) as u128;
        v = v * 42 + idx;
    }
    let mut p = [0u8; 10];
    // Put 71 bits into bits 0..71 (`p[0..9]`, bit 7 of p[8] down to bit 1 of p[8])
    for b in 0..9 {
        let shift = 71i32 - 8 * (b as i32 + 1);
        if shift >= 0 {
            p[b] = ((v >> shift) & 0xFF) as u8;
        } else {
            p[b] = ((v << (-shift)) & 0xFF) as u8;
        }
    }
    p[9] = 0; // n3 = 0, i3 = 0
    p
}

/// Unpack a 77-bit FT8 payload (`payload[0..10]`, MSB-first) into an [`Ft8Msg`].
pub fn unpack(p: &[u8; 10]) -> Ft8Msg {
    let i3 = (p[9] >> 3) & 0x07;
    if i3 == 1 || i3 == 2 {
        let n29a = ((p[0] as u32) << 21)
            | ((p[1] as u32) << 13)
            | ((p[2] as u32) << 5)
            | ((p[3] as u32) >> 3);
        let n29b = (((p[3] & 0x07) as u32) << 26)
            | ((p[4] as u32) << 18)
            | ((p[5] as u32) << 10)
            | ((p[6] as u32) << 2)
            | ((p[7] as u32) >> 6);
        let ir = (p[7] >> 5) & 1;
        let igrid4 = (((p[7] & 0x1F) as u16) << 10) | ((p[8] as u16) << 2) | ((p[9] as u16) >> 6);

        let mut to = [0u8; 11];
        let mut de = [0u8; 11];
        let mut extra = [0u8; 6];
        let (to_len, is_cq) = unpack28(n29a >> 1, (n29a & 1) as u8, i3, &mut to);
        let (de_len, _) = unpack28(n29b >> 1, (n29b & 1) as u8, i3, &mut de);
        let (extra_len, snr_report, is_roger) = unpack_extra(igrid4, ir, &mut extra);
        return Ft8Msg::Standard {
            to,
            to_len,
            de,
            de_len,
            extra,
            extra_len,
            is_cq,
            snr_report,
            is_roger,
        };
    }
    if i3 == 0 {
        let n3 = ((p[8] & 0x01) << 2) | ((p[9] >> 6) & 0x03);
        if n3 == 0 {
            let mut v: u128 = 0;
            for b in 0..8 {
                v = (v << 8) | p[b] as u128;
            }
            v = (v << 7) | ((p[8] >> 1) as u128);
            let mut text = [b' '; 13];
            for i in (0..13).rev() {
                text[i] = FREE_CHARS[(v % 42) as usize];
                v /= 42;
            }
            let mut len = 13usize;
            while len > 0 && text[len - 1] == b' ' {
                len -= 1;
            }
            return Ft8Msg::FreeText { text, len: len as u8 };
        }
    }
    Ft8Msg::Other { i3 }
}
