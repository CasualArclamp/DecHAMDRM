//! A fountain code: a systematic random linear code over GF(256).
//!
//! An object is `k` source symbols of `t` bytes. The sender makes symbols without
//! end; each has a number, the ESI (encoding symbol identifier):
//!
//! - ESI < k: source symbol number ESI (the code is systematic);
//! - ESI ≥ k: a repair symbol, the sum of all source symbols, each multiplied by a
//!   coefficient in GF(256). The coefficients come from a generator that the ESI
//!   and `k` seed ([`coefficients`]).
//!
//! The receiver needs any `k` symbols that are linearly independent. For random
//! repair symbols `k` symbols are enough with a probability of 99.6 %, `k + 1` with
//! 99.998 %. It does not matter which symbols were lost.
//!
//! The decoder is Gaussian elimination, done one symbol at a time, so the work is
//! spread over the reception. The cost for each symbol is about k·(k + t) byte
//! operations; [`MAX_SYMBOLS`] keeps that small.
//!
//! Our own design (`docs/spec/superfile.md`). The idea is that of the random linear
//! fountain code (D. MacKay, *Fountain codes*, IEE Proc. Commun. 152, 2005, §3).
//! The field is GF(256) with the polynomial 0x11D, from [`crate::rs::Gf`].

use crate::rs::Gf;
use std::sync::OnceLock;

/// The largest number of source symbols of one object.
pub const MAX_SYMBOLS: usize = 4096;

fn gf() -> &'static Gf {
    static GF: OnceLock<Gf> = OnceLock::new();
    GF.get_or_init(|| Gf::new(0x11D))
}

/// `dst ^= c · src` in GF(256).
fn add_mul(dst: &mut [u8], src: &[u8], c: u8) {
    match c {
        0 => {}
        1 => {
            for (d, s) in dst.iter_mut().zip(src) {
                *d ^= s;
            }
        }
        _ => {
            let g = gf();
            let mut table = [0u8; 256];
            for (x, v) in table.iter_mut().enumerate() {
                *v = g.mul(c, x as u8);
            }
            for (d, s) in dst.iter_mut().zip(src) {
                *d ^= table[*s as usize];
            }
        }
    }
}

/// `v = c · v` in GF(256).
fn scale(v: &mut [u8], c: u8) {
    if c == 1 {
        return;
    }
    let g = gf();
    let mut table = [0u8; 256];
    for (x, t) in table.iter_mut().enumerate() {
        *t = g.mul(c, x as u8);
    }
    for b in v.iter_mut() {
        *b = table[*b as usize];
    }
}

/// The coefficients of symbol `esi` for an object of `k` source symbols.
///
/// A source symbol has one coefficient 1. Coefficient `j` of a repair symbol is the
/// low byte of `mix(esi · 0x9E3779B1 + k · 0x85EBCA6B + j)` (modulo 2³²), where
/// `mix` is the last step of MurmurHash3 (A. Appleby, public domain):
/// `x ^= x >> 16; x *= 0x85EBCA6B; x ^= x >> 13; x *= 0xC2B2AE35; x ^= x >> 16`.
///
/// The generator must not be linear over GF(2) (a shift register, xorshift): the
/// coefficient vectors of all symbols would then be in a space of as many
/// dimensions as the generator has state bits, and no more symbols than that would
/// be independent.
pub fn coefficients(esi: u16, k: usize) -> Vec<u8> {
    let mut c = vec![0u8; k];
    if (esi as usize) < k {
        c[esi as usize] = 1;
        return c;
    }
    let seed = u32::from(esi)
        .wrapping_mul(0x9E37_79B1)
        .wrapping_add((k as u32).wrapping_mul(0x85EB_CA6B));
    for (j, v) in c.iter_mut().enumerate() {
        let mut x = seed.wrapping_add(j as u32);
        x ^= x >> 16;
        x = x.wrapping_mul(0x85EB_CA6B);
        x ^= x >> 13;
        x = x.wrapping_mul(0xC2B2_AE35);
        x ^= x >> 16;
        *v = x as u8;
    }
    c
}

/// Makes the symbols of one object.
#[derive(Debug, Clone)]
pub struct Encoder {
    /// The source symbols, the last one zero padded.
    source: Vec<Vec<u8>>,
    t: usize,
}

impl Encoder {
    /// `t` is the symbol size in bytes. `None` for an empty object, `t` = 0, or more
    /// than [`MAX_SYMBOLS`] symbols.
    pub fn new(object: &[u8], t: usize) -> Option<Self> {
        if object.is_empty() || t == 0 || object.len().div_ceil(t) > MAX_SYMBOLS {
            return None;
        }
        let source = object
            .chunks(t)
            .map(|c| {
                let mut s = c.to_vec();
                s.resize(t, 0);
                s
            })
            .collect();
        Some(Self { source, t })
    }

    /// The number of source symbols.
    pub fn k(&self) -> usize {
        self.source.len()
    }

    pub fn symbol_bytes(&self) -> usize {
        self.t
    }

    /// Symbol number `esi`.
    pub fn symbol(&self, esi: u16) -> Vec<u8> {
        if let Some(s) = self.source.get(esi as usize) {
            return s.clone();
        }
        let mut out = vec![0u8; self.t];
        for (c, s) in coefficients(esi, self.k()).into_iter().zip(&self.source) {
            add_mul(&mut out, s, c);
        }
        out
    }
}

/// Collects symbols until the object is complete.
#[derive(Debug, Clone)]
pub struct Decoder {
    k: usize,
    t: usize,
    /// Row `p` has its first coefficient that is not 0 at column `p`, and that
    /// coefficient is 1. A row is `k` coefficients, then `t` bytes of data.
    rows: Vec<Option<Vec<u8>>>,
    rank: usize,
    solved: bool,
}

impl Decoder {
    /// `None` for `k` = 0, `t` = 0 or `k` above [`MAX_SYMBOLS`].
    pub fn new(k: usize, t: usize) -> Option<Self> {
        if k == 0 || t == 0 || k > MAX_SYMBOLS {
            return None;
        }
        Some(Self {
            k,
            t,
            rows: vec![None; k],
            rank: 0,
            solved: false,
        })
    }

    pub fn k(&self) -> usize {
        self.k
    }

    /// Independent symbols so far.
    pub fn rank(&self) -> usize {
        self.rank
    }

    /// Independent symbols that are still necessary.
    pub fn missing(&self) -> usize {
        self.k - self.rank
    }

    pub fn complete(&self) -> bool {
        self.rank == self.k
    }

    /// Add a symbol. Returns `true` if it was new information.
    pub fn push(&mut self, esi: u16, symbol: &[u8]) -> bool {
        if self.complete() || symbol.len() != self.t {
            return false;
        }
        let k = self.k;
        let mut v = coefficients(esi, k);
        v.extend_from_slice(symbol);
        for col in 0..k {
            let c = v[col];
            if c == 0 {
                continue;
            }
            match &self.rows[col] {
                Some(row) => add_mul(&mut v[col..], &row[col..], c),
                None => {
                    scale(&mut v[col..], gf().div(1, c));
                    self.rows[col] = Some(v);
                    self.rank += 1;
                    return true;
                }
            }
        }
        false
    }

    /// The source symbols, joined (`k·t` bytes), when the object is complete.
    pub fn object(&mut self) -> Option<Vec<u8>> {
        if !self.complete() {
            return None;
        }
        let k = self.k;
        if !self.solved {
            // Back substitution. Row `col` is final when its turn comes, so only
            // the data of the rows above it changes.
            for col in (1..k).rev() {
                let (above, below) = self.rows.split_at_mut(col);
                let pivot = below[0].as_ref().expect("complete");
                for row in above.iter_mut().flatten() {
                    let c = row[col];
                    if c != 0 {
                        row[col] = 0;
                        add_mul(&mut row[k..], &pivot[k..], c);
                    }
                }
            }
            self.solved = true;
        }
        let mut out = Vec::with_capacity(k * self.t);
        for row in self.rows.iter().flatten() {
            out.extend_from_slice(&row[k..]);
        }
        Some(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bytes(n: usize, mut seed: u32) -> Vec<u8> {
        (0..n)
            .map(|_| {
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (seed >> 24) as u8
            })
            .collect()
    }

    #[test]
    fn source_symbols_alone() {
        let obj = bytes(1000, 1);
        let enc = Encoder::new(&obj, 64).unwrap();
        assert_eq!(enc.k(), 16);
        let mut dec = Decoder::new(16, 64).unwrap();
        for esi in (0..16).rev() {
            assert!(dec.push(esi, &enc.symbol(esi)));
        }
        assert_eq!(&dec.object().unwrap()[..1000], &obj[..]);
    }

    #[test]
    fn repair_symbols_alone() {
        let obj = bytes(5000, 2);
        let enc = Encoder::new(&obj, 50).unwrap();
        let k = enc.k();
        let mut dec = Decoder::new(k, 50).unwrap();
        let mut esi = 1000u16;
        while !dec.complete() {
            dec.push(esi, &enc.symbol(esi));
            esi += 1;
        }
        // Two extra symbols at most.
        assert!(usize::from(esi) - 1000 <= k + 2, "{} for {k}", esi - 1000);
        assert_eq!(&dec.object().unwrap()[..5000], &obj[..]);
    }

    #[test]
    fn a_copy_is_no_new_information() {
        let obj = bytes(300, 3);
        let enc = Encoder::new(&obj, 30).unwrap();
        let mut dec = Decoder::new(10, 30).unwrap();
        assert!(dec.push(3, &enc.symbol(3)));
        assert!(!dec.push(3, &enc.symbol(3)));
        assert!(dec.push(77, &enc.symbol(77)));
        assert!(!dec.push(77, &enc.symbol(77)));
        assert_eq!(dec.missing(), 8);
        assert!(dec.object().is_none());
    }

    /// The overhead: with a random loss of the symbols, how many symbols past `k`
    /// does the decoder need?
    #[test]
    fn overhead_is_small() {
        let (mut extra, mut worst, runs) = (0usize, 0usize, 200usize);
        for run in 0..runs {
            let k = 20 + run % 60;
            let obj = bytes(k * 16, 10 + run as u32);
            let enc = Encoder::new(&obj, 16).unwrap();
            let mut dec = Decoder::new(k, 16).unwrap();
            let loss = bytes(4 * k + 64, 999 + run as u32);
            let mut got = 0;
            for (esi, l) in loss.iter().enumerate() {
                // 40 % of the symbols are lost.
                if *l < 102 {
                    continue;
                }
                got += 1;
                dec.push(esi as u16, &enc.symbol(esi as u16));
                if dec.complete() {
                    break;
                }
            }
            assert_eq!(&dec.object().unwrap()[..], &obj[..]);
            extra += got - k;
            worst = worst.max(got - k);
        }
        // The mean is about 1/255 of a symbol.
        assert!(
            extra <= 6 && worst <= 2,
            "{extra} extra in {runs} runs, worst {worst}"
        );
    }

    /// The generator is part of the format: these values must not change.
    #[test]
    fn coefficient_values() {
        assert_eq!(coefficients(2, 4), [0, 0, 1, 0]);
        let c = coefficients(4, 4);
        let d = coefficients(5, 4);
        assert_ne!(c, d);
        assert_eq!(c, [55, 87, 5, 178]);
        assert_eq!(coefficients(65_535, 3), [243, 120, 246]);
    }

    /// The worst case for the decoder: the largest object, repair symbols only.
    /// `cargo test --release -p hamdrm-data decoder_time -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn decoder_time() {
        for k in [256, 1024, MAX_SYMBOLS] {
            let obj = bytes(k * 375, 5);
            let enc = Encoder::new(&obj, 375).unwrap();
            let symbols: Vec<_> = (0..k as u16 + 4).map(|i| enc.symbol(5000 + i)).collect();
            let mut dec = Decoder::new(k, 375).unwrap();
            let t = std::time::Instant::now();
            for (i, s) in symbols.iter().enumerate() {
                dec.push(5000 + i as u16, s);
            }
            let out = dec.object().unwrap();
            println!("k = {k}: {:.2} s", t.elapsed().as_secs_f64());
            assert_eq!(out, obj);
        }
    }

    #[test]
    fn limits() {
        assert!(Encoder::new(&[], 10).is_none());
        assert!(Encoder::new(&[1], 0).is_none());
        assert!(Encoder::new(&vec![0; MAX_SYMBOLS + 1], 1).is_none());
        assert!(Encoder::new(&vec![0; MAX_SYMBOLS], 1).is_some());
        assert!(Decoder::new(0, 4).is_none());
        assert!(Decoder::new(MAX_SYMBOLS + 1, 4).is_none());
    }
}
