//! Gray-mapped constellations and their soft demapper.
//!
//! Each axis is a Gray-coded PAM: neighbour points differ in one bit, which bit-
//! interleaved coded modulation needs (the DRM multilevel mapping does not have this
//! property). All constellations have a mean power of 1.

use crate::{Cell, Cplx};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Constellation {
    Bpsk,
    Qpsk,
    Qam16,
    Qam64,
}

impl Constellation {
    pub const ALL: [Constellation; 4] = [Self::Bpsk, Self::Qpsk, Self::Qam16, Self::Qam64];

    /// Bits in one cell.
    pub const fn bits(self) -> usize {
        match self {
            Self::Bpsk => 1,
            Self::Qpsk => 2,
            Self::Qam16 => 4,
            Self::Qam64 => 6,
        }
    }

    /// Bits on one axis (BPSK uses the real axis only).
    const fn axis_bits(self) -> usize {
        match self {
            Self::Bpsk | Self::Qpsk => 1,
            Self::Qam16 => 2,
            Self::Qam64 => 3,
        }
    }

    /// The distance from 0 to the first level, for a mean power of 1.
    fn step(self) -> f64 {
        match self {
            Self::Bpsk => 1.0,
            Self::Qpsk => (0.5f64).sqrt(),
            Self::Qam16 => (0.1f64).sqrt(),
            Self::Qam64 => (1.0f64 / 42.0).sqrt(),
        }
    }

    /// The level of a Gray-coded group of axis bits (first bit = sign: 0 is
    /// positive), in units of [`Self::step`]: ±1, ±3, …
    fn level(bits: &[u8]) -> f64 {
        // Gray to binary: the first bit picks the half, each next bit the half of
        // what is left, mirrored when the bit before was 1.
        let mut index = 0usize;
        let mut flip = 0u8;
        for &b in bits {
            let v = b ^ flip;
            index = index << 1 | usize::from(v);
            flip = v;
        }
        let n = 1usize << bits.len();
        // index 0 is the most positive level.
        (n as f64 - 1.0) - 2.0 * index as f64
    }

    /// Map `bits` (one bit in each byte, a whole number of cells) to cells.
    pub fn map(self, bits: &[u8], out: &mut Vec<Cplx>) {
        let (m, a, d) = (self.bits(), self.axis_bits(), self.step());
        assert_eq!(bits.len() % m, 0);
        out.reserve(bits.len() / m);
        for c in bits.chunks_exact(m) {
            let re = Self::level(&c[..a]) * d;
            let im = if self == Self::Bpsk {
                0.0
            } else {
                Self::level(&c[a..]) * d
            };
            out.push(Cplx::new(re, im));
        }
    }

    /// Max-log LLRs of the bits of `cells`, positive for bit 0, appended to `out`.
    ///
    /// An LLR is (d₁² − d₀²)·weight, where d₀ and d₁ are the distances to the nearest
    /// point with bit 0 and with bit 1.
    pub fn demap(self, cells: &[Cell], out: &mut Vec<f32>) {
        let (a, d) = (self.axis_bits(), self.step());
        let n = 1usize << a;
        // The levels of one axis with their bits.
        let levels: Vec<(f64, usize)> = (0..n)
            .map(|g| {
                let bits: Vec<u8> = (0..a).map(|i| (g >> (a - 1 - i) & 1) as u8).collect();
                (Self::level(&bits) * d, g)
            })
            .collect();
        let axis = |x: f64, w: f64, out: &mut Vec<f32>| {
            for i in 0..a {
                let (mut d0, mut d1) = (f64::INFINITY, f64::INFINITY);
                for &(l, g) in &levels {
                    let e = (x - l) * (x - l);
                    if g >> (a - 1 - i) & 1 == 0 {
                        d0 = d0.min(e);
                    } else {
                        d1 = d1.min(e);
                    }
                }
                out.push(((d1 - d0) * w) as f32);
            }
        };
        out.reserve(cells.len() * self.bits());
        for c in cells {
            // BPSK has all its power on one axis; the noise there is half of the
            // complex noise, as on each axis of the other constellations.
            let w = c.weight.max(0.0);
            axis(c.sig.re, w, out);
            if self != Self::Bpsk {
                axis(c.sig.im, w, out);
            }
        }
    }
}

impl std::fmt::Display for Constellation {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Bpsk => "BPSK",
            Self::Qpsk => "QPSK",
            Self::Qam16 => "16-QAM",
            Self::Qam64 => "64-QAM",
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unit_power_gray_and_clean_demap() {
        for cst in Constellation::ALL {
            let m = cst.bits();
            let n = 1usize << m;
            let mut points = Vec::new();
            for v in 0..n {
                let bits: Vec<u8> = (0..m).map(|i| (v >> (m - 1 - i) & 1) as u8).collect();
                let mut out = Vec::new();
                cst.map(&bits, &mut out);
                // The demapper gives the bits back.
                let mut llr = Vec::new();
                cst.demap(
                    &[Cell {
                        sig: out[0],
                        weight: 1.0,
                    }],
                    &mut llr,
                );
                let hard: Vec<u8> = llr.iter().map(|&l| u8::from(l < 0.0)).collect();
                assert_eq!(hard, bits, "{cst}");
                points.push((out[0], v));
            }
            let power: f64 = points.iter().map(|(p, _)| p.norm_sqr()).sum::<f64>() / n as f64;
            assert!((power - 1.0).abs() < 1e-12, "{cst} power {power}");
            // Gray: nearest neighbours differ in one bit.
            let min = points
                .iter()
                .flat_map(|(p, _)| points.iter().map(move |(q, _)| (p - q).norm()))
                .filter(|&d| d > 1e-9)
                .fold(f64::INFINITY, f64::min);
            for (p, v) in &points {
                for (q, w) in &points {
                    if ((p - q).norm() - min).abs() < 1e-9 {
                        assert_eq!((v ^ w).count_ones(), 1, "{cst}");
                    }
                }
            }
        }
    }
}
