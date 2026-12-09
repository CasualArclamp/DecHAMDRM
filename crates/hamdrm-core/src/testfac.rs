//! SuperTEST: a FAC in BPSK. A test; our own design, only DecHAMDRM reads it.
//!
//! The HamDRM FAC has 48 bits in 45 cells of 4-QAM (convolutional code, rate 3/5).
//! BPSK in the same 45 cells has room for 45 coded bits only, so the block must
//! be smaller: here it has 20 bits. The gain comes from the smaller block and
//! from the decoder (it compares the cells with all 2²⁰ code words), not from
//! BPSK as such: a 4-QAM cell is two BPSK cells.
//!
//! | bits | content |
//! |---|---|
//! | 4 | number of the frame in a cycle of 10 frames |
//! | 1 | spectrum occupancy (0 = 2.3 kHz, 1 = 2.5 kHz) |
//! | 7 | frames 0 to 8: this character of the label; frame 9: SuperHAMDRM mode (4 bits), interleaver depth code (2 bits), 0 |
//! | 8 | DRM CRC-8 of the 12 bits before it, with 4 zero bits in front |
//!
//! The frame numbers 13, 14 and 15 say that the guard interval changes after 2,
//! 1 or 0 more frames; the 7 bits are then the code of the new guard interval
//! (`Fac::guard_note`).
//!
//! The code is a linear (45, 20) code with a generator matrix from a fixed
//! random sequence. The cells are ±1 on the real axis (plain BPSK: a rotation
//! by π/4 gives nothing in OFDM, where each carrier has its own phase).

use crate::params::Bandwidth;
use crate::tables::NUM_FAC_CELLS;
use crate::{Cplx, Real};
use decdrm_core::fec::qam::EqCell;
use std::sync::OnceLock;

/// Frames in a cycle.
pub const CYCLE: u8 = 10;
const K: usize = 20;
/// The CRC of a FAC with the 4 kHz layout is that of 2.5 kHz with these bits
/// changed.
const FOUR_CRC: u32 = 0x5A;

/// The content of one BPSK FAC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TestFac {
    /// Frame in the cycle, 0 to 9.
    pub index: u8,
    pub bandwidth: Bandwidth,
    /// 7 bits: a label character (frames 0 to 8) or mode and depth (frame 9).
    pub payload: u8,
}

/// The code words of the low and of the high 10 information bits.
fn tables() -> &'static (Vec<u64>, Vec<u64>) {
    static T: OnceLock<(Vec<u64>, Vec<u64>)> = OnceLock::new();
    T.get_or_init(|| {
        // xorshift64 with a fixed start: the rows of the generator matrix.
        let mut x = 0x9E37_79B9_7F4A_7C15u64;
        let rows: Vec<u64> = (0..K)
            .map(|_| {
                x ^= x << 13;
                x ^= x >> 7;
                x ^= x << 17;
                x >> (64 - NUM_FAC_CELLS)
            })
            .collect();
        let half = |rows: &[u64]| -> Vec<u64> {
            let mut t = vec![0u64; 1 << rows.len()];
            for i in 1..t.len() {
                t[i] = t[i & (i - 1)] ^ rows[i.trailing_zeros() as usize];
            }
            t
        };
        (half(&rows[..K / 2]), half(&rows[K / 2..]))
    })
}

fn codeword(info: u32) -> u64 {
    let (lo, hi) = tables();
    lo[(info & 0x3FF) as usize] ^ hi[(info >> 10) as usize]
}

impl TestFac {
    /// The mode and depth payload of frame 9.
    pub fn mode_payload(mode: u8, depth: u8) -> u8 {
        (mode & 15) << 3 | (depth & 3) << 1
    }

    /// The 20 information bits, CRC included.
    fn info(&self) -> u32 {
        let word = u32::from(self.index & 15) << 8
            | u32::from(self.bandwidth != Bandwidth::Narrow) << 7
            | u32::from(self.payload & 127);
        let bits: Vec<u8> = (0..16).map(|i| (word >> (15 - i) & 1) as u8).collect();
        // The 4 kHz layout has no bit of its own: it has another CRC.
        let mask = if self.bandwidth == Bandwidth::Four {
            FOUR_CRC
        } else {
            0
        };
        word << 8 | u32::from(crate::fac::crc8(&bits)) ^ mask
    }

    fn from_info(info: u32) -> Option<Self> {
        let word = info >> 8;
        let four = TestFac {
            index: (word >> 8) as u8,
            bandwidth: Bandwidth::Four,
            payload: (word & 127) as u8,
        };
        if word >> 7 & 1 == 1 && four.info() == info {
            return (four.index < CYCLE || four.index >= 13).then_some(four);
        }
        let fac = TestFac {
            index: (word >> 8) as u8,
            bandwidth: if word >> 7 & 1 == 1 {
                Bandwidth::Wide
            } else {
                Bandwidth::Narrow
            },
            payload: (word & 127) as u8,
        };
        ((fac.index < CYCLE || fac.index >= 13) && fac.info() == info).then_some(fac)
    }

    /// The 45 FAC cells.
    pub fn encode(&self) -> Vec<Cplx> {
        let cw = codeword(self.info());
        (0..NUM_FAC_CELLS)
            .map(|i| Cplx::new(if cw >> i & 1 == 0 { 1.0 } else { -1.0 }, 0.0))
            .collect()
    }

    /// The most likely code word for these cells; `None` if its CRC is bad.
    pub fn decode(cells: &[EqCell]) -> Option<Self> {
        if cells.len() != NUM_FAC_CELLS {
            return None;
        }
        // The cost of a code word is the sum of the soft values at its 1 bits;
        // one table for each byte of the word.
        let mut part = [[0.0 as Real; 256]; 6];
        for (g, table) in part.iter_mut().enumerate() {
            for v in 1..256usize {
                let bit = v.trailing_zeros() as usize;
                let soft = cells.get(8 * g + bit).map_or(0.0, |c| c.sig.re * c.chan);
                table[v] = table[v & (v - 1)] + soft;
            }
        }
        let (lo, hi) = tables();
        let (mut best, mut best_cost) = (0u32, Real::INFINITY);
        for (h, &ch) in hi.iter().enumerate() {
            for (l, &cl) in lo.iter().enumerate() {
                let cw = ch ^ cl;
                let cost: Real = (0..6)
                    .map(|g| part[g][(cw >> (8 * g) & 255) as usize])
                    .sum();
                if cost < best_cost {
                    best_cost = cost;
                    best = (h << 10 | l) as u32;
                }
            }
        }
        Self::from_info(best)
    }
}

/// Collects the label and the mode from the frames of a cycle.
#[derive(Debug, Clone, Default)]
pub struct TestFacAssembler {
    chars: [Option<u8>; 9],
    /// Mode and interleaver depth code.
    pub mode: Option<(u8, u8)>,
}

impl TestFacAssembler {
    pub fn push(&mut self, fac: &TestFac) {
        if fac.index < 9 {
            self.chars[usize::from(fac.index)] = Some(fac.payload);
        } else if fac.index == 9 {
            self.mode = Some((fac.payload >> 3, fac.payload >> 1 & 3));
        }
    }

    /// The label, when all its characters are known.
    pub fn label(&self) -> Option<String> {
        self.chars
            .iter()
            .map(|c| c.map(|c| c as char))
            .collect::<Option<Vec<char>>>()
            .map(|v| v.into_iter().filter(|&c| c != '\0').collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_and_distance() {
        let fac = TestFac {
            index: 9,
            bandwidth: Bandwidth::Wide,
            payload: TestFac::mode_payload(11, 2),
        };
        let mut cells: Vec<EqCell> = fac
            .encode()
            .into_iter()
            .map(|sig| EqCell { sig, chan: 1.0 })
            .collect();
        assert_eq!(TestFac::decode(&cells), Some(fac));
        // Three cells with the wrong sign: the decoder corrects them.
        for i in [3, 17, 40] {
            cells[i].sig = -cells[i].sig;
        }
        assert_eq!(TestFac::decode(&cells), Some(fac));
        // The least distance of the code.
        let (lo, hi) = tables();
        let d = hi
            .iter()
            .flat_map(|h| lo.iter().map(move |l| (h ^ l).count_ones()))
            .filter(|&w| w > 0)
            .min()
            .unwrap();
        assert!(d >= 7, "least distance {d}");
    }
}
