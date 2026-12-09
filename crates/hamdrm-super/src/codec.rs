//! One code block: payload bytes ⇄ cells.
//!
//! Sender: payload → BCH parity → LDPC parity → bit interleaver → Gray mapping.
//! Receiver: soft demapping → bit de-interleaver → LDPC (layered min-sum, stops when
//! all checks are good) → BCH (removes the few errors an LDPC decode can leave, and
//! says if the block is good).
//!
//! The bit interleaver is the DVB-S2 one (EN 302 307-1 §5.3.3): the block is written
//! into as many columns as a cell has bits and read row by row, so the bits of one
//! cell are 16 200 / m bits apart in the code and each column keeps one bit level.

use decsat_fec::{Bch, LdpcCode, LdpcDecoder};

use crate::{BLOCK_BITS, Cell, Cplx, Modcod};

/// LLR steps for each LLR unit at the decoder input (`decsat-fec` recommends 4).
const LLR_SCALE: f32 = 4.0;

/// The default limit of LDPC iterations for one block.
pub const DEFAULT_ITERATIONS: usize = 50;

/// Encoder of one [`Modcod`].
pub struct Encoder {
    modcod: Modcod,
    bch: Bch,
    ldpc: LdpcCode,
}

impl Encoder {
    pub fn new(modcod: Modcod) -> Self {
        let p = modcod.params();
        Encoder {
            modcod,
            bch: Bch::new(p.frame, p.t, p.n_bch),
            ldpc: LdpcCode::new(p.ldpc_table()),
        }
    }

    pub fn modcod(&self) -> Modcod {
        self.modcod
    }

    /// Encode [`Modcod::payload_bytes`] bytes into [`Modcod::cells`] cells, appended
    /// to `out`.
    pub fn encode(&self, payload: &[u8], out: &mut Vec<Cplx>) {
        let p = self.modcod.params();
        assert_eq!(payload.len() * 8, p.k_bch, "payload length");
        let mut frame = vec![0u8; BLOCK_BITS / 8];
        frame[..payload.len()].copy_from_slice(payload);
        scramble(&mut frame[..payload.len()]);
        self.bch.encode(&mut frame[..p.n_bch / 8]);
        let (info, parity) = frame.split_at_mut(p.n_bch / 8);
        self.ldpc.encode(info, parity);

        let m = self.modcod.constellation.bits();
        let rows = BLOCK_BITS / m;
        let bit = |i: usize| (frame[i / 8] >> (7 - i % 8)) & 1;
        let mut bits = Vec::with_capacity(BLOCK_BITS);
        for r in 0..rows {
            for c in 0..m {
                bits.push(bit(c * rows + r));
            }
        }
        self.modcod.constellation.map(&bits, out);
    }
}

/// Energy dispersal: XOR the payload with the sequence of the DVB-S2 baseband
/// scrambler (EN 302 307-1 §5.2.4: 1 + x¹⁴ + x¹⁵, start value 100101010000000).
/// Without it a payload of equal bytes (a short block and its zero padding) gives
/// a code word that is almost all zeros: almost all cells are then the same point,
/// the OFDM symbols have very large peaks, and the receiver does not decode.
/// The same call removes the sequence.
fn scramble(payload: &mut [u8]) {
    let mut reg: u16 = 0b000_0000_1010_1001; // bit i = stage i + 1
    for byte in payload {
        for bit in (0..8).rev() {
            let out = ((reg >> 13) ^ (reg >> 14)) & 1;
            reg = ((reg << 1) | out) & 0x7FFF;
            *byte ^= (out as u8) << bit;
        }
    }
}

/// The result of a block decode.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Decoded {
    /// The payload, when the BCH code accepted the block.
    pub payload: Option<Vec<u8>>,
    /// LDPC iterations used (0 for a block that came in clean).
    pub iterations: usize,
    /// All LDPC parity checks were good.
    pub converged: bool,
    /// Bits the BCH code corrected.
    pub bch_corrected: usize,
}

/// Decoder of one [`Modcod`]; it keeps its working memory between blocks.
pub struct Decoder {
    modcod: Modcod,
    bch: Bch,
    ldpc: LdpcDecoder,
    llr: Vec<f32>,
    quantized: Vec<i8>,
}

impl Decoder {
    pub fn new(modcod: Modcod) -> Self {
        let p = modcod.params();
        Decoder {
            modcod,
            bch: Bch::new(p.frame, p.t, p.n_bch),
            ldpc: LdpcDecoder::new(LdpcCode::new(p.ldpc_table())),
            llr: Vec::new(),
            quantized: vec![0; BLOCK_BITS],
        }
    }

    pub fn modcod(&self) -> Modcod {
        self.modcod
    }

    /// Decode the [`Modcod::cells`] cells of one block with at most `max_iterations`
    /// LDPC iterations. A good block stops early, so the limit only costs time on
    /// blocks that need it.
    pub fn decode(&mut self, cells: &[Cell], max_iterations: usize) -> Decoded {
        assert_eq!(cells.len(), self.modcod.cells(), "cells of one block");
        let p = self.modcod.params();
        let m = self.modcod.constellation.bits();
        let rows = BLOCK_BITS / m;
        self.llr.clear();
        self.modcod.constellation.demap(cells, &mut self.llr);
        // Row r, column c of the interleaver is code bit c·rows + r.
        for r in 0..rows {
            for c in 0..m {
                let l = self.llr[r * m + c] * LLR_SCALE;
                self.quantized[c * rows + r] = l.round().clamp(-127.0, 127.0) as i8;
            }
        }
        let mut info = vec![0u8; p.n_bch / 8];
        let outcome = self.ldpc.decode(&self.quantized, &mut info, max_iterations);
        let bch = self.bch.decode(&mut info);
        Decoded {
            payload: bch.is_ok().then(|| {
                let mut payload = info[..p.k_bch / 8].to_vec();
                scramble(&mut payload);
                payload
            }),
            iterations: outcome.iterations,
            converged: outcome.converged,
            bch_corrected: bch.unwrap_or(0),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Constellation;

    fn payload(n: usize, seed: u32) -> Vec<u8> {
        let mut x = seed.wrapping_mul(2_654_435_761).wrapping_add(12_345);
        (0..n)
            .map(|_| {
                x ^= x << 13;
                x ^= x >> 17;
                x ^= x << 5;
                x as u8
            })
            .collect()
    }

    #[test]
    fn every_modcod_decodes_a_clean_block() {
        for cst in Constellation::ALL {
            for (num, den) in Modcod::RATES {
                let mc = Modcod::new(cst, num, den).expect("a short code");
                let data = payload(mc.payload_bytes(), u32::from(num) * 100 + u32::from(den));
                let mut cells = Vec::new();
                Encoder::new(mc).encode(&data, &mut cells);
                assert_eq!(cells.len(), mc.cells());
                let rx: Vec<Cell> = cells
                    .iter()
                    .map(|&sig| Cell { sig, weight: 10.0 })
                    .collect();
                let d = Decoder::new(mc).decode(&rx, DEFAULT_ITERATIONS);
                assert_eq!(d.payload.as_deref(), Some(&data[..]), "{mc}");
                assert_eq!(d.iterations, 0, "{mc}");
            }
        }
    }

    #[test]
    fn erased_cells_are_filled_by_the_code() {
        // A fifth of the cells is lost (weight 0), as in a deep fade.
        let mc = Modcod::new(Constellation::Qpsk, 1, 2).unwrap();
        let data = payload(mc.payload_bytes(), 7);
        let mut cells = Vec::new();
        Encoder::new(mc).encode(&data, &mut cells);
        let rx: Vec<Cell> = cells
            .iter()
            .enumerate()
            .map(|(i, &sig)| Cell {
                sig,
                weight: if i % 5 == 0 { 0.0 } else { 10.0 },
            })
            .collect();
        let d = Decoder::new(mc).decode(&rx, DEFAULT_ITERATIONS);
        assert_eq!(d.payload.as_deref(), Some(&data[..]));
        assert!(d.iterations > 0);
    }
}
