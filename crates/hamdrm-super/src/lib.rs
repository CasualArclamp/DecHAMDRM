//! SuperHAMDRM: stronger coded modulation for the HamDRM OFDM signal.
//!
//! The OFDM signal, its pilots and its FAC stay those of HamDRM (`hamdrm-core`). This
//! crate replaces what goes into the MSC cells: in place of the K = 7 convolutional
//! multilevel code there is an LDPC code with an outer BCH code, bit-interleaved onto
//! Gray-mapped BPSK, QPSK, 16-QAM or 64-QAM (BICM).
//!
//! The codes are the DVB-S2 and DVB-S2X short codes (16 200 bits, EN 302 307-1 §5.3
//! and EN 302 307-2), from our DVB-S2 receiver DecSAT (`decsat-fec`): its encoder and
//! its layered min-sum decoder. The decoder stops when all parity checks are good, so
//! a clean block costs one or two iterations and only a bad block uses the full budget.
//!
//! One code block is [`BLOCK_BITS`] bits: 16 200 BPSK cells, 8 100 QPSK cells, 4 050
//! 16-QAM cells or 2 700 64-QAM cells. A block goes over several OFDM frames; the
//! framing is not part of this crate yet (see `docs/DESIGN.md`, *SuperHAMDRM*).

pub mod codec;
pub mod frame;
pub mod map;

pub use codec::{Decoded, Decoder, Encoder};
pub use frame::{DEPTHS, GroupDecoder, GroupEncoder, GroupLayout, GroupResult};
pub use map::Constellation;

use decsat_core::{CodeRate, FecFrame};
use decsat_fec::FecParams;

/// Bits in one LDPC code block.
pub const BLOCK_BITS: usize = 16_200;

/// A complex sample.
pub type Cplx = num_complex::Complex<f64>;

/// One equalised cell: `sig` is the received cell divided by the channel, and
/// `weight` is |H|²/σ², the signal-to-noise ratio of this cell. A cell that was not
/// received has the weight 0.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Cell {
    pub sig: Cplx,
    pub weight: f64,
}

/// A constellation with a code rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Modcod {
    pub constellation: Constellation,
    /// The name of the code in the standard, for example (1, 4). The true rate of a
    /// short code is lower: see [`Modcod::payload_bits`].
    pub rate: (u16, u16),
}

impl Modcod {
    /// All code rates of the short codes, from the strongest.
    pub const RATES: [(u16, u16); 17] = [
        (1, 4),
        (11, 45),
        (4, 15),
        (14, 45),
        (1, 3),
        (2, 5),
        (1, 2),
        (7, 15),
        (8, 15),
        (26, 45),
        (3, 5),
        (2, 3),
        (32, 45),
        (3, 4),
        (4, 5),
        (5, 6),
        (8, 9),
    ];

    pub fn new(constellation: Constellation, num: u16, den: u16) -> Option<Self> {
        let m = Modcod {
            constellation,
            rate: (num, den),
        };
        m.params_checked().map(|_| m)
    }

    fn params_checked(&self) -> Option<FecParams> {
        FecParams::new(
            FecFrame::Short,
            CodeRate {
                num: self.rate.0,
                den: self.rate.1,
            },
        )
    }

    pub(crate) fn params(&self) -> FecParams {
        self.params_checked().expect("checked in Modcod::new")
    }

    /// Payload bits of one block (the BCH message).
    pub fn payload_bits(&self) -> usize {
        self.params().k_bch
    }

    /// Payload bytes of one block.
    pub fn payload_bytes(&self) -> usize {
        self.payload_bits() / 8
    }

    /// Cells of one block.
    pub fn cells(&self) -> usize {
        BLOCK_BITS / self.constellation.bits()
    }

    /// Payload bits for each cell.
    pub fn efficiency(&self) -> f64 {
        self.payload_bits() as f64 / self.cells() as f64
    }
}

/// The modes of SuperHAMDRM, from the most robust to the fastest. The index in this
/// list is the mode number on the air (group header and FAC extension byte); new
/// modes go at the end. Thresholds are Es/N0 on AWGN (`docs/DESIGN.md`).
pub const LADDER: [Modcod; 12] = {
    use Constellation::*;
    const fn m(constellation: Constellation, num: u16, den: u16) -> Modcod {
        Modcod {
            constellation,
            rate: (num, den),
        }
    }
    [
        m(Bpsk, 1, 4),  // 0.19 bit/cell, -6.25 dB
        m(Qpsk, 1, 4),  // 0.38, -3.25 dB
        m(Qpsk, 1, 3),  // 0.65, -0.75 dB
        m(Qpsk, 1, 2),  // 0.87, 0.75 dB
        m(Qpsk, 3, 5),  // 1.18, 3.0 dB
        m(Qpsk, 2, 3),  // 1.31, 3.25 dB
        m(Qam16, 1, 2), // 1.74, 6.0 dB
        m(Qam16, 3, 5), // 2.36, 8.25 dB
        m(Qam16, 3, 4), // 2.89, 10.25 dB
        m(Qam64, 3, 5), // 3.54, 12.75 dB
        m(Qam64, 3, 4), // 4.34, 15.5 dB
        m(Qam64, 5, 6), // 4.87, 17.0 dB
    ]
};

/// The SNR from which each mode of [`LADDER`] works through the whole modem, dB:
/// white noise, mode B at 2.5 kHz, SNR in 2.5 kHz (`docs/DESIGN.md`, *The ladder and
/// the groups*). Mode 5 was not measured: its figure is the threshold of the code
/// plus the 1.7 dB of the pilots and the guard interval. On a fading HF channel the
/// modes need 3 to 5 dB more (*Fading tests*).
pub const THRESHOLD_DB: [f64; 12] = [
    -2.5, -1.5, 0.5, 2.0, 4.5, 5.0, 7.0, 9.5, 11.5, 14.0, 17.0, 18.5,
];

impl std::fmt::Display for Modcod {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} {}/{}", self.constellation, self.rate.0, self.rate.1)
    }
}
