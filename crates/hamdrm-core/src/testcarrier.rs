//! SuperTEST: a slow signalling message on the middle frequency pilot (1125 Hz above
//! the DC carrier, 1475 Hz in the audio). A test of the idea of a DVB-T TPS carrier
//! for HamDRM; our own design.
//!
//! The three frequency pilots are continuous tones. The frequency search of all
//! HamDRM receivers needs three tones of about the same power, so the tone stays:
//! the pilot cell P of each OFDM symbol becomes P·(1 + j·a), a = ±1. The in-phase
//! part is the tone as before; the BPSK symbol a is at 90° to it with the same
//! power (a carrier with a residual tone, as in deep-space telemetry).
//!
//! One bit is two OFDM symbols in Manchester code: bit 0 is (+1, −1), bit 1 is
//! (−1, +1). The BPSK part then has no mean, so a receiver that takes the cell as
//! a pilot sees an error that goes away in its averages. The bit rate is half the
//! symbol rate: 18.75 bit/s with the HamDRM guard of modes A and B.
//!
//! A message is 30 bits (60 symbols: 4 frames in modes A and B, 3 in mode E) and
//! starts with a frame:
//!
//! | bits | content |
//! |---|---|
//! | 13 | Barker code 1111100110101 |
//! | 4 | SuperHAMDRM mode (index in the ladder) |
//! | 2 | interleaver depth code (1, 2, 4, 8 groups) |
//! | 6 | the frame of the group in which this message starts |
//! | 5 | CRC-5 (x⁵ + x² + 1) of the 12 bits before it |
//!
//! The receiver ([`TestCarrier`]) uses the tone of the carrier itself as the phase
//! reference (the mean of the last symbols), so it reads the message without the
//! channel estimate and without frame synchronisation.

use crate::cellmap::CellMap;
use crate::{Cplx, Real};
use std::collections::VecDeque;
use std::f64::consts::PI;

/// Bits in a message.
pub const MSG_BITS: usize = 30;
/// OFDM symbols in a message.
pub const MSG_SYMBOLS: usize = 2 * MSG_BITS;
const BARKER: [u8; 13] = [1, 1, 1, 1, 1, 0, 0, 1, 1, 0, 1, 0, 1];
/// Symbols in the mean that gives the phase reference.
const REF_SYMBOLS: usize = 8;
/// Expected messages in a row that did not come before the carrier counts as gone.
const MISSES: usize = 5;
/// Points kept for the constellation plot.
const POINTS: usize = 240;

/// The content of a message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TestMessage {
    /// SuperHAMDRM mode, 0 to 15.
    pub mode: u8,
    /// Interleaver depth code, 0 to 3 (`hamdrm_super::DEPTHS`).
    pub depth: u8,
    /// The frame of the group in which the message starts, 0 to 63.
    pub offset: u8,
}

fn crc5(bits: &[u8]) -> u8 {
    let mut reg = 0x1Fu8;
    for &b in bits {
        let top = (reg >> 4 & 1) ^ b;
        reg = (reg << 1) & 0x1F;
        if top == 1 {
            reg ^= 0x05;
        }
    }
    reg
}

impl TestMessage {
    /// The 30 bits of the message.
    pub fn bits(&self) -> [u8; MSG_BITS] {
        let mut out = [0u8; MSG_BITS];
        out[..13].copy_from_slice(&BARKER);
        let word = u16::from(self.mode & 15) << 8
            | u16::from(self.depth & 3) << 6
            | u16::from(self.offset & 63);
        for i in 0..12 {
            out[13 + i] = (word >> (11 - i) & 1) as u8;
        }
        let crc = crc5(&out[13..25]);
        for i in 0..5 {
            out[25 + i] = crc >> (4 - i) & 1;
        }
        out
    }

    /// The BPSK symbols (±1) of the message, Manchester coded.
    pub fn symbols(&self) -> [i8; MSG_SYMBOLS] {
        let mut out = [0i8; MSG_SYMBOLS];
        for (i, b) in self.bits().into_iter().enumerate() {
            let a = if b == 0 { 1 } else { -1 };
            out[2 * i] = a;
            out[2 * i + 1] = -a;
        }
        out
    }

    /// Read 30 bits: the errors in the Barker code, and the message when its CRC
    /// is good.
    pub fn parse(bits: &[u8]) -> (usize, Option<Self>) {
        let errors = bits.iter().zip(&BARKER).filter(|(a, b)| a != b).count();
        let crc = bits[25..30].iter().fold(0u8, |a, &b| a << 1 | b);
        if bits.len() != MSG_BITS || crc5(&bits[13..25]) != crc {
            return (errors, None);
        }
        let word = bits[13..25]
            .iter()
            .fold(0u16, |a, &b| a << 1 | u16::from(b));
        (
            errors,
            Some(TestMessage {
                mode: (word >> 8) as u8,
                depth: (word >> 6 & 3) as u8,
                offset: (word & 63) as u8,
            }),
        )
    }
}

/// What the receiver knows about the test carrier.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TestState {
    /// The last good message.
    pub message: TestMessage,
    /// Good messages and expected messages since the carrier was found.
    pub good: u32,
    pub expected: u32,
    /// OFDM symbols since the last good message.
    pub age_symbols: usize,
}

/// Reads the test carrier from the demodulated OFDM symbols.
pub struct TestCarrier {
    /// Carrier offset (index in the symbol's cells) and its number k.
    c: usize,
    k: Real,
    n: Real,
    /// Phase advance of the tone from one symbol to the next (see `FrameSync`).
    step: Cplx,
    /// Rotation of the present symbol against the first one.
    phase: Cplx,
    /// The last cells with the rotation removed, newest at the back.
    recent: VecDeque<Cplx>,
    /// For each of the last symbols: the BPSK part, in units of the tone.
    soft: VecDeque<Real>,
    points: VecDeque<Cplx>,
    /// A message with a good CRC that still needs a second one to confirm it, and
    /// the symbols since it.
    candidate: Option<(TestMessage, usize)>,
    /// The carrier is found: symbols to the end of the next message.
    next: Option<usize>,
    misses: usize,
    state: Option<TestState>,
}

impl TestCarrier {
    pub fn new(map: &CellMap) -> Self {
        let mode = map.mode();
        // The middle one of the three frequency pilots.
        let k = i32::from(crate::tables::freq_pilots(mode)[1].0);
        let n = mode.fft_size() as Real;
        let turns = Real::from(k) * mode.guard_len() as Real / n;
        TestCarrier {
            c: (k - map.kmin) as usize,
            k: Real::from(k),
            n,
            step: Cplx::from_polar(1.0, 2.0 * PI * turns.fract()),
            phase: Cplx::new(1.0, 0.0),
            recent: VecDeque::new(),
            soft: VecDeque::new(),
            points: VecDeque::new(),
            candidate: None,
            next: None,
            misses: 0,
            state: None,
        }
    }

    /// The carrier is found (two messages in a row agreed).
    pub fn active(&self) -> bool {
        self.next.is_some()
    }

    pub fn state(&self) -> Option<TestState> {
        self.state.filter(|_| self.active())
    }

    /// The BPSK part of the last symbols, as points at ±1 on the real axis (the
    /// tone is removed); the imaginary part is the error of the tone.
    pub fn points(&self) -> Vec<Cplx> {
        self.points.iter().copied().collect()
    }

    /// One OFDM symbol (`cells` as demodulated, `shift` its timing shift). While
    /// the carrier is found, the BPSK part is removed from the cell, so the stages
    /// after this one get a plain pilot. Returns a message when one ends here.
    pub fn process(&mut self, cells: &mut [Cplx], shift: i64) -> Option<TestMessage> {
        let r = *cells.get(self.c)?;
        // The tone turns by `step` each symbol, and with the symbol window.
        self.phase *= self.step * Cplx::from_polar(1.0, 2.0 * PI * self.k * shift as Real / self.n);
        self.phase /= self.phase.norm();
        let u = r * self.phase.conj();
        let reference = if self.recent.len() == REF_SYMBOLS {
            self.recent.iter().sum::<Cplx>() / REF_SYMBOLS as Real
        } else {
            Cplx::new(0.0, 0.0)
        };
        self.recent.push_back(u);
        while self.recent.len() > REF_SYMBOLS {
            self.recent.pop_front();
        }
        // z = 1 + j·a for a clean test carrier, 1 for a plain pilot.
        let z = if reference.norm_sqr() > 0.0 {
            u / reference
        } else {
            Cplx::new(1.0, 0.0)
        };
        self.soft.push_back(z.im);
        while self.soft.len() > MSG_SYMBOLS {
            self.soft.pop_front();
        }
        self.points.push_back(Cplx::new(z.im, z.re - 1.0));
        while self.points.len() > POINTS {
            self.points.pop_front();
        }
        if self.active() {
            // Take the BPSK part away: the cell is a plain pilot again.
            let a = if z.im >= 0.0 { 1.0 } else { -1.0 };
            cells[self.c] = r - Cplx::new(0.0, a) * reference * self.phase;
        }
        if let Some(s) = self.state.as_mut() {
            s.age_symbols += 1;
        }
        if let Some((_, age)) = self.candidate.as_mut() {
            *age += 1;
        }
        let message = self.read();
        match self.next.as_mut() {
            Some(left) => {
                *left -= 1;
                if *left > 0 {
                    return None;
                }
                *left = MSG_SYMBOLS;
                let s = self.state.as_mut()?;
                s.expected += 1;
                // Where a message must end, the CRC alone is enough.
                match message.and_then(|m| m.1) {
                    Some(m) => {
                        s.good += 1;
                        s.message = m;
                        s.age_symbols = 0;
                        self.misses = 0;
                        Some(m)
                    }
                    None => {
                        self.misses += 1;
                        if self.misses >= MISSES {
                            self.next = None;
                            self.candidate = None;
                        }
                        None
                    }
                }
            }
            None => {
                // The search: a Barker code with at most one error and a good CRC,
                // then the same mode and depth one message later.
                let (errors, m) = message?;
                let m = m.filter(|_| errors <= 1)?;
                let confirmed = self.candidate.is_some_and(|(c, age)| {
                    age == MSG_SYMBOLS && (c.mode, c.depth) == (m.mode, m.depth)
                });
                self.candidate = Some((m, 0));
                if !confirmed {
                    return None;
                }
                self.next = Some(MSG_SYMBOLS);
                self.misses = 0;
                self.state = Some(TestState {
                    message: m,
                    good: 2,
                    expected: 2,
                    age_symbols: 0,
                });
                Some(m)
            }
        }
    }

    /// The message that ends with the newest symbol.
    fn read(&self) -> Option<(usize, Option<TestMessage>)> {
        if self.soft.len() < MSG_SYMBOLS {
            return None;
        }
        let mut bits = [0u8; MSG_BITS];
        for (i, b) in bits.iter_mut().enumerate() {
            // Manchester: bit 0 is (+1, −1).
            *b = u8::from(self.soft[2 * i] - self.soft[2 * i + 1] < 0.0);
        }
        Some(TestMessage::parse(&bits))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn message_round_trip() {
        for (mode, depth, offset) in [(0, 0, 0), (3, 1, 12), (11, 3, 47), (15, 2, 63)] {
            let m = TestMessage {
                mode,
                depth,
                offset,
            };
            assert_eq!(TestMessage::parse(&m.bits()), (0, Some(m)));
            let mut bad = m.bits();
            bad[20] ^= 1;
            assert_eq!(TestMessage::parse(&bad).1, None);
            // Manchester: no mean.
            assert_eq!(m.symbols().iter().map(|&a| i32::from(a)).sum::<i32>(), 0);
        }
    }
}
