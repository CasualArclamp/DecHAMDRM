//! SuperTEST: a slow signalling message on two of the three frequency pilots: the
//! first (375 Hz above the DC carrier, 725 Hz in the audio) and the last (1500 Hz
//! above, 1850 Hz in the audio). The middle one (1475 Hz) stays a plain tone. A
//! test of the idea of the TPS carriers of DVB-T for HamDRM; our own design.
//!
//! The three frequency pilots are continuous tones. The frequency search of all
//! HamDRM receivers needs three tones of about the same power, so the tones stay:
//! the pilot cell P of each OFDM symbol becomes P·(1 + j·0.7·a), a = ±1. The in-phase
//! part is the tone as before; the BPSK symbol a is at 90° to it with half the
//! power of the tone ([`level`]; a carrier with a residual tone, as in deep-space
//! telemetry). The two
//! carriers have the same symbol: the receiver adds them, which gives 3 dB in
//! noise and a second chance when one of them is in a fade.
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
//! The receiver ([`TestCarrier`]) uses the tone of each carrier as its phase
//! reference (the mean of the last symbols), so it reads the message without the
//! channel estimate and without frame synchronisation. The tones must be
//! continuous for that: with a guard interval that gives a phase step at each
//! frame start (see `cellmap`), the reference is wrong for some symbols.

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
/// The amplitude of the BPSK part, in units of the tone: half the power of the
/// tone. The power comes out of the data cells (the transmit level is fixed):
/// with the full power of the tone, the blocks needed about 0.3 dB more.
pub const fn level() -> Real {
    std::f64::consts::FRAC_1_SQRT_2
}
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

/// One of the two carriers of the message.
struct Carrier {
    /// Offset in the symbol's cells, and the carrier number k.
    c: usize,
    k: Real,
    /// Phase advance of the tone from one symbol to the next (see `FrameSync`).
    step: Cplx,
    /// Rotation of the present symbol against the first one.
    phase: Cplx,
    /// The last cells with the rotation removed, newest at the back.
    recent: VecDeque<Cplx>,
}

/// Reads the test message from the demodulated OFDM symbols.
pub struct TestCarrier {
    carriers: Vec<Carrier>,
    n: Real,
    /// For each of the last symbols: the BPSK part, in units of the tone.
    soft: VecDeque<Real>,
    points: VecDeque<Cplx>,
    /// Mean of Im² − (Re − 1)² of the points: 1 with the BPSK part, 0 for plain
    /// pilots.
    presence: Real,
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
        let n = mode.fft_size() as Real;
        let carriers = test_carriers(mode)
            .into_iter()
            .map(|k| {
                let turns = Real::from(k) * mode.guard_len() as Real / n;
                Carrier {
                    c: (k - map.kmin) as usize,
                    k: Real::from(k),
                    step: Cplx::from_polar(1.0, 2.0 * PI * turns.fract()),
                    phase: Cplx::new(1.0, 0.0),
                    recent: VecDeque::new(),
                }
            })
            .collect();
        TestCarrier {
            carriers,
            n,
            soft: VecDeque::new(),
            points: VecDeque::new(),
            presence: 0.0,
            candidate: None,
            next: None,
            misses: 0,
            state: None,
        }
    }

    /// The message is found.
    pub fn active(&self) -> bool {
        self.next.is_some()
    }

    pub fn state(&self) -> Option<TestState> {
        self.state.filter(|_| self.active())
    }

    /// The BPSK part of the last symbols (the two carriers added), as points at ±1
    /// on the real axis (the tone is removed); the imaginary part is the error of
    /// the tone.
    pub fn points(&self) -> Vec<Cplx> {
        self.points.iter().copied().collect()
    }

    /// One OFDM symbol (`cells` as demodulated, `shift` its timing shift). While
    /// the message is found, the BPSK part is removed from the two cells, so the
    /// stages after this one get plain pilots. Returns a message when one ends
    /// here.
    pub fn process(&mut self, cells: &mut [Cplx], shift: i64) -> Option<TestMessage> {
        if self.carriers.iter().any(|c| c.c >= cells.len()) {
            return None;
        }
        // Each carrier has its own reference (the mean of its last symbols); the
        // two add with the weights of a maximum ratio combiner.
        let (mut num, mut den) = (Cplx::new(0.0, 0.0), 0.0);
        let mut refs = [Cplx::new(0.0, 0.0); 2];
        for (car, reference) in self.carriers.iter_mut().zip(&mut refs) {
            // The tone turns by `step` each symbol, and with the symbol window.
            car.phase *=
                car.step * Cplx::from_polar(1.0, 2.0 * PI * car.k * shift as Real / self.n);
            car.phase /= car.phase.norm();
            let u = cells[car.c] * car.phase.conj();
            if car.recent.len() == REF_SYMBOLS {
                *reference = car.recent.iter().sum::<Cplx>() / REF_SYMBOLS as Real;
            }
            car.recent.push_back(u);
            while car.recent.len() > REF_SYMBOLS {
                car.recent.pop_front();
            }
            num += u * reference.conj();
            den += reference.norm_sqr();
        }
        // z = 1 + j·a with the message, 1 for plain pilots.
        let z = if den > 0.0 {
            num / den
        } else {
            Cplx::new(1.0, 0.0)
        };
        let beta = level();
        self.soft.push_back(z.im / beta);
        while self.soft.len() > MSG_SYMBOLS {
            self.soft.pop_front();
        }
        self.points.push_back(Cplx::new(z.im, z.re - 1.0) / beta);
        while self.points.len() > POINTS {
            self.points.pop_front();
        }
        let (im, re) = (
            (z.im / beta).clamp(-3.0, 3.0),
            ((z.re - 1.0) / beta).clamp(-3.0, 3.0),
        );
        self.presence += (im * im - re * re - self.presence) / 64.0;
        if let Some(left) = self.next {
            // Take the BPSK part away: the cells are plain pilots again. The
            // second symbol of a Manchester pair has the sign that the two
            // symbols give together.
            let second = (MSG_SYMBOLS - left) % 2 == 1;
            let d = match self.soft.len().checked_sub(2) {
                Some(i) if second => z.im / beta - self.soft[i],
                _ => z.im,
            };
            let a = if d >= 0.0 { 1.0 } else { -1.0 };
            for (car, reference) in self.carriers.iter_mut().zip(&refs) {
                let part = Cplx::new(0.0, a * beta) * reference;
                cells[car.c] -= part * car.phase;
                // The reference of the next symbols comes from the tone alone.
                if let Some(u) = car.recent.back_mut() {
                    *u -= part;
                }
            }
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
                        if self.misses >= MISSES && self.presence < 0.5 {
                            self.next = None;
                            self.candidate = None;
                        }
                        None
                    }
                }
            }
            None => {
                // The search: a Barker code with at most one error and a good CRC.
                // Then the BPSK part must show in the points, or the same mode and
                // depth must come one message later.
                let (errors, m) = message?;
                let m = m.filter(|_| errors <= 1)?;
                let confirmed = self.candidate.is_some_and(|(c, age)| {
                    age == MSG_SYMBOLS && (c.mode, c.depth) == (m.mode, m.depth)
                });
                self.candidate = Some((m, 0));
                if !confirmed && self.presence < 0.5 {
                    return None;
                }
                self.next = Some(MSG_SYMBOLS);
                self.misses = 0;
                self.state = Some(TestState {
                    message: m,
                    good: 1,
                    expected: 1,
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

/// The carrier numbers of the message: the first and the last frequency pilot.
/// The middle one stays a plain tone.
pub fn test_carriers(mode: crate::params::Mode) -> [i32; 2] {
    let p = crate::tables::freq_pilots(mode);
    [i32::from(p[0].0), i32::from(p[2].0)]
}

/// The TUNE signal of SuperTEST: the three frequency pilots of the OFDM signal
/// and nothing else, with the message on the first and the last one, as in a
/// SuperTEST transmission.
pub struct TuneSignal {
    map: crate::cellmap::CellMap,
    message: [i8; MSG_SYMBOLS],
    /// Number of the next OFDM symbol.
    symbol: usize,
    dc_freq: Real,
    phase: Real,
    gain: Real,
}

impl TuneSignal {
    /// `mode` and `depth` (the code, 0 to 3) go into the message; the frame
    /// offset is 0.
    pub fn new(
        layout: crate::params::Layout,
        mode: u8,
        depth: u8,
        dc_freq: Real,
        rms: Real,
    ) -> Self {
        let message = TestMessage {
            mode,
            depth,
            offset: 0,
        }
        .symbols();
        // The power of the three cells: 1 + 1 + 2·level² ... of a real signal.
        let power = 3.0 + 2.0 * level() * level();
        Self {
            map: crate::cellmap::CellMap::new(layout),
            message,
            symbol: 0,
            dc_freq,
            phase: 0.0,
            gain: rms * (2.0 / power).sqrt(),
        }
    }

    /// Add one OFDM symbol (guard interval and useful part) to `out`.
    pub fn push_symbol(&mut self, out: &mut Vec<f32>) {
        use std::f64::consts::PI;
        let mode = self.map.mode();
        let (n, g) = (mode.fft_size() as i64, mode.guard_len() as i64);
        let s = self.symbol % self.map.symbols_per_frame;
        let a = Real::from(self.message[self.symbol % MSG_SYMBOLS]);
        self.symbol += 1;
        let outer = test_carriers(mode);
        let cells: Vec<(i32, Cplx)> = crate::tables::freq_pilots(mode)
            .iter()
            .map(|&(k, _)| {
                let k = i32::from(k);
                let p = self.map.pilot(s, (k - self.map.kmin) as usize);
                let p = p / p.norm().max(1e-9);
                let m = if outer.contains(&k) {
                    Cplx::new(1.0, a * level())
                } else {
                    Cplx::new(1.0, 0.0)
                };
                (k, p * m)
            })
            .collect();
        let w = 2.0 * PI * self.dc_freq / Real::from(crate::params::SAMPLE_RATE);
        for i in -g..n {
            let mut v = Cplx::new(0.0, 0.0);
            for &(k, c) in &cells {
                v += c * Cplx::from_polar(1.0, 2.0 * PI * Real::from(k) * i as Real / n as Real);
            }
            out.push((v * Cplx::from_polar(self.gain, self.phase)).re as f32);
            self.phase = (self.phase + w) % (2.0 * PI);
        }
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
