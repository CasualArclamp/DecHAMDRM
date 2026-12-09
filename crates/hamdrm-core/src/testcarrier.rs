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
//! Each second message carries one character of the callsign in place of the
//! mode. The modes 12 to 15 do not exist, so the mode bits 11 mark it:
//!
//! | bits | content |
//! |---|---|
//! | 2 | 11 |
//! | 4 | number of the character, 0 to 15 |
//! | 6 | the character: 0 = end of the callsign, 1 to 26 = A to Z, 27 to 36 = 0 to 9, 37 = `/`, 38 = `-` |
//!
//! The characters come in sequence, then the end mark, then the first one again.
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

/// Characters of a callsign in the message, the end mark included.
pub const CALL_CHARS: usize = 16;
/// The end mark in [`TestState::call`].
const CALL_END: u8 = b'\n';

impl TestMessage {
    /// The message with character `index` of `call`; after the last character,
    /// the end mark.
    pub fn call(call: &str, index: usize) -> Self {
        let code = match call.as_bytes().get(index).map(u8::to_ascii_uppercase) {
            Some(c @ b'A'..=b'Z') => c - b'A' + 1,
            Some(c @ b'0'..=b'9') => c - b'0' + 27,
            Some(b'/') => 37,
            Some(b'-') => 38,
            // Other characters go out as a dash; no character is the end.
            Some(_) => 38,
            None => 0,
        };
        Self {
            mode: 12 | (index >> 2 & 3) as u8,
            depth: (index & 3) as u8,
            offset: code,
        }
    }

    /// The messages of a callsign: its characters (15 at most) and the end mark.
    pub fn call_messages(call: &str) -> usize {
        call.len().min(CALL_CHARS - 1) + 1
    }

    /// A callsign message: the number of the character, and the character in
    /// ASCII (the end mark is a line feed). `None` for a mode message.
    pub fn call_char(&self) -> Option<(usize, u8)> {
        if self.mode < 12 {
            return None;
        }
        let c = match self.offset {
            0 => CALL_END,
            c @ 1..=26 => b'A' + c - 1,
            c @ 27..=36 => b'0' + c - 27,
            37 => b'/',
            38 => b'-',
            _ => b'?',
        };
        Some((usize::from(self.mode & 3) << 2 | usize::from(self.depth), c))
    }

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
    /// The characters of the callsign that came, in ASCII; 0 = not yet.
    pub call: [u8; CALL_CHARS],
}

impl TestState {
    fn new(message: TestMessage) -> Self {
        Self {
            message,
            good: 1,
            expected: 1,
            age_symbols: 0,
            call: [0; CALL_CHARS],
        }
    }

    fn set_call_char(&mut self, index: usize, c: u8) {
        // Another character at a place: another station.
        if self.call[index] != 0 && self.call[index] != c {
            self.call = [0; CALL_CHARS];
        }
        self.call[index] = c;
    }

    /// The callsign as far as it came, with `?` for a character that is
    /// missing; `None` before the first character.
    pub fn call_text(&self) -> Option<String> {
        let end = self.call.iter().position(|&c| c == CALL_END);
        let last = self.call.iter().rposition(|&c| c != 0 && c != CALL_END);
        let len = end.unwrap_or(last? + 1);
        if len == 0 {
            return None;
        }
        Some(
            self.call[..len]
                .iter()
                .map(|&c| if c == 0 { '?' } else { char::from(c) })
                .collect(),
        )
    }

    /// The end mark came and no character is missing.
    pub fn call_complete(&self) -> bool {
        self.call
            .iter()
            .position(|&c| c == CALL_END)
            .is_some_and(|end| end > 0 && self.call[..end].iter().all(|&c| c != 0))
    }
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
                        s.age_symbols = 0;
                        self.misses = 0;
                        // A character of the callsign: only the state gets it.
                        if let Some((index, c)) = m.call_char() {
                            s.set_call_char(index, c);
                            return None;
                        }
                        s.message = m;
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
                // The lock starts with a mode message.
                let m = m.filter(|m| errors <= 1 && m.call_char().is_none())?;
                // The next mode message comes two messages later (a character of
                // the callsign is between them).
                let confirmed = self.candidate.is_some_and(|(c, age)| {
                    (age == MSG_SYMBOLS || age == 2 * MSG_SYMBOLS)
                        && (c.mode, c.depth) == (m.mode, m.depth)
                });
                self.candidate = Some((m, 0));
                if !confirmed && self.presence < 0.5 {
                    return None;
                }
                self.next = Some(MSG_SYMBOLS);
                self.misses = 0;
                self.state = Some(TestState::new(m));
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

/// The three carriers of the TUNE signal, Hz above the DC carrier (the frequency
/// pilots: the same frequencies in all modes, `tables::freq_pilots`).
pub const TUNE_HZ: [Real; 3] = [375.0, 1125.0, 1500.0];

/// The TUNE signal of SuperTEST: three continuous tones at the frequency pilots,
/// with the message on the first and the last one. In each OFDM symbol period
/// those two are multiplied by 1 + j·[`level`]·a, as in a SuperTEST transmission,
/// but with smooth steps between the symbols, which keeps the sidebands near
/// the tones.
pub struct TuneSignal {
    /// The mode message, and the messages of the callsign: they alternate.
    message: [i8; MSG_SYMBOLS],
    call: Vec<[i8; MSG_SYMBOLS]>,
    plain: bool,
    /// Samples in an OFDM symbol.
    symbol_len: usize,
    /// Number of the next OFDM symbol, and of the next sample.
    symbol: usize,
    sample: usize,
    /// The phases of the tones at sample 0.
    phases: [Real; 3],
    /// The phase of the fourth tone of the 4 kHz layout (`tables::high_pilot`).
    high: Option<Real>,
    dc_freq: Real,
    gain: Real,
}

impl TuneSignal {
    /// `mode` and `depth` (the code, 0 to 3) go into the message; the frame
    /// offset is 0. Each second message has a character of `call`.
    pub fn new(
        layout: crate::params::Layout,
        mode: u8,
        depth: u8,
        call: &str,
        dc_freq: Real,
        rms: Real,
    ) -> Self {
        use std::f64::consts::PI;
        let message = TestMessage {
            mode,
            depth,
            offset: 0,
        }
        .symbols();
        let pilots = crate::tables::freq_pilots(layout.mode);
        // The power of the three tones: 1 + 1 + 1 and the message part. The
        // filter on the message takes a part of its power: the mean of a², with
        // the steps of `push_symbol`.
        let step = |x: Real| x - (2.0 * PI * x).sin() / (2.0 * PI);
        let mut part = 0.0;
        for n in 0..MSG_SYMBOLS {
            let (a, after) = (
                Real::from(message[n]),
                Real::from(message[(n + 1) % MSG_SYMBOLS]),
            );
            // From the centre of symbol n to the centre of the next one.
            for i in 0..64 {
                let v = a + (after - a) * step((Real::from(i) + 0.5) / 64.0);
                part += v * v / (64 * MSG_SYMBOLS) as Real;
            }
        }
        let high = crate::tables::high_pilot(layout.mode, layout.bandwidth)
            .map(|(_, p)| 2.0 * PI * Real::from(p) / 1024.0);
        let tones = if high.is_some() { 4.0 } else { 3.0 };
        let power = tones + 2.0 * level() * level() * part;
        Self {
            message,
            call: (0..TestMessage::call_messages(call))
                .map(|i| TestMessage::call(call, i).symbols())
                .collect(),
            plain: false,
            symbol_len: layout.mode.symbol_len(),
            symbol: 0,
            sample: 0,
            phases: std::array::from_fn(|i| 2.0 * PI * Real::from(pilots[i].1) / 1024.0),
            high,
            dc_freq,
            gain: rms * (2.0 / power).sqrt(),
        }
    }

    /// Three plain tones, without the message (the level stays as it is).
    pub fn set_plain(&mut self, plain: bool) {
        self.plain = plain;
    }

    /// Add one OFDM symbol period to `out`.
    pub fn push_symbol(&mut self, out: &mut Vec<f32>) {
        // Message 0, 2, 4 ...: the mode; 1, 3, 5 ...: the callsign.
        let at = |n: usize| {
            let message = n / MSG_SYMBOLS;
            Real::from(if message.is_multiple_of(2) {
                self.message[n % MSG_SYMBOLS]
            } else {
                self.call[message / 2 % self.call.len()][n % MSG_SYMBOLS]
            })
        };
        let (before, a, after) = (
            at(self.symbol.max(1) - 1),
            at(self.symbol),
            at(self.symbol + 1),
        );
        self.symbol += 1;
        let rate = Real::from(crate::params::SAMPLE_RATE);
        // The message goes through a Hann filter of one symbol: a sharp step
        // between two symbols has sidebands over the whole band. The step is
        // then x − sin(2πx)/2π over a half symbol on each side. The sidebands
        // stay in ±2 symbol rates (75 Hz in mode B) of the tone; the centre of
        // a symbol has the full value.
        let half = self.symbol_len / 2;
        let step = |x: Real| x - (2.0 * PI * x).sin() / (2.0 * PI);
        for i in 0..self.symbol_len {
            let a = if i < half {
                before + (a - before) * step(0.5 + (i as Real + 0.5) / (2 * half) as Real)
            } else if i >= self.symbol_len - half {
                let x = (i + half - self.symbol_len) as Real + 0.5;
                a + (after - a) * step(x / (2 * half) as Real)
            } else {
                a
            };
            let m = Cplx::new(1.0, if self.plain { 0.0 } else { a * level() });
            // The tones repeat after one second.
            let t = (self.sample % crate::params::SAMPLE_RATE as usize) as Real / rate;
            self.sample += 1;
            let mut v = 0.0;
            for (i, (f, p)) in TUNE_HZ.iter().zip(self.phases).enumerate() {
                let tone = Cplx::from_polar(1.0, 2.0 * PI * (self.dc_freq + f) * t + p);
                v += if i == 1 { tone.re } else { (tone * m).re };
            }
            if let Some(p) = self.high {
                let f = self.dc_freq + crate::tables::HIGH_PILOT_HZ;
                v += (2.0 * PI * f * t + p).cos();
            }
            out.push((self.gain * v) as f32);
        }
    }
}

/// Where the tune reader measures the power of an OFDM signal, Hz above the DC
/// carrier: at zeros of its window around the tones, or far from them.
const TUNE_PROBE_HZ: [Real; 4] = [750.0, 1875.0, 2062.5, 2250.0];
/// [`TuneReader::fill`] below this: tones and no OFDM signal.
const TUNE_FILL: Real = 0.6;
/// Samples between two values of the tune reader, and the length of its window.
const TUNE_HOP: usize = 32;
const TUNE_WINDOW: usize = 256;
/// Values that the tune reader keeps: 7.8 s, more than four messages of the
/// longest symbol.
const TUNE_KEEP: usize = 11_700;
/// Values that the reader needs for a try (2.6 s).
const TUNE_START: usize = 3900;
/// The phase reference is the mean of the middle tone over this number of
/// values before and after.
const TUNE_REF: usize = 16;
/// Values at each end of a symbol that the reader does not use.
const TUNE_EDGE: usize = 3;
/// Values between two tries to read the message (0.4 s).
const TUNE_EVERY: usize = 600;
/// Tries without a message before the reader drops its state.
const TUNE_MISSES: u32 = 4;

/// Reads the SuperTEST message from a TUNE signal ([`TuneSignal`]), where the
/// OFDM receiver finds no symbol timing.
///
/// - The middle tone has no message: it is the phase reference, so a frequency
///   error has no effect.
/// - The symbol length and the symbol timing are the pair for which the sums
///   of the message part over the symbols are largest.
/// - The message repeats, so its copies are added. The Barker code and the CRC
///   find the message. The first message needs two tries with the same result.
pub struct TuneReader {
    /// The last [`TUNE_WINDOW`] samples.
    recent: VecDeque<Cplx>,
    /// The phase of the mixer that moves the DC carrier to 0 Hz.
    phase: Real,
    /// Samples taken in, and the tone tables (the tones repeat after 128 samples).
    count: usize,
    tones: [Vec<Cplx>; 3],
    /// Two places between and after the tones, where an OFDM signal has data.
    probes: [Vec<Cplx>; 4],
    /// The mean power at the tones and at each probe (0.2 s).
    tone_power: Real,
    probe_power: [Real; 4],
    window: Vec<Real>,
    /// The last values of the three tones, and the sum of the middle one.
    z: VecDeque<[Cplx; 3]>,
    mid: Cplx,
    /// The outer tones against the middle tone, one value in [`TUNE_HOP`] samples.
    y: VecDeque<[Cplx; 2]>,
    since: usize,
    /// The symbol lengths to try, in values of `y`.
    lengths: Vec<Real>,
    points: Vec<Cplx>,
    /// The message of the last try.
    candidate: Option<TestMessage>,
    state: Option<TestState>,
    misses: u32,
}

impl Default for TuneReader {
    fn default() -> Self {
        Self::new()
    }
}

impl TuneReader {
    pub fn new() -> Self {
        use crate::params::{Guard, Mode, SAMPLE_RATE};
        use std::f64::consts::PI;
        let tones = TUNE_HZ.map(|f| {
            (0..128)
                .map(|i| Cplx::from_polar(1.0, -2.0 * PI * f * i as Real / Real::from(SAMPLE_RATE)))
                .collect()
        });
        let probes = TUNE_PROBE_HZ.map(|f| {
            (0..256)
                .map(|i| Cplx::from_polar(1.0, -2.0 * PI * f * i as Real / Real::from(SAMPLE_RATE)))
                .collect()
        });
        let mut lengths: Vec<usize> = Mode::ALL
            .iter()
            .flat_map(|m| Guard::ALL.iter().filter_map(|&g| m.with_guard(g)))
            .map(Mode::symbol_len)
            .collect();
        lengths.sort_unstable();
        lengths.dedup();
        Self {
            recent: VecDeque::new(),
            phase: 0.0,
            count: 0,
            tones,
            probes,
            tone_power: 0.0,
            probe_power: [0.0; 4],
            window: (0..TUNE_WINDOW)
                .map(|i| 0.5 - 0.5 * (2.0 * PI * (i as Real + 0.5) / TUNE_WINDOW as Real).cos())
                .collect(),
            z: VecDeque::new(),
            mid: Cplx::new(0.0, 0.0),
            y: VecDeque::new(),
            since: 0,
            lengths: lengths
                .into_iter()
                .map(|l| l as Real / TUNE_HOP as Real)
                .collect(),
            points: Vec::new(),
            candidate: None,
            state: None,
            misses: 0,
        }
    }

    /// Forget the signal.
    pub fn reset(&mut self) {
        self.candidate = None;
        self.recent.clear();
        self.z.clear();
        self.mid = Cplx::new(0.0, 0.0);
        self.y.clear();
        self.since = 0;
        self.points.clear();
        self.state = None;
        self.misses = 0;
    }

    pub fn state(&self) -> Option<TestState> {
        self.state
    }

    /// The power between the tones against the power at the tones: near 0 for
    /// three tones alone (a TUNE signal), near 1 for an OFDM signal and for
    /// noise.
    pub fn fill(&self) -> Real {
        if self.tone_power > 0.0 {
            // The strongest place: a channel with a dip at one of them (and not
            // at the tones) must not look like tones alone.
            self.probe_power.iter().copied().fold(0.0, Real::max) / self.tone_power
        } else {
            1.0
        }
    }

    /// The input is three tones and no OFDM signal.
    pub fn tones_only(&self) -> bool {
        self.fill() < TUNE_FILL
    }

    /// The message part of the last symbols, as [`TestCarrier::points`] gives it.
    pub fn points(&self) -> &[Cplx] {
        &self.points
    }

    /// Take in samples; the DC carrier is at about `dc_hz` (a few hertz of error
    /// have no effect, and the value can change). `true` when the state changed.
    pub fn push(&mut self, samples: &[Cplx], dc_hz: Real) -> bool {
        let mut changed = false;
        let w = 2.0 * PI * dc_hz / Real::from(crate::params::SAMPLE_RATE);
        for &s in samples {
            self.recent
                .push_back(s * Cplx::from_polar(1.0, -self.phase));
            self.phase = (self.phase + w) % (2.0 * PI);
            if self.recent.len() > TUNE_WINDOW {
                self.recent.pop_front();
            }
            self.count += 1;
            if !self.count.is_multiple_of(TUNE_HOP) || self.recent.len() < TUNE_WINDOW {
                continue;
            }
            let first = self.count - TUNE_WINDOW;
            let mut z = [Cplx::new(0.0, 0.0); 3];
            let mut probe = [Cplx::new(0.0, 0.0); 4];
            for (i, (&x, &w)) in self.recent.iter().zip(&self.window).enumerate() {
                let x = x * w;
                for (z, tone) in z.iter_mut().zip(&self.tones) {
                    *z += x * tone[(first + i) % 128];
                }
                for (z, tone) in probe.iter_mut().zip(&self.probes) {
                    *z += x * tone[(first + i) % 256];
                }
            }
            let tone = z.iter().map(|z| z.norm_sqr()).sum::<Real>() / 3.0;
            self.tone_power += (tone - self.tone_power) / 300.0;
            for (p, z) in self.probe_power.iter_mut().zip(probe) {
                *p += (z.norm_sqr() - *p) / 300.0;
            }
            // The middle tone has no message: its mean over 33 values (22 ms) is
            // the phase reference of the value in the centre.
            self.z.push_back(z);
            self.mid += z[1];
            if self.z.len() > 2 * TUNE_REF + 1 {
                self.mid -= self.z.pop_front().map_or(Cplx::new(0.0, 0.0), |z| z[1]);
            }
            if self.z.len() <= 2 * TUNE_REF {
                continue;
            }
            let centre = self.z[TUNE_REF];
            let reference = self.mid.conj();
            self.y
                .push_back([centre[0] * reference, centre[2] * reference]);
            if self.y.len() > TUNE_KEEP {
                self.y.pop_front();
            }
            self.since += 1;
            if self.since >= TUNE_EVERY && self.y.len() >= TUNE_START {
                self.since = 0;
                changed |= self.read();
            }
        }
        changed
    }

    /// Try to read the message from the values kept.
    fn read(&mut self) -> bool {
        let before = self.state;
        let found = self.find();
        match found {
            Some((message, chars)) => {
                self.misses = 0;
                let mut state = match self.state {
                    Some(s) if s.message == message => TestState {
                        good: s.good + 1,
                        expected: s.expected + 1,
                        ..s
                    },
                    _ => TestState::new(message),
                };
                for (index, c) in chars {
                    state.set_call_char(index, c);
                }
                self.state = Some(state);
            }
            None => {
                self.misses += 1;
                if self.misses >= TUNE_MISSES {
                    self.state = None;
                    self.points.clear();
                } else if let Some(s) = self.state.as_mut() {
                    s.expected += 1;
                }
            }
        }
        self.state != before
    }

    /// The mode message, and the characters of the callsign.
    fn find(&mut self) -> Option<(TestMessage, Vec<(usize, u8)>)> {
        let n = self.y.len();
        // The mean of each tone against the middle one: the message has no mean.
        let mut mean = [Cplx::new(0.0, 0.0); 2];
        for y in &self.y {
            mean[0] += y[0];
            mean[1] += y[1];
        }
        let power = (mean[0].norm_sqr() + mean[1].norm_sqr()) / (n * n) as Real;
        // Tones with a constant phase against the middle one only: then the
        // mean is a large part of the values.
        let total = self
            .y
            .iter()
            .map(|y| y[0].norm_sqr() + y[1].norm_sqr())
            .sum::<Real>()
            / n as Real;
        if power <= 0.1 * total {
            return None;
        }
        // The two tones added: 1 + j·level·a. Sums from the start.
        let mut sums = Vec::with_capacity(n + 1);
        let mut acc = Cplx::new(0.0, 0.0);
        sums.push(acc);
        for y in &self.y {
            acc += (y[0] * mean[0].conj() + y[1] * mean[1].conj()) / (power * n as Real);
            sums.push(acc);
        }
        let symbol = |len: Real, start: usize, i: usize| -> Cplx {
            // Not the ends: the window of a value there has a part of the
            // symbol before or after.
            let a = start + (i as Real * len).round() as usize + TUNE_EDGE;
            let b = start + ((i + 1) as Real * len).round() as usize - TUNE_EDGE;
            (sums[b] - sums[a]) / (b - a) as Real
        };
        // The symbol length and the timing with the largest message part.
        let mut best = (0.0, 0.0, 0);
        for &len in &self.lengths {
            let count = (n as Real / len) as usize - 1;
            for start in 0..len.ceil() as usize {
                let m = (0..count)
                    .map(|i| symbol(len, start, i).im.abs())
                    .sum::<Real>()
                    / count as Real;
                if m > best.0 {
                    best = (m, len, start);
                }
            }
        }
        let (strength, len, start) = best;
        // The message part is `level` of the tone.
        if !(0.4 * level()..2.0 * level()).contains(&strength) {
            return None;
        }
        let count = (n as Real / len) as usize - 1;
        let cells: Vec<Cplx> = (0..count).map(|i| symbol(len, start, i)).collect();
        // The mode message comes each second message: add its copies, for each
        // place where it can start.
        let parse = |sum: &[Real]| -> Option<TestMessage> {
            let bits: Vec<u8> = (0..MSG_BITS)
                .map(|j| u8::from(sum[2 * j] < sum[2 * j + 1]))
                .collect();
            match TestMessage::parse(&bits) {
                (0, m) => m,
                _ => None,
            }
        };
        let period = 2 * MSG_SYMBOLS;
        let mut chars = Vec::new();
        let found = (0..period.min(count.saturating_sub(MSG_SYMBOLS - 1))).find_map(|p| {
            let mut sum = [0.0; MSG_SYMBOLS];
            for copy in cells[p..].chunks(period) {
                // Complete copies only.
                if copy.len() >= MSG_SYMBOLS {
                    for (s, c) in sum.iter_mut().zip(copy) {
                        *s += c.im;
                    }
                }
            }
            let m = parse(&sum).filter(|m| m.call_char().is_none())?;
            // The messages between the copies: characters of the callsign.
            let first = (p + MSG_SYMBOLS) % period;
            for slot in cells[first..].chunks(period) {
                if slot.len() >= MSG_SYMBOLS {
                    let im: Vec<Real> = slot[..MSG_SYMBOLS].iter().map(|c| c.im).collect();
                    chars.extend(parse(&im).and_then(|m| m.call_char()));
                }
            }
            Some(m)
        });
        // The first message: the same one in two tries, one after the other.
        let known = self.state.is_some_and(|s| Some(s.message) == found);
        let again = found.is_some() && self.candidate == found;
        self.candidate = found;
        let found = found.filter(|_| known || again);
        let found = found?;
        self.points = cells
            .iter()
            .rev()
            .take(2 * MSG_SYMBOLS)
            .map(|c| Cplx::new(c.im, c.re - 1.0) / level())
            .collect();
        Some((found, chars))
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
