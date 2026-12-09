//! Groups: code blocks in a whole number of OFDM frames.
//!
//! The MSC cells of an OFDM frame (`n_mux` of them) are the transport. A **group** is
//! `frames` OFDM frames and holds
//!
//! - **data cells**: 8 100 of them (16 200 for BPSK), which is one BPSK or QPSK block,
//!   two 16-QAM blocks or three 64-QAM blocks. A group is thus 6.4 s (QPSK and up) or
//!   12.4 s (BPSK) in mode B at 2.5 kHz;
//! - **header cells**: all the other cells of the group, at least [`MIN_HEADER`].
//!
//! The data cells go through a cell interleaver over the whole group, so a fade of
//! some frames is spread over all blocks of the group as erasures.
//!
//! **Interleaver over groups.** A group is 6.4 s, and a slow fade can take a large part
//! of it. With a depth of D groups (2, 4 or 8; 1 is off) the data cells go through a
//! convolutional interleaver, as the long interleaver of DRM does over frames (ES 201
//! 980 §7.6): the data cell in slot s of a group is sent s mod D groups later. The
//! cells of one code block are then spread evenly over D groups, and D − 1 more
//! groups end a transmission. The header cells are not delayed.
//!
//! The header cells are spread evenly through the group. They carry one 7-bit word
//! (5 bits mode number, 2 bits interleaver depth) in a first-order Reed-Muller code of length
//! 64, repeated to fill the cells and scrambled. The receiver adds all repeats and
//! decodes the word with a fast Hadamard transform. With hundreds of cells this works
//! far below the threshold of the most robust mode. The header gives the receiver
//!
//! - the start of the group (it tries each OFDM frame as the first one),
//! - the mode, when the FAC does not decode,
//! - the noise level, because the header cells are known after the decode.
//!
//! Our own design; the idea of a strongly coded header in front of the code block is
//! that of the DVB-S2 PLHEADER.

use crate::codec::{Decoded, Decoder, Encoder};
use crate::{Cell, Constellation, Cplx, LADDER, Modcod};
use std::collections::VecDeque;

/// The least number of header cells in a group.
pub const MIN_HEADER: usize = 64;
/// Length of the header code word.
const WORD: usize = 64;
/// Header metric (share of the energy in the best code word) to accept a group
/// start. Noise alone gives about 0.1; a header at the threshold of the most robust
/// mode gives about 0.5.
const ACCEPT: f64 = 0.3;
/// Header metric to keep a lock on the expected position.
const KEEP: f64 = 0.15;
/// Groups with a bad header in a row before the lock is given up.
const MISSES: usize = 3;

/// The scrambling bit of header cell `j` (a 16-bit LFSR, x¹⁶ + x¹⁴ + x¹³ + x¹¹ + 1).
fn scramble_bits(n: usize) -> Vec<u8> {
    let mut lfsr: u16 = 0xACE1;
    (0..n)
        .map(|_| {
            let bit = (lfsr ^ (lfsr >> 2) ^ (lfsr >> 3) ^ (lfsr >> 5)) & 1;
            lfsr = (lfsr >> 1) | (bit << 15);
            (lfsr & 1) as u8
        })
        .collect()
}

/// Bit `i` of the Reed-Muller RM(1, 6) code word of the 7-bit `word`: bit 6 of the
/// word inverts all, bits 0 to 5 select the Walsh function.
fn rm_bit(word: u8, i: usize) -> u8 {
    let walsh = ((word as usize & 63) & i).count_ones() as u8 & 1;
    walsh ^ (word >> 6 & 1)
}

/// Where the cells of a group are, for one mode and one OFDM layout.
#[derive(Debug, Clone)]
pub struct GroupLayout {
    pub mode: usize,
    pub modcod: Modcod,
    /// MSC cells in an OFDM frame.
    pub n_mux: usize,
    /// OFDM frames in a group.
    pub frames: usize,
    /// Code blocks in a group.
    pub blocks: usize,
    /// Positions (in the group) of the header cells.
    header: Vec<u32>,
    /// Position of the data cell with the code index i (interleaver included).
    data: Vec<u32>,
    /// Positions of the data cells in the order of the air: slot s.
    slots: Vec<u32>,
    /// The slot of the data cell with the code index i.
    slot_of: Vec<u32>,
    scramble: Vec<u8>,
}

impl GroupLayout {
    /// The layout of ladder mode `mode` on frames of `n_mux` MSC cells.
    pub fn new(mode: usize, n_mux: usize) -> Option<Self> {
        let modcod = *LADDER.get(mode)?;
        let data_cells = Self::data_cells(modcod.constellation);
        let frames = Self::frames_for(modcod.constellation, n_mux)?;
        let total = frames * n_mux;
        let n_header = total - data_cells;
        // Header cell j sits at ⌊j·total / n_header⌋: evenly through the group.
        let header: Vec<u32> = (0..n_header)
            .map(|j| (j * total / n_header) as u32)
            .collect();
        let mut is_header = vec![false; total];
        header.iter().for_each(|&p| is_header[p as usize] = true);
        let slots: Vec<u32> = (0..total as u32)
            .filter(|&p| !is_header[p as usize])
            .collect();
        debug_assert_eq!(slots.len(), data_cells);
        // The interleaver: code cell i goes to slot (a·i) mod D, with a near D/φ and
        // coprime to D. Neighbours in the code are then far apart at every scale.
        let mut a = (data_cells as f64 * 0.618_034) as usize | 1;
        while gcd(a, data_cells) != 1 {
            a += 2;
        }
        let slot_of: Vec<u32> = (0..data_cells)
            .map(|i| ((a * i) % data_cells) as u32)
            .collect();
        let data = slot_of.iter().map(|&s| slots[s as usize]).collect();
        Some(GroupLayout {
            mode,
            modcod,
            n_mux,
            frames,
            blocks: data_cells / modcod.cells(),
            header,
            data,
            slots,
            slot_of,
            scramble: scramble_bits(n_header),
        })
    }

    /// Data cells of a group with this constellation.
    pub const fn data_cells(c: Constellation) -> usize {
        match c {
            Constellation::Bpsk => 16_200,
            _ => 8_100,
        }
    }

    /// OFDM frames of a group with this constellation.
    pub fn frames_for(c: Constellation, n_mux: usize) -> Option<usize> {
        (n_mux >= 64).then(|| (Self::data_cells(c) + MIN_HEADER).div_ceil(n_mux))
    }

    /// Cells in a group.
    pub fn cells(&self) -> usize {
        self.frames * self.n_mux
    }

    pub fn header_cells(&self) -> usize {
        self.header.len()
    }

    /// Payload bytes of a group: [`Self::blocks`] blocks.
    pub fn payload_bytes(&self) -> usize {
        self.blocks * self.modcod.payload_bytes()
    }

    /// The header cell j as sent.
    fn header_cell(&self, j: usize, word: u8) -> Cplx {
        let bit = rm_bit(word, j % WORD) ^ self.scramble[j];
        // BPSK on the diagonal: the same peak power on both axes as the data.
        let v = if bit == 0 { 1.0 } else { -1.0 };
        Cplx::new(v, v) * std::f64::consts::FRAC_1_SQRT_2
    }
}

fn gcd(a: usize, b: usize) -> usize {
    if b == 0 { a } else { gcd(b, a % b) }
}

/// The interleaver depths (groups) that the header can name.
pub const DEPTHS: [usize; 4] = [1, 2, 4, 8];

/// The header word of a mode and an interleaver depth.
fn header_word(mode: usize, depth: usize) -> u8 {
    let code = DEPTHS.iter().position(|&d| d == depth).unwrap_or(0) as u8;
    (mode as u8 & 0x1F) | code << 5
}

/// The mode of a header word.
fn word_mode(word: u8) -> usize {
    (word & 0x1F) as usize
}

/// The interleaver depth of a header word.
fn word_depth(word: u8) -> usize {
    DEPTHS[(word >> 5 & 3) as usize]
}

/// The cell in slot `s` of the branches that have no data yet (the first groups of
/// a transmission): a fixed pattern of QPSK points.
fn filler(s: usize) -> Cplx {
    let x = (s as u32).wrapping_mul(0x9E37_79B1) ^ 0x5bd1_e995;
    let x = (x ^ x >> 15).wrapping_mul(0x85EB_CA6B);
    let v = std::f64::consts::FRAC_1_SQRT_2;
    Cplx::new(
        if x & 0x1_0000 == 0 { v } else { -v },
        if x & 0x2_0000 == 0 { v } else { -v },
    )
}

/// Makes the MSC cells of groups.
pub struct GroupEncoder {
    layout: GroupLayout,
    enc: Encoder,
    depth: usize,
    /// The data cells (by slot) of the last `depth − 1` groups, newest at the back.
    history: VecDeque<Vec<Cplx>>,
}

impl GroupEncoder {
    pub fn new(mode: usize, n_mux: usize) -> Option<Self> {
        Self::with_depth(mode, n_mux, 1)
    }

    /// With an interleaver over `depth` groups (one of [`DEPTHS`]).
    pub fn with_depth(mode: usize, n_mux: usize, depth: usize) -> Option<Self> {
        let layout = GroupLayout::new(mode, n_mux)?;
        DEPTHS.contains(&depth).then(|| GroupEncoder {
            enc: Encoder::new(layout.modcod),
            layout,
            depth,
            history: VecDeque::new(),
        })
    }

    /// The interleaver depth, groups. A transmission ends with `depth − 1` more
    /// groups (of any payload), which carry the delayed cells of the last groups.
    pub fn depth(&self) -> usize {
        self.depth
    }

    pub fn layout(&self) -> &GroupLayout {
        &self.layout
    }

    /// Encode [`GroupLayout::payload_bytes`] bytes into the MSC cells of
    /// [`GroupLayout::frames`] OFDM frames (one after the other in the result).
    pub fn encode(&mut self, payload: &[u8]) -> Vec<Cplx> {
        let l = &self.layout;
        assert_eq!(payload.len(), l.payload_bytes(), "payload of one group");
        let mut coded = Vec::with_capacity(l.data.len());
        for block in payload.chunks_exact(l.modcod.payload_bytes()) {
            self.enc.encode(block, &mut coded);
        }
        let mut out = vec![Cplx::new(0.0, 0.0); l.cells()];
        if self.depth == 1 {
            for (i, &c) in coded.iter().enumerate() {
                out[l.data[i] as usize] = c;
            }
        } else {
            let mut now = vec![Cplx::new(0.0, 0.0); coded.len()];
            for (i, &c) in coded.iter().enumerate() {
                now[l.slot_of[i] as usize] = c;
            }
            // Slot s carries the cell of the group that was s mod depth groups ago.
            for (s, &p) in l.slots.iter().enumerate() {
                let back = s % self.depth;
                out[p as usize] = if back == 0 {
                    now[s]
                } else if back <= self.history.len() {
                    self.history[self.history.len() - back][s]
                } else {
                    filler(s)
                };
            }
            self.history.push_back(now);
            while self.history.len() >= self.depth {
                self.history.pop_front();
            }
        }
        let word = header_word(l.mode, self.depth);
        for (j, &p) in l.header.iter().enumerate() {
            out[p as usize] = l.header_cell(j, word);
        }
        out
    }
}

/// One received group.
#[derive(Debug, Clone)]
pub struct GroupResult {
    pub mode: usize,
    /// The interleaver depth, groups.
    pub depth: usize,
    /// The payload of each block; `None` for a block that did not decode. Empty for
    /// the first `depth − 1` groups after the lock: no group is complete yet.
    pub blocks: Vec<Option<Vec<u8>>>,
    /// LDPC iterations of each block.
    pub iterations: Vec<usize>,
    /// Share of the header energy in the decoded header word (0 to 1).
    pub header_metric: f64,
    /// The mean signal-to-noise ratio of the cells, from the header, dB.
    pub snr_db: f64,
    /// OFDM frames of the group that were not received.
    pub lost_frames: usize,
}

/// A header test on a candidate group.
struct HeaderFit {
    word: u8,
    metric: f64,
    /// Noise power in units of the cell weights: weight / noise = |H|²/σ².
    noise: f64,
}

/// Finds the groups in a stream of OFDM frames and decodes them.
///
/// Push the MSC cells of every OFDM frame in order with [`Self::push`]; a frame that
/// was not received is `None`. The cell weights need a common scale only (|H|² will
/// do): the noise level comes from the header.
pub struct GroupDecoder {
    n_mux: usize,
    /// The last frames, newest at the back.
    frames: VecDeque<Option<Vec<Cell>>>,
    /// One layout for each group length (BPSK, and all others).
    probes: Vec<GroupLayout>,
    /// When locked: the layout, and the frames until the current group is complete.
    lock: Option<(GroupLayout, usize)>,
    /// The interleaver depth of the signal.
    depth: usize,
    /// The data cells (by slot, weights over the noise) of the last `depth` groups,
    /// newest at the back.
    history: VecDeque<Vec<Cell>>,
    misses: usize,
    decoder: Option<Decoder>,
    /// The limit of LDPC iterations for a block.
    pub max_iterations: usize,
    /// The mode that the FAC named, when it decoded.
    hint: Option<usize>,
    /// Locks made by [`Self::sync`].
    synced: usize,
    /// Frames since the end of the last group with a good header.
    since: usize,
}

impl GroupDecoder {
    pub fn new(n_mux: usize) -> Self {
        // Mode 0 is BPSK, mode 1 is QPSK: the two group lengths.
        let probes: Vec<GroupLayout> = [0, 1]
            .into_iter()
            .filter_map(|m| GroupLayout::new(m, n_mux))
            .collect();
        GroupDecoder {
            n_mux,
            frames: VecDeque::new(),
            probes,
            lock: None,
            depth: 1,
            history: VecDeque::new(),
            misses: 0,
            decoder: None,
            max_iterations: 100,
            hint: None,
            synced: 0,
            since: 0,
        }
    }

    /// MSC cells in a frame.
    pub fn n_mux(&self) -> usize {
        self.n_mux
    }

    /// The mode of the present lock.
    pub fn mode(&self) -> Option<usize> {
        self.lock.as_ref().map(|(l, _)| l.mode)
    }

    /// Tell the decoder the mode that the FAC named. It is used when a header word
    /// is not clear.
    pub fn set_hint(&mut self, mode: Option<usize>) {
        self.hint = mode.filter(|&m| m < LADDER.len());
    }

    /// Group timing from another source (the SuperTEST message): the frame that
    /// comes with the next [`Self::push`] is frame `frame` of a group (counted from
    /// 0; a number past the end of the group is in a later group) of this mode and
    /// interleaver depth.
    ///
    /// Without a lock this makes one. With a lock at another place it replaces
    /// the lock only if the last header was bad; a lock that agrees is kept
    /// through bad headers.
    pub fn sync(&mut self, mode: usize, depth: usize, frame: usize) {
        let Some(layout) = GroupLayout::new(mode, self.n_mux) else {
            return;
        };
        if !DEPTHS.contains(&depth) {
            return;
        }
        // Pushes up to and with the last frame of the group.
        let left = layout.frames - frame % layout.frames;
        match &self.lock {
            Some((l, have)) if l.mode == mode && *have == left && self.depth == depth => {
                self.misses = 0;
            }
            Some(_) if self.misses == 0 => {}
            _ => {
                self.lock = Some((layout, left));
                self.depth = depth;
                self.history.clear();
                self.misses = 0;
                self.synced += 1;
            }
        }
    }

    /// Locks that [`Self::sync`] made.
    pub fn synced(&self) -> usize {
        self.synced
    }

    /// Forget the lock and the stored frames (the signal was lost).
    pub fn reset(&mut self) {
        self.frames.clear();
        self.lock = None;
        self.misses = 0;
        self.history.clear();
    }

    /// The next OFDM frame; returns a group when this frame completes one.
    pub fn push(&mut self, frame: Option<&[Cell]>) -> Option<GroupResult> {
        let frame = frame.filter(|f| f.len() == self.n_mux);
        self.frames.push_back(frame.map(<[Cell]>::to_vec));
        let longest = self.probes.iter().map(|p| p.frames).max().unwrap_or(1);
        while self.frames.len() > longest {
            self.frames.pop_front();
        }
        // A group of the other length can start where the last group ended (the
        // sender changed between a BPSK mode and another mode).
        self.since += 1;
        if let Some((locked, _)) = &self.lock {
            for i in 0..self.probes.len() {
                let probe = &self.probes[i];
                if probe.frames == locked.frames || probe.frames != self.since {
                    continue;
                }
                let Some(cells) = self.last_frames(probe.frames) else {
                    continue;
                };
                let fit = Self::fit_header(probe, &cells);
                if fit.metric < ACCEPT || !self.accepts(fit.word, probe) {
                    continue;
                }
                let layout = GroupLayout::new(word_mode(fit.word), self.n_mux)?;
                self.lock = Some((layout.clone(), layout.frames));
                self.depth = word_depth(fit.word);
                self.history.clear();
                self.misses = 0;
                self.since = 0;
                return Some(self.decode(&layout, &cells, &fit));
            }
        }
        if let Some((layout, left)) = self.lock.as_mut() {
            *left -= 1;
            if *left > 0 {
                return None;
            }
            *left = layout.frames;
            let layout = layout.clone();
            let Some(cells) = self.last_frames(layout.frames) else {
                if self.depth == 1 {
                    return None;
                }
                // A lost group is still a step of the interleaver: its cells are
                // erasures in the groups that it has a part of.
                let cells = vec![Cell::default(); layout.cells()];
                let fit = HeaderFit {
                    word: header_word(layout.mode, self.depth),
                    metric: 0.0,
                    noise: 1.0,
                };
                return Some(self.decode(&layout, &cells, &fit));
            };
            let fit = Self::fit_header(&layout, &cells);
            let good = fit.metric >= KEEP && self.accepts(fit.word, &layout);
            if good {
                self.misses = 0;
                self.since = 0;
            } else {
                self.misses += 1;
                if self.misses >= MISSES {
                    self.lock = None;
                    self.misses = 0;
                    self.history.clear();
                    return None;
                }
            }
            // A new mode of the same group length takes effect at once.
            let layout = if good && word_mode(fit.word) != layout.mode {
                let new = GroupLayout::new(word_mode(fit.word), self.n_mux)?;
                self.lock = Some((new.clone(), new.frames));
                self.history.clear();
                new
            } else {
                layout
            };
            if good && word_depth(fit.word) != self.depth {
                self.depth = word_depth(fit.word);
                self.history.clear();
            }
            return Some(self.decode(&layout, &cells, &fit));
        }
        // Not locked: is a group complete with this frame?
        for i in 0..self.probes.len() {
            let probe = &self.probes[i];
            let Some(cells) = self.last_frames(probe.frames) else {
                continue;
            };
            let fit = Self::fit_header(probe, &cells);
            if fit.metric < ACCEPT || !self.accepts(fit.word, probe) {
                continue;
            }
            let layout = GroupLayout::new(word_mode(fit.word), self.n_mux)?;
            self.lock = Some((layout.clone(), layout.frames));
            self.depth = word_depth(fit.word);
            self.history.clear();
            self.misses = 0;
            self.since = 0;
            return Some(self.decode(&layout, &cells, &fit));
        }
        None
    }

    /// A header word is a mode of the ladder with the group length of `probe`.
    fn accepts(&self, word: u8, probe: &GroupLayout) -> bool {
        LADDER.get(word_mode(word)).is_some_and(|m| {
            GroupLayout::data_cells(m.constellation)
                == GroupLayout::data_cells(probe.modcod.constellation)
        })
    }

    /// The cells of the last `n` frames; lost frames are cells of weight 0. Frames
    /// from before the first stored one count as lost (the receiver came in after
    /// the start of the group). `None` when more than half of the frames are lost.
    fn last_frames(&self, n: usize) -> Option<Vec<Cell>> {
        let have = self.frames.len().min(n);
        let mut cells = vec![Cell::default(); (n - have) * self.n_mux];
        cells.reserve(have * self.n_mux);
        let mut lost = n - have;
        for f in self.frames.iter().skip(self.frames.len() - have) {
            match f {
                Some(f) => cells.extend_from_slice(f),
                None => {
                    lost += 1;
                    cells.resize(cells.len() + self.n_mux, Cell::default());
                }
            }
        }
        (2 * lost <= n).then_some(cells)
    }

    /// Decode the header word of a candidate group and measure its noise.
    fn fit_header(layout: &GroupLayout, cells: &[Cell]) -> HeaderFit {
        let diag = Cplx::new(1.0, -1.0) * std::f64::consts::FRAC_1_SQRT_2;
        // Fold all repeats onto the 64 code positions (maximum-ratio sum).
        let mut acc = [0.0f64; WORD];
        for (j, &p) in layout.header.iter().enumerate() {
            let c = cells[p as usize];
            let v = (c.sig * diag).re * c.weight;
            acc[j % WORD] += if layout.scramble[j] == 0 { v } else { -v };
        }
        // Fast Hadamard transform: output k is the correlation with Walsh function k.
        let mut h = 1;
        while h < WORD {
            for i in (0..WORD).step_by(2 * h) {
                for k in i..i + h {
                    let (a, b) = (acc[k], acc[k + h]);
                    acc[k] = a + b;
                    acc[k + h] = a - b;
                }
            }
            h *= 2;
        }
        let energy: f64 = acc.iter().map(|v| v * v).sum();
        let (best, peak) = acc
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
            .map_or((0, 0.0), |(i, &v)| (i, v));
        let word = best as u8 | if peak < 0.0 { 0x40 } else { 0 };
        let metric = if energy > 0.0 {
            peak * peak / energy
        } else {
            0.0
        };
        // The noise: what is left of the header cells without the decoded word.
        let (mut noise, mut count) = (0.0, 0usize);
        for (j, &p) in layout.header.iter().enumerate() {
            let c = cells[p as usize];
            if c.weight > 0.0 {
                noise += (c.sig - layout.header_cell(j, word)).norm_sqr() * c.weight;
                count += 1;
            }
        }
        HeaderFit {
            word,
            metric,
            noise: if count > 0 { noise / count as f64 } else { 1.0 },
        }
    }

    fn decode(&mut self, layout: &GroupLayout, cells: &[Cell], fit: &HeaderFit) -> GroupResult {
        if self.decoder.as_ref().map(Decoder::modcod) != Some(layout.modcod) {
            self.decoder = Some(Decoder::new(layout.modcod));
        }
        let noise = fit.noise.max(1e-12);
        // The data cells by slot, with the weight over the noise of this group.
        let now: Vec<Cell> = layout
            .slots
            .iter()
            .map(|&p| {
                let c = cells[p as usize];
                Cell {
                    sig: c.sig,
                    weight: c.weight / noise,
                }
            })
            .collect();
        self.history.push_back(now);
        while self.history.len() > self.depth {
            self.history.pop_front();
        }
        // The oldest group in the history is complete with this one: its slot s
        // came s mod depth groups after it.
        let complete = self.history.len() == self.depth;
        let data: Vec<Cell> = if complete {
            layout
                .slot_of
                .iter()
                .map(|&s| self.history[s as usize % self.depth][s as usize])
                .collect()
        } else {
            Vec::new()
        };
        let (mut blocks, mut iterations) = (Vec::new(), Vec::new());
        if let Some(dec) = self.decoder.as_mut() {
            for block in data.chunks_exact(layout.modcod.cells()) {
                let Decoded {
                    payload,
                    iterations: n,
                    ..
                } = dec.decode(block, self.max_iterations);
                blocks.push(payload);
                iterations.push(n);
            }
        }
        let received: Vec<f64> = cells
            .iter()
            .filter(|c| c.weight > 0.0)
            .map(|c| c.weight)
            .collect();
        let mean = received.iter().sum::<f64>() / received.len().max(1) as f64;
        GroupResult {
            mode: layout.mode,
            depth: self.depth,
            blocks,
            iterations,
            header_metric: fit.metric,
            snr_db: 10.0 * (mean / noise).max(1e-12).log10(),
            lost_frames: cells
                .chunks(self.n_mux)
                .filter(|f| f.iter().all(|c| c.weight <= 0.0))
                .count(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Rng(u64);

    impl Rng {
        fn next(&mut self) -> u64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            self.0
        }
        fn uniform(&mut self) -> f64 {
            ((self.next() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        }
        fn gauss(&mut self, var: f64) -> Cplx {
            let r = (-var * self.uniform().ln()).sqrt();
            let a = std::f64::consts::TAU * self.uniform();
            Cplx::new(r * a.cos(), r * a.sin())
        }
    }

    /// Mode B, 2.5 kHz.
    const N_MUX: usize = 530;

    fn payload(n: usize, rng: &mut Rng) -> Vec<u8> {
        (0..n).map(|_| (rng.next() >> 40) as u8).collect()
    }

    /// The interleaver over groups: all groups come back after `depth − 1` more
    /// groups, also when one whole group in each `depth` is lost.
    #[test]
    fn interleaver_over_groups() {
        for (mode, depth) in [(3, 2), (1, 4), (6, 4), (0, 2), (3, 8)] {
            let mut rng = Rng(77);
            let mut enc = GroupEncoder::with_depth(mode, N_MUX, depth).unwrap();
            let n = enc.layout().payload_bytes();
            let frames = enc.layout().frames;
            let per = enc.layout().blocks;
            let block = n / per;
            let mut dec = GroupDecoder::new(N_MUX);
            let sent: Vec<Vec<u8>> = (0..6).map(|_| payload(n, &mut rng)).collect();
            let mut got = Vec::new();
            for g in 0..6 + depth - 1 {
                let data = sent.get(g).cloned().unwrap_or_else(|| vec![0; n]);
                let cells = enc.encode(&data);
                // Mode 1 (rate 1/4) at depth 4 takes the loss of each fourth group.
                let lost = (mode, depth) == (1, 4) && g % 4 == 2;
                for f in cells.chunks(N_MUX) {
                    let frame: Vec<Cell> = f
                        .iter()
                        .map(|&c| Cell {
                            sig: c + rng.gauss(0.01),
                            weight: 1.0,
                        })
                        .collect();
                    if let Some(r) = dec.push((!lost).then_some(&frame[..])) {
                        assert_eq!((r.mode, r.depth), (mode, depth));
                        got.extend(r.blocks);
                    }
                }
                let _ = frames;
            }
            let want: Vec<Option<Vec<u8>>> = sent
                .iter()
                .flat_map(|g| g.chunks(block).map(|b| Some(b.to_vec())))
                .collect();
            assert_eq!(got.len(), want.len(), "mode {mode} depth {depth}");
            assert!(got == want, "mode {mode} depth {depth}");
        }
    }

    #[test]
    fn layouts_fill_whole_frames() {
        for mode in 0..LADDER.len() {
            for n_mux in [339, 369, 455, 530, 647, 704] {
                let l = GroupLayout::new(mode, n_mux).unwrap();
                assert!(l.header_cells() >= MIN_HEADER);
                assert_eq!(l.header.len() + l.data.len(), l.cells());
                let mut seen = vec![false; l.cells()];
                for &p in l.header.iter().chain(&l.data) {
                    assert!(!std::mem::replace(&mut seen[p as usize], true));
                }
            }
        }
        // 16 frames (6.4 s) for QPSK and up, 31 frames (12.4 s) for BPSK.
        assert_eq!(GroupLayout::new(1, N_MUX).unwrap().frames, 16);
        assert_eq!(GroupLayout::new(0, N_MUX).unwrap().frames, 31);
    }

    /// Send `groups` groups of `mode` after `lead` frames of noise; the weights are
    /// |H|² = 1, so the decoder must find the noise level itself.
    fn run(
        mode: usize,
        groups: usize,
        lead: usize,
        esn0_db: f64,
        lose: impl Fn(usize) -> bool,
    ) -> (Vec<Vec<u8>>, Vec<GroupResult>) {
        let mut rng = Rng(0x1234_5678_9ABC_DEF1 + mode as u64);
        let mut enc = GroupEncoder::new(mode, N_MUX).unwrap();
        let var = 10f64.powf(-esn0_db / 10.0);
        let mut dec = GroupDecoder::new(N_MUX);
        let (mut sent, mut got) = (Vec::new(), Vec::new());
        let noise_frame = |rng: &mut Rng| -> Vec<Cell> {
            (0..N_MUX)
                .map(|_| Cell {
                    sig: rng.gauss(var),
                    weight: 1.0,
                })
                .collect()
        };
        for _ in 0..lead {
            let f = noise_frame(&mut rng);
            assert!(dec.push(Some(&f)).is_none(), "a group in noise");
        }
        let mut frame_no = 0;
        for _ in 0..groups {
            let data = payload(enc.layout().payload_bytes(), &mut rng);
            let cells = enc.encode(&data);
            sent.push(data);
            for f in cells.chunks(N_MUX) {
                let rx: Vec<Cell> = f
                    .iter()
                    .map(|&x| Cell {
                        sig: x + rng.gauss(var),
                        weight: 1.0,
                    })
                    .collect();
                let r = if lose(frame_no) {
                    dec.push(None)
                } else {
                    dec.push(Some(&rx))
                };
                got.extend(r);
                frame_no += 1;
            }
        }
        (sent, got)
    }

    fn joined(r: &GroupResult) -> Option<Vec<u8>> {
        let mut all = Vec::new();
        for b in &r.blocks {
            all.extend_from_slice(b.as_deref()?);
        }
        Some(all)
    }

    #[test]
    fn every_mode_is_found_and_decoded() {
        for mode in 0..LADDER.len() {
            let (sent, got) = run(mode, 2, 7, 25.0, |_| false);
            assert_eq!(got.len(), 2, "mode {mode}");
            for (s, g) in sent.iter().zip(&got) {
                assert_eq!(g.mode, mode);
                assert_eq!(joined(g).as_ref(), Some(s), "mode {mode}");
                assert!((g.snr_db - 25.0).abs() < 1.0, "snr {}", g.snr_db);
                assert!(g.header_metric > 0.9);
            }
        }
    }

    #[test]
    fn robust_modes_decode_below_zero_db() {
        // BPSK 1/4 at -5 dB and QPSK 1/4 at -2 dB: 1.25 dB above their thresholds.
        for (mode, snr) in [(0, -5.0), (1, -2.0)] {
            let (sent, got) = run(mode, 2, 5, snr, |_| false);
            assert_eq!(got.len(), 2, "mode {mode}");
            for (s, g) in sent.iter().zip(&got) {
                assert_eq!(joined(g).as_ref(), Some(s), "mode {mode}");
                assert!((g.snr_db - snr).abs() < 1.0, "snr {}", g.snr_db);
            }
        }
    }

    #[test]
    fn lost_frames_are_erasures() {
        // QPSK 1/2 with frames 3 to 5 of each group lost (a fifth of the cells).
        let (sent, got) = run(3, 3, 0, 12.0, |f| matches!(f % 16, 3..=5));
        assert_eq!(got.len(), 3);
        for (s, g) in sent.iter().zip(&got) {
            assert_eq!(g.lost_frames, 3);
            assert_eq!(joined(g).as_ref(), Some(s));
        }
    }
}
