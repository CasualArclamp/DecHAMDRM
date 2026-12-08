//! Diversity reception: one transmission through several branches that fade
//! independently, combined before decoding.
//!
//! The case this was made for is HamDRM in the audio of an AM broadcast
//! transmitter, recorded as I/Q: the upper sideband holds the signal and the lower
//! sideband its mirror image. On short wave the two sidebands fade selectively and
//! not together, so they are two branches of one input. Recordings of the same
//! transmission from other receivers add more branches.
//!
//! Each branch is a full [`Receiver`] (its own synchronisation, channel estimation
//! and FAC) that hands out every frame's equalised cells
//! ([`ReceiverEvent::Cells`]) instead of decoding the MSC. The combiner pairs the
//! frames that carry the same transmitted frame, adds them by maximum-ratio
//! combining and decodes the sum once. A cell z = r/H of a branch with noise power
//! σ² carries the noise σ²/|H|²; with the weight w = |H|²/σ² the combined cell is
//! Σ w·z / Σ w with the weight Σ w. σ² of a branch is measured per frame against
//! its own decisions, then again against the decisions of the first combination
//! (right more often), and the frame is combined once more. A branch that is out
//! of synchronisation measures a high noise and so gets almost no weight.
//!
//! Pairing. Branches of one input share its clock: a frame's time stamp is the
//! input position of its last symbol, so frames of the two sidebands pair by time.
//! The first frame with a good FAC starts a grid of frame numbers (one per 400 ms).
//! Another input has its own clock and start time: its offset is found by content
//! (the quadrant decisions of a frame's MSC cells agree with those of a numbered
//! frame far above chance) and then followed slowly. Frame n is decoded when every
//! branch gave it, or cannot give it any more (its input is [`BRANCH_WAIT_S`] past
//! the frame), or the newest input is [`MAX_WAIT_S`] past it. A frame that no
//! branch gave goes into the long deinterleaver as erasures, so the frames around
//! it lose a fifth of their cells and not the deinterleaver's contents.
//!
//! After DecDRM's `rx/diversity.rs` (two receivers, GPL-3.0-or-later), with any
//! number of branches, FAC combining and time pairing added.

use super::mscdec::MscDecoder;
use super::{FrameCells, MscFrame, Receiver, ReceiverConfig, ReceiverEvent, RxStatus, Sideband};
use crate::fac::{Fac, LabelAssembler};
use crate::mlc::{MlcDecoder, MlcParams};
use crate::params::{Mode, MscConfig, SAMPLE_RATE, SAMPLES_PER_FRAME};
use crate::tables::NUM_FAC_CELLS;
use crate::{Cplx, Real};
use decdrm_core::fec::qam::{EqCell, Mapping, MetricKind};
use std::collections::{BTreeMap, VecDeque};

/// Duration of a transmission frame, seconds.
const FRAME_S: Real = SAMPLES_PER_FRAME as Real / SAMPLE_RATE as Real;
/// A frame must be this near the grid, in frames, to get a number.
const GRID_TOLERANCE: Real = 0.2;
/// How fast an input's offset follows its frames (clock drift between inputs).
const OFFSET_GAIN: Real = 0.05;
/// A branch gives a frame at most this long after the frame's end, seconds (the
/// channel estimator's delay plus buffering is below 0.5 s).
pub const BRANCH_WAIT_S: Real = 1.0;
/// A frame waits at most this long for an input that is behind, seconds.
pub const MAX_WAIT_S: Real = 4.0;
/// Frames of an input without offset kept for the content search, and numbered
/// frames kept to compare them with.
const SEARCH: usize = 24;

/// One input of a [`DiversityReceiver`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiversityInput {
    /// Complex baseband (I, Q interleaved) with the AM carrier near 0 Hz: two
    /// branches, the upper and the lower sideband.
    Iq,
    /// One sideband of such an I/Q input: one branch.
    IqSideband(Sideband),
    /// Real audio with this many interleaved channels: one branch.
    Audio { channels: usize },
}

/// What the combiner did.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DiversityStats {
    /// Frames decoded, by the number of branches that gave MSC cells: entry k
    /// counts the frames from k branches (entry 0: frames no branch gave).
    pub frames_by_branches: Vec<u64>,
    /// MSC frames each branch gave.
    pub branch_frames: Vec<u64>,
    /// Frames each branch gave with its own FAC good.
    pub branch_fac_ok: Vec<u64>,
    /// Frames dropped: off the frame grid, or after their turn.
    pub off_grid: u64,
    pub late: u64,
    /// FAC blocks of the combined cells: good and bad.
    pub fac_ok: u64,
    pub fac_bad: u64,
    /// Frames whose FAC only the combination decoded (no branch did).
    pub fac_rescued: u64,
    /// Each input's time offset to the first one, seconds (`None`: not found yet).
    pub offsets_s: Vec<Option<Real>>,
    /// Each branch's share of the combining weight in the last frame.
    pub shares: Vec<Real>,
    /// Each branch's SNR (mean |H|²/σ²) in the last frame, dB.
    pub snr_db: Vec<Option<Real>>,
}

/// What went into one decoded frame and what came out, for diagnosis tools
/// ([`DiversityReceiver::keep_taps`]).
#[derive(Debug, Clone)]
pub struct FrameTap {
    /// The frame number.
    pub n: i64,
    /// Each branch's frame (`None`: the branch did not give it).
    pub branches: Vec<Option<FrameCells>>,
    /// The cells the decoder took (combined, before the deinterleaver).
    pub combined: Vec<EqCell>,
    /// The bytes decoded at this frame and the same bits encoded again (the cells of
    /// one interleaver block as sent, if the decoding was right).
    pub bytes: Vec<u8>,
    pub reencoded: Vec<Cplx>,
}

/// Pairs the branches' frames and decodes the combination. Use it through
/// [`DiversityReceiver`].
pub struct Combiner {
    branch_input: Vec<usize>,
    /// Time of frame number 0 on the reference timeline.
    t0: Option<Real>,
    /// Per input: its time minus the reference time.
    offset: Vec<Option<Real>>,
    /// Per input: how much of it was pushed, seconds.
    now: Vec<Real>,
    slots: BTreeMap<i64, Vec<Option<FrameCells>>>,
    next: i64,
    /// Frames of inputs whose offset is not known yet.
    held: VecDeque<(usize, FrameCells, Vec<u8>)>,
    /// Quadrant decisions of numbered frames.
    recent: VecDeque<(i64, Vec<u8>)>,
    mode: Option<Mode>,
    decoder: Option<MscDecoder>,
    pending_cfg: Option<MscConfig>,
    fac_dec: MlcDecoder,
    labels: LabelAssembler,
    iterations: usize,
    metric: MetricKind,
    /// Frames without cells since the last one with cells.
    missing: usize,
    gap: bool,
    last_cells: Vec<Cplx>,
    stats: DiversityStats,
    /// Kept frames, when a diagnosis tool asked for them.
    taps: Option<Vec<FrameTap>>,
    tap: Option<FrameTap>,
    /// Per branch: how its noise is spread over the carriers.
    shapes: Vec<NoiseShape>,
    flat_noise: bool,
}

impl Combiner {
    /// `branch_input[b]` is the input branch `b` listens to.
    pub fn new(branch_input: Vec<usize>, iterations: usize, metric: MetricKind) -> Self {
        let inputs = branch_input.iter().max().map_or(0, |m| m + 1);
        let n = branch_input.len();
        let mut fac_dec = MlcDecoder::new(MlcParams::fac(), 0);
        fac_dec.metric = metric;
        Self {
            t0: None,
            offset: vec![None; inputs],
            now: vec![0.0; inputs],
            slots: BTreeMap::new(),
            next: 0,
            held: VecDeque::new(),
            recent: VecDeque::new(),
            mode: None,
            decoder: None,
            pending_cfg: None,
            fac_dec,
            labels: LabelAssembler::default(),
            iterations,
            metric,
            missing: 0,
            gap: true,
            last_cells: Vec::new(),
            taps: None,
            tap: None,
            shapes: vec![NoiseShape::default(); n],
            flat_noise: std::env::var_os("HAMDRM_FLAT_NOISE").is_some(),
            stats: DiversityStats {
                frames_by_branches: vec![0; n + 1],
                branch_frames: vec![0; n],
                branch_fac_ok: vec![0; n],
                offsets_s: vec![None; inputs],
                shares: vec![0.0; n],
                snr_db: vec![None; n],
                ..Default::default()
            },
            branch_input,
        }
    }

    pub fn stats(&self) -> &DiversityStats {
        &self.stats
    }

    /// The MSC configuration being decoded.
    pub fn config(&self) -> Option<MscConfig> {
        self.decoder.as_ref().map(|d| d.config())
    }

    /// The combined MSC cells of the last frame (the constellation).
    pub fn last_cells(&self) -> &[Cplx] {
        &self.last_cells
    }

    /// Tell the combiner how much of `input` was pushed, seconds.
    pub fn set_now(&mut self, input: usize, now_s: Real) {
        self.now[input] = now_s;
    }

    /// A frame from branch `b`.
    pub fn push(&mut self, b: usize, f: FrameCells, out: &mut Vec<ReceiverEvent>) {
        let input = self.branch_input[b];
        if self.t0.is_none() {
            if f.fac.is_none() {
                return;
            }
            // The first good frame starts the grid; its input is the reference.
            self.t0 = Some(f.time_s);
            self.offset[input] = Some(0.0);
            self.stats.offsets_s[input] = Some(0.0);
            self.next = 0;
        }
        if self.offset[input].is_none() {
            let hard = f.msc.as_deref().map(quadrants).unwrap_or_default();
            // No good FAC is needed: only the same content agrees this well.
            if !hard.is_empty() {
                let candidates = self.recent.iter().map(|(n, h)| (h.as_slice(), *n));
                if let Some(n) = best_match(&hard, candidates) {
                    self.pair_input(input, f.time_s, n);
                }
            }
            if self.offset[input].is_none() {
                self.held.push_back((b, f, hard));
                let mine = self
                    .held
                    .iter()
                    .filter(|h| self.branch_input[h.0] == input)
                    .count();
                if mine > SEARCH * 2 {
                    let first = self
                        .held
                        .iter()
                        .position(|h| self.branch_input[h.0] == input);
                    if let Some(i) = first {
                        self.held.remove(i);
                    }
                }
                self.drain(out);
                return;
            }
            // Paired just now: its held frames get numbers, this one last.
            self.release_held(input);
        }
        self.place(b, f);
        self.drain(out);
    }

    /// Input `input`'s frame at `time_s` is frame `n`.
    fn pair_input(&mut self, input: usize, time_s: Real, n: i64) {
        let Some(t0) = self.t0 else { return };
        let off = time_s - (t0 + n as Real * FRAME_S);
        self.offset[input] = Some(off);
        self.stats.offsets_s[input] = Some(off);
    }

    fn release_held(&mut self, input: usize) {
        let held = std::mem::take(&mut self.held);
        for (b, f, hard) in held {
            if self.branch_input[b] == input {
                self.place(b, f);
            } else {
                self.held.push_back((b, f, hard));
            }
        }
    }

    /// Give a frame of a paired input its number and keep it for decoding.
    fn place(&mut self, b: usize, f: FrameCells) {
        let input = self.branch_input[b];
        let (Some(t0), Some(off)) = (self.t0, self.offset[input]) else {
            return;
        };
        let x = (f.time_s - off - t0) / FRAME_S;
        let n = x.round();
        if (x - n).abs() > GRID_TOLERANCE {
            self.stats.off_grid += 1;
            return;
        }
        if f.fac.is_some() {
            let off = off + OFFSET_GAIN * (x - n) * FRAME_S;
            self.offset[input] = Some(off);
            self.stats.offsets_s[input] = Some(off);
        }
        let n = n as i64;
        if n < self.next {
            self.stats.late += 1;
            return;
        }
        if let Some(cells) = f.msc.as_deref()
            && (f.fac.is_some() || !self.recent.iter().any(|(m, _)| *m == n))
        {
            let hard = quadrants(cells);
            // An input waiting for its offset may hold this very frame.
            let found = self
                .held
                .iter()
                .find(|(hb, _, hh)| {
                    self.offset[self.branch_input[*hb]].is_none()
                        && best_match(hh, std::iter::once((hard.as_slice(), n))).is_some()
                })
                .map(|(hb, hf, _)| (self.branch_input[*hb], hf.time_s));
            self.recent.push_back((n, hard));
            if self.recent.len() > SEARCH * 2 {
                self.recent.pop_front();
            }
            if let Some((other, time_s)) = found {
                self.pair_input(other, time_s, n);
                self.release_held(other);
            }
        }
        let slot = self
            .slots
            .entry(n)
            .or_insert_with(|| vec![None; self.branch_input.len()]);
        if slot[b].is_none() {
            slot[b] = Some(f);
        }
    }

    /// Decode every frame that is ready.
    fn drain(&mut self, out: &mut Vec<ReceiverEvent>) {
        while self.ready(self.next) {
            self.decode(self.next, out);
            self.next += 1;
        }
    }

    /// Decode what is left (end of the input).
    pub fn flush(&mut self, out: &mut Vec<ReceiverEvent>) {
        while let Some((&last, _)) = self.slots.last_key_value() {
            if self.next > last {
                break;
            }
            self.decode(self.next, out);
            self.next += 1;
        }
    }

    fn ready(&self, n: i64) -> bool {
        let Some(t0) = self.t0 else { return false };
        let t_n = t0 + n as Real * FRAME_S;
        // The reference-timeline position of each paired input.
        let pos: Vec<Option<Real>> = self
            .offset
            .iter()
            .zip(&self.now)
            .map(|(o, now)| o.map(|o| now - o))
            .collect();
        let newest = pos.iter().flatten().fold(Real::MIN, |a, &b| a.max(b));
        if newest < t_n {
            return false;
        }
        if newest >= t_n + MAX_WAIT_S {
            return true;
        }
        let slot = self.slots.get(&n);
        self.branch_input.iter().enumerate().all(|(b, &input)| {
            slot.is_some_and(|s| s[b].is_some())
                || match pos[input] {
                    Some(p) => p >= t_n + BRANCH_WAIT_S,
                    // An input without offset gives no numbered frames.
                    None => true,
                }
        })
    }

    fn decode(&mut self, n: i64, out: &mut Vec<ReceiverEvent>) {
        let slot = self.slots.remove(&n).unwrap_or_default();
        if self.taps.is_some() {
            self.tap = Some(FrameTap {
                n,
                branches: if slot.is_empty() {
                    vec![None; self.branch_input.len()]
                } else {
                    slot.clone()
                },
                combined: Vec::new(),
                bytes: Vec::new(),
                reencoded: Vec::new(),
            });
        }
        self.decode_slot(&slot, out);
        if let (Some(taps), Some(tap)) = (self.taps.as_mut(), self.tap.take()) {
            taps.push(tap);
        }
    }

    fn decode_slot(&mut self, slot: &[Option<FrameCells>], out: &mut Vec<ReceiverEvent>) {
        let frames: Vec<(usize, &FrameCells)> = slot
            .iter()
            .enumerate()
            .filter_map(|(b, f)| f.as_ref().map(|f| (b, f)))
            .collect();
        for &(b, f) in &frames {
            if f.fac.is_some() {
                self.stats.branch_fac_ok[b] += 1;
            }
        }
        // The mode: what a branch with a good FAC says, else what we had.
        let mode = frames
            .iter()
            .find(|(_, f)| f.fac.is_some())
            .map(|(_, f)| f.mode)
            .or(self.mode);
        if frames.is_empty() || mode.is_none() {
            self.lost_frame(out);
            return;
        }
        if mode != self.mode {
            self.mode = mode;
            self.decoder = None;
            self.pending_cfg = None;
        }
        let Some(mode) = mode else { return };
        let frames: Vec<(usize, &FrameCells)> =
            frames.into_iter().filter(|(_, f)| f.mode == mode).collect();

        // The FAC of the combined cells; a branch's own FAC if that fails.
        let fac_sets: Vec<&[EqCell]> = frames
            .iter()
            .map(|(_, f)| f.fac_cells.as_slice())
            .filter(|c| c.len() == NUM_FAC_CELLS)
            .collect();
        let mut fac: Option<Fac> = None;
        if !fac_sets.is_empty() {
            let mixed = combine(&fac_sets, Mapping::Qam4);
            let mut bits = Vec::new();
            self.fac_dec.decode(&mixed.cells, &mut bits);
            fac = Fac::decode(&bits);
        }
        let own = frames.iter().find_map(|(_, f)| f.fac.clone());
        if fac.is_some() && own.is_none() {
            self.stats.fac_rescued += 1;
        }
        let fac = fac.or(own);
        let fac_cfg = fac.as_ref().map(|f| f.msc_config(mode));
        match fac {
            Some(f) => {
                self.stats.fac_ok += 1;
                self.labels.push(&f);
                let label = self.labels.label();
                out.push(ReceiverEvent::Fac { fac: f, label });
            }
            None => {
                self.stats.fac_bad += 1;
                out.push(ReceiverEvent::FacError);
            }
        }
        // A new configuration counts when two FACs in a row give it (the first one
        // at once), as in the single receiver.
        if let Some(c) = fac_cfg {
            let current = self.decoder.as_ref().map(|d| d.config());
            if current.is_none() || (current != Some(c) && self.pending_cfg == Some(c)) {
                self.decoder = None;
                self.pending_cfg = None;
                self.set_config(c, &frames, out);
            } else if current != Some(c) {
                self.pending_cfg = Some(c);
            } else {
                self.pending_cfg = None;
            }
        }
        let Some(cfg) = self.config() else { return };
        if self.decoder.as_ref().is_some_and(|d| d.cells() == 0) {
            // No branch had the new layout yet; try again with this frame.
            self.decoder = None;
            self.set_config(cfg, &frames, out);
        }
        let Some(dec) = self.decoder.as_mut() else {
            return;
        };
        let want = dec.cells();
        let mut used = Vec::new();
        let mut plain: Vec<&FrameCells> = Vec::new();
        for &(b, f) in &frames {
            if f.bandwidth == cfg.layout.bandwidth
                && f.msc.as_ref().is_some_and(|c| c.len() == want)
            {
                used.push(b);
                plain.push(f);
            }
        }
        if plain.is_empty() {
            self.lost_frame(out);
            return;
        }
        self.stats.frames_by_branches[plain.len()] += 1;
        // Each cell's weight goes down by the relative noise of its carrier, so the
        // one noise figure of a branch in `combine` is right on all carriers.
        let whitened: Vec<Vec<EqCell>> = used
            .iter()
            .zip(&plain)
            .map(|(&b, f)| {
                let cells = f.msc.as_deref().unwrap_or_default();
                let shape = self.shapes[b].relative();
                if self.flat_noise || shape.is_empty() || f.msc_carrier.len() != cells.len() {
                    return cells.to_vec();
                }
                cells
                    .iter()
                    .zip(&f.msc_carrier)
                    .map(|(c, &k)| EqCell {
                        sig: c.sig,
                        chan: c.chan / shape.get(k as usize).copied().unwrap_or(1.0),
                    })
                    .collect()
            })
            .collect();
        let sets: Vec<&[EqCell]> = whitened.iter().map(Vec::as_slice).collect();
        let mapping = cfg.qam.mapping();
        let mixed = combine(&sets, mapping);
        let decided: Vec<Cplx> = mixed
            .cells
            .iter()
            .map(|c| mapping.nearest(c.sig).1)
            .collect();
        for (&b, f) in used.iter().zip(&plain) {
            if let Some(cells) = f.msc.as_deref() {
                self.shapes[b].update(cells, &f.msc_carrier, &decided);
            }
        }
        self.stats.shares.iter_mut().for_each(|s| *s = 0.0);
        self.stats.snr_db.iter_mut().for_each(|s| *s = None);
        for (i, &b) in used.iter().enumerate() {
            self.stats.branch_frames[b] += 1;
            self.stats.shares[b] = mixed.shares[i];
            self.stats.snr_db[b] = Some(10.0 * mixed.snr[i].max(1e-12).log10());
        }
        self.last_cells = mixed.cells.iter().map(|c| c.sig).collect();
        self.missing = 0;
        let gap = std::mem::replace(&mut self.gap, false);
        self.emit(&mixed.cells, gap, fac_cfg, out);
    }

    /// Make the decoder for `c`, sized from a branch frame of that layout.
    fn set_config(
        &mut self,
        c: MscConfig,
        frames: &[(usize, &FrameCells)],
        out: &mut Vec<ReceiverEvent>,
    ) {
        let announce = self.decoder.is_none();
        let cells = frames
            .iter()
            .filter(|(_, f)| f.bandwidth == c.layout.bandwidth)
            .find_map(|(_, f)| f.msc.as_ref().map(|m| m.len()))
            .unwrap_or(0);
        self.decoder = Some(MscDecoder::new(c, cells, self.iterations, self.metric));
        self.gap = true;
        self.missing = 0;
        if announce && cells > 0 {
            out.push(ReceiverEvent::Configured(c));
        }
    }

    /// No branch gave this frame: erasures for the long deinterleaver, nothing for
    /// the short one.
    fn lost_frame(&mut self, out: &mut Vec<ReceiverEvent>) {
        self.stats.frames_by_branches[0] += 1;
        let Some(dec) = self.decoder.as_ref() else {
            return;
        };
        let depth = dec.config().interleave.depth();
        self.missing += 1;
        if depth <= 1 || self.missing >= depth || self.gap || dec.cells() == 0 {
            // Nothing of the lost frames is left in the deinterleaver.
            self.gap = true;
            return;
        }
        let erased = vec![EqCell::default(); dec.cells()];
        self.emit(&erased, false, None, out);
    }

    fn emit(
        &mut self,
        cells: &[EqCell],
        gap: bool,
        fac_cfg: Option<MscConfig>,
        out: &mut Vec<ReceiverEvent>,
    ) {
        let Some(dec) = self.decoder.as_mut() else {
            return;
        };
        let Some(d) = dec.decode(cells, gap) else {
            return;
        };
        let config = dec.config();
        let bits = d.bits.len();
        let bytes: Vec<u8> = d
            .bits
            .as_chunks::<8>()
            .0
            .iter()
            .map(|b| b.iter().fold(0u8, |acc, &x| (acc << 1) | (x & 1)))
            .collect();
        let fac_ok = fac_cfg == Some(config);
        if let Some(tap) = self.tap.as_mut() {
            tap.combined = cells.to_vec();
            tap.bytes.clone_from(&bytes);
            tap.reencoded = d.reencoded;
        }
        out.push(ReceiverEvent::Msc(MscFrame {
            bytes,
            bits,
            config,
            fac_ok,
            complete: d.complete,
            trusted: fac_ok && d.complete,
            path_metrics: d.path_metrics,
            cell_error_rate: d.cell_error_rate,
        }));
    }
}

/// The quadrant of each cell (0–3): the content signature used for pairing. It
/// does not need the constellation, so it works before the FAC is known.
fn quadrants(cells: &[EqCell]) -> Vec<u8> {
    cells
        .iter()
        .map(|c| u8::from(c.sig.re < 0.0) << 1 | u8::from(c.sig.im < 0.0))
        .collect()
}

/// The candidate whose quadrants agree with `frame` far above chance (a quarter):
/// six standard deviations, and three more than the runner-up.
fn best_match<'a>(frame: &[u8], candidates: impl Iterator<Item = (&'a [u8], i64)>) -> Option<i64> {
    let cells = frame.len();
    if cells < 100 {
        return None;
    }
    let sd = (0.25 * 0.75 / cells as Real).sqrt();
    let (mut best, mut second): (Option<(Real, i64)>, Real) = (None, 0.0);
    for (hard, n) in candidates {
        if hard.len() != cells {
            continue;
        }
        let same = frame.iter().zip(hard).filter(|(a, b)| a == b).count();
        let a = same as Real / cells as Real;
        match best {
            Some((top, _)) if a <= top => second = second.max(a),
            _ => {
                second = best.map_or(second, |(top, _)| second.max(top));
                best = Some((a, n));
            }
        }
    }
    best.filter(|&(a, _)| a >= 0.25 + 6.0 * sd && a - second >= 3.0 * sd)
        .map(|(_, n)| n)
}

/// How the noise of a branch is spread over the carriers: the mean squared error
/// of the received cells per carrier, with a slow forgetting average. A broadcast
/// channel often has more noise or interference at one end of the band; one noise
/// figure for the whole frame then gives the bad carriers too much weight.
#[derive(Debug, Clone, Default)]
struct NoiseShape {
    err: Vec<Real>,
    count: Vec<Real>,
}

impl NoiseShape {
    /// What stays of the sums after one frame (about 4 s of memory).
    const KEEP: Real = 0.9;
    /// Cells per carrier before the shape is used.
    const MIN_COUNT: Real = 30.0;
    /// Carriers on each side in the smoothing.
    const SPAN: usize = 2;
    /// The smallest relative noise of a carrier.
    const FLOOR: Real = 0.1;

    /// Add a frame: `cells` (equalised, own weights) against the decisions made
    /// from the combination. |z − d|²·|H|² is the noise power as received.
    fn update(&mut self, cells: &[EqCell], carriers: &[u16], decided: &[Cplx]) {
        if carriers.len() != cells.len() || decided.len() != cells.len() {
            return;
        }
        let n = carriers.iter().max().map_or(0, |&m| m as usize + 1);
        if n != self.err.len() {
            self.err = vec![0.0; n];
            self.count = vec![0.0; n];
        }
        self.err.iter_mut().for_each(|e| *e *= Self::KEEP);
        self.count.iter_mut().for_each(|c| *c *= Self::KEEP);
        for ((c, &k), d) in cells.iter().zip(carriers).zip(decided) {
            if c.chan > 0.0 {
                self.err[k as usize] += (c.sig - d).norm_sqr() * c.chan;
                self.count[k as usize] += 1.0;
            }
        }
    }

    /// The noise of each carrier relative to the mean over the carriers; empty
    /// while there is too little to go on.
    fn relative(&self) -> Vec<Real> {
        let n = self.err.len();
        let total: Real = self.count.iter().sum();
        if n == 0 || total < Self::MIN_COUNT * n as Real {
            return Vec::new();
        }
        let mut v: Vec<Real> = (0..n)
            .map(|c| {
                let (lo, hi) = (c.saturating_sub(Self::SPAN), (c + Self::SPAN).min(n - 1));
                let e: Real = self.err[lo..=hi].iter().sum();
                let k: Real = self.count[lo..=hi].iter().sum();
                if k > 0.0 { e / k } else { 0.0 }
            })
            .collect();
        let mean = v.iter().sum::<Real>() / n as Real;
        if mean <= 0.0 {
            return Vec::new();
        }
        v.iter_mut().for_each(|x| *x = (*x / mean).max(Self::FLOOR));
        v
    }
}

/// A combination of several branches' cells.
struct Mixed {
    cells: Vec<EqCell>,
    /// Each branch's share of the total weight, and its SNR (mean |H|²/σ²).
    shares: Vec<Real>,
    snr: Vec<Real>,
}

/// Maximum-ratio combining of the same cells from several branches, in two passes
/// (see the module docs). One branch alone only gets its weights put in units of
/// its noise, so frames of one and of several branches mix in the deinterleaver.
fn combine(sets: &[&[EqCell]], mapping: Mapping) -> Mixed {
    let n = sets.first().map_or(0, |s| s.len());
    let count = n.max(1) as Real;
    // Pass 1: each branch's noise against its own decisions.
    let mut k: Vec<Real> = sets
        .iter()
        .map(|s| {
            let (mut noise, mut power) = (0.0, 0.0);
            for c in s.iter() {
                let d = mapping.nearest(c.sig).1;
                noise += (c.sig - d).norm_sqr() * c.chan;
                power += c.chan;
            }
            1.0 / (noise / count).max(1e-6 * power / count).max(1e-30)
        })
        .collect();
    let mut cells = mrc(sets, &k, n);
    if sets.len() > 1 {
        // Pass 2: the noise against the combined decisions.
        let decided: Vec<Cplx> = cells.iter().map(|c| mapping.nearest(c.sig).1).collect();
        for (s, k) in sets.iter().zip(&mut k) {
            let (mut noise, mut power) = (0.0, 0.0);
            for (c, d) in s.iter().zip(&decided) {
                noise += (c.sig - d).norm_sqr() * c.chan;
                power += c.chan;
            }
            *k = 1.0 / (noise / count).max(1e-6 * power / count).max(1e-30);
        }
        cells = mrc(sets, &k, n);
    }
    let snr: Vec<Real> = sets
        .iter()
        .zip(&k)
        .map(|(s, k)| s.iter().map(|c| c.chan).sum::<Real>() * k / count)
        .collect();
    let total: Real = snr.iter().sum();
    let shares = snr
        .iter()
        .map(|s| if total > 0.0 { s / total } else { 0.0 })
        .collect();
    Mixed { cells, shares, snr }
}

/// Σ w·z / Σ w per cell with the weights `chan · k` of each branch.
fn mrc(sets: &[&[EqCell]], k: &[Real], n: usize) -> Vec<EqCell> {
    (0..n)
        .map(|i| {
            let (mut sum, mut w) = (Cplx::new(0.0, 0.0), 0.0);
            for (s, k) in sets.iter().zip(k) {
                let c = s[i];
                let wc = c.chan * k;
                sum += c.sig * wc;
                w += wc;
            }
            if w > 0.0 {
                EqCell {
                    sig: sum / w,
                    chan: w,
                }
            } else {
                EqCell::default()
            }
        })
        .collect()
}

/// Several receivers on one transmission, decoded as one (see the module docs).
///
/// Push every input's samples as they come ([`Self::push`]); with recordings, push
/// them in step (a block of each in turn). The events are those of a single
/// [`Receiver`]: `Fac`, `FacError`, `Configured` and `Msc` from the combination,
/// `SignalFound` and `ModeDetected` from the branches.
pub struct DiversityReceiver {
    branches: Vec<Receiver>,
    branch_input: Vec<usize>,
    channels: Vec<usize>,
    pushed: Vec<u64>,
    comb: Combiner,
    last_mode: Option<Mode>,
    found: bool,
}

impl DiversityReceiver {
    /// `base` gives the options every branch shares (DC search, metric, MSC
    /// iterations).
    pub fn new(inputs: &[DiversityInput], base: &ReceiverConfig) -> Self {
        let mut branches = Vec::new();
        let mut branch_input = Vec::new();
        let mut channels = Vec::new();
        for (i, input) in inputs.iter().enumerate() {
            let mut add = |channels: usize, iq: Option<Sideband>| {
                branches.push(Receiver::new(ReceiverConfig {
                    channels,
                    iq,
                    frame_cells: true,
                    ..base.clone()
                }));
                branch_input.push(i);
            };
            match *input {
                DiversityInput::Iq => {
                    add(2, Some(Sideband::Upper));
                    add(2, Some(Sideband::Lower));
                    channels.push(2);
                }
                DiversityInput::IqSideband(side) => {
                    add(2, Some(side));
                    channels.push(2);
                }
                DiversityInput::Audio { channels: ch } => {
                    add(ch.max(1), None);
                    channels.push(ch.max(1));
                }
            }
        }
        let comb = Combiner::new(branch_input.clone(), base.msc_iterations, base.metric);
        Self {
            branches,
            pushed: vec![0; channels.len()],
            branch_input,
            channels,
            comb,
            last_mode: None,
            found: false,
        }
    }

    /// Feed interleaved samples at 48 kHz to input `input`.
    pub fn push(&mut self, input: usize, interleaved: &[f32]) -> Vec<ReceiverEvent> {
        let mut out = Vec::new();
        let ch = self.channels[input];
        // Blocks of 0.1 s keep the branches of an input in step.
        for chunk in interleaved.chunks(4800 * ch) {
            self.pushed[input] += (chunk.len() / ch) as u64;
            let now = self.pushed[input] as Real / Real::from(SAMPLE_RATE);
            for b in 0..self.branches.len() {
                if self.branch_input[b] != input {
                    continue;
                }
                for ev in self.branches[b].push(chunk) {
                    match ev {
                        ReceiverEvent::Cells(f) => {
                            self.comb.set_now(input, f.time_s.max(self.comb.now[input]));
                            self.comb.push(b, f, &mut out);
                        }
                        ReceiverEvent::SignalFound { dc_hz } if !self.found => {
                            self.found = true;
                            out.push(ReceiverEvent::SignalFound { dc_hz });
                        }
                        ReceiverEvent::ModeDetected(m) if self.last_mode != Some(m) => {
                            self.last_mode = Some(m);
                            out.push(ReceiverEvent::ModeDetected(m));
                        }
                        _ => {}
                    }
                }
            }
            self.comb.set_now(input, now);
            self.comb.drain(&mut out);
        }
        out
    }

    /// Decode the frames still waiting for a branch (end of the inputs).
    pub fn flush(&mut self) -> Vec<ReceiverEvent> {
        let mut out = Vec::new();
        self.comb.flush(&mut out);
        out
    }

    pub fn branches(&self) -> &[Receiver] {
        &self.branches
    }

    /// The input each branch listens to.
    pub fn branch_inputs(&self) -> &[usize] {
        &self.branch_input
    }

    pub fn stats(&self) -> &DiversityStats {
        self.comb.stats()
    }

    /// The MSC configuration being decoded.
    pub fn config(&self) -> Option<MscConfig> {
        self.comb.config()
    }

    /// The combined MSC cells of the last frame (the constellation).
    pub fn last_cells(&self) -> &[Cplx] {
        self.comb.last_cells()
    }

    /// Keep every decoded frame's inputs and result ([`Self::take_taps`]).
    pub fn keep_taps(&mut self) {
        self.comb.taps = Some(Vec::new());
    }

    /// The frames kept since the last call.
    pub fn take_taps(&mut self) -> Vec<FrameTap> {
        self.comb
            .taps
            .as_mut()
            .map(std::mem::take)
            .unwrap_or_default()
    }

    /// The branch with the largest share of the last frame (branch 0 before the
    /// first frame): the one whose synchronisation figures and plots to show.
    pub fn best_branch(&self) -> usize {
        let shares = &self.comb.stats().shares;
        (0..shares.len())
            .max_by(|&a, &b| shares[a].total_cmp(&shares[b]))
            .filter(|&b| shares[b] > 0.0)
            .unwrap_or(0)
    }

    /// One status for displays: the best branch's synchronisation and channel
    /// figures with the combination's FAC counts, MSC configuration, frame count
    /// and station label.
    pub fn status(&self) -> RxStatus {
        let mut st = self.branches[self.best_branch()].status().clone();
        let stats = self.comb.stats();
        st.fac_ok = stats.fac_ok;
        st.fac_bad = stats.fac_bad;
        st.msc_ok = stats.frames_by_branches.iter().skip(1).sum();
        st.msc_doubtful = 0;
        if let Some(c) = self.comb.config() {
            st.msc = Some(c);
            st.bandwidth = Some(c.layout.bandwidth);
        }
        if let Some(l) = self.comb.labels.label() {
            st.label = Some(l);
        }
        st
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn noise_shape_follows_the_noisy_carriers() {
        let mut shape = NoiseShape::default();
        // Five cells of each carrier in a frame.
        let carriers: Vec<u16> = (0..200u16).map(|i| i % 40).collect();
        let sent = Cplx::new(1.0, 1.0);
        let decided = vec![sent; 200];
        assert!(shape.relative().is_empty());
        for frame in 0..60 {
            // Carriers 0 to 19 have an error 3 times as large as the others.
            let cells: Vec<EqCell> = (0..200)
                .map(|i| {
                    let c = i % 40;
                    let e = if c < 20 { 0.3 } else { 0.1 };
                    let sign = if (i / 40 + frame) % 2 == 0 { 1.0 } else { -1.0 };
                    EqCell {
                        sig: sent + Cplx::new(sign * e, 0.0),
                        chan: 1.0,
                    }
                })
                .collect();
            shape.update(&cells, &carriers, &decided);
        }
        let r = shape.relative();
        assert_eq!(r.len(), 40);
        assert!((r[5] / r[35] - 9.0).abs() < 0.5, "{} {}", r[5], r[35]);
        let mean = r.iter().sum::<Real>() / 40.0;
        assert!((mean - 1.0).abs() < 1e-9);
    }
}
