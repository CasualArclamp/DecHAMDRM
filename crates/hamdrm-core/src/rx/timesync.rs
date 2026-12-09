//! Time synchronisation: robustness-mode detection (A/B/E) and OFDM symbol timing
//! from the guard-interval correlation, and extraction of the FFT windows.
//!
//! Port of DecDRM's `rx/timesync.rs` (itself Dream's `CTimeSync`, restructured around
//! absolute sample indices). HamDRM changes (`docs/spec/phy.md` §1.1, §7):
//! * three hypotheses A (Tu 1152, Tg 128), B (1024, 256), E (640, 320). A and B share
//!   Ts = 1280, so they differ only in the correlation lag Tu and guard length; the
//!   symbol-rate test alone cannot separate them, the lag does (EasyDRF
//!   `sync/TimeSync.cpp:349-390`, QSSTV `getmode.cpp` do the same);
//! * the correlation path takes only the HamDRM band: the baseband signal (DC carrier
//!   at 0 Hz, carriers 0..2.8 kHz) is shifted down by [`BAND_CENTRE_HZ`], low-pass
//!   filtered to ±1.5 kHz and decimated by 8 (6 kHz). Noise outside the band would
//!   only dilute the correlation. A frequency shift does not change |correlation|.

use crate::params::{Mode, SAMPLE_RATE};
use crate::{Cplx, Real};
use decdrm_core::dsp::fir::{FirDecimator, lowpass};
use std::collections::VecDeque;
use std::f64::consts::PI;

/// Number of robustness-mode hypotheses.
/// The HamDRM modes: the first candidates of the mode search, and its scores for
/// the display.
const NUM_MODES: usize = 3;
/// Decimation factor of the correlation path (48 kHz → 6 kHz). Every Tu and Tg of
/// the three modes is a multiple of 8.
const DEC: usize = 8;
/// Guard correlation is evaluated every `STEP` decimated samples (16 input samples,
/// as in DecDRM).
const STEP: usize = 2;
/// Centre of the HamDRM band above the DC carrier (carriers span ~40..2770 Hz).
const BAND_CENTRE_HZ: Real = 1250.0;
/// Robustness-mode detection observes this many symbols.
const RM_BLOCKS: usize = 16;
/// Required ratio between best and second-best mode score (Dream: 8; DecDRM's
/// value, measured there on DRM30). HamDRM loopback (`tests/loopback.rs`, AWGN in
/// 2.5 kHz): A, B and E are detected correctly down to 0 dB, and 15 s of noise alone
/// never yields a FAC.
const RM_RELIABILITY: Real = 6.0;
/// A longer observation for weak signals, with a lower threshold (DecDRM: mode A's
/// 1/10 guard duty cycle makes its 16-symbol score noisy); 48 symbols reduce the
/// estimation noise by √3.
const RM_BLOCKS_LONG: usize = 48;
const RM_RELIABILITY_LONG: Real = 5.0;
/// The longer observation when the search includes the other guard intervals: two
/// of them can have symbol lengths only 3 % apart (mode B, guards 1/16 and 1/32),
/// and the symbol-rate lines of the two are apart only after about 50 symbols.
const RM_BLOCKS_LONG_GUARDS: usize = 96;
/// Required ratio between the best and the second-best score of the guard search.
const RM_RELIABILITY_FOLD: Real = 3.0;
/// Low-pass for the acquired timing (per candidate).
const LAMBDA_START: Real = 0.99;
/// Candidates further than this from the current estimate count as outliers.
const TIMING_BOUND: Real = 150.0;
/// After this many consecutive outliers the estimate jumps to their average.
const OUTLIERS_BEFORE_RESET: usize = 5;

/// Geometry of one mode in the decimated domain.
#[derive(Debug, Clone, Copy)]
struct Geom {
    nu: usize,
    g: usize,
    ts: usize,
}

fn geom(m: Mode) -> Geom {
    Geom {
        nu: m.fft_size() / DEC,
        g: m.guard_len() / DEC,
        ts: m.symbol_len() / DEC,
    }
}

/// One demodulation window: the useful part of an OFDM symbol.
#[derive(Debug, Clone)]
pub struct SymbolWindow {
    pub samples: Vec<Cplx>,
    /// Absolute index (at 48 kHz, after resampling) of the first sample.
    pub start: i64,
    /// Timing change relative to the previous window's grid, in samples (positive:
    /// this window starts later than one symbol after the previous one).
    pub shift: i64,
    /// Normalised correlation (0..=1) between the guard interval before the window and
    /// the end of the window, i.e. of the cyclic prefix: high while the timing is
    /// right, near zero after a timing jump (e.g. samples lost by the input). `None`
    /// when the guard samples are no longer buffered.
    pub guard_corr: Option<Real>,
    /// Mean power of the window samples.
    pub power: Real,
}

/// What the time-sync stage learned from the most recent input.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TimeSyncEvent {
    /// A robustness mode was detected (may equal the current one).
    ModeDetected { mode: Mode, reliability: Real },
}

#[derive(Debug)]
pub struct TimeSync {
    mode: Mode,
    fft_len: usize,
    sym_len: usize,

    // Full-rate sample buffer; buf[i] has absolute index buf_base + i.
    buf: Vec<Cplx>,
    buf_base: i64,

    // Correlation path.
    lpf: FirDecimator,
    lpf_delay: Real,
    /// Phase of the band-centring mixer (radians) and its step per sample.
    band_phase: Real,
    band_step: Real,
    mix_scratch: Vec<Cplx>,
    dec: Vec<Cplx>,
    dec_base: i64,
    dec_scratch: Vec<Cplx>,
    next_eval: i64,
    /// Full-rate absolute index that decimated index 0 corresponds to.
    dec_origin: i64,
    dec_active: bool,

    // Mode detection.
    mode_acq: bool,
    /// Normalised guard correlation of each mode, one value per evaluation (the
    /// last `rm_len_long` evaluations).
    rm_buf: Vec<VecDeque<Real>>,
    /// Sliding DFT at each mode's symbol rate over the last `rm_len` / `rm_len_long`
    /// evaluations.
    rm_acc: Vec<Cplx>,
    rm_acc_long: Vec<Cplx>,
    /// The modes that the mode search tries: the HamDRM ones, and with
    /// [`Self::search_guards`] each of them with the other guard intervals.
    candidates: Vec<Mode>,
    /// With the guard search: for each candidate the guard correlations of the long
    /// window, added up by their position in the candidate's symbol.
    fold: Vec<Vec<Cplx>>,
    /// The values in `fold`, to take them out again at the end of the window.
    fold_buf: Vec<VecDeque<Cplx>>,
    /// Evaluations since mode detection (re)started (phase reference of the DFT).
    rm_count: usize,
    rm_len: usize,
    rm_len_long: usize,
    rm_init: usize,
    /// Mode that has been winning reliably, and for how many evaluations.
    rm_candidate: Option<Mode>,
    rm_streak: usize,
    pub last_mode_scores: [Real; NUM_MODES],

    // Timing acquisition.
    timing_acq: bool,
    corr_av: Vec<Real>,
    corr_av_idx: usize,
    lambda_co_av: Real,
    ma: VecDeque<Real>,
    ma_len: usize,
    maxdet: VecDeque<(Real, i64)>,
    maxdet_len: usize,
    init_cnt: usize,
    outliers: usize,
    outlier_sum: Real,
    first_timing: bool,

    // Output timing.
    next_start: Option<Real>,
    last_start: Option<i64>,
}

impl TimeSync {
    pub fn new(mode: Mode) -> Self {
        // Pass ±1.5 kHz, stop from ~2.9 kHz: what aliases into ±1.3 kHz after
        // decimation to 6 kHz (4.7 kHz and up) is > 60 dB down.
        let taps = lowpass(129, 2200.0 / 48000.0, 60.0);
        let lpf = FirDecimator::new(taps, DEC);
        let lpf_delay = lpf.delay();
        let mut s = Self {
            mode,
            fft_len: mode.fft_size(),
            sym_len: mode.symbol_len(),
            buf: Vec::new(),
            buf_base: 0,
            lpf,
            lpf_delay,
            band_phase: 0.0,
            band_step: -2.0 * PI * BAND_CENTRE_HZ / Real::from(SAMPLE_RATE),
            mix_scratch: Vec::new(),
            dec: Vec::new(),
            dec_base: 0,
            dec_scratch: Vec::new(),
            next_eval: 0,
            dec_origin: 0,
            dec_active: false,
            mode_acq: true,
            rm_buf: vec![VecDeque::new(); NUM_MODES],
            rm_acc: vec![Cplx::new(0.0, 0.0); NUM_MODES],
            rm_acc_long: vec![Cplx::new(0.0, 0.0); NUM_MODES],
            candidates: Mode::ALL.to_vec(),
            fold: Vec::new(),
            fold_buf: Vec::new(),
            rm_count: 0,
            rm_len: 0,
            rm_len_long: 0,
            rm_init: 0,
            rm_candidate: None,
            rm_streak: 0,
            last_mode_scores: [0.0; NUM_MODES],
            timing_acq: true,
            corr_av: Vec::new(),
            corr_av_idx: 0,
            lambda_co_av: 1.0,
            ma: VecDeque::new(),
            ma_len: 0,
            maxdet: VecDeque::new(),
            maxdet_len: 0,
            init_cnt: 0,
            outliers: OUTLIERS_BEFORE_RESET,
            outlier_sum: 0.0,
            first_timing: true,
            next_start: None,
            last_start: None,
        };
        s.configure(mode);
        s
    }

    pub fn mode(&self) -> Mode {
        self.mode
    }

    /// Let the mode search try each numerology with all guard intervals (for the
    /// SuperHAMDRM modes) or only the HamDRM modes (the default).
    pub fn search_guards(&mut self, all: bool) {
        self.candidates = if all {
            Mode::all_guards()
        } else {
            Mode::ALL.to_vec()
        };
        let n = self.candidates.len();
        self.rm_buf = vec![VecDeque::new(); n];
        self.rm_acc = vec![Cplx::new(0.0, 0.0); n];
        self.rm_acc_long = vec![Cplx::new(0.0, 0.0); n];
        self.fold = if all {
            self.candidates
                .iter()
                .map(|&m| vec![Cplx::new(0.0, 0.0); geom(m).ts])
                .collect()
        } else {
            Vec::new()
        };
        self.fold_buf = vec![VecDeque::new(); self.fold.len()];
        self.reset_mode_detection();
        self.configure(self.mode);
    }

    /// Switch the assumed robustness mode, restarting timing acquisition but keeping
    /// the sample history.
    pub fn configure(&mut self, mode: Mode) {
        self.mode = mode;
        self.fft_len = mode.fft_size();
        self.sym_len = mode.symbol_len();
        let g = geom(mode);
        let rm_len = RM_BLOCKS * g.ts / STEP;
        if rm_len != self.rm_len {
            self.reset_mode_detection();
        }
        self.rm_len = rm_len;
        let long = if self.candidates.len() > NUM_MODES {
            RM_BLOCKS_LONG_GUARDS
        } else {
            RM_BLOCKS_LONG
        };
        self.rm_len_long = long * g.ts / STEP;
        self.maxdet_len = g.ts / STEP;
        self.ma_len = (g.g / STEP).max(1);
        self.corr_av = vec![0.0; self.maxdet_len];
        self.corr_av_idx = 0;
        self.lambda_co_av = 1.0;
        self.ma.clear();
        self.maxdet.clear();
        self.init_cnt = self.maxdet_len;
        self.outliers = OUTLIERS_BEFORE_RESET;
        self.outlier_sum = 0.0;
        self.first_timing = true;
        self.timing_acq = true;
        self.next_start = None;
        self.last_start = None;
    }

    /// Change to `mode` (the same numerology with another guard interval) at a
    /// symbol limit that the caller knows: the timing continues. The next window
    /// has the same distance to the end of its guard interval as the last one,
    /// but it does not start before the middle of the new guard.
    pub fn switch_guard(&mut self, mode: Mode) {
        let (old_guard, old_len) = (self.sym_len - self.fft_len, self.sym_len);
        let (next, acq) = (self.next_start, self.timing_acq);
        self.configure(mode);
        self.timing_acq = acq;
        self.first_timing = false;
        let new_guard = self.sym_len - self.fft_len;
        if let Some(next) = next {
            // `next` is the window of the next symbol with the old guard; that
            // symbol starts `early` samples before the end of its guard.
            let start = next - old_guard as Real;
            let keep = (new_guard / 2) as Real;
            let early = if new_guard < old_guard { keep } else { 0.0 };
            let _ = old_len;
            self.next_start = Some(start + new_guard as Real - early.min(keep));
            self.last_start = self
                .next_start
                .map(|s| s.round() as i64 - self.sym_len as i64);
        }
    }

    /// Restart everything including robustness-mode detection.
    pub fn restart(&mut self, mode: Mode) {
        self.mode_acq = true;
        self.reset_mode_detection();
        self.configure(mode);
    }

    fn reset_mode_detection(&mut self) {
        for b in &mut self.rm_buf {
            b.clear();
        }
        self.rm_acc.fill(Cplx::new(0.0, 0.0));
        self.rm_acc_long.fill(Cplx::new(0.0, 0.0));
        for f in &mut self.fold {
            f.fill(Cplx::new(0.0, 0.0));
        }
        for b in &mut self.fold_buf {
            b.clear();
        }
        self.rm_count = 0;
        self.rm_init = 0;
        self.rm_candidate = None;
        self.rm_streak = 0;
    }

    /// Stop the guard-correlation based timing updates (tracking takes over).
    pub fn stop_timing_acquisition(&mut self) {
        self.timing_acq = false;
    }

    pub fn stop_mode_detection(&mut self) {
        self.mode_acq = false;
    }

    pub fn timing_acquisition_active(&self) -> bool {
        self.timing_acq
    }

    pub fn has_timing(&self) -> bool {
        self.next_start.is_some()
    }

    /// Apply a timing correction (in samples) from the tracking unit: positive moves
    /// the FFT window later.
    pub fn adjust(&mut self, delta: i64) {
        if let Some(s) = self.next_start.as_mut() {
            *s += delta as Real;
        }
    }

    /// Absolute index of the next sample to be pushed.
    pub fn input_position(&self) -> i64 {
        self.buf_base + self.buf.len() as i64
    }

    /// Feed baseband samples. Returns mode-detection events; windows are fetched
    /// with [`Self::next_window`].
    pub fn push(&mut self, samples: &[Cplx]) -> Vec<TimeSyncEvent> {
        let mut events = Vec::new();
        if self.timing_acq || self.mode_acq {
            if !self.dec_active {
                // (Re)start the correlation path aligned to the next input sample.
                self.lpf.reset();
                self.dec.clear();
                self.dec_base = 0;
                self.next_eval = 0;
                self.dec_origin = self.input_position();
                self.dec_active = true;
            }
            self.buf.extend_from_slice(samples);
            // Centre the HamDRM band on 0 Hz, then low-pass and decimate.
            self.mix_scratch.clear();
            for &x in samples {
                self.mix_scratch
                    .push(x * Cplx::from_polar(1.0, self.band_phase));
                self.band_phase = (self.band_phase + self.band_step) % (2.0 * PI);
            }
            self.dec_scratch.clear();
            self.lpf.process(&self.mix_scratch, &mut self.dec_scratch);
            self.dec.extend_from_slice(&self.dec_scratch);
            self.evaluate(&mut events);
        } else {
            self.dec_active = false;
            self.buf.extend_from_slice(samples);
        }
        events
    }

    fn evaluate(&mut self, events: &mut Vec<TimeSyncEvent>) {
        let geoms: Vec<Geom> = self.candidates.iter().map(|&m| geom(m)).collect();
        let span = geoms.iter().map(|g| g.g + g.nu).max().unwrap_or(0);
        // The mode in use; a mode that is not a candidate (set from outside) is
        // measured too, as the last entry.
        let mut geoms = geoms;
        let sel = match self.candidates.iter().position(|&m| m == self.mode) {
            Some(i) => i,
            None => {
                geoms.push(geom(self.mode));
                geoms.len() - 1
            }
        };
        let n_cand = self.candidates.len();
        let dec_end = self.dec_base + self.dec.len() as i64;
        if self.next_eval < self.dec_base {
            self.next_eval = self.dec_base;
        }
        while self.next_eval + span as i64 <= dec_end {
            let t = (self.next_eval - self.dec_base) as usize;
            let mut metric = vec![0.0; geoms.len()];
            let mut rho = vec![0.0; geoms.len()];
            let mut coeff = vec![Cplx::new(0.0, 0.0); geoms.len()];
            for (m, g) in geoms.iter().enumerate() {
                let mut c = Cplx::new(0.0, 0.0);
                let mut p = 0.0;
                for i in 0..g.g {
                    let a = self.dec[t + i];
                    let b = self.dec[t + i + g.nu];
                    c += a * b.conj();
                    p += a.norm_sqr() + b.norm_sqr();
                }
                // ML timing metric (Dream) and the normalised correlation coefficient.
                metric[m] = c.norm() - 0.5 * p;
                rho[m] = if p > 0.0 { 2.0 * c.norm() / p } else { 0.0 };
                if p > 0.0 {
                    coeff[m] = c * (2.0 / p);
                }
            }

            if self.mode_acq {
                // Mode detection uses the normalised coefficient: the ML metric also
                // carries the symbol-periodic power fluctuation of the pilots, which
                // makes modes A and B (same 37.5 Hz symbol rate) hard to tell apart.
                self.push_mode_values(&geoms[..n_cand], &rho[..n_cand], &coeff[..n_cand]);
                self.rm_init += 1;
                if self.rm_init >= self.rm_len + RM_BLOCKS {
                    // Unlike Dream (first reliable result wins) require the same mode
                    // to win for a whole symbol, which rejects transients such as a
                    // signal starting in the middle of the observation window.
                    match self.detect_mode() {
                        Some((mode, rel)) if self.rm_candidate == Some(mode) => {
                            self.rm_streak += 1;
                            if self.rm_streak >= geom(mode).ts / STEP {
                                self.mode_acq = false;
                                events.push(TimeSyncEvent::ModeDetected {
                                    mode,
                                    reliability: rel,
                                });
                            }
                        }
                        Some((mode, _)) => {
                            self.rm_candidate = Some(mode);
                            self.rm_streak = 1;
                        }
                        None => {
                            self.rm_candidate = None;
                            self.rm_streak = 0;
                        }
                    }
                }
            }

            if self.timing_acq {
                self.timing_step(metric[sel], self.next_eval);
            }
            self.next_eval += STEP as i64;
        }
        // Drop decimated samples that are no longer needed.
        let drop = (self.next_eval - self.dec_base).max(0) as usize;
        let drop = drop.min(self.dec.len());
        if drop > 4096 {
            self.dec.drain(..drop);
            self.dec_base += drop as i64;
        }
    }

    /// Add one normalised guard correlation per mode to the sliding DFTs.
    fn push_mode_values(&mut self, geoms: &[Geom], rho: &[Real], coeff: &[Cplx]) {
        // exp(-j2π·f·n) at each mode's symbol rate f = STEP/ts cycles per evaluation,
        // with the phase computed exactly from n mod ts.
        let phasor = |g: &Geom, n: usize| {
            let k = (n * STEP) % g.ts;
            Cplx::from_polar(1.0, -2.0 * std::f64::consts::PI * k as Real / g.ts as Real)
        };
        let n = self.rm_count;
        for (m, g) in geoms.iter().enumerate() {
            let v = rho[m];
            let b = &mut self.rm_buf[m];
            b.push_back(v);
            self.rm_acc[m] += v * phasor(g, n);
            self.rm_acc_long[m] += v * phasor(g, n);
            if b.len() > self.rm_len {
                // The value leaving the short window.
                let old = b[b.len() - 1 - self.rm_len];
                self.rm_acc[m] -= old * phasor(g, n - self.rm_len);
            }
            if let Some(f) = self.fold.get_mut(m) {
                f[(n * STEP) % g.ts] += coeff[m];
                let fb = &mut self.fold_buf[m];
                fb.push_back(coeff[m]);
                if fb.len() > self.rm_len_long {
                    let old = fb.pop_front().unwrap_or_default();
                    f[((n - self.rm_len_long) * STEP) % g.ts] -= old;
                }
            }
            if b.len() > self.rm_len_long {
                let old = b.pop_front().unwrap_or(0.0);
                self.rm_acc_long[m] -= old * phasor(g, n - self.rm_len_long);
            }
        }
        self.rm_count += 1;
    }

    /// Score each mode by the strength of the symbol-rate periodicity of its guard
    /// correlation (Dream correlates with a cosine; we use the complex exponential
    /// at the exact symbol rate, which does not depend on the timing phase). The
    /// 16-symbol window decides quickly on clear signals, the 48-symbol one (lower
    /// threshold) on weak or narrow ones.
    fn detect_mode(&mut self) -> Option<(Mode, Real)> {
        let len = self.rm_buf[0].len();
        if !self.fold.is_empty() {
            let scores = self.fold_scores(len);
            self.last_mode_scores.copy_from_slice(&scores[..NUM_MODES]);
            return decide(&self.candidates, &scores, RM_RELIABILITY_FOLD);
        }
        let short: Vec<Real> = self
            .rm_acc
            .iter()
            .map(|a| a.norm() / len.min(self.rm_len).max(1) as Real)
            .collect();
        self.last_mode_scores.copy_from_slice(&short[..NUM_MODES]);
        if let Some(r) = decide(&self.candidates, &short, RM_RELIABILITY) {
            return Some(r);
        }
        // The long window decides from 1.5× the short length on, over everything
        // observed so far.
        if 2 * len >= 3 * self.rm_len {
            let long: Vec<Real> = self
                .rm_acc_long
                .iter()
                .map(|a| a.norm() / len as Real)
                .collect();
            return decide(&self.candidates, &long, RM_RELIABILITY_LONG);
        }
        None
    }

    /// The scores of the guard search. The symbol-rate line of [`Self::detect_mode`]
    /// is a weak measure for a short guard: its correlation is a narrow pulse in each
    /// symbol, with most of its energy in the harmonics. Here the complex correlation
    /// coefficients of `len` evaluations are added up by their position in the symbol
    /// of each candidate. At the guard of the right candidate they all have the same
    /// phase (2π · frequency offset · Tu) and add up; at all other places the phases
    /// are random. The score is the largest magnitude of a guard-long part. The
    /// factor √guard makes the noise of all candidates equal (a short correlation is
    /// a noisy one).
    fn fold_scores(&self, len: usize) -> Vec<Real> {
        self.candidates
            .iter()
            .zip(&self.fold)
            .map(|(&m, f)| {
                let g = geom(m);
                // A signal with the same useful part and another guard gives the
                // same level at all positions: take the mean away.
                let total: Cplx = f.iter().sum();
                let mean = total * (g.g as Real / g.ts as Real);
                let mut sum: Cplx = f[..g.g].iter().sum();
                let mut best = (sum - mean).norm_sqr();
                for i in 0..g.ts - 1 {
                    sum += f[(i + g.g) % g.ts] - f[i];
                    best = best.max((sum - mean).norm_sqr());
                }
                // `len · g / ts` values are in a part that is one guard long.
                let n = (len * g.g) as Real / g.ts as Real;
                best.sqrt() / n.max(1.0) * (g.g as Real).sqrt()
            })
            .collect()
    }

    fn timing_step(&mut self, v: Real, pos: i64) {
        if self.init_cnt > 0 {
            self.init_cnt -= 1;
            return;
        }
        // Average the correlation per position within the symbol period.
        let slot = &mut self.corr_av[self.corr_av_idx];
        *slot = (1.0 - self.lambda_co_av) * (*slot - v) + v;
        let avg = *slot;
        self.corr_av_idx += 1;
        if self.corr_av_idx == self.maxdet_len {
            self.corr_av_idx = 0;
            self.lambda_co_av = if self.lambda_co_av <= 0.1 {
                0.1
            } else {
                self.lambda_co_av / 2.0
            };
        }
        // Moving average over one guard interval ("energy" in the guard).
        self.ma.push_back(avg);
        while self.ma.len() > self.ma_len {
            self.ma.pop_front();
        }
        let ma = self.ma.iter().sum::<Real>() / self.ma.len() as Real;
        self.maxdet.push_back((ma, pos));
        while self.maxdet.len() > self.maxdet_len {
            self.maxdet.pop_front();
        }
        if self.maxdet.len() < self.maxdet_len {
            return;
        }
        let (imax, _) = self
            .maxdet
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.0.total_cmp(&b.1.0))
            .expect("non-empty");
        let center = (self.maxdet_len - 1) / 2;
        if imax == center {
            let tpos = self.maxdet[center].1;
            let candidate = (self.dec_origin + tpos * DEC as i64) as Real - self.lpf_delay;
            self.timing_candidate(candidate);
        }
    }

    /// Filter a new FFT-window start candidate (absolute index).
    fn timing_candidate(&mut self, cand: Real) {
        let ts = self.sym_len as Real;
        let Some(cur) = self.next_start else {
            self.next_start = Some(self.align_to_future(cand));
            self.first_timing = false;
            return;
        };
        // Error relative to the nearest point of the current symbol grid.
        let mut e = (cand - cur).rem_euclid(ts);
        if e >= ts / 2.0 {
            e -= ts;
        }
        if e.abs() < TIMING_BOUND {
            self.next_start = Some(cur + (1.0 - LAMBDA_START) * e);
            self.outliers = 0;
            self.outlier_sum = 0.0;
        } else {
            self.outliers += 1;
            self.outlier_sum += e;
            if self.outliers > OUTLIERS_BEFORE_RESET {
                let jump = self.outlier_sum / self.outliers as Real;
                self.next_start = Some(cur + jump);
                self.outliers = 0;
                self.outlier_sum = 0.0;
            }
        }
    }

    /// Move a grid point forward by whole symbols until it is not before data we have
    /// already dropped.
    fn align_to_future(&self, mut s: Real) -> Real {
        let ts = self.sym_len as Real;
        let earliest = match self.last_start {
            Some(l) => (l + self.sym_len as i64) as Real - ts / 2.0,
            None => self.buf_base as Real,
        };
        while s < earliest {
            s += ts;
        }
        s
    }

    /// Next FFT window, if timing is known and enough samples are buffered.
    pub fn next_window(&mut self) -> Option<SymbolWindow> {
        let s = self.next_start?;
        let start = s.round() as i64;
        let rel = start - self.buf_base;
        if rel < 0 {
            // Timing moved behind the data we kept; skip ahead one symbol.
            self.next_start = Some(s + self.sym_len as Real);
            return None;
        }
        let rel = rel as usize;
        if rel + self.fft_len > self.buf.len() {
            return None;
        }
        let samples = self.buf[rel..rel + self.fft_len].to_vec();
        let guard_corr = self.guard_correlation(rel);
        let power =
            samples.iter().map(|s| s.norm_sqr()).sum::<Real>() / samples.len().max(1) as Real;
        let shift = match self.last_start {
            Some(l) => start - (l + self.sym_len as i64),
            None => 0,
        };
        self.last_start = Some(start);
        self.next_start = Some(s + self.sym_len as Real);
        // Trim: keep one symbol of margin before the next window.
        let keep_from = (start - self.buf_base) as usize;
        if keep_from > 2 * self.sym_len {
            let d = keep_from - self.sym_len;
            self.buf.drain(..d);
            self.buf_base += d as i64;
        }
        Some(SymbolWindow {
            samples,
            start,
            shift,
            guard_corr,
            power,
        })
    }

    /// Best normalised cyclic-prefix correlation for the window at buffer index `rel`,
    /// over guard placements within ±G/2 of the window start (the timing loop may park
    /// the window anywhere in the guard, so the exact position is not a reference).
    fn guard_correlation(&self, rel: usize) -> Option<Real> {
        let g = self.sym_len - self.fft_len;
        let mut best: Option<Real> = None;
        for step in -4isize..=4 {
            let d = step * g as isize / 8;
            let first = rel as isize - g as isize + d;
            let last = rel as isize + self.fft_len as isize + d; // exclusive end of the copy
            if first < 0 || last as usize > self.buf.len() {
                continue;
            }
            let first = first as usize;
            let (mut c, mut p) = (Cplx::new(0.0, 0.0), 0.0);
            for i in 0..g {
                let (a, b) = (self.buf[first + i], self.buf[first + self.fft_len + i]);
                c += a * b.conj();
                p += a.norm_sqr() + b.norm_sqr();
            }
            let rho = if p > 0.0 { 2.0 * c.norm() / p } else { 0.0 };
            best = Some(best.map_or(rho, |b: Real| b.max(rho)));
        }
        best
    }

    /// Drop buffered samples when no timing exists yet (bounded memory).
    pub fn trim_unsynchronised(&mut self) {
        if self.next_start.is_none() && self.buf.len() > 8 * self.sym_len {
            let d = self.buf.len() - 4 * self.sym_len;
            self.buf.drain(..d);
            self.buf_base += d as i64;
        }
    }
}

/// Best mode and its ratio to the second best, if the ratio exceeds `threshold`.
fn decide(modes: &[Mode], scores: &[Real], threshold: Real) -> Option<(Mode, Real)> {
    let (best, &max) = scores
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(b.1))?;
    let second = scores
        .iter()
        .enumerate()
        .filter(|&(i, _)| i != best)
        .map(|(_, &v)| v)
        .fold(0.0, Real::max);
    let rel = if second > 0.0 {
        max / second
    } else {
        Real::INFINITY
    };
    (rel > threshold).then(|| (modes[best], rel))
}
