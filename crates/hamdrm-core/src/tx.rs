//! HamDRM transmitter chain: MSC frame bytes → MLC → cell interleaver → cell map with
//! FAC and pilots → OFDM → real upper-sideband audio with carrier k at
//! F_dc + k·Δf (`docs/spec/phy.md` §1.3, §4–§6).
//!
//! Port of DecDRM's `tx` (Dream's `CDRMTransmitter`), reduced to HamDRM: no SDC, one
//! stream, and the output is real audio around 350 Hz instead of a complex IF.

use crate::cellmap::CellMap;
use crate::fac::{Fac, Service};
use crate::mlc::{MlcEncoder, MlcParams};
use crate::params::{FRAMES_PER_SUPERFRAME, MscConfig, Qam, SAMPLE_RATE};
use crate::{Cplx, Real};
use decdrm_core::dsp::fft::Fft;
use decdrm_core::interleave::CellInterleaver;
use std::f64::consts::PI;

/// Transmitter settings that are not part of the MSC format.
#[derive(Debug, Clone)]
pub struct TxConfig {
    pub msc: MscConfig,
    pub service: Service,
    /// Station label (callsign), at most 9 characters.
    pub label: String,
    /// FAC extension byte (bits 32–39); 0 for plain HamDRM.
    pub ext: u8,
    /// Audio frequency of carrier k = 0, Hz.
    pub dc_freq: Real,
    /// RMS output level (full scale = 1.0).
    pub rms: Real,
    /// Peak reduction; `None`: the plain OFDM signal.
    pub clip: Option<Clip>,
}

/// Peak reduction by clipping and filtering (J. Armstrong, "Peak-to-average power
/// reduction for OFDM by repeated clipping and frequency domain filtering",
/// Electronics Letters 38, 2002).
///
/// An OFDM symbol is the sum of many carriers, so its envelope has peaks about
/// 10 dB above the mean power. An SSB transmitter is limited by its peak power, so
/// the mean power must stay that far below the limit. Each symbol is clipped at
/// `ratio_db` above the mean power and then filtered in the frequency domain: all
/// energy outside the carriers goes away, and the pilot and FAC cells get their
/// exact values back. What stays is a small error on the MSC cells, which the code
/// corrects. The filter lets the peaks grow again in part, so the two steps repeat
/// `passes` times.
///
/// The envelope of the audio's analytic signal (which is the envelope of the SSB
/// signal on the air) is the magnitude of the complex OFDM symbol, because all
/// carriers are above 0 Hz: the clip acts on the true envelope.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Clip {
    /// The clip level above the mean power of the signal, dB.
    pub ratio_db: Real,
    /// Clip and filter passes (1 to 8 make sense).
    pub passes: usize,
}

impl TxConfig {
    pub fn new(msc: MscConfig, label: &str) -> Self {
        Self {
            msc,
            service: Service::Data { packet_id: 0 },
            label: label.to_string(),
            ext: 0,
            dc_freq: crate::params::DEFAULT_DC_FREQ,
            rms: 0.2,
            clip: None,
        }
    }
}

/// One-frame-at-a-time transmitter.
pub struct Transmitter {
    cfg: TxConfig,
    map: CellMap,
    fac_enc: MlcEncoder,
    msc_enc: MlcEncoder,
    interleaver: CellInterleaver,
    fft: Fft,
    frame: u8,
    /// Mixer phase (radians) of the F_dc up-shift, continuous across symbols.
    phase: Real,
    gain: Real,
    work: Vec<Cplx>,
    /// SuperTEST: the BPSK symbols (±1) for the two outer frequency pilots of the
    /// next OFDM symbols; empty: plain pilots.
    test_symbols: std::collections::VecDeque<i8>,
    /// The next frame says that the guard interval changes to this one, with
    /// this number of frames still to come after it (`Fac::guard_note`).
    guard_note: Option<(crate::params::Guard, u8)>,
    /// SuperTEST: the FAC is in BPSK (`crate::testfac`), with this mode and
    /// interleaver depth code.
    test_fac: Option<(u8, u8)>,
    /// Frame in the cycle of the BPSK FAC.
    test_index: u8,
    /// The carrier numbers of those pilots.
    test_k: [i32; 2],
    /// The cells of the symbol in work, before the clip.
    cells: Vec<Cplx>,
    /// For each FFT bin of the symbol in work: 0 = no carrier, 1 = MSC cell (takes
    /// the clip error), 2 = a cell that keeps its exact value.
    bin_kind: Vec<u8>,
}

impl Transmitter {
    pub fn new(cfg: TxConfig) -> Self {
        let map = CellMap::new(cfg.msc.layout);
        let n_mux = map.msc_cells_per_frame;
        let msc_enc = MlcEncoder::new(MlcParams::for_config(&cfg.msc, n_mux));
        let n = map.mode().fft_size();
        // Real output Re{x·e^{jωn}} has half the power of x; x's power per sample is
        // the cell power summed over a symbol (unnormalised IFFT).
        let gain = cfg.rms * (2.0 / map.avg_power_per_symbol).sqrt();
        Self {
            interleaver: CellInterleaver::new(n_mux, cfg.msc.interleave.depth()),
            fac_enc: MlcEncoder::new(MlcParams::fac()),
            msc_enc,
            fft: Fft::new(n),
            frame: 0,
            phase: 0.0,
            gain,
            work: vec![Cplx::new(0.0, 0.0); n],
            cells: vec![Cplx::new(0.0, 0.0); n],
            bin_kind: vec![0; n],
            test_symbols: std::collections::VecDeque::new(),
            guard_note: None,
            test_fac: None,
            test_index: 0,
            test_k: crate::testcarrier::test_carriers(map.mode()),
            map,
            cfg,
        }
    }

    /// SuperTEST: BPSK symbols (±1) for the middle frequency pilot, one for each of
    /// the next OFDM symbols (`crate::testcarrier`).
    pub fn push_test_symbols(&mut self, symbols: &[i8]) {
        self.test_symbols.extend(symbols);
    }

    /// SuperTEST: send the FAC in BPSK with this SuperHAMDRM mode and interleaver
    /// depth code (`crate::testfac`); `None`: the HamDRM FAC.
    pub fn set_test_fac(&mut self, mode_depth: Option<(u8, u8)>) {
        self.test_fac = mode_depth;
    }

    /// The next frame announces a change of the guard interval
    /// (`Fac::guard_note`): the new guard, and the frames with the old guard
    /// that still come after that frame (2, 1 or 0).
    pub fn set_guard_note(&mut self, guard: crate::params::Guard, frames_after: u8) {
        self.guard_note = Some((guard, frames_after.min(2)));
    }

    /// OFDM symbols in a frame.
    pub fn symbols_per_frame(&self) -> usize {
        self.map.symbols_per_frame
    }

    /// Set or remove the peak reduction, from the next frame on.
    pub fn set_clip(&mut self, clip: Option<Clip>) {
        self.cfg.clip = clip;
    }

    /// Clip and filter the symbol in `work` (time domain); `cells` and `bin_kind`
    /// describe it in the frequency domain.
    fn clip_symbol(&mut self, clip: Clip) {
        let n = self.work.len();
        // The IFFT has no scale factor: the mean power of a sample is the power of
        // the cells of a symbol.
        let limit = 10f64.powf(clip.ratio_db / 20.0) * self.map.avg_power_per_symbol.sqrt();
        for _ in 0..clip.passes {
            let mut clipped = false;
            for v in &mut self.work {
                let a = v.norm();
                if a > limit {
                    *v *= limit / a;
                    clipped = true;
                }
            }
            if !clipped {
                return;
            }
            self.fft.forward(&mut self.work);
            // A clip makes all carriers smaller by one factor and adds an error
            // that does not depend on the cells (Bussgang). The pilots get their
            // values back, so the MSC cells must get the factor back too: if not,
            // the receiver, which scales by the pilots, sees QAM points that are
            // too small.
            let (mut num, mut den) = (0.0, 0.0);
            for ((v, &kind), &cell) in self.work.iter().zip(&self.bin_kind).zip(&self.cells) {
                if kind == 1 {
                    num += (*v * cell.conj()).re;
                    den += cell.norm_sqr();
                }
            }
            let factor = if den > 0.0 {
                (num / (den * n as Real)).clamp(0.5, 1.0)
            } else {
                1.0
            };
            for ((v, &kind), &cell) in self.work.iter_mut().zip(&self.bin_kind).zip(&self.cells) {
                *v = match kind {
                    0 => Cplx::new(0.0, 0.0),
                    1 => *v / (n as Real * factor),
                    _ => cell,
                };
            }
            self.fft.inverse(&mut self.work);
        }
    }

    /// Change the service (data / audio) and extension byte from the next frame on.
    pub fn set_service(&mut self, service: Service, ext: u8) {
        self.cfg.service = service;
        self.cfg.ext = ext;
    }

    pub fn config(&self) -> &TxConfig {
        &self.cfg
    }

    /// Information bits per MSC frame (iNumDecodedBitsMSC).
    pub fn msc_bits(&self) -> usize {
        self.msc_enc.params().total_bits()
    }

    /// Bytes per MSC frame (EasyDRF's streamlen); one packet of `packlen + 3` bytes.
    pub fn frame_bytes(&self) -> usize {
        self.msc_bits() / 8
    }

    /// Packet data-field length (EasyDRF `calcpacklen`, `callsign2.cpp:91-95`).
    pub fn packet_len(&self) -> usize {
        self.frame_bytes() - 3
    }

    /// Modulate one transmission frame carrying `msc` (at most [`Self::frame_bytes`]
    /// bytes; shorter is zero padded). Appends 19 200 samples to `out`.
    pub fn push_frame(&mut self, msc: &[u8], out: &mut Vec<f32>) {
        let nbits = self.msc_bits();
        let mut bits = vec![0u8; nbits];
        for (i, b) in bits.iter_mut().enumerate().take(msc.len() * 8) {
            *b = (msc[i / 8] >> (7 - i % 8)) & 1;
        }
        let mut msc_cells = Vec::new();
        self.msc_enc.encode(&bits, &mut msc_cells);
        let msc_cells = self.interleaver.push(&msc_cells);

        let ext = if self.cfg.msc.qam == Qam::Qam4 && self.cfg.msc.protection == 0 {
            // Our own 4-QAM rate 1/2 is flagged so that legacy receivers ignore it.
            self.cfg.ext | crate::fac::EXT_QAM4_HALF
        } else {
            self.cfg.ext
        };
        self.emit_frame(&msc_cells, ext, out);
    }

    /// Modulate one transmission frame from its MSC cells as they go on the air
    /// (no MLC, no cell interleaver): for the SuperHAMDRM modes, which make their
    /// own cells. The FAC carries the extension byte `ext`.
    pub fn push_cells(&mut self, msc_cells: &[Cplx], ext: u8, out: &mut Vec<f32>) {
        assert_eq!(msc_cells.len(), self.map.msc_cells_per_frame);
        self.emit_frame(msc_cells, ext, out);
    }

    /// MSC cells in a frame.
    pub fn msc_cells(&self) -> usize {
        self.map.msc_cells_per_frame
    }

    fn emit_frame(&mut self, msc_cells: &[Cplx], ext: u8, out: &mut Vec<f32>) {
        let note = self.guard_note.take();
        if let Some((_, after)) = note {
            self.frame = 2 - after;
        }
        let (protection, service) = match note {
            Some((guard, _)) => {
                let (protection, packet_id) = Fac::guard_code(guard);
                (protection, Service::Data { packet_id })
            }
            None => (self.cfg.msc.protection, self.cfg.service),
        };
        let fac = Fac {
            frame: self.frame,
            bandwidth: self.cfg.msc.layout.bandwidth,
            interleave: self.cfg.msc.interleave,
            qam: self.cfg.msc.qam,
            protection,
            service,
            label: Fac::label_part(&self.cfg.label, self.frame),
            ext,
        };
        let mut fac_cells = Vec::new();
        self.fac_enc.encode(&fac.encode(), &mut fac_cells);
        if let Some((mode, depth)) = self.test_fac {
            let index = self.test_index;
            self.test_index = (index + 1) % crate::testfac::CYCLE;
            let (index, payload) = match note {
                // The frames 13, 14, 15: a change of the guard interval.
                Some((guard, after)) => {
                    let (protection, packet_id) = Fac::guard_code(guard);
                    (15 - after, u8::from(protection == 0) << 2 | packet_id)
                }
                None if index == 9 => (9, crate::testfac::TestFac::mode_payload(mode, depth)),
                None => (
                    index,
                    self.cfg
                        .label
                        .as_bytes()
                        .get(usize::from(index))
                        .map_or(0, |c| c & 127),
                ),
            };
            fac_cells = crate::testfac::TestFac {
                index,
                bandwidth: self.cfg.msc.layout.bandwidth,
                payload,
            }
            .encode();
        }

        let (mut mi, mut fi) = (0, 0);
        let mode = self.map.mode();
        let (n, g) = (mode.fft_size(), mode.guard_len());
        let w = 2.0 * PI * self.cfg.dc_freq / f64::from(SAMPLE_RATE);
        for s in 0..self.map.symbols_per_frame {
            self.work.iter_mut().for_each(|v| *v = Cplx::new(0.0, 0.0));
            self.bin_kind.iter_mut().for_each(|k| *k = 0);
            let test = self.test_symbols.pop_front();
            for (c, (&ty, &pilot)) in self
                .map
                .symbol_cells(s)
                .iter()
                .zip(self.map.symbol_pilots(s))
                .enumerate()
            {
                let v = if ty.is_msc() {
                    mi += 1;
                    msc_cells[mi - 1]
                } else if ty.is_fac() {
                    fi += 1;
                    fac_cells[fi - 1]
                } else {
                    pilot
                };
                let k = self.map.carrier_index(c);
                // SuperTEST: the tone stays, the BPSK symbol is at 90° to it.
                let v = match test {
                    Some(a) if self.test_k.contains(&k) => {
                        v * Cplx::new(1.0, Real::from(a) * crate::testcarrier::level())
                    }
                    _ => v,
                };
                let bin = k.rem_euclid(n as i32) as usize;
                self.work[bin] = v;
                self.bin_kind[bin] = if ty.is_msc() { 1 } else { 2 };
            }
            if self.cfg.clip.is_some() {
                self.cells.copy_from_slice(&self.work);
            }
            self.fft.inverse(&mut self.work);
            if let Some(clip) = self.cfg.clip {
                self.clip_symbol(clip);
            }
            // Cyclic prefix then useful part, shifted up by F_dc.
            for i in (n - g..n).chain(0..n) {
                let z = self.work[i] * Cplx::from_polar(self.gain, self.phase);
                out.push(z.re as f32);
                self.phase = (self.phase + w) % (2.0 * PI);
            }
        }
        debug_assert_eq!(mi, self.map.msc_cells_per_frame);
        self.frame = (self.frame + 1) % FRAMES_PER_SUPERFRAME as u8;
    }
}

/// The peak reduction of each SuperHAMDRM mode: the clip level, dB above the mean
/// power, with 8 passes. A strong code takes a hard clip; 64-QAM at a high rate
/// takes little. Each level costs 0.5 dB or less at the receiver (measured for
/// modes 1, 3, 4, 6, 8, 10 and 11 in white noise, `docs/DESIGN.md`, *Peak
/// reduction*; the others have the level of their neighbour).
const SUPER_CLIP_DB: [Real; 12] = [5.0, 5.0, 5.0, 5.0, 6.0, 6.0, 6.0, 7.0, 7.0, 7.0, 7.0, 8.0];

/// The peak reduction that [`SuperTransmitter`] uses for ladder mode `mode`.
pub fn super_clip(mode: usize) -> Option<Clip> {
    SUPER_CLIP_DB.get(mode).map(|&ratio_db| Clip {
        ratio_db,
        passes: 8,
    })
}

/// Transmitter of a SuperHAMDRM mode: groups of payload bytes → audio.
///
/// The peak reduction of the mode ([`super_clip`]) is on; `transmitter().set_clip`
/// changes it.
///
/// The OFDM signal, pilots and FAC are those of [`Transmitter`]; the MSC cells come
/// from `hamdrm_super` (LDPC + BCH, group header, cell interleaver).
pub struct SuperTransmitter {
    tx: Transmitter,
    enc: hamdrm_super::GroupEncoder,
    /// The OFDM mode with the guard interval to change to after the next group.
    next_guard: Option<crate::params::Mode>,
    /// SuperTEST: the message carrier is on.
    test: bool,
    /// Symbols of the present test message that are not sent yet.
    test_left: usize,
    /// Messages sent: the even ones have the mode, the odd ones the callsign.
    test_count: usize,
}

/// A band-pass filter for the transmit signal: it takes away the sidebands of
/// the OFDM signal below the first and above the last carrier.
///
/// An OFDM symbol has a sharp start and end, so each carrier has sidebands that
/// fall slowly (about 6 dB for each doubling of the distance). The filter is a
/// linear-phase FIR (Kaiser window): flat to one carrier outside the band, then
/// 60 dB down after 50 Hz. In the band it is a plain delay of 35 ms, so only
/// the carriers at the two ends see a small change.
pub struct BandFilter {
    taps: Vec<f32>,
    /// The last `taps.len() − 1` input samples.
    history: Vec<f32>,
}

impl BandFilter {
    /// The filter for the carriers of `layout` with the DC carrier at `dc_freq`.
    pub fn new(layout: crate::params::Layout, dc_freq: Real) -> Self {
        const TRANSITION_HZ: Real = 50.0;
        const STOP_DB: Real = 60.0;
        let fs = Real::from(SAMPLE_RATE);
        let (kmin, kmax) = layout.carrier_range();
        let df = layout.mode.carrier_spacing();
        // The −6 dB points: half a transition outside the flat part.
        let low = (dc_freq + (Real::from(kmin) - 1.0) * df - TRANSITION_HZ / 2.0).max(0.0);
        let high = dc_freq + (Real::from(kmax) + 1.0) * df + TRANSITION_HZ / 2.0;
        // Kaiser's rules for the length and the window.
        let half = ((STOP_DB - 8.0) / (2.285 * 2.0 * PI * TRANSITION_HZ / fs) / 2.0).ceil() as i64;
        let beta = 0.1102 * (STOP_DB - 8.7);
        let i0 = |x: Real| -> Real {
            let (mut sum, mut term) = (1.0, 1.0);
            for k in 1..40 {
                term *= (x / 2.0 / Real::from(k)).powi(2);
                sum += term;
            }
            sum
        };
        let lowpass = |f: Real, n: i64| -> Real {
            if n == 0 {
                2.0 * f / fs
            } else {
                (2.0 * PI * f * n as Real / fs).sin() / (PI * n as Real)
            }
        };
        let taps: Vec<f32> = (-half..=half)
            .map(|n| {
                let w = i0(beta * (1.0 - (n as Real / half as Real).powi(2)).sqrt()) / i0(beta);
                ((lowpass(high, n) - lowpass(low, n)) * w) as f32
            })
            .collect();
        Self {
            history: vec![0.0; taps.len() - 1],
            taps,
        }
    }

    /// The delay of the filter, samples.
    pub fn delay(&self) -> usize {
        self.taps.len() / 2
    }

    /// Filter `samples` in place; the stream continues from the last call.
    pub fn process(&mut self, samples: &mut [f32]) {
        let n = self.taps.len();
        let mut x = std::mem::take(&mut self.history);
        x.extend_from_slice(samples);
        for (i, out) in samples.iter_mut().enumerate() {
            *out = x[i..i + n]
                .iter()
                .zip(self.taps.iter().rev())
                .map(|(a, b)| a * b)
                .sum();
        }
        x.drain(..x.len() - (n - 1));
        self.history = x;
    }
}

/// Frames without data between the tune and the first group of a transmission.
pub const LEAD_FRAMES: usize = 3;

impl SuperTransmitter {
    /// `mode` is the index in `hamdrm_super::LADDER`. `None` for an unknown mode.
    pub fn new(layout: crate::params::Layout, mode: usize, label: &str) -> Option<Self> {
        let d = TxConfig::new(MscConfig::default_picture(), label);
        Self::with_level(layout, mode, label, d.dc_freq, d.rms)
    }

    /// As [`Self::new`], with the audio frequency of carrier 0 and the RMS level.
    pub fn with_level(
        layout: crate::params::Layout,
        mode: usize,
        label: &str,
        dc_freq: Real,
        rms: Real,
    ) -> Option<Self> {
        Self::with_depth(layout, mode, label, dc_freq, rms, 1)
    }

    /// As [`Self::with_level`], with an interleaver over `depth` groups (one of
    /// `hamdrm_super::DEPTHS`). [`Self::push_tail`] then sends `depth − 1` more
    /// groups.
    pub fn with_depth(
        layout: crate::params::Layout,
        mode: usize,
        label: &str,
        dc_freq: Real,
        rms: Real,
        depth: usize,
    ) -> Option<Self> {
        // What the FAC says to legacy receivers: 4-QAM data, short interleaver.
        let msc = MscConfig {
            layout,
            qam: Qam::Qam4,
            protection: 1,
            interleave: crate::params::Interleave::Short,
        };
        let mut cfg = TxConfig::new(msc, label);
        cfg.dc_freq = dc_freq;
        cfg.rms = rms;
        cfg.clip = super_clip(mode);
        let tx = Transmitter::new(cfg);
        let enc = hamdrm_super::GroupEncoder::with_depth(mode, tx.msc_cells(), depth)?;
        Some(Self {
            tx,
            enc,
            next_guard: None,
            test: false,
            test_left: 0,
            test_count: 0,
        })
    }

    pub fn layout(&self) -> &hamdrm_super::GroupLayout {
        self.enc.layout()
    }

    /// Payload bytes of one group.
    pub fn group_bytes(&self) -> usize {
        self.enc.layout().payload_bytes()
    }

    /// Seconds of audio for one group.
    pub fn group_seconds(&self) -> Real {
        self.enc.layout().frames as Real * self.tx.config().msc.layout.mode.frame_seconds()
    }

    /// Set the output level and the audio frequency of carrier 0.
    pub fn transmitter(&mut self) -> &mut Transmitter {
        &mut self.tx
    }

    /// Modulate one group carrying `payload` ([`Self::group_bytes`] bytes; shorter is
    /// zero padded). Appends the samples of each frame of the group to `out` (19 200
    /// with a HamDRM guard interval).
    pub fn push_group(&mut self, payload: &[u8], out: &mut Vec<f32>) {
        let mut data = vec![0u8; self.group_bytes()];
        let n = payload.len().min(data.len());
        data[..n].copy_from_slice(&payload[..n]);
        let cells = self.enc.encode(&data);
        let ext = crate::fac::EXT_SUPER | self.enc.layout().mode as u8;
        let frames = self.enc.layout().frames;
        for (i, frame) in cells.chunks(self.tx.msc_cells()).enumerate() {
            self.test_frame(i);
            // The last two frames of the group and one frame after it say that
            // the guard interval changes.
            if let Some(next) = self.next_guard.filter(|_| i + 2 >= frames) {
                self.tx.set_guard_note(next.guard(), (frames - i) as u8);
            }
            self.tx.push_cells(frame, ext, out);
        }
        if let Some(next) = self.next_guard.take() {
            self.tx.set_guard_note(next.guard(), 0);
            self.tail_frame(out);
            let mut cfg = self.tx.config().clone();
            cfg.msc.layout = crate::params::Layout::new(next, cfg.msc.layout.bandwidth);
            self.tx = Transmitter::new(cfg);
            // A new SuperTEST message starts with the next frame.
            self.test_left = 0;
            let test = self.test;
            self.set_test(test);
        }
    }

    /// The interleaver depth, groups.
    pub fn depth(&self) -> usize {
        self.enc.depth()
    }

    /// Change the SuperHAMDRM mode, between two groups. With an interleaver over
    /// groups this first sends `depth − 1` groups without data in the old mode
    /// (the interleaver still holds cells of the last groups). The receiver
    /// follows the group header. `false` for a mode that this layout cannot
    /// carry; nothing changes then.
    pub fn set_mode(&mut self, mode: usize, out: &mut Vec<f32>) -> bool {
        if mode == self.enc.layout().mode {
            return true;
        }
        let depth = self.enc.depth();
        let Some(enc) = hamdrm_super::GroupEncoder::with_depth(mode, self.tx.msc_cells(), depth)
        else {
            return false;
        };
        for _ in 1..depth {
            self.push_group(&[], out);
        }
        self.enc = enc;
        if self.tx.config().clip.is_some() {
            self.tx.set_clip(super_clip(mode));
        }
        let test = self.test;
        self.set_test(test);
        true
    }

    /// End a transmission: with an interleaver over groups, `depth − 1` groups
    /// without data, then one more frame (pilots, FAC and cells without data: random
    /// QPSK). The
    /// receiver needs the symbols after a frame to estimate the channel in it, so
    /// without this frame the last group can lose its last frame.
    pub fn push_tail(&mut self, out: &mut Vec<f32>) {
        // The interleaver over groups still holds cells of the last groups.
        for _ in 1..self.enc.depth() {
            self.push_group(&[], out);
        }
        self.tail_frame(out);
    }

    /// The usual start of a transmission ([`Self::push_lead`]): one second of
    /// tune and [`LEAD_FRAMES`] frames without data. Returns the samples added.
    ///
    /// Measured in white noise, mode 1 (QPSK 1/4), blocks of the first group
    /// that decode: at −2 dB 0 of 24 without this start and 19 of 24 with it;
    /// at −1 dB 7 and 24 of 24.
    pub fn push_start(&mut self, out: &mut Vec<f32>) -> usize {
        let before = out.len();
        self.push_lead(self.lead_tune_symbols(), LEAD_FRAMES, out);
        out.len() - before
    }

    /// OFDM symbol periods in one second.
    fn lead_tune_symbols(&self) -> usize {
        let mode = self.tx.config().msc.layout.mode;
        (crate::params::SAMPLE_RATE as usize).div_ceil(mode.symbol_len())
    }

    /// The samples that [`Self::push_start`] adds.
    pub fn start_samples(&self) -> usize {
        let mode = self.tx.config().msc.layout.mode;
        self.lead_tune_symbols() * mode.symbol_len() + LEAD_FRAMES * mode.frame_samples()
    }

    /// The start of a transmission: a short tune, then frames without data.
    ///
    /// - `tune_symbols` OFDM symbol periods of the three frequency pilots and
    ///   nothing else (with the SuperTEST message, if that is on). The frequency
    ///   search of a receiver finishes in this time.
    /// - `frames` frames with pilots and FAC and no data, as the last frames of
    ///   a group before the first one. A receiver finds the symbol and the
    ///   frame timing on them, so it has the lock when the first group starts.
    pub fn push_lead(&mut self, tune_symbols: usize, frames: usize, out: &mut Vec<f32>) {
        let cfg = self.tx.config();
        let depth = hamdrm_super::DEPTHS
            .iter()
            .position(|&d| d == self.enc.depth())
            .unwrap_or(0) as u8;
        let mut tune = crate::testcarrier::TuneSignal::new(
            cfg.msc.layout,
            self.enc.layout().mode as u8,
            depth,
            &cfg.label,
            cfg.dc_freq,
            cfg.rms,
        );
        tune.set_plain(!self.test);
        for _ in 0..tune_symbols {
            tune.push_symbol(out);
        }
        let group = self.enc.layout().frames;
        for i in 0..frames {
            self.idle_frame((group + i).saturating_sub(frames) % group, out);
        }
    }

    /// One frame without data (pilots, FAC, random QPSK cells).
    fn tail_frame(&mut self, out: &mut Vec<f32>) {
        self.idle_frame(0, out);
    }

    /// One frame without data, as frame `frame` of a group.
    fn idle_frame(&mut self, frame: usize, out: &mut Vec<f32>) {
        // Random QPSK cells: equal cells would add up to one large peak.
        let mut x: u32 = 0x1234_5678;
        let cells: Vec<Cplx> = (0..self.tx.msc_cells())
            .map(|_| {
                x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let v = std::f64::consts::FRAC_1_SQRT_2;
                Cplx::new(
                    if x & 0x8000_0000 == 0 { v } else { -v },
                    if x & 0x4000_0000 == 0 { v } else { -v },
                )
            })
            .collect();
        let ext = crate::fac::EXT_SUPER | self.enc.layout().mode as u8;
        self.test_frame(frame);
        self.tx.push_cells(&cells, ext, out);
    }

    /// Change the guard interval after the next group: `mode` is the OFDM mode
    /// with the new guard (`Mode::with_guard`; the same numerology).
    ///
    /// The last two frames of that group and one more frame without data say
    /// in the FAC that the guard changes and when (`Fac::guard_note`), so the
    /// receiver changes at the same frame. The interleaver over groups
    /// continues. `false` if `mode` has another number of data cells; nothing
    /// changes then.
    pub fn set_guard(&mut self, mode: crate::params::Mode) -> bool {
        let now = self.tx.config().msc.layout;
        if now.mode.symbol_len() == mode.symbol_len() && now.mode.fft_size() == mode.fft_size() {
            self.next_guard = None;
            return true;
        }
        let map = crate::cellmap::CellMap::new(crate::params::Layout::new(mode, now.bandwidth));
        if map.msc_cells_per_frame != self.tx.msc_cells() {
            return false;
        }
        self.next_guard = Some(mode);
        true
    }

    /// The OFDM mode (with its guard interval) in use now.
    pub fn ofdm_mode(&self) -> crate::params::Mode {
        self.tx.config().msc.layout.mode
    }

    /// SuperTEST (`crate::testcarrier`): put the message of mode, interleaver depth
    /// and group timing on the middle frequency pilot.
    pub fn set_test(&mut self, on: bool) {
        self.test = on;
        let mode = self.enc.layout().mode as u8;
        let depth = hamdrm_super::DEPTHS
            .iter()
            .position(|&d| d == self.enc.depth())
            .unwrap_or(0) as u8;
        self.tx.set_test_fac(on.then_some((mode, depth)));
    }

    /// Before frame `frame` of a group: start a test message if the last one is
    /// complete.
    fn test_frame(&mut self, frame: usize) {
        if !self.test {
            return;
        }
        if self.test_left == 0 {
            use crate::testcarrier::TestMessage;
            // Each second message: one character of the callsign.
            let number = self.test_count;
            self.test_count += 1;
            let message = if number % 2 == 1 {
                let call = &self.tx.config().label;
                TestMessage::call(call, number / 2 % TestMessage::call_messages(call))
            } else {
                TestMessage {
                    mode: self.enc.layout().mode as u8,
                    depth: hamdrm_super::DEPTHS
                        .iter()
                        .position(|&d| d == self.enc.depth())
                        .unwrap_or(0) as u8,
                    offset: (frame & 63) as u8,
                }
            };
            self.tx.push_test_symbols(&message.symbols());
            self.test_left = crate::testcarrier::MSG_SYMBOLS;
        }
        self.test_left = self.test_left.saturating_sub(self.tx.symbols_per_frame());
    }
}
