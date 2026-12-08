//! Conversion of raw sound-card / file samples into the complex 48 kHz stream the
//! receiver works on. Port of DecDRM's `rx/input.rs` (Dream's `CReceiveData`), cut
//! down to real audio: HamDRM is always real upper-sideband audio (`docs/spec/phy.md`
//! §1.3).
//!
//! The real signal is turned into its analytic signal (x + j·H{x}) so that
//! everything downstream can work in complex baseband. HamDRM's lowest carrier sits
//! at only ~400 Hz, so the Hilbert transformer must be much longer than DecDRM's
//! (127 taps, enough for a 12 kHz IF): 511 taps at 48 kHz reach full gain above
//! ~200 Hz, which keeps the negative-frequency image of the carriers > 60 dB down.

use crate::{Cplx, Real};
use decdrm_core::dsp::fir::AnalyticConverter;

/// Hilbert transformer length (odd). See the module docs.
const HILBERT_TAPS: usize = 511;

/// Which channel(s) of the interleaved input carry the signal.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RealChannel {
    #[default]
    Left,
    Right,
    /// (L + R) / 2 — also right for mono sources.
    Mix,
    /// (L − R) / 2.
    Diff,
}

/// A sideband of a complex-baseband (I/Q) recording of an AM or DSB transmission
/// whose audio is the HamDRM signal: the carrier sits near 0 Hz, the upper sideband
/// holds the audio spectrum and the lower sideband its mirror image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sideband {
    Upper,
    Lower,
}

/// Sideband filter length (odd) and its pass band in the audio, Hz. 511 taps with a
/// 60 dB Kaiser window have a 340 Hz transition: flat from 300 Hz to 3.2 kHz, and
/// 60 dB down below −40 Hz (the other sideband) with the carrier about 50 dB down.
const SIDEBAND_TAPS: usize = 511;
const SIDEBAND_LOW_HZ: Real = 130.0;
const SIDEBAND_HIGH_HZ: Real = 3370.0;

/// Takes one sideband of an I/Q stream as an analytic signal: a low-pass prototype
/// moved to the middle of the audio band (complex taps), after mirroring the
/// spectrum for the lower sideband.
#[derive(Debug, Clone)]
struct SidebandFilter {
    lower: bool,
    taps: Vec<Cplx>,
    history: Vec<Cplx>,
}

impl SidebandFilter {
    fn new(sideband: Sideband) -> Self {
        let fs = Real::from(crate::params::SAMPLE_RATE);
        let centre = 0.5 * (SIDEBAND_LOW_HZ + SIDEBAND_HIGH_HZ);
        let half = 0.5 * (SIDEBAND_HIGH_HZ - SIDEBAND_LOW_HZ);
        let lp = decdrm_core::dsp::fir::lowpass(SIDEBAND_TAPS, half / fs, 60.0);
        let mid = (SIDEBAND_TAPS / 2) as Real;
        // Stored reversed, so the convolution below is a plain dot product.
        let taps = lp
            .iter()
            .enumerate()
            .rev()
            .map(|(i, &h)| {
                Cplx::from_polar(
                    h,
                    2.0 * std::f64::consts::PI * centre * (i as Real - mid) / fs,
                )
            })
            .collect();
        Self {
            lower: sideband == Sideband::Lower,
            taps,
            history: vec![Cplx::new(0.0, 0.0); SIDEBAND_TAPS - 1],
        }
    }

    fn process(&mut self, input: &[Cplx], out: &mut Vec<Cplx>) {
        let n = self.taps.len();
        let mut buf = Vec::with_capacity(n - 1 + input.len());
        buf.extend_from_slice(&self.history);
        if self.lower {
            // conj mirrors the spectrum: the lower sideband becomes an upper one.
            buf.extend(input.iter().map(|z| z.conj()));
        } else {
            buf.extend_from_slice(input);
        }
        for w in buf.windows(n) {
            let (mut re, mut im) = (0.0, 0.0);
            for (x, h) in w.iter().zip(&self.taps) {
                re += x.re * h.re - x.im * h.im;
                im += x.re * h.im + x.im * h.re;
            }
            // The factor 2 gives a sideband the level of the demodulated audio.
            out.push(Cplx::new(2.0 * re, 2.0 * im));
        }
        let keep = buf.len() - (n - 1);
        self.history.copy_from_slice(&buf[keep..]);
    }
}

/// Streaming converter from interleaved `f32` frames to complex samples.
#[derive(Debug, Clone)]
pub struct InputConverter {
    channel: RealChannel,
    channels: usize,
    flip: bool,
    analytic: AnalyticConverter,
    sideband: Option<SidebandFilter>,
    iq_buf: Vec<Cplx>,
    real_buf: Vec<Real>,
    sign: Real,
}

impl InputConverter {
    /// `channels` is the number of interleaved channels of the source (1 = mono).
    /// `flip` mirrors the spectrum (an LSB receiver on a USB signal).
    /// `iq`: the input is I/Q (channels 0 and 1) and this sideband of it is taken;
    /// `channel` and `flip` then do not apply.
    pub fn new(channel: RealChannel, channels: usize, flip: bool, iq: Option<Sideband>) -> Self {
        Self {
            channel,
            channels: channels.max(1),
            flip,
            analytic: AnalyticConverter::new(HILBERT_TAPS),
            sideband: iq.map(SidebandFilter::new),
            iq_buf: Vec::new(),
            real_buf: Vec::new(),
            sign: 1.0,
        }
    }

    /// Convert interleaved frames into complex samples appended to `out`.
    pub fn process(&mut self, interleaved: &[f32], out: &mut Vec<Cplx>) {
        let ch = self.channels;
        let frames = interleaved.len() / ch;
        // A closure capturing `interleaved`; a missing channel (mono input with
        // `Right` selected) falls back to channel 0.
        let sample = |f: usize, c: usize| -> Real {
            if c < ch {
                Real::from(interleaved[f * ch + c])
            } else {
                Real::from(interleaved[f * ch])
            }
        };
        if let Some(sb) = self.sideband.as_mut() {
            self.iq_buf.clear();
            self.iq_buf
                .extend((0..frames).map(|f| Cplx::new(sample(f, 0), sample(f, 1))));
            sb.process(&self.iq_buf, out);
            return;
        }
        self.real_buf.clear();
        for f in 0..frames {
            let v = match self.channel {
                RealChannel::Left => sample(f, 0),
                RealChannel::Right => sample(f, 1),
                RealChannel::Mix if ch == 1 => sample(f, 0),
                RealChannel::Mix => 0.5 * (sample(f, 0) + sample(f, 1)),
                RealChannel::Diff => 0.5 * (sample(f, 0) - sample(f, 1)),
            };
            // Mirroring a real spectrum (f → fs/2 − f) = negating every other sample.
            // For audio this moves the signal to 21–23.6 kHz; only useful for
            // recordings made at an IF, kept for parity with DecDRM.
            let v = if self.flip {
                self.sign = -self.sign;
                v * self.sign
            } else {
                v
            };
            self.real_buf.push(v);
        }
        self.analytic.process(&self.real_buf, out);
    }
}
