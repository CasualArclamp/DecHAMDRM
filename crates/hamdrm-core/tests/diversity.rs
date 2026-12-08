//! Diversity reception ([`hamdrm_core::rx::diversity`]): HamDRM in the audio of an
//! AM transmitter, received as I/Q through a fading channel, so the two sidebands
//! fade selectively and not together.
//!
//! The transmitted complex baseband is carrier + audio (both sidebands). The whole
//! of it goes through DecDRM's channel simulator, then complex white noise is
//! added. The SNR is that of one sideband in [`SNR_REF_BW_HZ`].

use decdrm_core::channel::{ChannelConfig, ChannelModel, ChannelSimulator, Path, Rng};
use hamdrm_core::params::{Bandwidth, Interleave, Layout, Mode, MscConfig, Qam, SAMPLE_RATE};
use hamdrm_core::rx::diversity::{DiversityInput, DiversityReceiver};
use hamdrm_core::rx::{ReceiverConfig, ReceiverEvent, SNR_REF_BW_HZ, Sideband};
use hamdrm_core::tx::{Transmitter, TxConfig};
use hamdrm_core::{Cplx, Real};
use std::collections::HashSet;

fn config() -> MscConfig {
    MscConfig {
        layout: Layout::new(Mode::B, Bandwidth::Wide),
        qam: Qam::Qam4,
        protection: 1,
        interleave: Interleave::Long,
    }
}

/// `frames` frames of random bytes as TX audio, and the frames sent.
fn transmit(frames: usize, seed: u64) -> (Vec<Real>, Vec<Vec<u8>>) {
    let mut rng = Rng::new(seed);
    let mut tx = Transmitter::new(TxConfig::new(config(), "TEST1"));
    let mut audio: Vec<f32> = vec![0.0; SAMPLE_RATE as usize / 2];
    let mut sent = Vec::new();
    for _ in 0..frames {
        let bytes = rng.bytes(tx.frame_bytes());
        tx.push_frame(&bytes, &mut audio);
        sent.push(bytes);
    }
    audio.extend(std::iter::repeat_n(0.0, SAMPLE_RATE as usize * 3));
    (audio.iter().map(|&v| Real::from(v)).collect(), sent)
}

/// The audio on an AM carrier with noise, as interleaved I/Q; `fading`: through a
/// two-path channel (2 ms apart, 1 Hz Doppler spread each).
fn am_channel(audio: &[Real], snr_db: Real, seed: u64, fading: bool) -> Vec<f32> {
    let active: Vec<Real> = audio.iter().copied().filter(|v| v.abs() > 1e-9).collect();
    let p = active.iter().map(|v| v * v).sum::<Real>() / active.len().max(1) as Real;
    let carrier = 3.0 * p.sqrt();
    let z: Vec<Cplx> = audio.iter().map(|&a| Cplx::new(carrier + a, 0.0)).collect();
    let model = if fading {
        ChannelModel::custom(vec![
            Path::new(0.0, 1.0, 0.0, 1.0),
            Path::new(2.0, 1.0, 0.0, 1.0),
        ])
    } else {
        ChannelModel::awgn()
    };
    let cfg = ChannelConfig {
        model,
        snr_db: None,
        freq_offset_hz: 0.0,
        sample_rate_offset_ppm: 0.0,
        seed,
    };
    let mut sim = ChannelSimulator::with_reference(1.0, SNR_REF_BW_HZ, SNR_REF_BW_HZ, cfg);
    let mut y = Vec::new();
    for c in z.chunks(4096) {
        sim.process(c, &mut y);
    }
    // One sideband holds half the audio power. Complex noise of variance σ² has
    // σ²/fs per Hz.
    let fs = Real::from(SAMPLE_RATE);
    let sigma = (0.5 * p / 10f64.powf(snr_db / 10.0) / SNR_REF_BW_HZ * fs).sqrt();
    let mut rng = Rng::new(seed ^ 0x5eed);
    let scale = 0.2 / carrier;
    let mut out = Vec::with_capacity(2 * y.len());
    for v in y {
        let n = Cplx::new(rng.gaussian(), rng.gaussian()) * (sigma / 2f64.sqrt());
        let s = (v + n) * scale;
        out.push(s.re as f32);
        out.push(s.im as f32);
    }
    out
}

/// How many of the sent frames come out of `inputs` (recordings pushed in step).
fn received(inputs: &[(DiversityInput, &[f32])], sent: &[Vec<u8>]) -> usize {
    let kinds: Vec<DiversityInput> = inputs.iter().map(|(k, _)| *k).collect();
    let mut rx = DiversityReceiver::new(&kinds, &ReceiverConfig::default());
    let mut got = HashSet::new();
    let mut take = |events: Vec<ReceiverEvent>| {
        for ev in events {
            if let ReceiverEvent::Msc(m) = ev
                && let Some(i) = sent.iter().position(|s| *s == m.bytes)
            {
                got.insert(i);
            }
        }
    };
    let longest = inputs.iter().map(|(_, s)| s.len()).max().unwrap_or(0);
    for from in (0..longest).step_by(9600) {
        for (i, (_, s)) in inputs.iter().enumerate() {
            if from < s.len() {
                take(rx.push(i, &s[from..(from + 9600).min(s.len())]));
            }
        }
    }
    take(rx.flush());
    eprintln!("  {:?}", rx.stats());
    got.len()
}

#[test]
fn clean_am_decodes_from_each_sideband_and_both() {
    let (audio, sent) = transmit(20, 1);
    let iq = am_channel(&audio, 30.0, 1, false);
    for kind in [
        DiversityInput::Iq,
        DiversityInput::IqSideband(Sideband::Upper),
        DiversityInput::IqSideband(Sideband::Lower),
    ] {
        let n = received(&[(kind, &iq)], &sent);
        // The long interleaver may keep the last four frames, and a branch that
        // starts on the noise before the signal acquires a few frames late.
        let least = if kind == DiversityInput::Iq { 16 } else { 12 };
        assert!(n >= least, "{kind:?}: {n}");
    }
}

#[test]
fn two_sidebands_beat_one_in_selective_fading() {
    let (audio, sent) = transmit(60, 2);
    let iq = am_channel(&audio, 9.0, 11, true);
    let upper = received(&[(DiversityInput::IqSideband(Sideband::Upper), &iq)], &sent);
    let lower = received(&[(DiversityInput::IqSideband(Sideband::Lower), &iq)], &sent);
    let both = received(&[(DiversityInput::Iq, &iq)], &sent);
    eprintln!(
        "upper {upper}, lower {lower}, both {both} of {}",
        sent.len()
    );
    assert!(both >= upper.max(lower), "{upper} {lower} {both}");
    assert!(both >= 50, "{upper} {lower} {both}");
}

#[test]
fn two_recordings_pair_by_content() {
    let (audio, sent) = transmit(60, 3);
    let a = am_channel(&audio, 6.0, 21, true);
    // The second receiver started 0.9 s earlier and has its own channel.
    let mut b = vec![0.0f32; 2 * (SAMPLE_RATE as usize * 9 / 10)];
    b.extend(am_channel(&audio, 6.0, 22, true));
    let one = received(&[(DiversityInput::Iq, &a)], &sent);
    let other = received(&[(DiversityInput::Iq, &b)], &sent);
    let both = received(&[(DiversityInput::Iq, &a), (DiversityInput::Iq, &b)], &sent);
    eprintln!("one {one}, other {other}, both {both} of {}", sent.len());
    assert!(both >= one.max(other), "{one} {other} {both}");
    assert!(both >= 50, "{one} {other} {both}");
}
