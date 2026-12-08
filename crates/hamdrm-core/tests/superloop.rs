//! SuperHAMDRM loopback: [`SuperTransmitter`] → noise → [`SuperReceiver`].
//!
//! SNR = mean TX audio power / noise power in 2.5 kHz, as in `loopback.rs`.
//! `cargo test --release -p hamdrm-core --test superloop -- --ignored --nocapture`
//! runs the threshold sweep.

use decdrm_core::channel::{ChannelConfig, ChannelModel, ChannelSimulator, Path, Rng};
use decdrm_core::dsp::fft::Fft;
use hamdrm_core::params::{Bandwidth, Guard, Layout, Mode, SAMPLE_RATE};
use hamdrm_core::rx::superrx::{SuperEvent, SuperReceiver};
use hamdrm_core::rx::{ReceiverConfig, SNR_REF_BW_HZ};
use hamdrm_core::tx::SuperTransmitter;
use hamdrm_core::{Cplx, Real};

/// Send a lead-in group and `groups` groups of `mode` with white noise; returns (blocks sent, blocks
/// received right, groups reported).
fn run(mode: usize, groups: usize, snr_db: Option<f64>, seed: u64) -> (usize, usize, usize) {
    run_layout(
        Layout::new(Mode::B, Bandwidth::Wide),
        mode,
        groups,
        snr_db,
        seed,
    )
}

fn run_layout(
    layout: Layout,
    mode: usize,
    groups: usize,
    snr_db: Option<f64>,
    seed: u64,
) -> (usize, usize, usize) {
    run_channel(layout, mode, groups, snr_db, seed, None)
}

/// The HF channels of ITU-R F.1487 (two paths of equal power, Gaussian Doppler
/// spectrum, the Doppler spread is 2σ): `good`, `moderate`, `poor`, and `flat`: one
/// path with a spread of 1 Hz, the worst case for a code that needs diversity.
fn hf_channel(name: &str) -> Option<ChannelModel> {
    let two = |delay_ms, spread| {
        ChannelModel::custom(vec![
            Path::new(0.0, 1.0, 0.0, spread),
            Path::new(delay_ms, 1.0, 0.0, spread),
        ])
    };
    match name {
        "good" => Some(two(0.5, 0.1)),
        "moderate" => Some(two(1.0, 0.5)),
        "poor" => Some(two(2.0, 1.0)),
        "flat" => Some(ChannelModel::custom(vec![Path::new(0.0, 1.0, 0.0, 1.0)])),
        _ => None,
    }
}

/// The channel on the analytic signal of the audio (exact, by FFT), as in
/// `loopback.rs`.
fn fade(audio: &[f32], model: &ChannelModel, seed: u64) -> Vec<f32> {
    let n = audio.len();
    let mut fft = Fft::new(n);
    let mut v: Vec<Cplx> = audio
        .iter()
        .map(|&r| Cplx::new(Real::from(r), 0.0))
        .collect();
    fft.forward(&mut v);
    for (k, c) in v.iter_mut().enumerate() {
        let w = if k == 0 || (n.is_multiple_of(2) && k == n / 2) {
            1.0
        } else if k < n.div_ceil(2) {
            2.0
        } else {
            0.0
        };
        *c *= w / n as Real;
    }
    fft.inverse(&mut v);
    let cfg = ChannelConfig {
        model: model.clone(),
        snr_db: None,
        freq_offset_hz: 0.0,
        sample_rate_offset_ppm: 0.0,
        seed,
    };
    let mut sim = ChannelSimulator::with_reference(1.0, SNR_REF_BW_HZ, SNR_REF_BW_HZ, cfg);
    let mut out = Vec::new();
    for c in v.chunks(4096) {
        sim.process(c, &mut out);
    }
    out.iter().map(|c| c.re as f32).collect()
}

/// As [`run`], with a layout and a fading channel. The SNR is that of the mean
/// signal power (the channel has a mean power gain of 1).
fn run_channel(
    layout: Layout,
    mode: usize,
    groups: usize,
    snr_db: Option<f64>,
    seed: u64,
    model: Option<&ChannelModel>,
) -> (usize, usize, usize) {
    let mut rng = Rng::new(seed);
    let mut tx = SuperTransmitter::new(layout, mode, "TEST1").unwrap();
    let mut audio: Vec<f32> = vec![0.0; SAMPLE_RATE as usize / 2];
    let mut sent = Vec::new();
    let block = tx.layout().modcod.payload_bytes();
    // A lead-in group that does not count: the receiver locks during its first
    // frames, and a fast mode cannot fill those from the code.
    let lead = rng.bytes(tx.group_bytes());
    tx.push_group(&lead, &mut audio);
    for _ in 0..groups {
        let data = rng.bytes(tx.group_bytes());
        tx.push_group(&data, &mut audio);
        sent.extend(data.chunks(block).map(<[u8]>::to_vec));
    }
    tx.push_tail(&mut audio);
    let signal = audio.len();
    audio.extend(std::iter::repeat_n(0.0, SAMPLE_RATE as usize * 2));
    let power: f64 = audio[SAMPLE_RATE as usize / 2..signal]
        .iter()
        .map(|&v| f64::from(v) * f64::from(v))
        .sum::<f64>()
        / (signal - SAMPLE_RATE as usize / 2) as f64;
    if let Some(m) = model {
        audio = fade(&audio, m, seed);
    }
    if let Some(snr) = snr_db {
        // Noise power in the reference bandwidth; the full band is 24 kHz.
        let var = power / 10f64.powf(snr / 10.0) * (f64::from(SAMPLE_RATE) / 2.0) / SNR_REF_BW_HZ;
        let sd = var.sqrt();
        for v in &mut audio {
            *v += (rng.gaussian() * sd) as f32;
        }
    }
    let mut rx = SuperReceiver::new(&ReceiverConfig::default());
    let (mut good, mut reported) = (0, 0);
    let mut next = 0;
    for chunk in audio.chunks(4800) {
        for ev in rx.push(chunk) {
            if std::env::var_os("HAMDRM_TRACE").is_some() {
                use hamdrm_core::rx::ReceiverEvent as E;
                match &ev {
                    SuperEvent::Rx(E::Fac { .. }) => eprint!("F"),
                    SuperEvent::Rx(E::FacError) => eprint!("x"),
                    SuperEvent::Rx(E::Restarted) => eprint!(" RESTART "),
                    SuperEvent::Rx(E::Resynchronising) => eprint!(" RESYNC "),
                    SuperEvent::Rx(E::SignalFound { dc_hz }) => eprint!(" found {dc_hz:.0} "),
                    _ => {}
                }
            }
            if let SuperEvent::Group(g) = ev {
                reported += 1;
                if std::env::var_os("HAMDRM_TRACE").is_some() {
                    eprintln!(
                        "group mode {} header {:.2} snr {:.1} dB iterations {:?} lost {}",
                        g.mode, g.header_metric, g.snr_db, g.iterations, g.lost_frames
                    );
                }
                for b in g.blocks.into_iter().flatten() {
                    // Blocks come in order; a lost group moves the search on.
                    if let Some(i) = sent[next..].iter().position(|s| *s == b) {
                        next += i + 1;
                        good += 1;
                    }
                }
            }
        }
    }
    if std::env::var_os("HAMDRM_TRACE").is_some() {
        eprintln!(
            "
receiver mode at the end: {}",
            rx.receiver().mode()
        );
    }
    (sent.len(), good, reported)
}

#[test]
fn clean_loopback_of_some_modes() {
    for mode in [1, 4, 7, 10] {
        let (sent, good, reported) = run(mode, 3, None, 1);
        assert_eq!(good, sent, "mode {mode}: {reported} groups reported");
    }
}

#[test]
fn qpsk_half_rate_in_noise() {
    // Mode 3 (QPSK 1/2) at 8 dB in 2.5 kHz.
    let (sent, good, _) = run(3, 4, Some(8.0), 2);
    assert_eq!(good, sent);
}

/// Each robustness mode with each guard interval: the receiver finds the guard
/// itself, and a shorter guard gives a shorter group.
#[test]
fn guard_options_clean_loopback() {
    for m in Mode::all_guards() {
        let layout = Layout::new(m, Bandwidth::Wide);
        let (sent, good, reported) = run_layout(layout, 4, 3, None, 3);
        assert_eq!(good, sent, "{m}: {reported} groups reported");
    }
}

#[test]
fn short_guard_in_noise() {
    // Mode 3 (QPSK 1/2) at 8 dB in 2.5 kHz with the guard 1/16.
    let m = Mode::B.with_guard(Guard::Sixteenth).unwrap();
    let (sent, good, _) = run_layout(Layout::new(m, Bandwidth::Wide), 3, 4, Some(8.0), 2);
    assert_eq!(good, sent);
}

/// One run for a look at the events: `SUPER_MODE=0 SUPER_SNR=-1 HAMDRM_TRACE=1`.
#[test]
#[ignore]
fn trace_one() {
    let get = |k: &str, d: f64| {
        std::env::var(k)
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(d)
    };
    // `SUPER_GUARD` is an index in `Mode::all_guards()`; 1 is the HamDRM mode B.
    let m = Mode::all_guards()[get("SUPER_GUARD", 1.0) as usize];
    let (sent, good, reported) = run_layout(
        Layout::new(m, Bandwidth::Wide),
        get("SUPER_MODE", 0.0) as usize,
        6,
        Some(get("SUPER_SNR", 0.0)),
        7,
    );
    eprintln!("{m}");
    eprintln!(
        "
{good} of {sent} blocks, {reported} groups"
    );
}

/// Blocks received on the HF channels (slow). `FADE_CHANNELS=poor,flat`,
/// `FADE_MODES=1,3`, `FADE_SNR=0,4,8`, `FADE_GROUPS=30` and `SUPER_GUARD` choose a
/// part of it.
#[test]
#[ignore]
fn fading_sweep() {
    let list = |k: &str, d: &str| -> Vec<String> {
        std::env::var(k)
            .unwrap_or_else(|_| d.to_string())
            .split(',')
            .map(str::to_string)
            .collect()
    };
    let num = |k: &str, d: usize| {
        std::env::var(k)
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(d)
    };
    let m = Mode::all_guards()[num("SUPER_GUARD", 1)];
    let layout = Layout::new(m, Bandwidth::Wide);
    let groups = num("FADE_GROUPS", 30);
    for ch in list("FADE_CHANNELS", "good,moderate,poor,flat") {
        let model = hf_channel(&ch).expect("a channel name");
        for mode in list("FADE_MODES", "0,1,3,5,6,8,10") {
            let mode: usize = mode.parse().unwrap();
            for snr in list("FADE_SNR", "0,3,6,9,12,15,18,21,24,27,30") {
                let snr: f64 = snr.parse().unwrap();
                let (sent, good, reported) =
                    run_channel(layout, mode, groups, Some(snr), 11, Some(&model));
                eprintln!(
                    "FADE {ch} {m} mode {mode} {}: {snr:.0} dB → {good} of {sent} blocks, {reported} groups",
                    hamdrm_super::LADDER[mode]
                );
                if good == sent {
                    break;
                }
            }
        }
    }
}

/// Thresholds of all modes through the whole chain (slow).
#[test]
#[ignore]
fn threshold_sweep() {
    for mode in 0..hamdrm_super::LADDER.len() {
        let mut snr = 24.0;
        let mut last = None;
        while snr > -12.0 {
            let (sent, good, reported) = run(mode, 6, Some(snr), 7);
            eprintln!(
                "mode {mode} {}: {snr:.1} dB → {good} of {sent} blocks, {reported} groups",
                hamdrm_super::LADDER[mode]
            );
            if good < sent {
                break;
            }
            last = Some(snr);
            snr -= 0.5;
        }
        eprintln!(
            "THRESHOLD mode {mode} {}: {last:?} dB",
            hamdrm_super::LADDER[mode]
        );
    }
}
