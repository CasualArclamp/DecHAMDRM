//! SuperHAMDRM loopback: [`SuperTransmitter`] → noise → [`SuperReceiver`].
//!
//! SNR = mean TX audio power / noise power in 2.5 kHz, as in `loopback.rs`.
//! `cargo test --release -p hamdrm-core --test superloop -- --ignored --nocapture`
//! runs the threshold sweep.

use decdrm_core::channel::Rng;
use hamdrm_core::params::{Bandwidth, Guard, Layout, Mode, SAMPLE_RATE};
use hamdrm_core::rx::superrx::{SuperEvent, SuperReceiver};
use hamdrm_core::rx::{ReceiverConfig, SNR_REF_BW_HZ};
use hamdrm_core::tx::SuperTransmitter;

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
    if let Some(snr) = snr_db {
        let power: f64 = audio[SAMPLE_RATE as usize / 2..signal]
            .iter()
            .map(|&v| f64::from(v) * f64::from(v))
            .sum::<f64>()
            / (signal - SAMPLE_RATE as usize / 2) as f64;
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
