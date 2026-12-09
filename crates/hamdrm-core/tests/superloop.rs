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
use hamdrm_core::tx::{Clip, SuperTransmitter};
use hamdrm_core::{Cplx, Real};
use hamdrm_data::superfile::{FileEvent, FileReceiver, FileSender, SuperFile};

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
    let v = analytic(audio);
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

/// The analytic signal of the audio (exact, by FFT). Its magnitude is the envelope
/// of the SSB signal that a transmitter makes from the audio.
fn analytic(audio: &[f32]) -> Vec<Cplx> {
    analytic_band(audio, None)
}

/// As [`analytic`], after a filter that passes `band` (Hz) only: the sideband
/// filter of a transmitter.
fn analytic_band(audio: &[f32], band: Option<(f64, f64)>) -> Vec<Cplx> {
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
        let hz = k as f64 * f64::from(SAMPLE_RATE) / n as f64;
        let w = match band {
            Some((lo, hi)) if hz < lo || hz > hi => 0.0,
            _ => w,
        };
        *c *= w / n as Real;
    }
    fft.inverse(&mut v);
    v
}

/// A transmitter with the interleaver depth of the test run: `SUPER_DEPTH` (groups,
/// default 1).
fn make_tx(layout: Layout, mode: usize) -> SuperTransmitter {
    let depth = std::env::var("SUPER_DEPTH")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(1);
    SuperTransmitter::with_depth(
        layout,
        mode,
        "TEST1",
        hamdrm_core::params::DEFAULT_DC_FREQ,
        0.2,
        depth,
    )
    .unwrap()
}

/// The peak reduction of a test run: `SUPER_CLIP` = "ratio_db,passes".
fn env_clip() -> Option<Clip> {
    let v = std::env::var("SUPER_CLIP").ok()?;
    let (r, p) = v.split_once(',')?;
    Some(Clip {
        ratio_db: r.parse().ok()?,
        passes: p.parse().ok()?,
    })
}

/// The channel after the transmitter: `audio` is 0.5 s of silence and then the
/// signal. Adds 2 s of silence, the fading of `model` and white noise. The SNR is
/// that of the mean signal power (the channel has a mean power gain of 1).
fn impair(
    mut audio: Vec<f32>,
    snr_db: Option<f64>,
    seed: u64,
    model: Option<&ChannelModel>,
    rng: &mut Rng,
) -> Vec<f32> {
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
    audio
}

/// What [`send_file`] gives.
struct FileRun {
    file: Option<SuperFile>,
    /// Source symbols of the file.
    symbols: usize,
    /// Blocks sent, without the lead-in group.
    sent: usize,
    /// Good blocks at the moment the file was complete (or at the end).
    good: usize,
    /// Blocks sent (without the lead-in group) at the time the file was complete.
    used: Option<usize>,
}

/// Send a file of `bytes` random bytes with the fountain code in `groups` groups
/// (and a lead-in group, which carries blocks too).
fn send_file(
    mode: usize,
    bytes: usize,
    groups: usize,
    snr_db: Option<f64>,
    seed: u64,
    model: Option<&ChannelModel>,
) -> (SuperFile, FileRun) {
    let mut rng = Rng::new(seed);
    let layout = Layout::new(Mode::B, Bandwidth::Wide);
    let mut tx = make_tx(layout, mode);
    let block = tx.layout().modcod.payload_bytes();
    let file = SuperFile {
        name: "test.bin".into(),
        data: rng.bytes(bytes),
    };
    let mut sender = FileSender::new(&file, seed as u8).unwrap();
    let mut audio: Vec<f32> = vec![0.0; SAMPLE_RATE as usize / 2];
    for _ in 0..=groups {
        let mut payload = Vec::new();
        while payload.len() < tx.group_bytes() {
            payload.extend(sender.next_block(block));
        }
        tx.push_group(&payload, &mut audio);
    }
    tx.push_tail(&mut audio);
    let per_group = tx.group_bytes() / block;
    let audio = impair(audio, snr_db, seed, model, &mut rng);
    let mut rx = SuperReceiver::new(&ReceiverConfig::default());
    let mut files = FileReceiver::new();
    let mut run = FileRun {
        file: None,
        // Blocks that carry the symbols of the file.
        symbols: sender.symbols().div_ceil(sender.per_block(block)),
        sent: groups * per_group,
        good: 0,
        used: None,
    };
    // Samples of the silence and the lead-in group, and of one group.
    let group = (tx.group_seconds() * Real::from(SAMPLE_RATE)).round() as usize;
    let start = SAMPLE_RATE as usize / 2 + group;
    for (i, chunk) in audio.chunks(4800).enumerate() {
        for ev in rx.push(chunk) {
            let SuperEvent::Group(g) = ev else { continue };
            // Groups on the air up to now (the receiver is some frames behind).
            let on_air = ((i + 1) * 4800).saturating_sub(start).div_ceil(group);
            for b in &g.blocks {
                if run.file.is_none() && b.is_some() {
                    run.good += 1;
                }
                if let Some(FileEvent::Done(f)) = files.push(b.as_deref()) {
                    run.file = Some(f);
                    run.used = Some(on_air.min(groups) * per_group);
                }
            }
        }
    }
    (file, run)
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
    let mut tx = make_tx(layout, mode);
    tx.transmitter().set_clip(env_clip());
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
    let audio = impair(audio, snr_db, seed, model, &mut rng);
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

/// The 4 kHz layout: the FAC names it, and the receiver changes its carriers.
#[test]
fn four_khz_clean_loopback() {
    for m in Mode::all_guards() {
        let layout = Layout::new(m, Bandwidth::Four);
        let (sent, good, reported) = run_layout(layout, 4, 3, None, 3);
        assert_eq!(good, sent, "{m}: {reported} groups reported");
    }
    for mode in [0, 11] {
        let (sent, good, _) = run_layout(Layout::new(Mode::B, Bandwidth::Four), mode, 3, None, 5);
        assert_eq!(good, sent, "mode {mode}");
    }
}

#[test]
fn four_khz_in_noise() {
    // Mode 3 (QPSK 1/2) works from 2 dB in 2.5 kHz. The 4 kHz signal has 2.2 dB
    // more power for the same level of each carrier: 4.2 dB. It passed at 5 dB.
    let (sent, good, _) = run_layout(Layout::new(Mode::B, Bandwidth::Four), 3, 4, Some(6.0), 2);
    assert_eq!(good, sent);
}

#[test]
fn short_guard_in_noise() {
    // Mode 3 (QPSK 1/2) at 8 dB in 2.5 kHz with the guard 1/16.
    let m = Mode::B.with_guard(Guard::Sixteenth).unwrap();
    let (sent, good, _) = run_layout(Layout::new(m, Bandwidth::Wide), 3, 4, Some(8.0), 2);
    assert_eq!(good, sent);
}

/// One run for a look at the events: `SUPER_MODE=0 SUPER_SNR=-1 HAMDRM_TRACE=1`.
/// A file through the whole modem without noise: the source symbols alone.
#[test]
fn file_clean() {
    let (file, run) = send_file(6, 12_000, 8, None, 3, None);
    assert_eq!(run.symbols, 17);
    assert_eq!(run.file, Some(file));
}

/// A file on the "good" HF channel at an SNR where fades take whole groups: the
/// repair symbols fill the holes, whatever was lost.
#[test]
fn file_on_a_fading_channel() {
    let model = hf_channel("good").unwrap();
    let (file, run) = send_file(6, 12_000, 24, Some(9.0), 5, Some(&model));
    eprintln!(
        "{} symbols, {} blocks sent, {} good, complete after {:?}",
        run.symbols, run.sent, run.good, run.used
    );
    assert_eq!(run.file, Some(file));
    // Blocks were lost, and the file needed no more good blocks than symbols + 2.
    assert!(run.good < run.used.unwrap());
    assert!(run.good <= run.symbols + 2);
}

/// The fountain code on the HF channels: how many blocks must the sender send for
/// one file? `FILE_MODES`, `FILE_SNR`, `FADE_CHANNELS`, `FILE_BYTES`, `FILE_SEEDS`.
#[test]
#[ignore]
fn file_sweep() {
    let list = |var: &str, default: &str| -> Vec<String> {
        std::env::var(var)
            .unwrap_or_else(|_| default.into())
            .split(',')
            .map(str::to_string)
            .collect()
    };
    let bytes: usize = list("FILE_BYTES", "20000")[0].parse().unwrap();
    let seeds: u64 = list("FILE_SEEDS", "3")[0].parse().unwrap();
    for ch in list("FADE_CHANNELS", "good,poor") {
        let model = hf_channel(&ch).unwrap();
        for mode in list("FILE_MODES", "3,6") {
            let mode: usize = mode.parse().unwrap();
            for snr in list("FILE_SNR", "6,8,10,12") {
                let snr: f64 = snr.parse().unwrap();
                for seed in 1..=seeds {
                    // Three times the file: enough for a loss of 60 %.
                    let layout = Layout::new(Mode::B, Bandwidth::Wide);
                    let t = SuperTransmitter::new(layout, mode, "T").unwrap();
                    let per_group = t.group_bytes() / t.layout().modcod.payload_bytes();
                    let k = (bytes + 13).div_ceil(t.layout().modcod.payload_bytes() - 9);
                    let groups = (3 * k).div_ceil(per_group);
                    let (file, run) = send_file(mode, bytes, groups, Some(snr), seed, Some(&model));
                    let ok = run.file.as_ref() == Some(&file);
                    println!(
                        "{ch:9} mode {mode:2} {snr:5.1} dB seed {seed}: {} symbols, {} sent, complete after {} blocks ({} good){}",
                        run.symbols,
                        run.sent,
                        run.used.map_or("-".into(), |u| u.to_string()),
                        run.good,
                        if ok { "" } else { "  NO FILE" },
                    );
                }
            }
        }
    }
}

/// The peak-to-mean ratio of the envelope against the clip level and the number
/// of passes. `PAPR_MODES` (default 3,10), `PAPR_GROUPS` (default 12).
#[test]
#[ignore]
fn papr_sweep() {
    let modes = std::env::var("PAPR_MODES").unwrap_or_else(|_| "3,10".into());
    let groups: usize = std::env::var("PAPR_GROUPS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(12);
    let m = Mode::all_guards()[std::env::var("SUPER_GUARD")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(1)];
    // `PAPR_BAND` = "lo,hi" in Hz: measure after a sideband filter.
    let band = std::env::var("PAPR_BAND").ok().and_then(|v| {
        let (a, b) = v.split_once(',')?;
        Some((a.parse().ok()?, b.parse().ok()?))
    });
    let mut cases: Vec<Option<Clip>> = vec![None];
    let list = |k: &str, d: &str| -> Vec<f64> {
        std::env::var(k)
            .unwrap_or_else(|_| d.into())
            .split(',')
            .filter_map(|v| v.parse().ok())
            .collect()
    };
    for passes in list("PAPR_PASSES", "1,2,4,8") {
        for ratio_db in list("PAPR_RATIOS", "7,6,5,4,3,2") {
            cases.push(Some(Clip {
                ratio_db,
                passes: passes as usize,
            }));
        }
    }
    for mode in modes.split(',') {
        let mode: usize = mode.parse().unwrap();
        for clip in &cases {
            let mut rng = Rng::new(5);
            let mut tx =
                SuperTransmitter::new(Layout::new(m, Bandwidth::Wide), mode, "TEST1").unwrap();
            tx.transmitter().set_clip(*clip);
            let mut audio = Vec::new();
            for _ in 0..groups {
                let data = rng.bytes(tx.group_bytes());
                tx.push_group(&data, &mut audio);
            }
            let mut p: Vec<f64> = analytic_band(&audio, band)
                .iter()
                .map(|c| c.norm_sqr())
                .collect();
            // Without the ends, where the FFT of a cut signal rings.
            let p = &mut p[4800..audio.len() - 4800];
            let mean = p.iter().sum::<f64>() / p.len() as f64;
            p.sort_by(f64::total_cmp);
            let db = |v: f64| 10.0 * (v / mean).log10();
            let at = |q: f64| db(p[((p.len() as f64) * (1.0 - q)) as usize]);
            println!(
                "PAPR {m} mode {mode:2} clip {:>9}: mean {:+.2} dB, 1e-2 {:.2}, 1e-3 {:.2}, 1e-4 {:.2}, max {:.2} dB",
                clip.map_or("off".into(), |c| format!(
                    "{:.0} dB x{}",
                    c.ratio_db, c.passes
                )),
                // The mean power against the level that was asked for (RMS 0.2;
                // the analytic signal has twice the power of the audio).
                10.0 * (mean / (2.0 * 0.2 * 0.2)).log10(),
                at(1e-2),
                at(1e-3),
                at(1e-4),
                db(p[p.len() - 1]),
            );
        }
    }
}

/// The guard interval changes in the middle of a transmission: the receiver
/// finds the new timing and the groups continue. `GUARD_TRACE=1` prints the
/// events with their times.
#[test]
fn guard_change() {
    let trace = std::env::var_os("GUARD_TRACE").is_some();
    // Mode, interleaver depth, SuperTEST, SNR.
    for (mode, depth, test, snr) in [
        (3, 1, false, None),
        (6, 2, false, None),
        (3, 2, true, Some(6.0)),
    ] {
        let mut rng = Rng::new(7);
        let layout = Layout::new(Mode::B, Bandwidth::Wide);
        let dc = hamdrm_core::params::DEFAULT_DC_FREQ;
        let mut tx = SuperTransmitter::with_depth(layout, mode, "TEST1", dc, 0.2, depth).unwrap();
        tx.set_test(test);
        let block = tx.layout().modcod.payload_bytes();
        let mut audio: Vec<f32> = vec![0.0; SAMPLE_RATE as usize / 2];
        let mut sent = Vec::new();
        let mut changes = Vec::new();
        let guards = [Guard::Eighth, Guard::Quarter, Guard::Sixteenth];
        for part in 0..4 {
            for g in 0..4 {
                // The guard changes after the last group of each part.
                if let Some(&guard) = guards.get(part).filter(|_| g == 3) {
                    let m = Mode::B.with_guard(guard).unwrap();
                    assert!(tx.set_guard(m));
                }
                let data = rng.bytes(tx.group_bytes());
                tx.push_group(&data, &mut audio);
                sent.extend(data.chunks(block).map(<[u8]>::to_vec));
            }
            changes.push(audio.len() as f64 / f64::from(SAMPLE_RATE));
        }
        tx.push_tail(&mut audio);
        audio.extend(std::iter::repeat_n(0.0, 96_000));
        let audio = impair(audio, snr, 7, None, &mut rng);
        let mut rx = SuperReceiver::new(&ReceiverConfig::default());
        let (mut good, mut groups) = (0, 0);
        let mut followed = 0;
        for (i, chunk) in audio.chunks(4800).enumerate() {
            let t = (i + 1) as f64 / 10.0;
            for ev in rx.push(chunk) {
                use hamdrm_core::rx::ReceiverEvent as E;
                match ev {
                    SuperEvent::Group(g) => {
                        groups += 1;
                        let n = g
                            .blocks
                            .iter()
                            .flatten()
                            .filter(|b| sent.contains(b))
                            .count();
                        good += n;
                        if trace {
                            eprintln!("{t:6.1} s group: {n} good of {}", g.blocks.len());
                        }
                    }
                    SuperEvent::Rx(E::Fac { .. } | E::FacError | E::Test { .. }) => {}
                    SuperEvent::Rx(E::GuardChanged { .. }) => followed += 1,
                    SuperEvent::Rx(e) if trace => eprintln!("{t:6.1} s {e:?}"),
                    _ => {}
                }
            }
        }
        eprintln!(
            "mode {mode} depth {depth} test {test} snr {snr:?}: {good}/{} blocks in {groups} groups; changes at {changes:.1?} s",
            sent.len()
        );
        // The receiver changes at the frame that the FAC names: no block is lost.
        // In noise the first group is the lead-in.
        assert_eq!(followed, 3, "mode {mode}");
        let lead = if snr.is_some() { sent.len() / 16 } else { 0 };
        assert!(good + lead >= sent.len(), "mode {mode}: {good}");
    }
}

/// SuperTEST: a transmission with the message on the middle frequency pilot (or
/// without it). Returns the good blocks, the blocks sent, and what the receiver
/// knows about the carrier at the end.
#[allow(clippy::too_many_arguments)]
fn test_carrier_run(
    mode: usize,
    depth: usize,
    carrier: bool,
    lock: bool,
    groups: usize,
    snr_db: Option<f64>,
    seed: u64,
    model: Option<&ChannelModel>,
) -> (
    usize,
    usize,
    Option<hamdrm_core::testcarrier::TestState>,
    usize,
    (usize, usize),
) {
    let layout = Layout::new(Mode::B, Bandwidth::Wide);
    test_carrier_layout(
        layout, mode, depth, carrier, lock, groups, snr_db, seed, model,
    )
}

#[allow(clippy::too_many_arguments)]
fn test_carrier_layout(
    layout: Layout,
    mode: usize,
    depth: usize,
    carrier: bool,
    lock: bool,
    groups: usize,
    snr_db: Option<f64>,
    seed: u64,
    model: Option<&ChannelModel>,
) -> (
    usize,
    usize,
    Option<hamdrm_core::testcarrier::TestState>,
    usize,
    (usize, usize),
) {
    let mut rng = Rng::new(seed);
    let mut tx = SuperTransmitter::with_depth(
        layout,
        mode,
        "TEST1",
        hamdrm_core::params::DEFAULT_DC_FREQ,
        0.2,
        depth,
    )
    .unwrap();
    tx.set_test(carrier);
    let block = tx.layout().modcod.payload_bytes();
    let mut audio: Vec<f32> = vec![0.0; SAMPLE_RATE as usize / 2];
    let mut sent = Vec::new();
    let lead = rng.bytes(tx.group_bytes());
    tx.push_group(&lead, &mut audio);
    for _ in 0..groups {
        let data = rng.bytes(tx.group_bytes());
        tx.push_group(&data, &mut audio);
        sent.extend(data.chunks(block).map(<[u8]>::to_vec));
    }
    tx.push_tail(&mut audio);
    // The state of the carrier is read before the end of the signal.
    let end = audio.len() - 2 * SAMPLE_RATE as usize;
    let audio = impair(audio, snr_db, seed, model, &mut rng);
    let mut rx = SuperReceiver::new(&ReceiverConfig::default());
    rx.test_lock = lock;
    let mut good = 0;
    let mut state = None;
    let mut fac = (0, 0);
    for (i, chunk) in audio.chunks(4800).enumerate() {
        for ev in rx.push(chunk) {
            match ev {
                SuperEvent::Group(g) => {
                    for b in g.blocks.into_iter().flatten() {
                        good += usize::from(sent.contains(&b));
                    }
                }
                SuperEvent::Rx(hamdrm_core::rx::ReceiverEvent::Fac { .. }) => {
                    fac = (fac.0 + 1, fac.1 + 1);
                }
                SuperEvent::Rx(hamdrm_core::rx::ReceiverEvent::FacError) => fac.1 += 1,
                _ => {}
            }
        }
        if i * 4800 < end {
            state = rx.receiver().visuals().chain.test_state.or(state);
        }
    }
    (good, sent.len(), state, rx.test_locks(), fac)
}

/// SuperTEST: the receiver finds the message carrier, reads mode and depth, and
/// the blocks decode as without it. A plain signal gives no carrier.
#[test]
fn test_carrier() {
    for (mode, depth) in [(3, 2), (10, 1)] {
        let (good, sent, state, locks, fac) =
            test_carrier_run(mode, depth, true, true, 4, None, 3, None);
        eprintln!("FAC {fac:?}");
        assert!(fac.0 * 10 >= fac.1 * 8, "FAC {fac:?}");
        let state = state.expect("the test carrier");
        eprintln!("mode {mode}: {good}/{sent} blocks, {state:?}, {locks} locks");
        assert_eq!(good, sent, "mode {mode}");
        // The message comes before the end of the first group: it makes the lock.
        assert_eq!(locks, 1, "mode {mode}");
        assert_eq!(usize::from(state.message.mode), mode);
        assert_eq!(
            hamdrm_super::DEPTHS[usize::from(state.message.depth)],
            depth
        );
        assert!(state.good >= 8 && state.good == state.expected, "{state:?}");
        // Each second message has a character of the callsign.
        assert_eq!(state.call_text().as_deref(), Some("TEST1"), "mode {mode}");
        assert!(state.call_complete());
    }
    let (good, sent, state, locks, _) = test_carrier_run(3, 1, false, true, 3, None, 3, None);
    assert_eq!((good, sent, state, locks), (sent, sent, None, 0));
    // The 4 kHz layout: the groups have fewer frames; the BPSK FAC names the layout.
    for m in Mode::ALL {
        let layout = Layout::new(m, Bandwidth::Four);
        let (good, sent, state, locks, fac) =
            test_carrier_layout(layout, 6, 2, true, true, 20, None, 3, None);
        let state = state.expect("the test carrier");
        eprintln!("4 kHz {m}: {good}/{sent} blocks, {state:?}, {locks} locks, FAC {fac:?}");
        assert_eq!(good, sent, "4 kHz {m}");
        assert_eq!(state.message.mode, 6);
        assert_eq!(state.call_text().as_deref(), Some("TEST1"), "4 kHz {m}");
    }
}

/// The TUNE of SuperTEST: three carriers with the message. The receiver reads
/// the message for each symbol length, with noise and a frequency offset, and
/// reads nothing from plain tones or from noise.
#[test]
fn test_tune() {
    use hamdrm_core::rx::{Receiver, ReceiverEvent};
    use hamdrm_core::testcarrier::{TestMessage, TuneSignal};
    // The callsign that the last run got.
    let call = std::cell::RefCell::new(None);
    let run = |audio: Vec<f32>| -> (Vec<TestMessage>, bool, usize) {
        let mut rx = Receiver::new(ReceiverConfig::default());
        let mut messages = Vec::new();
        let mut first = 0;
        for (i, chunk) in audio.chunks(4800).enumerate() {
            for ev in rx.push(chunk) {
                if let ReceiverEvent::Tune { message } = ev {
                    if messages.is_empty() {
                        first = i;
                    }
                    messages.push(message);
                }
            }
        }
        let vis = rx.visuals().chain;
        *call.borrow_mut() = rx.tune_state().and_then(|s| s.call_text());
        (
            messages,
            vis.test_state.is_some() && vis.test.len() >= 60,
            first,
        )
    };
    let mut rng = Rng::new(11);
    for (mode, guard, dc, snr, bw) in [
        (Mode::B, Guard::Standard, 350.0, None, Bandwidth::Wide),
        (Mode::B, Guard::Standard, 350.0, Some(3.0), Bandwidth::Four),
        (Mode::E, Guard::Standard, 350.0, Some(3.0), Bandwidth::Four),
        (Mode::B, Guard::Sixteenth, 357.0, Some(6.0), Bandwidth::Wide),
        (Mode::B, Guard::Eighth, 341.0, Some(0.0), Bandwidth::Wide),
        (Mode::A, Guard::Standard, 350.0, Some(0.0), Bandwidth::Wide),
        (Mode::E, Guard::Standard, 350.0, Some(3.0), Bandwidth::Wide),
        (Mode::E, Guard::Quarter, 350.0, None, Bandwidth::Wide),
    ] {
        let layout = Layout::new(mode.with_guard(guard).unwrap(), bw);
        let mut tune = TuneSignal::new(layout, 5, 2, "N0CALL/P", dc, 0.1);
        let mut audio: Vec<f32> = vec![0.0; 24_000];
        // The callsign has 8 characters and the end mark: 18 messages.
        while audio.len() < 40 * SAMPLE_RATE as usize {
            tune.push_symbol(&mut audio);
        }
        // The level is as asked for.
        let rms = (audio[24_000..]
            .iter()
            .map(|&v| f64::from(v).powi(2))
            .sum::<f64>()
            / (audio.len() - 24_000) as f64)
            .sqrt();
        assert!((rms - 0.1).abs() < 0.002, "rms {rms}");
        let (messages, shown, first) = run(impair(audio, snr, 11, None, &mut rng));
        eprintln!(
            "{mode:?} {guard:?} dc {dc} snr {snr:?}: {} at {:.1} s, shown {shown}",
            messages.len(),
            first as f64 / 10.0
        );
        assert_eq!(messages.len(), 1, "{mode:?} {guard:?}");
        assert_eq!(
            (messages[0].mode, messages[0].depth, messages[0].offset),
            (5, 2, 0)
        );
        assert!(shown);
        assert_eq!(
            call.borrow().as_deref(),
            Some("N0CALL/P"),
            "{mode:?} {guard:?}"
        );
    }
    // Three plain tones (the TUNE of EasyDRF), and noise: no message.
    let tones: Vec<f32> = (0..20 * SAMPLE_RATE as usize)
        .map(|i| {
            let t = i as f64 / f64::from(SAMPLE_RATE);
            [725.0, 1475.0, 1850.0]
                .iter()
                .map(|f| (2.0 * std::f64::consts::PI * f * t).sin() * 0.08)
                .sum::<f64>() as f32
        })
        .collect();
    assert!(
        run(impair(tones.clone(), Some(3.0), 11, None, &mut rng))
            .0
            .is_empty()
    );
    assert!(run(tones).0.is_empty());
    let noise: Vec<f32> = (0..20 * SAMPLE_RATE as usize)
        .map(|_| (rng.gaussian() * 0.1) as f32)
        .collect();
    assert!(run(noise).0.is_empty());
}

/// The start of a transmission (`SuperTransmitter::push_lead`): the blocks of the
/// first group and of all groups, for some lengths of the tune and numbers of
/// frames without data. `LEAD_MODES`, `LEAD_SNR`, `LEAD_SEEDS`, `LEAD_TEST`.
#[test]
#[ignore]
fn lead_in_sweep() {
    let list = |k: &str, d: &str| -> Vec<f64> {
        std::env::var(k)
            .unwrap_or_else(|_| d.to_string())
            .split(',')
            .filter_map(|v| v.parse().ok())
            .collect()
    };
    let seeds = list("LEAD_SEEDS", "10")[0] as u64;
    let test = std::env::var("LEAD_TEST").is_ok();
    for mode in list("LEAD_MODES", "1,3") {
        for snr in list("LEAD_SNR", "0,3") {
            for (tune, frames) in [(0, 0), (38, 0), (0, 3), (19, 3), (38, 3), (38, 6)] {
                let (mut first, mut all, mut sent_all) = (0, 0, 0);
                for seed in 0..seeds {
                    let mut rng = Rng::new(100 + seed);
                    // `LEAD_OFDM` = A, B or E; `LEAD_GUARD` = 16 for the 1/16 guard.
                    let base = match std::env::var("LEAD_OFDM").as_deref() {
                        Ok("A") => Mode::A,
                        Ok("E") => Mode::E,
                        _ => Mode::B,
                    };
                    let guard = match std::env::var("LEAD_GUARD").as_deref() {
                        Ok("16") => Guard::Sixteenth,
                        Ok("8") => Guard::Eighth,
                        _ => Guard::Standard,
                    };
                    let layout = Layout::new(base.with_guard(guard).unwrap(), Bandwidth::Wide);
                    let mut tx =
                        SuperTransmitter::with_depth(layout, mode as usize, "TEST1", 350.0, 0.2, 1)
                            .unwrap();
                    tx.set_test(test);
                    let block = tx.layout().modcod.payload_bytes();
                    // Silence of a random length before the signal.
                    let mut audio: Vec<f32> = vec![0.0; 24_000 + (rng.bytes(2)[0] as usize) * 80];
                    tx.push_lead(tune, frames, &mut audio);
                    let mut sent: Vec<Vec<Vec<u8>>> = Vec::new();
                    for _ in 0..3 {
                        let data = rng.bytes(tx.group_bytes());
                        tx.push_group(&data, &mut audio);
                        sent.push(data.chunks(block).map(<[u8]>::to_vec).collect());
                    }
                    tx.push_tail(&mut audio);
                    audio.extend(std::iter::repeat_n(0.0, 48_000));
                    // `LEAD_ECHO` = samples: a second path of 0.9 times the level,
                    // which gives deep dips (22 samples: at 1091 Hz).
                    if let Some(d) = std::env::var("LEAD_ECHO")
                        .ok()
                        .and_then(|v| v.parse::<usize>().ok())
                    {
                        for i in (d..audio.len()).rev() {
                            audio[i] += 0.9 * audio[i - d];
                        }
                    }
                    let audio = impair(audio, Some(snr), 100 + seed, None, &mut rng);
                    let mut rx = SuperReceiver::new(&ReceiverConfig::default());
                    for chunk in audio.chunks(4800) {
                        for ev in rx.push(chunk) {
                            if let SuperEvent::Group(g) = ev {
                                for b in g.blocks.into_iter().flatten() {
                                    first += usize::from(sent[0].contains(&b));
                                    all += usize::from(sent.iter().any(|s| s.contains(&b)));
                                }
                            }
                        }
                    }
                    sent_all += sent[0].len();
                }
                eprintln!(
                    "mode {mode} snr {snr:4.1} tune {tune:2} frames {frames}: first group {first}/{sent_all}, all {all}/{}",
                    3 * sent_all
                );
            }
        }
    }
}

/// Prints `Receiver::tune_fill` for a tune, then an OFDM signal, with noise.
#[test]
#[ignore]
fn tune_fill_trace() {
    for snr in [-3.0, 0.0, 3.0, 20.0] {
        for test in [false, true] {
            let mut rng = Rng::new(5);
            let layout = Layout::new(Mode::B, Bandwidth::Wide);
            let mut tx = SuperTransmitter::with_depth(layout, 3, "TEST1", 350.0, 0.2, 1).unwrap();
            tx.set_test(test);
            let mut audio: Vec<f32> = vec![0.0; 48_000];
            tx.push_lead(75, 0, &mut audio);
            tx.push_group(&rng.bytes(tx.group_bytes()), &mut audio);
            let audio = impair(audio, Some(snr), 5, None, &mut rng);
            let mut rx = hamdrm_core::rx::Receiver::new(ReceiverConfig::default());
            let mut line = format!("snr {snr:4.1} test {test}:");
            for (i, chunk) in audio.chunks(4800).enumerate() {
                rx.push(chunk);
                if i < 50 {
                    line += &format!(" {:.2}", rx.tune_fill());
                }
            }
            eprintln!("{line}");
        }
    }
}

/// SuperTEST against the SNR: `TEST_MODES`, `TEST_SNR`, `TEST_CHANNELS` (awgn, good,
/// poor ...), `TEST_GROUPS`. Prints the blocks with and without the carrier, and
/// the messages.
#[test]
#[ignore]
fn test_carrier_sweep() {
    let list = |k: &str, d: &str| -> Vec<String> {
        std::env::var(k)
            .unwrap_or_else(|_| d.to_string())
            .split(',')
            .map(str::to_string)
            .collect()
    };
    let groups: usize = list("TEST_GROUPS", "20")[0].parse().unwrap();
    for ch in list("TEST_CHANNELS", "awgn") {
        let model = hf_channel(&ch);
        for mode in list("TEST_MODES", "0,3") {
            let mode: usize = mode.parse().unwrap();
            for snr in list("TEST_SNR", "-6,-4,-2,0,2,4") {
                let snr: f64 = snr.parse().unwrap();
                let run = |carrier, lock| {
                    test_carrier_run(mode, 1, carrier, lock, groups, Some(snr), 5, model.as_ref())
                };
                let (g2, n, state, locks, f2) = run(true, true);
                let (g1, ..) = run(true, false);
                let (g0, _, _, _, f0) = run(false, false);
                println!(
                    "TESTC {ch} mode {mode:2} {snr:5.1} dB: blocks {g2}/{n} with the message lock ({locks} locks), {g1}/{n} with the carrier only, {g0}/{n} without; messages {}; FAC BPSK {}/{}, 4-QAM {}/{}",
                    state.map_or("carrier not found".to_string(), |s| format!(
                        "{}/{} mode {}",
                        s.good, s.expected, s.message.mode
                    )),
                    f2.0,
                    f2.1,
                    f0.0,
                    f0.1,
                );
            }
        }
    }
}

/// The largest envelope power over the mean power, dB, after a sideband filter.
fn peak_db(audio: &[f32]) -> f64 {
    let p: Vec<f64> = analytic_band(audio, Some((250.0, 2950.0)))
        .iter()
        .map(|c| c.norm_sqr())
        .collect();
    let p = &p[4800..p.len() - 4800];
    let mean = p.iter().sum::<f64>() / p.len() as f64;
    10.0 * (p.iter().copied().fold(0.0, f64::max) / mean).log10()
}

/// The peak reduction is on by default: the peak is lower by 2 dB or more for the
/// same mean power, the level is the same, and the blocks decode.
#[test]
fn peak_reduction() {
    let layout = Layout::new(Mode::B, Bandwidth::Wide);
    for mode in [1, 6, 10] {
        let make = |clip: bool| {
            let mut rng = Rng::new(9);
            let mut tx = SuperTransmitter::new(layout, mode, "TEST1").unwrap();
            if !clip {
                tx.transmitter().set_clip(None);
            }
            let mut audio = Vec::new();
            let mut sent = Vec::new();
            for i in 0..4 {
                // One group of zeros: the payload scrambler must keep the peaks low.
                let mut data = rng.bytes(tx.group_bytes());
                if i == 2 {
                    data.iter_mut().skip(8).for_each(|b| *b = 0);
                }
                tx.push_group(&data, &mut audio);
                sent.push(data);
            }
            tx.push_tail(&mut audio);
            (audio, sent, tx.layout().modcod.payload_bytes())
        };
        let (plain, _, _) = make(false);
        let (audio, sent, block) = make(true);
        let rms = |a: &[f32]| {
            (a.iter().map(|&v| f64::from(v).powi(2)).sum::<f64>() / a.len() as f64).sqrt()
        };
        let (before, after) = (peak_db(&plain), peak_db(&audio));
        eprintln!("mode {mode}: peak {before:.2} dB -> {after:.2} dB");
        assert!(
            after < before - 2.0,
            "mode {mode}: {before:.2} -> {after:.2}"
        );
        assert!(
            (rms(&audio) / rms(&plain) - 1.0).abs() < 0.03,
            "mode {mode}: level"
        );
        // The receiver gets all blocks after the first group.
        let mut rx = SuperReceiver::new(&ReceiverConfig::default());
        let mut good = 0;
        let mut padded = audio.clone();
        padded.extend(std::iter::repeat_n(0.0, 48_000));
        for chunk in padded.chunks(4800) {
            for ev in rx.push(chunk) {
                if let SuperEvent::Group(g) = ev {
                    for b in g.blocks.into_iter().flatten() {
                        good += usize::from(sent.iter().any(|s| s.chunks(block).any(|c| c == b)));
                    }
                }
            }
        }
        let per = sent[0].len() / block;
        assert!(good >= 3 * per, "mode {mode}: {good} blocks");
    }
}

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
        // "awgn": white noise only.
        let model = hf_channel(&ch);
        assert!(model.is_some() || ch == "awgn", "a channel name");
        for mode in list("FADE_MODES", "0,1,3,5,6,8,10") {
            let mode: usize = mode.parse().unwrap();
            for snr in list("FADE_SNR", "0,3,6,9,12,15,18,21,24,27,30") {
                let snr: f64 = snr.parse().unwrap();
                let (sent, good, reported) =
                    run_channel(layout, mode, groups, Some(snr), 11, model.as_ref());
                eprintln!(
                    "FADE {ch} {m} mode {mode} {}: {snr:.2} dB → {good} of {sent} blocks, {reported} groups",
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
