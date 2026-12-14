// made by CasualArclamp
//! A radiogram carousel through the engine: one engine writes a `.rnei` bundle
//! into a WAV file (two passes, with noise added), a second engine receives the
//! WAV and saves the page and its pictures with their statistics files.
//!
//! `cargo test --release -p hamdrm-engine --test carousel`

use hamdrm_engine::rnei::Bundle;
use hamdrm_engine::{
    Bandwidth, Command, Engine, Input, Options, PttConfig, ReceiverConfig, TxSettings,
};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

fn scratch(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("hamdrm-carousel-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn options(input: Input, out_dir: &Path) -> Options {
    Options {
        input,
        output: Some(String::new()),
        ptt: PttConfig::default(),
        out_dir: out_dir.to_path_buf(),
        rx: ReceiverConfig::default(),
        auto_bsr: false,
        mic: None,
        speaker: None,
        mic_gain: 1.0,
        hybrid_fetch: false,
    }
}

/// Bytes that do not compress (a picture).
fn noise_bytes(n: usize, seed: u32) -> Vec<u8> {
    let mut s = seed;
    (0..n)
        .map(|_| {
            s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (s >> 24) as u8
        })
        .collect()
}

fn files() -> Vec<(String, Vec<u8>)> {
    vec![
        (
            "RNEI-test.html".into(),
            b"<html><img src=\"RNEI-test-1.jpg\"><img src=\"RNEI-test-2.jpg\"></html>".repeat(20),
        ),
        ("RNEI-test-1.jpg".into(), noise_bytes(1500, 1)),
        ("RNEI-test-2.jpg".into(), noise_bytes(2500, 2)),
    ]
}

/// Waits until `f` is true, or panics after `secs` seconds.
fn wait(secs: u64, what: &str, mut f: impl FnMut() -> bool) {
    let t = Instant::now();
    while !f() {
        assert!(t.elapsed() < Duration::from_secs(secs), "timeout: {what}");
        std::thread::sleep(Duration::from_millis(50));
    }
}

/// White noise at `snr_db` in 2.5 kHz, added to a mono 16-bit WAV. With
/// `dropout` (start and length, seconds), the signal is not there in that span:
/// only the noise.
fn add_noise(path: &Path, snr_db: f64, dropout: Option<(f64, f64)>) {
    let mut r = hound::WavReader::open(path).unwrap();
    let spec = r.spec();
    let x: Vec<f64> = r.samples::<i16>().map(|v| f64::from(v.unwrap())).collect();
    let p = x.iter().map(|v| v * v).sum::<f64>() / x.len() as f64;
    // Noise in 2.5 kHz of the 24 kHz band.
    let sigma = (p / 10f64.powf(snr_db / 10.0) * 24_000.0 / 2_500.0).sqrt();
    let mut s = 12345u64;
    let mut gauss = || {
        let mut u = || {
            s = s
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            ((s >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        };
        (-2.0 * u().ln()).sqrt() * (std::f64::consts::TAU * u()).cos()
    };
    let rate = f64::from(spec.sample_rate);
    let gap = dropout.map(|(a, n)| ((a * rate) as usize, ((a + n) * rate) as usize));
    let mut w = hound::WavWriter::create(path, spec).unwrap();
    for (i, v) in x.into_iter().enumerate() {
        let v = if gap.is_some_and(|(a, b)| (a..b).contains(&i)) {
            0.0
        } else {
            v
        };
        w.write_sample((v + sigma * gauss()).clamp(-32768.0, 32767.0) as i16)
            .unwrap();
    }
    w.finalize().unwrap();
}

/// Returns the report.
fn round_trip(
    name: &str,
    bundle: Bundle,
    snr_db: f64,
    dropout: Option<(f64, f64)>,
) -> Vec<hamdrm_engine::ReportRow> {
    // The EasyPal RS file scheme keeps 3 characters of the extension.
    let rs = bundle.sup.is_none() && bundle.rs > 0;
    let dir = scratch(name);
    let wav = dir.join("carousel.wav");
    {
        let tx = Engine::start(options(Input::None, &dir.join("unused")));
        tx.send(Command::ToFile(wav.clone()));
        tx.send(Command::SendBundle(Box::new(bundle), TxSettings::default()));
        wait(300, "the carousel WAV", || {
            tx.with_view(|v| v.log.iter().any(|l| l.contains("written to")))
        });
    }
    add_noise(&wav, snr_db, dropout);
    let rx_dir = dir.join("rx");
    let rx = Engine::start(options(
        Input::File {
            path: wav.clone(),
            speed: 0.0,
        },
        &rx_dir,
    ));
    wait(600, "the end of the recording", || rx.with_view(|v| v.eof));
    // The statistics are written after the end.
    std::thread::sleep(Duration::from_millis(500));
    let report = rx.with_view(|v| v.report.clone());
    let log = rx.with_view(|v| v.log.iter().cloned().collect::<Vec<_>>().join("\n"));
    drop(rx);
    for (n, data) in files() {
        let n = if rs { n.replace(".html", ".htm") } else { n };
        let got =
            std::fs::read(rx_dir.join(&n)).unwrap_or_else(|_| panic!("{n} not saved:\n{log}"));
        assert_eq!(got, data, "{n}");
        let stem = n.rsplit_once('.').unwrap().0;
        let js = std::fs::read_to_string(rx_dir.join(format!("{stem}.js")))
            .unwrap_or_else(|_| panic!("{stem}.js not written"));
        assert!(js.starts_with("data00={ok:1,"), "{js}");
        assert!(js.contains("dechamdrm00={v:1,"), "{js}");
        assert!(js.contains("ended:true"), "{js}");
    }
    assert_eq!(report.len(), 3, "{report:?}");
    assert!(
        report.iter().all(|r| r.saved && r.call == "RNEI"),
        "{report:?}"
    );
    eprintln!("{name}:");
    for r in &report {
        eprintln!(
            "  {} {} good {} lost {} made again, SNR {:.1} dB, margin {:?}",
            r.name, r.good, r.lost, r.rebuilt, r.snr_db, r.margin_db
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
    report
}

#[test]
fn a_superhamdrm_carousel_arrives_with_its_statistics() {
    round_trip("super", Bundle::rnei(files()), 12.0, None);
}

#[test]
fn a_hamdrm_carousel_arrives_with_its_statistics() {
    let b = Bundle {
        sup: None,
        bandwidth: Bandwidth::Wide,
        rs: 2,
        repeat: 2,
        wfid: true,
        ..Bundle::rnei(files())
    };
    round_trip("hamdrm", b, 15.0, None);
}

/// A dropout of 12 s in pass 1 (only noise): blocks of the pictures are lost, and
/// pass 2 completes it with new repair blocks.
#[test]
fn a_superhamdrm_carousel_survives_a_dropout() {
    let b = Bundle::rnei(files());
    let (per, total) = b.timeline().unwrap();
    eprintln!("passes of the files: {per:?} s, all {total:.1} s");
    let report = round_trip("dropout", b, 8.0, Some((15.0, 12.0)));
    assert!(report.iter().any(|r| r.lost > 0), "{report:?}");
}
