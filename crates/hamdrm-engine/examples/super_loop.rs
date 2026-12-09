//! Live sound-card loop for the SuperHAMDRM file layer, with a repeat on request.
//! Two engines listen on the same input device and send into the same output device
//! (e.g. VB-Audio cable A); an engine does not hear its own transmission. PTT stays
//! VOX.
//!
//! 1. A sends a file and stops when B has about half of the blocks.
//! 2. B asks for more blocks.
//! 3. A gets the request and sends that number of new blocks.
//! 4. B has the file: it must be equal to the file sent.
//!
//! `cargo run --release -p hamdrm-engine --example super_loop -- FILE OUT_DIR
//!  [mode 0..11] [guard std|1/4|1/8|1/16|1/32] ["CABLE-A Input"] ["CABLE-A Output"]`

use hamdrm_engine::*;
use std::path::PathBuf;
use std::time::{Duration, Instant};

fn engine(in_dev: &str, out_dev: &str, out_dir: PathBuf) -> Engine {
    Engine::start(Options {
        input: Input::Sound(Some(in_dev.into())),
        output: Some(out_dev.into()),
        ptt: PttConfig::default(),
        out_dir,
        rx: ReceiverConfig::default(),
        auto_bsr: false,
        hybrid_fetch: false,
        mic: None,
        speaker: Some(String::new()),
        mic_gain: 1.0,
    })
}

/// Wait until `done` is true; panics with both logs after `limit` seconds.
fn wait(what: &str, a: &Engine, b: &Engine, limit: u64, mut done: impl FnMut() -> bool) {
    let t0 = Instant::now();
    while !done() {
        if t0.elapsed() > Duration::from_secs(limit) {
            let logs = |e: &Engine| e.with_view(|v| v.log.iter().cloned().collect::<Vec<_>>());
            panic!(
                "timeout: {what}\nA log:\n{}\nB log:\n{}",
                logs(a).join("\n"),
                logs(b).join("\n")
            );
        }
        std::thread::sleep(Duration::from_millis(200));
        if std::env::var("LOOP_TRACE").is_ok() && t0.elapsed().as_millis() % 2000 < 200 {
            for (n, e) in [("A", a), ("B", b)] {
                e.with_view(|v| {
                    eprintln!(
                        "  {n}: in {:.0} dB, tx {}, super {:?}",
                        v.input_db,
                        v.tx.is_some(),
                        v.superrx.as_ref().map(|x| (x.mode, x.last, x.file))
                    )
                });
            }
        }
    }
    eprintln!("{:>5.1} s  {what}", t0.elapsed().as_secs_f64());
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let file = PathBuf::from(&a[0]);
    let out_dir = PathBuf::from(&a[1]);
    let mode: usize = a.get(2).and_then(|v| v.parse().ok()).unwrap_or(3);
    let guard = match a.get(3).map(String::as_str) {
        Some("1/4") => Guard::Quarter,
        Some("1/8") => Guard::Eighth,
        Some("1/16") => Guard::Sixteenth,
        Some("1/32") => Guard::ThirtySecond,
        _ => Guard::Standard,
    };
    let out_dev = a.get(4).cloned().unwrap_or("CABLE-A Input".into());
    let in_dev = a.get(5).cloned().unwrap_or("CABLE-A Output".into());
    let sent = std::fs::read(&file).expect("the file to send");

    let ea = engine(&in_dev, &out_dev, std::env::temp_dir());
    let eb = engine(&in_dev, &out_dev, out_dir);
    std::thread::sleep(Duration::from_millis(800));
    for (n, e) in [("A", &ea), ("B", &eb)] {
        if let Some(err) = e.with_view(|v| v.input_error.clone()) {
            panic!("engine {n}: {err}");
        }
    }
    let s = TxSettings {
        call: "LOOP".into(),
        ..Default::default()
    };
    let sup = SuperSettings {
        mode,
        guard,
        extra_pct: 0,
        clip: std::env::var("NO_CLIP").is_err(),
        test: std::env::var("LOOP_TEST").is_ok(),
        depth: std::env::var("LOOP_DEPTH")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(1),
    };

    ea.send(Command::SendSuperFiles(vec![file], s.clone(), sup));
    wait("B has half of the blocks; A stops", &ea, &eb, 300, || {
        eb.with_view(|v| {
            v.superrx
                .as_ref()
                .and_then(|x| x.file)
                .is_some_and(|(have, need)| 2 * have >= need)
        })
    });
    ea.send(Command::StopTx);
    let (have, need) = eb
        .with_view(|v| v.superrx.as_ref().and_then(|x| x.file))
        .expect("a file in reception");
    eprintln!("         B has {have} of {need} blocks");
    assert!(
        have < need,
        "the file is complete before the stop: use a larger file"
    );
    wait("A is idle", &ea, &eb, 20, || {
        ea.with_view(|v| v.tx.is_none())
    });
    std::thread::sleep(Duration::from_secs(2));

    eb.send(Command::SendSuperRequest(s.clone()));
    wait("A has the request", &ea, &eb, 120, || {
        ea.with_view(|v| v.super_sent.as_ref().is_some_and(|x| x.requested.is_some()))
    });
    let asked = ea
        .with_view(|v| v.super_sent.as_ref().and_then(|x| x.requested))
        .expect("a request");
    eprintln!("         the request is for {asked} blocks");
    wait("B is idle", &ea, &eb, 60, || {
        eb.with_view(|v| v.tx.is_none())
    });
    std::thread::sleep(Duration::from_secs(2));

    ea.send(Command::SendSuperMore(asked, s, sup));
    wait("B has the file", &ea, &eb, 300, || {
        eb.with_view(|v| !v.files.is_empty())
    });
    let got = eb.with_view(|v| v.files[0].clone());
    let data = std::fs::read(&got.path).expect("the received file");
    assert_eq!(data, sent, "the received file differs");
    eprintln!(
        "received {} ({} bytes): equal to the file sent",
        got.name, got.bytes
    );
    for (n, e) in [("A", &ea), ("B", &eb)] {
        eprintln!("--- log of {n}");
        for l in e.with_view(|v| v.log.clone()) {
            eprintln!("{l}");
        }
    }
}
