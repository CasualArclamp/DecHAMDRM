//! The TUNE signal of SuperTEST into a WAV file: `tune_wav OUT.wav [SECONDS]`.
use hamdrm_core::params::{Bandwidth, Layout, Mode};
use hamdrm_core::testcarrier::TuneSignal;

fn main() {
    let mut args = std::env::args().skip(1);
    let path = args.next().expect("OUT.wav");
    let seconds: usize = args.next().and_then(|v| v.parse().ok()).unwrap_or(20);
    let spec = hound::WavSpec {
        channels: 1,
        sample_rate: 48_000,
        bits_per_sample: 16,
        sample_format: hound::SampleFormat::Int,
    };
    let mut w = hound::WavWriter::create(path, spec).unwrap();
    let mut tune = TuneSignal::new(
        Layout::new(Mode::B, Bandwidth::Wide),
        5,
        2,
        "N0CALL/P",
        350.0,
        0.2,
    );
    let mut audio = vec![0.0; 24_000];
    while audio.len() < seconds * 48_000 {
        tune.push_symbol(&mut audio);
    }
    for v in audio {
        w.write_sample((v * 32767.0) as i16).unwrap();
    }
}
