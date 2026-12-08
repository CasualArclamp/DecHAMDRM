//! Trace the two sideband receivers of an I/Q recording (48 kHz stereo, 16-bit:
//! resample first, e.g. `ffmpeg -i in.wav -ar 48000 out.wav`): one line per
//! second and branch with state, DC frequency, clock, SNR, MER, Doppler, delay and
//! FAC counts.
//! `cargo run --release -p hamdrm-core --example iqtrace -- FILE.wav`

use hamdrm_core::rx::{Receiver, ReceiverConfig, Sideband};

fn main() {
    let path = std::env::args().nth(1).expect("usage: iqtrace FILE.wav");
    let bytes = std::fs::read(&path).expect("read");
    let x: Vec<f32> = bytes[44..]
        .as_chunks::<2>()
        .0
        .iter()
        .map(|b| f32::from(i16::from_le_bytes(*b)) / 32768.0)
        .collect();
    let mut rx: Vec<Receiver> = [Sideband::Upper, Sideband::Lower]
        .into_iter()
        .map(|s| {
            Receiver::new(ReceiverConfig {
                channels: 2,
                iq: Some(s),
                ..Default::default()
            })
        })
        .collect();
    let mut last = [(0u64, 0u64); 2];
    for (sec, chunk) in x.chunks(96_000).enumerate() {
        for (b, r) in rx.iter_mut().enumerate() {
            r.push(chunk);
            let s = r.status();
            let f = |v: Option<f64>| v.map_or("  -  ".into(), |v| format!("{v:5.1}"));
            println!(
                "{sec:3} s {} {:11?} dc {} sro {:+6.2} snr {} mer {} wmer {} dopp {:4.2} delay {:4.2} fac +{}/-{}",
                if b == 0 { "U" } else { "L" },
                s.state,
                s.dc_frequency_hz
                    .map_or("   -   ".into(), |d| format!("{d:7.2}")),
                s.sro_hz,
                f(s.snr_db),
                f(s.mer_db),
                f(s.wmer_db),
                s.doppler_hz,
                s.delay_ms,
                s.fac_ok - last[b].0,
                s.fac_bad - last[b].1,
            );
            last[b] = (s.fac_ok, s.fac_bad);
        }
    }
}
