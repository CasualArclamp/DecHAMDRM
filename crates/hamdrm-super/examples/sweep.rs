//! Thresholds of the SuperHAMDRM codes and of the HamDRM K = 7 multilevel code on the
//! same cell channel: `cargo run --release -p hamdrm-super --example sweep [awgn|fading]`.
//!
//! The channel acts on the cells: white noise, or white noise with an independent
//! Rayleigh fade on each cell that the receiver knows (the limit of a long interleaver
//! on a fading HF channel). A threshold is the lowest Es/N0 on a 0.25 dB grid where at
//! most 1 % of the blocks fail, and the next two steps too.

use decdrm_core::fec::qam::EqCell;
use hamdrm_core::cellmap::CellMap;
use hamdrm_core::mlc::{MlcDecoder, MlcEncoder, MlcParams};
use hamdrm_core::params::{Bandwidth, Layout, Mode, Qam};
use hamdrm_super::{Cell, Constellation, Cplx, Decoder, Encoder, Modcod};

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn uniform(&mut self) -> f64 {
        ((self.next() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    /// A complex Gaussian sample of the variance `var`.
    fn gauss(&mut self, var: f64) -> Cplx {
        let r = (-var * self.uniform().ln()).sqrt();
        let a = std::f64::consts::TAU * self.uniform();
        Cplx::new(r * a.cos(), r * a.sin())
    }
}

/// Send `tx` through the channel: (equalised cell, |H|²/σ²).
fn channel(tx: &[Cplx], esn0_db: f64, fading: bool, rng: &mut Rng) -> Vec<(Cplx, f64)> {
    let var = 10f64.powf(-esn0_db / 10.0);
    tx.iter()
        .map(|&x| {
            let h = if fading {
                rng.gauss(1.0)
            } else {
                Cplx::new(1.0, 0.0)
            };
            let r = x * h + rng.gauss(var);
            (r / h, h.norm_sqr() / var)
        })
        .collect()
}

/// The threshold of a block test `fails(esn0_db) -> failed blocks of `blocks``.
fn threshold(start: f64, blocks: usize, mut fails: impl FnMut(f64) -> usize) -> f64 {
    let limit = blocks / 100;
    let mut snr = start;
    let mut good = 0;
    loop {
        if fails(snr) <= limit {
            good += 1;
            if good == 3 {
                return snr - 0.5;
            }
        } else {
            good = 0;
        }
        snr += 0.25;
        if snr > 45.0 {
            return f64::NAN;
        }
    }
}

fn main() {
    let fading = std::env::args().nth(1).as_deref() == Some("fading");
    let blocks: usize = std::env::args()
        .nth(2)
        .and_then(|v| v.parse().ok())
        .unwrap_or(100);
    println!(
        "channel: {}; {blocks} blocks for each point",
        if fading {
            "Rayleigh on each cell, known"
        } else {
            "AWGN"
        }
    );
    println!("code                      bits/cell  threshold Es/N0  mean iterations");
    let mut rng = Rng(0x9E37_79B9_7F4A_7C15);

    // HamDRM: mode B, 2.5 kHz, the five MSC codes.
    let n_mux = CellMap::new(Layout::new(Mode::B, Bandwidth::Wide)).msc_cells_per_frame;
    for (qam, prot, name) in [
        (Qam::Qam4, 0, "HamDRM 4-QAM 1/2 (ours)"),
        (Qam::Qam4, 1, "HamDRM 4-QAM 3/5"),
        (Qam::Qam16, 0, "HamDRM 16-QAM prot 0"),
        (Qam::Qam16, 1, "HamDRM 16-QAM prot 1"),
        (Qam::Qam64, 0, "HamDRM 64-QAM prot 0"),
        (Qam::Qam64, 1, "HamDRM 64-QAM prot 1"),
    ] {
        let params = MlcParams::msc(qam, prot, n_mux);
        let enc = MlcEncoder::new(params.clone());
        let mut dec = MlcDecoder::new(params.clone(), 2);
        let n = params.total_bits();
        let t = threshold(-2.0, blocks * 4, |snr| {
            let mut bad = 0;
            for _ in 0..blocks * 4 {
                let data: Vec<u8> = (0..n).map(|_| (rng.next() >> 40 & 1) as u8).collect();
                let mut tx = Vec::new();
                enc.encode(&data, &mut tx);
                let rx: Vec<EqCell> = channel(&tx, snr, fading, &mut rng)
                    .into_iter()
                    .map(|(sig, w)| EqCell { sig, chan: w })
                    .collect();
                let mut out = Vec::new();
                dec.decode(&rx, &mut out);
                bad += usize::from(out != data);
            }
            bad
        });
        println!("{name:<25} {:>8.3}  {t:>8.2} dB", n as f64 / n_mux as f64);
    }

    for cst in Constellation::ALL {
        for (num, den) in Modcod::RATES {
            let mc = Modcod::new(cst, num, den).expect("a short code");
            let enc = Encoder::new(mc);
            let mut dec = Decoder::new(mc);
            let (mut iters, mut count) = (0usize, 0usize);
            let start = if fading { -8.0 } else { -10.0 };
            let t = threshold(start, blocks, |snr| {
                let mut bad = 0;
                iters = 0;
                count = 0;
                for _ in 0..blocks {
                    let data: Vec<u8> = (0..mc.payload_bytes())
                        .map(|_| (rng.next() >> 40) as u8)
                        .collect();
                    let mut tx = Vec::new();
                    enc.encode(&data, &mut tx);
                    let rx: Vec<Cell> = channel(&tx, snr, fading, &mut rng)
                        .into_iter()
                        .map(|(sig, weight)| Cell { sig, weight })
                        .collect();
                    let d = dec.decode(&rx, 50);
                    iters += d.iterations;
                    count += 1;
                    bad += usize::from(d.payload.as_deref() != Some(&data[..]));
                }
                bad
            });
            println!(
                "{:<25} {:>8.3}  {t:>8.2} dB  {:>6.1}",
                mc.to_string(),
                mc.efficiency(),
                iters as f64 / count.max(1) as f64
            );
        }
    }
}
