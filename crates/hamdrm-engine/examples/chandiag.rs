//! Data-aided channel diagnosis of I/Q recordings of one transmission.
//!
//! All the recordings are decoded together (diversity), which gives the cells that
//! were sent: every decoded frame whose packet CRC is good is encoded and
//! interleaved again. With the sent cell x and the received cell r = z·H (z the
//! equalised cell, H the receiver's channel estimate) of a branch, the tool fits
//! the true channel ("genie": H times the mean of r/(x·H) over the cells around a
//! cell, the cell itself left out) and compares:
//!
//! - SNR with the receiver's estimate, Σ|Hx|² / Σ|r − Hx|², against the SNR with
//!   the genie channel: the difference is what channel estimation loses;
//! - the residuals r − H_genie·x of the two sidebands of a recording: a coherence
//!   far above chance means interference that a joint combiner could cancel;
//! - the genie SNR per carrier and per symbol of the frame.
//!
//! `cargo run --release -p hamdrm-engine --example chandiag -- A.wav [B.wav …]`

use decdrm_core::fec::qam::EqCell;
use decdrm_core::interleave::CellInterleaver;
use hamdrm_core::cellmap::CellMap;
use hamdrm_core::rx::diversity::{DiversityInput, DiversityReceiver, FrameTap};
use hamdrm_core::rx::{ReceiverConfig, ReceiverEvent};
use hamdrm_core::{Cplx, Real};
use std::collections::HashMap;

fn db(x: Real) -> Real {
    10.0 * x.max(1e-30).log10()
}

/// Sums for one branch.
#[derive(Default, Clone)]
struct Acc {
    sig_est: Real,
    err_est: Real,
    sig_gen: Real,
    err_gen: Real,
    /// |H_est − H_genie|² and |H_genie|².
    dh: Real,
    h2: Real,
    cells: usize,
    frames: usize,
    /// Genie signal and error per carrier and per symbol.
    car: HashMap<usize, (Real, Real)>,
    sym: HashMap<usize, (Real, Real)>,
    /// Genie error power and symbol errors of the receiver's own cells.
    hard_err: usize,
}

fn main() {
    let paths: Vec<String> = std::env::args().skip(1).collect();
    assert!(!paths.is_empty(), "usage: chandiag A.wav [B.wav …]");
    let recs: Vec<Vec<f32>> = paths
        .iter()
        .map(|p| {
            let (s, ch) = hamdrm_engine::read_recording(std::path::Path::new(p)).expect("read");
            assert_eq!(ch, 2, "{p}: stereo I/Q needed");
            s
        })
        .collect();
    let inputs = vec![DiversityInput::Iq; recs.len()];
    let mut rx = DiversityReceiver::new(&inputs, &ReceiverConfig::default());
    rx.keep_taps();
    let longest = recs.iter().map(|r| r.len()).max().unwrap_or(0);
    let mut cfg = None;
    let mut note = |evs: Vec<ReceiverEvent>| {
        for ev in evs {
            if let ReceiverEvent::Configured(c) = ev {
                cfg = Some(c);
            }
        }
    };
    for from in (0..longest).step_by(9600) {
        for (i, r) in recs.iter().enumerate() {
            if from < r.len() {
                note(rx.push(i, &r[from..(from + 9600).min(r.len())]));
            }
        }
    }
    note(rx.flush());
    let taps: Vec<FrameTap> = rx.take_taps();
    let cfg = cfg.expect("no signal");
    println!("{cfg}; {} frames", taps.len());
    let map = CellMap::new(cfg.layout);
    // (symbol, carrier offset) of each MSC cell in frame order.
    let mut pos = Vec::new();
    for s in 0..map.symbols_per_frame {
        for &c in map.msc_carriers(s) {
            pos.push((s, c as usize));
        }
    }
    let n_mux = pos.len();
    let depth = cfg.interleave.depth();

    // The sent cells of each frame: good blocks through the interleaver again.
    let mut truth: HashMap<i64, Vec<Cplx>> = HashMap::new();
    let mut il = CellInterleaver::new(n_mux, depth);
    let (mut run, mut prev) = (0usize, i64::MIN);
    let mut good_blocks = 0;
    for t in &taps {
        let n = t.bytes.len();
        let ok = n >= 4
            && t.reencoded.len() == n_mux
            && hamdrm_data::crc16(&t.bytes[..n - 2])
                == u16::from_be_bytes([t.bytes[n - 2], t.bytes[n - 1]]);
        if !ok || t.n != prev + 1 {
            il = CellInterleaver::new(n_mux, depth);
            run = 0;
        }
        prev = t.n;
        if !ok {
            prev = i64::MIN;
            continue;
        }
        good_blocks += 1;
        let frame = il.push(&t.reencoded);
        run += 1;
        if run >= depth {
            truth.insert(t.n - (depth as i64 - 1), frame);
        }
    }
    println!(
        "{good_blocks} blocks with a good CRC; sent cells known for {} frames",
        truth.len()
    );

    // Check the alignment: the combined cells' quadrants against the sent cells.
    let (mut same, mut all) = (0usize, 0usize);
    for t in &taps {
        if let Some(x) = truth.get(&t.n)
            && t.combined.len() == n_mux
        {
            for (c, x) in t.combined.iter().zip(x) {
                if c.chan > 0.0 {
                    all += 1;
                    same += usize::from(
                        (c.sig.re < 0.0) == (x.re < 0.0) && (c.sig.im < 0.0) == (x.im < 0.0),
                    );
                }
            }
        }
    }
    println!(
        "combined cells agree with the sent cells: {:.1} % of {all}",
        100.0 * same as Real / all.max(1) as Real
    );

    let branches = rx.branch_inputs().len();
    let mut acc = vec![Acc::default(); branches];
    // Per input: coherence of the two sidebands' residuals per frame.
    let mut coh: Vec<Vec<(Real, Real)>> = vec![Vec::new(); recs.len()];
    let symbols = map.symbols_per_frame;
    let carriers = map.num_carriers;
    for t in &taps {
        let Some(x) = truth.get(&t.n) else { continue };
        let mut resid: Vec<Option<Vec<Cplx>>> = vec![None; branches];
        for (b, f) in t.branches.iter().enumerate() {
            let Some(f) = f else { continue };
            let Some(cells) = f.msc.as_ref() else {
                continue;
            };
            if cells.len() != n_mux || f.msc_chan.len() != n_mux {
                continue;
            }
            resid[b] = Some(analyse(
                cells,
                &f.msc_chan,
                x,
                &pos,
                symbols,
                carriers,
                &mut acc[b],
            ));
        }
        #[allow(clippy::needless_range_loop)]
        for i in 0..recs.len() {
            let pair: Vec<usize> = (0..branches)
                .filter(|&b| rx.branch_inputs()[b] == i)
                .collect();
            if let [u, l] = pair[..]
                && let (Some(a), Some(b)) = (&resid[u], &resid[l])
            {
                let (mut direct, mut mirror, mut pa, mut pb) =
                    (Cplx::new(0.0, 0.0), Cplx::new(0.0, 0.0), 0.0, 0.0);
                for (ea, eb) in a.iter().zip(b) {
                    direct += ea * eb.conj();
                    mirror += ea * eb;
                    pa += ea.norm_sqr();
                    pb += eb.norm_sqr();
                }
                let d = (pa * pb).sqrt().max(1e-30);
                coh[i].push((direct.norm() / d, mirror.norm() / d));
            }
        }
    }

    for (b, a) in acc.iter().enumerate() {
        let i = rx.branch_inputs()[b];
        let side = if b % 2 == 0 { "upper" } else { "lower" };
        if a.cells == 0 {
            println!("\n{} {side}: no frames", paths[i]);
            continue;
        }
        println!(
            "\n{} {side}: {} frames, {} cells",
            paths[i], a.frames, a.cells
        );
        println!(
            "  SNR with the receiver's channel estimate {:5.1} dB; with the genie channel {:5.1} dB; loss {:4.1} dB",
            db(a.sig_est / a.err_est),
            db(a.sig_gen / a.err_gen),
            db(a.sig_gen / a.err_gen) - db(a.sig_est / a.err_est)
        );
        println!(
            "  estimate error |H_est − H_genie|²/|H|² {:5.1} dB; cell errors before FEC {:4.1} %",
            db(a.dh / a.h2),
            100.0 * a.hard_err as Real / a.cells as Real
        );
        let mut car: Vec<_> = a.car.iter().collect();
        car.sort_by_key(|(c, _)| **c);
        let line: Vec<String> = car
            .chunks(4)
            .map(|g| {
                let (s, e) = g
                    .iter()
                    .fold((0.0, 0.0), |acc, (_, v)| (acc.0 + v.0, acc.1 + v.1));
                format!("{:.0}", db(s / e))
            })
            .collect();
        println!(
            "  genie SNR by carrier (groups of 4, low to high): {}",
            line.join(" ")
        );
        let mut sym: Vec<_> = a.sym.iter().collect();
        sym.sort_by_key(|(s, _)| **s);
        let line: Vec<String> = sym
            .iter()
            .map(|(_, v)| format!("{:.0}", db(v.0 / v.1)))
            .collect();
        println!("  genie SNR by symbol of the frame: {}", line.join(" "));
    }
    for (i, c) in coh.iter().enumerate() {
        if c.is_empty() {
            continue;
        }
        let med = |k: usize| {
            let mut v: Vec<Real> = c.iter().map(|p| if k == 0 { p.0 } else { p.1 }).collect();
            v.sort_by(|a, b| a.total_cmp(b));
            v[v.len() / 2]
        };
        println!(
            "\n{}: coherence of the two sidebands' residuals per frame, median: direct {:.2}, mirrored {:.2} (chance {:.2})",
            paths[i],
            med(0),
            med(1),
            1.0 / (n_mux as Real).sqrt()
        );
    }
}

/// One branch's frame against the sent cells; returns the genie residuals.
fn analyse(
    cells: &[EqCell],
    chan: &[Cplx],
    x: &[Cplx],
    pos: &[(usize, usize)],
    symbols: usize,
    carriers: usize,
    a: &mut Acc,
) -> Vec<Cplx> {
    // Least-squares channel r/x on the (symbol, carrier) grid.
    let mut grid: Vec<Option<Cplx>> = vec![None; symbols * carriers];
    let r: Vec<Cplx> = cells.iter().zip(chan).map(|(c, h)| c.sig * h).collect();
    for (i, &(s, c)) in pos.iter().enumerate() {
        // As a ratio to the receiver's estimate: the estimate carries the phase
        // slope across the carriers (the timing), the ratio is smooth.
        if chan[i].norm_sqr() > 0.0 {
            grid[s * carriers + c] = Some(r[i] / x[i] / chan[i]);
        }
    }
    let mut out = vec![Cplx::new(0.0, 0.0); cells.len()];
    a.frames += 1;
    for (i, &(s, c)) in pos.iter().enumerate() {
        let (mut sum, mut n) = (Cplx::new(0.0, 0.0), 0usize);
        for ds in -1i64..=1 {
            for dc in -2i64..=2 {
                if ds == 0 && dc == 0 {
                    continue;
                }
                let (ss, cc) = (s as i64 + ds, c as i64 + dc);
                if ss < 0 || cc < 0 || ss >= symbols as i64 || cc >= carriers as i64 {
                    continue;
                }
                if let Some(h) = grid[ss as usize * carriers + cc as usize] {
                    sum += h;
                    n += 1;
                }
            }
        }
        if n < 6 {
            continue;
        }
        let he = chan[i];
        let hg = he * (sum / n as Real);
        let e_est = r[i] - he * x[i];
        let e_gen = r[i] - hg * x[i];
        // The genie's own noise adds 1/n to its residual.
        let k = n as Real / (n as Real + 1.0);
        let xx = x[i].norm_sqr();
        a.sig_est += he.norm_sqr() * xx;
        a.err_est += e_est.norm_sqr();
        a.sig_gen += hg.norm_sqr() * xx;
        a.err_gen += e_gen.norm_sqr() * k;
        a.dh += (he - hg).norm_sqr();
        a.h2 += hg.norm_sqr();
        a.cells += 1;
        let z = cells[i].sig;
        a.hard_err +=
            usize::from((z.re < 0.0) != (x[i].re < 0.0) || (z.im < 0.0) != (x[i].im < 0.0));
        let e = a.car.entry(c).or_default();
        e.0 += hg.norm_sqr() * xx;
        e.1 += e_gen.norm_sqr() * k;
        let e = a.sym.entry(s).or_default();
        e.0 += hg.norm_sqr() * xx;
        e.1 += e_gen.norm_sqr() * k;
        out[i] = e_gen;
    }
    out
}
