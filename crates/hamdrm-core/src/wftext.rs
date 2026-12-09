//! Waterfall text ("waterfall ID"): the callsign or a short message drawn on the
//! receiver's waterfall, as EasyDRF's G / B / ID buttons do (`docs/spec/app.md` §6.1;
//! EasyDRF `WFText.cpp`, 8×8 font from ChirpHel by DF6NM via `WFText.h`).
//!
//! The font is EasyDRF's. The renderer is our own ([`render`]): filled letters
//! with smooth edges, 3.2 s for all texts. Any waterfall shows the text; no
//! receiver decodes it.

use crate::params::SAMPLE_RATE;
use crate::{Cplx, Real};
use decdrm_core::dsp::fft::Fft;
use std::f64::consts::PI;

/// Longest text (EasyDRF `WFText.cpp:82-117`).
pub const MAX_CHARS: usize = 20;

/// ASCII 32..=127 glyphs: pixel (x, y) (x = column from the left, y = row from the
/// top) is bit `(7 − x)·8 + y`.
const FONT: [u64; 96] = [
    0x0000000000000000,
    0x0000065f5f060000,
    0x0003070000070300,
    0x147f7f147f7f1400,
    0x00242e6b6b3a1200,
    0x466630180c666200,
    0x307a4f5d377a4800,
    0x0000040703000000,
    0x00001c3e63410000,
    0x000041633e1c0000,
    0x082a3e1c1c3e2a08,
    0x0008083e3e080800,
    0x000080e060000000,
    0x0008080808080800,
    0x0000006060000000,
    0x6030180c06030100,
    0x1c3e6349633e1c00,
    0x0040427f7f404000,
    0x42637159496f6600,
    0x22634949497f3600,
    0x181c16537f7f5000,
    0x2f6f494949793100,
    0x3c7e4b4949783000,
    0x030371790d070300,
    0x367f4949497f3600,
    0x064f4949693f1e00,
    0x0000006666000000,
    0x000080e666000000,
    0x0000081c36634100,
    0x0024242424242400,
    0x004163361c080000,
    0x020301595d070200,
    0x3e7f415d5d1f1e00,
    0x7c7e0b090b7e7c00,
    0x417f7f49497f3600,
    0x1c3e634141632200,
    0x417f7f41633e1c00,
    0x417f7f495d416300,
    0x417f7f491d010300,
    0x1c3e634151337200,
    0x7f7f0808087f7f00,
    0x0000417f7f410000,
    0x307040417f3f0100,
    0x417f7f081c776300,
    0x417f7f4140607000,
    0x7f7f0e1c0e7f7f00,
    0x7f7f060c187f7f00,
    0x3e7f4141417f3e00,
    0x417f7f49090f0600,
    0x3e7f4141e1ffbe00,
    0x417f7f09197f6600,
    0x0022674d59732200,
    0x0007437f7f430700,
    0x3f7f4040407f3f00,
    0x1f3f6040603f1f00,
    0x3f7f6038607f3f00,
    0x63771c081c776300,
    0x00074f78784f0700,
    0x476371594d677300,
    0x00007f7f41410000,
    0x0103060c18306000,
    0x000041417f7f0000,
    0x080c0603060c0800,
    0x8080808080808080,
    0x0000010306040000,
    0x207454543c784000,
    0x417f3f44447c3800,
    0x387c4444446c2800,
    0x387c44453f7f4000,
    0x387c5454545c1800,
    0x487e7f4909030200,
    0x98bca4a4f87c0400,
    0x417f7f08047c7800,
    0x0000447d7d400000,
    0x0060e08080fd7d00,
    0x417f7f10386c4400,
    0x0000417f7f400000,
    0x7c7c0c780c7c7800,
    0x047c7804047c7800,
    0x387c4444447c3800,
    0x84fcf8a4243c1800,
    0x183c24a4f8fc8400,
    0x447c784c040c0800,
    0x485c545454742400,
    0x04043f7f44642000,
    0x3c7c40403c7c4000,
    0x1c3c6040603c1c00,
    0x3c7c6038607c3c00,
    0x446c3810386c4400,
    0x9cbca0a0a0fc7c00,
    0x004c64745c4c6400,
    0x0008083e77414100,
    0x0000007f7f000000,
    0x004141773e080800,
    0x0203010302030100,
    0x70784c464c787000,
];

/// Pixel of character `c` at column `x`, row `y` (row 0 = top).
fn pixel(c: u8, x: usize, y: usize) -> bool {
    let i = (c.clamp(32, 127) - 32) as usize;
    FONT[i] >> ((7 - x) * 8 + y) & 1 == 1
}

/// Rows of the picture: the 8 rows of the font, made 2 times finer.
const ROWS: usize = 16;
/// Samples of one row at 48 kHz: 200 ms. The lines of a row are 5 Hz apart.
const ROW_LEN: usize = 9600;
/// Samples of the fade between two rows: 10 ms.
const FADE: usize = 480;
/// The text is from this frequency above carrier 0, Hz, and this wide.
const LOW_HZ: Real = 80.0;
const SPAN_HZ: Real = 2460.0;

/// The text as a picture of 16 columns for each character and [`ROWS`] rows (row 0
/// = top): the 8×8 font made 2 times finer with the Scale2x rule (A. Mazzoleni,
/// 2001), which makes the diagonal edges smooth.
fn bitmap(chars: &[u8]) -> Vec<Vec<bool>> {
    let w = 8 * chars.len();
    let at = |x: isize, y: isize| -> bool {
        (0..w as isize).contains(&x)
            && (0..8).contains(&y)
            && pixel(chars[x as usize / 8], x as usize % 8, y as usize)
    };
    let mut out = vec![vec![false; 2 * w]; ROWS];
    for y in 0..8isize {
        for x in 0..w as isize {
            let p = at(x, y);
            let (a, b, c, d) = (at(x, y - 1), at(x + 1, y), at(x - 1, y), at(x, y + 1));
            let (ux, uy) = (2 * x as usize, 2 * y as usize);
            out[uy][ux] = if c == a && c != d && a != b { a } else { p };
            out[uy][ux + 1] = if a == b && a != c && b != d { b } else { p };
            out[uy + 1][ux] = if d == c && d != b && c != a { c } else { p };
            out[uy + 1][ux + 1] = if b == d && b != a && d != c { d } else { p };
        }
    }
    out
}

/// Render `text` (ASCII, at most 20 characters) as real 48 kHz audio for a carrier-0
/// frequency `dc_freq` (the text then spans dc+80 .. dc+2540 Hz), RMS `rms`.
///
/// Our own renderer (EasyDRF repeats a block of 43 ms up to 50 times for each of 8
/// rows: lines 23 Hz apart, and up to 17 s for a short text). Here each of the 16
/// rows is one block of 200 ms: all lines of a lit pixel, 5 Hz apart, with random
/// phases. A waterfall shows that as a filled area. The rows fade into each other
/// in 10 ms, so there is no click. All texts take 3.2 s.
pub fn render(text: &str, dc_freq: Real, rms: Real) -> Vec<f32> {
    let chars: Vec<u8> = text.bytes().take(MAX_CHARS).collect();
    let chars = if chars.is_empty() { vec![b' '] } else { chars };
    let map = bitmap(&chars);
    let cols = map[0].len();
    let bin_hz = Real::from(SAMPLE_RATE) / ROW_LEN as Real;
    let first = ((dc_freq + LOW_HZ) / bin_hz).round() as usize;
    let bins = (SPAN_HZ / bin_hz).round() as usize;
    let mut fft = Fft::new(ROW_LEN);
    let mut block = vec![Cplx::new(0.0, 0.0); ROW_LEN];
    let mut out = vec![0.0f64; ROWS * ROW_LEN + FADE];
    let mut seed: u32 = 0x1234_5678;
    // Bottom row first: the text reads upright on a waterfall that moves down.
    for (r, row) in map.iter().rev().enumerate() {
        block.iter_mut().for_each(|v| *v = Cplx::new(0.0, 0.0));
        for b in 0..bins {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            if row[b * cols / bins] && first + b < ROW_LEN / 2 {
                let ph = 2.0 * PI * Real::from(seed >> 8) / Real::from(1u32 << 24);
                block[first + b] = Cplx::from_polar(1.0, ph);
            }
        }
        fft.inverse(&mut block);
        // The block is one period: it continues into the fade to the next row.
        for t in 0..ROW_LEN + FADE {
            let edge = t.min(ROW_LEN + FADE - 1 - t);
            let g = if edge < FADE {
                0.5 - 0.5 * (PI * (edge as Real + 0.5) / FADE as Real).cos()
            } else {
                1.0
            };
            out[r * ROW_LEN + t] += g * block[t % ROW_LEN].re;
        }
    }
    let p = (out.iter().map(|v| v * v).sum::<f64>() / out.len() as f64).sqrt();
    let g = if p > 0.0 { rms / p } else { 0.0 };
    // The phases are random: cut the few peaks at 3 times the RMS level of the
    // loudest row (the rows with the most lit pixels).
    let top = map
        .iter()
        .map(|row| row.iter().filter(|&&b| b).count())
        .max()
        .unwrap_or(0);
    let lit = map.iter().flatten().filter(|&&b| b).count().max(1);
    let limit = 3.0 * rms * (top as Real * ROWS as Real / lit as Real).sqrt();
    out.iter()
        .map(|v| (v * g).clamp(-limit, limit) as f32)
        .collect()
}

/// Duration of `render(text, …)` in seconds.
pub fn duration(_text: &str) -> Real {
    (ROWS * ROW_LEN + FADE) as Real / Real::from(SAMPLE_RATE)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn length_and_band() {
        let a = render("TEST", 350.0, 0.2);
        assert_eq!(a.len(), (duration("TEST") * 48000.0).round() as usize);
        // Energy must sit inside the SSB passband (300..3000 Hz).
        let n = 4096;
        let mut fft = Fft::new(n);
        let bin = 48000.0 / n as f64;
        let (mut inb, mut tot) = (0.0, 0.0);
        for chunk in a.chunks_exact(n) {
            let mut buf: Vec<Cplx> = chunk
                .iter()
                .map(|&v| Cplx::new(f64::from(v), 0.0))
                .collect();
            fft.forward(&mut buf);
            for (i, v) in buf[..n / 2].iter().enumerate() {
                let e = v.norm_sqr();
                tot += e;
                if (300.0..3000.0).contains(&(i as f64 * bin)) {
                    inb += e;
                }
            }
        }
        assert!(inb / tot > 0.99, "{}", inb / tot);
    }

    #[test]
    fn glyph_a_has_pixels() {
        assert!((0..8).any(|x| (0..8).any(|y| pixel(b'A', x, y))));
        assert!(!(0..8).any(|x| (0..8).any(|y| pixel(b' ', x, y))));
    }
}
