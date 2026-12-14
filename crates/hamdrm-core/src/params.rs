//! HamDRM transmission parameters: robustness modes A/B/E, the two bandwidths and
//! the MSC coding choices signalled in the FAC (`docs/spec/phy.md` §1, §4, §5).
//!
//! Everything runs at [`SAMPLE_RATE`] (48 kHz), as in EasyDRF and DecDRM: every mode
//! then has an integer number of samples per useful symbol and guard interval.

use decdrm_core::fec::qam::Mapping;
use std::fmt;

/// Working sample rate, Hz (EasyDRF `TableDRMGlobal.h:43`).
pub const SAMPLE_RATE: u32 = 48_000;
/// Transmission frames per super frame.
pub const FRAMES_PER_SUPERFRAME: usize = 3;
/// One transmission frame (400 ms) in samples, the same in every mode.
pub const SAMPLES_PER_FRAME: usize = 19_200;
/// Default audio frequency of carrier k = 0 on air, Hz (EasyDRF `DrmTransmitter.cpp:212`,
/// QSSTV `CDrmTransmitter.cpp:217`; EasyDRF's receiver searches 350 ± 5 Hz).
pub const DEFAULT_DC_FREQ: f64 = 350.0;

/// The numerology of a robustness mode: useful symbol length, carriers and pilots.
/// A and B are DRM30's; E is HamDRM's own (Tu = 13.33 ms), not DRM30 C or D.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum BaseMode {
    A,
    B,
    E,
}

/// The guard interval of a mode. `Standard` is the HamDRM one (Tg/Tu = 1/9 in mode A,
/// 1/4 in B, 1/2 in E), which EasyPal, EasyDRF and QSSTV use. The others are for the
/// SuperHAMDRM modes: as in DVB-T, a shorter guard gives more symbols in a second
/// (and wastes less power) where the echoes of the path are short.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Guard {
    Standard,
    /// Tg/Tu = 1/4.
    Quarter,
    /// Tg/Tu = 1/8.
    Eighth,
    /// Tg/Tu = 1/16.
    Sixteenth,
    /// Tg/Tu = 1/32.
    ThirtySecond,
}

impl Guard {
    pub const ALL: [Guard; 5] = [
        Self::Standard,
        Self::Quarter,
        Self::Eighth,
        Self::Sixteenth,
        Self::ThirtySecond,
    ];

    /// Tg/Tu as (numerator, denominator); `None` for `Standard`.
    pub const fn ratio(self) -> Option<(usize, usize)> {
        match self {
            Self::Standard => None,
            Self::Quarter => Some((1, 4)),
            Self::Eighth => Some((1, 8)),
            Self::Sixteenth => Some((1, 16)),
            Self::ThirtySecond => Some((1, 32)),
        }
    }
}

/// A robustness mode: a numerology with a guard interval. [`Mode::A`], [`Mode::B`]
/// and [`Mode::E`] are the HamDRM modes (standard guard).
///
/// The cell map (pilots, FAC cells, symbols in a frame) depends only on the
/// numerology. With another guard the symbols, and so the frame, get shorter:
/// see [`Mode::frame_samples`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Mode {
    base: BaseMode,
    guard: Guard,
}

#[allow(non_upper_case_globals)]
impl Mode {
    pub const A: Mode = Mode {
        base: BaseMode::A,
        guard: Guard::Standard,
    };
    pub const B: Mode = Mode {
        base: BaseMode::B,
        guard: Guard::Standard,
    };
    pub const E: Mode = Mode {
        base: BaseMode::E,
        guard: Guard::Standard,
    };

    /// The HamDRM modes.
    pub const ALL: [Mode; 3] = [Self::A, Self::B, Self::E];

    pub const fn base(self) -> BaseMode {
        self.base
    }

    pub const fn guard(self) -> Guard {
        self.guard
    }

    /// This numerology with another guard interval. `None` where the guard is not a
    /// whole number of samples of the receiver's timing grid (a multiple of 8). A
    /// guard that is equal to the standard one gives the standard mode.
    pub fn with_guard(self, guard: Guard) -> Option<Mode> {
        let std = Mode {
            base: self.base,
            guard: Guard::Standard,
        };
        let Some((n, d)) = guard.ratio() else {
            return Some(std);
        };
        let len = self.fft_size() * n;
        if !len.is_multiple_of(d * 8) {
            return None;
        }
        if len / d == std.guard_len() {
            return Some(std);
        }
        // A guard that is near the standard one (mode A: 1/8 and 1/9) gains nothing,
        // and the receiver cannot tell the two symbol lengths apart.
        if (len / d).abs_diff(std.guard_len()) * 4 < std.guard_len() {
            return None;
        }
        Some(Mode {
            base: self.base,
            guard,
        })
    }

    /// All modes: the HamDRM ones first, then each numerology with the other guards.
    pub fn all_guards() -> Vec<Mode> {
        let mut v = Self::ALL.to_vec();
        for m in Self::ALL {
            for g in Guard::ALL {
                if let Some(x) = m.with_guard(g)
                    && !v.contains(&x)
                {
                    v.push(x);
                }
            }
        }
        v
    }

    /// Index 0..=2 of the numerology, used to address per-mode tables.
    pub const fn index(self) -> usize {
        self.base as usize
    }

    /// Useful symbol length Tu in samples at 48 kHz (= FFT size)
    /// (EasyDRF `TableDRMGlobal.h:49,54,59`).
    pub const fn fft_size(self) -> usize {
        match self.base {
            BaseMode::A => 1152,
            BaseMode::B => 1024,
            BaseMode::E => 640,
        }
    }

    /// Tg/Tu as (numerator, denominator).
    pub const fn guard_ratio(self) -> (usize, usize) {
        match self.guard.ratio() {
            Some(r) => r,
            None => match self.base {
                BaseMode::A => (1, 9),
                BaseMode::B => (1, 4),
                BaseMode::E => (1, 2),
            },
        }
    }

    pub const fn guard_len(self) -> usize {
        let (n, d) = self.guard_ratio();
        self.fft_size() * n / d
    }

    pub const fn symbol_len(self) -> usize {
        self.fft_size() + self.guard_len()
    }

    pub const fn symbols_per_frame(self) -> usize {
        match self.base {
            BaseMode::A | BaseMode::B => 15,
            BaseMode::E => 20,
        }
    }

    pub const fn symbols_per_superframe(self) -> usize {
        self.symbols_per_frame() * FRAMES_PER_SUPERFRAME
    }

    /// Samples in a transmission frame: [`SAMPLES_PER_FRAME`] (400 ms) with the
    /// standard guard, fewer with a shorter one.
    pub const fn frame_samples(self) -> usize {
        self.symbol_len() * self.symbols_per_frame()
    }

    /// Seconds in a transmission frame.
    pub fn frame_seconds(self) -> f64 {
        self.frame_samples() as f64 / f64::from(SAMPLE_RATE)
    }

    /// Carrier spacing 1/Tu, Hz.
    pub fn carrier_spacing(self) -> f64 {
        f64::from(SAMPLE_RATE) / self.fft_size() as f64
    }
}

impl fmt::Display for Mode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self.base {
            BaseMode::A => "A",
            BaseMode::B => "B",
            BaseMode::E => "E",
        })?;
        match self.guard.ratio() {
            Some((n, d)) => write!(f, " guard {n}/{d}"),
            None => Ok(()),
        }
    }
}

/// Spectrum occupancy: the FAC's 1-bit field. EasyDRF calls SO_0 "2.3 kHz" and SO_1
/// "2.5 kHz" (`FAC.cpp:404,429`).
///
/// `Four` is our own layout for SuperHAMDRM and SuperTEST only: the same carriers
/// and pilots, with more carriers above them up to 4 kHz above the DC carrier, and a
/// fourth frequency pilot (`tables::high_pilot`). The FAC says it with a bit of the
/// SuperHAMDRM extension byte (`fac::EXT_FOUR`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Bandwidth {
    Narrow,
    Wide,
    Four,
}

impl Bandwidth {
    /// The HamDRM bandwidths.
    pub const ALL: [Bandwidth; 2] = [Self::Narrow, Self::Wide];

    pub const fn index(self) -> usize {
        self as usize
    }

    pub const fn from_bit(b: bool) -> Self {
        if b { Self::Wide } else { Self::Narrow }
    }
}

impl fmt::Display for Bandwidth {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Narrow => "2.3 kHz",
            Self::Wide => "2.5 kHz",
            Self::Four => "4 kHz",
        })
    }
}

/// Mode + bandwidth: fixes the cell map.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Layout {
    pub mode: Mode,
    pub bandwidth: Bandwidth,
}

impl Layout {
    pub const fn new(mode: Mode, bandwidth: Bandwidth) -> Self {
        Self { mode, bandwidth }
    }

    pub fn all() -> impl Iterator<Item = Layout> {
        Mode::ALL
            .into_iter()
            .flat_map(|m| Bandwidth::ALL.into_iter().map(move |b| Layout::new(m, b)))
    }

    /// Carrier range (Kmin, Kmax) (EasyDRF `TableCarrier.h:87-95`). The 4 kHz row
    /// is ours: the last carrier is a scattered-pilot carrier at or below 4 kHz
    /// (3917, 3984 and 3975 Hz above the DC carrier).
    pub const fn carrier_range(self) -> (i32, i32) {
        const KMIN: [i32; 3] = [2, 1, 1];
        const KMAX: [[i32; 3]; 3] = [[54, 45, 29], [58, 51, 31], [94, 85, 53]];
        let m = self.mode.index();
        (KMIN[m], KMAX[self.bandwidth.index()][m])
    }

    pub const fn num_carriers(self) -> usize {
        let (a, b) = self.carrier_range();
        (b - a + 1) as usize
    }
}

impl fmt::Display for Layout {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "mode {} {}", self.mode, self.bandwidth)
    }
}

/// MSC constellation (FAC MSC-mode bit plus the 4-QAM extension bit).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Qam {
    Qam4,
    Qam16,
    Qam64,
}

impl Qam {
    pub const ALL: [Qam; 3] = [Self::Qam4, Self::Qam16, Self::Qam64];

    pub const fn mapping(self) -> Mapping {
        match self {
            Self::Qam4 => Mapping::Qam4,
            Self::Qam16 => Mapping::Qam16,
            Self::Qam64 => Mapping::Qam64Sm,
        }
    }
}

impl fmt::Display for Qam {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Qam4 => "4-QAM",
            Self::Qam16 => "16-QAM",
            Self::Qam64 => "64-QAM",
        })
    }
}

/// Cell interleaver depth (FAC bit 3): long = 5 frames (2 s), short = 1 frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Interleave {
    Long,
    Short,
}

impl Interleave {
    pub const fn depth(self) -> usize {
        match self {
            Self::Long => 5,
            Self::Short => 1,
        }
    }
}

/// Everything that fixes the MSC frame format.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MscConfig {
    pub layout: Layout,
    pub qam: Qam,
    /// Protection level 0 ("normal", lower rate) or 1 ("low"). Ignored for 4-QAM.
    pub protection: u8,
    pub interleave: Interleave,
}

impl MscConfig {
    /// EasyPal's usual picture setting: mode B, 2.5 kHz, 16-QAM, normal protection.
    pub const fn default_picture() -> Self {
        Self {
            layout: Layout::new(Mode::B, Bandwidth::Wide),
            qam: Qam::Qam16,
            protection: 0,
            interleave: Interleave::Short,
        }
    }
}

impl fmt::Display for MscConfig {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} {} prot {}", self.layout, self.qam, self.protection)?;
        if self.interleave == Interleave::Long {
            f.write_str(" long")?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_frame_is_400_ms() {
        for m in Mode::ALL {
            assert_eq!(
                m.symbol_len() * m.symbols_per_frame(),
                SAMPLES_PER_FRAME,
                "{m}"
            );
        }
    }

    #[test]
    fn guard_options() {
        // Mode B: 1/4 is the standard guard; 1/32 is 32 samples.
        assert_eq!(Mode::B.with_guard(Guard::Quarter), Some(Mode::B));
        let b32 = Mode::B.with_guard(Guard::ThirtySecond).unwrap();
        assert_eq!((b32.guard_len(), b32.frame_samples()), (32, 15_840));
        // 1152 / 32 = 36 samples is not on the timing grid.
        assert_eq!(Mode::A.with_guard(Guard::ThirtySecond), None);
        assert_eq!(Mode::all_guards().len(), 11);
        assert_eq!(b32.to_string(), "B guard 1/32");
    }

    #[test]
    fn frequency_pilots_are_at_the_same_audio_offsets() {
        // 375 Hz above DC in every mode (phy.md §2.1).
        for (m, k) in [(Mode::A, 9), (Mode::B, 8), (Mode::E, 5)] {
            assert!((m.carrier_spacing() * k as f64 - 375.0).abs() < 1e-9);
        }
    }
}
