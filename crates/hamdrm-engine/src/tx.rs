//! Transmissions: audio generated a block at a time so long files need no big buffer.

use decdsss_audio::InputStream;
use hamdrm_core::fac::Service;
use hamdrm_core::params::{
    Bandwidth, DEFAULT_DC_FREQ, Guard, Layout, Mode, MscConfig, SAMPLE_RATE,
};
use hamdrm_core::tx::{SuperTransmitter, Transmitter, TxConfig};
use hamdrm_core::wftext;
use hamdrm_data::bsr::{BSR_NAME, BsrRequest, repair_copies};
use hamdrm_data::mot::{MotEncoder, MotObject, segment_size};
use hamdrm_data::packet::PacketEncoder;
use hamdrm_data::send::{OutFile, SendConfig, frames, object_for};
use hamdrm_voice::{SAMPLES_PER_FRAME, VoiceCodec};
use std::collections::VecDeque;
use std::f64::consts::PI;

/// How to transmit.
#[derive(Debug, Clone)]
pub struct TxSettings {
    pub msc: MscConfig,
    pub call: String,
    /// EasyPal/QSSTV RS level 0..=4.
    pub rs: u8,
    pub lead_in: usize,
    pub dc_freq: f64,
    /// RMS level, full scale 1.
    pub rms: f64,
}

impl Default for TxSettings {
    fn default() -> Self {
        Self {
            msc: MscConfig::default_picture(),
            call: "NOCALL".into(),
            rs: 0,
            lead_in: 24,
            dc_freq: DEFAULT_DC_FREQ,
            rms: 0.2,
        }
    }
}

/// The choices of a SuperHAMDRM transmission. The numerology (A, B, E), the
/// bandwidth, the callsign and the level come from [`TxSettings`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SuperSettings {
    /// Index in `hamdrm_super::LADDER`.
    pub mode: usize,
    pub guard: Guard,
    /// Repair blocks sent with a file, in percent of the file.
    pub extra_pct: u32,
    /// Peak reduction (`hamdrm_core::tx::super_clip`).
    pub clip: bool,
    /// Interleaver over this number of groups (one of `hamdrm_super::DEPTHS`).
    pub depth: usize,
    /// SuperTEST: the message on the middle frequency pilot
    /// (`hamdrm_core::testcarrier`).
    pub test: bool,
}

impl Default for SuperSettings {
    fn default() -> Self {
        Self {
            mode: 3,
            guard: Guard::Standard,
            extra_pct: 20,
            clip: true,
            depth: 2,
            test: false,
        }
    }
}

impl SuperSettings {
    /// The OFDM layout: the numerology of `s` with this guard interval (the standard
    /// one where the numerology does not have it).
    pub fn layout(&self, s: &TxSettings) -> Layout {
        let m = s.msc.layout.mode;
        Layout::new(
            m.with_guard(self.guard)
                .unwrap_or(m.with_guard(Guard::Standard).unwrap_or(m)),
            s.msc.layout.bandwidth,
        )
    }

    /// Payload bytes of one block, and blocks in a group.
    pub fn block(&self, s: &TxSettings) -> Option<(usize, usize)> {
        let n_mux = hamdrm_core::cellmap::CellMap::new(self.layout(s)).msc_cells_per_frame;
        let l = hamdrm_super::GroupLayout::new(self.mode, n_mux)?;
        Some((l.modcod.payload_bytes(), l.blocks))
    }

    /// Seconds of one group.
    pub fn group_seconds(&self, s: &TxSettings) -> Option<f64> {
        let layout = self.layout(s);
        let n_mux = hamdrm_core::cellmap::CellMap::new(layout).msc_cells_per_frame;
        let l = hamdrm_super::GroupLayout::new(self.mode, n_mux)?;
        Some(l.frames as f64 * layout.mode.frame_seconds())
    }

    /// Groups for `blocks` blocks: a lead-in group first (the receiver locks in it;
    /// it carries blocks too, which a receiver that is already locked gets).
    pub fn groups_for(&self, s: &TxSettings, blocks: usize) -> usize {
        let per = self.block(s).map_or(1, |b| b.1);
        blocks.div_ceil(per) + 1
    }
}

/// Where the blocks of a SuperHAMDRM transmission come from: the argument is the
/// size of the block in bytes (it changes with the mode).
pub(crate) type BlockSource = Box<dyn FnMut(usize) -> Vec<u8> + Send>;

const SILENCE: usize = 9600; // 200 ms before and after

enum Kind {
    Frames {
        tx: Box<Transmitter>,
        frames: Vec<Vec<u8>>,
        next: usize,
        flush: usize,
    },
    Audio(Vec<f32>),
    /// SuperHAMDRM groups: for each source, the groups still to send.
    Super {
        /// The tune and the frames without data at the start went out.
        started: bool,
        tx: Box<SuperTransmitter>,
        queue: VecDeque<(BlockSource, usize)>,
        tail_sent: bool,
        /// A mode to change to before the next group.
        new_mode: Option<usize>,
        /// A guard interval to change to after the next group.
        new_guard: Option<hamdrm_core::params::Guard>,
    },
    Tune {
        phase: [f64; 3],
        freqs: [f64; 3],
        rms: f64,
    },
    /// The TUNE of SuperTEST: the three pilots with the message.
    TestTune(Box<hamdrm_core::testcarrier::TuneSignal>),
    /// Live voice: 400 ms of microphone audio per MSC frame.
    Voice {
        tx: Box<Transmitter>,
        codec: Box<dyn VoiceCodec>,
        mic: Box<InputStream>,
        /// Interleaver flush frames still to send after the operator let go.
        stopping: Option<usize>,
        primed: bool,
        gain: f32,
    },
}

pub(crate) struct TxJob {
    kind: Kind,
    buf: Vec<f32>,
    pos: usize,
    produced: usize,
    total: usize,
    tail: usize,
    label: String,
    /// The band-pass filter of the OFDM signals.
    filter: Option<hamdrm_core::tx::BandFilter>,
}

impl TxJob {
    fn new(kind: Kind, total: usize) -> Self {
        Self {
            kind,
            buf: vec![0.0; SILENCE],
            pos: 0,
            produced: 0,
            total: total + 2 * SILENCE,
            tail: SILENCE,
            label: String::new(),
            filter: None,
        }
    }

    /// Take the sidebands outside the carriers of `layout` away
    /// (`hamdrm_core::tx::BandFilter`).
    fn with_filter(mut self, layout: Layout, dc_freq: f64) -> Self {
        self.filter = Some(hamdrm_core::tx::BandFilter::new(layout, dc_freq));
        self
    }

    pub fn with_label(mut self, l: String) -> Self {
        self.label = l;
        self
    }

    pub fn label(&self) -> &str {
        &self.label
    }

    fn transmitter(s: &TxSettings) -> Transmitter {
        let mut c = TxConfig::new(s.msc, &s.call);
        c.dc_freq = s.dc_freq;
        c.rms = s.rms;
        Transmitter::new(c)
    }

    fn of_frames(s: &TxSettings, tx: Transmitter, frames: Vec<Vec<u8>>) -> Self {
        let flush = s.msc.interleave.depth() - 1;
        let total = (frames.len() + flush) * hamdrm_core::params::SAMPLES_PER_FRAME;
        Self::new(
            Kind::Frames {
                tx: Box::new(tx),
                frames,
                next: 0,
                flush,
            },
            total,
        )
        .with_filter(s.msc.layout, s.dc_freq)
    }

    pub fn files(files: &[(String, Vec<u8>)], s: &TxSettings) -> Self {
        let tx = Self::transmitter(s);
        let out: Vec<OutFile> = files
            .iter()
            .map(|(n, d)| OutFile {
                name: n.clone(),
                data: d.clone(),
            })
            .collect();
        let cfg = SendConfig {
            packet_len: tx.packet_len(),
            packet_id: 0,
            rs_level: s.rs,
            lead_in: s.lead_in,
        };
        let f = frames(&out, &cfg);
        Self::of_frames(s, tx, f)
    }

    /// A carousel of HamDRM files: all files, `passes` times. Each pass sends the
    /// same MOT objects (the transport id comes from the name), so a receiver adds
    /// the segments of a later pass to those it has. Only the first pass has the
    /// lead-in.
    pub fn file_passes(files: &[(String, Vec<u8>)], s: &TxSettings, passes: usize) -> Self {
        let tx = Self::transmitter(s);
        let out: Vec<OutFile> = files
            .iter()
            .map(|(n, d)| OutFile {
                name: n.clone(),
                data: d.clone(),
            })
            .collect();
        let mut all = Vec::new();
        for pass in 0..passes.max(1) {
            let cfg = SendConfig {
                packet_len: tx.packet_len(),
                packet_id: 0,
                rs_level: s.rs,
                lead_in: if pass == 0 { s.lead_in } else { 0 },
            };
            all.extend(frames(&out, &cfg));
        }
        Self::of_frames(s, tx, all)
    }

    /// The job with `audio` (a waterfall text) before its own sound, after the
    /// silence at the start.
    pub fn with_prefix(mut self, audio: Vec<f32>) -> Self {
        // A short pause between the text and the signal.
        let gap = SILENCE / 2;
        self.total += audio.len() + gap;
        self.buf.extend(audio);
        self.buf.resize(self.buf.len() + gap, 0.0);
        self
    }

    /// A BSR is sent twice, plain (EasyDRF `Dialog.cpp:2504-2512`).
    pub fn bsr(req: &BsrRequest, s: &TxSettings) -> Self {
        let tx = Self::transmitter(s);
        let f = OutFile {
            name: BSR_NAME.into(),
            data: req.encode(true),
        };
        let cfg = SendConfig {
            packet_len: tx.packet_len(),
            packet_id: 0,
            rs_level: 0,
            lead_in: 0,
        };
        let mut fr = frames(std::slice::from_ref(&f), &cfg);
        fr.extend(frames(&[f], &cfg));
        Self::of_frames(s, tx, fr)
    }

    /// The requested segments of a file we sent, with EasyDRF's extra copies for
    /// short lists (`bsr.cpp:280-294`).
    pub fn repair(name: &str, data: &[u8], req: &BsrRequest, s: &TxSettings) -> Self {
        let tx = Self::transmitter(s);
        let obj: MotObject = object_for(
            &OutFile {
                name: name.into(),
                data: data.to_vec(),
            },
            s.rs,
        );
        let mut mot = MotEncoder::new(segment_size(tx.packet_len()));
        let mut pk = PacketEncoder::new(tx.packet_len(), 0);
        let mut fr = Vec::new();
        for _ in 0..repair_copies(1, req.missing.len()) {
            for g in mot.object(&obj, &req.missing) {
                fr.extend(pk.encode(&g));
            }
        }
        Self::of_frames(s, tx, fr)
    }

    /// SuperHAMDRM: for each block source, a number of groups. `None` for a mode
    /// that this layout cannot carry.
    pub fn super_groups(
        sources: Vec<(BlockSource, usize)>,
        s: &TxSettings,
        sup: &SuperSettings,
    ) -> Option<Self> {
        let layout = sup.layout(s);
        let mut tx =
            SuperTransmitter::with_depth(layout, sup.mode, &s.call, s.dc_freq, s.rms, sup.depth)?;
        if !sup.clip {
            tx.transmitter().set_clip(None);
        }
        tx.set_test(sup.test);
        // The interleaver ends a transmission with depth − 1 groups.
        let groups = sources.iter().map(|q| q.1).sum::<usize>() + sup.depth - 1;
        let group = tx.layout().frames * layout.mode.frame_samples();
        let total = tx.start_samples() + groups * group + layout.mode.frame_samples();
        Some(
            Self::new(
                Kind::Super {
                    started: false,
                    tx: Box::new(tx),
                    queue: sources.into_iter().filter(|q| q.1 > 0).collect(),
                    tail_sent: false,
                    new_mode: None,
                    new_guard: None,
                },
                total,
            )
            // The carriers are the same with each guard interval.
            .with_filter(layout, s.dc_freq),
        )
    }

    /// SuperHAMDRM: change to this mode at the next group limit. `false` if this
    /// is not a SuperHAMDRM transmission.
    pub fn set_super_mode(&mut self, mode: usize) -> bool {
        match &mut self.kind {
            Kind::Super { new_mode, .. } if mode < hamdrm_super::LADDER.len() => {
                *new_mode = Some(mode);
                true
            }
            _ => false,
        }
    }

    /// SuperHAMDRM: change to this guard interval after the next group. `false`
    /// if this is not a SuperHAMDRM transmission.
    pub fn set_super_guard(&mut self, guard: hamdrm_core::params::Guard) -> bool {
        match &mut self.kind {
            Kind::Super { new_guard, .. } => {
                *new_guard = Some(guard);
                true
            }
            _ => false,
        }
    }

    pub fn waterfall(text: &str, s: &TxSettings) -> Self {
        let a = wftext::render(text, s.dc_freq, s.rms);
        let n = a.len();
        Self::new(Kind::Audio(a), n)
    }

    /// EasyDRF's TUNE: three carriers of mode B at k = 8, 24, 32 (`OFDM.cpp:49-55`).
    pub fn tune(s: &TxSettings) -> Self {
        let sp = Layout::new(Mode::B, Bandwidth::Wide).mode.carrier_spacing();
        let freqs = [8.0, 24.0, 32.0].map(|k| s.dc_freq + k * sp);
        Self::new(
            Kind::Tune {
                phase: [0.0; 3],
                freqs,
                rms: s.rms,
            },
            usize::MAX / 4,
        )
    }

    /// The TUNE of SuperTEST: the three frequency pilots, with the SuperTEST
    /// message on the first and the last one.
    pub fn test_tune(s: &TxSettings, sup: &SuperSettings) -> Self {
        let depth = hamdrm_super::DEPTHS
            .iter()
            .position(|&d| d == sup.depth)
            .unwrap_or(0) as u8;
        let signal = hamdrm_core::testcarrier::TuneSignal::new(
            sup.layout(s),
            sup.mode as u8,
            depth,
            &s.call,
            s.dc_freq,
            s.rms,
        );
        Self::new(Kind::TestTune(Box::new(signal)), usize::MAX / 4)
    }

    /// Live voice from `mic`, coded with `codec`; FAC service and extension byte as
    /// the codec needs.
    pub fn voice(
        s: &TxSettings,
        codec: Box<dyn VoiceCodec>,
        mic: InputStream,
        service: Service,
        ext: u8,
        gain: f32,
    ) -> Self {
        let mut tx = Self::transmitter(s);
        tx.set_service(service, ext);
        Self::new(
            Kind::Voice {
                tx: Box::new(tx),
                codec,
                mic: Box::new(mic),
                stopping: None,
                primed: false,
                gain,
            },
            usize::MAX / 4,
        )
        .with_filter(s.msc.layout, s.dc_freq)
    }

    pub fn is_voice(&self) -> bool {
        matches!(self.kind, Kind::Voice { .. })
    }

    /// Let go of the voice key: the interleaver is flushed, then the job ends.
    pub fn stop_voice(&mut self) {
        if let Kind::Voice { stopping, tx, .. } = &mut self.kind
            && stopping.is_none()
        {
            *stopping = Some(tx.config().msc.interleave.depth());
        }
    }

    pub fn is_tune(&self) -> bool {
        matches!(self.kind, Kind::Tune { .. } | Kind::TestTune(_))
    }

    pub fn total_s(&self) -> f64 {
        if self.is_tune() || self.is_voice() {
            0.0
        } else {
            self.total as f64 / f64::from(SAMPLE_RATE)
        }
    }

    pub fn done_s(&self) -> f64 {
        self.produced as f64 / f64::from(SAMPLE_RATE)
    }

    pub fn finished(&self) -> bool {
        self.pos >= self.buf.len() && self.tail == 0 && self.source_done()
    }

    fn source_done(&self) -> bool {
        match &self.kind {
            Kind::Frames {
                frames,
                next,
                flush,
                ..
            } => *next >= frames.len() + flush,
            Kind::Audio(a) => a.is_empty(),
            Kind::Super {
                queue, tail_sent, ..
            } => queue.is_empty() && *tail_sent,
            Kind::Tune { .. } | Kind::TestTune(_) => false,
            Kind::Voice { stopping, .. } => *stopping == Some(0),
        }
    }

    fn refill(&mut self) {
        self.buf.clear();
        self.pos = 0;
        match &mut self.kind {
            Kind::Frames {
                tx,
                frames,
                next,
                flush,
            } => {
                if *next < frames.len() {
                    tx.push_frame(&frames[*next], &mut self.buf);
                    *next += 1;
                } else if *next < frames.len() + *flush {
                    tx.push_frame(&[], &mut self.buf);
                    *next += 1;
                }
            }
            Kind::Audio(a) => {
                self.buf = std::mem::take(a);
            }
            Kind::Super {
                tx,
                queue,
                tail_sent,
                new_mode,
                new_guard,
                started,
            } => {
                // A short tune and frames without data: a receiver has its
                // lock when the first group starts.
                if !*started {
                    *started = true;
                    tx.push_start(&mut self.buf);
                }
                if let Some(mode) = new_mode.take().filter(|_| !queue.is_empty()) {
                    let old = tx.group_bytes();
                    if tx.set_mode(mode, &mut self.buf) {
                        // The groups still to send carry the same bytes.
                        let new = tx.group_bytes();
                        for q in queue.iter_mut() {
                            q.1 = (q.1 * old).div_ceil(new);
                        }
                    }
                }
                // The guard changes after the group that goes out now.
                if let Some(guard) = new_guard.take().filter(|_| !queue.is_empty())
                    && let Some(mode) = tx.ofdm_mode().with_guard(guard)
                {
                    tx.set_guard(mode);
                }
                if let Some((source, left)) = queue.front_mut() {
                    let block = tx.layout().modcod.payload_bytes();
                    let mut payload = Vec::with_capacity(tx.group_bytes());
                    while payload.len() < tx.group_bytes() {
                        payload.extend(source(block));
                    }
                    tx.push_group(&payload, &mut self.buf);
                    *left -= 1;
                    if *left == 0 {
                        queue.pop_front();
                    }
                } else if !*tail_sent {
                    tx.push_tail(&mut self.buf);
                    *tail_sent = true;
                }
                // The time that is left, with the mode and the guard of now.
                let frame = tx.ofdm_mode().frame_samples();
                let rest = if *tail_sent {
                    0
                } else {
                    let groups = queue.iter().map(|q| q.1).sum::<usize>() + tx.depth() - 1;
                    groups * tx.layout().frames * frame + frame
                };
                self.total = self.produced + self.buf.len() + rest + SILENCE;
            }
            Kind::Voice {
                tx,
                codec,
                mic,
                stopping,
                primed,
                gain,
            } => {
                let bits = tx.frame_bytes() * 8;
                let pcm = if !*primed {
                    // One frame of silence first, so the sound card always has a frame
                    // queued while the next 400 ms of speech is captured.
                    *primed = true;
                    Some(vec![0.0f32; SAMPLES_PER_FRAME])
                } else if let Some(left) = stopping {
                    if *left > 0 {
                        *left -= 1;
                        Some(vec![0.0f32; SAMPLES_PER_FRAME])
                    } else {
                        None
                    }
                } else if mic.available_frames() >= SAMPLES_PER_FRAME {
                    let mut x = mic.read(SAMPLES_PER_FRAME);
                    x.iter_mut()
                        .for_each(|v| *v = (*v * *gain).clamp(-1.0, 1.0));
                    Some(x)
                } else {
                    None
                };
                if let Some(pcm) = pcm {
                    let b = codec.encode(&pcm, bits);
                    let bytes: Vec<u8> = b
                        .chunks(8)
                        .map(|c| c.iter().fold(0u8, |a, &v| (a << 1) | (v & 1)))
                        .collect();
                    tx.push_frame(&bytes[..bits / 8], &mut self.buf);
                }
            }
            Kind::TestTune(signal) => {
                for _ in 0..4 {
                    signal.push_symbol(&mut self.buf);
                }
            }
            Kind::Tune { phase, freqs, rms } => {
                let g = *rms * (2.0f64 / 3.0).sqrt();
                for _ in 0..4800 {
                    let mut v = 0.0;
                    for (p, f) in phase.iter_mut().zip(freqs.iter()) {
                        v += p.sin();
                        *p = (*p + 2.0 * PI * f / f64::from(SAMPLE_RATE)) % (2.0 * PI);
                    }
                    self.buf.push((v * g) as f32);
                }
            }
        }
        if self.buf.is_empty() && self.tail > 0 && self.source_done() {
            self.buf = vec![0.0; self.tail];
            self.tail = 0;
        }
        // The silence at the end also goes through: it brings the last samples
        // out of the filter.
        if let Some(f) = self.filter.as_mut() {
            f.process(&mut self.buf);
        }
    }

    /// Up to `max` samples.
    pub fn next_block(&mut self, max: usize) -> Vec<f32> {
        let mut out = Vec::with_capacity(max);
        while out.len() < max {
            if self.pos >= self.buf.len() {
                if self.finished() {
                    break;
                }
                self.refill();
                if self.buf.is_empty() {
                    break;
                }
            }
            let n = (max - out.len()).min(self.buf.len() - self.pos);
            out.extend_from_slice(&self.buf[self.pos..self.pos + n]);
            self.pos += n;
            self.produced += n;
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn file_job_produces_frames_and_silence() {
        let s = TxSettings::default();
        let mut j = TxJob::files(&[("a.bin".into(), vec![1u8; 500])], &s);
        let total = j.total;
        let mut n = 0;
        while !j.finished() {
            let b = j.next_block(4800);
            assert!(!b.is_empty());
            n += b.len();
        }
        assert_eq!(n, total);
    }

    /// A file through a SuperHAMDRM job and the receiver, with a guard of 1/8. With
    /// `SUPER_WAV` set, the audio also goes to that WAV with white noise (`SUPER_SNR`,
    /// dB in 2.5 kHz, default 6), for an unattended run of the window; `SUPER_FILE`
    /// names the file to send.
    /// The band-pass filter: the sidebands below and above the carriers go down,
    /// the level in the band stays.
    #[test]
    fn band_filter_takes_the_sidebands_away() {
        use hamdrm_core::tx::BandFilter;
        let s = TxSettings::default();
        let layout = s.msc.layout;
        let mut tx = TxJob::transmitter(&s);
        let mut audio = Vec::new();
        for _ in 0..12 {
            tx.push_frame(&[0x5A; 40], &mut audio);
        }
        let mut filtered = audio.clone();
        let mut f = BandFilter::new(layout, s.dc_freq);
        f.process(&mut filtered);
        // The mean power near a frequency, dB (Hann window, 4096 samples).
        let level = |x: &[f32], hz: f64| -> f64 {
            let mut sum = 0.0;
            let mut n = 0;
            for seg in x[9600..].chunks(4096).filter(|s| s.len() == 4096) {
                let (mut re, mut im) = (0.0, 0.0);
                for (i, &v) in seg.iter().enumerate() {
                    let w = 0.5 - 0.5 * (2.0 * PI * i as f64 / 4096.0).cos();
                    let p = 2.0 * PI * hz * i as f64 / 48_000.0;
                    re += f64::from(v) * w * p.cos();
                    im += f64::from(v) * w * p.sin();
                }
                sum += re * re + im * im;
                n += 1;
            }
            10.0 * (sum / f64::from(n)).log10()
        };
        let (kmin, kmax) = layout.carrier_range();
        let df = layout.mode.carrier_spacing();
        let (low, high) = (
            s.dc_freq + f64::from(kmin) * df,
            s.dc_freq + f64::from(kmax) * df,
        );
        for (name, hz) in [
            ("in band", 1000.5),
            ("first carrier", low + 0.5),
            ("last carrier", high + 0.5),
            ("120 Hz below", low - 120.0),
            ("120 Hz above", high + 120.0),
            ("600 Hz above", high + 600.0),
            ("1500 Hz above", high + 1500.0),
        ] {
            let (a, b) = (level(&audio, hz), level(&filtered, hz));
            let reference = level(&audio, 1000.5);
            eprintln!(
                "{name:14} {hz:7.1} Hz: {:6.1} dB before, {:6.1} dB after",
                a - reference,
                b - reference
            );
            if name.contains("carrier") || name == "in band" {
                assert!((a - b).abs() < 0.5, "{name}");
            } else {
                assert!(b - reference < -55.0, "{name}");
            }
        }
    }

    #[test]
    fn super_job_carries_a_file() {
        use hamdrm_core::rx::ReceiverConfig;
        use hamdrm_core::rx::superrx::{SuperEvent, SuperReceiver};
        use hamdrm_data::superfile::{FileEvent, FileReceiver, FileSender, SuperFile};

        let s = TxSettings::default();
        let sup = SuperSettings {
            mode: 6,
            guard: Guard::Eighth,
            extra_pct: 25,
            clip: true,
            depth: 2,
            test: true,
        };
        assert_eq!(sup.layout(&s).mode.guard(), Guard::Eighth);
        let (block, per) = sup.block(&s).unwrap();
        assert_eq!((block, per), (879, 2));
        let file = match std::env::var_os("SUPER_FILE") {
            Some(p) => SuperFile {
                name: std::path::Path::new(&p)
                    .file_name()
                    .unwrap()
                    .to_string_lossy()
                    .into_owned(),
                data: std::fs::read(&p).unwrap(),
            },
            None => SuperFile {
                name: "a.bin".into(),
                // Bytes that do not compress: the file must last for the
                // changes below.
                data: {
                    let mut x = 0x2545_F491u32;
                    (0..9000)
                        .map(|_| {
                            x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                            (x >> 24) as u8
                        })
                        .collect()
                },
            },
        };
        let mut sender = FileSender::new(&file, 7).unwrap();
        let k = sender.symbols();
        let groups = sup.groups_for(&s, (k + k.div_ceil(4)).div_ceil(sender.per_block(block)));
        let sources: Vec<(BlockSource, usize)> =
            vec![(Box::new(move |b| sender.next_block(b)), groups)];
        let mut j = TxJob::super_groups(sources, &s, &sup).unwrap();
        let mut audio = Vec::new();
        // The mode changes two times in the file: to a faster mode, then to a
        // BPSK mode (its groups have another length).
        let changes = [(400_000, 9), (1_000_000, 0)];
        // And the guard interval changes two times.
        let guards = [(200_000, Guard::Quarter), (1_600_000, Guard::Sixteenth)];
        while !j.finished() {
            for (at, mode) in changes {
                if (audio.len()..audio.len() + 4800).contains(&at) {
                    assert!(j.set_super_mode(mode));
                }
            }
            for (at, guard) in guards {
                if (audio.len()..audio.len() + 4800).contains(&at) {
                    assert!(j.set_super_guard(guard));
                }
            }
            let b = j.next_block(4800);
            assert!(!b.is_empty());
            audio.extend(b);
        }
        assert_eq!(audio.len(), j.total);
        audio.extend(std::iter::repeat_n(0.0, 96_000));

        if let Some(path) = std::env::var_os("SUPER_WAV") {
            let snr: f64 = std::env::var("SUPER_SNR")
                .ok()
                .and_then(|v| v.parse().ok())
                .unwrap_or(6.0);
            let power = f64::from(s.rms as f32).powi(2);
            let sd = (power / 10f64.powf(snr / 10.0) * 24_000.0 / 2500.0).sqrt();
            let mut x = 0x2545_F491_4F6C_DD1Du64;
            let mut uniform = || {
                x ^= x << 13;
                x ^= x >> 7;
                x ^= x << 17;
                (x >> 11) as f64 / (1u64 << 53) as f64
            };
            let spec = hound::WavSpec {
                channels: 1,
                sample_rate: SAMPLE_RATE,
                bits_per_sample: 16,
                sample_format: hound::SampleFormat::Int,
            };
            let mut w = hound::WavWriter::create(path, spec).unwrap();
            for v in std::iter::repeat_n(0.0, 48_000).chain(audio.iter().copied()) {
                // Gaussian noise from 12 uniform values.
                let g: f64 = (0..12).map(|_| uniform()).sum::<f64>() - 6.0;
                let y = f64::from(v) + g * sd;
                w.write_sample((y * 32767.0).clamp(-32767.0, 32767.0) as i16)
                    .unwrap();
            }
            w.finalize().unwrap();
        }

        let mut rx = SuperReceiver::new(&ReceiverConfig::default());
        let mut files = FileReceiver::new();
        let mut got = None;
        let mut modes = Vec::new();
        for chunk in audio.chunks(4800) {
            for ev in rx.push(chunk) {
                let SuperEvent::Group(g) = ev else { continue };
                if modes.last() != Some(&g.mode) {
                    modes.push(g.mode);
                }
                for b in &g.blocks {
                    if let Some(FileEvent::Done(f)) = files.push(b.as_deref()) {
                        got = Some(f);
                    }
                }
            }
        }
        assert_eq!(rx.receiver().mode().guard(), Guard::Sixteenth);
        assert_eq!(got, Some(file));
        assert_eq!(modes, [6, 9, 0]);
    }
}
