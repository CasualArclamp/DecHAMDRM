//! `dechamdrm` — DecHAMDRM command line.
//!
//! `dechamdrm tx FILE… --out signal.wav [--mode B --bw wide --qam 16 --prot 0 --rs 0]`
//! writes a HamDRM transmission (48 kHz mono 16-bit WAV, carrier 0 at 350 Hz) that
//! EasyPal, EasyDRF and QSSTV can receive.

use anyhow::{Context, Result, bail};
use clap::{Parser, Subcommand};
use hamdrm_core::fac::{AudioCoding, EXT_NEURAL_VOICE, Service, ext_has};
use hamdrm_core::params::{Bandwidth, Interleave, Layout, Mode, MscConfig, Qam, SAMPLE_RATE};
use hamdrm_core::rx::diversity::{DiversityInput, DiversityReceiver};
use hamdrm_core::rx::{Receiver, ReceiverConfig, ReceiverEvent, Sideband};
use hamdrm_core::tx::{Transmitter, TxConfig};
use hamdrm_data::receive::{FileEvent, FileReceiver};
use hamdrm_data::send::{OutFile, SendConfig, frames};
use hamdrm_voice::{SAMPLES_PER_FRAME, VoiceCodec};
use std::path::PathBuf;

#[derive(Parser)]
#[command(
    name = "dechamdrm",
    version,
    about = "HamDRM (EasyPal / EasyDRF / QSSTV) modem"
)]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Encode files into a HamDRM transmission WAV.
    Tx(TxArgs),
    /// Decode a recording (48 kHz WAV) and save the received files (and voice).
    Rx(RxArgs),
    /// Encode a speech WAV (48 kHz mono) into a digital-voice transmission WAV.
    Voice(VoiceArgs),
    /// Neural voice weights: `models download` or `models path`.
    Models { what: String },
}

#[derive(clap::Args)]
struct VoiceArgs {
    /// Speech (WAV, 48 kHz).
    input: PathBuf,
    #[arg(long, short)]
    out: PathBuf,
    /// Codec: neural (DecHAMDRM, Mimi) or lpc10 (EasyDRF compatible).
    #[arg(long, default_value = "neural")]
    codec: String,
    #[command(flatten)]
    modem: ModemArgs,
}

#[derive(clap::Args)]
struct RxArgs {
    /// Recording (WAV, any sample rate). Several recordings of one transmission
    /// (started within 3 s of each other) are combined: diversity reception.
    #[arg(required = true)]
    input: Vec<PathBuf>,
    /// The recordings are I/Q (stereo: I left, Q right) of an AM transmission with
    /// its carrier within 100 Hz of 0 Hz, as a KiwiSDR saves in IQ mode. The two
    /// sidebands are combined.
    #[arg(long)]
    iq: bool,
    /// With --iq: the sidebands to use: both, upper or lower.
    #[arg(long, default_value = "both")]
    sideband: String,
    /// Where to save received files.
    #[arg(long, default_value = "rx")]
    out_dir: PathBuf,
    /// Print every FAC and MSC frame.
    #[arg(long, short)]
    verbose: bool,
}

#[derive(clap::Args)]
struct ModemArgs {
    /// Robustness mode: A, B or E.
    #[arg(long, default_value = "B")]
    mode: String,
    /// Bandwidth: narrow (2.3 kHz) or wide (2.5 kHz).
    #[arg(long, default_value = "wide")]
    bw: String,
    /// MSC constellation: 4, 16 or 64.
    #[arg(long, default_value_t = 16)]
    qam: u32,
    /// Protection level 0 (normal) or 1 (low).
    #[arg(long, default_value_t = 0)]
    prot: u8,
    /// Long (2 s) cell interleaver.
    #[arg(long)]
    long: bool,
    /// Callsign / label (max 9 characters).
    #[arg(long, default_value = "NOCALL")]
    call: String,
    /// Audio frequency of carrier 0, Hz.
    #[arg(long, default_value_t = 350.0)]
    dc: f64,
    /// RMS output level (full scale 1.0).
    #[arg(long, default_value_t = 0.2)]
    level: f64,
}

#[derive(clap::Args)]
struct TxArgs {
    /// Files to send.
    #[arg(required = true)]
    files: Vec<PathBuf>,
    /// Output WAV.
    #[arg(long, short)]
    out: PathBuf,
    #[command(flatten)]
    modem: ModemArgs,
    /// EasyPal/QSSTV Reed–Solomon level 1..4 (0 = plain).
    #[arg(long, default_value_t = 0)]
    rs: u8,
    /// Lead-in body segments before the first file (EasyDRF sends 24 at startup, 14 later).
    #[arg(long, default_value_t = 24)]
    lead_in: usize,
    /// Silence before and after, seconds.
    #[arg(long, default_value_t = 0.5)]
    pad: f64,
}

fn parse_config(a: &ModemArgs) -> Result<MscConfig> {
    let mode = match a.mode.to_ascii_uppercase().as_str() {
        "A" => Mode::A,
        "B" => Mode::B,
        "E" => Mode::E,
        m => bail!("unknown mode {m} (A, B or E)"),
    };
    let bandwidth = match a.bw.to_ascii_lowercase().as_str() {
        "narrow" | "2.3" | "0" => Bandwidth::Narrow,
        "wide" | "2.5" | "1" => Bandwidth::Wide,
        b => bail!("unknown bandwidth {b} (narrow or wide)"),
    };
    let qam = match a.qam {
        4 => Qam::Qam4,
        16 => Qam::Qam16,
        64 => Qam::Qam64,
        q => bail!("unknown QAM {q} (4, 16 or 64)"),
    };
    if a.prot > 1 {
        bail!("protection level is 0 or 1");
    }
    if qam == Qam::Qam4 && a.prot == 0 {
        eprintln!(
            "note: 4-QAM with protection 0 is DecHAMDRM's own rate 1/2 (non-compliant); \
             use --prot 1 for the HamDRM standard 3/5 that EasyPal, EasyDRF and QSSTV receive"
        );
    }
    Ok(MscConfig {
        layout: Layout::new(mode, bandwidth),
        qam,
        protection: a.prot,
        interleave: if a.long {
            Interleave::Long
        } else {
            Interleave::Short
        },
    })
}

fn tx(a: TxArgs) -> Result<()> {
    let msc = parse_config(&a.modem)?;
    let mut cfg = TxConfig::new(msc, &a.modem.call);
    cfg.dc_freq = a.modem.dc;
    cfg.rms = a.modem.level;
    let mut tx = Transmitter::new(cfg);
    let mut files = Vec::new();
    for p in &a.files {
        let data = std::fs::read(p).with_context(|| format!("reading {}", p.display()))?;
        let name = p
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("file")
            .to_string();
        files.push(OutFile { name, data });
    }
    let send = SendConfig {
        packet_len: tx.packet_len(),
        packet_id: 0,
        rs_level: a.rs,
        lead_in: a.lead_in,
    };
    let frames = frames(&files, &send);
    // The long interleaver delays cells by up to 4 frames: flush with empty frames.
    let flush = msc.interleave.depth() - 1;
    let mut audio = Vec::new();
    let pad = (a.pad * f64::from(SAMPLE_RATE)) as usize;
    audio.resize(pad, 0.0f32);
    for f in &frames {
        tx.push_frame(f, &mut audio);
    }
    for _ in 0..flush {
        tx.push_frame(&[], &mut audio);
    }
    audio.resize(audio.len() + pad, 0.0);

    let spec = hound::WavSpec {
        channels: 1,
        sample_rate: SAMPLE_RATE,
        bits_per_sample: 16,
        sample_format: hound::SampleFormat::Int,
    };
    let mut w = hound::WavWriter::create(&a.out, spec)?;
    for s in &audio {
        w.write_sample((s.clamp(-1.0, 1.0) * 32767.0) as i16)?;
    }
    w.finalize()?;
    eprintln!(
        "{msc}: {} frames ({:.1} s), {} bytes/frame, packet {} → {}",
        frames.len(),
        audio.len() as f64 / f64::from(SAMPLE_RATE),
        tx.frame_bytes(),
        tx.packet_len(),
        a.out.display()
    );
    Ok(())
}

/// A recording as interleaved samples at 48 kHz, and its channel count.
fn read_recording(path: &std::path::Path) -> Result<(Vec<f32>, usize)> {
    let mut r =
        hound::WavReader::open(path).with_context(|| format!("opening {}", path.display()))?;
    let spec = r.spec();
    let ch = usize::from(spec.channels).max(1);
    let samples: Vec<f32> = match spec.sample_format {
        hound::SampleFormat::Float => r.samples::<f32>().collect::<Result<_, _>>()?,
        hound::SampleFormat::Int => {
            let scale = 1.0 / (1u64 << (spec.bits_per_sample - 1)) as f32;
            r.samples::<i32>()
                .map(|s| s.map(|v| v as f32 * scale))
                .collect::<Result<_, _>>()?
        }
    };
    if spec.sample_rate == SAMPLE_RATE {
        return Ok((samples, ch));
    }
    // To 48 kHz with DecDRM's polyphase resampler, channel by channel.
    use decdrm_core::Cplx;
    let frames = samples.len() / ch;
    let ratio = f64::from(SAMPLE_RATE) / f64::from(spec.sample_rate);
    let mut chans: Vec<Vec<Cplx>> = Vec::new();
    for c in 0..ch {
        let x: Vec<Cplx> = (0..frames)
            .map(|i| Cplx::new(f64::from(samples[i * ch + c]), 0.0))
            .collect();
        let mut res = decdrm_core::dsp::resampler::FracResampler::new();
        let mut y = Vec::new();
        res.process(&x, ratio, &mut y);
        chans.push(y);
    }
    let n = chans.iter().map(|c| c.len()).min().unwrap_or(0);
    let mut out = Vec::with_capacity(n * ch);
    for i in 0..n {
        for c in &chans {
            out.push(c[i].re as f32);
        }
    }
    Ok((out, ch))
}

/// One receiver, or several branches combined.
enum RxKind {
    One(Box<Receiver>),
    Diversity(Box<DiversityReceiver>),
}

fn rx(a: RxArgs) -> Result<()> {
    let mut recordings = Vec::new();
    for path in &a.input {
        let (samples, ch) = read_recording(path)?;
        if a.iq && ch != 2 {
            bail!("{}: --iq needs a stereo recording", path.display());
        }
        recordings.push((samples, ch));
    }
    let iq_input = match a.sideband.as_str() {
        "both" => DiversityInput::Iq,
        "upper" => DiversityInput::IqSideband(Sideband::Upper),
        "lower" => DiversityInput::IqSideband(Sideband::Lower),
        other => bail!("--sideband {other}: use both, upper or lower"),
    };
    let mut rx = if a.iq || recordings.len() > 1 {
        let inputs: Vec<DiversityInput> = recordings
            .iter()
            .map(|&(_, channels)| {
                if a.iq {
                    iq_input
                } else {
                    DiversityInput::Audio { channels }
                }
            })
            .collect();
        RxKind::Diversity(Box::new(DiversityReceiver::new(
            &inputs,
            &ReceiverConfig::default(),
        )))
    } else {
        RxKind::One(Box::new(Receiver::new(ReceiverConfig {
            channels: recordings[0].1,
            ..Default::default()
        })))
    };
    let mut files = FileReceiver::new();
    std::fs::create_dir_all(&a.out_dir)?;
    let mut saved = 0;
    let (mut packets_ok, mut msc_frames) = (0u64, 0u64);
    let mut service: Option<(Service, u8)> = None;
    let mut vcodec: Option<Box<dyn VoiceCodec>> = None;
    let mut voice_warned = false;
    let mut voice_out: Vec<f32> = Vec::new();
    let (mut vgood, mut vbad) = (0, 0);
    // The recordings in step, 0.1 s of each in turn, then what the combiner holds.
    let blocks = recordings
        .iter()
        .map(|(s, ch)| s.len().div_ceil(4800 * ch))
        .max()
        .unwrap_or(0);
    let mut events = Vec::new();
    for block in 0..=blocks {
        events.clear();
        match &mut rx {
            RxKind::One(r) => {
                let (s, ch) = &recordings[0];
                let from = (block * 4800 * ch).min(s.len());
                let to = (from + 4800 * ch).min(s.len());
                events.extend(r.push(&s[from..to]));
            }
            RxKind::Diversity(d) => {
                for (i, (s, ch)) in recordings.iter().enumerate() {
                    let from = (block * 4800 * ch).min(s.len());
                    let to = (from + 4800 * ch).min(s.len());
                    if to > from {
                        events.extend(d.push(i, &s[from..to]));
                    }
                }
                if block == blocks {
                    events.extend(d.flush());
                }
            }
        }
        for ev in events.drain(..) {
            match ev {
                ReceiverEvent::SignalFound { dc_hz } => eprintln!("signal: DC at {dc_hz:.1} Hz"),
                ReceiverEvent::ModeDetected(m) => eprintln!("mode {m}"),
                ReceiverEvent::Configured(c) => eprintln!("MSC: {c}"),
                ReceiverEvent::Fac { fac, label } => {
                    service = Some((fac.service, fac.ext));
                    if a.verbose {
                        eprintln!(
                            "FAC frame {} {:?} label {:?}",
                            fac.frame, fac.service, label
                        );
                    }
                }
                ReceiverEvent::Restarted => eprintln!("sync lost, restarting"),
                ReceiverEvent::Msc(f) => {
                    msc_frames += 1;
                    if a.verbose {
                        eprintln!("MSC {} bytes, FAC ok {}", f.bytes.len(), f.fac_ok);
                    }
                    if let Some((Service::Audio { coding, .. }, ext)) = service {
                        if vcodec.is_none() {
                            vcodec = match (coding, ext) {
                                (AudioCoding::Lpc, _) => {
                                    Some(Box::new(hamdrm_voice::easydrf::EasyDrfLpc::new()))
                                }
                                (AudioCoding::Celp, e) if ext_has(e, EXT_NEURAL_VOICE) => {
                                    Some(neural()?)
                                }
                                _ => {
                                    if !voice_warned {
                                        voice_warned = true;
                                        eprintln!("voice: {coding:?} coding is not supported");
                                    }
                                    None
                                }
                            };
                            if let Some(c) = &vcodec {
                                eprintln!("voice: {}", c.name());
                            }
                        }
                        if let Some(c) = &mut vcodec {
                            let bits: Vec<u8> = f
                                .bytes
                                .iter()
                                .flat_map(|b| (0..8).rev().map(move |i| (b >> i) & 1))
                                .collect();
                            match c.decode(&bits) {
                                Some(p) => {
                                    vgood += 1;
                                    voice_out.extend(p);
                                }
                                None => {
                                    vbad += 1;
                                    voice_out.extend(std::iter::repeat_n(0.0, SAMPLES_PER_FRAME));
                                }
                            }
                        }
                        continue;
                    }
                    let before = files.crc_errors();
                    let file_events = files.push(Some(&f.bytes));
                    if files.crc_errors() == before {
                        packets_ok += 1;
                    } else if a.verbose {
                        eprintln!("  packet {msc_frames}: CRC failed");
                    }
                    for fe in file_events {
                        match fe {
                            FileEvent::Progress {
                                name,
                                received,
                                total,
                                ..
                            } => {
                                if a.verbose {
                                    eprintln!(
                                        "  {}: {received}/{}",
                                        name.as_deref().unwrap_or("?"),
                                        total.map_or("?".into(), |t| t.to_string())
                                    );
                                }
                            }
                            FileEvent::File { name, data, .. }
                                if hamdrm_data::hybrid::is_hybrid_name(&name) =>
                            {
                                // Not saved: the pointer holds the sender's FTP login.
                                match hamdrm_data::hybrid::HybridLink::decode(&data) {
                                    Some(l) => eprintln!(
                                        "hybrid pointer {name}: the picture is on FTP server {} (the window can fetch it)",
                                        l.host
                                    ),
                                    None => eprintln!("hybrid pointer {name}: cannot be read"),
                                }
                            }
                            FileEvent::File { name, data, rs, .. } => {
                                let path = a.out_dir.join(&name);
                                std::fs::write(&path, &data)?;
                                saved += 1;
                                eprintln!(
                                    "received {} ({} bytes{})",
                                    path.display(),
                                    data.len(),
                                    rs.map(|r| format!(", {r}")).unwrap_or_default()
                                );
                            }
                            FileEvent::Bsr(req) => eprintln!(
                                "BSR for transport id {}: {} segments missing",
                                req.tid,
                                req.missing.len()
                            ),
                        }
                    }
                }
                _ => {}
            }
        }
    }
    if !voice_out.is_empty() {
        let path = a.out_dir.join("voice.wav");
        write_wav(&path, &voice_out)?;
        eprintln!(
            "voice: {vgood} good frames, {vbad} bad → {}",
            path.display()
        );
    }
    match &rx {
        RxKind::One(r) => {
            let st = r.status();
            eprintln!(
                "done: {saved} file(s); FAC {}/{} ok, MSC {} ok, packets {packets_ok}/{msc_frames} ok, label {:?}, SNR {:?} dB, MER {:?} dB, WMER {:?} dB",
                st.fac_ok,
                st.fac_ok + st.fac_bad,
                st.msc_ok,
                st.label,
                st.snr_db.map(|v| (v * 10.0).round() / 10.0),
                st.mer_db.map(|v| (v * 10.0).round() / 10.0),
                st.wmer_db.map(|v| (v * 10.0).round() / 10.0)
            );
        }
        RxKind::Diversity(d) => {
            let st = d.stats();
            eprintln!(
                "done: {saved} file(s); combined FAC {}/{} ok ({} only by combining), packets {packets_ok}/{msc_frames} ok",
                st.fac_ok,
                st.fac_ok + st.fac_bad,
                st.fac_rescued,
            );
            for (b, r) in d.branches().iter().enumerate() {
                let side = match r.config().iq {
                    Some(Sideband::Upper) => "upper sideband",
                    Some(Sideband::Lower) => "lower sideband",
                    None => "audio",
                };
                eprintln!(
                    "  branch {b} ({}, {side}): FAC {}/{} ok, {} frames used",
                    a.input[d.branch_inputs()[b]].display(),
                    r.status().fac_ok,
                    r.status().fac_ok + r.status().fac_bad,
                    st.branch_frames[b],
                );
            }
            let by: Vec<String> = st
                .frames_by_branches
                .iter()
                .enumerate()
                .map(|(k, n)| format!("{n} from {k}"))
                .collect();
            eprintln!("  frames by number of branches: {}", by.join(", "));
            for (i, o) in st.offsets_s.iter().enumerate().skip(1) {
                match o {
                    Some(o) => eprintln!("  input {i} is {:+.3} s from input 0", o),
                    None => eprintln!("  input {i} was not paired with input 0"),
                }
            }
        }
    }
    Ok(())
}

fn write_wav(path: &std::path::Path, audio: &[f32]) -> Result<()> {
    let spec = hound::WavSpec {
        channels: 1,
        sample_rate: SAMPLE_RATE,
        bits_per_sample: 16,
        sample_format: hound::SampleFormat::Int,
    };
    let mut w = hound::WavWriter::create(path, spec)?;
    for s in audio {
        w.write_sample((s.clamp(-1.0, 1.0) * 32767.0) as i16)?;
    }
    w.finalize()?;
    Ok(())
}

fn neural() -> Result<Box<dyn VoiceCodec>> {
    let w = hamdrm_neural::find_weights()
        .context("neural voice weights missing: run `dechamdrm models download`")?;
    Ok(Box::new(
        hamdrm_neural::MimiVoice::load(&w).map_err(anyhow::Error::msg)?,
    ))
}

fn voice(a: VoiceArgs) -> Result<()> {
    let msc = parse_config(&a.modem)?;
    let mut cfg = TxConfig::new(msc, &a.modem.call);
    cfg.dc_freq = a.modem.dc;
    cfg.rms = a.modem.level;
    let mut codec: Box<dyn VoiceCodec> = match a.codec.as_str() {
        "lpc10" | "lpc" => {
            cfg.service = Service::Audio {
                coding: AudioCoding::Lpc,
                text: false,
            };
            Box::new(hamdrm_voice::easydrf::EasyDrfLpc::new())
        }
        "neural" => {
            cfg.service = Service::Audio {
                coding: AudioCoding::Celp,
                text: false,
            };
            cfg.ext = EXT_NEURAL_VOICE;
            neural()?
        }
        c => bail!("unknown codec {c} (neural or lpc10)"),
    };
    let mut tx = Transmitter::new(cfg);
    let speech = hamdrm_engine::read_wav(&a.input).map_err(anyhow::Error::msg)?;
    let bits = tx.frame_bytes() * 8;
    let mut audio = vec![0.0f32; 24_000];
    // Two frames of silence first: receivers need them to lock.
    let lead = vec![0.0f32; 2 * SAMPLES_PER_FRAME];
    let all: Vec<f32> = lead.iter().chain(speech.iter()).copied().collect();
    let mut n = 0;
    for chunk in all.chunks(SAMPLES_PER_FRAME) {
        let mut c = chunk.to_vec();
        c.resize(SAMPLES_PER_FRAME, 0.0);
        let b = codec.encode(&c, bits);
        let bytes: Vec<u8> = b
            .chunks(8)
            .map(|c| c.iter().fold(0u8, |a, &v| (a << 1) | (v & 1)))
            .collect();
        tx.push_frame(&bytes[..bits / 8], &mut audio);
        n += 1;
    }
    for _ in 0..msc.interleave.depth() + 1 {
        let b = codec.encode(&vec![0.0; SAMPLES_PER_FRAME], bits);
        let bytes: Vec<u8> = b
            .chunks(8)
            .map(|c| c.iter().fold(0u8, |a, &v| (a << 1) | (v & 1)))
            .collect();
        tx.push_frame(&bytes[..bits / 8], &mut audio);
    }
    audio.resize(audio.len() + 24_000, 0.0);
    write_wav(&a.out, &audio)?;
    eprintln!(
        "{msc}: {n} voice frames ({}), {bits} bits/frame → {}",
        codec.name(),
        a.out.display()
    );
    Ok(())
}

fn models(what: &str) -> Result<()> {
    match what {
        "download" => {
            let p = hamdrm_engine::download_neural_weights().map_err(anyhow::Error::msg)?;
            println!("{}", p.display());
        }
        _ => match hamdrm_neural::find_weights() {
            Some(p) => println!("{}", p.display()),
            None => println!("not found; looked in {:?}", hamdrm_neural::weight_dirs()),
        },
    }
    Ok(())
}

fn main() -> Result<()> {
    match Cli::parse().cmd {
        Cmd::Tx(a) => tx(a),
        Cmd::Rx(a) => rx(a),
        Cmd::Voice(a) => voice(a),
        Cmd::Models { what } => models(&what),
    }
}
