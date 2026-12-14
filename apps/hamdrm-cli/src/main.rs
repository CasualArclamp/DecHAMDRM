//! `dechamdrm` — DecHAMDRM command line.
//!
//! `dechamdrm tx FILE… --out signal.wav [--mode B --bw wide --qam 16 --prot 0 --rs 0]`
//! writes a HamDRM transmission (48 kHz mono 16-bit WAV, carrier 0 at 350 Hz) that
//! EasyPal, EasyDRF and QSSTV can receive.
//!
//! `dechamdrm pack PAGE.html` makes a `.rnei` file (a radiogram page, its
//! pictures and the transmit settings); `dechamdrm tx FILE.rnei --out x.wav`
//! sends it as a carousel (`docs/RXSTATS.md`).

use anyhow::{Context, Result, bail};
use clap::{Parser, Subcommand};
use hamdrm_core::fac::{AudioCoding, EXT_NEURAL_VOICE, Service, ext_has};
use hamdrm_core::params::{Bandwidth, Interleave, Layout, Mode, MscConfig, Qam, SAMPLE_RATE};
use hamdrm_core::rx::diversity::{DiversityInput, DiversityReceiver};
use hamdrm_core::rx::{Receiver, ReceiverConfig, ReceiverEvent, Sideband};
use hamdrm_core::tx::{Transmitter, TxConfig};
use hamdrm_data::receive::{FileEvent, FileReceiver};
use hamdrm_data::send::{OutFile, SendConfig, frames};
use hamdrm_engine::rnei::{self, Bundle, StatsKeeper};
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
    /// Make a `.rnei` file: a radiogram page, the pictures it names and the
    /// transmit settings, in one file for the transmit side.
    Pack(PackArgs),
}

#[derive(clap::Args)]
struct PackArgs {
    /// The page, then more files to send after it.
    #[arg(required = true)]
    files: Vec<PathBuf>,
    /// The .rnei file to write (default: the page's name with .rnei).
    #[arg(long, short)]
    out: Option<PathBuf>,
    /// Do not add the pictures that the page names.
    #[arg(long)]
    no_scan: bool,
    /// Callsign.
    #[arg(long, default_value = "RNEI")]
    call: String,
    /// SuperHAMDRM mode 0 to 11, or "off" for HamDRM.
    #[arg(long = "super", default_value = "3")]
    super_mode: String,
    /// Robustness mode A, B or E.
    #[arg(long, default_value = "B")]
    mode: String,
    /// Bandwidth: 4k, wide (2.5 kHz) or narrow (2.3 kHz).
    #[arg(long, default_value = "4k")]
    bw: String,
    /// SuperHAMDRM guard interval: standard, 1/4, 1/8, 1/16 or 1/32.
    #[arg(long, default_value = "standard")]
    guard: String,
    /// SuperHAMDRM interleaver depth, groups.
    #[arg(long, default_value_t = 2)]
    depth: usize,
    /// SuperHAMDRM repair blocks in each pass, percent.
    #[arg(long, default_value_t = 20)]
    extra: u32,
    /// HamDRM: 4, 16 or 64-QAM.
    #[arg(long, default_value_t = 4)]
    qam: u32,
    /// HamDRM: protection 0 or 1.
    #[arg(long, default_value_t = 1)]
    prot: u8,
    /// HamDRM: short interleaver (the default is long).
    #[arg(long)]
    short: bool,
    /// HamDRM: Reed-Solomon level 0 to 4.
    #[arg(long, default_value_t = 4)]
    rs: u8,
    /// Passes of the carousel.
    #[arg(long, default_value_t = 2)]
    repeat: usize,
    /// Write the callsign on the waterfall first.
    #[arg(long)]
    wfid: bool,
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
    /// Receive with the whole engine of the window: SuperHAMDRM files too (one
    /// recording, not I/Q).
    #[arg(long)]
    engine: bool,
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
    /// Files to send, or one .rnei file (its settings are used; the modem
    /// options are then ignored).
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

/// A `.rnei` file into a WAV, through the engine (which has the SuperHAMDRM
/// transmitter and the carousel).
fn tx_bundle(path: &std::path::Path, a: &TxArgs) -> Result<()> {
    let bytes = std::fs::read(path).with_context(|| format!("reading {}", path.display()))?;
    let b = Bundle::read(&bytes).map_err(|e| anyhow::anyhow!("{}: {e}", path.display()))?;
    eprintln!("{}", b.summary());
    let engine = hamdrm_engine::Engine::start(hamdrm_engine::Options {
        input: hamdrm_engine::Input::None,
        output: Some(String::new()),
        ptt: hamdrm_engine::PttConfig::default(),
        out_dir: std::env::temp_dir(),
        rx: ReceiverConfig::default(),
        auto_bsr: false,
        mic: None,
        speaker: None,
        mic_gain: 1.0,
        hybrid_fetch: false,
    });
    let base = hamdrm_engine::TxSettings {
        dc_freq: a.modem.dc,
        rms: a.modem.level,
        ..Default::default()
    };
    let _ = std::fs::remove_file(&a.out);
    engine.send(hamdrm_engine::Command::ToFile(a.out.clone()));
    engine.send(hamdrm_engine::Command::SendBundle(Box::new(b), base));
    // The engine renders the whole carousel in one step, then logs the result.
    loop {
        std::thread::sleep(std::time::Duration::from_millis(100));
        let done = engine.with_view(|v| {
            v.log
                .iter()
                .find(|l| {
                    l.contains("written to") || l.contains(".rnei file:") || l.contains("too large")
                })
                .cloned()
        });
        if let Some(line) = done {
            eprintln!("{line}");
            if !line.contains("written to") {
                bail!("nothing written");
            }
            return Ok(());
        }
    }
}

fn pack(a: PackArgs) -> Result<()> {
    let page = &a.files[0];
    let (mut files, repaired) =
        rnei::read_page_and_pictures(page, !a.no_scan).map_err(anyhow::Error::msg)?;
    if repaired {
        eprintln!(
            "{}: saved from a browser; the copy in the .rnei file has its first value back",
            page.display()
        );
    }
    for p in &a.files[1..] {
        let data = std::fs::read(p).with_context(|| format!("reading {}", p.display()))?;
        let name = p
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
        if !files.iter().any(|f| f.0 == name) {
            files.push((name, data));
        }
    }
    let mut b = Bundle::rnei(files);
    b.call = a.call.clone();
    b.sup = match a.super_mode.as_str() {
        "off" => None,
        v => Some(v.parse().context("--super is 0 to 11 or off")?),
    };
    b.ofdm = match a.mode.to_ascii_uppercase().as_str() {
        "A" => Mode::A,
        "B" => Mode::B,
        "E" => Mode::E,
        m => bail!("unknown mode {m} (A, B or E)"),
    };
    b.bandwidth = rnei::parse_bandwidth(&a.bw).context("--bw is 4k, wide or narrow")?;
    b.guard = rnei::parse_guard(&a.guard).context("--guard is standard, 1/4, 1/8, 1/16 or 1/32")?;
    b.depth = a.depth;
    b.extra = a.extra;
    b.qam = match a.qam {
        4 => Qam::Qam4,
        16 => Qam::Qam16,
        64 => Qam::Qam64,
        q => bail!("unknown QAM {q} (4, 16 or 64)"),
    };
    b.protection = a.prot;
    b.interleave = if a.short {
        Interleave::Short
    } else {
        Interleave::Long
    };
    b.rs = a.rs;
    b.repeat = a.repeat.clamp(1, 16);
    b.wfid = a.wfid;
    b.check().map_err(anyhow::Error::msg)?;
    let out = a.out.clone().unwrap_or_else(|| page.with_extension("rnei"));
    std::fs::write(&out, b.write()).with_context(|| format!("writing {}", out.display()))?;
    eprintln!("{}", b.summary());
    let times = b.timeline();
    for (i, (name, data)) in b.files.iter().enumerate() {
        let stats = if hamdrm_data::rxstats::target(name).is_some() {
            ""
        } else {
            " (no statistics: the name does not start with RNEI, RCAR or SWRG)"
        };
        let secs = times.as_ref().map_or(String::new(), |(per, _)| {
            format!(", {:.1} s a pass", per[i])
        });
        eprintln!("  {name}: {} bytes{secs}{stats}", data.len());
    }
    match times {
        Some((_, total)) => eprintln!("{:.1} s on the air → {}", total, out.display()),
        None => eprintln!("→ {}", out.display()),
    }
    Ok(())
}

fn tx(a: TxArgs) -> Result<()> {
    if let [one] = &a.files[..]
        && std::fs::read(one)
            .map(|b| Bundle::is_bundle(&b))
            .unwrap_or(false)
    {
        return tx_bundle(one, &a);
    }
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
    hamdrm_engine::read_recording(path).map_err(anyhow::Error::msg)
}

/// One receiver, or several branches combined.
enum RxKind {
    One(Box<Receiver>),
    Diversity(Box<DiversityReceiver>),
}

/// One recording through the engine of the window (HamDRM and SuperHAMDRM),
/// as fast as it goes.
fn rx_engine(a: &RxArgs) -> Result<()> {
    if a.iq || a.input.len() != 1 {
        bail!("--engine takes one recording, not I/Q");
    }
    let engine = hamdrm_engine::Engine::start(hamdrm_engine::Options {
        input: hamdrm_engine::Input::File {
            path: a.input[0].clone(),
            speed: 0.0,
        },
        output: Some(String::new()),
        ptt: hamdrm_engine::PttConfig::default(),
        out_dir: a.out_dir.clone(),
        rx: ReceiverConfig::default(),
        auto_bsr: false,
        mic: None,
        speaker: None,
        mic_gain: 1.0,
        hybrid_fetch: false,
    });
    let mut shown = 0;
    let show = |shown: &mut usize| {
        engine.with_view(|v| {
            for l in v.log.iter().skip(*shown) {
                eprintln!("{l}");
            }
            *shown = v.log.len();
        })
    };
    while !engine.with_view(|v| v.eof) {
        std::thread::sleep(std::time::Duration::from_millis(200));
        show(&mut shown);
    }
    // The statistics are written once more after the end.
    std::thread::sleep(std::time::Duration::from_millis(300));
    show(&mut shown);
    let report = engine.with_view(|v| v.report.clone());
    if !report.is_empty() {
        eprintln!("report of the files with a name:");
        for r in report {
            eprintln!(
                "  {:<28} {:<12} {:>4} good {:>4} lost {:>3} made again, SNR {:>5.1} dB{}",
                r.name,
                if r.saved { "saved" } else { "not complete" },
                r.good,
                r.lost,
                r.rebuilt,
                r.snr_db,
                r.margin_db
                    .map_or(String::new(), |m| format!(", margin {m:+.1} dB"))
            );
        }
    }
    Ok(())
}

fn rx(a: RxArgs) -> Result<()> {
    if a.engine {
        return rx_engine(&a);
    }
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
    // Reception statistics for radiogram pages (RNEI, RCAR, SWRG): NAME.js.
    let mut stats = StatsKeeper::new(&a.out_dir);
    let mut heard = String::new();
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
                    if let Some(l) = label.as_ref().filter(|l| !l.is_empty()) {
                        heard.clone_from(l);
                    }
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
                    let status = match &rx {
                        RxKind::One(r) => r.status().clone(),
                        RxKind::Diversity(d) => d.status(),
                    };
                    let t = block as f64 * 0.1;
                    for fe in file_events {
                        match fe {
                            FileEvent::Progress {
                                tid,
                                name,
                                received,
                                total,
                            } => {
                                if let Some(n) = &name {
                                    stats.mot(&files, tid, n, &heard, &status, t);
                                }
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
                            FileEvent::File {
                                tid,
                                name,
                                data,
                                rs,
                            } => {
                                let path = a.out_dir.join(&name);
                                std::fs::write(&path, &data)?;
                                stats.book.saved(&rnei::mot_key(tid), &name, data.len());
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
        for e in stats.flush() {
            eprintln!("statistics file {e}");
        }
    }
    // The end of the recording ends every transfer.
    stats.book.ended_all();
    for e in stats.flush() {
        eprintln!("statistics file {e}");
    }
    let report = stats.book.report();
    if !report.is_empty() {
        eprintln!("report of the files with a name:");
        for line in report {
            eprintln!("  {line}");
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
        Cmd::Pack(a) => pack(a),
    }
}
