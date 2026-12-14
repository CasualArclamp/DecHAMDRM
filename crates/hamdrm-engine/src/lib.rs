//! DecHAMDRM engine: one worker thread that owns the sound card (or a WAV file), the
//! HamDRM receiver, the file receiver and the transmit queue, and keys the rig.
//!
//! The UI sends [`Command`]s and reads a [`View`] snapshot. HamDRM is half duplex:
//! while transmitting the receiver is paused and restarted afterwards.

mod ftp;
pub mod rnei;
mod tx;
mod waterfall;

pub use decdsss_rig::{
    Config as PttConfig, Method as PttMethod, Model as RigModel, Status as PttStatus,
};
pub use hamdrm_core::params::{Bandwidth, Guard, Interleave, Layout, Mode, MscConfig, Qam};
pub use hamdrm_core::rx::{ChainVisuals, PdsAxis, ReceiverConfig, RxState, RxStatus};
pub use hamdrm_data::bsr::BsrRequest;
pub use hamdrm_super::{DEPTHS, LADDER, THRESHOLD_DB};

/// The SNR (in 2.5 kHz) from which ladder mode `mode` works with this
/// bandwidth, dB. [`THRESHOLD_DB`] is for 2.5 kHz. A signal with more carriers
/// has more power at the same level of each carrier, so its SNR is higher by
/// the ratio of the numbers of carriers (4 kHz: 2.2 dB in mode B).
pub fn threshold_db(mode: usize, layout: Layout) -> f64 {
    let wide = Layout::new(layout.mode, Bandwidth::Wide).num_carriers() as f64;
    THRESHOLD_DB[mode.min(THRESHOLD_DB.len() - 1)]
        + 10.0 * (layout.num_carriers() as f64 / wide).log10()
}
pub use hamdrm_data::rxstats::{Kind as StatsKind, ReportRow};
pub use tx::{SuperSettings, TxSettings};

use decdsss_audio::{InputOptions, InputStream, OutputOptions, OutputStream};
use decdsss_rig::Ptt;
pub use hamdrm_core::Cplx;
use hamdrm_core::fac::{AudioCoding, EXT_NEURAL_VOICE, Service, ext_has, super_mode};
use hamdrm_core::rx::diversity::{DiversityInput, DiversityReceiver};
use hamdrm_core::rx::superrx::{SuperEvent, SuperReceiver};
use hamdrm_core::rx::{Receiver, ReceiverEvent, Sideband};
use hamdrm_data::bsr::BSR_NAME;
use hamdrm_data::hybrid::{self, HybridLink};
use hamdrm_data::receive::{FileEvent, FileReceiver};
use hamdrm_data::rsfile;
use hamdrm_data::superfile::{self, Block, FileSender, SuperFile};
use hamdrm_voice::VoiceCodec;
use std::collections::{HashMap, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver as ChanRx, Sender, channel};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime};
use tx::TxJob;
use waterfall::Waterfall;

/// Working sample rate.
pub const RATE: u32 = 48_000;
/// Waterfall rows kept for the UI.
pub const WATERFALL_ROWS: usize = 600;
const LOG_LINES: usize = 300;

/// Where the receiver's audio comes from.
#[derive(Debug, Clone)]
pub enum Input {
    /// A sound card input (`None` = system default).
    Sound(Option<String>),
    /// A WAV file, played at `speed` × real time (0 = as fast as possible).
    File { path: PathBuf, speed: f64 },
    /// I/Q recordings (stereo WAV: I left, Q right) of one AM broadcast with a
    /// HamDRM signal in its audio: the sidebands of all of them are combined
    /// (`hamdrm_core::rx::diversity`).
    Iq { paths: Vec<PathBuf>, speed: f64 },
    /// A stereo sound card input with live I/Q (I left, Q right) of an AM broadcast,
    /// as a receiver with an I/Q audio output gives. The two sidebands are combined.
    IqSound(Option<String>),
    /// No input (transmit only).
    None,
}

/// Engine settings.
#[derive(Debug, Clone)]
pub struct Options {
    pub input: Input,
    /// Sound card output for transmitting (`None` = system default; `Some("")` = no
    /// output: transmissions are only drawn on the waterfall).
    pub output: Option<String>,
    pub ptt: PttConfig,
    /// Received files are saved here.
    pub out_dir: PathBuf,
    pub rx: ReceiverConfig,
    /// Send repairs for BSRs about our own files without asking.
    pub auto_bsr: bool,
    /// Microphone for voice transmissions (`None` = system default input).
    pub mic: Option<String>,
    /// Loudspeaker for received voice (`None` = system default; `Some("")` = none).
    pub speaker: Option<String>,
    /// Microphone gain (linear).
    pub mic_gain: f32,
    /// Fetch hybrid pictures from the sender's FTP server without asking.
    pub hybrid_fetch: bool,
}

/// Which voice codec to transmit with.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum VoiceKind {
    /// EasyDRF's LPC-10 (EasyDRF can receive it).
    Lpc10,
    /// DecHAMDRM neural voice (Mimi): better sound, only DecHAMDRM receives it.
    Neural,
}

/// Received digital voice.
#[derive(Debug, Clone, Default)]
pub struct VoiceView {
    pub codec: String,
    pub good: u64,
    pub bad: u64,
    pub active: bool,
}

/// What the UI can ask for.
#[derive(Debug, Clone)]
pub enum Command {
    /// Fetch hybrid pictures without asking (on / off).
    SetHybridFetch(bool),
    /// Fetch the hybrid picture with this on-air name now.
    FetchHybrid(String),
    SendFiles(Vec<PathBuf>, TxSettings),
    /// Send files in a SuperHAMDRM mode, with the fountain code.
    SendSuperFiles(Vec<PathBuf>, TxSettings, SuperSettings),
    /// Send the files of a `.rnei` file as a carousel, with its settings. The level
    /// and the audio frequency come from the `TxSettings`.
    SendBundle(Box<rnei::Bundle>, TxSettings),
    /// Send this number of new blocks of the last SuperHAMDRM file.
    SendSuperMore(usize, TxSettings, SuperSettings),
    /// Ask the sender of the SuperHAMDRM file in reception for more blocks, in the
    /// mode and with the guard interval of that file.
    SendSuperRequest(TxSettings),
    /// Ask the sender of object `tid` for its missing segments.
    SendBsr(u16, TxSettings),
    /// Answer a BSR about one of our files.
    SendRepair(BsrRequest, TxSettings),
    /// Waterfall text (callsign or a short message).
    SendWaterfall(String, TxSettings),
    /// With `SuperSettings` that have `test` set: the SuperTEST message is on
    /// the first and the last carrier.
    Tune(bool, TxSettings, Option<SuperSettings>),
    /// The next transmission that a command starts goes into this WAV file (48 kHz,
    /// mono, 16 bit) and not to the sound output. Nothing is keyed.
    ToFile(PathBuf),
    /// The level of the transmit sound, dB (0 or less). It applies at once, also
    /// to a transmission in progress.
    TxLevel(f64),
    /// SuperHAMDRM: the transmission in progress changes to this guard interval
    /// after the next group. The FAC announces the change, so a receiver follows
    /// without a new search.
    SuperGuard(Guard),
    /// Drop the lock of the receivers and search for a signal again (for a lock on
    /// a wrong frequency or a wrong mode). A file in reception stays.
    ResetRx,
    /// SuperHAMDRM: the transmission in progress changes to this mode at the next
    /// group limit.
    SuperMode(usize),
    StopTx,
    /// Change the input (restarts the receiver).
    SetInput(Input),
    /// The play speed of I/Q recordings, × real time (0 = as fast as possible).
    /// The position in the recordings stays.
    SetIqSpeed(f64),
    SetPtt(PttConfig),
    SetOutput(Option<String>),
    /// Voice transmission on (start) or off (flush and stop).
    Voice(bool, TxSettings, VoiceKind),
    SetAudioDevices {
        mic: Option<String>,
        speaker: Option<String>,
        mic_gain: f32,
    },
    Quit,
}

/// A body object being received.
#[derive(Debug, Clone)]
pub struct ObjectView {
    pub tid: u16,
    pub name: Option<String>,
    pub received: usize,
    pub total: Option<usize>,
    /// Per body segment: received or not.
    pub segments: Vec<bool>,
    pub done: bool,
    pub updated: Instant,
    /// The file from its start up to the first missing segment, for showing a
    /// picture while it arrives. `None` for Reed-Solomon coded or packed files:
    /// their bytes are interleaved and mean nothing until the code is decoded.
    pub partial: Option<Arc<Vec<u8>>>,
}

/// A received file.
#[derive(Debug, Clone)]
pub struct RxFile {
    pub path: PathBuf,
    pub name: String,
    pub from: Option<String>,
    pub when: SystemTime,
    pub rs: Option<String>,
    pub bytes: usize,
}

/// A hybrid pointer that arrived: the picture itself is on an FTP server.
#[derive(Debug, Clone)]
pub struct HybridSeen {
    /// On-air name = name of the file on the server.
    pub name: String,
    pub host: String,
    pub from: Option<String>,
    pub state: HybridState,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum HybridState {
    /// Waiting for the user (automatic fetching is off).
    Waiting,
    Fetching,
    Done,
    Failed(String),
}

/// Largest hybrid picture accepted.
const HYBRID_MAX_BYTES: usize = 8 << 20;

/// A BSR that arrived, and whether it is about one of our files.
#[derive(Debug, Clone)]
pub struct BsrSeen {
    pub request: BsrRequest,
    pub from: Option<String>,
    /// Name of our file it refers to.
    pub ours: Option<String>,
}

/// How many of the newest blocks [`SuperView::blocks`] keeps.
pub const SUPER_BLOCKS_SHOWN: usize = 240;

/// The SuperHAMDRM receiver, for the display.
#[derive(Debug, Clone)]
pub struct SuperView {
    /// The mode of the last group (index in [`LADDER`]).
    pub mode: usize,
    /// The interleaver depth of the signal, groups.
    pub depth: usize,
    /// The OFDM mode (numerology and guard interval) of the signal.
    pub ofdm: Mode,
    /// SNR of the cells of the last group, from its header, dB.
    pub snr_db: f64,
    /// When the last group came.
    pub last: Instant,
    /// The newest blocks: good or lost.
    pub blocks: VecDeque<bool>,
    /// LDPC iterations of the blocks of the last group.
    pub iterations: Vec<usize>,
    /// The file in reception: independent blocks so far, and blocks necessary.
    pub file: Option<(usize, usize)>,
    /// Good and lost blocks since that file started.
    pub file_blocks: (usize, usize),
}

/// The last SuperHAMDRM file we sent, for a repeat.
#[derive(Debug, Clone)]
pub struct SuperSentView {
    pub name: String,
    /// Blocks necessary for the file, and blocks sent so far.
    pub symbols: usize,
    pub sent: usize,
    /// The newest request that a receiver sent for this file: blocks.
    pub requested: Option<usize>,
}

/// Transmit progress.
#[derive(Debug, Clone)]
pub struct TxView {
    pub what: String,
    pub done_s: f64,
    pub total_s: f64,
}

/// Snapshot for the UI.
#[derive(Debug, Clone, Default)]
pub struct View {
    pub status: RxStatus,
    /// Constellations, channel estimate, impulse response, per-carrier SNR.
    pub chain: ChainVisuals,
    pub spectrum_db: Vec<f64>,
    pub spectrum_bin_hz: f64,
    pub signal_band_hz: Option<(f64, f64)>,
    pub dc_hz: Option<f64>,
    /// Newest waterfall rows last; dB, bin `i` at `i · waterfall_bin_hz`.
    pub waterfall: VecDeque<Vec<f32>>,
    pub waterfall_bin_hz: f64,
    /// Rows added since the engine started (the UI scrolls by the difference).
    pub waterfall_count: u64,
    pub input_db: f64,
    pub objects: Vec<ObjectView>,
    pub files: Vec<RxFile>,
    pub bsrs: Vec<BsrSeen>,
    pub hybrids: Vec<HybridSeen>,
    pub log: VecDeque<String>,
    pub tx: Option<TxView>,
    pub ptt: Option<PttStatus>,
    pub input_name: String,
    pub output_name: String,
    pub input_error: Option<String>,
    /// Station heard most recently (FAC label).
    pub heard: Option<String>,
    pub crc_errors: u64,
    /// Cell error rate before FEC (0..1), smoothed over a few MSC frames: the cells
    /// the Viterbi decoders had to correct, judged against the re-encoded result.
    pub msc_cer: Option<f64>,
    /// File input finished.
    pub eof: bool,
    /// The branches of a diversity input (`Input::Iq`).
    pub diversity: Option<DiversityView>,
    pub voice: Option<VoiceView>,
    /// Neural voice weights present.
    pub neural_ready: bool,
    /// The SuperHAMDRM receiver, once it gave a group.
    pub superrx: Option<SuperView>,
    pub super_sent: Option<SuperSentView>,
    /// How well each file with a name was received, oldest first: the report
    /// of a broadcast (`rnei::StatsKeeper`).
    pub report: Vec<ReportRow>,
}

/// One branch of a diversity input.
#[derive(Debug, Clone)]
pub struct BranchView {
    /// "DRM1 upper": the recording and the sideband.
    pub name: String,
    pub state: RxState,
    /// SNR of the branch in the last combined frame (mean |H|²/σ²), dB; `None`:
    /// the branch gave no cells for it.
    pub snr_db: Option<f64>,
    /// Its share of the combining weight in that frame, 0..1.
    pub share: f64,
    /// Frames the branch gave, and how many with its own FAC good.
    pub frames: u64,
    pub fac_ok: u64,
}

/// A diversity input for the display.
#[derive(Debug, Clone, Default)]
pub struct DiversityView {
    pub branches: Vec<BranchView>,
    /// Frames decoded from two or more branches, from one, and frames no branch gave.
    pub combined: u64,
    pub single: u64,
    pub lost: u64,
    /// FACs that only the combination decoded.
    pub fac_rescued: u64,
    /// The recordings of the input.
    pub paths: Vec<PathBuf>,
    /// Play speed, × real time (0 = as fast as possible).
    pub speed: f64,
    /// The input is a sound card, not recordings.
    pub live: bool,
}

/// Handle to the worker thread.
pub struct Engine {
    tx: Sender<Command>,
    view: Arc<Mutex<View>>,
    handle: Option<JoinHandle<()>>,
}

impl Engine {
    pub fn start(opts: Options) -> Self {
        let (tx, rx) = channel();
        let view = Arc::new(Mutex::new(View {
            waterfall_bin_hz: waterfall::BIN_HZ,
            ..Default::default()
        }));
        let v = view.clone();
        let handle = std::thread::Builder::new()
            .name("hamdrm-engine".into())
            .spawn(move || Worker::new(opts, v, rx).run())
            .expect("spawn engine thread");
        Self {
            tx,
            view,
            handle: Some(handle),
        }
    }

    pub fn send(&self, c: Command) {
        let _ = self.tx.send(c);
    }

    /// Run `f` on the current view.
    pub fn with_view<R>(&self, f: impl FnOnce(&View) -> R) -> R {
        f(&self.view.lock().unwrap_or_else(|e| e.into_inner()))
    }
}

impl Drop for Engine {
    fn drop(&mut self) {
        let _ = self.tx.send(Command::Quit);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

enum Source {
    Sound(InputStream),
    File {
        samples: Vec<f32>,
        pos: usize,
        speed: f64,
        started: Instant,
    },
    /// Interleaved I/Q at 48 kHz per recording; `pos` counts frames.
    Iq {
        recs: Vec<Vec<f32>>,
        pos: usize,
        speed: f64,
        started: Instant,
    },
    /// Live I/Q from a stereo device.
    IqSound(InputStream),
    None,
}

/// A file we sent recently (for BSR repairs).
struct Sent {
    name: String,
    data: Vec<u8>,
    tid: u16,
}

/// Name and outcome of a hybrid fetch.
type HybridResult = (String, Result<Vec<u8>, String>);

struct Worker {
    opts: Options,
    view: Arc<Mutex<View>>,
    cmds: ChanRx<Command>,
    source: Source,
    output: Option<OutputStream>,
    ptt: Arc<Ptt>,
    rx: Receiver,
    /// The SuperHAMDRM receiver, on the same audio as `rx`.
    sup: SuperReceiver,
    sup_files: superfile::FileReceiver,
    sup_view: Option<SuperView>,
    /// The last SuperHAMDRM file we sent.
    sup_sent: Option<(Arc<Mutex<FileSender>>, SuperSentView)>,
    /// When the last request for it came (one request is in many blocks).
    sup_request_at: Option<Instant>,
    /// The SuperHAMDRM view comes from a FAC or a SuperTEST message only: no
    /// group decoded yet.
    sup_early: bool,
    /// The mode that the last FAC or SuperTEST message named.
    sup_named: Option<usize>,
    sup_id: u8,
    /// The last "signal at" line of the log: frequency and time.
    last_signal: Option<(f64, Instant)>,
    /// The next transmission goes into this WAV file.
    to_file: Option<PathBuf>,
    /// Factor for the transmit sound ([`Command::TxLevel`]).
    tx_gain: f32,
    /// Transmit waterfall rows that wait for their sound, with the time to show.
    tx_rows: VecDeque<(Instant, Vec<f32>)>,
    /// When the first samples of this transmission went to the output.
    tx_clock: Option<Instant>,
    /// Samples of this transmission written to the output.
    tx_written: usize,
    /// The combined receiver of an I/Q input (then `rx` idles).
    div: Option<DiversityReceiver>,
    div_names: Vec<String>,
    files: FileReceiver,
    /// Leading bytes of the objects in reception, by transport id, with the number
    /// of segments they were built from.
    partials: HashMap<u16, (usize, Arc<Vec<u8>>)>,
    wf: Waterfall,
    job: Option<TxJob>,
    keyed: bool,
    sent: VecDeque<Sent>,
    log: VecDeque<String>,
    new_rows: Vec<Vec<f32>>,
    heard: Option<String>,
    rx_files: Vec<RxFile>,
    /// Hybrid pointers seen, with where to fetch them (kept out of the view: the
    /// link holds the sender's password).
    hybrids: Vec<(HybridSeen, HybridLink)>,
    hybrid_done: (Sender<HybridResult>, ChanRx<HybridResult>),
    bsrs: Vec<BsrSeen>,
    input_db: f64,
    last_settings: TxSettings,
    /// Service and FAC extension byte of the newest good FAC.
    service: Option<(Service, u8)>,
    rx_voice: Option<(VoiceKey, Box<dyn VoiceCodec>)>,
    voice_view: Option<VoiceView>,
    speaker: Option<OutputStream>,
    neural_failed: bool,
    unsupported_voice_logged: bool,
    msc_cer: Option<f64>,
    /// Reception statistics for radiogram pages, and the report.
    stats: rnei::StatsKeeper,
    /// Seconds of audio received so far (the time of the statistics).
    audio_s: f64,
    /// `audio_s` of the newest frame or group with data; the statistics say
    /// that the station stopped 20 s after it.
    last_data_s: Option<f64>,
    quit: bool,
}

impl Worker {
    fn new(opts: Options, view: Arc<Mutex<View>>, cmds: ChanRx<Command>) -> Self {
        let ptt = Arc::new(Ptt::open(opts.ptt.clone()));
        let mut w = Self {
            rx: Receiver::new(opts.rx.clone()),
            sup: SuperReceiver::new(&opts.rx),
            sup_files: superfile::FileReceiver::new(),
            sup_view: None,
            sup_sent: None,
            sup_request_at: None,
            sup_early: false,
            sup_named: None,
            // A start value that differs from run to run.
            sup_id: SystemTime::now()
                .duration_since(SystemTime::UNIX_EPOCH)
                .map_or(0, |d| d.subsec_millis() as u8),
            last_signal: None,
            to_file: None,
            tx_gain: 1.0,
            tx_rows: VecDeque::new(),
            tx_clock: None,
            tx_written: 0,
            div: None,
            div_names: Vec::new(),
            files: FileReceiver::new(),
            partials: HashMap::new(),
            wf: Waterfall::new(),
            source: Source::None,
            output: None,
            ptt,
            job: None,
            keyed: false,
            sent: VecDeque::new(),
            log: VecDeque::new(),
            new_rows: Vec::new(),
            heard: None,
            rx_files: Vec::new(),
            hybrids: Vec::new(),
            hybrid_done: channel(),
            bsrs: Vec::new(),
            input_db: -120.0,
            last_settings: TxSettings::default(),
            service: None,
            rx_voice: None,
            voice_view: None,
            speaker: None,
            neural_failed: false,
            unsupported_voice_logged: false,
            msc_cer: None,
            stats: rnei::StatsKeeper::new(&opts.out_dir),
            audio_s: 0.0,
            last_data_s: None,
            quit: false,
            opts,
            view,
            cmds,
        };
        let input = w.opts.input.clone();
        w.open_input(input);
        w
    }

    fn log(&mut self, s: impl Into<String>) {
        let t = chrono_hms();
        self.log.push_back(format!("{t} {}", s.into()));
        while self.log.len() > LOG_LINES {
            self.log.pop_front();
        }
    }

    fn open_input(&mut self, input: Input) {
        self.source = Source::None;
        self.div = None;
        self.div_names.clear();
        let mut err = None;
        match &input {
            Input::Sound(dev) => {
                let o = InputOptions {
                    device: dev.clone(),
                    sample_rate: Some(RATE),
                    channels: Some(1),
                    ..Default::default()
                };
                match InputStream::open(&o) {
                    Ok(s) if s.format().sample_rate == RATE => {
                        let n = s.device_name().to_string();
                        self.log(format!("input: {n}"));
                        self.set_names(Some(n), None);
                        self.source = Source::Sound(s);
                    }
                    Ok(s) => {
                        err = Some(format!(
                            "{} runs at {} Hz; 48 kHz needed",
                            s.device_name(),
                            s.format().sample_rate
                        ))
                    }
                    Err(e) => err = Some(format!("input: {e}")),
                }
            }
            Input::IqSound(dev) => {
                let o = InputOptions {
                    device: dev.clone(),
                    sample_rate: Some(RATE),
                    channels: Some(2),
                    ..Default::default()
                };
                match InputStream::open(&o) {
                    Ok(s) if s.format().sample_rate == RATE && s.format().channels == 2 => {
                        let n = s.device_name().to_string();
                        self.log(format!("input: I/Q {n}"));
                        self.set_names(Some(format!("I/Q {n}")), None);
                        self.div =
                            Some(DiversityReceiver::new(&[DiversityInput::Iq], &self.opts.rx));
                        self.div_names = vec!["Upper sideband".into(), "Lower sideband".into()];
                        self.source = Source::IqSound(s);
                    }
                    Ok(s) if s.format().channels != 2 => {
                        err = Some(format!(
                            "{} has {} channel(s); I/Q needs a stereo input",
                            s.device_name(),
                            s.format().channels
                        ))
                    }
                    Ok(s) => {
                        err = Some(format!(
                            "{} runs at {} Hz; 48 kHz needed",
                            s.device_name(),
                            s.format().sample_rate
                        ))
                    }
                    Err(e) => err = Some(format!("input: {e}")),
                }
            }
            Input::File { path, speed } => match read_wav(path) {
                Ok(samples) => {
                    self.log(format!("input: {}", path.display()));
                    self.set_names(Some(path.display().to_string()), None);
                    self.source = Source::File {
                        samples,
                        pos: 0,
                        speed: *speed,
                        started: Instant::now(),
                    };
                }
                Err(e) => err = Some(e),
            },
            Input::Iq { paths, speed } => {
                let mut recs = Vec::new();
                for p in paths {
                    match read_recording(p) {
                        Ok((s, 2)) => recs.push(s),
                        Ok(_) => err = Some(format!("{}: I/Q needs a stereo WAV", p.display())),
                        Err(e) => err = Some(e),
                    }
                }
                if err.is_none() && !recs.is_empty() {
                    let names: Vec<String> = paths.iter().map(|p| file_stem(p)).collect();
                    self.log(format!("input: I/Q {}", names.join(" + ")));
                    self.set_names(Some(format!("I/Q {}", names.join(" + "))), None);
                    let inputs = vec![DiversityInput::Iq; recs.len()];
                    let div = DiversityReceiver::new(&inputs, &self.opts.rx);
                    self.div_names = div
                        .branches()
                        .iter()
                        .zip(div.branch_inputs())
                        .map(|(r, &i)| {
                            let side = match r.config().iq {
                                Some(Sideband::Lower) => "lower",
                                _ => "upper",
                            };
                            format!("{} {side}", names[i])
                        })
                        .collect();
                    self.div = Some(div);
                    self.source = Source::Iq {
                        recs,
                        pos: 0,
                        speed: *speed,
                        started: Instant::now(),
                    };
                }
            }
            Input::None => {}
        }
        if let Some(e) = &err {
            self.log(e.clone());
        }
        {
            let mut v = self.view.lock().unwrap_or_else(|e| e.into_inner());
            v.input_error = err;
            v.eof = false;
        }
        self.rx.restart();
        self.sup = SuperReceiver::new(&self.opts.rx);
        self.opts.input = input;
    }

    fn set_names(&mut self, input: Option<String>, output: Option<String>) {
        let mut v = self.view.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(i) = input {
            v.input_name = i;
        }
        if let Some(o) = output {
            v.output_name = o;
        }
    }

    fn open_output(&mut self) -> bool {
        if self.output.is_some() {
            return true;
        }
        if self.opts.output.as_deref() == Some("") {
            return false;
        }
        let o = OutputOptions {
            device: self.opts.output.clone(),
            sample_rate: Some(RATE),
            channels: Some(1),
            buffer: Duration::from_millis(1500),
            start_threshold: Duration::from_millis(200),
        };
        match OutputStream::open(&o) {
            Ok(s) if s.format().sample_rate == RATE => {
                let n = s.device_name().to_string();
                self.log(format!("output: {n}"));
                self.set_names(None, Some(n));
                self.output = Some(s);
                true
            }
            Ok(s) => {
                self.log(format!(
                    "output {} runs at {} Hz; 48 kHz needed",
                    s.device_name(),
                    s.format().sample_rate
                ));
                false
            }
            Err(e) => {
                self.log(format!("output: {e}"));
                false
            }
        }
    }

    fn run(mut self) {
        while !self.quit {
            while let Ok(c) = self.cmds.try_recv() {
                self.command(c);
            }
            while let Ok((name, result)) = self.hybrid_done.1.try_recv() {
                self.hybrid_result(name, result);
            }
            if self.job.is_some() {
                self.transmit_step();
            } else {
                self.receive_step();
            }
            self.publish();
        }
        if self.keyed {
            let _ = self.ptt.key(false, decdsss_rig::UNKEY_WAIT);
        }
    }

    fn command(&mut self, c: Command) {
        if let Command::SendFiles(_, s) | Command::SendBsr(_, s) | Command::SendWaterfall(_, s) = &c
        {
            self.last_settings = s.clone();
        }
        match c {
            Command::SetHybridFetch(on) => self.opts.hybrid_fetch = on,
            Command::FetchHybrid(name) => self.fetch_hybrid(&name),
            Command::SendFiles(paths, s) => {
                let mut files = Vec::new();
                for p in &paths {
                    match std::fs::read(p) {
                        Ok(d) => files.push((file_name(p), d)),
                        Err(e) => self.log(format!("{}: {e}", p.display())),
                    }
                }
                if files.is_empty() {
                    return;
                }
                for (name, data) in &files {
                    let obj = hamdrm_data::send::object_for(
                        &hamdrm_data::send::OutFile {
                            name: name.clone(),
                            data: data.clone(),
                        },
                        s.rs,
                    );
                    self.sent.push_back(Sent {
                        name: name.clone(),
                        data: data.clone(),
                        tid: obj.tid,
                    });
                    while self.sent.len() > 6 {
                        self.sent.pop_front();
                    }
                }
                let names: Vec<&str> = files.iter().map(|f| f.0.as_str()).collect();
                let what = format!("sending {}", names.join(", "));
                self.start_job(TxJob::files(&files, &s), what);
            }
            Command::SendSuperFiles(paths, s, sup) => self.send_super_files(&paths, &s, &sup),
            Command::SendBundle(b, base) => self.send_bundle(&b, &base),
            Command::SendSuperMore(blocks, s, sup) => self.send_super_more(blocks, &s, &sup),
            Command::SendSuperRequest(s) => self.send_super_request(&s),
            Command::SendBsr(tid, s) => match self.files.bsr_for(tid) {
                Some(req) if !req.missing.is_empty() || !req.header_ok => {
                    let what = format!("BSR: {} segments of transport {tid}", req.missing.len());
                    self.start_job(TxJob::bsr(&req, &s), what);
                }
                _ => self.log(format!("nothing missing for transport {tid}")),
            },
            Command::SendRepair(req, s) => {
                if let Some(sent) = self.sent.iter().find(|x| x.tid == req.tid) {
                    let what = format!("repair: {} segments of {}", req.missing.len(), sent.name);
                    let job = TxJob::repair(&sent.name, &sent.data, &req, &s);
                    self.start_job(job, what);
                } else {
                    self.log(format!(
                        "BSR for transport {} is not about our files",
                        req.tid
                    ));
                }
            }
            Command::SendWaterfall(text, s) => {
                let what = format!("waterfall text \"{text}\"");
                self.start_job(TxJob::waterfall(&text, &s), what);
            }
            Command::Tune(on, s, sup) => {
                if on {
                    match sup.filter(|sup| sup.test) {
                        Some(sup) => self.start_job(
                            TxJob::test_tune(&s, &sup),
                            "tune with the SuperTEST message".into(),
                        ),
                        None => self.start_job(TxJob::tune(&s), "tune".into()),
                    }
                } else if self.job.as_ref().is_some_and(|j| j.is_tune()) {
                    self.stop_tx();
                }
            }
            Command::ToFile(path) => self.to_file = Some(path),
            Command::SuperGuard(guard) => {
                if self.job.as_mut().is_some_and(|j| j.set_super_guard(guard)) {
                    self.log(format!("guard change to {guard:?} after the next group"));
                }
            }
            Command::ResetRx => {
                self.rx.restart();
                self.sup = SuperReceiver::new(&self.opts.rx);
                self.sup_view = None;
                self.sup_early = false;
                self.log("receiver reset: searching again");
            }
            Command::SuperMode(mode) => {
                if self.job.as_mut().is_some_and(|j| j.set_super_mode(mode)) {
                    self.log(format!(
                        "mode change to Super {mode} ({}) at the next group",
                        LADDER[mode]
                    ));
                }
            }
            Command::TxLevel(db) => self.tx_gain = 10f32.powf(db.clamp(-60.0, 0.0) as f32 / 20.0),
            Command::StopTx => self.stop_tx(),
            Command::Voice(true, s, kind) => self.start_voice(s, kind),
            Command::Voice(false, ..) => {
                if let Some(j) = self.job.as_mut().filter(|j| j.is_voice()) {
                    j.stop_voice();
                }
            }
            Command::SetAudioDevices {
                mic,
                speaker,
                mic_gain,
            } => {
                if mic != self.opts.mic {
                    self.log(format!(
                        "microphone: {}",
                        mic.as_deref().unwrap_or("system default")
                    ));
                }
                self.opts.mic = mic;
                self.opts.speaker = speaker;
                self.opts.mic_gain = mic_gain;
                self.speaker = None;
            }
            Command::SetInput(i) => self.open_input(i),
            Command::SetIqSpeed(new) => {
                if let Source::Iq {
                    pos,
                    speed,
                    started,
                    ..
                } = &mut self.source
                {
                    *speed = new.max(0.0);
                    // The clock starts again so that the position now is on time.
                    let now = Instant::now();
                    *started = if *speed > 0.0 {
                        let played =
                            Duration::from_secs_f64(*pos as f64 / (*speed * f64::from(RATE)));
                        now.checked_sub(played).unwrap_or(now)
                    } else {
                        now
                    };
                }
            }
            Command::SetPtt(p) => {
                self.opts.ptt = p.clone();
                self.ptt = Arc::new(Ptt::open(p));
            }
            Command::SetOutput(o) => {
                self.output = None;
                self.opts.output = o;
            }
            Command::Quit => self.quit = true,
        }
    }

    fn send_super_files(&mut self, paths: &[PathBuf], s: &TxSettings, sup: &SuperSettings) {
        let Some((block_bytes, _)) = sup.block(s) else {
            self.log("this layout cannot carry the SuperHAMDRM mode");
            return;
        };
        let mut sources: Vec<(tx::BlockSource, usize)> = Vec::new();
        let mut names = Vec::new();
        let mut last = None;
        for p in paths {
            let data = match std::fs::read(p) {
                Ok(d) => d,
                Err(e) => {
                    self.log(format!("{}: {e}", p.display()));
                    continue;
                }
            };
            let name = file_name(p);
            self.sup_id = self.sup_id.wrapping_add(1);
            let file = SuperFile {
                name: name.clone(),
                data,
            };
            let Some(sender) = FileSender::new(&file, self.sup_id) else {
                self.log(format!("{name} is too large"));
                continue;
            };
            if let (Some(m), len) = sender.packed() {
                self.log(format!(
                    "{name}: {} bytes go as {len} bytes ({})",
                    file.data.len(),
                    m.label()
                ));
            }
            let k = sender.symbols();
            let symbols = k + (k * sup.extra_pct as usize).div_ceil(100);
            let groups = sup.groups_for(s, symbols.div_ceil(sender.per_block(block_bytes)));
            // The job and the engine have the same sender: a repeat continues
            // after the last symbol that went out.
            let sender = Arc::new(Mutex::new(sender));
            let source = Arc::clone(&sender);
            sources.push((
                Box::new(move |bytes| source.lock().unwrap().next_block(bytes)),
                groups,
            ));
            last = Some((
                sender,
                SuperSentView {
                    name: name.clone(),
                    symbols: k,
                    sent: 0,
                    requested: None,
                },
            ));
            names.push(name);
        }
        if sources.is_empty() {
            return;
        }
        let Some(job) = TxJob::super_groups(sources, s, sup) else {
            return;
        };
        let what = format!(
            "sending {} (Super {}, {})",
            names.join(", "),
            sup.mode,
            LADDER[sup.mode]
        );
        if self.job.is_none() {
            self.sup_sent = last;
            self.sup_request_at = None;
        }
        self.start_job(job, what);
    }

    /// The files of a `.rnei` file as a carousel: pass 1 of every file, then pass
    /// 2 of every file, and so on.
    fn send_bundle(&mut self, b: &rnei::Bundle, base: &TxSettings) {
        if let Err(e) = b.check() {
            self.log(format!(".rnei file: {e}"));
            return;
        }
        let (s, sup) = b.settings(base);
        let names: Vec<&str> = b.files.iter().map(|f| f.0.as_str()).collect();
        let what = format!(
            "carousel {} ({} passes): {}",
            names.join(", "),
            b.repeat,
            b.summary()
        );
        let job = match sup {
            None => {
                for (name, data) in &b.files {
                    let obj = hamdrm_data::send::object_for(
                        &hamdrm_data::send::OutFile {
                            name: name.clone(),
                            data: data.clone(),
                        },
                        s.rs,
                    );
                    self.sent.push_back(Sent {
                        name: name.clone(),
                        data: data.clone(),
                        tid: obj.tid,
                    });
                    while self.sent.len() > rnei::MAX_FILES {
                        self.sent.pop_front();
                    }
                }
                self.last_settings = s.clone();
                Some(TxJob::file_passes(&b.files, &s, b.repeat))
            }
            Some(sup) => self.super_carousel(b, &s, &sup),
        };
        let Some(mut job) = job else {
            return;
        };
        if b.wfid {
            job = job.with_prefix(hamdrm_core::wftext::render(&b.call, s.dc_freq, s.rms));
        }
        self.start_job(job, what);
    }

    /// The job of a SuperHAMDRM carousel. Each file has its own sender (its own
    /// transfer number); a later pass continues with new repair symbols.
    fn super_carousel(
        &mut self,
        b: &rnei::Bundle,
        s: &TxSettings,
        sup: &SuperSettings,
    ) -> Option<TxJob> {
        let mut senders = Vec::new();
        for (name, data) in &b.files {
            let Some(groups) = rnei::super_pass_groups(s, sup, name, data) else {
                self.log(format!(
                    "{name} is too large, or the layout cannot carry the mode"
                ));
                return None;
            };
            self.sup_id = self.sup_id.wrapping_add(1);
            let file = SuperFile {
                name: name.clone(),
                data: data.clone(),
            };
            let sender = FileSender::new(&file, self.sup_id)?;
            if let (Some(m), len) = sender.packed() {
                self.log(format!(
                    "{name}: {} bytes go as {len} bytes ({})",
                    data.len(),
                    m.label()
                ));
            }
            let view = SuperSentView {
                name: name.clone(),
                symbols: sender.symbols(),
                sent: 0,
                requested: None,
            };
            senders.push((Arc::new(Mutex::new(sender)), groups, view));
        }
        let mut sources: Vec<(tx::BlockSource, usize)> = Vec::new();
        for _ in 0..b.repeat.max(1) {
            for (sender, groups, _) in &senders {
                let source = Arc::clone(sender);
                sources.push((
                    Box::new(move |bytes| source.lock().unwrap().next_block(bytes)),
                    *groups,
                ));
            }
        }
        // One lead-in group at the start (the receiver locks in it).
        if let Some(first) = sources.first_mut() {
            first.1 += 1;
        }
        let job = TxJob::super_groups(sources, s, sup)?;
        if self.job.is_none() {
            // A request for more parts is about the last file.
            self.sup_sent = senders.pop().map(|(sender, _, view)| (sender, view));
            self.sup_request_at = None;
        }
        Some(job)
    }

    fn send_super_more(&mut self, blocks: usize, s: &TxSettings, sup: &SuperSettings) {
        let block = sup.block(s);
        let Some((sender, view)) = self.sup_sent.as_mut() else {
            self.log("no SuperHAMDRM file to send more of");
            return;
        };
        let Some((block_bytes, _)) = block else {
            self.log("this layout cannot carry the SuperHAMDRM mode");
            return;
        };
        if self.job.is_some() {
            self.log("busy transmitting");
            return;
        }
        let per = sender.lock().unwrap().per_block(block_bytes);
        let groups = sup.groups_for(s, blocks.max(1).div_ceil(per));
        let source = Arc::clone(sender);
        let sources: Vec<(tx::BlockSource, usize)> = vec![(
            Box::new(move |bytes| source.lock().unwrap().next_block(bytes)),
            groups,
        )];
        let Some(job) = TxJob::super_groups(sources, s, sup) else {
            return;
        };
        view.requested = None;
        let what = format!("sending {blocks} more parts of {}", view.name);
        self.start_job(job, what);
    }

    fn send_super_request(&mut self, s: &TxSettings) {
        let Some(v) = self.sup_view.as_ref() else {
            self.log("no SuperHAMDRM file in reception");
            return;
        };
        // The mode and the guard interval of the file, so that the block size fits
        // and the sender's receiver knows the signal.
        let sup = SuperSettings {
            mode: v.mode,
            guard: v.ofdm.guard(),
            extra_pct: 0,
            clip: true,
            // A request is short: no interleaver over groups.
            depth: 1,
            test: false,
        };
        let mut s = s.clone();
        s.msc.layout = Layout::new(v.ofdm, s.msc.layout.bandwidth);
        let Some(req) = sup.block(&s).and_then(|b| self.sup_files.request(b.0)) else {
            self.log("no SuperHAMDRM file in reception");
            return;
        };
        let count = match Block::parse(&req) {
            Some(Block::Request { count, .. }) => count,
            _ => 0,
        };
        // The request is in all blocks of two groups after the lead-in group.
        let groups = sup.groups_for(&s, 1) + 1;
        let sources: Vec<(tx::BlockSource, usize)> = vec![(Box::new(move |_| req.clone()), groups)];
        if let Some(job) = TxJob::super_groups(sources, &s, &sup) {
            self.start_job(job, format!("request for {count} more parts"));
        }
    }

    /// One group from the SuperHAMDRM receiver.
    fn super_group(&mut self, g: hamdrm_super::GroupResult) {
        let ofdm = self.sup.receiver().mode();
        if std::mem::take(&mut self.sup_early)
            || self.sup_view.as_ref().is_none_or(|v| {
                v.mode != g.mode || v.ofdm != ofdm || v.last.elapsed() > Duration::from_secs(30)
            })
        {
            self.log(format!(
                "receiving Super {} ({}), mode {ofdm}",
                g.mode, LADDER[g.mode]
            ));
        }
        let mut blocks = self.sup_view.take().map(|v| v.blocks).unwrap_or_default();
        self.last_data_s = Some(self.audio_s);
        // Bytes of a block in this group, from a good one (they all have one size).
        let block_bytes = g.blocks.iter().flatten().map(|b| b.len()).next();
        let layout = Layout::new(
            ofdm,
            self.sup
                .receiver()
                .status()
                .bandwidth
                .unwrap_or(Bandwidth::Wide),
        );
        let meta = rnei::super_meta(self.heard.as_deref().unwrap_or(""), g.mode, layout);
        let snr = self
            .sup
            .receiver()
            .status()
            .snr_db
            .or(Some(g.snr_db).filter(|v| v.is_finite()));
        for b in &g.blocks {
            blocks.push_back(b.is_some());
            let key = b
                .as_deref()
                .and_then(Block::parse)
                .and_then(|x| x.key())
                .or(self.sup_files.current_key());
            if let Some(req) = b.as_deref().and_then(Block::parse)
                && matches!(req, Block::Request { .. })
            {
                self.super_request(b.as_deref().unwrap_or_default());
            }
            let event = self.sup_files.push(b.as_deref());
            if let Some(key) = key {
                let t = superfile::symbol_bytes(key.object_len);
                let k = key.object_len.div_ceil(t);
                let per = block_bytes
                    .map_or(3, |n| superfile::symbols_per_block(key.object_len, n))
                    .max(1);
                let skey = rnei::super_key(key);
                self.stats.book.blocks(
                    &skey,
                    &meta,
                    self.audio_s,
                    "",
                    snr,
                    &[b.is_some()],
                    k.div_ceil(per),
                );
                if let Some(name) = self.sup_files.name(key) {
                    self.stats.book.named(&skey, &name);
                }
            }
            match event {
                Some(superfile::FileEvent::Started { symbols, .. }) => {
                    self.log(format!("SuperHAMDRM file: {symbols} parts necessary"));
                }
                Some(superfile::FileEvent::Done(f)) => {
                    let (good, lost) = self.sup_files.blocks();
                    self.log(format!("file complete: {good} good blocks, {lost} lost"));
                    let bytes = f.data.len();
                    if let Some(disk) =
                        self.save_file(f.name, &f.data, Some(format!("Super {}", g.mode)))
                        && let Some(key) = key
                    {
                        self.stats.book.saved(&rnei::super_key(key), &disk, bytes);
                    }
                }
                Some(superfile::FileEvent::Failed) => {
                    self.log("SuperHAMDRM file: bad CRC, starting again");
                }
                None => {}
            }
        }
        while blocks.len() > SUPER_BLOCKS_SHOWN {
            blocks.pop_front();
        }
        self.sup_view = Some(SuperView {
            mode: g.mode,
            depth: g.depth,
            ofdm,
            snr_db: g.snr_db,
            last: Instant::now(),
            blocks,
            iterations: g.iterations,
            file: self.sup_files.progress(),
            file_blocks: self.sup_files.blocks(),
        });
    }

    /// A request block arrived: is it about our last file?
    fn super_request(&mut self, block: &[u8]) {
        let Some((sender, view)) = self.sup_sent.as_mut() else {
            return;
        };
        let Some(count) = sender.lock().unwrap().requested(block) else {
            return;
        };
        // One request is in all blocks of its groups.
        if self
            .sup_request_at
            .is_some_and(|t| t.elapsed() < Duration::from_secs(60))
        {
            return;
        }
        self.sup_request_at = Some(Instant::now());
        view.requested = Some(usize::from(count));
        let name = view.name.clone();
        self.log(format!(
            "request from {}: {count} more parts of our {name}",
            self.heard.as_deref().unwrap_or("?")
        ));
    }

    /// Saves a received file. Returns its name on disk.
    fn save_file(&mut self, name: String, data: &[u8], rs: Option<String>) -> Option<String> {
        let _ = std::fs::create_dir_all(&self.opts.out_dir);
        let path = unique_path(&self.opts.out_dir, &name, data);
        let disk = file_name(&path);
        match std::fs::write(&path, data) {
            Ok(()) => {
                self.log(format!("received {name} ({} bytes)", data.len()));
                self.rx_files.push(RxFile {
                    path,
                    name,
                    from: self.heard.clone(),
                    when: SystemTime::now(),
                    rs,
                    bytes: data.len(),
                });
                Some(disk)
            }
            Err(e) => {
                self.log(format!("saving {name}: {e}"));
                None
            }
        }
    }

    /// The statistics of HamDRM object `tid` after a new segment.
    fn mot_stats(&mut self, tid: u16, name: &str) {
        let status = match &self.div {
            Some(d) => d.status(),
            None => self.rx.status().clone(),
        };
        let call = self.heard.clone().unwrap_or_default();
        self.stats
            .mot(&self.files, tid, name, &call, &status, self.audio_s);
    }

    fn start_job(&mut self, job: TxJob, what: String) {
        if let Some(path) = self.to_file.take() {
            self.render(job, &what, &path);
            return;
        }
        if self.job.is_some() {
            self.log("busy transmitting");
            return;
        }
        if !self.open_output() {
            self.log("no output: transmission only shown on the waterfall");
        }
        if self.opts.ptt.keys() {
            match self.ptt.key(true, decdsss_rig::KEY_WAIT) {
                Ok(()) => self.keyed = true,
                Err(e) => {
                    self.log(format!("PTT: {e}; not transmitting"));
                    return;
                }
            }
        }
        self.log(format!("TX {what} ({:.1} s)", job.total_s()));
        self.job = Some(job.with_label(what));
    }

    /// Write a whole transmission into a WAV file.
    fn render(&mut self, mut job: TxJob, what: &str, path: &Path) {
        if job.total_s() <= 0.0 {
            self.log(format!("{what}: only files and text go to a WAV file"));
            return;
        }
        let spec = hound::WavSpec {
            channels: 1,
            sample_rate: RATE,
            bits_per_sample: 16,
            sample_format: hound::SampleFormat::Int,
        };
        let gain = self.tx_gain;
        let result = (|| -> Result<usize, hound::Error> {
            let mut w = hound::WavWriter::create(path, spec)?;
            let mut n = 0;
            while !job.finished() {
                let block = job.next_block(48_000);
                if block.is_empty() {
                    break;
                }
                n += block.len();
                for v in block {
                    w.write_sample(((v * gain).clamp(-1.0, 1.0) * 32767.0).round() as i16)?;
                }
            }
            w.finalize()?;
            Ok(n)
        })();
        match result {
            Ok(n) => self.log(format!(
                "{what}: {:.1} s written to {}",
                n as f64 / f64::from(RATE),
                path.display()
            )),
            Err(e) => self.log(format!("{}: {e}", path.display())),
        }
    }

    fn stop_tx(&mut self) {
        if let Some(j) = self.job.take() {
            self.log(format!("TX stopped: {}", j.label()));
            if let Some(o) = &mut self.output {
                // Drop what is queued: re-opening flushes the ring.
                let _ = o.pause();
            }
            self.output = None;
            self.end_tx();
        }
    }

    fn end_tx(&mut self) {
        if self.keyed {
            if let Err(e) = self.ptt.key(false, decdsss_rig::UNKEY_WAIT) {
                self.log(format!("PTT release: {e}"));
            }
            self.keyed = false;
        }
        self.tx_rows.clear();
        self.tx_clock = None;
        self.tx_written = 0;
        // Discard what the input captured during TX, then listen again.
        if let Source::Sound(s) | Source::IqSound(s) = &mut self.source {
            let n = s.available_frames();
            let _ = s.read(n);
        }
        self.rx.restart();
        self.sup = SuperReceiver::new(&self.opts.rx);
    }

    fn transmit_step(&mut self) {
        let job = self.job.as_mut().expect("job");
        let free = match &self.output {
            Some(o) => o.free_frames(),
            None => 4800,
        };
        if free >= 4800 && !job.finished() {
            let block = job.next_block(free.min(19_200));
            match &mut self.output {
                Some(o) => {
                    // The output buffer holds up to 1.5 s: a row of the waterfall
                    // waits until its sound plays.
                    let mut rows = Vec::new();
                    self.wf.push(&block, &mut rows);
                    let t0 = *self.tx_clock.get_or_insert_with(Instant::now);
                    let n = rows.len();
                    for (i, row) in rows.into_iter().enumerate() {
                        let at = self.tx_written + block.len() * (i + 1) / n;
                        let due = t0 + Duration::from_secs_f64(at as f64 / f64::from(RATE));
                        self.tx_rows.push_back((due, row));
                    }
                    self.tx_written += block.len();
                    // The waterfall shows the signal before the level control.
                    let gain = self.tx_gain;
                    let block: Vec<f32> = block.iter().map(|v| v * gain).collect();
                    let _ = o.write(&block);
                }
                // No output: pace the waterfall at real time.
                None => {
                    self.wf.push(&block, &mut self.new_rows);
                    std::thread::sleep(Duration::from_secs_f64(
                        block.len() as f64 / f64::from(RATE),
                    ));
                }
            }
        } else if job.finished() {
            let drained = self
                .output
                .as_mut()
                .is_none_or(|o| o.drain(Duration::from_millis(20)));
            if drained {
                self.new_rows.extend(self.tx_rows.drain(..).map(|r| r.1));
                let j = self.job.take().expect("job");
                self.log(format!("TX done: {}", j.label()));
                self.end_tx();
            }
        } else {
            std::thread::sleep(Duration::from_millis(10));
        }
        let now = Instant::now();
        while self.tx_rows.front().is_some_and(|r| r.0 <= now) {
            self.new_rows.extend(self.tx_rows.pop_front().map(|r| r.1));
        }
    }

    fn receive_step(&mut self) {
        if matches!(self.source, Source::Iq { .. }) {
            self.receive_iq_step();
            return;
        }
        if let Source::IqSound(s) = &mut self.source {
            if s.available_frames() < 1920 {
                std::thread::sleep(Duration::from_millis(5));
                return;
            }
            let block = s.read(1920);
            let events = match self.div.as_mut() {
                Some(div) => div.push(0, &block),
                None => Vec::new(),
            };
            self.show_iq(&block);
            for ev in events {
                self.rx_event(ev);
            }
            return;
        }
        let block = match &mut self.source {
            Source::Sound(s) => {
                // 40 ms blocks: the plots follow the signal symbol by symbol.
                if s.available_frames() < 1920 {
                    std::thread::sleep(Duration::from_millis(5));
                    return;
                }
                s.read(1920)
            }
            Source::File {
                samples,
                pos,
                speed,
                started,
            } => {
                if *pos >= samples.len() {
                    self.view.lock().unwrap_or_else(|e| e.into_inner()).eof = true;
                    // The end of the recording ends every transfer.
                    self.stats.book.ended_all();
                    std::thread::sleep(Duration::from_millis(20));
                    return;
                }
                if *speed > 0.0 {
                    let due = started.elapsed().as_secs_f64() * *speed * f64::from(RATE);
                    if (*pos as f64) > due {
                        std::thread::sleep(Duration::from_millis(5));
                        return;
                    }
                }
                let end = (*pos + 1920).min(samples.len());
                let b = samples[*pos..end].to_vec();
                *pos = end;
                b
            }
            Source::Iq { .. } | Source::IqSound(_) | Source::None => {
                std::thread::sleep(Duration::from_millis(20));
                return;
            }
        };
        let p = block
            .iter()
            .map(|v| f64::from(*v) * f64::from(*v))
            .sum::<f64>()
            / block.len().max(1) as f64;
        self.input_db = 10.0 * (p + 1e-12).log10();
        self.wf.push(&block, &mut self.new_rows);
        self.audio_s += block.len() as f64 / f64::from(RATE);
        for ev in self.rx.push(&block) {
            self.rx_event(ev);
        }
        for ev in self.sup.push(&block) {
            if let SuperEvent::Rx(ReceiverEvent::Tune { message }) = &ev {
                let m = usize::from(message.mode);
                self.log(format!(
                    "SuperTEST message on the carriers: Super {m}{}, interleave {}",
                    LADDER.get(m).map_or(String::new(), |l| format!(" ({l})")),
                    DEPTHS[usize::from(message.depth & 3)]
                ));
            }
            // A FAC or a SuperTEST message names a SuperHAMDRM mode before the
            // first group decodes: show that receiver from then on, and not the
            // HamDRM one (it reads "4-QAM" from the FAC and decodes nothing).
            let named = match &ev {
                SuperEvent::Rx(ReceiverEvent::Fac { fac, .. }) => {
                    super_mode(fac.ext).map(|m| (m, 1))
                }
                SuperEvent::Rx(ReceiverEvent::Test { message, .. }) => Some((
                    usize::from(message.mode),
                    DEPTHS[usize::from(message.depth & 3)],
                )),
                _ => None,
            };
            // A mode change: the FAC of the first frame of the new mode says it;
            // do not wait for the end of the group.
            if let Some((mode, _)) = named
                && mode < LADDER.len()
                && self.super_active()
                && let Some(v) = self.sup_view.as_mut()
                && v.mode != mode
            {
                // One FAC in 256 with errors passes its CRC: the same mode two
                // times.
                if self.sup_named == Some(mode) {
                    v.mode = mode;
                    let ofdm = v.ofdm;
                    self.log(format!(
                        "receiving Super {mode} ({}), mode {ofdm}",
                        LADDER[mode]
                    ));
                }
            }
            if let Some((mode, _)) = named {
                self.sup_named = Some(mode);
            }
            if let Some((mode, depth)) = named
                && mode < LADDER.len()
                && !self.super_active()
            {
                self.sup_early = true;
                self.sup_view = Some(SuperView {
                    mode,
                    depth,
                    ofdm: self.sup.receiver().mode(),
                    snr_db: f64::NAN,
                    last: Instant::now(),
                    blocks: VecDeque::new(),
                    iterations: Vec::new(),
                    file: self.sup_files.progress(),
                    file_blocks: self.sup_files.blocks(),
                });
            }
            match ev {
                SuperEvent::Group(g) => self.super_group(g),
                // The station name, also where the HamDRM receiver has no lock
                // (another guard interval, a low SNR).
                SuperEvent::Rx(ReceiverEvent::Fac {
                    fac,
                    label: Some(l),
                }) if super_mode(fac.ext).is_some()
                    && !l.is_empty()
                    && self.heard.as_deref() != Some(&l) =>
                {
                    self.log(format!("station {l}"));
                    self.heard = Some(l);
                }
                _ => {}
            }
        }
    }

    /// 40 ms of every I/Q recording into the combined receiver.
    fn receive_iq_step(&mut self) {
        let Source::Iq {
            recs,
            pos,
            speed,
            started,
        } = &mut self.source
        else {
            return;
        };
        let longest = recs.iter().map(|r| r.len() / 2).max().unwrap_or(0);
        let Some(div) = self.div.as_mut() else { return };
        let mut events = Vec::new();
        if *pos >= longest {
            let mut v = self.view.lock().unwrap_or_else(|e| e.into_inner());
            if !v.eof {
                v.eof = true;
                drop(v);
                events = div.flush();
                self.stats.book.ended_all();
            } else {
                drop(v);
                std::thread::sleep(Duration::from_millis(20));
                return;
            }
        } else {
            if *speed > 0.0 {
                let due = started.elapsed().as_secs_f64() * *speed * f64::from(RATE);
                if (*pos as f64) > due {
                    std::thread::sleep(Duration::from_millis(5));
                    return;
                }
            }
            let end = (*pos + 1920).min(longest);
            for (i, r) in recs.iter().enumerate() {
                let from = (*pos * 2).min(r.len());
                let to = (end * 2).min(r.len());
                if to > from {
                    events.extend(div.push(i, &r[from..to]));
                }
            }
            let r = &recs[0];
            let block = r[(*pos * 2).min(r.len())..(end * 2).min(r.len())].to_vec();
            *pos = end;
            self.show_iq(&block);
        }
        for ev in events {
            self.rx_event(ev);
        }
    }

    /// The waterfall and the level show the in-phase part of interleaved I/Q: the
    /// two sidebands folded onto the audio band, without the carrier (a DC term).
    fn show_iq(&mut self, iq: &[f32]) {
        let block: Vec<f32> = iq.iter().step_by(2).copied().collect();
        if block.is_empty() {
            return;
        }
        let mean = block.iter().sum::<f32>() / block.len() as f32;
        let block: Vec<f32> = block.iter().map(|v| v - mean).collect();
        let p = block
            .iter()
            .map(|v| f64::from(*v) * f64::from(*v))
            .sum::<f64>()
            / block.len() as f64;
        self.input_db = 10.0 * (p + 1e-12).log10();
        self.wf.push(&block, &mut self.new_rows);
        self.audio_s += block.len() as f64 / f64::from(RATE);
    }

    fn rx_event(&mut self, ev: ReceiverEvent) {
        match ev {
            // The HamDRM receiver finds the pilots of a SuperHAMDRM signal again and
            // again where it cannot lock (another guard interval): say it once.
            ReceiverEvent::SignalFound { .. } if self.super_active() => {}
            ReceiverEvent::SignalFound { dc_hz } => {
                let again = self.last_signal.is_some_and(|(f, t)| {
                    (f - dc_hz).abs() < 5.0 && t.elapsed() < Duration::from_secs(30)
                });
                self.last_signal = Some((dc_hz, Instant::now()));
                if !again {
                    self.log(format!("signal at {dc_hz:.0} Hz"));
                }
            }
            ReceiverEvent::Configured(c) => self.log(format!("receiving {c}")),
            ReceiverEvent::Fac { fac, label } => {
                self.service = Some((fac.service, fac.ext));
                if let Some(l) = label
                    && self.heard.as_deref() != Some(&l)
                    && !l.is_empty()
                {
                    self.log(format!("station {l}"));
                    self.heard = Some(l);
                }
            }
            ReceiverEvent::Restarted => {
                if let Some(v) = &mut self.voice_view {
                    v.active = false;
                }
            }
            ReceiverEvent::Msc(f) => {
                if f.complete {
                    let c = f.cell_error_rate;
                    self.msc_cer = Some(self.msc_cer.map_or(c, |a| a + 0.3 * (c - a)));
                }
                // The cells of a SuperHAMDRM signal are not HamDRM packets.
                if !self
                    .service
                    .is_some_and(|(_, ext)| super_mode(ext).is_some())
                {
                    self.msc_frame(&f.bytes);
                }
            }
            _ => {}
        }
    }

    fn msc_frame(&mut self, bytes: &[u8]) {
        match self.service {
            Some((Service::Audio { coding, .. }, ext)) => self.voice_frame(bytes, coding, ext),
            _ => {
                self.last_data_s = Some(self.audio_s);
                for fe in self.files.push(Some(bytes)) {
                    if let FileEvent::Progress {
                        tid,
                        name: Some(name),
                        ..
                    } = &fe
                    {
                        self.mot_stats(*tid, name);
                    }
                    self.file_event(fe);
                }
            }
        }
    }

    /// A hybrid pointer arrived. It is not saved (it holds the sender's FTP login).
    fn hybrid_pointer(&mut self, name: String, data: &[u8]) {
        let Some(link) = HybridLink::decode(data) else {
            self.log(format!("hybrid pointer {name}: cannot be read"));
            return;
        };
        if self.hybrids.iter().any(|(h, _)| h.name == name) {
            return;
        }
        self.log(format!(
            "hybrid pointer {name}: the picture is on {}{}",
            link.host,
            if self.opts.hybrid_fetch {
                ""
            } else {
                " (not fetched: press Fetch, or allow it in Settings)"
            }
        ));
        self.hybrids.push((
            HybridSeen {
                name: name.clone(),
                host: link.host.clone(),
                from: self.heard.clone(),
                state: HybridState::Waiting,
            },
            link,
        ));
        if self.opts.hybrid_fetch {
            self.fetch_hybrid(&name);
        }
    }

    /// Start the FTP download of a hybrid picture on its own thread.
    fn fetch_hybrid(&mut self, name: &str) {
        let Some((seen, link)) = self.hybrids.iter_mut().find(|(h, _)| h.name == name) else {
            return;
        };
        if seen.state == HybridState::Fetching || seen.state == HybridState::Done {
            return;
        }
        seen.state = HybridState::Fetching;
        let (link, name, done) = (link.clone(), name.to_string(), self.hybrid_done.0.clone());
        self.log(format!("fetching {name} from {}", link.host));
        let _ = std::thread::Builder::new()
            .name("hybrid-fetch".into())
            .spawn(move || {
                let dir = if link.directory.is_empty() {
                    hybrid::FILES_DIR.to_string()
                } else {
                    format!("{}/{}", link.directory, hybrid::FILES_DIR)
                };
                let result = ftp::fetch(&ftp::Request {
                    host: &link.host,
                    port: 21,
                    login: &link.login,
                    password: &link.password,
                    directory: &dir,
                    file: &name,
                    max_bytes: HYBRID_MAX_BYTES,
                });
                let _ = done.send((name, result));
            });
    }

    fn hybrid_result(&mut self, name: String, result: Result<Vec<u8>, String>) {
        let from = self
            .hybrids
            .iter()
            .find(|(h, _)| h.name == name)
            .and_then(|(h, _)| h.from.clone());
        let state = match result {
            Ok(data) => {
                let _ = std::fs::create_dir_all(&self.opts.out_dir);
                let safe = hamdrm_data::receive::sanitise(&name);
                let path = unique_path(&self.opts.out_dir, &safe, &data);
                match std::fs::write(&path, &data) {
                    Ok(()) => {
                        self.log(format!("fetched {safe} ({} bytes)", data.len()));
                        self.rx_files.push(RxFile {
                            path,
                            name: safe,
                            from,
                            when: SystemTime::now(),
                            rs: Some("hybrid".into()),
                            bytes: data.len(),
                        });
                        HybridState::Done
                    }
                    Err(e) => HybridState::Failed(format!("saving: {e}")),
                }
            }
            Err(e) => HybridState::Failed(e),
        };
        if let HybridState::Failed(e) = &state {
            self.log(format!("hybrid picture {name}: {e}"));
        }
        if let Some((h, _)) = self.hybrids.iter_mut().find(|(h, _)| h.name == name) {
            h.state = state;
        }
    }

    fn file_event(&mut self, fe: FileEvent) {
        match fe {
            FileEvent::Progress { .. } => {}
            FileEvent::File { name, data, .. } if hybrid::is_hybrid_name(&name) => {
                self.hybrid_pointer(name, &data);
            }
            FileEvent::File {
                tid,
                name,
                data,
                rs,
            } => {
                let bytes = data.len();
                if let Some(disk) = self.save_file(name, &data, rs) {
                    self.stats.book.saved(&rnei::mot_key(tid), &disk, bytes);
                }
            }
            FileEvent::Bsr(req) => {
                let ours = self
                    .sent
                    .iter()
                    .find(|s| s.tid == req.tid)
                    .map(|s| s.name.clone());
                self.log(format!(
                    "BSR from {}: {} segments{}",
                    self.heard.as_deref().unwrap_or("?"),
                    req.missing.len(),
                    ours.as_ref()
                        .map(|n| format!(" of our {n}"))
                        .unwrap_or_default()
                ));
                let seen = BsrSeen {
                    request: req,
                    from: self.heard.clone(),
                    ours,
                };
                if self.opts.auto_bsr && seen.ours.is_some() {
                    let s = self.last_settings.clone();
                    self.command(Command::SendRepair(seen.request.clone(), s));
                }
                self.bsrs.push(seen);
            }
        }
    }

    fn start_voice(&mut self, s: TxSettings, kind: VoiceKind) {
        if self.job.is_some() {
            self.log("busy transmitting");
            return;
        }
        let (codec, service, ext): (Box<dyn VoiceCodec>, Service, u8) = match kind {
            VoiceKind::Lpc10 => (
                Box::new(hamdrm_voice::easydrf::EasyDrfLpc::new()),
                Service::Audio {
                    coding: AudioCoding::Lpc,
                    text: false,
                },
                0,
            ),
            VoiceKind::Neural => match load_neural() {
                Ok(c) => (
                    c,
                    Service::Audio {
                        coding: AudioCoding::Celp,
                        text: false,
                    },
                    EXT_NEURAL_VOICE,
                ),
                Err(e) => {
                    self.log(format!("neural voice: {e}"));
                    return;
                }
            },
        };
        let o = InputOptions {
            device: self.opts.mic.clone(),
            sample_rate: Some(RATE),
            channels: Some(1),
            ..Default::default()
        };
        let mic = match InputStream::open(&o) {
            Ok(m) if m.format().sample_rate == RATE => m,
            Ok(m) => {
                self.log(format!(
                    "microphone {} runs at {} Hz; 48 kHz needed",
                    m.device_name(),
                    m.format().sample_rate
                ));
                return;
            }
            Err(e) => {
                self.log(format!("microphone: {e}"));
                return;
            }
        };
        let what = format!("voice ({}) from {}", codec.name(), mic.device_name());
        self.last_settings = s.clone();
        let job = TxJob::voice(&s, codec, mic, service, ext, self.opts.mic_gain);
        self.start_job(job, what);
    }

    /// One MSC frame of an audio service: decode and play.
    fn voice_frame(&mut self, bytes: &[u8], coding: AudioCoding, ext: u8) {
        let key = match (coding, ext) {
            (AudioCoding::Lpc, _) => VoiceKey::Lpc10,
            (AudioCoding::Celp, e) if ext_has(e, EXT_NEURAL_VOICE) => VoiceKey::Neural,
            _ => {
                if !self.unsupported_voice_logged {
                    self.unsupported_voice_logged = true;
                    self.log(format!("voice heard in {coding:?} coding: not supported"));
                }
                return;
            }
        };
        if self.rx_voice.as_ref().map(|(k, _)| *k) != Some(key) {
            let codec: Box<dyn VoiceCodec> = match key {
                VoiceKey::Lpc10 => Box::new(hamdrm_voice::easydrf::EasyDrfLpc::new()),
                VoiceKey::Neural => {
                    if self.neural_failed {
                        return;
                    }
                    match load_neural() {
                        Ok(c) => c,
                        Err(e) => {
                            self.neural_failed = true;
                            self.log(format!("neural voice heard, but {e}"));
                            return;
                        }
                    }
                }
            };
            self.log(format!("receiving voice: {}", codec.name()));
            self.voice_view = Some(VoiceView {
                codec: codec.name().into(),
                ..Default::default()
            });
            self.rx_voice = Some((key, codec));
        }
        let bits: Vec<u8> = bytes
            .iter()
            .flat_map(|b| (0..8).rev().map(move |i| (b >> i) & 1))
            .collect();
        let (_, codec) = self.rx_voice.as_mut().expect("set above");
        let out = codec.decode(&bits);
        let view = self.voice_view.get_or_insert_with(Default::default);
        view.active = true;
        let pcm = match out {
            Some(p) => {
                view.good += 1;
                p
            }
            None => {
                view.bad += 1;
                vec![0.0; hamdrm_voice::SAMPLES_PER_FRAME]
            }
        };
        if self.speaker.is_none() && self.opts.speaker.as_deref() != Some("") {
            let o = OutputOptions {
                device: self.opts.speaker.clone(),
                sample_rate: Some(RATE),
                channels: Some(1),
                buffer: Duration::from_secs(3),
                start_threshold: Duration::from_millis(300),
            };
            match OutputStream::open(&o) {
                Ok(s) if s.format().sample_rate == RATE => self.speaker = Some(s),
                Ok(s) => self.log(format!(
                    "speaker {} runs at {} Hz; 48 kHz needed",
                    s.device_name(),
                    s.format().sample_rate
                )),
                Err(e) => self.log(format!("speaker: {e}")),
            }
        }
        if let Some(s) = &mut self.speaker {
            let _ = s.write(&pcm);
        }
    }

    fn publish(&mut self) {
        let (vis, status) = match &self.div {
            Some(d) => {
                let mut vis = d.branches()[d.best_branch()].visuals();
                // The constellation of the combined cells.
                vis.chain.msc = d.last_cells().to_vec();
                (vis, d.status())
            }
            // While SuperHAMDRM groups come, their receiver has the lock (it also
            // holds one where the HamDRM receiver cannot: low SNR, other guards).
            None if self.super_active() => (
                self.sup.receiver().visuals(),
                self.sup.receiver().status().clone(),
            ),
            None => (self.rx.visuals(), self.rx.status().clone()),
        };
        let diversity = self.div.as_ref().map(|d| {
            let st = d.stats();
            let by = &st.frames_by_branches;
            DiversityView {
                branches: d
                    .branches()
                    .iter()
                    .enumerate()
                    .map(|(b, r)| BranchView {
                        name: self.div_names.get(b).cloned().unwrap_or_default(),
                        state: r.status().state,
                        snr_db: st.snr_db[b],
                        share: st.shares[b],
                        frames: st.branch_frames[b],
                        fac_ok: st.branch_fac_ok[b],
                    })
                    .collect(),
                combined: by.iter().skip(2).sum(),
                single: by.get(1).copied().unwrap_or(0),
                lost: by.first().copied().unwrap_or(0),
                fac_rescued: st.fac_rescued,
                paths: match &self.opts.input {
                    Input::Iq { paths, .. } => paths.clone(),
                    _ => Vec::new(),
                },
                speed: match &self.source {
                    Source::Iq { speed, .. } => *speed,
                    _ => 0.0,
                },
                live: matches!(self.source, Source::IqSound(_)),
            }
        });
        let mut objects = Vec::new();
        for o in self.files.objects() {
            let n = o.total.unwrap_or(o.segments.len());
            let name = o.name();
            let lead = o.leading_segments();
            let plain = o.rs_level == 0
                && name.as_deref().is_some_and(|n| {
                    let l = n.to_ascii_lowercase();
                    rsfile::level_of(&l).is_none() && !l.ends_with(".lz") && l != BSR_NAME
                });
            let partial = if plain && !o.delivered && lead > 0 {
                match self.partials.get(&o.tid) {
                    Some((have, data)) if *have == lead => Some(data.clone()),
                    _ => {
                        let data = Arc::new(o.leading_bytes());
                        self.partials.insert(o.tid, (lead, data.clone()));
                        Some(data)
                    }
                }
            } else {
                self.partials.remove(&o.tid);
                None
            };
            objects.push(ObjectView {
                tid: o.tid,
                name,
                received: o.received(),
                total: o.total,
                segments: (0..n)
                    .map(|i| o.segments.get(i).is_some_and(|s| s.is_some()))
                    .collect(),
                done: o.delivered,
                updated: Instant::now(),
                partial,
            });
        }
        // The station stopped: 20 s of audio with no data.
        if self.last_data_s.is_some_and(|t| self.audio_s - t > 20.0) {
            self.last_data_s = None;
            self.stats.book.ended_all();
        }
        for e in self.stats.flush() {
            self.log(format!("statistics file {e}"));
        }
        let report = self.stats.book.rows();
        let mut v = self.view.lock().unwrap_or_else(|e| e.into_inner());
        v.report = report;
        let acquiring = status.state == RxState::Acquisition;
        v.status = status;
        v.diversity = diversity;
        v.chain = vis.chain;
        // The trace comes from the waterfall's high-resolution FFT (2.9 Hz bins).
        for r in &self.new_rows {
            self.wf.average(r);
        }
        v.spectrum_db = self.wf.spectrum_db();
        v.spectrum_bin_hz = waterfall::BIN_HZ;
        v.signal_band_hz = vis.signal_band_hz;
        v.dc_hz = vis.dc_hz;
        for r in self.new_rows.drain(..) {
            v.waterfall.push_back(r);
            v.waterfall_count += 1;
        }
        while v.waterfall.len() > WATERFALL_ROWS {
            v.waterfall.pop_front();
        }
        v.input_db = self.input_db;
        v.objects = objects;
        v.files.clone_from(&self.rx_files);
        v.bsrs.clone_from(&self.bsrs);
        v.hybrids = self.hybrids.iter().map(|(h, _)| h.clone()).collect();
        v.log.clone_from(&self.log);
        v.tx = self.job.as_ref().map(|j| TxView {
            what: j.label().to_string(),
            done_s: j.done_s(),
            total_s: j.total_s(),
        });
        v.ptt = Some(self.ptt.status());
        v.heard.clone_from(&self.heard);
        v.crc_errors = self.files.crc_errors();
        v.msc_cer = self.msc_cer.filter(|_| !acquiring);
        v.voice.clone_from(&self.voice_view);
        v.neural_ready = neural_weights().is_some();
        v.superrx.clone_from(&self.sup_view);
        v.super_sent = self.sup_sent.as_ref().map(|x| SuperSentView {
            sent: usize::from(x.0.lock().unwrap().sent()),
            ..x.1.clone()
        });
    }

    /// A SuperHAMDRM group came in the last 20 s.
    fn super_active(&self) -> bool {
        self.sup_view
            .as_ref()
            .is_some_and(|v| v.last.elapsed() < Duration::from_secs(20))
    }
}

/// The file name without its extension.
fn file_stem(p: &Path) -> String {
    p.file_stem().map_or_else(
        || p.display().to_string(),
        |s| s.to_string_lossy().into_owned(),
    )
}

fn file_name(p: &Path) -> String {
    p.file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("file")
        .to_string()
}

/// `dir/name`, or `dir/name (2).ext` … if it exists with other bytes. A file
/// that is there with the same bytes keeps its name: a carousel sends a file
/// again, and a page finds its pictures by name.
fn unique_path(dir: &Path, name: &str, data: &[u8]) -> PathBuf {
    let same = |p: &Path| {
        std::fs::metadata(p).is_ok_and(|m| m.len() == data.len() as u64)
            && std::fs::read(p).is_ok_and(|d| d == data)
    };
    let p = dir.join(name);
    if !p.exists() || same(&p) {
        return p;
    }
    let (stem, ext) = match name.rsplit_once('.') {
        Some((s, e)) => (s.to_string(), format!(".{e}")),
        None => (name.to_string(), String::new()),
    };
    (2..)
        .map(|i| dir.join(format!("{stem} ({i}){ext}")))
        .find(|p| !p.exists() || same(p))
        .expect("free name")
}

/// Read a WAV of any sample rate as interleaved f32 at 48 kHz, with its channel
/// count (DecDRM's polyphase resampler, channel by channel).
pub fn read_recording(path: &Path) -> Result<(Vec<f32>, usize), String> {
    let mut r = hound::WavReader::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let spec = r.spec();
    let ch = usize::from(spec.channels.max(1));
    let all: Vec<f32> = match spec.sample_format {
        hound::SampleFormat::Float => r.samples::<f32>().filter_map(Result::ok).collect(),
        hound::SampleFormat::Int => {
            let scale = 1.0 / (1u64 << (spec.bits_per_sample - 1)) as f32;
            r.samples::<i32>()
                .filter_map(Result::ok)
                .map(|v| v as f32 * scale)
                .collect()
        }
    };
    if spec.sample_rate == RATE {
        return Ok((all, ch));
    }
    use decdrm_core::Cplx;
    let frames = all.len() / ch;
    let ratio = f64::from(RATE) / f64::from(spec.sample_rate);
    let mut chans: Vec<Vec<Cplx>> = Vec::new();
    for c in 0..ch {
        let x: Vec<Cplx> = (0..frames)
            .map(|i| Cplx::new(f64::from(all[i * ch + c]), 0.0))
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

/// Read a WAV as mono f32 at 48 kHz (any sample rate, channels mixed).
pub fn read_wav(path: &Path) -> Result<Vec<f32>, String> {
    let (all, ch) = read_recording(path)?;
    Ok(all
        .chunks(ch)
        .map(|c| c.iter().sum::<f32>() / ch as f32)
        .collect())
}

/// Local wall-clock time as HH:MM:SS (UTC; no time-zone crate).
fn chrono_hms() -> String {
    let s = SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    format!("{:02}:{:02}:{:02}z", s / 3600 % 24, s / 60 % 60, s % 60)
}

pub use decdsss_audio;
pub use decdsss_rig;

/// Bytes per 400 ms MSC frame for a configuration.
pub fn frame_bytes(msc: &MscConfig) -> usize {
    let map = hamdrm_core::cellmap::CellMap::new(msc.layout);
    hamdrm_core::mlc::MlcParams::for_config(msc, map.msc_cells_per_frame).total_bits() / 8
}

/// Blocks necessary for a file of `size` bytes with a name of `name_len` bytes in a
/// SuperHAMDRM mode, and the air time of the file with its repair blocks, seconds.
pub fn super_estimate(
    s: &TxSettings,
    sup: &SuperSettings,
    size: usize,
    name_len: usize,
) -> Option<(usize, f64)> {
    let (block, _) = sup.block(s)?;
    let len = size + name_len + 5;
    let k = len.div_ceil(superfile::symbol_bytes(len));
    let symbols = k + (k * sup.extra_pct as usize).div_ceil(100);
    let blocks = symbols.div_ceil(superfile::symbols_per_block(len, block).max(1));
    let secs = (sup.groups_for(s, blocks) + sup.depth - 1) as f64 * sup.group_seconds(s)?;
    Some((k, secs + s.msc.layout.mode.frame_seconds()))
}

/// The bytes of file `path` that a SuperHAMDRM transmission carries, for
/// [`super_estimate`]: fewer than the file has if it gets smaller with LZMA2 or
/// PPMd. This compresses the file: keep the result.
pub fn super_packed_size(path: &std::path::Path) -> Option<usize> {
    let data = std::fs::read(path).ok()?;
    let plain = data.len();
    let name = path.file_name()?.to_string_lossy().into_owned();
    let extra = name.len().min(255) + 5;
    let len = SuperFile { name, data }.to_object().len();
    Some(len.saturating_sub(extra).min(plain))
}

/// Rough air time of a file of `size` bytes (lead-in, header, RS overhead included).
pub fn estimate_seconds(s: &TxSettings, size: usize) -> f64 {
    let pl = frame_bytes(&s.msc).saturating_sub(3);
    let seg = pl.saturating_sub(11).max(1);
    let body = match s.rs {
        0 => size,
        r => (size + 7).div_ceil(hamdrm_data::rsfile::data_len(r).unwrap_or(224)) * 255,
    };
    let frames = body.div_ceil(seg) + s.lead_in.min(body.div_ceil(seg)) + 4;
    frames as f64 * 0.4 + 0.4
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum VoiceKey {
    Lpc10,
    Neural,
}

/// The neural-voice weights, if present.
pub fn neural_weights() -> Option<PathBuf> {
    #[cfg(feature = "neural")]
    {
        hamdrm_neural::find_weights()
    }
    #[cfg(not(feature = "neural"))]
    {
        None
    }
}

/// Fetch the neural-voice weights into the per-user models folder.
pub fn download_neural_weights() -> Result<PathBuf, String> {
    #[cfg(feature = "neural")]
    {
        let dir = hamdrm_neural::weight_dirs()
            .into_iter()
            .find(|d| d.ends_with("DecHAMDRM\\models") || d.ends_with("DecHAMDRM/models"))
            .unwrap_or_else(|| PathBuf::from("models"));
        hamdrm_neural::download(&dir)
    }
    #[cfg(not(feature = "neural"))]
    {
        Err("this build has no neural voice".into())
    }
}

fn load_neural() -> Result<Box<dyn VoiceCodec>, String> {
    #[cfg(feature = "neural")]
    {
        let w = hamdrm_neural::find_weights()
            .ok_or("the neural voice weights are missing (Settings → Download, or `dechamdrm models download`)")?;
        Ok(Box::new(hamdrm_neural::MimiVoice::load(&w)?))
    }
    #[cfg(not(feature = "neural"))]
    {
        Err("this build has no neural voice".into())
    }
}
