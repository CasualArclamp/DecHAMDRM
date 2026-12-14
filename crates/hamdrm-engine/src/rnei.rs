// made by CasualArclamp
//! Radiogram pages (RNEI): the `.rnei` file that sets up the transmit side, the
//! page helpers, and the reception statistics that the receivers write.
//!
//! A port of DecDSSS `decdsss-link/src/carousel.rs` (same author). The `.rnei`
//! format is common to DecDSSS and DecHAMDRM: version 2 has a `modem` line, and
//! each program refuses the file of the other modem with a message that names it
//! (`docs/RXSTATS.md`).

use crate::tx::{SuperSettings, TxSettings};
use hamdrm_core::params::{Bandwidth, Guard, Interleave, Layout, Mode, MscConfig, Qam};
use hamdrm_data::rxstats::{self, Meta, StatsBook};
use hamdrm_data::superfile::crc32;
use hamdrm_super::{DEPTHS, LADDER};
use std::path::{Path, PathBuf};

/// A file of a carousel: its name and its bytes.
pub type NamedFile = (String, Vec<u8>);

/// Files in a carousel at most.
pub const MAX_FILES: usize = 64;
/// The longest callsign the FAC label holds.
pub const MAX_CALL: usize = 9;

/// The first line of a version 2 `.rnei` file (both modems).
const MAGIC: &str = "RNEI 2";
/// The first line of a version 1 file: DecDSSS only.
const MAGIC_DECDSSS_1: &str = "DECDSSS-RNEI 1";
/// The value of the `modem` line for this program.
pub const MODEM: &str = "hamdrm";

/// A `.rnei` file: the files of a carousel and the settings to send them with.
///
/// The file is text lines, an empty line, then the bytes of the files one after
/// the other:
///
/// ```text
/// RNEI 2
/// modem=hamdrm
/// call=RNEI
/// ofdm=B
/// bandwidth=4k
/// super=3
/// guard=standard
/// depth=2
/// extra=20
/// qam=4
/// protection=1
/// interleave=long
/// rs=4
/// repeat=2
/// wfid=0
/// file=6227 1a2b3c4d RNEI31.html
/// file=8777 99aabbcc RNEI31-1.jpg
///
/// (6227 bytes, then 8777 bytes)
/// ```
///
/// `super=off` sends HamDRM (EasyPal, EasyDRF and QSSTV receive it) with `qam`,
/// `protection`, `interleave` and `rs`. A `super` mode (index in the ladder) sends
/// SuperHAMDRM with `guard`, `depth` and `extra`. A `file` line has the length,
/// the CRC-32 (hexadecimal) and the name. A line with a key this version does not
/// know is ignored.
#[derive(Clone, Debug, PartialEq)]
pub struct Bundle {
    pub call: String,
    /// Numerology A, B or E (standard guard interval).
    pub ofdm: Mode,
    pub bandwidth: Bandwidth,
    /// SuperHAMDRM mode (index in `LADDER`), or `None` for HamDRM.
    pub sup: Option<usize>,
    pub guard: Guard,
    /// SuperHAMDRM interleaver depth, groups.
    pub depth: usize,
    /// SuperHAMDRM repair blocks in each pass, percent of the file.
    pub extra: u32,
    /// HamDRM settings.
    pub qam: Qam,
    pub protection: u8,
    pub interleave: Interleave,
    pub rs: u8,
    /// Passes (rounds of the carousel).
    pub repeat: usize,
    /// Write the callsign on the waterfall first.
    pub wfid: bool,
    /// Name and bytes of each file, the page first.
    pub files: Vec<(String, Vec<u8>)>,
}

impl Bundle {
    /// The settings for RNEI: SuperHAMDRM mode 3 on the 4 kHz layout, mode B,
    /// two passes (Rory, 2026-12-14).
    pub fn rnei(files: Vec<(String, Vec<u8>)>) -> Bundle {
        let sup = SuperSettings::default();
        Bundle {
            call: "RNEI".into(),
            ofdm: Mode::B,
            bandwidth: Bandwidth::Four,
            sup: Some(sup.mode),
            guard: sup.guard,
            depth: sup.depth,
            extra: sup.extra_pct,
            qam: Qam::Qam4,
            protection: 1,
            interleave: Interleave::Long,
            rs: 4,
            repeat: 2,
            wfid: false,
            files,
        }
    }

    /// True if `bytes` start as a `.rnei` file of either modem does.
    pub fn is_bundle(bytes: &[u8]) -> bool {
        bytes.starts_with(MAGIC.as_bytes()) || bytes.starts_with(MAGIC_DECDSSS_1.as_bytes())
    }

    /// Checks the settings, as the transmitter will.
    pub fn check(&self) -> Result<(), String> {
        if self.call.is_empty()
            || self.call.chars().count() > MAX_CALL
            || !self.call.chars().all(|c| c.is_ascii_graphic())
        {
            return Err(format!(
                "{:?} is not a callsign this modem can send (1 to {MAX_CALL} characters)",
                self.call
            ));
        }
        match self.sup {
            Some(m) => {
                if m >= LADDER.len() {
                    return Err(format!("super must be 0 to {}", LADDER.len() - 1));
                }
                if !DEPTHS.contains(&self.depth) {
                    return Err(format!("depth must be one of {DEPTHS:?}"));
                }
                if self.ofdm.with_guard(self.guard).is_none() {
                    return Err(format!(
                        "mode {} has no guard interval {}",
                        self.ofdm,
                        guard_name(self.guard)
                    ));
                }
            }
            None => {
                if self.bandwidth == Bandwidth::Four {
                    return Err("the 4 kHz layout is for SuperHAMDRM only".into());
                }
                if self.rs > 4 || self.protection > 1 {
                    return Err("rs is 0 to 4, protection 0 or 1".into());
                }
            }
        }
        if self.files.is_empty() || self.files.len() > MAX_FILES {
            return Err(format!("a .rnei file has 1 to {MAX_FILES} files"));
        }
        for (name, _) in &self.files {
            if name.is_empty() || name.len() > 200 || name.contains(['\n', '\r', '/', '\\']) {
                return Err(format!("{name:?} is not a file name a .rnei file can hold"));
            }
        }
        Ok(())
    }

    /// The bytes of the `.rnei` file.
    pub fn write(&self) -> Vec<u8> {
        let mut head = format!(
            "{MAGIC}\nmodem={MODEM}\ncall={}\nofdm={}\nbandwidth={}\nsuper={}\nguard={}\n\
             depth={}\nextra={}\nqam={}\nprotection={}\ninterleave={}\nrs={}\nrepeat={}\nwfid={}\n",
            self.call,
            self.ofdm,
            bandwidth_name(self.bandwidth),
            self.sup.map_or("off".to_string(), |m| m.to_string()),
            guard_name(self.guard),
            self.depth,
            self.extra,
            qam_bits(self.qam),
            self.protection,
            if self.interleave == Interleave::Long {
                "long"
            } else {
                "short"
            },
            self.rs,
            self.repeat,
            u8::from(self.wfid),
        );
        for (name, data) in &self.files {
            head.push_str(&format!("file={} {:08x} {name}\n", data.len(), crc32(data)));
        }
        head.push('\n');
        let mut out = head.into_bytes();
        for (_, data) in &self.files {
            out.extend_from_slice(data);
        }
        out
    }

    /// Reads a `.rnei` file. An error says what is wrong with it.
    pub fn read(bytes: &[u8]) -> Result<Bundle, String> {
        if bytes.starts_with(MAGIC_DECDSSS_1.as_bytes()) {
            return Err(for_other_modem("decdsss"));
        }
        if !bytes.starts_with(MAGIC.as_bytes()) {
            return Err("not a .rnei file (or a newer version of one)".into());
        }
        // The header ends at the first empty line.
        let end = bytes
            .windows(2)
            .position(|w| w == b"\n\n")
            .ok_or("the .rnei file has no end of its header")?;
        let head = std::str::from_utf8(&bytes[..end]).map_err(|_| "the header is not text")?;
        let modem = head
            .lines()
            .find_map(|l| l.strip_prefix("modem="))
            .unwrap_or("");
        if modem != MODEM {
            return Err(for_other_modem(modem));
        }
        let mut b = Bundle::rnei(Vec::new());
        let mut body = &bytes[end + 2..];
        for line in head.lines().skip(1) {
            let Some((key, value)) = line.split_once('=') else {
                continue;
            };
            let bad = || format!("the .rnei file has a bad line: {line:?}");
            let num = |v: &str| v.parse::<usize>().map_err(|_| bad());
            match key {
                "call" => b.call = value.to_string(),
                "ofdm" => {
                    b.ofdm = Mode::ALL
                        .into_iter()
                        .find(|m| m.to_string().eq_ignore_ascii_case(value))
                        .ok_or_else(bad)?
                }
                "bandwidth" => b.bandwidth = parse_bandwidth(value).ok_or_else(bad)?,
                "super" => {
                    b.sup = match value {
                        "off" => None,
                        v => Some(num(v)?),
                    }
                }
                "guard" => b.guard = parse_guard(value).ok_or_else(bad)?,
                "depth" => b.depth = num(value)?,
                "extra" => b.extra = num(value)?.min(400) as u32,
                "qam" => {
                    b.qam = match value {
                        "4" => Qam::Qam4,
                        "16" => Qam::Qam16,
                        "64" => Qam::Qam64,
                        _ => return Err(bad()),
                    }
                }
                "protection" => b.protection = num(value)?.min(9) as u8,
                "interleave" => {
                    b.interleave = match value {
                        "long" => Interleave::Long,
                        "short" => Interleave::Short,
                        _ => return Err(bad()),
                    }
                }
                "rs" => b.rs = num(value)?.min(9) as u8,
                "repeat" => b.repeat = num(value)?.clamp(1, 16),
                "wfid" => b.wfid = value == "1",
                "file" => {
                    let mut parts = value.splitn(3, ' ');
                    let len: usize = parts.next().and_then(|v| v.parse().ok()).ok_or_else(bad)?;
                    let crc = parts
                        .next()
                        .and_then(|v| u32::from_str_radix(v, 16).ok())
                        .ok_or_else(bad)?;
                    let name = parts.next().ok_or_else(bad)?;
                    if body.len() < len {
                        return Err(format!("the .rnei file is cut short in {name}"));
                    }
                    let (data, rest) = body.split_at(len);
                    if crc32(data) != crc {
                        return Err(format!("the .rnei file is damaged in {name}"));
                    }
                    b.files.push((name.to_string(), data.to_vec()));
                    body = rest;
                }
                _ => {}
            }
        }
        b.check()?;
        Ok(b)
    }

    /// The transmit settings. The level and the audio frequency come from `base`
    /// (the station's own settings); the rest from the file.
    pub fn settings(&self, base: &TxSettings) -> (TxSettings, Option<SuperSettings>) {
        let s = TxSettings {
            msc: MscConfig {
                layout: Layout::new(self.ofdm, self.bandwidth),
                qam: self.qam,
                protection: self.protection,
                interleave: self.interleave,
            },
            call: self.call.clone(),
            rs: if self.sup.is_some() { 0 } else { self.rs },
            ..base.clone()
        };
        let sup = self.sup.map(|mode| SuperSettings {
            mode,
            guard: self.guard,
            extra_pct: self.extra,
            depth: self.depth,
            ..SuperSettings::default()
        });
        (s, sup)
    }

    /// The bundle with the settings of a transmit panel: `s` and `sup` (`None`:
    /// HamDRM). The files and the passes stay.
    pub fn with_settings(&self, s: &TxSettings, sup: Option<&SuperSettings>) -> Bundle {
        let mut b = self.clone();
        b.call = s.call.clone();
        b.ofdm = s
            .msc
            .layout
            .mode
            .with_guard(Guard::Standard)
            .unwrap_or(s.msc.layout.mode);
        b.bandwidth = s.msc.layout.bandwidth;
        b.sup = sup.map(|x| x.mode);
        // The settings of the other kind stay as they were in the file.
        match sup {
            Some(x) => {
                b.guard = x.guard;
                b.depth = x.depth;
                b.extra = x.extra_pct;
            }
            None => {
                b.qam = s.msc.qam;
                b.protection = s.msc.protection;
                b.interleave = s.msc.interleave;
                b.rs = s.rs;
            }
        }
        b
    }

    /// A short line that names the settings, for a list or a log.
    pub fn summary(&self) -> String {
        match self.sup {
            Some(m) => format!(
                "{} Super {m} ({}), {}, guard {}, depth {}, +{} %, {} passes",
                self.call,
                LADDER[m],
                self.bandwidth,
                guard_name(self.guard),
                self.depth,
                self.extra,
                self.repeat
            ),
            None => format!(
                "{} HamDRM {} {} {} prot {}{}, RS{}, {} passes",
                self.call,
                self.ofdm,
                self.bandwidth,
                self.qam,
                self.protection,
                if self.interleave == Interleave::Long {
                    " long"
                } else {
                    ""
                },
                self.rs,
                self.repeat
            ),
        }
    }

    /// Seconds on the air of one pass of each file, in order, and of the whole
    /// carousel (all passes, with the lead-in). `None` if the layout cannot carry
    /// the mode.
    pub fn timeline(&self) -> Option<(Vec<f64>, f64)> {
        let (s, sup) = self.settings(&TxSettings::default());
        match sup {
            Some(sup) => {
                let group = sup.group_seconds(&s)?;
                let per = self
                    .files
                    .iter()
                    .map(|(n, d)| {
                        let groups = super_pass_groups(&s, &sup, n, d)?;
                        Some(groups as f64 * group)
                    })
                    .collect::<Option<Vec<f64>>>()?;
                // The tune and the lead-in group at the start, the interleaver
                // tail at the end.
                let fixed = (1 + sup.depth) as f64 * group + s.msc.layout.mode.frame_seconds();
                let total = per.iter().sum::<f64>() * self.repeat as f64 + fixed;
                Some((per, total))
            }
            None => {
                let per: Vec<f64> = self
                    .files
                    .iter()
                    .map(|(_, d)| {
                        let no_lead = TxSettings {
                            lead_in: 0,
                            ..s.clone()
                        };
                        crate::estimate_seconds(&no_lead, d.len())
                    })
                    .collect();
                let lead = crate::estimate_seconds(&s, 1)
                    - crate::estimate_seconds(
                        &TxSettings {
                            lead_in: 0,
                            ..s.clone()
                        },
                        1,
                    );
                let total = per.iter().sum::<f64>() * self.repeat as f64 + lead;
                Some((per, total))
            }
        }
    }
}

/// Groups of one pass of a file in a SuperHAMDRM carousel: its symbols and
/// `extra_pct` repair symbols. `None` if the file is too large or the layout
/// cannot carry the mode.
pub fn super_pass_groups(
    s: &TxSettings,
    sup: &SuperSettings,
    name: &str,
    data: &[u8],
) -> Option<usize> {
    let (block, per_group) = sup.block(s)?;
    let len = hamdrm_data::superfile::SuperFile {
        name: name.to_string(),
        data: data.to_vec(),
    }
    .to_object()
    .len();
    if len > hamdrm_data::superfile::MAX_OBJECT {
        return None;
    }
    let k = len.div_ceil(hamdrm_data::superfile::symbol_bytes(len));
    let symbols = k + (k * sup.extra_pct as usize).div_ceil(100);
    let blocks = symbols.div_ceil(hamdrm_data::superfile::symbols_per_block(len, block).max(1));
    Some(blocks.div_ceil(per_group.max(1)))
}

fn for_other_modem(modem: &str) -> String {
    match modem {
        "decdsss" => "this .rnei file is for DecDSSS, not DecHAMDRM: open it in DecDSSS, \
                      or make a new one for DecHAMDRM"
            .into(),
        "" => "the .rnei file does not say its modem".into(),
        m => format!("this .rnei file is for the modem {m:?}, not DecHAMDRM"),
    }
}

/// `4k`, `wide` (2.5 kHz) or `narrow` (2.3 kHz).
pub fn bandwidth_name(b: Bandwidth) -> &'static str {
    match b {
        Bandwidth::Narrow => "narrow",
        Bandwidth::Wide => "wide",
        Bandwidth::Four => "4k",
    }
}

pub fn parse_bandwidth(v: &str) -> Option<Bandwidth> {
    match v.to_ascii_lowercase().as_str() {
        "narrow" | "2.3" => Some(Bandwidth::Narrow),
        "wide" | "2.5" => Some(Bandwidth::Wide),
        "4k" | "4" | "four" => Some(Bandwidth::Four),
        _ => None,
    }
}

/// `standard`, `1/4`, `1/8`, `1/16` or `1/32`.
pub fn guard_name(g: Guard) -> String {
    match g.ratio() {
        Some((n, d)) => format!("{n}/{d}"),
        None => "standard".into(),
    }
}

pub fn parse_guard(v: &str) -> Option<Guard> {
    Guard::ALL.into_iter().find(|&g| guard_name(g) == v)
}

fn qam_bits(q: Qam) -> u32 {
    match q {
        Qam::Qam4 => 4,
        Qam::Qam16 => 16,
        Qam::Qam64 => 64,
    }
}

/// The files beside `page` that the page names, in the order it names them: its
/// pictures. The statistics files that a receiver wrote there (`.js`) are left
/// out.
pub fn pictures_of(page: &Path) -> std::io::Result<Vec<PathBuf>> {
    let folder = page
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let name = page
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_default();
    let text = std::fs::read(page)?;
    let beside: Vec<String> = std::fs::read_dir(folder)?
        .filter_map(|e| e.ok())
        .filter(|e| e.file_type().is_ok_and(|t| t.is_file()))
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .collect();
    Ok(named_in_page(&name, &text, &beside)
        .into_iter()
        .filter(|n| {
            let l = n.to_ascii_lowercase();
            !l.ends_with(".js") && !l.ends_with(".rnei")
        })
        .map(|n| folder.join(n))
        .collect())
}

/// The names of files in `folder` that the text of `page` names, in the order
/// the page names them: the pictures of a radiogram page. `folder` is the list
/// of file names beside the page; the page itself is left out.
pub fn named_in_page(page_name: &str, page: &[u8], folder: &[String]) -> Vec<String> {
    let text = String::from_utf8_lossy(page);
    let mut found: Vec<(usize, &String)> = folder
        .iter()
        .filter(|n| n.as_str() != page_name && n.contains('.'))
        .filter_map(|n| text.find(n.as_str()).map(|at| (at, n)))
        .collect();
    found.sort();
    found.into_iter().map(|(_, n)| n.clone()).collect()
}

/// The start value of the reception statistics, as a radiogram page has it in
/// its first script (EasyDRF, DecDSSS and DecHAMDRM write the same object to
/// `NAME.js`).
const FIRST_STATS: &[u8] =
    b"<script id=snr>data00={ok:0,SNRav:0,SNRmax:0,ts:0,gs:0,ps:0};</script>";

/// Repairs a radiogram page that was saved from a browser ("Save page as").
///
/// A radiogram page starts with a script that gives `data00` its first value.
/// The page then puts a script that loads `NAME.js` in the place of that one, so
/// the copy that a browser saves has no first value. Its script then stops with
/// an error at the first read of `data00`, and nothing on the page moves.
///
/// Returns the page with the first value put back (after the doctype), and
/// without the script tag that the browser saved in its place. `None` if the
/// page does not read `data00`, or gives it a value itself.
pub fn repair_page(page: &[u8]) -> Option<Vec<u8>> {
    let has = |what: &[u8]| page.windows(what.len()).any(|w| w == what);
    if !has(b"data00.") || has(b"data00=") || has(b"data00 =") {
        return None;
    }
    // After the doctype, so the browser does not go to its quirks mode.
    let lower: Vec<u8> = page.iter().take(64).map(u8::to_ascii_lowercase).collect();
    let at = if lower.starts_with(b"<!doctype") {
        page.iter().position(|&b| b == b'>').map_or(0, |i| i + 1)
    } else {
        0
    };
    let mut out = page[..at].to_vec();
    out.extend_from_slice(FIRST_STATS);
    // The tag the browser saved: <script id="snr" src="OLDNAME.js?v=..."></script>.
    let rest = &page[at..];
    const OPEN: &[u8] = b"<script id=\"snr\" src=\"";
    const CLOSE: &[u8] = b"</script>";
    let stale = rest
        .windows(OPEN.len())
        .position(|w| w == OPEN)
        .and_then(|a| {
            let end = rest[a..].windows(CLOSE.len()).position(|w| w == CLOSE)?;
            // Only a tag with nothing in it (a short one) is that tag.
            (end < 300).then_some((a, a + end + CLOSE.len()))
        });
    match stale {
        Some((a, b)) => {
            out.extend_from_slice(&rest[..a]);
            out.extend_from_slice(&rest[b..]);
        }
        None => out.extend_from_slice(rest),
    }
    Some(out)
}

/// A page and the pictures it names, read from disk, the page repaired if it
/// was saved from a browser: the files of a new bundle. The second value tells
/// if the page was repaired.
pub fn read_page_and_pictures(page: &Path, scan: bool) -> Result<(Vec<NamedFile>, bool), String> {
    let read = |p: &Path| -> Result<(String, Vec<u8>), String> {
        let data = std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()))?;
        let name = p
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_else(|| "file".into());
        Ok((name, data))
    };
    let (name, data) = read(page)?;
    let (data, repaired) = match repair_page(&data) {
        Some(d) => (d, true),
        None => (data, false),
    };
    let mut files = vec![(name, data)];
    if scan {
        for p in pictures_of(page).map_err(|e| format!("{}: {e}", page.display()))? {
            files.push(read(&p)?);
        }
    }
    Ok((files, repaired))
}

/// SNR (in 2.5 kHz) at which 99 % of MSC frames decode over AWGN, and whether
/// the number is a measurement (moved here from the window's receiver card;
/// `docs/DESIGN.md`, milestone 3).
pub fn needed_snr(c: &MscConfig) -> (f64, bool) {
    let b = c.layout.mode == Mode::B;
    match (c.qam, c.protection) {
        // 4-QAM low is the HamDRM standard code (3/5); normal is our rate 1/2.
        (Qam::Qam4, 0) => (QAM4_HALF_SNR, QAM4_HALF_MEASURED && b),
        (Qam::Qam4, _) => (6.0, b),
        (Qam::Qam16, 0) => (if b { 10.0 } else { 9.5 }, true),
        (Qam::Qam16, _) => (11.5, b),
        (Qam::Qam64, 0) => (15.0, b),
        (Qam::Qam64, _) => (16.5, false),
    }
}

/// 4-QAM rate 1/2 (ours): threshold in mode B 2.5 kHz, and whether it was measured.
const QAM4_HALF_SNR: f64 = 5.0;
const QAM4_HALF_MEASURED: bool = true;

/// What the statistics say of a HamDRM signal.
pub fn hamdrm_meta(call: &str, c: &MscConfig, rs: Option<&str>) -> Meta {
    Meta {
        call: call.to_string(),
        mode: format!(
            "{} {} {} {}{}{}",
            c.layout.mode,
            c.layout.bandwidth,
            c.qam,
            if c.protection == 0 { "normal" } else { "low" },
            if c.interleave == Interleave::Long {
                " long"
            } else {
                ""
            },
            rs.map_or(String::new(), |r| format!(" {r}"))
        ),
        band: c.layout.bandwidth.to_string(),
        bitrate: crate::frame_bytes(c) as f64 * 8.0 / 0.4,
        needs_db: Some(needed_snr(c)),
    }
}

/// What the statistics say of a SuperHAMDRM signal in ladder mode `mode`.
pub fn super_meta(call: &str, mode: usize, layout: Layout) -> Meta {
    let mode = mode.min(LADDER.len() - 1);
    let s = TxSettings {
        msc: MscConfig {
            layout,
            ..MscConfig::default_picture()
        },
        ..TxSettings::default()
    };
    let sup = SuperSettings {
        mode,
        guard: layout.mode.guard(),
        ..SuperSettings::default()
    };
    let bitrate = match (sup.block(&s), sup.group_seconds(&s)) {
        (Some((bytes, blocks)), Some(secs)) => (bytes * blocks * 8) as f64 / secs,
        _ => 0.0,
    };
    Meta {
        call: call.to_string(),
        mode: format!("Super {mode} ({})", LADDER[mode]),
        band: layout.bandwidth.to_string(),
        bitrate,
        // Mode 5 is the one threshold that was not measured.
        needs_db: Some((crate::threshold_db(mode, layout), mode != 5)),
    }
}

/// The statistics of a receiver and the folder they go to.
pub struct StatsKeeper {
    pub book: StatsBook,
    dir: PathBuf,
}

impl StatsKeeper {
    pub fn new(dir: &Path) -> StatsKeeper {
        StatsKeeper {
            book: StatsBook::new(&format!("DecHAMDRM {}", env!("CARGO_PKG_VERSION"))),
            dir: dir.to_path_buf(),
        }
    }

    /// The statistics of HamDRM object `tid` (named `name` on the air) after a
    /// new segment, at `t` seconds of audio. `status` is that of the receiver.
    pub fn mot(
        &mut self,
        files: &hamdrm_data::receive::FileReceiver,
        tid: u16,
        name: &str,
        call: &str,
        status: &hamdrm_core::rx::RxStatus,
        t: f64,
    ) {
        let (Some(o), Some(msc)) = (files.object(tid), status.msc) else {
            return;
        };
        let n = o.total.unwrap_or(o.segments.len());
        let received: Vec<bool> = (0..n)
            .map(|i| o.segments.get(i).is_some_and(|s| s.is_some()))
            .collect();
        let level = hamdrm_data::rsfile::level_of(&name.to_ascii_lowercase());
        let rs = level.map(|l| format!("RS{l}"));
        let meta = hamdrm_meta(call, &msc, rs.as_deref());
        let key = mot_key(tid);
        self.book
            .segments(&key, &meta, t, "", status.snr_db, &received, o.total);
        // The RS code is systematic: the data bytes are the first k/255 of the
        // interleaved body (`hamdrm_data::rsfile`).
        if let Some(k) = level.and_then(hamdrm_data::rsfile::data_len) {
            self.book.data_share(&key, k as f64 / 255.0);
        }
        self.book.named(&key, name);
    }

    /// Writes the JavaScript files that changed. Returns the errors as text.
    pub fn flush(&mut self) -> Vec<String> {
        let written = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        let files = self.book.take_dirty(written);
        if files.is_empty() {
            return Vec::new();
        }
        let _ = std::fs::create_dir_all(&self.dir);
        files
            .iter()
            .filter_map(|(name, text)| {
                rxstats::write_js(&self.dir, name, text)
                    .err()
                    .map(|e| format!("{name}: {e}"))
            })
            .collect()
    }
}

/// The key of a HamDRM object in the statistics.
pub fn mot_key(tid: u16) -> String {
    format!("mot {tid}")
}

/// The key of a SuperHAMDRM transfer in the statistics.
pub fn super_key(k: hamdrm_data::superfile::Key) -> String {
    format!("super {} {}", k.id, k.object_len)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn files() -> Vec<(String, Vec<u8>)> {
        vec![
            ("RNEI01.html".into(), b"<p>RNEI01-1.jpg</p>".repeat(90)),
            (
                "RNEI01-1.jpg".into(),
                (0..5000u32).map(|i| (i * 131 % 251) as u8).collect(),
            ),
        ]
    }

    #[test]
    fn a_bundle_comes_back_as_it_went() {
        for b in [
            Bundle::rnei(files()),
            Bundle {
                sup: None,
                bandwidth: Bandwidth::Wide,
                wfid: true,
                ..Bundle::rnei(files())
            },
            Bundle {
                guard: Guard::Eighth,
                depth: 4,
                extra: 50,
                ..Bundle::rnei(files())
            },
        ] {
            b.check().unwrap();
            let bytes = b.write();
            assert!(Bundle::is_bundle(&bytes));
            assert_eq!(Bundle::read(&bytes).unwrap(), b);
        }
        let bytes = Bundle::rnei(files()).write();
        let text = String::from_utf8_lossy(&bytes[..200]);
        assert!(
            text.starts_with("RNEI 2\nmodem=hamdrm\ncall=RNEI\nofdm=B\nbandwidth=4k\nsuper=3\n")
        );
        // Damage, a short file.
        let mut bad = bytes.clone();
        let n = bad.len();
        bad[n - 5] ^= 1;
        assert!(Bundle::read(&bad).unwrap_err().contains("damaged"));
        assert!(
            Bundle::read(&bytes[..n - 10])
                .unwrap_err()
                .contains("cut short")
        );
        assert!(Bundle::read(b"<html>").is_err());
    }

    #[test]
    fn a_bundle_of_decdsss_is_refused_with_its_name() {
        let v1 = b"DECDSSS-RNEI 1\ncall=RNEI\n\n";
        assert!(Bundle::is_bundle(v1));
        assert!(Bundle::read(v1).unwrap_err().contains("for DecDSSS"));
        let v2 = b"RNEI 2\nmodem=decdsss\ncall=RNEI\n\n";
        assert!(Bundle::read(v2).unwrap_err().contains("for DecDSSS"));
    }

    #[test]
    fn a_bundle_refuses_bad_settings() {
        let mut b = Bundle::rnei(files());
        b.call = "TOOLONGCALL".into();
        assert!(b.check().is_err());
        b.call = "RNEI".into();
        b.sup = None;
        assert!(b.check().unwrap_err().contains("4 kHz"));
        b.bandwidth = Bandwidth::Wide;
        assert!(b.check().is_ok());
        b.files[0].0 = "a/b.html".into();
        assert!(b.check().is_err());
    }

    #[test]
    fn the_settings_go_to_the_transmitter() {
        let b = Bundle::rnei(files());
        let base = TxSettings {
            rms: 0.1,
            dc_freq: 400.0,
            ..TxSettings::default()
        };
        let (s, sup) = b.settings(&base);
        assert_eq!(s.call, "RNEI");
        assert_eq!(s.msc.layout.bandwidth, Bandwidth::Four);
        assert_eq!((s.rms, s.dc_freq), (0.1, 400.0));
        assert_eq!(sup.unwrap().mode, 3);
        assert_eq!(b.with_settings(&s, sup.as_ref()), b);
        let (per, total) = b.timeline().unwrap();
        assert_eq!(per.len(), 2);
        assert!(total > 2.0 * per.iter().sum::<f64>(), "{per:?} {total}");
    }

    #[test]
    fn a_page_saved_from_a_browser_gets_its_first_value_back() {
        let saved = b"<!DOCTYPE html>\n<html><script>var p=data00.gs;</script>\
            <script id=\"snr\" src=\"RNEI-RRR31.js?v=1796814650095\"></script></body></html>";
        let fixed = repair_page(saved).unwrap();
        let text = String::from_utf8(fixed.clone()).unwrap();
        assert!(text.starts_with("<!DOCTYPE html><script id=snr>data00={ok:0,"));
        assert!(!text.contains("RNEI-RRR31.js"));
        assert!(text.ends_with("</script></body></html>"));
        assert_eq!(repair_page(&fixed), None);
        assert_eq!(repair_page(b"<html><p>no numbers</p></html>"), None);
    }

    #[test]
    fn the_pictures_of_a_page_are_found_by_name() {
        let folder: Vec<String> = ["b.jpg", "page.html", "a.jpg", "other.png", "notes"]
            .iter()
            .map(|s| s.to_string())
            .collect();
        let page = br#"<img src="a.jpg"> var PICS=["b.jpg"]; notes"#;
        assert_eq!(
            named_in_page("page.html", page, &folder),
            ["a.jpg", "b.jpg"]
        );
    }

    #[test]
    fn meta_names_the_mode() {
        let m = super_meta("RNEI", 3, Layout::new(Mode::B, Bandwidth::Four));
        assert!(m.mode.starts_with("Super 3 ("), "{}", m.mode);
        assert_eq!(m.band, "4 kHz");
        assert!(m.bitrate > 500.0, "{}", m.bitrate);
        let h = hamdrm_meta("RNEI", &MscConfig::default_picture(), Some("RS4"));
        assert!(h.mode.ends_with(" RS4"), "{}", h.mode);
    }
}
