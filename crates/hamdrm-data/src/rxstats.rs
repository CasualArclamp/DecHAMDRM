// made by CasualArclamp
//! Reception statistics for a radiogram page: a JavaScript file beside the
//! received file, which the page loads and shows.
//!
//! The idea and the first object are from EasyDRF by Daz Man (`Logging.cpp`,
//! GPL-2.0-or-later, <https://github.com/DazDSP/EasyDRF>). EasyDRF writes
//! `data00={ok:..,SNRav:..,SNRmax:..,ts:..,gs:..,ps:..};` to `NAME.js` while a
//! file named `RNEI…`, `RCAR…` or `SWRG…` arrives. The HTML pages of the RNEI-RRR
//! broadcasts load that file once a second and print the numbers. No code is
//! copied: the file-name rule and the line are written again here, so those
//! pages work with DecHAMDRM with no change.
//!
//! The module is a port of DecDSSS `decdsss-link/src/rxstats.rs` (same author).
//! The second object in the file is `dechamdrmNN`. It has the same fields as the
//! `decdsssNN` object of DecDSSS where the two modems have the same quantity, so
//! one radiogram page can read either (`docs/RXSTATS.md`).
//!
//! The units of a transfer are of two kinds:
//!
//! - HamDRM (MOT): the body segments of the object. Their numbers are known, so
//!   a segment that did not come below the newest one is lost.
//! - SuperHAMDRM (fountain code): the blocks in the order they came. A block has
//!   no fixed place in the file; any good blocks rebuild it.
//!
//! A [`StatsBook`] has no clock and writes no file by itself. The program gives
//! it the events and writes what [`StatsBook::take_dirty`] returns.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::path::Path;

/// Objects in one file at most (EasyDRF: `DMobjectnum` is 0 to 29).
pub const MAX_OBJECTS: usize = 30;
/// Points of history kept for one transfer. The oldest go first.
const HISTORY_MAX: usize = 4000;

/// Where the statistics of a file go.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Target {
    /// Name of the JavaScript file.
    pub js: String,
    /// Which object in it: `data00` is 0.
    pub index: usize,
    /// Objects the file always has (1, or 21 for a `SWRG` set).
    pub count: usize,
}

/// The EasyDRF rule. A file gets statistics only if its name starts with `RNEI`,
/// `RCAR` or `SWRG` (capitals):
///
/// - `RNEI31.html` and `RCAR-x.htm` write `data00` to the same name with `.js`
///   (the page loads the file that has its own name). The name on the air of a
///   Reed-Solomon coded file (`RNEI31.rs4`) has the same stem;
/// - `SWRG-123-07.jpg` is object 7 of `SWRG-123.js`, which always has `data00` to
///   `data20`.
///
/// A last `.lz` (EasyDRF's compression) does not count as part of the name.
pub fn target(name: &str) -> Option<Target> {
    let name = match name.len().checked_sub(3) {
        Some(n) if name.is_char_boundary(n) && name[n..].eq_ignore_ascii_case(".lz") => &name[..n],
        _ => name,
    };
    if name.starts_with("SWRG") {
        let dash = name.rfind('-')?;
        // Two digits follow the last dash; a character that is not a digit is 0.
        let digit = |i: usize| {
            name.as_bytes()
                .get(dash + i)
                .map_or(0, |b| usize::from(b.saturating_sub(b'0').min(9)))
        };
        let index = digit(1) * 10 + digit(2);
        (dash > 0 && index < MAX_OBJECTS).then(|| Target {
            js: format!("{}.js", &name[..dash]),
            index,
            count: 21,
        })
    } else if name.starts_with("RNEI") || name.starts_with("RCAR") {
        let dot = name.rfind('.')?;
        Some(Target {
            js: format!("{}.js", &name[..dot]),
            index: 0,
            count: 1,
        })
    } else {
        None
    }
}

/// What is known of one unit (a segment or a block).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Unit {
    /// It has not come.
    Waiting,
    Good,
    /// It came and did not decode (a block), or a later one came and it did not
    /// (a segment).
    Lost,
}

/// The two kinds of transfer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// HamDRM MOT body segments.
    Segments,
    /// SuperHAMDRM blocks.
    Blocks,
}

/// What the receiver knows of the signal of a transfer.
#[derive(Clone, Debug, PartialEq)]
pub struct Meta {
    /// The station label from the FAC.
    pub call: String,
    /// The mode as text, for example `B 2.5 kHz 4-QAM low long` or
    /// `Super 3 (QPSK 1/2)`.
    pub mode: String,
    /// The bandwidth as text, for example `4 kHz`.
    pub band: String,
    /// Information rate, bit/s.
    pub bitrate: f64,
    /// SNR (2.5 kHz) that the mode needs, dB, and whether that is a measurement.
    pub needs_db: Option<(f64, bool)>,
}

/// One update as it was received.
#[derive(Clone, Debug)]
struct Point {
    t: f64,
    source: usize,
    snr_db: Option<f64>,
    good: usize,
    lost: usize,
}

struct Session {
    kind: Kind,
    meta: Meta,
    units: Vec<Unit>,
    /// Units in the transfer, if it is known (segments: from the last one).
    total: Option<usize>,
    /// Units that rebuild the file (blocks: at the mode of the transfer;
    /// segments: the data segments, the first ones).
    need: usize,
    /// Segments: the share of them that is data (the rest is Reed-Solomon
    /// parity), 1 without a code.
    data_share: f64,
    /// One past the newest unit.
    pos: usize,
    /// The name on the air, then the name on disk.
    name: Option<String>,
    saved: bool,
    /// Units that had not come (segments) or were lost (blocks) when the file
    /// was complete: the code made them again.
    rebuilt: usize,
    /// Blocks: the units before this one were in the file when it was complete.
    saved_at: usize,
    bytes: usize,
    ended: bool,
    sources: Vec<String>,
    history: Vec<Point>,
    snr_n: usize,
    snr_sum_db: f64,
    snr_max_db: f64,
    snr_min_db: f64,
    first_t: f64,
    last_t: f64,
}

impl Session {
    fn count(&self, u: Unit) -> usize {
        self.units.iter().filter(|&&x| x == u).count()
    }

    fn good(&self) -> usize {
        self.count(Unit::Good)
    }

    fn lost(&self) -> usize {
        self.count(Unit::Lost)
    }

    /// Units in the transfer: the known count, or as far as they have come. For
    /// blocks, at least the number that rebuilds the file.
    fn total(&self) -> usize {
        let n = self.total.unwrap_or(0).max(self.units.len());
        match self.kind {
            Kind::Segments => n,
            Kind::Blocks => n.max(self.need),
        }
    }

    fn snr_av(&self) -> f64 {
        if self.snr_n == 0 {
            0.0
        } else {
            self.snr_sum_db / self.snr_n as f64
        }
    }

    fn snr_max(&self) -> f64 {
        if self.snr_n == 0 {
            0.0
        } else {
            self.snr_max_db
        }
    }

    fn snr_min(&self) -> f64 {
        if self.snr_n == 0 {
            0.0
        } else {
            self.snr_min_db
        }
    }

    fn margin(&self) -> Option<f64> {
        self.meta
            .needs_db
            .filter(|_| self.snr_n > 0)
            .map(|(n, _)| self.snr_av() - n)
    }

    /// One character a unit: g good, x lost, r made again by the code, and a
    /// dot where it has not come.
    fn map(&self) -> String {
        (0..self.total())
            .map(|i| match (self.kind, self.units.get(i)) {
                (_, Some(Unit::Good)) => 'g',
                (Kind::Segments, _) if self.saved && i < self.need => 'r',
                (Kind::Blocks, Some(Unit::Lost)) if self.saved && i < self.saved_at => 'r',
                (_, Some(Unit::Lost)) => 'x',
                _ => '.',
            })
            .collect()
    }

    /// The EasyDRF line. `ts`, `gs` and `ps` are segments or blocks.
    fn easydrf(&self, index: usize, out: &mut String) {
        let _ = write!(
            out,
            "data{index:02}={{ok:{},SNRav:{:.1},SNRmax:{:.1},ts:{},gs:{},ps:{}}};\r\n",
            u8::from(self.saved),
            self.snr_av(),
            self.snr_max(),
            self.total(),
            self.good(),
            self.pos
        );
    }

    fn rich(&self, index: usize, rx: &str, written: u64, out: &mut String) {
        let last = self
            .history
            .iter()
            .rev()
            .find_map(|p| p.snr_db)
            .unwrap_or(0.0);
        let map = self.map();
        let (needs, measured) = self.meta.needs_db.unwrap_or((0.0, false));
        let _ = write!(
            out,
            "dechamdrm{index:02}={{v:1,rx:{},file:{},saved:{},bytes:{},call:{},\
             mode:{},band:{},bitrate:{:.1},units:{},sources:[{}],\r\n\
             snr:{{av:{:.1},max:{:.1},min:{:.1},last:{last:.1},\
             needs:{needs:.1},measured:{measured},margin:{}}},\r\n\
             frames:{{total:{},good:{},lost:{},need:{},pos:{},rebuilt:{},map:{}}},\r\n\
             time:{{first:{:.1},last:{:.1},written:{written},ended:{}}},\r\n\
             hist:{{",
            js_string(rx),
            js_string(self.name.as_deref().unwrap_or("")),
            self.saved,
            self.bytes,
            js_string(&self.meta.call),
            js_string(&self.meta.mode),
            js_string(&self.meta.band),
            self.meta.bitrate,
            js_string(match self.kind {
                Kind::Segments => "segments",
                Kind::Blocks => "blocks",
            }),
            self.sources
                .iter()
                .map(|s| js_string(s))
                .collect::<Vec<_>>()
                .join(","),
            self.snr_av(),
            self.snr_max(),
            self.snr_min(),
            self.margin()
                .map_or("null".to_string(), |m| format!("{m:.1}")),
            self.total(),
            self.good(),
            self.lost(),
            self.need,
            self.pos,
            self.rebuilt,
            js_string(&map),
            self.first_t,
            self.last_t,
            self.ended,
        );
        // The history as one array a quantity: shorter than an object a point.
        let column = |out: &mut String, name: &str, f: &dyn Fn(&Point) -> String| {
            let v: Vec<String> = self.history.iter().map(f).collect();
            let _ = write!(out, "{name}:[{}]", v.join(","));
        };
        column(out, "t", &|p| format!("{:.1}", p.t));
        out.push(',');
        column(out, "snr", &|p| {
            p.snr_db.map_or("null".into(), |s| format!("{s:.1}"))
        });
        out.push(',');
        column(out, "good", &|p| p.good.to_string());
        out.push(',');
        column(out, "lost", &|p| p.lost.to_string());
        out.push(',');
        column(out, "src", &|p| p.source.to_string());
        out.push_str("}};\r\n");
    }
}

/// A JavaScript string literal. The text is from the air (a callsign, a file
/// name), so everything that is not a plain character is escaped.
fn js_string(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for c in s.chars() {
        match c {
            'a'..='z'
            | 'A'..='Z'
            | '0'..='9'
            | ' '
            | '.'
            | '-'
            | '_'
            | '/'
            | '('
            | ')'
            | ':'
            | '+'
            | ',' => out.push(c),
            _ => {
                // `encode_utf16` gives one or two 16-bit units, as `\uXXXX` wants.
                let mut units = [0u16; 2];
                for u in c.encode_utf16(&mut units) {
                    let _ = write!(out, "\\u{u:04x}");
                }
            }
        }
    }
    out.push('"');
    out
}

/// How well one file was received: a row of the report of all files.
#[derive(Clone, Debug, PartialEq)]
pub struct ReportRow {
    /// The name of the file on disk (or on the air, until it is saved).
    pub name: String,
    pub call: String,
    pub mode: String,
    /// The file is complete and saved.
    pub saved: bool,
    /// The signal of the station stopped.
    pub ended: bool,
    /// Segments or blocks.
    pub kind: Kind,
    /// Units that decoded, units that did not, and units that the code made again.
    pub good: usize,
    pub lost: usize,
    pub rebuilt: usize,
    /// Units that rebuild the file (0 if not known).
    pub need: usize,
    /// SNR (2.5 kHz), mean and maximum, dB.
    pub snr_db: f64,
    pub snr_max_db: f64,
    /// Mean SNR above what the mode needs, dB.
    pub margin_db: Option<f64>,
    /// One character a unit: `g` good, `x` lost, `r` made again, `.` not come.
    pub map: String,
    /// The share of the file that is there, 0 to 1 (1 when it is saved).
    pub share: f64,
}

/// The statistics of every transfer a receiver has heard.
pub struct StatsBook {
    rx: String,
    sessions: BTreeMap<String, Session>,
    dirty: BTreeSet<String>,
}

impl StatsBook {
    /// `rx` names the receiver in the file, for example `DecHAMDRM 0.5.0`.
    pub fn new(rx: &str) -> StatsBook {
        StatsBook {
            rx: rx.to_string(),
            sessions: BTreeMap::new(),
            dirty: BTreeSet::new(),
        }
    }

    fn session(&mut self, key: &str, kind: Kind, meta: &Meta, t: f64) -> &mut Session {
        self.dirty.insert(key.to_string());
        let s = self
            .sessions
            .entry(key.to_string())
            .or_insert_with(|| Session {
                kind,
                meta: meta.clone(),
                units: Vec::new(),
                total: None,
                need: 0,
                data_share: 1.0,
                pos: 0,
                name: None,
                saved: false,
                rebuilt: 0,
                saved_at: 0,
                bytes: 0,
                ended: false,
                sources: Vec::new(),
                history: Vec::new(),
                snr_n: 0,
                snr_sum_db: 0.0,
                snr_max_db: f64::MIN,
                snr_min_db: f64::MAX,
                first_t: t,
                last_t: t,
            });
        // The label can come after the first frames.
        if s.meta.call.is_empty() {
            s.meta.call = meta.call.clone();
        }
        s
    }

    fn point(s: &mut Session, t: f64, source: &str, snr_db: Option<f64>, good: usize, lost: usize) {
        s.last_t = t;
        s.ended = false;
        let source = match s.sources.iter().position(|x| x == source) {
            Some(i) => i,
            None => {
                s.sources.push(source.to_string());
                s.sources.len() - 1
            }
        };
        if let Some(v) = snr_db.filter(|v| v.is_finite()) {
            s.snr_n += 1;
            s.snr_sum_db += v;
            s.snr_max_db = s.snr_max_db.max(v);
            s.snr_min_db = s.snr_min_db.min(v);
        }
        if s.history.len() == HISTORY_MAX {
            s.history.remove(0);
        }
        s.history.push(Point {
            t,
            source,
            snr_db,
            good,
            lost,
        });
    }

    /// A HamDRM object changed at time `t` (seconds of audio): `received` has
    /// one entry for each body segment so far, and `total` the number of
    /// segments once the last one came. `key` tells one transfer from another.
    /// `source` tells one recording or sideband branch from another ("" for one).
    #[allow(clippy::too_many_arguments)]
    pub fn segments(
        &mut self,
        key: &str,
        meta: &Meta,
        t: f64,
        source: &str,
        snr_db: Option<f64>,
        received: &[bool],
        total: Option<usize>,
    ) {
        let s = self.session(key, Kind::Segments, meta, t);
        if s.saved {
            return;
        }
        s.total = total.or(s.total);
        let n = received.len().max(s.total.unwrap_or(0));
        if s.units.len() < n {
            s.units.resize(n, Unit::Waiting);
        }
        // The last segment goes out early too (in the lead-in of EasyDRF and
        // DecHAMDRM), so it does not tell that the segments before it are lost.
        let last = s.total.map(|t| t.saturating_sub(1));
        let (mut good, mut newest) = (0, None);
        for (i, _) in received.iter().enumerate().filter(|(_, r)| **r) {
            if s.units[i] != Unit::Good {
                s.units[i] = Unit::Good;
                good += 1;
                if Some(i) != last {
                    newest = newest.max(Some(i));
                }
            }
        }
        let mut lost = 0;
        if let Some(newest) = newest {
            for u in &mut s.units[..newest] {
                if *u == Unit::Waiting {
                    *u = Unit::Lost;
                    lost += 1;
                }
            }
            s.pos = s.pos.max(newest + 1);
        }
        s.need = (s.total() as f64 * s.data_share).floor() as usize;
        Self::point(s, t, source, snr_db, good, lost);
    }

    /// SuperHAMDRM blocks of transfer `key` came at time `t`: good or lost, in
    /// the order they came. `need` is the number of blocks that rebuild the file.
    #[allow(clippy::too_many_arguments)]
    pub fn blocks(
        &mut self,
        key: &str,
        meta: &Meta,
        t: f64,
        source: &str,
        snr_db: Option<f64>,
        blocks: &[bool],
        need: usize,
    ) {
        let s = self.session(key, Kind::Blocks, meta, t);
        s.need = need;
        s.units.extend(
            blocks
                .iter()
                .map(|&g| if g { Unit::Good } else { Unit::Lost }),
        );
        s.pos = s.units.len();
        let good = blocks.iter().filter(|&&g| g).count();
        Self::point(s, t, source, snr_db, good, blocks.len() - good);
    }

    /// Segments of transfer `key`: `share` of them are data (Reed-Solomon:
    /// k / 255, for example 128 / 255 for RS4); the parity follows the data.
    pub fn data_share(&mut self, key: &str, share: f64) {
        if let Some(s) = self.sessions.get_mut(key) {
            s.data_share = share.clamp(0.0, 1.0);
            s.need = (s.total() as f64 * s.data_share).floor() as usize;
        }
    }

    /// The name of the file of transfer `key` is known (its name on the air).
    pub fn named(&mut self, key: &str, name: &str) {
        if let Some(s) = self.sessions.get_mut(key)
            && !s.saved
            && s.name.as_deref() != Some(name)
        {
            s.name = Some(name.to_string());
            self.dirty.insert(key.to_string());
        }
    }

    /// The file of transfer `key` is on disk as `disk_name`, `bytes` long.
    pub fn saved(&mut self, key: &str, disk_name: &str, bytes: usize) {
        if let Some(s) = self.sessions.get_mut(key) {
            s.name = Some(disk_name.to_string());
            s.saved = true;
            s.bytes = bytes;
            s.saved_at = s.units.len();
            s.rebuilt = match s.kind {
                Kind::Segments => (0..s.need)
                    .filter(|&i| s.units.get(i) != Some(&Unit::Good))
                    .count(),
                Kind::Blocks => s.lost(),
            };
            self.dirty.insert(key.to_string());
        }
    }

    /// The signal of station `call` stopped: every transfer of that station is
    /// over (a carousel has several).
    pub fn ended(&mut self, call: &str) {
        for (key, s) in &mut self.sessions {
            if s.meta.call == call && !s.ended {
                s.ended = true;
                self.dirty.insert(key.clone());
            }
        }
    }

    /// The signal stopped: every transfer is over.
    pub fn ended_all(&mut self) {
        for (key, s) in &mut self.sessions {
            if !s.ended {
                s.ended = true;
                self.dirty.insert(key.clone());
            }
        }
    }

    /// The name that transfer `key` has, if any.
    pub fn name_of(&self, key: &str) -> Option<&str> {
        self.sessions.get(key)?.name.as_deref()
    }

    /// One row for each transfer that has a file name, oldest first: how well
    /// the broadcast was received, for a list at the end.
    pub fn rows(&self) -> Vec<ReportRow> {
        let mut all: Vec<&Session> = self
            .sessions
            .values()
            .filter(|s| s.name.is_some())
            .collect();
        all.sort_by(|a, b| a.first_t.total_cmp(&b.first_t));
        all.iter()
            .map(|s| ReportRow {
                name: s.name.clone().unwrap_or_default(),
                call: s.meta.call.clone(),
                mode: s.meta.mode.clone(),
                saved: s.saved,
                ended: s.ended,
                kind: s.kind,
                good: s.good(),
                lost: s.lost(),
                rebuilt: s.rebuilt,
                need: s.need,
                snr_db: s.snr_av(),
                snr_max_db: s.snr_max(),
                margin_db: s.margin(),
                map: s.map(),
                share: if s.saved {
                    1.0
                } else if s.need > 0 {
                    (s.good() as f64 / s.need as f64).min(0.99)
                } else {
                    0.0
                },
            })
            .collect()
    }

    /// [`StatsBook::rows`] as lines of text.
    pub fn report(&self) -> Vec<String> {
        self.rows()
            .iter()
            .map(|r| {
                format!(
                    "{:<28} {:<12} {:>4} good {:>4} lost {:>3} made again ({}), SNR {:>5.1} dB (max {:.1}){}",
                    r.name,
                    if r.saved { "saved" } else { "not complete" },
                    r.good,
                    r.lost,
                    r.rebuilt,
                    match r.kind {
                        Kind::Segments => "segments",
                        Kind::Blocks => "blocks",
                    },
                    r.snr_db,
                    r.snr_max_db,
                    r.margin_db
                        .map_or(String::new(), |m| format!(", margin {m:+.1} dB")),
                )
            })
            .collect()
    }

    /// The files to write again: name and text of each JavaScript file that has a
    /// transfer which changed since the last call. `written` is the time now,
    /// seconds since 1970 (the page can show how old the numbers are).
    pub fn take_dirty(&mut self, written: u64) -> Vec<(String, String)> {
        let target_of = |s: &Session| s.name.as_deref().and_then(target);
        let files: BTreeSet<String> = std::mem::take(&mut self.dirty)
            .iter()
            .filter_map(|k| self.sessions.get(k))
            .filter_map(target_of)
            .map(|t| t.js)
            .collect();
        files
            .into_iter()
            .map(|js| {
                // Every transfer of this file, by object number. Of two with one
                // number, the newer one counts.
                let mut slots: BTreeMap<usize, &Session> = BTreeMap::new();
                let mut count = 1;
                for s in self.sessions.values() {
                    if let Some(t) = target_of(s).filter(|t| t.js == js) {
                        count = count.max(t.count);
                        let newer = slots.get(&t.index).is_none_or(|o| o.last_t <= s.last_t);
                        if newer {
                            slots.insert(t.index, s);
                        }
                    }
                }
                let mut text = String::new();
                // EasyDRF's objects first, all of them, as its pages expect.
                for i in 0..count {
                    match slots.get(&i) {
                        Some(s) => s.easydrf(i, &mut text),
                        None => {
                            let _ = write!(
                                text,
                                "data{i:02}={{ok:0,SNRav:0.0,SNRmax:0.0,ts:0,gs:0,ps:0}};\r\n"
                            );
                        }
                    }
                }
                for (i, s) in &slots {
                    s.rich(*i, &self.rx, written, &mut text);
                }
                (js, text)
            })
            .collect()
    }
}

/// Writes `text` as `dir/name` in one step: to a temporary file first, then a
/// rename. A page that loads the file each second thus never reads half of it.
pub fn write_js(dir: &Path, name: &str, text: &str) -> std::io::Result<()> {
    let tmp = dir.join(format!("{name}.tmp"));
    std::fs::write(&tmp, text)?;
    // On Windows, `rename` replaces a file that is there.
    std::fs::rename(&tmp, dir.join(name))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn meta() -> Meta {
        Meta {
            call: "RNEI".into(),
            mode: "Super 3 (QPSK 1/2)".into(),
            band: "4 kHz".into(),
            bitrate: 2000.0,
            needs_db: Some((2.0, true)),
        }
    }

    #[test]
    fn names_follow_the_easydrf_rule() {
        let t = target("RNEI31.html").unwrap();
        assert_eq!((t.js.as_str(), t.index, t.count), ("RNEI31.js", 0, 1));
        assert_eq!(target("RNEI31.rs4").unwrap().js, "RNEI31.js");
        assert_eq!(target("RCAR-x.htm.lz").unwrap().js, "RCAR-x.js");
        let t = target("SWRG-123-07.jpg").unwrap();
        assert_eq!((t.js.as_str(), t.index, t.count), ("SWRG-123.js", 7, 21));
        assert_eq!(target("rnei31.html"), None);
        assert_eq!(target("photo.jpg"), None);
    }

    #[test]
    fn segments_give_the_easydrf_line_and_a_map() {
        let mut b = StatsBook::new("DecHAMDRM test");
        let m = Meta {
            mode: "B 2.5 kHz 4-QAM low long".into(),
            ..meta()
        };
        b.segments("mot 1", &m, 1.0, "", Some(8.0), &[true, true], None);
        // Nothing has a name yet: no file.
        assert!(b.take_dirty(0).is_empty());
        b.named("mot 1", "RNEI31.rs4");
        b.segments(
            "mot 1",
            &m,
            2.0,
            "",
            Some(10.0),
            &[true, true, false, true, false],
            Some(6),
        );
        let files = b.take_dirty(1_800_000_000);
        assert_eq!(files.len(), 1);
        let (js, text) = &files[0];
        assert_eq!(js, "RNEI31.js");
        assert!(
            text.starts_with("data00={ok:0,SNRav:9.0,SNRmax:10.0,ts:6,gs:3,ps:4};\r\n"),
            "{text}"
        );
        assert!(text.contains("map:\"ggxg..\""), "{text}");
        assert!(text.contains("margin:7.0"), "{text}");
        // The RS code made the file with two segments missing.
        b.saved("mot 1", "RNEI31.html", 5000);
        let text = &b.take_dirty(0)[0].1;
        assert!(text.starts_with("data00={ok:1,"), "{text}");
        assert!(text.contains("rebuilt:3,map:\"ggrgrr\""), "{text}");
        // With RS4 only the first 128/255 of the segments are data.
        b.segments(
            "mot 2",
            &m,
            1.0,
            "",
            Some(8.0),
            &[true, true, true],
            Some(6),
        );
        b.data_share("mot 2", 128.0 / 255.0);
        b.named("mot 2", "RNEI32.rs4");
        b.saved("mot 2", "RNEI32.html", 100);
        let rows = b.rows();
        assert_eq!((rows[1].need, rows[1].rebuilt), (3, 0));
        // Later frames do not change a saved file.
        b.segments("mot 1", &m, 3.0, "", Some(1.0), &[false], None);
        assert_eq!(b.rows()[0].good, 3);
    }

    #[test]
    fn blocks_count_against_what_rebuilds_the_file() {
        let mut b = StatsBook::new("DecHAMDRM test");
        b.blocks(
            "super 1",
            &meta(),
            1.0,
            "",
            Some(5.0),
            &[true, false, true],
            10,
        );
        b.named("super 1", "RNEI-demo.html");
        let text = &b.take_dirty(0)[0].1;
        assert!(
            text.starts_with("data00={ok:0,SNRav:5.0,SNRmax:5.0,ts:10,gs:2,ps:3};"),
            "{text}"
        );
        assert!(text.contains("need:10"), "{text}");
        b.blocks("super 1", &meta(), 2.0, "", None, &[true; 8], 10);
        b.saved("super 1", "RNEI-demo.html", 900);
        b.blocks("super 1", &meta(), 3.0, "", Some(6.0), &[false], 10);
        let text = &b.take_dirty(0)[0].1;
        // The lost block before the end was made again; the one after is lost.
        assert!(text.contains("rebuilt:1,map:\"grgggggggggx\""), "{text}");
        assert!(text.contains("snr:[5.0,null,6.0]"), "{text}");
        b.ended("RNEI");
        assert!(b.take_dirty(0)[0].1.contains("ended:true"));
        assert_eq!(b.report().len(), 1);
    }

    #[test]
    fn swrg_objects_share_one_file() {
        let mut b = StatsBook::new("x");
        for (k, name) in [("a", "SWRG-9-00.jpg"), ("b", "SWRG-9-02.jpg")] {
            b.blocks(k, &meta(), 1.0, "", Some(3.0), &[true], 4);
            b.named(k, name);
        }
        let files = b.take_dirty(0);
        assert_eq!(files.len(), 1);
        let text = &files[0].1;
        assert_eq!(text.matches("data").count(), 21);
        assert!(text.contains("data01={ok:0,SNRav:0.0"));
        assert!(text.contains("dechamdrm00=") && text.contains("dechamdrm02="));
    }

    #[test]
    fn text_from_the_air_is_escaped() {
        assert_eq!(
            js_string("a\"b</script>"),
            "\"a\\u0022b\\u003c/script\\u003e\""
        );
    }
}
