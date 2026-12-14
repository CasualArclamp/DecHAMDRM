#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]
//! DecHAMDRM's window, in DecSAT's colours.
//!
//! Left: the receiver (sync lights, figures, constellation, the object being received
//! with its segment map and a BSR button). Middle: spectrum and waterfall of the audio,
//! and the picture being viewed. Right: transmit settings and queue, BSR requests,
//! received files and the log.
//!
//! `dechamdrm-gui [FILE.wav [--speed X]] [--out-dir DIR] [--screenshot OUT.png --after SECS]`
//! (`--super MODE` shows the SuperHAMDRM transmit card in such a run).

mod chantab;
mod plots;
mod prefs;
mod progressive;
mod rneiui;
mod rxcard;
mod theme;
mod transcode;

use eframe::egui::{
    self, Align2, Color32, ColorImage, FontId, Frame, Margin, RichText, Sense, Stroke,
    TextureHandle, TextureOptions, Ui, pos2, vec2,
};
use hamdrm_engine::decdsss_rig::{self, Method, Model};
use hamdrm_engine::{
    Bandwidth, Command, Engine, Guard, Input, Interleave, LADDER, Layout, Mode, MscConfig, Options,
    PttConfig, Qam, ReceiverConfig, RxState, SuperSettings, TxSettings, View, VoiceKind,
};
use prefs::Prefs;
use std::collections::HashMap;
use std::path::PathBuf;
use std::time::Instant;
use theme::*;

struct Shot {
    path: PathBuf,
    after: f64,
    requested: Option<Instant>,
}

#[derive(PartialEq, Clone, Copy)]
enum CentreTab {
    Picture,
    Report,
    Channel,
}

/// The picture transcoder window.
struct Jp2Window {
    name: String,
    source: std::sync::Arc<image::DynamicImage>,
    source_tex: Option<(TextureHandle, [usize; 2])>,
    /// Pixels waiting to become `source_tex` (textures need the egui context).
    source_rgba: Option<(Vec<u8>, [usize; 2])>,
    settings: transcode::Settings,
    result: Option<transcode::Encoded>,
    result_tex: Option<TextureHandle>,
    error: Option<String>,
}

pub struct App {
    engine: Engine,
    view: View,
    prefs: Prefs,
    /// Prefs are saved only on interactive runs.
    save_prefs: bool,
    /// I/Q recordings play in real time, not as fast as they decode.
    iq_real_time: bool,
    queue: Vec<PathBuf>,
    wf_tex: Option<TextureHandle>,
    wf_pixels: Vec<Color32>,
    wf_seen: u64,
    wf_floor: f64,
    wf_span: f64,
    /// Queue files: the size, and the size after compression for SuperHAMDRM.
    packed: std::collections::HashMap<PathBuf, (u64, usize)>,
    palette: Vec<Color32>,
    fading_tex: Option<TextureHandle>,
    centre_tab: CentreTab,
    voice_on: bool,
    voice_since: Option<Instant>,
    downloading: Option<std::thread::JoinHandle<Result<PathBuf, String>>>,
    images: HashMap<PathBuf, Option<(TextureHandle, [usize; 2])>>,
    viewing: Option<PathBuf>,
    files_seen: usize,
    previewer: progressive::Previewer,
    /// The picture being received, as far as it can be shown.
    preview: Option<Preview>,
    id_text: String,
    /// Blocks for "Send more", and the request it was last set from.
    more_blocks: usize,
    more_seen: Option<usize>,
    tuning: bool,
    /// The transmit level that the engine has.
    tx_db_sent: Option<f64>,
    show_settings: bool,
    jp2: Option<Jp2Window>,
    transcoder: transcode::Transcoder,
    inputs: Vec<String>,
    outputs: Vec<String>,
    ports: Vec<String>,
    started: Instant,
    /// Test: send the queue at this time after the start.
    send_after: Option<f64>,
    /// Test: the WAV file for that transmission.
    send_to: Option<PathBuf>,
    /// Test: print the frames in each second (start of the second, frames).
    fps: Option<(Instant, u32)>,
    shot: Option<Shot>,
    /// The Carousel kind of the transmit panel, and its `.rnei` file.
    carousel_on: bool,
    carousel: Option<rneiui::Carousel>,
    maker_error: Option<String>,
}

/// A picture shown while it is still arriving.
struct Preview {
    tid: u16,
    bytes: usize,
    tex: TextureHandle,
    size: [usize; 2],
}

const WF_COLS: usize = 1200;
const WF_ROWS: usize = 300;

impl App {
    fn settings(&self) -> TxSettings {
        let p = &self.prefs;
        TxSettings {
            msc: MscConfig {
                layout: Layout::new(
                    p.mode,
                    if p.super_on && p.super_four {
                        Bandwidth::Four
                    } else {
                        p.bandwidth
                    },
                ),
                qam: p.qam,
                protection: p.protection,
                interleave: if p.long {
                    Interleave::Long
                } else {
                    Interleave::Short
                },
            },
            call: p.call.clone(),
            rs: p.rs,
            lead_in: p.lead_in,
            dc_freq: p.dc_freq,
            rms: p.level,
        }
    }

    fn super_settings(&self) -> SuperSettings {
        SuperSettings {
            mode: self.prefs.super_mode,
            guard: self.prefs.super_guard,
            extra_pct: self.prefs.super_extra,
            clip: self.prefs.super_clip,
            depth: self.prefs.super_depth,
            test: self.prefs.super_test,
        }
    }

    /// Send the file queue: to the sound output, or into a WAV file.
    fn send_queue(&mut self, to_file: Option<PathBuf>) {
        let files = std::mem::take(&mut self.queue);
        let s = self.settings();
        if let Some(path) = to_file {
            self.engine.send(Command::ToFile(path));
        }
        self.engine.send(if self.prefs.super_on {
            Command::SendSuperFiles(files, s, self.super_settings())
        } else {
            Command::SendFiles(files, s)
        });
    }

    /// After pressing Talk the engine needs a moment to start the job.
    fn voice_grace(&mut self) -> bool {
        match self.voice_since {
            Some(t) => t.elapsed().as_secs_f64() > 1.5,
            None => {
                self.voice_since = Some(Instant::now());
                false
            }
        }
    }

    /// The highest frequency of the spectrum and the waterfall, Hz: 5 kHz for
    /// a 4 kHz signal (in reception, or as the transmit choice), 3.5 kHz if not.
    fn span_hz(&self) -> f64 {
        let rx = self.view.signal_band_hz.is_some_and(|(_, b)| b > 3400.0);
        if rx || (self.prefs.super_on && self.prefs.super_four) {
            5000.0
        } else {
            3500.0
        }
    }

    fn update_waterfall(&mut self, ctx: &egui::Context) {
        let span = self.span_hz();
        if span != self.wf_span {
            // The rows on the screen have the other scale.
            self.wf_span = span;
            self.wf_pixels.clear();
        }
        let new = self.view.waterfall_count.saturating_sub(self.wf_seen) as usize;
        self.wf_seen = self.view.waterfall_count;
        if self.wf_pixels.is_empty() {
            self.wf_pixels = vec![Color32::BLACK; WF_COLS * WF_ROWS];
        }
        let rows = self.view.waterfall.len();
        let take = new.min(rows).min(WF_ROWS);
        if take == 0 && self.wf_tex.is_some() {
            return;
        }
        // Scroll down by `take` rows, newest at the top.
        self.wf_pixels
            .copy_within(0..(WF_ROWS - take) * WF_COLS, take * WF_COLS);
        let bin = self.view.waterfall_bin_hz.max(1.0);
        // Auto level: the noise floor (20th percentile of the newest row) tracks slowly.
        if let Some(row) = self.view.waterfall.back() {
            let mut v: Vec<f32> = row.iter().copied().filter(|d| d.is_finite()).collect();
            if !v.is_empty() {
                v.sort_by(f32::total_cmp);
                // Not more than 40 dB under the strongest bin: a recording with digital
                // silence around the signal would otherwise paint everything at full scale.
                let floor = f64::from(v[v.len() / 5]).max(f64::from(v[v.len() - 1]) - 40.0);
                self.wf_floor = if self.wf_floor < -200.0 {
                    floor
                } else {
                    self.wf_floor + 0.05 * (floor - self.wf_floor)
                };
            }
        }
        for i in 0..take {
            let row = &self.view.waterfall[rows - 1 - i];
            for x in 0..WF_COLS {
                // Strongest bin under this pixel, so narrow lines are never skipped.
                let last = row.len().saturating_sub(1);
                let b0 = ((x as f64 / WF_COLS as f64 * span / bin) as usize).min(last);
                let b1 = (((x + 1) as f64 / WF_COLS as f64 * span / bin) as usize)
                    .clamp(b0 + 1, last + 1);
                let db = row
                    .get(b0..b1)
                    .and_then(|s| s.iter().copied().reduce(f32::max))
                    .unwrap_or(-140.0);
                let t = ((f64::from(db) - self.wf_floor + 4.0) / 45.0).clamp(0.0, 1.0);
                self.wf_pixels[i * WF_COLS + x] = self.palette[(t * 255.0) as usize];
            }
        }
        let img = ColorImage::new([WF_COLS, WF_ROWS], self.wf_pixels.clone());
        match &mut self.wf_tex {
            Some(t) => t.set(img, TextureOptions::LINEAR),
            None => self.wf_tex = Some(ctx.load_texture("waterfall", img, TextureOptions::LINEAR)),
        }
    }

    fn image(
        &mut self,
        ctx: &egui::Context,
        path: &std::path::Path,
    ) -> Option<(TextureHandle, [usize; 2])> {
        self.images
            .entry(path.to_path_buf())
            .or_insert_with(|| {
                let img = transcode::open_picture(path)?.to_rgba8();
                let size = [img.width() as usize, img.height() as usize];
                let ci = ColorImage::from_rgba_unmultiplied(size, img.as_raw());
                Some((
                    ctx.load_texture(path.display().to_string(), ci, TextureOptions::LINEAR),
                    size,
                ))
            })
            .clone()
    }

    fn screenshot(&mut self, ctx: &egui::Context) {
        let Some(shot) = &mut self.shot else { return };
        let image = ctx.input(|i| {
            i.raw.events.iter().find_map(|e| match e {
                egui::Event::Screenshot { image, .. } => Some(image.clone()),
                _ => None,
            })
        });
        if let Some(image) = image {
            let rgba: Vec<u8> = image.pixels.iter().flat_map(|c| c.to_array()).collect();
            match image::save_buffer(
                &shot.path,
                &rgba,
                image.size[0] as u32,
                image.size[1] as u32,
                image::ColorType::Rgba8,
            ) {
                Ok(()) => eprintln!("screenshot saved to {}", shot.path.display()),
                Err(e) => eprintln!("cannot save {}: {e}", shot.path.display()),
            }
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            return;
        }
        if shot.requested.is_none() && self.started.elapsed().as_secs_f64() >= shot.after {
            ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(egui::UserData::default()));
            shot.requested = Some(Instant::now());
        } else if shot.requested.is_some_and(|t| t.elapsed().as_secs() > 3) {
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
    }

    // ---------------------------------------------------------------- top bar
    fn top_bar(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.label(RichText::new("DecHAMDRM").strong().color(WHITE).size(16.0));
            ui.add_space(12.0);
            let (txt, col) = if self.view.tx.is_some() {
                ("TX", BAD)
            } else {
                match self.view.status.state {
                    RxState::Acquisition => ("RX · searching", DIM),
                    RxState::Tracking => ("RX · tracking", WARN),
                    RxState::Locked => ("RX · locked", GOOD),
                }
            };
            pill(ui, txt, col);
            if let Some(h) = &self.view.heard {
                ui.label(RichText::new(format!("heard {h}")).color(AMBER).strong());
            }
            ui.add_space(8.0);
            level_meter(ui, self.view.input_db);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.button("Settings").clicked() {
                    self.show_settings = !self.show_settings;
                    if self.show_settings {
                        self.refresh_devices();
                    }
                }
                let ptt = match &self.view.ptt {
                    Some(s) if self.prefs.ptt.keys() => {
                        format!(
                            "PTT {} {}",
                            self.prefs.ptt.method.label(),
                            if s.keyed { "· keyed" } else { "" }
                        )
                    }
                    _ => "PTT: VOX".into(),
                };
                ui.label(RichText::new(ptt).color(DIM));
                ui.label(
                    RichText::new(format!(
                        "in: {}  out: {}",
                        short(&self.view.input_name),
                        short(&self.view.output_name)
                    ))
                    .color(FAINT),
                );
            });
        });
        if let Some(e) = &self.view.input_error {
            ui.label(RichText::new(e).color(BAD));
        }
    }

    /// Receive these I/Q recordings from their start: in real time, or as fast as
    /// they decode.
    fn open_iq(&mut self, paths: Vec<PathBuf>) {
        if !paths.is_empty() {
            let speed = if self.iq_real_time { 1.0 } else { 0.0 };
            self.engine
                .send(Command::SetInput(Input::Iq { paths, speed }));
        }
    }

    // ---------------------------------------------------------------- receiver
    fn receiver(&mut self, ui: &mut Ui) {
        let sup = self
            .view
            .superrx
            .as_ref()
            .filter(|v| v.last.elapsed().as_secs_f64() < 20.0);
        let st = self.view.status.clone();
        rxcard::show(
            ui,
            &st,
            &rxcard::Extra {
                cer: self.view.msc_cer,
                crc_errors: self.view.crc_errors,
                voice: self.view.voice.as_ref().map(|v| (v.good, v.bad)),
                heard: st.label.as_deref(),
                sup: sup.map(|v| rxcard::Super {
                    mode: v.mode,
                    iterations: &v.iterations,
                    // The newest 12 blocks: the health now, not the lead-in.
                    good: v.blocks.iter().rev().take(12).filter(|b| **b).count(),
                    lost: v.blocks.iter().rev().take(12).filter(|b| !**b).count(),
                    cell_snr_db: (!v.snr_db.is_nan()).then_some(v.snr_db),
                }),
            },
        );
        let wav = || rfd::FileDialog::new().add_filter("WAV recordings", &["wav"]);
        match rxcard::diversity(ui, self.view.diversity.as_ref(), self.iq_real_time) {
            Some(rxcard::DiversityAction::Reset) => self.engine.send(Command::ResetRx),
            Some(rxcard::DiversityAction::OpenIq) => {
                if let Some(paths) = wav().pick_files() {
                    self.open_iq(paths);
                }
            }
            Some(rxcard::DiversityAction::AddRecording) => {
                if let Some(more) = wav().pick_files() {
                    let mut paths = self
                        .view
                        .diversity
                        .as_ref()
                        .map(|d| d.paths.clone())
                        .unwrap_or_default();
                    for p in more {
                        if !paths.contains(&p) {
                            paths.push(p);
                        }
                    }
                    self.open_iq(paths);
                }
            }
            Some(rxcard::DiversityAction::SoundCard) => {
                self.engine
                    .send(Command::SetInput(Input::Sound(none_if_empty(
                        &self.prefs.input,
                    ))));
            }
            Some(rxcard::DiversityAction::LiveIq) => {
                self.engine
                    .send(Command::SetInput(Input::IqSound(none_if_empty(
                        &self.prefs.input,
                    ))));
            }
            Some(rxcard::DiversityAction::RealTime(on)) => {
                self.iq_real_time = on;
                self.engine
                    .send(Command::SetIqSpeed(if on { 1.0 } else { 0.0 }));
            }
            None => {}
        }
        ui.add_space(6.0);
        self.constellations(ui);
        if let Some(v) = &self.view.voice {
            ui.add_space(6.0);
            heading(ui, "Voice");
            ui.label(
                RichText::new(format!(
                    "{}  {}  good {} / bad {}",
                    v.codec,
                    if v.active { "▶" } else { "·" },
                    v.good,
                    v.bad
                ))
                .color(if v.active { GOOD } else { DIM }),
            );
        }
        ui.add_space(6.0);
        heading(ui, "Receiving");
        self.super_receiving(ui);
        let mut objs = self.view.objects.clone();
        objs.sort_by_key(|o| std::cmp::Reverse(o.received));
        if objs.is_empty() && self.view.superrx.is_none() {
            ui.label(RichText::new("nothing yet").color(FAINT));
        }
        for o in objs.iter().take(3) {
            let name = o
                .name
                .clone()
                .unwrap_or_else(|| format!("transport {}", o.tid));
            let total = o.total.map_or("?".into(), |t| t.to_string());
            ui.label(
                RichText::new(format!(
                    "{name}  {}/{total}{}",
                    o.received,
                    if o.done { "  ✔" } else { "" }
                ))
                .color(TEXT),
            );
            segment_strip(ui, &o.segments, o.done);
            if !o.done
                && o.total.is_some()
                && ui.small_button("Send BSR (ask for missing)").clicked()
            {
                self.engine.send(Command::SendBsr(o.tid, self.settings()));
            }
            ui.add_space(4.0);
        }
    }

    /// FAC (4-QAM) and MSC constellations side by side, the receiver's rolling window
    /// of the latest cells, redrawn every display frame.
    fn constellations(&mut self, ui: &mut Ui) {
        let side = ((ui.available_width() - 6.0) / 2.0).min(150.0);
        let msc_range = match self.view.status.msc.map(|m| m.qam) {
            Some(Qam::Qam4) => 1.2,
            _ => 1.4,
        };
        ui.horizontal(|ui| {
            plots::constellation(ui, "FAC", &self.view.chain.fac, side, 1.2);
            plots::constellation(ui, "MSC", &self.view.chain.msc, side, msc_range);
        });
        // SuperTEST: the BPSK part of the two outer pilots. A plain pilot is one
        // cluster in the centre; the message carrier is two clusters at ±1.
        ui.horizontal(|ui| {
            plots::constellation(ui, "TEST", &self.view.chain.test, side, 2.0);
            ui.vertical(|ui| {
                ui.label(RichText::new("725 + 1850 Hz carriers").color(DIM));
                match self.view.chain.test_state {
                    Some(t) => {
                        let m = usize::from(t.message.mode);
                        ui.label(RichText::new("SuperTEST found").color(GOOD));
                        ui.label(
                            RichText::new(format!(
                                "mode {m}{}",
                                LADDER.get(m).map_or(String::new(), |l| format!(" · {l}"))
                            ))
                            .color(TEXT),
                        );
                        ui.label(
                            RichText::new(format!(
                                "interleave {} · frame {}",
                                hamdrm_engine::DEPTHS[usize::from(t.message.depth & 3)],
                                t.message.offset
                            ))
                            .color(TEXT),
                        );
                        if let Some(call) = t.call_text() {
                            ui.label(
                                RichText::new(format!("callsign {call}"))
                                    .color(if t.call_complete() { GOOD } else { TEXT }),
                            );
                        }
                        ui.label(
                            RichText::new(format!("messages {} of {}", t.good, t.expected))
                                .color(TEXT),
                        );
                    }
                    None => {
                        ui.label(RichText::new("no message").color(FAINT));
                    }
                }
            });
        });
    }

    // ---------------------------------------------------------------- band
    fn band(&mut self, ui: &mut Ui, height: f32) {
        let w = ui.available_width();
        let (rect, _) = ui.allocate_exact_size(vec2(w, height), Sense::hover());
        let p = ui.painter_at(rect);
        p.rect_filled(rect, 2.0, WELL);
        let spec_h = 110.0f32;
        let spec = egui::Rect::from_min_size(rect.min, vec2(w, spec_h));
        let span = self.span_hz();
        let x_of = |hz: f64| rect.left() + (hz / span) as f32 * w;
        // Signal band
        if let Some((a, b)) = self.view.signal_band_hz {
            p.rect_filled(
                egui::Rect::from_x_y_ranges(x_of(a)..=x_of(b), rect.y_range()),
                0.0,
                Color32::from_rgba_unmultiplied(80, 200, 255, 18),
            );
        }
        // Grid
        for k in 0..=(span / 500.0) as usize {
            let hz = k as f64 * 500.0;
            let x = x_of(hz);
            p.line_segment(
                [pos2(x, spec.top()), pos2(x, spec.bottom())],
                Stroke::new(1.0, GRID),
            );
            p.text(
                pos2(x + 2.0, spec.bottom() - 2.0),
                Align2::LEFT_BOTTOM,
                format!("{hz:.0}"),
                FontId::proportional(10.0),
                FAINT,
            );
        }
        // Spectrum trace
        let s = &self.view.spectrum_db;
        if !s.is_empty() {
            let max = s.iter().cloned().fold(f64::MIN, f64::max);
            let pts: Vec<egui::Pos2> = s
                .iter()
                .enumerate()
                .filter(|(i, _)| (*i as f64 * self.view.spectrum_bin_hz) <= span)
                .map(|(i, &db)| {
                    let y = spec.top()
                        + 6.0
                        + ((max - db) / 60.0).clamp(0.0, 1.0) as f32 * (spec_h - 18.0);
                    pos2(x_of(i as f64 * self.view.spectrum_bin_hz), y)
                })
                .collect();
            p.add(egui::Shape::line(pts, Stroke::new(1.2, TRACE)));
        }
        if let Some(dc) = self.view.dc_hz {
            let x = x_of(dc);
            p.line_segment(
                [pos2(x, spec.top()), pos2(x, spec.bottom())],
                Stroke::new(1.0, VFO),
            );
            p.text(
                pos2(x + 3.0, spec.top() + 2.0),
                Align2::LEFT_TOP,
                format!("DC {dc:.0}"),
                FontId::proportional(10.0),
                VFO,
            );
        }
        // Waterfall
        if let Some(t) = &self.wf_tex {
            let wf = egui::Rect::from_min_max(pos2(rect.left(), spec.bottom()), rect.max);
            p.image(
                t.id(),
                wf,
                egui::Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
                Color32::WHITE,
            );
        }
    }

    /// Decode the picture that is arriving (on the worker thread) whenever more of
    /// it is there, and keep the newest result as a texture.
    fn update_preview(&mut self, ctx: &egui::Context) {
        // The object that is growing: more leading bytes than the picture shown.
        let shown = self.preview.as_ref().map(|p| (p.tid, p.bytes));
        let next = self
            .view
            .objects
            .iter()
            .filter(|o| !o.done)
            .filter_map(|o| Some((o.tid, o.partial.as_ref()?)))
            .filter(|(tid, d)| shown.is_none_or(|(t, b)| t != *tid || d.len() > b))
            .max_by_key(|(_, d)| d.len());
        if let Some((tid, data)) = next {
            self.previewer.request(tid, data);
        }
        if let Some(p) = self.previewer.poll()
            && self.view.objects.iter().any(|o| o.tid == p.tid && !o.done)
        {
            let img = ColorImage::from_rgba_unmultiplied(p.size, &p.rgba);
            self.preview = Some(Preview {
                tid: p.tid,
                bytes: p.bytes,
                tex: ctx.load_texture("receiving", img, TextureOptions::LINEAR),
                size: p.size,
            });
        }
    }

    /// The picture in reception, with how much of it is there.
    fn preview_view(&self, ui: &mut Ui) -> bool {
        let Some(p) = &self.preview else { return false };
        let obj = self.view.objects.iter().find(|o| o.tid == p.tid);
        ui.horizontal(|ui| {
            let name = obj
                .and_then(|o| o.name.clone())
                .unwrap_or_else(|| format!("transport {}", p.tid));
            ui.label(RichText::new(name).strong().color(WHITE));
            ui.label(RichText::new("receiving").color(AMBER));
            if let Some(o) = obj {
                let total = o.total.map_or("?".into(), |t| t.to_string());
                ui.label(RichText::new(format!("{} of {total} segments", o.received)).color(DIM));
            }
            ui.label(RichText::new(format!("showing the first {} bytes", p.bytes)).color(DIM));
        });
        let avail = ui.available_size();
        let s = (avail.x / p.size[0] as f32)
            .min(avail.y / p.size[1] as f32)
            .min(4.0);
        let sz = vec2(p.size[0] as f32 * s, p.size[1] as f32 * s);
        ui.centered_and_justified(|ui| ui.add(egui::Image::new((p.tex.id(), sz))));
        true
    }

    fn viewer(&mut self, ui: &mut Ui, ctx: &egui::Context) {
        if self.preview_view(ui) {
            return;
        }
        let Some(path) = self.viewing.clone() else {
            ui.centered_and_justified(|ui| {
                ui.label(RichText::new("Received pictures appear here").color(FAINT))
            });
            return;
        };
        let info = self.view.files.iter().find(|f| f.path == path).cloned();
        if let Some(f) = &info {
            ui.horizontal(|ui| {
                ui.label(RichText::new(&f.name).strong().color(WHITE));
                ui.label(RichText::new(format!("{} bytes", f.bytes)).color(DIM));
                if let Some(fr) = &f.from {
                    ui.label(RichText::new(format!("from {fr}")).color(AMBER));
                }
                if let Some(rs) = &f.rs {
                    ui.label(RichText::new(rs).color(DIM));
                }
                if ui.small_button("Open folder").clicked() {
                    let _ = open_path(path.parent().unwrap_or(&path));
                }
            });
        }
        match self.image(ctx, &path) {
            Some((tex, size)) => {
                let avail = ui.available_size();
                let s = (avail.x / size[0] as f32)
                    .min(avail.y / size[1] as f32)
                    .min(4.0);
                let sz = vec2(size[0] as f32 * s, size[1] as f32 * s);
                ui.centered_and_justified(|ui| ui.add(egui::Image::new((tex.id(), sz))));
            }
            None => {
                ui.label(
                    RichText::new("not a picture this build can show (saved to disk)").color(DIM),
                );
            }
        }
    }

    /// The SuperHAMDRM rows of the settings grid: guard interval and repair blocks.
    fn super_rows(&mut self, ui: &mut Ui) {
        // The guard intervals of this numerology, from the shortest.
        let mut guards: Vec<Mode> = Guard::ALL
            .iter()
            .filter_map(|&g| self.prefs.mode.with_guard(g))
            .collect();
        guards.sort_by_key(|m| m.guard_len());
        guards.dedup();
        let mut i = guards
            .iter()
            .position(|m| m.guard() == self.prefs.super_guard)
            .or_else(|| guards.iter().position(|m| m.guard() == Guard::Standard))
            .unwrap_or(0);
        ui.label("Guard").on_hover_text(
            "The guard interval as a fraction of the useful symbol, as in DVB-T. A \
             shorter guard gives more data in a second; the echoes of the path must \
             be shorter than the guard.",
        );
        ui.horizontal(|ui| {
            ui.spacing_mut().slider_width = 80.0;
            ui.add(egui::Slider::new(&mut i, 0..=guards.len() - 1).show_value(false));
            let m = guards[i];
            let (n, d) = m.guard_ratio();
            ui.label(RichText::new(format!("{n}/{d}")).strong().color(TEXT));
            ui.label(
                RichText::new(format!(
                    "{:.2} ms{}",
                    m.guard_len() as f64 / 48.0,
                    if m.guard() == Guard::Standard {
                        "  HamDRM"
                    } else {
                        ""
                    }
                ))
                .color(DIM),
            )
            .on_hover_text(
                "Only with the HamDRM guard can EasyPal, EasyDRF and QSSTV read the \
                 callsign. 1/16 needs about 0 dB for the lock, 1/32 about 6 dB.",
            );
        });
        let guard = guards[i].guard();
        // A transmission in progress changes after its next group.
        if guard != self.prefs.super_guard && self.view.tx.is_some() {
            self.engine.send(Command::SuperGuard(guard));
        }
        self.prefs.super_guard = guard;
        ui.end_row();
        ui.label("Extra").on_hover_text(
            "Repair blocks sent after the file, in percent of the file. A receiver \
             needs as many good blocks as the file has, whichever they are.",
        );
        ui.add(egui::Slider::new(&mut self.prefs.super_extra, 0..=100).suffix(" %"));
        ui.end_row();
        ui.label("Interleave").on_hover_text(
            "Spreads each code block over this time, so a slow fade does not take a \
             whole block. On a slow HF path 16 s gives 2 to 4 dB. Each transmission \
             is longer by this time less one group, and the receiver shows a block \
             that much later.",
        );
        ui.horizontal(|ui| {
            let group = self
                .super_settings()
                .group_seconds(&self.settings())
                .unwrap_or(4.0);
            for d in hamdrm_engine::DEPTHS {
                let text = if d == 1 {
                    "off".to_string()
                } else {
                    format!("{:.0} s", d as f64 * group)
                };
                ui.selectable_value(&mut self.prefs.super_depth, d, text);
            }
        });
        ui.end_row();
        ui.label("Peaks");
        ui.checkbox(&mut self.prefs.super_clip, "reduce")
            .on_hover_text(
                "Clips the peaks of the signal and filters it. For the same mean power \
                 the peak is 3 dB lower in the BPSK and QPSK modes, 2.5 dB in 16-QAM and \
                 1 to 2 dB in 64-QAM, so the drive can go up by that much before the \
                 transmitter limits. The cost at the receiver is 0.5 dB or less. The \
                 level setting stays the mean level.",
            );
        ui.end_row();
    }

    /// The SuperHAMDRM ladder: all modes with their thresholds, and a line at the
    /// SNR that the receiver measures now.
    fn ladder(&mut self, ui: &mut Ui, s: &TxSettings) {
        let snr = self
            .view
            .status
            .snr_db
            .filter(|_| self.view.status.state != RxState::Acquisition);
        ui.label(
            RichText::new("Mode            works from   speed")
                .color(DIM)
                .size(10.5),
        )
        .on_hover_text(
            "The SNR (in 2.5 kHz) from which each mode works in white noise. A \
                 fading HF channel needs 3 to 5 dB more. The line is the SNR that this \
                 receiver measures now: the modes above it would work here.",
        );
        let mut line_done = false;
        let snr_line = |ui: &mut Ui, v: f64| {
            ui.horizontal(|ui| {
                let w = ui.available_width();
                let (r, _) = ui.allocate_exact_size(vec2(w, 14.0), Sense::hover());
                let p = ui.painter();
                p.line_segment(
                    [pos2(r.left(), r.center().y), pos2(r.right(), r.center().y)],
                    Stroke::new(1.0, VFO),
                );
                let text = format!(" SNR now {v:.1} dB ");
                let g = p.layout_no_wrap(text, FontId::proportional(10.5), VFO);
                let at = pos2(
                    r.right() - g.size().x - 8.0,
                    r.center().y - g.size().y / 2.0,
                );
                p.rect_filled(egui::Rect::from_min_size(at, g.size()), 0.0, PANEL);
                p.galley(at, g, VFO);
            });
        };
        for (i, mc) in LADDER.iter().enumerate() {
            let thr = hamdrm_engine::threshold_db(i, s.msc.layout);
            if let Some(v) = snr
                && !line_done
                && thr > v
            {
                snr_line(ui, v);
                line_done = true;
            }
            let one = SuperSettings {
                mode: i,
                ..self.super_settings()
            };
            let rate = match (one.block(s), one.group_seconds(s)) {
                (Some((bytes, blocks)), Some(t)) => (bytes * blocks * 8) as f64 / t,
                _ => 0.0,
            };
            let selected = self.prefs.super_mode == i;
            let colour = match snr {
                _ if selected => WHITE,
                Some(v) if thr <= v => GOOD,
                Some(_) => FAINT,
                None => TEXT,
            };
            let text = format!(
                "{i:>2}  {:<11} {thr:>5.1} dB  {rate:>5.0} bit/s",
                mc.to_string()
            );
            if ui
                .selectable_label(
                    selected,
                    RichText::new(text).monospace().size(11.5).color(colour),
                )
                .clicked()
            {
                self.prefs.super_mode = i;
                // A transmission in progress changes at the next group limit.
                if self.view.tx.is_some() {
                    self.engine.send(Command::SuperMode(i));
                }
            }
        }
        if let Some(v) = snr
            && !line_done
        {
            snr_line(ui, v);
        }
    }

    /// The SuperHAMDRM receiver: mode, blocks, and the file in reception.
    fn super_receiving(&mut self, ui: &mut Ui) {
        let Some(v) = self.view.superrx.clone() else {
            return;
        };
        let fresh = v.last.elapsed().as_secs_f64() < 30.0;
        if !fresh && v.file.is_none() {
            return;
        }
        let (n, d) = v.ofdm.guard_ratio();
        ui.label(
            RichText::new(format!(
                "Super {} · {} · guard {n}/{d}{} · {}",
                v.mode,
                LADDER[v.mode],
                if v.depth > 1 {
                    format!(" · interleave {}", v.depth)
                } else {
                    String::new()
                },
                if v.snr_db.is_nan() {
                    "waiting for the first group".to_string()
                } else {
                    format!("{:.1} dB", v.snr_db)
                }
            ))
            .color(if fresh { GOOD } else { DIM }),
        );
        // The newest blocks: good or lost.
        let w = ui.available_width();
        let (r, _) = ui.allocate_exact_size(vec2(w, 10.0), Sense::hover());
        let p = ui.painter();
        p.rect_filled(r, 2.0, WELL_BAR);
        let dx = (w / v.blocks.len().max(40) as f32).max(1.0);
        for (i, &ok) in v.blocks.iter().enumerate() {
            let x = r.left() + i as f32 * dx;
            p.rect_filled(
                egui::Rect::from_min_size(pos2(x, r.top()), vec2((dx - 1.0).max(1.0), r.height())),
                0.0,
                if ok { GOOD } else { BAD },
            );
        }
        ui.label(
            RichText::new(format!("LDPC iterations {:?}", v.iterations))
                .color(DIM)
                .size(10.5),
        );
        if let Some((have, need)) = v.file {
            let (good, lost) = v.file_blocks;
            ui.add(
                egui::ProgressBar::new(have as f32 / need.max(1) as f32)
                    .text(format!("{have} of {need} parts  ({lost} blocks lost)")),
            );
            // As the engine counts: the missing blocks at the loss so far, plus one.
            let pass = (good as f64 / (good + lost).max(1) as f64).max(0.25);
            let ask = ((need - have) as f64 / pass).ceil() as usize + 1;
            let busy = self.view.tx.is_some();
            if ui
                .add_enabled(
                    !busy,
                    egui::Button::new(format!("Ask for {ask} more parts")).small(),
                )
                .on_hover_text(
                    "Sends a short request in the mode of the file. The sender then \
                     sends new blocks; any of them fill the file.",
                )
                .clicked()
            {
                self.engine.send(Command::SendSuperRequest(self.settings()));
            }
        }
        ui.add_space(4.0);
    }

    // ---------------------------------------------------------------- transmit
    fn transmit(&mut self, ui: &mut Ui) {
        heading(ui, "Transmit");
        let busy = self.view.tx.is_some();
        ui.horizontal(|ui| {
            // 0 HamDRM, 1 SuperHAMDRM, 2 SuperTEST, 3 Carousel.
            let mut kind = match (self.carousel_on, self.prefs.super_on, self.prefs.super_test) {
                (true, _, _) => 3,
                (false, false, _) => 0,
                (false, true, false) => 1,
                (false, true, true) => 2,
            };
            ui.selectable_value(&mut kind, 0, "HamDRM")
                .on_hover_text("The modes of EasyPal, EasyDRF and QSSTV.");
            ui.selectable_value(&mut kind, 1, "SuperHAMDRM")
                .on_hover_text(
                    "DecHAMDRM's own modes: LDPC + BCH codes and a fountain code for the \
                     file. Only DecHAMDRM receives them.",
                );
            ui.selectable_value(&mut kind, 2, "SuperTEST")
                .on_hover_text(
                    "A test: SuperHAMDRM with a slow BPSK message (mode, interleaver, ".to_string()
                        + "group timing; 30 bits each 1.6 s) on the 725 and 1850 Hz pilots, and "
                        + "a FAC in BPSK. The tones of the pilots stay. See the TEST constellation.",
                );
            ui.selectable_value(&mut kind, 3, "Carousel").on_hover_text(
                "Sends a .rnei file: a radiogram page and its pictures, all files in \
                 pass 1, then all files again in pass 2. The file holds the mode.",
            );
            self.carousel_on = kind == 3;
            if kind != 3 {
                self.prefs.super_on = kind != 0;
                self.prefs.super_test = kind == 2;
            }
        });
        if self.carousel_on {
            self.carousel_tx(ui, busy);
        } else {
            let sup_on = self.prefs.super_on;
            egui::Grid::new("txset")
            .num_columns(2)
            .spacing([8.0, 4.0])
            .show(ui, |ui| {
                ui.label("Callsign");
                ui.add(
                    egui::TextEdit::singleline(&mut self.prefs.call)
                        .char_limit(9)
                        .desired_width(110.0),
                );
                ui.end_row();
                ui.label("Mode");
                ui.horizontal(|ui| {
                    for m in Mode::ALL {
                        ui.selectable_value(&mut self.prefs.mode, m, m.to_string());
                    }
                });
                ui.end_row();
                ui.label("Bandwidth");
                ui.horizontal(|ui| {
                    let four = sup_on && self.prefs.super_four;
                    for (bw, text) in [(Bandwidth::Narrow, "2.3 kHz"), (Bandwidth::Wide, "2.5 kHz")] {
                        if ui
                            .selectable_label(!four && self.prefs.bandwidth == bw, text)
                            .clicked()
                        {
                            self.prefs.bandwidth = bw;
                            self.prefs.super_four = false;
                        }
                    }
                    if sup_on
                        && ui
                            .selectable_label(four, "4 kHz")
                            .on_hover_text(
                                "SuperHAMDRM and SuperTEST only: the same signal with more \
                                 carriers, from 400 Hz to 4.3 kHz, and a fourth pilot at \
                                 3725 Hz. About 1.8 times the speed. The path must pass \
                                 audio to 4.4 kHz (an AM or FM transmitter, not an SSB \
                                 filter of 2.7 kHz). The same level of each carrier needs \
                                 2.2 dB more SNR in 2.5 kHz.",
                            )
                            .clicked()
                    {
                        self.prefs.super_four = true;
                    }
                });
                ui.end_row();
                if sup_on {
                    self.super_rows(ui);
                    return;
                }
                ui.label("QAM");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.prefs.qam, Qam::Qam4, "4");
                    ui.selectable_value(&mut self.prefs.qam, Qam::Qam16, "16");
                    ui.selectable_value(&mut self.prefs.qam, Qam::Qam64, "64");
                });
                ui.end_row();
                ui.label("Protection");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.prefs.protection, 0, "normal");
                    ui.selectable_value(&mut self.prefs.protection, 1, "low");
                    if self.prefs.qam == Qam::Qam4 && self.prefs.protection == 0 {
                        ui.label(RichText::new("non-compliant").color(WARN).size(10.5))
                            .on_hover_text(
                                "HamDRM has a single 4-QAM code, rate 3/5: that is 4-QAM low                                  here. 4-QAM normal is DecHAMDRM's own rate 1/2 (as 16- and                                  64-QAM normal are): more robust, but EasyPal, EasyDRF and                                  QSSTV cannot receive it. Pick low to work with them.",
                            );
                    }
                    ui.checkbox(&mut self.prefs.long, "long interleave");
                });
                ui.end_row();
                ui.label("Reed–Solomon");
                ui.horizontal(|ui| {
                    for (v, t) in [(0u8, "off"), (1, "1"), (2, "2"), (3, "3"), (4, "4")] {
                        ui.selectable_value(&mut self.prefs.rs, v, t);
                    }
                });
                ui.end_row();
                ui.label("Lead-in");
                ui.add(egui::Slider::new(&mut self.prefs.lead_in, 0..=24).suffix(" seg"));
                ui.end_row();
            });
            let s = self.settings();
            let sup = self.super_settings();
            if sup_on {
                self.ladder(ui, &s);
            } else {
                let bytes = hamdrm_engine::frame_bytes(&s.msc);
                ui.label(
                    RichText::new(format!(
                        "{} bytes / 400 ms  ≈ {:.0} bit/s",
                        bytes,
                        (bytes - 14) as f64 * 8.0 / 0.4
                    ))
                    .color(DIM),
                );
            }
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                if ui.button("Add files…").clicked()
                    && let Some(f) = rfd::FileDialog::new().pick_files()
                {
                    self.queue.extend(f);
                }
                if ui.button("Picture → JP2…").clicked()
                    && let Some(f) = rfd::FileDialog::new()
                        .add_filter(
                            "Pictures",
                            &["jpg", "jpeg", "png", "bmp", "gif", "webp", "jp2", "j2k"],
                        )
                        .pick_file()
                {
                    self.open_transcoder(&f);
                }
                if ui.button("Clear").clicked() {
                    self.queue.clear();
                }
            });
            for q in &self.queue {
                let size = std::fs::metadata(q).map(|m| m.len()).unwrap_or(0);
                let text = if sup_on {
                    let name = file_label(q);
                    // The size after compression: found one time for each file.
                    let packed = match self.packed.get(q) {
                        Some(&(of, p)) if of == size => p,
                        _ => {
                            let p = hamdrm_engine::super_packed_size(q).unwrap_or(size as usize);
                            self.packed.insert(q.clone(), (size, p));
                            p
                        }
                    };
                    let bytes = if packed < size as usize {
                        format!("{size} B as {packed} B")
                    } else {
                        format!("{size} B")
                    };
                    match hamdrm_engine::super_estimate(&s, &sup, packed, name.len()) {
                        Some((k, secs)) => format!("{name}  {bytes}  {k} parts  ~{secs:.0} s"),
                        None => format!("{name}  {size} B"),
                    }
                } else {
                    let secs = hamdrm_engine::estimate_seconds(&s, size as usize);
                    format!("{}  {} B  ~{secs:.0} s", file_label(q), size)
                };
                ui.label(RichText::new(text).color(TEXT));
            }
            if self.queue.is_empty() {
                ui.label(RichText::new("drop files here or add them").color(FAINT));
            }
            ui.horizontal(|ui| {
                if ui.add_enabled(busy, egui::Button::new("Stop")).clicked() {
                    self.engine.send(Command::StopTx);
                    self.tuning = false;
                }
                if ui.toggle_value(&mut self.tuning, "Tune").changed() {
                    let sup = self.prefs.super_on.then(|| self.super_settings());
                    self.engine.send(Command::Tune(self.tuning, s.clone(), sup));
                }
                let to_file = ui
                    .add_enabled(
                        !busy && !self.queue.is_empty(),
                        egui::Button::new("TX to file…"),
                    )
                    .on_hover_text(
                        "Writes the transmission of the queue into a WAV file (48 kHz, \
 \
                     mono). Nothing goes to the sound output and nothing is keyed.",
                    )
                    .on_disabled_hover_text("Add a file first.");
                if to_file.clicked()
                    && let Some(path) = rfd::FileDialog::new()
                        .add_filter("WAV", &["wav"])
                        .set_file_name("dechamdrm-tx.wav")
                        .save_file()
                {
                    self.send_queue(Some(path));
                }
            });
            if sup_on && let Some(sent) = self.view.super_sent.clone() {
                // A repeat: new blocks of the last file. A request sets the number.
                if let Some(n) = sent.requested
                    && self.more_seen != sent.requested
                {
                    self.more_blocks = n;
                }
                self.more_seen = sent.requested;
                if self.more_blocks == 0 {
                    self.more_blocks = sent.symbols.div_ceil(4).max(1);
                }
                ui.horizontal(|ui| {
                ui.add(
                    egui::DragValue::new(&mut self.more_blocks)
                        .range(1..=4096)
                        .suffix(" parts"),
                );
                let b = ui
                    .add_enabled(!busy, egui::Button::new("Send more"))
                    .on_hover_text(format!(
                        "New repair parts of {} ({} sent, the file is {}), in the mode that is set now. Any of them helps a receiver that is not complete.",
                        sent.name, sent.sent, sent.symbols
                    ));
                if b.clicked() {
                    self.engine
                        .send(Command::SendSuperMore(self.more_blocks, s.clone(), sup));
                }
                if let Some(n) = sent.requested {
                    ui.label(RichText::new(format!("request: {n}")).color(AMBER));
                }
            });
            }
        }
        let s = self.settings();
        ui.horizontal(|ui| {
            ui.add(
                egui::TextEdit::singleline(&mut self.id_text)
                    .desired_width(120.0)
                    .hint_text("waterfall text"),
            );
            if ui.add_enabled(!busy, egui::Button::new("ID")).clicked() {
                let t = if self.id_text.trim().is_empty() {
                    self.prefs.call.clone()
                } else {
                    self.id_text.clone()
                };
                self.engine.send(Command::SendWaterfall(t, s.clone()));
            }
        });
        if let Some(t) = &self.view.tx {
            ui.label(RichText::new(&t.what).color(BAD));
            if t.total_s > 0.0 {
                ui.add(
                    egui::ProgressBar::new((t.done_s / t.total_s) as f32)
                        .text(format!("{:.0} / {:.0} s", t.done_s, t.total_s)),
                );
            }
        }
        // Voice
        ui.add_space(6.0);
        heading(ui, "Voice");
        ui.horizontal(|ui| {
            ui.selectable_value(
                &mut self.prefs.voice,
                VoiceKind::Neural,
                "Neural (DecHAMDRM)",
            );
            ui.selectable_value(&mut self.prefs.voice, VoiceKind::Lpc10, "LPC-10 (EasyDRF)");
        });
        let neural_missing = self.prefs.voice == VoiceKind::Neural && !self.view.neural_ready;
        if neural_missing {
            ui.label(RichText::new("neural voice weights not downloaded (Settings)").color(WARN));
        }
        // The large TX button: it sends what the switch selects.
        ui.add_space(8.0);
        ui.horizontal(|ui| {
            ui.label(RichText::new("TX sends").color(DIM));
            ui.selectable_value(&mut self.prefs.tx_voice, false, "Files");
            ui.selectable_value(&mut self.prefs.tx_voice, true, "Voice");
        });
        let voice = self.prefs.tx_voice;
        let ready = if voice {
            !neural_missing
        } else if self.carousel_on {
            self.carousel_ready()
        } else {
            !self.queue.is_empty()
        };
        let (text, fill) = if busy {
            ("■  STOP", Color32::from_rgb(235, 40, 40))
        } else {
            (
                if voice { "TALK" } else { "SEND" },
                if ready {
                    Color32::from_rgb(170, 24, 24)
                } else {
                    Color32::from_rgb(70, 30, 30)
                },
            )
        };
        let size = [ui.available_width(), 46.0];
        let tx = ui
            .add_enabled_ui(busy || ready, |ui| {
                // add_sized puts the text in the centre of the button.
                ui.add_sized(
                    size,
                    egui::Button::new(RichText::new(text).size(22.0).strong().color(WHITE))
                        .fill(fill),
                )
            })
            .inner
            .on_disabled_hover_text(if voice {
                "The neural voice weights are not downloaded (Settings)."
            } else if self.carousel_on {
                "Open a .rnei file first."
            } else {
                "Add a file first."
            });
        if tx.clicked() {
            if busy && self.voice_on {
                self.voice_on = false;
                self.voice_since = None;
                self.engine
                    .send(Command::Voice(false, s.clone(), self.prefs.voice));
            } else if busy {
                self.engine.send(Command::StopTx);
                self.tuning = false;
            } else if voice {
                self.voice_on = true;
                self.voice_since = None;
                self.engine
                    .send(Command::Voice(true, s.clone(), self.prefs.voice));
            } else if self.carousel_on {
                self.send_carousel(None);
            } else {
                self.send_queue(None);
            }
        }
        // The level of the transmit sound: live, also during a transmission.
        ui.horizontal(|ui| {
            ui.label("TX level");
            ui.spacing_mut().slider_width = (ui.available_width() - 70.0).max(60.0);
            ui.add(
                egui::Slider::new(&mut self.prefs.tx_db, -30.0..=0.0)
                    .step_by(1.0)
                    .suffix(" dB"),
            )
            .on_hover_text(
                "The level of the transmit sound, below the RMS level of the settings. "
                    .to_string()
                    + "It changes at once, also during a transmission.",
            );
        });
        if self.tx_db_sent != Some(self.prefs.tx_db) {
            self.tx_db_sent = Some(self.prefs.tx_db);
            self.engine.send(Command::TxLevel(self.prefs.tx_db));
        }
        // BSR requests
        if !self.view.bsrs.is_empty() {
            ui.add_space(6.0);
            heading(ui, "Repeat requests");
            for b in self
                .view
                .bsrs
                .iter()
                .rev()
                .take(4)
                .cloned()
                .collect::<Vec<_>>()
            {
                ui.horizontal(|ui| {
                    let who = b.from.clone().unwrap_or_else(|| "?".into());
                    match &b.ours {
                        Some(n) => {
                            ui.label(
                                RichText::new(format!(
                                    "{who}: {} seg of {n}",
                                    b.request.missing.len()
                                ))
                                .color(TEXT),
                            );
                            if ui.add_enabled(!busy, egui::Button::new("Repair")).clicked() {
                                self.engine
                                    .send(Command::SendRepair(b.request.clone(), self.settings()));
                            }
                        }
                        None => {
                            ui.label(
                                RichText::new(format!(
                                    "{who}: {} seg, not ours",
                                    b.request.missing.len()
                                ))
                                .color(FAINT),
                            );
                        }
                    }
                });
            }
        }
    }

    /// Hybrid pointers whose picture has not been fetched (yet).
    fn hybrids(&mut self, ui: &mut Ui) {
        use hamdrm_engine::HybridState;
        for h in self.view.hybrids.clone().iter().rev() {
            if h.state == HybridState::Done {
                continue;
            }
            ui.horizontal(|ui| {
                ui.add_sized(
                    [40.0, 40.0],
                    egui::Label::new(RichText::new("hybrid").color(AMBER).size(11.0)),
                );
                ui.vertical(|ui| {
                    ui.label(RichText::new(&h.name).color(TEXT));
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!(
                                "{}  picture is on {}",
                                h.from.as_deref().unwrap_or(""),
                                h.host
                            ))
                            .color(DIM)
                            .size(11.0),
                        );
                        match &h.state {
                            HybridState::Waiting => {
                                if ui.small_button("Fetch").clicked() {
                                    self.engine.send(Command::FetchHybrid(h.name.clone()));
                                }
                            }
                            HybridState::Fetching => {
                                ui.label(RichText::new("fetching…").color(AMBER).size(11.0));
                            }
                            HybridState::Failed(e) => {
                                ui.label(RichText::new(e).color(WARN).size(11.0));
                                if ui.small_button("Retry").clicked() {
                                    self.engine.send(Command::FetchHybrid(h.name.clone()));
                                }
                            }
                            HybridState::Done => {}
                        }
                    });
                });
            });
        }
    }

    fn gallery(&mut self, ui: &mut Ui, ctx: &egui::Context) {
        heading(ui, "Received");
        let files = self.view.files.clone();
        if files.is_empty() && self.view.hybrids.is_empty() {
            ui.label(RichText::new("no files yet").color(FAINT));
        }
        self.hybrids(ui);
        egui::ScrollArea::vertical()
            .id_salt("gallery")
            .max_height(260.0)
            .show(ui, |ui| {
                for f in files.iter().rev() {
                    let selected = self.viewing.as_ref() == Some(&f.path);
                    let resp = ui
                        .horizontal(|ui| {
                            if let Some((tex, size)) = self.image(ctx, &f.path) {
                                let s = 40.0 / size[0].max(size[1]) as f32;
                                ui.add(egui::Image::new((
                                    tex.id(),
                                    vec2(size[0] as f32 * s, size[1] as f32 * s),
                                )));
                            } else {
                                ui.add_sized(
                                    [40.0, 40.0],
                                    egui::Label::new(RichText::new("file").color(FAINT)),
                                );
                            }
                            ui.vertical(|ui| {
                                ui.label(RichText::new(&f.name).color(if selected {
                                    WHITE
                                } else {
                                    TEXT
                                }));
                                ui.label(
                                    RichText::new(format!(
                                        "{}  {} B",
                                        f.from.as_deref().unwrap_or(""),
                                        f.bytes
                                    ))
                                    .color(DIM)
                                    .size(11.0),
                                );
                            });
                        })
                        .response
                        .interact(Sense::click());
                    if resp.clicked() {
                        self.viewing = Some(f.path.clone());
                        self.preview = None;
                    }
                }
            });
    }

    fn log(&self, ui: &mut Ui) {
        heading(ui, "Log");
        egui::ScrollArea::vertical()
            .id_salt("log")
            .stick_to_bottom(true)
            .show(ui, |ui| {
                for l in &self.view.log {
                    ui.label(RichText::new(l).color(DIM).size(11.0).monospace());
                }
            });
    }

    // ---------------------------------------------------------------- settings
    fn refresh_devices(&mut self) {
        use hamdrm_engine::decdsss_audio::{list_input_devices, list_output_devices};
        self.inputs = list_input_devices()
            .map(|v| v.into_iter().map(|d| d.name).collect())
            .unwrap_or_default();
        self.outputs = list_output_devices()
            .map(|v| v.into_iter().map(|d| d.name).collect())
            .unwrap_or_default();
        self.ports = decdsss_rig::ports().into_iter().map(|p| p.name).collect();
    }

    // ---------------------------------------------------------------- JPEG 2000
    fn open_transcoder(&mut self, path: &std::path::Path) {
        let Some(img) = transcode::open_picture(path) else {
            eprintln!("cannot read {}", path.display());
            return;
        };
        let src = std::sync::Arc::new(img);
        let rgba = src.to_rgba8();
        let size = [rgba.width() as usize, rgba.height() as usize];
        let settings = transcode::Settings {
            quality: self.prefs.jp2_quality,
            max_side: self.prefs.jp2_side,
        };
        self.transcoder.request(src.clone(), settings);
        self.jp2 = Some(Jp2Window {
            name: path
                .file_stem()
                .map(|n| n.to_string_lossy().to_string())
                .unwrap_or_else(|| "picture".into()),
            source: src,
            source_tex: None,
            source_rgba: Some((rgba.into_raw(), size)),
            settings,
            result: None,
            result_tex: None,
            error: None,
        });
    }

    fn jp2_window(&mut self, ctx: &egui::Context) {
        // Collect the newest encode even while the window is being closed.
        let polled = self.transcoder.poll();
        let Some(w) = &mut self.jp2 else { return };
        match polled {
            Some(Ok(e)) => {
                let img = ColorImage::from_rgba_unmultiplied(e.size, &e.rgba);
                match &mut w.result_tex {
                    Some(t) => t.set(img, TextureOptions::LINEAR),
                    None => {
                        w.result_tex =
                            Some(ctx.load_texture("jp2-result", img, TextureOptions::LINEAR))
                    }
                }
                w.error = None;
                w.result = Some(e);
            }
            Some(Err(e)) => w.error = Some(e),
            None => {}
        }
        if let Some((rgba, size)) = w.source_rgba.take() {
            let img = ColorImage::from_rgba_unmultiplied(size, &rgba);
            w.source_tex = Some((
                ctx.load_texture("jp2-source", img, TextureOptions::LINEAR),
                size,
            ));
        }
        let tx_settings = {
            let p = &self.prefs;
            TxSettings {
                msc: MscConfig {
                    layout: Layout::new(p.mode, p.bandwidth),
                    qam: p.qam,
                    protection: p.protection,
                    interleave: if p.long {
                        Interleave::Long
                    } else {
                        Interleave::Short
                    },
                },
                call: p.call.clone(),
                rs: p.rs,
                lead_in: p.lead_in,
                dc_freq: p.dc_freq,
                rms: p.level,
            }
        };
        let mut open = true;
        let mut add = false;
        let before = w.settings;
        egui::Window::new("Picture → JPEG 2000")
            .open(&mut open)
            .default_size([900.0, 560.0])
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label("Quality");
                    ui.add(egui::Slider::new(&mut w.settings.quality, 1..=100));
                    ui.add_space(12.0);
                    ui.label("Longest side");
                    ui.add(
                        egui::Slider::new(&mut w.settings.max_side, 96..=1280)
                            .logarithmic(true)
                            .suffix(" px"),
                    );
                });
                ui.horizontal(|ui| {
                    match &w.result {
                        Some(r) => {
                            let secs = hamdrm_engine::estimate_seconds(&tx_settings, r.jp2.len());
                            ui.label(
                                RichText::new(format!(
                                    "{} × {}   {} bytes   ≈ {:.0} s on air ({})   encoded in {} ms",
                                    r.size[0],
                                    r.size[1],
                                    r.jp2.len(),
                                    secs,
                                    tx_settings.msc,
                                    r.millis
                                ))
                                .color(WHITE)
                                .strong(),
                            );
                        }
                        None => {
                            ui.label(RichText::new("encoding…").color(DIM));
                        }
                    }
                    if self.transcoder.busy() {
                        ui.spinner();
                    }
                    if let Some(e) = &w.error {
                        ui.label(RichText::new(e).color(BAD));
                    }
                });
                ui.horizontal(|ui| {
                    let ready = w.result.as_ref().is_some_and(|r| r.settings == w.settings)
                        && !self.transcoder.busy();
                    if ui
                        .add_enabled(
                            ready,
                            egui::Button::new(RichText::new("Add to send queue").strong()),
                        )
                        .clicked()
                    {
                        add = true;
                    }
                    ui.label(
                        RichText::new("left: original   right: what the other station will see")
                            .color(DIM),
                    );
                });
                ui.separator();
                let avail = ui.available_size();
                let half = vec2((avail.x - 10.0) / 2.0, avail.y.max(200.0));
                ui.horizontal(|ui| {
                    let show = |ui: &mut Ui, tex: Option<(&TextureHandle, [usize; 2])>| {
                        let (rect, _) = ui.allocate_exact_size(half, Sense::hover());
                        ui.painter().rect_filled(rect, 3.0, WELL);
                        if let Some((t, size)) = tex {
                            let sc = (half.x / size[0] as f32).min(half.y / size[1] as f32);
                            let sz = vec2(size[0] as f32 * sc, size[1] as f32 * sc);
                            ui.painter().image(
                                t.id(),
                                egui::Rect::from_center_size(rect.center(), sz),
                                egui::Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
                                Color32::WHITE,
                            );
                        }
                    };
                    show(ui, w.source_tex.as_ref().map(|(t, s)| (t, *s)));
                    show(
                        ui,
                        w.result_tex
                            .as_ref()
                            .zip(w.result.as_ref())
                            .map(|(t, r)| (t, r.size)),
                    );
                });
            });
        if w.settings != before {
            self.transcoder.request(w.source.clone(), w.settings);
            self.prefs.jp2_quality = w.settings.quality;
            self.prefs.jp2_side = w.settings.max_side;
        }
        if add && let Some(r) = &w.result {
            let dir = transcode::tx_dir();
            let _ = std::fs::create_dir_all(&dir);
            let path = dir.join(format!("{}.jp2", w.name));
            match std::fs::write(&path, &r.jp2) {
                Ok(()) => {
                    self.queue.push(path);
                    open = false;
                }
                Err(e) => w.error = Some(e.to_string()),
            }
        }
        if !open {
            self.jp2 = None;
        }
    }

    fn settings_window(&mut self, ctx: &egui::Context) {
        let mut open = self.show_settings;
        let mut apply = false;
        // Sound devices take effect as soon as they are picked; the rest on Apply or
        // when the window closes.
        let before = (
            self.prefs.mic.clone(),
            self.prefs.speaker.clone(),
            self.prefs.mic_gain,
            self.prefs.input.clone(),
            self.prefs.output.clone(),
        );
        egui::Window::new("Settings")
            .open(&mut open)
            .resizable(false)
            .show(ctx, |ui| {
                egui::Grid::new("set")
                    .num_columns(2)
                    .spacing([10.0, 6.0])
                    .show(ui, |ui| {
                        ui.label("Receive from");
                        combo(
                            ui,
                            "in",
                            &mut self.prefs.input,
                            &self.inputs,
                            "system default",
                        );
                        ui.end_row();
                        ui.label("Transmit to");
                        combo(
                            ui,
                            "out",
                            &mut self.prefs.output,
                            &self.outputs,
                            "system default",
                        );
                        ui.end_row();
                        ui.label("TX level");
                        ui.add(egui::Slider::new(&mut self.prefs.level, 0.02..=0.5).text("RMS"));
                        ui.end_row();
                        ui.label("Carrier 0 at");
                        ui.add(
                            egui::Slider::new(&mut self.prefs.dc_freq, 200.0..=600.0).suffix(" Hz"),
                        );
                        ui.end_row();
                        ui.label("PTT");
                        egui::ComboBox::from_id_salt("pttm")
                            .selected_text(self.prefs.ptt.method.label())
                            .show_ui(ui, |ui| {
                                for m in Method::ALL {
                                    ui.selectable_value(&mut self.prefs.ptt.method, m, m.label());
                                }
                            });
                        ui.end_row();
                        ui.label("CAT");
                        ui.horizontal(|ui| {
                            ui.checkbox(&mut self.prefs.ptt.cat, "on");
                            egui::ComboBox::from_id_salt("rig")
                                .selected_text(self.prefs.ptt.rig.model.name())
                                .show_ui(ui, |ui| {
                                    for m in Model::ALL {
                                        if ui
                                            .selectable_label(
                                                self.prefs.ptt.rig.model == m,
                                                m.label(),
                                            )
                                            .clicked()
                                        {
                                            self.prefs.ptt.rig = decdsss_rig::Settings::new(
                                                m,
                                                &self.prefs.ptt.rig.port,
                                            );
                                        }
                                    }
                                });
                        });
                        ui.end_row();
                        ui.label("CAT port");
                        combo(
                            ui,
                            "catport",
                            &mut self.prefs.ptt.rig.port,
                            &self.ports,
                            "—",
                        );
                        ui.end_row();
                        ui.label("DTR/RTS port");
                        combo(
                            ui,
                            "pttport",
                            &mut self.prefs.ptt.ptt_port,
                            &self.ports,
                            "CAT port",
                        );
                        ui.end_row();
                        ui.label("Lead / tail");
                        ui.horizontal(|ui| {
                            ui.add(
                                egui::DragValue::new(&mut self.prefs.ptt.lead_ms)
                                    .range(0..=2000)
                                    .suffix(" ms"),
                            );
                            ui.add(
                                egui::DragValue::new(&mut self.prefs.ptt.tail_ms)
                                    .range(0..=2000)
                                    .suffix(" ms"),
                            );
                        });
                        ui.end_row();
                        ui.label("Microphone");
                        combo(
                            ui,
                            "mic",
                            &mut self.prefs.mic,
                            &self.inputs,
                            "system default",
                        );
                        ui.end_row();
                        ui.label("Mic gain");
                        ui.add(
                            egui::Slider::new(&mut self.prefs.mic_gain, 0.1..=8.0)
                                .logarithmic(true),
                        );
                        ui.end_row();
                        ui.label("Voice to");
                        combo(
                            ui,
                            "spk",
                            &mut self.prefs.speaker,
                            &self.outputs,
                            "system default",
                        );
                        ui.end_row();
                        ui.label("Neural voice");
                        ui.horizontal(|ui| {
                            if self.view.neural_ready {
                                ui.label(RichText::new("weights present").color(GOOD));
                            } else if self.downloading.is_some() {
                                ui.spinner();
                                ui.label("downloading 385 MB…");
                            } else if ui
                                .button("Download weights (385 MB, kyutai/mimi)")
                                .clicked()
                            {
                                self.downloading = Some(std::thread::spawn(
                                    hamdrm_engine::download_neural_weights,
                                ));
                            }
                        });
                        ui.end_row();
                        ui.label("BSR");
                        ui.checkbox(
                            &mut self.prefs.auto_bsr,
                            "answer repeat requests for my files automatically",
                        );
                        ui.end_row();
                        ui.label("Hybrid");
                        ui.checkbox(
                            &mut self.prefs.hybrid_fetch,
                            "fetch hybrid pictures from the sender's FTP server without asking",
                        )
                        .on_hover_text(
                            "EasyPal hybrid mode sends only a pointer over the air; the picture is \
                             downloaded from a server the transmitting station names. Off: each \
                             pointer gets a Fetch button.",
                        );
                        ui.end_row();
                        ui.label("Received files");
                        ui.label(self.prefs.out_dir.display().to_string());
                        ui.end_row();
                    });
                if let Err(e) = self.prefs.ptt.check() {
                    ui.label(RichText::new(e).color(WARN));
                }
                if ui.button("Apply").clicked() {
                    apply = true;
                }
            });
        // Closing the window with its X applies too (it used to drop the changes).
        apply |= self.show_settings && !open;
        self.show_settings = open;
        let voice_changed = before.0 != self.prefs.mic
            || before.1 != self.prefs.speaker
            || before.2 != self.prefs.mic_gain;
        let input_changed = before.3 != self.prefs.input;
        let output_changed = before.4 != self.prefs.output;
        if apply || input_changed {
            let dev = none_if_empty(&self.prefs.input);
            match &self.view.diversity {
                // Live I/Q stays live I/Q, on the new device.
                Some(d) if d.live => self.engine.send(Command::SetInput(Input::IqSound(dev))),
                // I/Q recordings keep playing when the device did not change.
                Some(_) if !input_changed => {}
                _ => self.engine.send(Command::SetInput(Input::Sound(dev))),
            }
        }
        if apply || output_changed {
            self.engine
                .send(Command::SetOutput(none_if_empty(&self.prefs.output)));
        }
        if apply {
            self.engine.send(Command::SetPtt(self.prefs.ptt.clone()));
            self.engine
                .send(Command::SetHybridFetch(self.prefs.hybrid_fetch));
        }
        if apply || voice_changed {
            self.engine.send(Command::SetAudioDevices {
                mic: none_if_empty(&self.prefs.mic),
                speaker: none_if_empty(&self.prefs.speaker),
                mic_gain: self.prefs.mic_gain,
            });
        }
        if (apply || voice_changed || input_changed || output_changed) && self.save_prefs {
            self.prefs.save();
        }
    }
}

impl eframe::App for App {
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.view = self.engine.with_view(|v| v.clone());
        if self.view.files.len() > self.files_seen {
            self.files_seen = self.view.files.len();
            self.viewing = self.view.files.last().map(|f| f.path.clone());
            self.preview = None;
        }
        self.update_preview(ctx);
        self.update_waterfall(ctx);
        if self.downloading.as_ref().is_some_and(|h| h.is_finished())
            && let Some(h) = self.downloading.take()
        {
            match h.join() {
                Ok(Ok(p)) => eprintln!("weights saved to {}", p.display()),
                Ok(Err(e)) => eprintln!("download failed: {e}"),
                Err(_) => {}
            }
        }
        // A voice transmission the engine ended (or refused) releases the button.
        if self.voice_on
            && self
                .view
                .tx
                .as_ref()
                .is_none_or(|t| !t.what.starts_with("voice"))
            && self.voice_grace()
        {
            self.voice_on = false;
        }
        if self
            .send_after
            .is_some_and(|t| self.started.elapsed().as_secs_f64() >= t)
        {
            self.send_after = None;
            let to = self.send_to.take();
            if self.carousel_on {
                self.send_carousel(to);
            } else {
                self.send_queue(to);
            }
        }
        if let Some((t, n)) = &mut self.fps {
            *n += 1;
            if t.elapsed().as_secs_f64() >= 1.0 {
                eprintln!("fps {n}{}", if self.view.tx.is_some() { " tx" } else { "" });
                *t = Instant::now();
                *n = 0;
            }
        }
        self.screenshot(ctx);
        // Every display frame: the constellations follow the signal symbol by symbol.
        ctx.request_repaint();
    }

    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        // Drag and drop to the transmit queue.
        let dropped: Vec<PathBuf> = ui.input(|i| {
            i.raw
                .dropped_files
                .iter()
                .map(|f| f.path().to_path_buf())
                .collect()
        });
        // A dropped .rnei file goes to the Carousel kind, the others to the queue.
        for f in dropped {
            if rneiui::is_rnei(&f) {
                self.load_carousel(&f);
            } else {
                self.queue.push(f);
            }
        }
        let plain = |fill: Color32, m: i8| Frame::new().fill(fill).inner_margin(Margin::same(m));
        egui::Panel::top("top")
            .frame(plain(PANEL, 6))
            .show(ui, |ui| self.top_bar(ui));
        egui::Panel::left("rx")
            .frame(plain(PANEL, 8))
            .resizable(false)
            .default_size(290.0)
            .show(ui, |ui| {
                egui::ScrollArea::vertical()
                    .id_salt("rxs")
                    .show(ui, |ui| self.receiver(ui));
            });
        egui::Panel::right("tx")
            .frame(plain(PANEL, 8))
            .resizable(false)
            .default_size(330.0)
            .show(ui, |ui| {
                self.transmit(ui);
                ui.separator();
                self.gallery(ui, &ctx);
                ui.separator();
                self.log(ui);
            });
        egui::CentralPanel::default()
            .frame(plain(BG, 6))
            .show(ui, |ui| {
                let h = (ui.available_height() * 0.45).max(220.0);
                self.band(ui, h);
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.centre_tab, CentreTab::Picture, "Picture");
                    ui.selectable_value(&mut self.centre_tab, CentreTab::Report, "Report")
                        .on_hover_text("The numbers of each received file.");
                    ui.selectable_value(&mut self.centre_tab, CentreTab::Channel, "Channel");
                });
                match self.centre_tab {
                    CentreTab::Picture => self.viewer(ui, &ctx),
                    CentreTab::Report => {
                        if let rneiui::ReportAction::Open(p) =
                            rneiui::report_tab(ui, &self.view.report, &self.prefs.out_dir)
                            && let Err(e) = open_path(&p)
                        {
                            self.maker_error = Some(format!("{}: {e}", p.display()));
                        }
                    }
                    CentreTab::Channel => chantab::show(
                        ui,
                        &self.view.chain,
                        &self.view.status,
                        self.view
                            .status
                            .msc
                            .as_ref()
                            .map(|c| rxcard::needed_snr(c).0),
                        &mut self.fading_tex,
                        &self.palette,
                    ),
                }
            });
        if self.show_settings {
            self.settings_window(&ctx);
        }
        self.jp2_window(&ctx);
    }

    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        if self.save_prefs {
            self.prefs.save();
        }
    }
}

// ---------------------------------------------------------------- widgets
fn heading(ui: &mut Ui, t: &str) {
    ui.label(RichText::new(t).strong().color(WHITE).size(14.0));
}

fn pill(ui: &mut Ui, t: &str, c: Color32) {
    Frame::new()
        .fill(PANEL2)
        .corner_radius(8.0)
        .inner_margin(Margin::symmetric(8, 2))
        .show(ui, |ui| {
            ui.label(RichText::new(t).color(c).strong());
        });
}

fn level_meter(ui: &mut Ui, db: f64) {
    let (r, _) = ui.allocate_exact_size(vec2(120.0, 10.0), Sense::hover());
    let p = ui.painter();
    p.rect_filled(r, 2.0, WELL_BAR);
    let t = ((db + 60.0) / 60.0).clamp(0.0, 1.0) as f32;
    let col = if db > -3.0 {
        BAD
    } else if db > -10.0 {
        WARN
    } else {
        GOOD
    };
    p.rect_filled(
        egui::Rect::from_min_size(r.min, vec2(r.width() * t, r.height())),
        2.0,
        col,
    );
    ui.label(RichText::new(format!("{db:.0} dBFS")).color(DIM).size(11.0));
}

fn segment_strip(ui: &mut Ui, segs: &[bool], done: bool) {
    let w = ui.available_width();
    let (r, _) = ui.allocate_exact_size(vec2(w, 12.0), Sense::hover());
    let p = ui.painter();
    p.rect_filled(r, 2.0, WELL_BAR);
    if segs.is_empty() {
        return;
    }
    let dx = w / segs.len() as f32;
    // Gaps below the newest received segment are lost; beyond it, still to come.
    // (The last segment is sent early, with the lead-in: it does not count.)
    let newest = segs[..segs.len() - 1].iter().rposition(|&s| s).unwrap_or(0);
    for (i, &s) in segs.iter().enumerate() {
        let c = match (s, done) {
            (true, true) => GREEN_STRIP,
            (true, false) => GOOD,
            (false, _) if i < newest => BAD,
            (false, _) => PANEL2,
        };
        let x = r.left() + i as f32 * dx;
        p.rect_filled(
            egui::Rect::from_min_size(pos2(x, r.top()), vec2(dx.max(1.0), r.height())),
            0.0,
            c,
        );
    }
}

fn combo(ui: &mut Ui, id: &str, value: &mut String, options: &[String], default: &str) {
    let shown = if value.is_empty() {
        default.to_string()
    } else {
        value.clone()
    };
    egui::ComboBox::from_id_salt(id)
        .width(230.0)
        .selected_text(short(&shown))
        .show_ui(ui, |ui| {
            ui.selectable_value(value, String::new(), default);
            for o in options {
                ui.selectable_value(value, o.clone(), o);
            }
        });
}

fn short(s: &str) -> String {
    if s.chars().count() > 34 {
        format!("{}…", s.chars().take(33).collect::<String>())
    } else {
        s.to_string()
    }
}

fn file_label(p: &std::path::Path) -> String {
    p.file_name()
        .map(|n| n.to_string_lossy().to_string())
        .unwrap_or_default()
}

fn none_if_empty(s: &str) -> Option<String> {
    if s.is_empty() {
        None
    } else {
        Some(s.to_string())
    }
}

fn open_path(p: &std::path::Path) -> std::io::Result<()> {
    #[cfg(windows)]
    {
        std::process::Command::new("explorer")
            .arg(p)
            .spawn()
            .map(|_| ())
    }
    #[cfg(not(windows))]
    {
        std::process::Command::new("xdg-open")
            .arg(p)
            .spawn()
            .map(|_| ())
    }
}

fn main() -> eframe::Result {
    if std::env::args().nth(1).as_deref() == Some("--version") {
        println!("dechamdrm-gui {}", env!("CARGO_PKG_VERSION"));
        return Ok(());
    }
    let mut args = std::env::args().skip(1);
    let mut start_tab = CentreTab::Picture;
    let mut tx_rnei: Option<PathBuf> = None;
    let mut jp2_arg: Option<PathBuf> = None;
    let mut jp2_quality: Option<u32> = None;
    let (mut tx_qam, mut tx_prot): (Option<String>, Option<u8>) = (None, None);
    let mut tx_super: Option<usize> = None;
    let mut tx_voice = false;
    let mut tx_test = false;
    let mut tx_four = false;
    let mut send_after: Option<f64> = None;
    let mut send_to: Option<PathBuf> = None;
    let mut test_output: Option<String> = None;
    let mut fps = false;
    let mut queue: Vec<PathBuf> = Vec::new();
    let mut hybrid_fetch = false;
    let (mut file, mut speed, mut out_dir, mut shot_path, mut after) =
        (None, 1.0, None, None, 10.0);
    // --iq: the files are I/Q recordings of one AM broadcast, combined.
    let (mut iq, mut files) = (false, Vec::new());
    let mut iq_device: Option<String> = None;
    while let Some(a) = args.next() {
        match a.as_str() {
            "--speed" => speed = args.next().and_then(|v| v.parse().ok()).unwrap_or(1.0),
            "--out-dir" => out_dir = args.next().map(PathBuf::from),
            "--screenshot" => shot_path = args.next().map(PathBuf::from),
            "--tab" => {
                start_tab = match args.next().as_deref() {
                    Some("channel") => CentreTab::Channel,
                    Some("report") => CentreTab::Report,
                    _ => CentreTab::Picture,
                }
            }
            "--tx-file" => tx_rnei = args.next().map(PathBuf::from),
            "--jp2" => jp2_arg = args.next().map(PathBuf::from),
            "--jp2-quality" => jp2_quality = args.next().and_then(|v| v.parse().ok()),
            "--after" => after = args.next().and_then(|v| v.parse().ok()).unwrap_or(10.0),
            // Transmit settings for a screenshot (unattended runs use default settings).
            "--qam" => tx_qam = args.next(),
            "--prot" => tx_prot = args.next().and_then(|v| v.parse().ok()),
            // Show the SuperHAMDRM transmit card with this mode.
            "--super" => tx_super = args.next().and_then(|v| v.parse().ok()),
            "--super-test" => tx_test = true,
            "--super-4k" => tx_four = true,
            // Put this file into the transmit queue (for a screenshot).
            "--queue" => queue.extend(args.next().map(PathBuf::from)),
            // Set the TX switch to Voice, with LPC-10 (for a screenshot).
            "--tx-voice" => tx_voice = true,
            // Tests: send the queue after this number of seconds, into this output
            // device (an unattended run has no output without it), and print the
            // frames of the window in each second.
            "--send-after" => send_after = args.next().and_then(|v| v.parse().ok()),
            // With --send-after: write the transmission into this WAV file.
            "--send-to" => send_to = args.next().map(PathBuf::from),
            "--output" => test_output = args.next(),
            "--fps" => fps = true,
            "--hybrid-fetch" => hybrid_fetch = true,
            "--iq" => iq = true,
            // Live I/Q from this stereo input device (also in unattended runs).
            "--iq-device" => iq_device = args.next(),
            _ => {
                files.push(PathBuf::from(&a));
                file = Some(PathBuf::from(a));
            }
        }
    }
    let unattended = shot_path.is_some() || out_dir.is_some();
    let mut prefs = if unattended {
        Prefs::default()
    } else {
        Prefs::load()
    };
    if let Some(d) = &out_dir {
        prefs.out_dir = d.clone();
    }
    match tx_qam.as_deref() {
        Some("4") => prefs.qam = Qam::Qam4,
        Some("16") => prefs.qam = Qam::Qam16,
        Some("64") => prefs.qam = Qam::Qam64,
        _ => {}
    }
    prefs.hybrid_fetch |= hybrid_fetch;
    if tx_voice {
        prefs.tx_voice = true;
        prefs.voice = VoiceKind::Lpc10;
    }
    if let Some(m) = tx_super {
        prefs.super_on = true;
        prefs.super_mode = m.min(LADDER.len() - 1);
        prefs.super_test = tx_test;
        prefs.super_four = tx_four;
    }
    if let Some(p) = tx_prot {
        prefs.protection = p.min(1);
    }
    let input = match &file {
        Some(_) if iq => Input::Iq {
            paths: files,
            speed,
        },
        Some(p) => Input::File {
            path: p.clone(),
            speed,
        },
        None if iq_device.is_some() => Input::IqSound(iq_device.clone()),
        // Unattended runs without a file listen to nothing.
        None if unattended => Input::None,
        None => Input::Sound(none_if_empty(&prefs.input)),
    };
    let opts = Options {
        input,
        // Unattended runs never play anything.
        output: if let Some(o) = test_output {
            Some(o)
        } else if unattended {
            Some(String::new())
        } else {
            none_if_empty(&prefs.output)
        },
        ptt: if unattended {
            PttConfig::default()
        } else {
            prefs.ptt.clone()
        },
        out_dir: prefs.out_dir.clone(),
        rx: ReceiverConfig::default(),
        auto_bsr: prefs.auto_bsr,
        hybrid_fetch: prefs.hybrid_fetch,
        mic: none_if_empty(&prefs.mic),
        speaker: if unattended {
            Some(String::new())
        } else {
            none_if_empty(&prefs.speaker)
        },
        mic_gain: prefs.mic_gain,
    };
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1500.0, 900.0])
            .with_min_inner_size([1100.0, 650.0])
            .with_title("DecHAMDRM")
            .with_drag_and_drop(true),
        ..Default::default()
    };
    eframe::run_native(
        "DecHAMDRM",
        options,
        Box::new(move |cc| {
            theme::apply(&cc.egui_ctx);
            let mut app = App {
                engine: Engine::start(opts),
                view: View::default(),
                prefs,
                save_prefs: !unattended,
                iq_real_time: iq && speed == 1.0,
                queue,
                wf_tex: None,
                wf_pixels: Vec::new(),
                wf_seen: 0,
                wf_floor: -1000.0,
                wf_span: 3500.0,
                packed: Default::default(),
                palette: palette(),
                fading_tex: None,
                centre_tab: start_tab,
                voice_on: false,
                voice_since: None,
                downloading: None,
                images: HashMap::new(),
                viewing: None,
                files_seen: 0,
                previewer: progressive::Previewer::new(),
                preview: None,
                id_text: String::new(),
                more_blocks: 0,
                more_seen: None,
                tuning: false,
                tx_db_sent: None,
                show_settings: false,
                jp2: None,
                transcoder: transcode::Transcoder::new(),
                inputs: Vec::new(),
                outputs: Vec::new(),
                ports: Vec::new(),
                started: Instant::now(),
                send_after,
                carousel_on: false,
                carousel: None,
                maker_error: None,
                send_to,
                fps: fps.then(|| (Instant::now(), 0)),
                shot: shot_path.map(|path| Shot {
                    path,
                    after,
                    requested: None,
                }),
            };
            if let Some(q) = jp2_quality {
                app.prefs.jp2_quality = q.clamp(1, 100);
            }
            if let Some(p) = &jp2_arg {
                app.open_transcoder(p);
            }
            if let Some(p) = &tx_rnei {
                app.load_carousel(p);
            }
            Ok(Box::new(app))
        }),
    )
}
