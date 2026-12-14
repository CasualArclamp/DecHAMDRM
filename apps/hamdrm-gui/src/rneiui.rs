// made by CasualArclamp
//! The RNEI parts of the window (Rory picked them from five mockups,
//! 2026-12-14): the *Report* tab in the middle, with a map strip for each
//! received file, and the *Carousel* kind of the transmit panel, which sends a
//! `.rnei` file and shows its timeline bar.
//!
//! Rust note: egui draws the whole window again on every frame, so these
//! functions only read the state they get and return what the user clicked.

use crate::theme::*;
use eframe::egui::{self, Color32, RichText, Sense, Ui, vec2};
use hamdrm_engine::ReportRow;
use hamdrm_engine::rnei::Bundle;
use std::path::{Path, PathBuf};

/// One colour for each file of a carousel, used again after the last (the same
/// as the RNEI maker of DecDSSS).
pub const COLOURS: [Color32; 6] = [
    Color32::from_rgb(232, 176, 72),
    Color32::from_rgb(86, 182, 236),
    Color32::from_rgb(60, 200, 140),
    Color32::from_rgb(230, 110, 150),
    Color32::from_rgb(160, 130, 240),
    Color32::from_rgb(120, 200, 210),
];

const MAP_GOOD: Color32 = Color32::from_rgb(47, 174, 98);
const MAP_LOST: Color32 = Color32::from_rgb(210, 64, 44);
const MAP_AGAIN: Color32 = Color32::from_rgb(201, 154, 46);
const MAP_WAIT: Color32 = Color32::from_rgb(51, 51, 54);

/// A `.rnei` file loaded into the transmit panel.
pub struct Carousel {
    pub path: PathBuf,
    pub bundle: Result<Bundle, String>,
    /// Seconds of one pass of each file, and of all; found one time at load.
    pub timeline: Option<(Vec<f64>, f64)>,
}

impl Carousel {
    pub fn load(path: &Path) -> Carousel {
        let bundle = std::fs::read(path)
            .map_err(|e| e.to_string())
            .and_then(|b| Bundle::read(&b));
        let timeline = bundle.as_ref().ok().and_then(Bundle::timeline);
        Carousel {
            path: path.to_path_buf(),
            bundle,
            timeline,
        }
    }
}

/// True for a file that is a `.rnei` file (by its first bytes).
pub fn is_rnei(path: &Path) -> bool {
    use std::io::Read;
    let mut head = [0u8; 16];
    std::fs::File::open(path)
        .and_then(|mut f| f.read(&mut head))
        .is_ok_and(|n| Bundle::is_bundle(&head[..n]))
}

/// A map strip: one character a unit. Where several units fall on one pixel
/// column, the column shows the worst of them (lost, then made again, then not
/// come, then good), so a lost unit never goes missing in a long map.
pub fn map_strip(ui: &mut Ui, map: &str, width: f32, height: f32) {
    let (rect, _) = ui.allocate_exact_size(vec2(width, height), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 0.0, MAP_WAIT);
    let units: Vec<u8> = map.bytes().collect();
    if units.is_empty() {
        return;
    }
    // Whole pixels: no column is drawn with a fraction of a pixel.
    let ppp = ui.ctx().pixels_per_point();
    let cols = ((width * ppp).floor() as usize).max(1);
    let rank = |c: u8| match c {
        b'x' => 3,
        b'r' => 2,
        b'.' => 1,
        _ => 0,
    };
    let mut c = 0;
    while c < cols {
        let a = c * units.len() / cols;
        let b = ((c + 1) * units.len() / cols).max(a + 1).min(units.len());
        let worst = units[a..b]
            .iter()
            .copied()
            .max_by_key(|&u| rank(u))
            .unwrap_or(b'.');
        // Columns of one colour in a row are one rectangle.
        let mut end = c + 1;
        while end < cols {
            let a2 = end * units.len() / cols;
            let b2 = ((end + 1) * units.len() / cols)
                .max(a2 + 1)
                .min(units.len());
            let w2 = units[a2..b2]
                .iter()
                .copied()
                .max_by_key(|&u| rank(u))
                .unwrap_or(b'.');
            if w2 != worst {
                break;
            }
            end += 1;
        }
        let colour = match worst {
            b'g' => MAP_GOOD,
            b'x' => MAP_LOST,
            b'r' => MAP_AGAIN,
            _ => MAP_WAIT,
        };
        if colour != MAP_WAIT {
            let x0 = rect.left() + c as f32 / ppp;
            let x1 = rect.left() + end as f32 / ppp;
            p.rect_filled(
                egui::Rect::from_x_y_ranges(x0..=x1, rect.y_range()),
                0.0,
                colour,
            );
        }
        c = end;
    }
}

/// What the user asked for in the Report tab.
pub enum ReportAction {
    None,
    /// Open this received file (the page) in the browser.
    Open(PathBuf),
}

/// The Report tab: one row for each received file with a name.
pub fn report_tab(ui: &mut Ui, rows: &[ReportRow], out_dir: &Path) -> ReportAction {
    let mut action = ReportAction::None;
    ui.add_space(4.0);
    if rows.is_empty() {
        ui.label(
            RichText::new(
                "No file yet. Each received file is listed here with its numbers. A file \
                 whose name starts with RNEI, RCAR or SWRG also gets NAME.js beside it, \
                 which a radiogram page shows.",
            )
            .color(FAINT),
        );
        return action;
    }
    let map_w = (ui.available_width() * 0.32).clamp(120.0, 420.0);
    egui::ScrollArea::vertical()
        .id_salt("report")
        .show(ui, |ui| {
            egui::Grid::new("report")
                .num_columns(9)
                .spacing([12.0, 5.0])
                .striped(false)
                .show(ui, |ui| {
                    for h in [
                        "File",
                        "State",
                        "Segments / blocks",
                        "Good",
                        "Lost",
                        "Made again",
                        "SNR",
                        "Max",
                        "Margin",
                    ] {
                        ui.label(RichText::new(h).color(DIM));
                    }
                    ui.end_row();
                    let (mut good, mut lost, mut saved, mut snr, mut n) = (0, 0, 0, 0.0, 0);
                    for r in rows {
                        ui.label(RichText::new(&r.name).color(TEXT))
                            .on_hover_text(format!("{} · {}", r.call, r.mode));
                        let (state, colour) = if r.saved {
                            ("saved".to_string(), GOOD)
                        } else if r.ended {
                            ("not complete".to_string(), BAD)
                        } else {
                            (format!("{:.0} %", r.share * 100.0), AMBER)
                        };
                        ui.label(RichText::new(state).color(colour));
                        map_strip(ui, &r.map, map_w, 9.0);
                        ui.label(RichText::new(r.good.to_string()).color(TEXT));
                        ui.label(RichText::new(r.lost.to_string()).color(TEXT));
                        ui.label(RichText::new(r.rebuilt.to_string()).color(TEXT));
                        ui.label(RichText::new(format!("{:.1} dB", r.snr_db)).color(TEXT));
                        ui.label(RichText::new(format!("{:.1} dB", r.snr_max_db)).color(DIM));
                        match r.margin_db {
                            Some(m) => {
                                ui.label(RichText::new(format!("{m:+.1} dB")).color(if m < 0.0 {
                                    BAD
                                } else if m < 1.0 {
                                    WARN
                                } else {
                                    GOOD
                                }))
                            }
                            None => ui.label(RichText::new("–").color(FAINT)),
                        };
                        ui.end_row();
                        good += r.good;
                        lost += r.lost;
                        saved += usize::from(r.saved);
                        snr += r.snr_db;
                        n += 1;
                    }
                    ui.label(RichText::new("All files").color(WHITE));
                    ui.label(RichText::new(format!("{saved} of {n} saved")).color(DIM));
                    ui.label(
                        RichText::new(if good + lost > 0 {
                            format!(
                                "{:.0} % of the units good",
                                100.0 * good as f64 / (good + lost) as f64
                            )
                        } else {
                            String::new()
                        })
                        .color(DIM),
                    );
                    ui.label(RichText::new(good.to_string()).color(DIM));
                    ui.label(RichText::new(lost.to_string()).color(DIM));
                    ui.label("");
                    ui.label(RichText::new(format!("{:.1} dB", snr / n.max(1) as f64)).color(DIM));
                    ui.end_row();
                });
            ui.add_space(6.0);
            let first = &rows[0];
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!(
                        "{} · {} · units: {}",
                        first.call,
                        first.mode,
                        match first.kind {
                            hamdrm_engine::StatsKind::Segments => "segments",
                            hamdrm_engine::StatsKind::Blocks => "blocks",
                        }
                    ))
                    .color(DIM),
                );
                // The page: the first saved HTML file.
                let page = rows.iter().find(|r| {
                    let l = r.name.to_ascii_lowercase();
                    r.saved && (l.ends_with(".html") || l.ends_with(".htm"))
                });
                if let Some(p) = page
                    && ui
                        .button("Open page")
                        .on_hover_text(format!(
                            "Opens {} in the browser. The page loads its statistics file \
                         each second.",
                            p.name
                        ))
                        .clicked()
                {
                    action = ReportAction::Open(out_dir.join(&p.name));
                }
            });
            ui.label(
                RichText::new(
                    "Green: good. Red: lost. Amber: made again by the code. Grey: not come.",
                )
                .color(FAINT),
            );
        });
    action
}

/// The timeline bar of a carousel: each file in each pass, as wide as its time
/// on the air.
pub fn timeline_bar(ui: &mut Ui, per: &[f64], passes: usize, height: f32) {
    let width = ui.available_width();
    let (rect, resp) = ui.allocate_exact_size(vec2(width, height), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 0.0, WELL_BAR);
    let total: f64 = per.iter().sum::<f64>() * passes.max(1) as f64;
    if total <= 0.0 {
        return;
    }
    let mut x = rect.left();
    for pass in 0..passes.max(1) {
        for (i, s) in per.iter().enumerate() {
            let w = (*s / total) as f32 * width;
            let r = egui::Rect::from_min_size(egui::pos2(x, rect.top()), vec2(w, height));
            // A thin gap between parts, a darker one between passes.
            let mut c = COLOURS[i % COLOURS.len()];
            if pass > 0 {
                c = c.gamma_multiply(0.75);
            }
            p.rect_filled(r.shrink2(vec2(0.5, 0.0)), 0.0, c);
            x += w;
        }
    }
    resp.on_hover_text(
        "Each file in each pass, as wide as its time on the air. Pass 2 and later are darker.",
    );
}

/// The file name of the RNEI maker (its own repository, RNEI-Maker), beside this
/// program.
pub const MAKER_EXE: &str = if cfg!(windows) {
    "rnei-maker.exe"
} else {
    "rnei-maker"
};

/// Start the RNEI maker (github.com/CasualArclamp/RNEI-Maker), with this `.rnei`
/// file if there is one.
pub fn start_maker(file: Option<&Path>) -> Result<(), String> {
    let exe = std::env::current_exe()
        .map_err(|e| e.to_string())?
        .with_file_name(MAKER_EXE);
    let mut c = std::process::Command::new(&exe);
    // A new file starts with the DecHAMDRM settings; a .rnei file says its own modem.
    match file {
        Some(f) => c.arg(f),
        None => c.args(["--modem", "hamdrm"]),
    };
    c.spawn()
        .map(|_| ())
        .map_err(|e| format!("cannot start {}: {e}", exe.display()))
}

impl crate::App {
    /// True when the Carousel kind has a good `.rnei` file to send.
    pub fn carousel_ready(&self) -> bool {
        self.carousel
            .as_ref()
            .is_some_and(|c| c.bundle.is_ok() && c.timeline.is_some())
    }

    /// Send the loaded carousel: to the sound output, or into a WAV file.
    pub fn send_carousel(&mut self, to_file: Option<PathBuf>) {
        let Some(Carousel { bundle: Ok(b), .. }) = &self.carousel else {
            return;
        };
        let b = Box::new(b.clone());
        if let Some(path) = to_file {
            self.engine.send(hamdrm_engine::Command::ToFile(path));
        }
        self.engine
            .send(hamdrm_engine::Command::SendBundle(b, self.settings()));
    }

    pub fn load_carousel(&mut self, path: &Path) {
        self.carousel = Some(Carousel::load(path));
        self.carousel_on = true;
    }

    /// The Carousel kind of the transmit panel (mockup 3): the `.rnei` file,
    /// its settings, the timeline of the passes and the files.
    pub fn carousel_tx(&mut self, ui: &mut Ui, busy: bool) {
        ui.horizontal(|ui| {
            if ui
                .button("Open .rnei…")
                .on_hover_text(
                    "A .rnei file holds a radiogram page, its pictures and the transmit \
                     settings. Make one with the RNEI maker or with dechamdrm pack.",
                )
                .clicked()
                && let Some(f) = rfd::FileDialog::new()
                    .add_filter("RNEI", &["rnei"])
                    .pick_file()
            {
                self.load_carousel(&f);
            }
            let path = self.carousel.as_ref().map(|c| c.path.clone());
            if ui
                .button("Change in RNEI maker")
                .on_hover_text(
                    "Opens this file in the RNEI maker. Save it there, then open it \
                     here again.",
                )
                .clicked()
                && let Err(e) = start_maker(path.as_deref())
            {
                self.maker_error = Some(e);
            }
        });
        if let Some(e) = &self.maker_error {
            ui.label(RichText::new(e).color(BAD));
        }
        let Some(c) = &self.carousel else {
            ui.label(RichText::new("open a .rnei file or drop one here").color(FAINT));
            return;
        };
        ui.label(
            RichText::new(
                c.path
                    .file_name()
                    .map(|n| n.to_string_lossy().into_owned())
                    .unwrap_or_default(),
            )
            .color(WHITE),
        );
        let b = match &c.bundle {
            Ok(b) => b,
            Err(e) => {
                ui.label(RichText::new(e).color(BAD));
                return;
            }
        };
        ui.label(RichText::new(b.summary()).color(DIM));
        let Some((per, total)) = &c.timeline else {
            ui.label(RichText::new("this layout cannot carry this mode").color(BAD));
            return;
        };
        ui.add_space(2.0);
        timeline_bar(ui, per, b.repeat, 12.0);
        ui.label(
            RichText::new(format!(
                "{} files, {} passes, {:.0} s on the air ({:.1} min)",
                b.files.len(),
                b.repeat,
                total,
                total / 60.0
            ))
            .color(DIM),
        );
        for (i, ((name, data), s)) in b.files.iter().zip(per).enumerate() {
            ui.horizontal(|ui| {
                let (r, _) = ui.allocate_exact_size(vec2(9.0, 9.0), Sense::hover());
                ui.painter().rect_filled(r, 0.0, COLOURS[i % COLOURS.len()]);
                ui.label(
                    RichText::new(format!("{name}  {} B  {s:.0} s a pass", data.len())).color(TEXT),
                );
            });
        }
        let ready = self.carousel_ready();
        ui.horizontal(|ui| {
            if ui.add_enabled(busy, egui::Button::new("Stop")).clicked() {
                self.engine.send(hamdrm_engine::Command::StopTx);
            }
            if ui
                .add_enabled(!busy && ready, egui::Button::new("TX to file…"))
                .on_hover_text(
                    "Writes the carousel into a WAV file (48 kHz, mono). Nothing goes \
                     to the sound output and nothing is keyed.",
                )
                .clicked()
                && let Some(path) = rfd::FileDialog::new()
                    .add_filter("WAV", &["wav"])
                    .set_file_name("dechamdrm-carousel.wav")
                    .save_file()
            {
                self.send_carousel(Some(path));
            }
        });
    }
}
