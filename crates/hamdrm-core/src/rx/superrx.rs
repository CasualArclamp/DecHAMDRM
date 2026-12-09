//! Receiver of the SuperHAMDRM modes: a [`Receiver`] that hands out the equalised
//! cells of each frame, and a `hamdrm_super::GroupDecoder` that finds the groups in
//! them and decodes the blocks.
//!
//! Synchronisation, channel estimation and the FAC are those of HamDRM. The FAC
//! names the mode when it decodes; the group header names it too, and gives the
//! start of the group and the noise level.

use super::{FrameCells, Receiver, ReceiverConfig, ReceiverEvent};
use crate::Real;
use crate::fac::super_mode;
use hamdrm_super::{Cell, GroupDecoder, GroupResult};

/// Frames without a good FAC and without a group header before the receiver starts
/// its search again: more than two of the longest groups.
const LOST_AFTER_FRAMES: usize = 45;

/// What the receiver reports.
#[derive(Debug, Clone)]
pub enum SuperEvent {
    /// An event of the HamDRM receiver below (signal found, FAC, restart, …).
    Rx(ReceiverEvent),
    /// One group: the payload of its blocks.
    Group(GroupResult),
}

/// Audio in, groups out.
pub struct SuperReceiver {
    rx: Receiver,
    groups: Option<GroupDecoder>,
    /// Time stamp of the last frame.
    last_time: Option<Real>,
    /// Frames since the last good FAC or group header.
    quiet_frames: usize,
    /// The last SuperTEST message and the time of the end of its last frame.
    test: Option<(crate::testcarrier::TestMessage, Real)>,
    /// Seconds of frames that the receiver did not give out and that are not
    /// frames of a group (the frame without data before a change of the guard).
    skip_s: Real,
    /// Use the SuperTEST message to find the groups.
    pub test_lock: bool,
}

impl SuperReceiver {
    pub fn new(base: &ReceiverConfig) -> Self {
        let cfg = ReceiverConfig {
            frame_cells: true,
            pilot_lock: true,
            search_guards: true,
            ..base.clone()
        };
        Self {
            rx: Receiver::new(cfg),
            groups: None,
            last_time: None,
            quiet_frames: 0,
            test: None,
            skip_s: 0.0,
            test_lock: true,
        }
    }

    /// The HamDRM receiver below (status, plots).
    pub fn receiver(&self) -> &Receiver {
        &self.rx
    }

    /// Group locks that came from the SuperTEST message.
    pub fn test_locks(&self) -> usize {
        self.groups.as_ref().map_or(0, GroupDecoder::synced)
    }

    /// The mode of the group lock.
    pub fn mode(&self) -> Option<usize> {
        self.groups.as_ref().and_then(GroupDecoder::mode)
    }

    /// Feed audio samples (48 kHz, or what the configuration says).
    pub fn push(&mut self, samples: &[f32]) -> Vec<SuperEvent> {
        let mut out = Vec::new();
        for ev in self.rx.push(samples) {
            match ev {
                ReceiverEvent::Cells(f) => {
                    self.quiet_frames += 1;
                    if f.fac.is_some() {
                        self.quiet_frames = 0;
                    }
                    for g in self.on_frame(f) {
                        self.quiet_frames = 0;
                        out.push(SuperEvent::Group(g));
                    }
                    if self.quiet_frames > LOST_AFTER_FRAMES {
                        // The lock holds on the pilots alone, and nothing says that
                        // there is a signal: search again.
                        self.quiet_frames = 0;
                        self.rx.restart();
                        if let Some(g) = self.groups.as_mut() {
                            g.reset();
                        }
                        self.last_time = None;
                        out.push(SuperEvent::Rx(ReceiverEvent::Restarted));
                    }
                }
                ReceiverEvent::Restarted => {
                    if let Some(g) = self.groups.as_mut() {
                        g.reset();
                    }
                    self.last_time = None;
                    out.push(SuperEvent::Rx(ReceiverEvent::Restarted));
                }
                ReceiverEvent::GuardChanged { old, .. } => {
                    self.skip_s += old.frame_seconds();
                    out.push(SuperEvent::Rx(ev));
                }
                ReceiverEvent::Test { message, time_s } => {
                    self.test = Some((message, time_s));
                    out.push(SuperEvent::Rx(ev));
                }
                ev => out.push(SuperEvent::Rx(ev)),
            }
        }
        out
    }

    fn on_frame(&mut self, f: FrameCells) -> Vec<GroupResult> {
        let mut out = Vec::new();
        let Some(msc) = f.msc.as_deref() else {
            // A frame without its cells is a lost frame.
            if let Some(g) = self.groups.as_mut() {
                out.extend(g.push(None));
            }
            self.last_time = Some(f.time_s);
            return out;
        };
        if self.groups.as_ref().map(GroupDecoder::n_mux) != Some(msc.len()) {
            self.groups = Some(GroupDecoder::new(msc.len()));
            self.last_time = None;
        }
        let Some(g) = self.groups.as_mut() else {
            return out;
        };
        // Frames that the receiver did not give (a resynchronisation) are lost
        // frames, so the group count stays right.
        if let Some(last) = self.last_time {
            let frame_s = self.rx.mode().frame_seconds();
            let skip = std::mem::take(&mut self.skip_s);
            let gap = ((f.time_s - last - skip) / frame_s).round() as i64 - 1;
            if (1..=40).contains(&gap) {
                for _ in 0..gap {
                    out.extend(g.push(None));
                }
            } else if gap != 0 {
                g.reset();
            }
        }
        self.last_time = Some(f.time_s);
        if let Some(fac) = &f.fac {
            g.set_hint(super_mode(fac.ext));
        }
        // SuperTEST: the message says where its frames are in the group. This
        // frame is `later` frames after the last frame of the message.
        if let Some((m, t)) = self.test.take() {
            let mode = self.rx.mode();
            let frame_s = mode.frame_seconds();
            let later = ((f.time_s - t) / frame_s).floor();
            let ns = mode.symbols_per_frame();
            let frames = crate::testcarrier::MSG_SYMBOLS / ns.max(1);
            if self.test_lock && (0.0..4.0).contains(&later) {
                g.sync(
                    usize::from(m.mode),
                    hamdrm_super::DEPTHS[usize::from(m.depth & 3)],
                    usize::from(m.offset) + frames - 1 + later as usize,
                );
            }
        }
        let cells: Vec<Cell> = msc
            .iter()
            .map(|c| Cell {
                sig: c.sig,
                weight: c.chan,
            })
            .collect();
        out.extend(g.push(Some(&cells)));
        out
    }
}
