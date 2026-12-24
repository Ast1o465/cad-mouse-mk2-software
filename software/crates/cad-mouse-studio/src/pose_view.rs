//! 3D pose indicator and session analysis (3D pose view milestone).
//!
//! Shows a lightweight 3D indication of the six pose components (translation
//! X/Y/Z and rotation RX/RY/RZ) for:
//!
//! - live HID reports (normalized to `±AXIS_LIMIT`);
//! - one or two recorded serial sessions loaded from CSV, replayed with a
//!   shared timeline so before/after sessions can be compared side by side.
//!
//! The panel is strictly read-only: it never sends commands to a device and
//! never modifies the loaded recordings.

use std::collections::VecDeque;
use std::path::Path;
use std::time::Instant;

use cad_mouse_core::csv_log::read_records_csv;
use cad_mouse_core::hid::AXIS_LIMIT;
use cad_mouse_core::session::{
    POSE_CHANNEL_NAMES, PoseSample, SessionReport, SessionSummary, extract_pose_samples,
    format_summary_report,
};
use eframe::egui::{self, Color32, Pos2, RichText, Sense, Stroke, StrokeKind};
use egui_plot::{Corner, Legend, Line, Plot, PlotPoints, VLine};
use glam::camera::rh::{proj::opengl, view};
use glam::{EulerRot, Mat4, Quat, Vec3, Vec4};

/// Rotation shown at full HID deflection (`±350`) by the 3D indicator.
pub const HID_ROTATION_DISPLAY_DEG: f32 = 45.0;

const MAX_TRAIL_POINTS: usize = 600;
const LIVE_TRAIL_CAPACITY: usize = 1_500;
const LIVE_TRANSLATION_SCALE: f32 = 1.35;
const SESSION_TRANSLATION_SPAN: f32 = 1.35;
const MAX_PLOT_POINTS: usize = 4_000;
const DEFAULT_YAW: f32 = 0.65;
const DEFAULT_PITCH: f32 = 0.42;
const FLOOR_Y: f32 = -1.6;

const COLOR_OK: Color32 = Color32::from_rgb(80, 190, 110);
const COLOR_ERROR: Color32 = Color32::from_rgb(235, 95, 80);

const CHANNEL_COLORS: [Color32; 6] = [
    Color32::from_rgb(235, 100, 90),
    Color32::from_rgb(95, 200, 120),
    Color32::from_rgb(85, 150, 240),
    Color32::from_rgb(245, 175, 70),
    Color32::from_rgb(175, 120, 240),
    Color32::from_rgb(70, 205, 210),
];

const CANVAS_BG: Color32 = Color32::from_rgb(20, 24, 32);
const CANVAS_BORDER: Color32 = Color32::from_rgb(62, 74, 94);
const CANVAS_TEXT: Color32 = Color32::from_rgb(170, 186, 208);
const CANVAS_HINT: Color32 = Color32::from_rgb(200, 212, 230);
const GRID_COLOR: Color32 = Color32::from_rgba_premultiplied(36, 46, 62, 96);
const ORIGIN_COLOR: Color32 = Color32::from_rgb(130, 150, 178);
const TRANSLATION_LINK_COLOR: Color32 = Color32::from_rgb(84, 108, 140);
const BODY_FACE_COLOR: Color32 = Color32::from_rgb(36, 45, 62);
const BODY_EDGE_COLOR: Color32 = Color32::from_rgb(185, 205, 232);
const AXIS_COLORS: [Color32; 3] = [
    Color32::from_rgb(240, 95, 85),
    Color32::from_rgb(110, 210, 130),
    Color32::from_rgb(95, 160, 245),
];
const TRAIL_OLD: Color32 = Color32::from_rgb(45, 95, 150);
const TRAIL_NEW: Color32 = Color32::from_rgb(130, 235, 255);

/// Pose of the live HID axes prepared for the 3D indicator.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LiveHidPose {
    /// Translation axes normalized to `[-1.0, 1.0]` (`value / AXIS_LIMIT`).
    pub translation: [f32; 3],
    /// Rotation axes converted to display degrees (`normalized * ±45°`).
    pub orientation_deg: [f32; 3],
}

impl LiveHidPose {
    /// Converts raw HID report `0x01` axis values into a display pose.
    pub fn from_axes(values: [i16; 6]) -> Self {
        let limit = f32::from(AXIS_LIMIT.max(1));
        let normalized = values.map(|value| (f32::from(value) / limit).clamp(-1.0, 1.0));
        Self {
            translation: [normalized[0], normalized[1], normalized[2]],
            orientation_deg: [
                normalized[3] * HID_ROTATION_DISPLAY_DEG,
                normalized[4] * HID_ROTATION_DISPLAY_DEG,
                normalized[5] * HID_ROTATION_DISPLAY_DEG,
            ],
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Camera {
    yaw: f32,
    pitch: f32,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            yaw: DEFAULT_YAW,
            pitch: DEFAULT_PITCH,
        }
    }
}

struct LoadedSession {
    source: String,
    samples: Vec<PoseSample>,
    summary: SessionSummary,
    max_abs_translation: f32,
}

impl LoadedSession {
    fn load(path_text: &str) -> Result<Self, String> {
        let records = read_records_csv(path_text)
            .map_err(|error| format!("Could not read {path_text}: {error}"))?;
        let samples = extract_pose_samples(&records);
        if samples.is_empty() {
            return Err(format!(
                "{path_text} has no pose samples (Position/Orientation or Estimated State rows)."
            ));
        }
        let summary = SessionSummary::from_pose_samples(&samples)
            .ok_or_else(|| format!("{path_text} has no finite pose samples."))?;
        let max_abs_translation = samples
            .iter()
            .flat_map(|sample| sample.position.iter())
            .fold(0.0f32, |acc, value| acc.max(value.abs()));
        Ok(Self {
            source: path_text.to_owned(),
            samples,
            summary,
            max_abs_translation,
        })
    }

    fn duration_s(&self) -> f64 {
        self.summary.duration_s
    }

    /// Latest pose at or before `time_s` (binary search; samples are sorted).
    fn sample_at(&self, time_s: f64) -> Option<&PoseSample> {
        let index = self
            .samples
            .partition_point(|sample| sample.time_s <= time_s);
        index.checked_sub(1).map(|index| &self.samples[index])
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SessionSlot {
    A,
    B,
}

struct Playback {
    playing: bool,
    position_s: f64,
    speed: f32,
}

impl Default for Playback {
    fn default() -> Self {
        Self {
            playing: false,
            position_s: 0.0,
            speed: 1.0,
        }
    }
}

impl Playback {
    fn toggle(&mut self, duration_s: f64) {
        if self.playing {
            self.playing = false;
        } else if duration_s > 0.0 {
            if self.position_s >= duration_s {
                self.position_s = 0.0;
            }
            self.playing = true;
        }
    }

    fn restart(&mut self, duration_s: f64) {
        self.position_s = 0.0;
        self.playing = duration_s > 0.0;
    }
}

/// Shared UI state for the pose view and session analysis tab.
pub struct PosePanel {
    live_connected: bool,
    live_pose: Option<LiveHidPose>,
    live_trail: VecDeque<[f32; 3]>,

    path_a: String,
    path_b: String,
    session_a: Option<LoadedSession>,
    session_b: Option<LoadedSession>,
    error: Option<String>,
    status: String,

    selected_channels: [bool; 6],
    playback: Playback,
    last_tick: Option<Instant>,

    report_path: String,
    export_message: String,
    camera: Camera,
}

impl Default for PosePanel {
    fn default() -> Self {
        Self::new()
    }
}

impl PosePanel {
    pub fn new() -> Self {
        Self {
            live_connected: false,
            live_pose: None,
            live_trail: VecDeque::new(),
            path_a: String::new(),
            path_b: String::new(),
            session_a: None,
            session_b: None,
            error: None,
            status: String::new(),
            selected_channels: [true, true, true, false, false, false],
            playback: Playback::default(),
            last_tick: None,
            report_path: "recordings/session_report.md".to_owned(),
            export_message: String::new(),
            camera: Camera::default(),
        }
    }

    /// Records one live HID pose sample (called for every axes report, so the
    /// trail captures the full HID report rate).
    pub fn push_live_sample(&mut self, pose: LiveHidPose) {
        let changed = self.live_pose != Some(pose);
        self.live_pose = Some(pose);
        if changed || self.live_trail.is_empty() {
            if self.live_trail.len() >= LIVE_TRAIL_CAPACITY {
                self.live_trail.pop_front();
            }
            self.live_trail.push_back(pose.translation);
        }
    }

    /// App-wide logic tick: tracks live HID connectivity and advances replay.
    pub fn tick(&mut self, now: Instant, live: Option<LiveHidPose>) {
        match live {
            Some(pose) => {
                self.live_connected = true;
                self.live_pose = Some(pose);
            }
            None => {
                if self.live_connected {
                    self.live_trail.clear();
                }
                self.live_connected = false;
                self.live_pose = None;
            }
        }

        let elapsed = self
            .last_tick
            .map(|last| now.saturating_duration_since(last).as_secs_f64())
            .unwrap_or(0.0)
            .min(0.25);
        self.last_tick = Some(now);

        let duration = self.duration_s();
        if self.playback.playing {
            if duration <= 0.0 {
                self.playback.position_s = 0.0;
                self.playback.playing = false;
            } else {
                self.playback.position_s += elapsed * f64::from(self.playback.speed);
                if self.playback.position_s >= duration {
                    self.playback.position_s = duration;
                    self.playback.playing = false;
                }
            }
        } else if self.playback.position_s > duration {
            self.playback.position_s = duration.max(0.0);
        }
    }

    /// True while the view should animate (live HID connected or replay running).
    pub fn wants_repaint(&self) -> bool {
        self.live_connected || self.playback.playing
    }

    fn duration_s(&self) -> f64 {
        self.session_a
            .iter()
            .chain(self.session_b.iter())
            .map(|session| session.duration_s())
            .fold(0.0f64, f64::max)
    }

    fn load_session(&mut self, slot: SessionSlot) {
        let text = match slot {
            SessionSlot::A => self.path_a.trim().to_owned(),
            SessionSlot::B => self.path_b.trim().to_owned(),
        };
        if text.is_empty() {
            self.error = Some("Enter a session CSV path first.".to_owned());
            return;
        }
        match LoadedSession::load(&text) {
            Ok(session) => {
                let label = match slot {
                    SessionSlot::A => "Session A",
                    SessionSlot::B => "Session B",
                };
                self.status = format!(
                    "Loaded {}: {} pose sample(s), {:.2} s.",
                    label, session.summary.sample_count, session.summary.duration_s
                );
                self.error = None;
                self.export_message.clear();
                match slot {
                    SessionSlot::A => self.session_a = Some(session),
                    SessionSlot::B => self.session_b = Some(session),
                }
                self.playback.position_s = 0.0;
                self.playback.playing = self.duration_s() > 0.0;
                self.last_tick = None;
            }
            Err(message) => {
                self.error = Some(message);
                self.status = "Session load failed.".to_owned();
            }
        }
    }

    fn export_report(&mut self) {
        let Some(session_a) = self.session_a.as_ref() else {
            self.export_message = "Load session A before exporting a report.".to_owned();
            return;
        };
        let path_text = self.report_path.trim().to_owned();
        if path_text.is_empty() {
            self.export_message = "Enter a report file path first.".to_owned();
            return;
        }
        let report_a = SessionReport {
            label: "Session A",
            source: &session_a.source,
            summary: &session_a.summary,
        };
        let report_b = self.session_b.as_ref().map(|session_b| SessionReport {
            label: "Session B",
            source: &session_b.source,
            summary: &session_b.summary,
        });
        let markdown = format_summary_report(&report_a, report_b.as_ref());
        let path = Path::new(&path_text);
        if let Some(parent) = path
            .parent()
            .filter(|parent| !parent.as_os_str().is_empty())
            && let Err(error) = std::fs::create_dir_all(parent)
        {
            let message = format!("Could not create {}: {error}", parent.display());
            self.error = Some(message.clone());
            self.export_message = message;
            return;
        }
        match std::fs::write(path, markdown) {
            Ok(()) => {
                self.error = None;
                self.export_message = format!("Summary report written to {}", path.display());
            }
            Err(error) => {
                let message = format!("Could not write {path_text}: {error}");
                self.error = Some(message.clone());
                self.export_message = message;
            }
        }
    }

    pub fn ui(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical()
            .id_salt("pose_page_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.heading("3D pose view & session analysis");
                ui.label(
                    "Read-only 3D indication of the six pose components (translation X/Y/Z, \
                     rotation RX/RY/RZ) and replay-session analysis. Drag any 3D view to orbit \
                     (double-click resets). Loaded recordings are never modified.",
                );
                ui.add_space(4.0);
                self.render_live_section(ui);
                ui.separator();
                self.render_sessions_section(ui);
            });
    }

    fn render_live_section(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.heading("Live HID pose");
            if self.live_connected {
                ui.colored_label(COLOR_OK, RichText::new("live feed").strong());
            } else {
                ui.colored_label(
                    Color32::GRAY,
                    "HID not connected — replay sessions below work without a device",
                );
            }
        });
        ui.label(
            "From HID report 0x01, normalized to ±AXIS_LIMIT; rotation is shown at ±45° for \
             display. The trail holds the most recent live poses at HID report rate.",
        );
        let pose = self.live_pose.unwrap_or_default();
        let trail = self.live_trail.make_contiguous();
        let scene = PoseScene {
            translation: pose.translation,
            orientation_deg: pose.orientation_deg,
            translation_scale: LIVE_TRANSLATION_SCALE,
            trail,
            label: "Live HID",
            placeholder: (!self.live_connected)
                .then_some("No HID device connected\nConnect on the HID Monitor tab"),
        };
        pose_canvas(ui, 250.0, &scene, &mut self.camera);
        match self.live_pose {
            Some(pose) => {
                ui.horizontal_wrapped(|ui| {
                    ui.monospace(format!(
                        "X {:+.3}  Y {:+.3}  Z {:+.3}",
                        pose.translation[0], pose.translation[1], pose.translation[2]
                    ));
                    ui.separator();
                    ui.monospace(format!(
                        "RX {:+.1}°  RY {:+.1}°  RZ {:+.1}°",
                        pose.orientation_deg[0], pose.orientation_deg[1], pose.orientation_deg[2]
                    ));
                    ui.separator();
                    ui.monospace(format!("trail {} point(s)", self.live_trail.len()));
                });
            }
            None => {
                ui.monospace("X     -    Y     -    Z     -    RX     -    RY     -    RZ     -");
            }
        }
    }

    fn render_sessions_section(&mut self, ui: &mut egui::Ui) {
        ui.heading("Replay sessions");
        ui.label(
            "Load one or two recorded CSV sessions (Record in Serial & Graphs). Playback drives \
             both 3D indicators with a shared timeline for side-by-side comparison.",
        );

        let mut load_a = false;
        let mut load_b = false;
        ui.horizontal(|ui| {
            ui.label("Session A:");
            ui.add(
                egui::TextEdit::singleline(&mut self.path_a)
                    .desired_width(420.0)
                    .hint_text("recordings/session_....csv"),
            );
            if ui.button("Load A").clicked() {
                load_a = true;
            }
            if let Some(session) = &self.session_a {
                ui.label(format!(
                    "{} sample(s), {:.2} s",
                    session.summary.sample_count, session.summary.duration_s
                ));
            }
        });
        ui.horizontal(|ui| {
            ui.label("Session B:");
            ui.add(
                egui::TextEdit::singleline(&mut self.path_b)
                    .desired_width(420.0)
                    .hint_text("optional second session for side-by-side comparison"),
            );
            if ui.button("Load B").clicked() {
                load_b = true;
            }
            if let Some(session) = &self.session_b {
                ui.label(format!(
                    "{} sample(s), {:.2} s",
                    session.summary.sample_count, session.summary.duration_s
                ));
            }
        });
        if load_a {
            self.load_session(SessionSlot::A);
        }
        if load_b {
            self.load_session(SessionSlot::B);
        }
        if let Some(error) = &self.error {
            ui.colored_label(COLOR_ERROR, RichText::new(format!("Error: {error}")));
        }
        if !self.status.is_empty() {
            ui.label(&self.status);
        }

        let duration = self.duration_s();
        if self.session_a.is_none() && self.session_b.is_none() {
            ui.add_space(4.0);
            ui.label(
                "No sessions loaded yet. Playback, 3D trails, selected-axis plots and the \
                 summary report work without any device connected.",
            );
            return;
        }

        ui.add_space(4.0);
        let mut toggle_play = false;
        let mut restart = false;
        ui.horizontal_wrapped(|ui| {
            let play_label = if self.playback.playing {
                "Pause"
            } else {
                "Play"
            };
            if ui.button(play_label).clicked() {
                toggle_play = true;
            }
            if ui.button("Restart").clicked() {
                restart = true;
            }
            ui.separator();
            ui.label("Speed:");
            for speed in [0.5f32, 1.0, 2.0] {
                ui.selectable_value(&mut self.playback.speed, speed, format!("{speed:.1}x"));
            }
            ui.separator();
            let max_position = duration.max(0.001);
            ui.add(
                egui::Slider::new(&mut self.playback.position_s, 0.0..=max_position)
                    .show_value(false),
            );
            ui.monospace(format!(
                "{:.2} / {:.2} s",
                self.playback.position_s.clamp(0.0, duration.max(0.0)),
                duration
            ));
        });
        if toggle_play {
            self.playback.toggle(duration);
        }
        if restart {
            self.playback.restart(duration);
        }
        self.playback.position_s = self.playback.position_s.clamp(0.0, duration.max(0.0));
        let position = self.playback.position_s;

        {
            let trail_a = self
                .session_a
                .as_ref()
                .map(|session| decimated_trail(&session.samples, position, MAX_TRAIL_POINTS))
                .unwrap_or_default();
            let trail_b = self
                .session_b
                .as_ref()
                .map(|session| decimated_trail(&session.samples, position, MAX_TRAIL_POINTS))
                .unwrap_or_default();
            let pose_a = self
                .session_a
                .as_ref()
                .and_then(|session| session.sample_at(position).copied());
            let pose_b = self
                .session_b
                .as_ref()
                .and_then(|session| session.sample_at(position).copied());
            let joint_max = self
                .session_a
                .iter()
                .chain(self.session_b.iter())
                .map(|session| session.max_abs_translation)
                .fold(0.0f32, f32::max)
                .max(1.0);
            let translation_scale = SESSION_TRANSLATION_SPAN / joint_max;

            let session_a = self.session_a.as_ref();
            let session_b = self.session_b.as_ref();
            let camera = &mut self.camera;
            ui.columns(2, |cols| {
                render_session_view(
                    &mut cols[0],
                    "Session A",
                    session_a,
                    pose_a,
                    &trail_a,
                    translation_scale,
                    &mut *camera,
                );
                render_session_view(
                    &mut cols[1],
                    "Session B",
                    session_b,
                    pose_b,
                    &trail_b,
                    translation_scale,
                    &mut *camera,
                );
            });
        }

        ui.add_space(4.0);
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Selected axes:").strong());
            for (index, name) in POSE_CHANNEL_NAMES.iter().enumerate() {
                ui.checkbox(
                    &mut self.selected_channels[index],
                    RichText::new(*name).color(CHANNEL_COLORS[index]).strong(),
                );
            }
            if ui.small_button("All").clicked() {
                self.selected_channels = [true; 6];
            }
            if ui.small_button("Translation").clicked() {
                self.selected_channels = [true, true, true, false, false, false];
            }
            if ui.small_button("Rotation").clicked() {
                self.selected_channels = [false, false, false, true, true, true];
            }
            if ui.small_button("None").clicked() {
                self.selected_channels = [false; 6];
            }
        });

        {
            let session_a = self.session_a.as_ref();
            let session_b = self.session_b.as_ref();
            let selected = &self.selected_channels;
            ui.columns(2, |cols| {
                render_axis_plot(&mut cols[0], "Session A", session_a, position, selected);
                render_axis_plot(&mut cols[1], "Session B", session_b, position, selected);
            });
        }

        ui.separator();
        ui.heading("Session summary (min / max / noise / RMS)");
        {
            let session_a = self.session_a.as_ref();
            let session_b = self.session_b.as_ref();
            ui.columns(2, |cols| {
                render_summary_table(&mut cols[0], "Session A", session_a);
                render_summary_table(&mut cols[1], "Session B", session_b);
            });
            if let (Some(session_a), Some(session_b)) = (session_a, session_b) {
                ui.add_space(4.0);
                ui.label(RichText::new("Comparison (B − A)").strong());
                render_comparison_table(ui, &session_a.summary, &session_b.summary);
            }
        }

        ui.add_space(4.0);
        let can_export = self.session_a.is_some();
        let has_b = self.session_b.is_some();
        let mut export = false;
        ui.horizontal_wrapped(|ui| {
            ui.label("Summary report:");
            ui.add(
                egui::TextEdit::singleline(&mut self.report_path)
                    .desired_width(360.0)
                    .hint_text("recordings/session_report.md"),
            );
            if ui
                .add_enabled(can_export, egui::Button::new("Export report"))
                .clicked()
            {
                export = true;
            }
            ui.label(if has_b {
                "Markdown: min / max / noise / RMS per channel + B − A comparison"
            } else {
                "Markdown: min / max / noise / RMS per channel"
            });
        });
        if export {
            self.export_report();
        }
        if !self.export_message.is_empty() {
            ui.label(&self.export_message);
        }
    }
}

fn render_session_view(
    ui: &mut egui::Ui,
    title: &str,
    session: Option<&LoadedSession>,
    pose: Option<PoseSample>,
    trail: &[[f32; 3]],
    translation_scale: f32,
    camera: &mut Camera,
) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(title).strong());
        if let Some(session) = session {
            let file_name = Path::new(&session.source)
                .file_name()
                .and_then(|name| name.to_str())
                .unwrap_or(&session.source);
            ui.monospace(file_name);
        } else {
            ui.colored_label(Color32::GRAY, "not loaded");
        }
    });
    let placeholder = match (session, pose) {
        (None, _) if title == "Session B" => Some("Load session B to compare side by side"),
        (None, _) => Some("Load a session CSV to replay it here"),
        (Some(_), None) => Some("No pose sample at this playback time"),
        (Some(_), Some(_)) => None,
    };
    let scene = PoseScene {
        translation: pose.map(|sample| sample.position).unwrap_or([0.0; 3]),
        orientation_deg: pose
            .map(|sample| sample.orientation_deg)
            .unwrap_or([0.0; 3]),
        translation_scale,
        trail,
        label: title,
        placeholder,
    };
    pose_canvas(ui, 235.0, &scene, camera);
    match pose {
        Some(sample) => {
            ui.monospace(format!(
                "X {:+.3}  Y {:+.3}  Z {:+.3} mm",
                sample.position[0], sample.position[1], sample.position[2]
            ));
            ui.monospace(format!(
                "RX {:+.2}°  RY {:+.2}°  RZ {:+.2}°",
                sample.orientation_deg[0], sample.orientation_deg[1], sample.orientation_deg[2]
            ));
        }
        None => {
            ui.monospace("X     -    Y     -    Z     - mm");
            ui.monospace("RX     -    RY     -    RZ     -");
        }
    }
}

fn render_axis_plot(
    ui: &mut egui::Ui,
    title: &str,
    session: Option<&LoadedSession>,
    cursor_s: f64,
    selected: &[bool; 6],
) {
    ui.label(RichText::new(format!("{title} — selected axes over time")).strong());
    let Some(session) = session else {
        ui.label("No session loaded.");
        return;
    };
    if !selected.iter().any(|value| *value) {
        ui.label("Select one or more axes above to plot them over time.");
        return;
    }
    let any_translation = selected[0] || selected[1] || selected[2];
    let any_rotation = selected[3] || selected[4] || selected[5];
    let y_label = match (any_translation, any_rotation) {
        (true, true) => "mm / deg",
        (true, false) => "mm",
        (false, true) => "deg",
        (false, false) => "",
    };
    let stride = session.samples.len().div_ceil(MAX_PLOT_POINTS).max(1);
    Plot::new(format!("pose_axis_plot_{title}"))
        .height(175.0)
        .legend(Legend::default().position(Corner::LeftTop))
        .allow_drag(false)
        .allow_zoom(false)
        .allow_scroll(false)
        .x_axis_label("t, s")
        .y_axis_label(y_label)
        .show(ui, |plot_ui| {
            for (channel, name) in POSE_CHANNEL_NAMES.iter().enumerate() {
                if !selected[channel] {
                    continue;
                }
                let points: Vec<[f64; 2]> = session
                    .samples
                    .iter()
                    .step_by(stride)
                    .filter_map(|sample| {
                        sample.channel(channel).map(|value| [sample.time_s, value])
                    })
                    .collect();
                if points.is_empty() {
                    continue;
                }
                plot_ui.line(
                    Line::new(*name, PlotPoints::new(points))
                        .color(CHANNEL_COLORS[channel])
                        .width(1.5),
                );
            }
            plot_ui.vline(VLine::new("cursor", cursor_s).color(Color32::from_rgb(150, 166, 190)));
        });
}

fn render_summary_table(ui: &mut egui::Ui, title: &str, session: Option<&LoadedSession>) {
    ui.label(RichText::new(title).strong());
    let Some(session) = session else {
        ui.label("Not loaded.");
        return;
    };
    ui.monospace(format!(
        "{} sample(s) | {:.2} s | {:.1} Hz",
        session.summary.sample_count, session.summary.duration_s, session.summary.mean_rate_hz
    ));
    egui::Grid::new(format!("pose_summary_grid_{title}"))
        .num_columns(7)
        .striped(true)
        .show(ui, |ui| {
            for header in ["Ch", "Min", "Max", "P-P", "Mean", "RMS", "Noise"] {
                ui.strong(header);
            }
            ui.end_row();
            for channel in &session.summary.channels {
                ui.monospace(format!("{} ({})", channel.name, channel.unit));
                if channel.count == 0 {
                    for _ in 0..6 {
                        ui.monospace("-");
                    }
                } else {
                    ui.monospace(format!("{:>9.4}", channel.min));
                    ui.monospace(format!("{:>9.4}", channel.max));
                    ui.monospace(format!("{:>9.4}", channel.peak_to_peak()));
                    ui.monospace(format!("{:>9.4}", channel.mean));
                    ui.monospace(format!("{:>9.4}", channel.rms));
                    ui.monospace(format!("{:>9.4}", channel.noise));
                }
                ui.end_row();
            }
        });
}

fn render_comparison_table(ui: &mut egui::Ui, a: &SessionSummary, b: &SessionSummary) {
    egui::Grid::new("pose_comparison_grid")
        .num_columns(7)
        .striped(true)
        .show(ui, |ui| {
            for header in [
                "Ch", "RMS A", "RMS B", "Δ RMS", "Noise A", "Noise B", "Δ Noise",
            ] {
                ui.strong(header);
            }
            ui.end_row();
            for (left, right) in a.channels.iter().zip(b.channels.iter()) {
                ui.monospace(format!("{} ({})", left.name, left.unit));
                ui.monospace(format!("{:>9.4}", left.rms));
                ui.monospace(format!("{:>9.4}", right.rms));
                ui.monospace(format!("{:>+9.4}", right.rms - left.rms));
                ui.monospace(format!("{:>9.4}", left.noise));
                ui.monospace(format!("{:>9.4}", right.noise));
                ui.monospace(format!("{:>+9.4}", right.noise - left.noise));
                ui.end_row();
            }
        });
}

/// Trail of session positions up to `time_s`, decimated to at most
/// `max_points` entries while always keeping the newest visible position.
fn decimated_trail(samples: &[PoseSample], time_s: f64, max_points: usize) -> Vec<[f32; 3]> {
    let end = samples.partition_point(|sample| sample.time_s <= time_s);
    if end == 0 {
        return Vec::new();
    }
    let visible = &samples[..end];
    let max_points = max_points.max(2);
    let stride = visible.len().div_ceil(max_points).max(1);
    let mut trail: Vec<[f32; 3]> = visible
        .iter()
        .step_by(stride)
        .map(|sample| sample.position)
        .collect();
    let last_position = visible[visible.len() - 1].position;
    if trail.last() != Some(&last_position) {
        trail.push(last_position);
    }
    trail
}

struct PoseScene<'a> {
    translation: [f32; 3],
    orientation_deg: [f32; 3],
    translation_scale: f32,
    trail: &'a [[f32; 3]],
    label: &'a str,
    placeholder: Option<&'a str>,
}

fn pose_canvas(ui: &mut egui::Ui, height: f32, scene: &PoseScene<'_>, camera: &mut Camera) {
    let width = ui.available_width().max(200.0);
    let (rect, response) =
        ui.allocate_exact_size(egui::vec2(width, height), Sense::click_and_drag());
    if response.dragged() {
        let delta = response.drag_delta();
        camera.yaw -= delta.x * 0.01;
        camera.pitch = (camera.pitch + delta.y * 0.01).clamp(-1.25, 1.35);
    }
    if response.double_clicked() {
        *camera = Camera::default();
    }
    let _ = response.on_hover_cursor(egui::CursorIcon::Grab);

    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0, CANVAS_BG);
    painter.rect_stroke(
        rect,
        4.0,
        Stroke::new(1.0, CANVAS_BORDER),
        StrokeKind::Inside,
    );

    let aspect = (rect.width() / rect.height().max(1.0)).max(0.1);
    let target = Vec3::new(0.0, -0.2, 0.0);
    let radius = 6.2;
    let (sin_yaw, cos_yaw) = camera.yaw.sin_cos();
    let (sin_pitch, cos_pitch) = camera.pitch.sin_cos();
    let eye = target + radius * Vec3::new(cos_pitch * sin_yaw, sin_pitch, cos_pitch * cos_yaw);
    let view_matrix = view::look_at_mat4(eye, target, Vec3::Y);
    let projection = opengl::perspective(45f32.to_radians(), aspect, 0.1, 50.0);
    let view_projection = projection * view_matrix;

    // Floor grid in the world X/Z plane.
    let extent = 2.2;
    for step in -4..=4 {
        let offset = step as f32 * (extent / 4.0);
        draw_world_line(
            &painter,
            view_projection,
            rect,
            Vec3::new(-extent, FLOOR_Y, offset),
            Vec3::new(extent, FLOOR_Y, offset),
            Stroke::new(1.0, GRID_COLOR),
        );
        draw_world_line(
            &painter,
            view_projection,
            rect,
            Vec3::new(offset, FLOOR_Y, -extent),
            Vec3::new(offset, FLOOR_Y, extent),
            Stroke::new(1.0, GRID_COLOR),
        );
    }

    if let Some(origin) = project(view_projection, rect, Vec3::ZERO) {
        painter.circle_stroke(origin, 3.0, Stroke::new(1.2, ORIGIN_COLOR));
    }
    painter.text(
        rect.left_top() + egui::vec2(10.0, 8.0),
        egui::Align2::LEFT_TOP,
        scene.label,
        egui::FontId::monospace(12.0),
        CANVAS_TEXT,
    );
    painter.text(
        rect.right_bottom() - egui::vec2(10.0, 7.0),
        egui::Align2::RIGHT_BOTTOM,
        "drag to orbit",
        egui::FontId::monospace(10.0),
        CANVAS_TRANSLATION_HINT,
    );

    if let Some(placeholder) = scene.placeholder {
        painter.text(
            rect.center(),
            egui::Align2::CENTER_CENTER,
            placeholder,
            egui::FontId::proportional(14.0),
            CANVAS_HINT,
        );
        return;
    }

    let scale = scene.translation_scale;
    // Firmware frame (x, y, z) -> world frame (x, z, -y): a proper -90° rotation
    // about X, so rotations keep the same handedness.
    let basis = Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2);
    let local_rotation = Quat::from_euler(
        EulerRot::XYZ,
        scene.orientation_deg[0].to_radians(),
        scene.orientation_deg[1].to_radians(),
        scene.orientation_deg[2].to_radians(),
    );
    let body_rotation = basis * local_rotation * basis.conjugate();
    let body_center = fw_to_world(scene.translation) * scale;

    // Trail of recent positions, fading from old to new.
    let trail = scene.trail;
    if trail.len() >= 2 {
        let visible = &trail[trail.len().saturating_sub(MAX_TRAIL_POINTS)..];
        let points: Vec<Option<Pos2>> = visible
            .iter()
            .map(|&position| project(view_projection, rect, fw_to_world(position) * scale))
            .collect();
        let count = points.len();
        for index in 0..count.saturating_sub(1) {
            if let (Some(start), Some(end)) = (points[index], points[index + 1]) {
                let t = (index as f32 + 0.5) / (count - 1) as f32;
                painter.line_segment(
                    [start, end],
                    Stroke::new(1.8, lerp_color(TRAIL_OLD, TRAIL_NEW, t)),
                );
            }
        }
    }

    // Displacement vector from the rest origin to the current body center.
    if let (Some(origin), Some(center)) = (
        project(view_projection, rect, Vec3::ZERO),
        project(view_projection, rect, body_center),
    ) && (center - origin).length() > 4.0
    {
        painter.line_segment([origin, center], Stroke::new(1.2, TRANSLATION_LINK_COLOR));
    }

    // Body box (wireframe with subtle faces).
    let half_extents = Vec3::new(0.42, 0.20, 0.32);
    let corners: [Vec3; 8] = std::array::from_fn(|index| {
        let x = if index & 1 != 0 {
            half_extents.x
        } else {
            -half_extents.x
        };
        let y = if index & 2 != 0 {
            half_extents.y
        } else {
            -half_extents.y
        };
        let z = if index & 4 != 0 {
            half_extents.z
        } else {
            -half_extents.z
        };
        Vec3::new(x, y, z)
    });
    let world_corners: [Vec3; 8] = corners.map(|corner| body_center + body_rotation * corner);
    let projected: Vec<Option<Pos2>> = world_corners
        .iter()
        .map(|&corner| project(view_projection, rect, corner))
        .collect();

    const FACES: [[usize; 4]; 6] = [
        [0, 4, 6, 2],
        [1, 3, 7, 5],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 2, 3, 1],
        [4, 5, 7, 6],
    ];
    for face in FACES {
        if let (Some(a), Some(b), Some(c), Some(d)) = (
            projected[face[0]],
            projected[face[1]],
            projected[face[2]],
            projected[face[3]],
        ) {
            painter.add(egui::Shape::convex_polygon(
                vec![a, b, c, d],
                BODY_FACE_COLOR,
                Stroke::NONE,
            ));
        }
    }
    const EDGES: [[usize; 2]; 12] = [
        [0, 1],
        [2, 3],
        [4, 5],
        [6, 7],
        [0, 2],
        [1, 3],
        [4, 6],
        [5, 7],
        [0, 4],
        [1, 5],
        [2, 6],
        [3, 7],
    ];
    for edge in EDGES {
        if let (Some(start), Some(end)) = (projected[edge[0]], projected[edge[1]]) {
            painter.line_segment([start, end], Stroke::new(1.4, BODY_EDGE_COLOR));
        }
    }

    // Body-local axes: X, Y, Z in firmware naming, rotated with the body.
    if let Some(center) = project(view_projection, rect, body_center) {
        let local_axes = [Vec3::X, Vec3::Y, Vec3::Z];
        for (index, local_axis) in local_axes.into_iter().enumerate() {
            let tip = body_center + body_rotation * (local_axis * 0.85);
            if let Some(end) = project(view_projection, rect, tip) {
                let color = AXIS_COLORS[index];
                painter.line_segment([center, end], Stroke::new(2.2, color));
                painter.circle_filled(end, 2.6, color);
                painter.text(
                    end + egui::vec2(5.0, -4.0),
                    egui::Align2::LEFT_BOTTOM,
                    POSE_CHANNEL_NAMES[index],
                    egui::FontId::monospace(11.0),
                    color,
                );
            }
        }
    }
}

const CANVAS_TRANSLATION_HINT: Color32 = Color32::from_rgb(96, 112, 136);

fn fw_to_world(value: [f32; 3]) -> Vec3 {
    Vec3::new(value[0], value[2], -value[1])
}

fn project(view_projection: Mat4, rect: egui::Rect, point: Vec3) -> Option<Pos2> {
    let clip = view_projection * Vec4::new(point.x, point.y, point.z, 1.0);
    if clip.w <= 0.001 {
        return None;
    }
    let ndc = clip.truncate() / clip.w;
    if !ndc.x.is_finite() || !ndc.y.is_finite() {
        return None;
    }
    Some(Pos2::new(
        rect.center().x + ndc.x * rect.width() * 0.5,
        rect.center().y - ndc.y * rect.height() * 0.5,
    ))
}

fn draw_world_line(
    painter: &egui::Painter,
    view_projection: Mat4,
    rect: egui::Rect,
    start: Vec3,
    end: Vec3,
    stroke: Stroke,
) {
    if let (Some(a), Some(b)) = (
        project(view_projection, rect, start),
        project(view_projection, rect, end),
    ) {
        painter.line_segment([a, b], stroke);
    }
}

fn lerp_color(from: Color32, to: Color32, t: f32) -> Color32 {
    let t = t.clamp(0.0, 1.0);
    let mix = |a: u8, b: u8| (f32::from(a) + (f32::from(b) - f32::from(a)) * t).round() as u8;
    Color32::from_rgb(
        mix(from.r(), to.r()),
        mix(from.g(), to.g()),
        mix(from.b(), to.b()),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(time_s: f64, x: f32) -> PoseSample {
        PoseSample {
            time_s,
            position: [x, 0.0, 0.0],
            orientation_deg: [0.0, 0.0, 0.0],
        }
    }

    #[test]
    fn live_pose_normalizes_axes_and_scales_rotation_for_display() {
        let pose = LiveHidPose::from_axes([350, -175, 0, 350, -350, 700]);
        assert_eq!(pose.translation, [1.0, -0.5, 0.0]);
        assert_eq!(
            pose.orientation_deg,
            [
                HID_ROTATION_DISPLAY_DEG,
                -HID_ROTATION_DISPLAY_DEG,
                HID_ROTATION_DISPLAY_DEG
            ]
        );
    }

    #[test]
    fn decimated_trail_keeps_bounded_history_and_latest_visible_position() {
        let samples: Vec<PoseSample> = (0..100).map(|i| sample(i as f64 * 0.1, i as f32)).collect();
        let trail = decimated_trail(&samples, 9.9, 10);
        assert!(trail.len() <= 11, "got {} points", trail.len());
        assert_eq!(trail.first(), Some(&[0.0, 0.0, 0.0]));
        assert_eq!(trail.last(), Some(&[99.0, 0.0, 0.0]));

        let partial = decimated_trail(&samples, 2.55, 50);
        assert_eq!(partial.len(), 26);
        assert_eq!(partial.last(), Some(&[25.0, 0.0, 0.0]));

        assert!(decimated_trail(&samples, -1.0, 10).is_empty());
    }

    #[test]
    fn sample_lookup_returns_latest_pose_not_after_playback_time() {
        let session = LoadedSession {
            source: "memory.csv".to_owned(),
            samples: vec![sample(0.0, 1.0), sample(0.5, 2.0), sample(1.0, 3.0)],
            summary: SessionSummary::from_pose_samples(&[
                sample(0.0, 1.0),
                sample(0.5, 2.0),
                sample(1.0, 3.0),
            ])
            .expect("summary"),
            max_abs_translation: 3.0,
        };
        assert_eq!(session.duration_s(), 1.0);
        assert_eq!(session.sample_at(-0.1), None);
        assert_eq!(session.sample_at(0.0).map(|s| s.position[0]), Some(1.0));
        assert_eq!(session.sample_at(0.74).map(|s| s.position[0]), Some(2.0));
        assert_eq!(session.sample_at(5.0).map(|s| s.position[0]), Some(3.0));
    }

    #[test]
    fn loaded_session_reads_recorded_csv_and_summarizes_pose() {
        let mut path = std::env::temp_dir();
        path.push(format!(
            "cad_mouse_pose_session_{}_{}.csv",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|duration| duration.as_nanos())
                .unwrap_or(0)
        ));
        fn pose_rows(t: &str, p: [f32; 3], o: [f32; 3]) -> [String; 2] {
            let raw_p = format!("Position (x, y, z): {:.3}, {:.3}, {:.3}", p[0], p[1], p[2]);
            let raw_o = format!(
                "Orientation (rx, ry, rz): {:.3}, {:.3}, {:.3}",
                o[0], o[1], o[2]
            );
            let mut position = vec![t.to_owned(), "position".to_owned()];
            position.extend(p.map(|value| value.to_string()));
            position.extend(vec![String::new(); 9]);
            position.push(format!("\"{raw_p}\""));
            let mut orientation = vec![t.to_owned(), "orientation".to_owned()];
            orientation.extend(vec![String::new(); 3]);
            orientation.extend(o.map(|value| value.to_string()));
            orientation.extend(vec![String::new(); 6]);
            orientation.push(format!("\"{raw_o}\""));
            assert_eq!(position.len(), 15);
            assert_eq!(orientation.len(), 15);
            [position.join(","), orientation.join(",")]
        }
        let mut lines =
            vec!["time_s,kind,v0,v1,v2,v3,v4,v5,v6,v7,v8,v9,v10,v11,raw_line".to_owned()];
        lines.extend(pose_rows("10.000", [1.0, 2.0, 3.0], [4.0, 5.0, 6.0]));
        lines.extend(pose_rows("10.100", [2.0, 3.0, 4.0], [5.0, 6.0, 7.0]));
        let mut other = vec!["10.150".to_owned(), "other".to_owned()];
        other.extend(vec![String::new(); 12]);
        other.push("\"Debug stream: ON\"".to_owned());
        lines.push(other.join(","));
        let mut estimated = vec![
            "10.200".to_owned(),
            "estimated_state".to_owned(),
            "3".to_owned(),
            "4".to_owned(),
            "5".to_owned(),
            "6".to_owned(),
            "7".to_owned(),
            "8".to_owned(),
        ];
        estimated.extend(vec![
            "0".to_owned(),
            "0".to_owned(),
            "0".to_owned(),
            "0".to_owned(),
            "0".to_owned(),
            "0".to_owned(),
        ]);
        estimated.push(
            "\"Estimated State: 3.000, 4.000, 5.000, 6.000, 7.000, 8.000, 0, 0, 0, 0, 0, 0\""
                .to_owned(),
        );
        lines.push(estimated.join(","));
        let csv = format!("{}\n", lines.join("\n"));
        std::fs::write(&path, csv).expect("write fixture");
        let loaded = LoadedSession::load(path.to_str().expect("utf-8 path")).expect("load session");
        std::fs::remove_file(&path).ok();

        assert_eq!(loaded.summary.sample_count, 3);
        assert!((loaded.duration_s() - 0.2).abs() < 1e-9);
        assert!((loaded.max_abs_translation - 5.0).abs() < 1e-6);
        assert_eq!(loaded.samples[0].position, [1.0, 2.0, 3.0]);
        assert_eq!(loaded.samples[0].orientation_deg, [4.0, 5.0, 6.0]);
        assert_eq!(loaded.samples[2].position, [3.0, 4.0, 5.0]);
        assert_eq!(loaded.samples[2].orientation_deg, [6.0, 7.0, 8.0]);
        assert_eq!(loaded.summary.channels[0].min, 1.0);
        assert_eq!(loaded.summary.channels[0].max, 3.0);
        assert_eq!(loaded.summary.channels[3].max, 6.0);

        let trail = decimated_trail(&loaded.samples, 0.15, 10);
        assert_eq!(trail, vec![[1.0, 2.0, 3.0], [2.0, 3.0, 4.0]]);
    }

    #[test]
    fn playback_toggle_and_restart_handle_zero_length_sessions() {
        let mut playback = Playback::default();
        playback.toggle(0.0);
        assert!(!playback.playing);
        playback.restart(0.0);
        assert!(!playback.playing);
        playback.toggle(2.0);
        assert!(playback.playing);
        playback.restart(2.0);
        assert!(playback.playing);
        assert_eq!(playback.position_s, 0.0);
        playback.toggle(2.0);
        assert!(!playback.playing);
    }
}
