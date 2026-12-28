use std::collections::VecDeque;
use std::sync::mpsc::TryRecvError;
use std::time::{Duration, Instant};

use cad_mouse_core::hid::{
    AXIS_LIMIT, AXIS_NAMES, AxesReport, ButtonsReport, ParsedReport, ReportError,
};
use cad_mouse_core::led::PreviewInputs;
use eframe::egui::{self, Color32, RichText, Sense, Stroke, StrokeKind};

use crate::calibration_view::CalibrationPanel;
use crate::hid_worker::{HidDeviceSummary, HidEvent, HidWorker};
use crate::led_view::LedPanel;
use crate::pose_view::{LiveHidPose, PosePanel};
use crate::profiles_view::ProfilesPanel;
use crate::serial_view::SerialPanel;
use crate::update_view::UpdatePanel;

/// Command-line selected simulation modes.
#[derive(Debug, Clone, Copy, Default)]
pub struct StartupOptions {
    pub simulate_hid: bool,
    pub simulate_serial: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Tab {
    Hid,
    Serial,
    Calibration,
    Led,
    Pose,
    Profiles,
    Update,
}

const MAX_RAW_REPORTS: usize = 200;
const RATE_WINDOW: Duration = Duration::from_secs(1);

const COLOR_OK: Color32 = Color32::from_rgb(80, 190, 110);
const COLOR_WARN: Color32 = Color32::from_rgb(235, 170, 70);
const COLOR_ERROR: Color32 = Color32::from_rgb(235, 95, 80);
const COLOR_POSITIVE: Color32 = Color32::from_rgb(70, 145, 235);
const COLOR_NEGATIVE: Color32 = Color32::from_rgb(230, 140, 60);

struct RawReportEntry {
    at: Instant,
    raw: Vec<u8>,
    parsed: Result<ParsedReport, ReportError>,
}

pub struct CadMouseStudioApp {
    worker: HidWorker,
    serial: SerialPanel,
    calibration: CalibrationPanel,
    led: LedPanel,
    pose: PosePanel,
    profiles: ProfilesPanel,
    update: UpdatePanel,
    simulated: bool,
    selected_tab: Tab,
    started: Instant,
    devices: Vec<HidDeviceSummary>,
    selected_device: usize,
    connected: Option<HidDeviceSummary>,
    /// A `Connect` command is in flight and no `Connected`/error reply arrived yet.
    connecting: bool,
    /// The HID worker thread exited (initialization failure, panic or channel close).
    worker_dead: bool,
    is_scanning: bool,
    initial_scan_handled: bool,
    axes: AxesReport,
    buttons: ButtonsReport,
    axes_times: VecDeque<Instant>,
    button_times: VecDeque<Instant>,
    raw_reports: VecDeque<RawReportEntry>,
    total_reports: u64,
    parse_errors: u64,
    last_report_at: Option<Instant>,
    status_message: String,
    last_error: Option<String>,
}

impl CadMouseStudioApp {
    pub fn new(ctx: &egui::Context, options: StartupOptions) -> Self {
        let worker = if options.simulate_hid {
            HidWorker::spawn_simulated(ctx.clone())
        } else {
            HidWorker::spawn(ctx.clone())
        };
        worker.refresh();
        let serial = SerialPanel::new(ctx, options.simulate_serial);
        let calibration = CalibrationPanel::new();
        let led = LedPanel::new();
        let pose = PosePanel::new();
        let profiles = ProfilesPanel::new();
        let update = UpdatePanel::new();

        Self {
            worker,
            serial,
            calibration,
            led,
            pose,
            profiles,
            update,
            simulated: options.simulate_hid,
            selected_tab: if options.simulate_serial {
                Tab::Serial
            } else {
                Tab::Hid
            },
            started: Instant::now(),
            devices: Vec::new(),
            selected_device: 0,
            connected: None,
            connecting: false,
            worker_dead: false,
            is_scanning: true,
            initial_scan_handled: false,
            axes: AxesReport::default(),
            buttons: ButtonsReport::default(),
            axes_times: VecDeque::new(),
            button_times: VecDeque::new(),
            raw_reports: VecDeque::new(),
            total_reports: 0,
            parse_errors: 0,
            last_report_at: None,
            status_message: "Scanning for HID Multi-axis Controller devices...".to_owned(),
            last_error: None,
        }
    }

    fn refresh(&mut self) {
        if self.worker_dead {
            return;
        }
        self.is_scanning = true;
        self.last_error = None;
        self.status_message = "Scanning for HID Multi-axis Controller devices...".to_owned();
        self.worker.refresh();
    }

    /// Requests opening `path`. While a connect is already in flight the
    /// request is ignored so a double click cannot queue two opens and produce
    /// a spurious "Already connected" error after the first succeeds.
    fn begin_connect(&mut self, path: Vec<u8>, display_name: &str) -> bool {
        if self.worker_dead || self.connected.is_some() || self.connecting {
            return false;
        }
        self.connecting = true;
        self.last_error = None;
        self.status_message = format!("Opening {display_name}...");
        self.worker.connect(path);
        true
    }

    fn clear_hid_data(&mut self) {
        self.axes = AxesReport::default();
        self.buttons = ButtonsReport::default();
        self.axes_times.clear();
        self.button_times.clear();
        self.raw_reports.clear();
        self.total_reports = 0;
        self.parse_errors = 0;
        self.last_report_at = None;
    }

    fn handle_worker_disconnected(&mut self) {
        if self.worker_dead {
            return;
        }
        self.worker_dead = true;
        self.connecting = false;
        self.is_scanning = false;
        self.connected = None;
        self.clear_hid_data();
        self.status_message =
            "HID worker stopped. Press Restart HID worker to try again.".to_owned();
        if self.last_error.is_none() {
            self.last_error =
                Some("HID worker stopped unexpectedly without reporting a result.".to_owned());
        }
    }

    fn restart_worker(&mut self, ctx: &egui::Context) {
        self.worker = if self.simulated {
            HidWorker::spawn_simulated(ctx.clone())
        } else {
            HidWorker::spawn(ctx.clone())
        };
        self.worker_dead = false;
        self.connecting = false;
        self.connected = None;
        self.clear_hid_data();
        self.initial_scan_handled = false;
        self.refresh();
    }

    fn drain_events(&mut self) {
        loop {
            match self.worker.try_recv() {
                Ok(event) => self.handle_event(event),
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    self.handle_worker_disconnected();
                    break;
                }
            }
        }
    }

    fn handle_event(&mut self, event: HidEvent) {
        match event {
            HidEvent::Devices(devices) => {
                self.is_scanning = false;
                let previous_path = self
                    .devices
                    .get(self.selected_device)
                    .map(|device| device.path.clone());

                self.devices = devices;
                self.selected_device = previous_path
                    .and_then(|path| self.devices.iter().position(|device| device.path == path))
                    .or_else(|| {
                        self.devices
                            .iter()
                            .position(|device| device.descriptor_matches)
                    })
                    .unwrap_or(0);

                if self.connected.is_none() && !self.connecting {
                    if self.devices.is_empty() {
                        self.status_message =
                            "No matching HID device found. Connect CAD Mouse MK2 and press Refresh."
                                .to_owned();
                    } else {
                        self.status_message = format!(
                            "Found {} HID Multi-axis Controller device(s). Select one and press Connect.",
                            self.devices.len()
                        );
                    }
                }

                if !self.initial_scan_handled && self.connected.is_none() {
                    self.initial_scan_handled = true;
                    let verified: Vec<_> = self
                        .devices
                        .iter()
                        .filter(|device| device.descriptor_matches)
                        .collect();
                    if verified.len() == 1 {
                        let device = verified[0].clone();
                        self.selected_device = self
                            .devices
                            .iter()
                            .position(|candidate| candidate.path == device.path)
                            .unwrap_or(0);
                        let display_name = device.display_name();
                        self.begin_connect(device.path, &display_name);
                    }
                }
            }
            HidEvent::Connected(device) => {
                if self.worker_dead {
                    return;
                }
                self.connecting = false;
                self.connected = Some(device.clone());
                self.status_message = format!("Connected to {}", device.display_name());
                self.last_error = None;
                self.clear_hid_data();
            }
            HidEvent::Disconnected { reason } => {
                self.connecting = false;
                self.connected = None;
                self.clear_hid_data();
                match reason {
                    Some(reason) => {
                        self.status_message = "Device disconnected.".to_owned();
                        self.last_error = Some(reason);
                    }
                    None => {
                        self.status_message =
                            "Disconnected. Select a device and press Connect.".to_owned();
                    }
                }
            }
            HidEvent::Report { at, raw, parsed } => {
                self.total_reports += 1;
                self.last_report_at = Some(at);

                match &parsed {
                    Ok(ParsedReport::Axes(axes)) => {
                        self.axes = *axes;
                        let mapped = self.profiles.current_remap().apply_values(axes.values());
                        self.pose.push_live_sample(LiveHidPose::from_axes(mapped));
                        self.axes_times.push_back(at);
                        prune_times(&mut self.axes_times, at);
                    }
                    Ok(ParsedReport::Buttons(buttons)) => {
                        self.buttons = *buttons;
                        self.button_times.push_back(at);
                        prune_times(&mut self.button_times, at);
                    }
                    Err(_) => {
                        self.parse_errors += 1;
                    }
                }

                if self.raw_reports.len() >= MAX_RAW_REPORTS {
                    self.raw_reports.pop_front();
                }
                self.raw_reports
                    .push_back(RawReportEntry { at, raw, parsed });
            }
            HidEvent::Error(message) => {
                self.is_scanning = false;
                self.connecting = false;
                self.last_error = Some(message);
            }
        }
    }

    fn render_connection_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label("Device:");
            let selected_text = self
                .devices
                .get(self.selected_device)
                .map(HidDeviceSummary::display_name)
                .unwrap_or_else(|| "No matching HID device".to_owned());

            egui::ComboBox::from_id_salt("hid_device_selector")
                .width(430.0)
                .selected_text(selected_text)
                .show_ui(ui, |ui| {
                    if self.devices.is_empty() {
                        ui.label("No devices found");
                    } else {
                        for index in 0..self.devices.len() {
                            let label = self.devices[index].display_name();
                            ui.selectable_value(&mut self.selected_device, index, label);
                        }
                    }
                });

            if self.worker_dead {
                if ui.button("Restart HID worker").clicked() {
                    self.restart_worker(ui.ctx());
                }
            } else {
                if ui
                    .add_enabled(!self.is_scanning, egui::Button::new("Refresh"))
                    .clicked()
                {
                    self.refresh();
                }

                if self.connected.is_some() {
                    if ui.button("Disconnect").clicked() {
                        self.worker.disconnect();
                    }
                } else {
                    let can_connect = !self.connecting
                        && self
                            .devices
                            .get(self.selected_device)
                            .is_some_and(|device| device.descriptor_matches);
                    let connect_label = if self.connecting {
                        "Connecting..."
                    } else {
                        "Connect"
                    };
                    if ui
                        .add_enabled(can_connect, egui::Button::new(connect_label))
                        .clicked()
                        && let Some(device) = self.devices.get(self.selected_device)
                    {
                        let path = device.path.clone();
                        let display_name = device.display_name();
                        self.begin_connect(path, &display_name);
                    }
                }
            }
        });

        if let Some(device) = self.devices.get(self.selected_device) {
            ui.horizontal_wrapped(|ui| {
                ui.monospace(format!(
                    "VID {:04X}:{:04X}",
                    device.vendor_id, device.product_id
                ));
                ui.separator();
                ui.monospace(format!(
                    "usage page 0x{:04X} / usage 0x{:04X}",
                    device.usage_page, device.usage
                ));
                ui.separator();
                ui.monospace(format!("interface {}", device.interface_number));
                if let Some(manufacturer) = device.manufacturer.as_deref() {
                    ui.separator();
                    ui.monospace(manufacturer);
                }
                if let Some(serial) = device.serial.as_deref().filter(|serial| !serial.is_empty()) {
                    ui.separator();
                    ui.monospace(format!("serial {serial}"));
                }
                if device.descriptor_matches {
                    ui.colored_label(COLOR_OK, "descriptor OK (report IDs 0x01, 0x03)");
                } else {
                    ui.colored_label(COLOR_WARN, "descriptor not verified");
                }
            });
            if let Some(error) = &device.descriptor_error {
                ui.colored_label(COLOR_ERROR, format!("Descriptor check: {error}"));
            }
        }
    }

    fn render_status(&self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            let (color, label) = if self.worker_dead {
                (COLOR_ERROR, "HID worker stopped")
            } else if self.connected.is_some() {
                (COLOR_OK, "Connected")
            } else if self.connecting {
                (COLOR_WARN, "Connecting")
            } else if self.is_scanning {
                (COLOR_WARN, "Scanning")
            } else {
                (Color32::GRAY, "Not connected")
            };
            ui.colored_label(color, RichText::new(label).strong());
            ui.label(&self.status_message);
        });

        if let Some(error) = &self.last_error {
            ui.colored_label(COLOR_ERROR, RichText::new(format!("Error: {error}")));
        }
    }

    fn render_axes(&self, ui: &mut egui::Ui) {
        let remap = self.profiles.current_remap();
        ui.horizontal(|ui| {
            ui.heading("Axes");
            ui.label(format!(
                "report 0x01 | range [{}, +{}] | read-only",
                -AXIS_LIMIT, AXIS_LIMIT
            ));
        });
        if !remap.is_identity() {
            ui.colored_label(
                COLOR_WARN,
                format!(
                    "Host profile active (mapped axes; raw HID reports above/below stay unmodified): {}",
                    remap.summary()
                ),
            );
        }

        for (index, value) in remap
            .apply_values(self.axes.values())
            .into_iter()
            .enumerate()
        {
            ui.horizontal(|ui| {
                ui.add_sized(
                    [40.0, 20.0],
                    egui::Label::new(RichText::new(AXIS_NAMES[index]).strong().monospace()),
                );
                ui.add_sized(
                    [60.0, 20.0],
                    egui::Label::new(RichText::new(format!("{value:+4}")).monospace()),
                );
                axis_bar(ui, value, AXIS_LIMIT);
                let percent =
                    (f32::from(value) / f32::from(AXIS_LIMIT) * 100.0).clamp(-100.0, 100.0);
                ui.monospace(format!("{percent:+6.1}%"));
            });
        }
    }

    fn render_buttons(&self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.heading("Buttons");
            ui.label(format!(
                "report 0x03 | raw bits 0x{:02X}",
                self.buttons.bits
            ));
        });

        ui.horizontal(|ui| {
            button_badge(ui, "Left", self.buttons.left());
            ui.add_space(16.0);
            button_badge(ui, "Right", self.buttons.right());
        });
    }

    fn render_statistics(&self, ui: &mut egui::Ui, now: Instant) {
        ui.heading("Report statistics");

        let axes_rate = self.axes_times.len() as f32 / RATE_WINDOW.as_secs_f32();
        let button_rate = self.button_times.len() as f32 / RATE_WINDOW.as_secs_f32();

        ui.horizontal_wrapped(|ui| {
            ui.monospace(format!("Axes rate: {axes_rate:6.1} Hz"));
            ui.separator();
            ui.monospace(format!("Button rate: {button_rate:5.1} Hz"));
            ui.separator();
            ui.monospace(format!("Total reports: {}", self.total_reports));
            ui.separator();
            ui.monospace(format!("Parse errors: {}", self.parse_errors));
        });

        match self.last_report_at {
            Some(at) => {
                let age_ms = now.saturating_duration_since(at).as_secs_f32() * 1000.0;
                ui.monospace(format!("Last report: {age_ms:.0} ms ago"));
            }
            None if self.connected.is_some() => {
                ui.label("No reports received yet. Move the knob or press a button.");
            }
            None => {}
        }

        ui.label(
            "The firmware sends axes reports on change, so 0 Hz while idle is normal and not an error.",
        );
    }

    fn render_hid_page(&mut self, ui: &mut egui::Ui, now: Instant) {
        if self.simulated {
            ui.colored_label(
                COLOR_WARN,
                RichText::new(
                    "SIMULATION MODE (HID): scripted reports are shown; no HID hardware is opened.",
                )
                .strong(),
            );
        }
        ui.label("Read-only HID diagnostics for the CAD Mouse MK2 Multi-axis Controller.");
        ui.add_space(8.0);

        self.render_connection_bar(ui);
        ui.add_space(4.0);
        self.render_status(ui);
        ui.separator();
        self.render_axes(ui);
        ui.separator();
        self.render_buttons(ui);
        ui.separator();
        self.render_statistics(ui, now);
        ui.separator();
        self.render_raw_reports(ui);
    }

    fn render_raw_reports(&self, ui: &mut egui::Ui) {
        ui.heading("Raw HID reports");
        ui.label(format!(
            "Last {} report(s), newest at the bottom (report ID included as the first byte).",
            self.raw_reports.len()
        ));

        let max_height = ui.available_height().max(140.0);
        egui::ScrollArea::both()
            .id_salt("raw_hid_reports")
            .max_height(max_height)
            .stick_to_bottom(true)
            .auto_shrink([false, false])
            .show(ui, |ui| {
                if self.raw_reports.is_empty() {
                    ui.label("No HID reports yet.");
                    return;
                }

                for entry in &self.raw_reports {
                    let elapsed_ms = entry
                        .at
                        .saturating_duration_since(self.started)
                        .as_secs_f64()
                        * 1000.0;
                    let hex = entry
                        .raw
                        .iter()
                        .map(|byte| format!("{byte:02X}"))
                        .collect::<Vec<_>>()
                        .join(" ");
                    let parsed = match &entry.parsed {
                        Ok(ParsedReport::Axes(axes)) => {
                            let values = AXIS_NAMES
                                .iter()
                                .zip(axes.values())
                                .map(|(name, value)| format!("{name}={value}"))
                                .collect::<Vec<_>>()
                                .join(" ");
                            format!("AXES {values}")
                        }
                        Ok(ParsedReport::Buttons(buttons)) => format!(
                            "BUTTONS L={} R={} bits=0x{:02X}",
                            u8::from(buttons.left()),
                            u8::from(buttons.right()),
                            buttons.bits
                        ),
                        Err(error) => format!("PARSE ERROR: {error}"),
                    };

                    ui.horizontal(|ui| {
                        ui.monospace(format!("{elapsed_ms:8.1} ms"));
                        ui.monospace(format!("len={:<2}", entry.raw.len()));
                        ui.monospace(hex);
                        ui.label(parsed);
                    });
                }
            });
    }
}

impl eframe::App for CadMouseStudioApp {
    /// Runs even while the window is hidden so the event queues keep draining
    /// and the rate/window statistics stay current.
    fn logic(&mut self, _ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.drain_events();
        let now = Instant::now();
        prune_times(&mut self.axes_times, now);
        prune_times(&mut self.button_times, now);
        self.profiles.tick(now);
        self.update.tick();
        self.serial.tick(now);
        self.calibration.tick(&mut self.serial);
        self.led.tick(now, &mut self.serial);
        let mapped_axes = self
            .profiles
            .current_remap()
            .apply_values(self.axes.values());
        let live_pose = self
            .connected
            .as_ref()
            .map(|_| LiveHidPose::from_axes(mapped_axes));
        self.pose.tick(now, live_pose);
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let now = Instant::now();
        let inv_limit = 1.0 / f32::from(AXIS_LIMIT.max(1));
        let vals = self
            .profiles
            .current_remap()
            .apply_values(self.axes.values());
        let live_hid = PreviewInputs {
            x: f32::from(vals[0]) * inv_limit,
            y: -f32::from(vals[1]) * inv_limit,
            z: -f32::from(vals[2]) * inv_limit,
            rx: f32::from(vals[3]) * inv_limit,
            ry: -f32::from(vals[4]) * inv_limit,
            rz: -f32::from(vals[5]) * inv_limit,
        };

        egui::CentralPanel::default().show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.heading("CAD Mouse Studio");
                ui.separator();
                ui.selectable_value(&mut self.selected_tab, Tab::Hid, "HID Monitor");
                ui.selectable_value(&mut self.selected_tab, Tab::Serial, "Serial & Graphs");
                ui.selectable_value(
                    &mut self.selected_tab,
                    Tab::Calibration,
                    "Device & Calibration",
                );
                ui.selectable_value(&mut self.selected_tab, Tab::Led, "LED Lighting");
                ui.selectable_value(&mut self.selected_tab, Tab::Pose, "Pose & Sessions");
                ui.selectable_value(&mut self.selected_tab, Tab::Profiles, "Profiles (PC)");
                ui.selectable_value(&mut self.selected_tab, Tab::Update, "Firmware Update");
            });
            ui.separator();

            match self.selected_tab {
                Tab::Hid => self.render_hid_page(ui, now),
                Tab::Serial => self.serial.ui(ui, now),
                Tab::Calibration => self.calibration.ui(ui, &mut self.serial),
                Tab::Led => self.led.ui(ui, now, &mut self.serial, live_hid),
                Tab::Pose => self.pose.ui(ui),
                Tab::Profiles => self.profiles.ui(ui, self.axes.values()),
                Tab::Update => self.update.ui(ui),
            }
        });

        let hid_repaint_ms = if self.selected_tab == Tab::Hid {
            if self.connected.is_some() {
                16
            } else if self.is_scanning {
                50
            } else {
                200
            }
        } else {
            200
        };
        let serial_repaint_ms = if self.selected_tab == Tab::Serial && self.serial.wants_repaint() {
            33
        } else {
            200
        };
        let calibration_repaint_ms =
            if self.selected_tab == Tab::Calibration && self.calibration.wants_repaint() {
                33
            } else {
                200
            };
        let led_repaint_ms = if self.selected_tab == Tab::Led && self.led.wants_repaint() {
            16
        } else {
            100
        };
        let pose_repaint_ms = if self.selected_tab == Tab::Pose {
            if self.pose.wants_repaint() { 16 } else { 100 }
        } else {
            200
        };
        let update_repaint_ms = if self.selected_tab == Tab::Update && self.update.wants_repaint() {
            50
        } else {
            200
        };
        let repaint_ms = hid_repaint_ms
            .min(serial_repaint_ms)
            .min(calibration_repaint_ms)
            .min(led_repaint_ms)
            .min(pose_repaint_ms)
            .min(update_repaint_ms);
        ui.ctx()
            .request_repaint_after(Duration::from_millis(repaint_ms));
    }
}

fn prune_times(times: &mut VecDeque<Instant>, now: Instant) {
    let cutoff = now.checked_sub(RATE_WINDOW).unwrap_or(now);
    while times.front().is_some_and(|time| *time < cutoff) {
        times.pop_front();
    }
}

fn axis_bar(ui: &mut egui::Ui, value: i16, limit: i16) {
    let (rect, _response) = ui.allocate_exact_size(egui::vec2(360.0, 18.0), Sense::hover());
    let painter = ui.painter_at(rect);

    let background = ui.visuals().extreme_bg_color;
    let border = ui.visuals().widgets.noninteractive.bg_stroke.color;
    painter.rect_filled(rect, 3.0, background);
    painter.rect_stroke(rect, 3.0, Stroke::new(1.0, border), StrokeKind::Inside);

    let center_x = rect.center().x;
    painter.line_segment(
        [
            egui::pos2(center_x, rect.top() + 2.0),
            egui::pos2(center_x, rect.bottom() - 2.0),
        ],
        Stroke::new(1.0, border),
    );

    let fraction = (f32::from(value) / f32::from(limit.max(1))).clamp(-1.0, 1.0);
    let half_width = (rect.width() * 0.5 - 2.0) * fraction.abs();
    if half_width > 0.5 {
        let (left, right) = if fraction >= 0.0 {
            (center_x, center_x + half_width)
        } else {
            (center_x - half_width, center_x)
        };
        let fill = if fraction >= 0.0 {
            COLOR_POSITIVE
        } else {
            COLOR_NEGATIVE
        };
        let fill_rect = egui::Rect::from_min_max(
            egui::pos2(left, rect.top() + 2.0),
            egui::pos2(right, rect.bottom() - 2.0),
        );
        painter.rect_filled(fill_rect, 2.0, fill);
    }
}

fn button_badge(ui: &mut egui::Ui, name: &str, pressed: bool) {
    let (color, state) = if pressed {
        (COLOR_OK, "PRESSED")
    } else {
        (Color32::GRAY, "released")
    };
    ui.colored_label(color, RichText::new(format!("{name}: {state}")).strong());
}

#[cfg(test)]
mod tests {
    use super::*;

    fn simulated_app() -> CadMouseStudioApp {
        CadMouseStudioApp::new(
            &egui::Context::default(),
            StartupOptions {
                simulate_hid: true,
                simulate_serial: false,
            },
        )
    }

    #[test]
    fn duplicate_connect_requests_are_ignored_while_opening() {
        let mut app = simulated_app();
        assert!(app.begin_connect(b"first".to_vec(), "First device"));
        assert!(app.connecting);
        assert_eq!(app.status_message, "Opening First device...");
        assert!(!app.begin_connect(b"second".to_vec(), "Second device"));
        assert!(app.connecting);

        // A failed open clears the pending state and allows retrying.
        app.handle_event(HidEvent::Error("Could not open device".to_owned()));
        assert!(!app.connecting);
        assert!(app.last_error.is_some());
        assert!(app.begin_connect(b"first".to_vec(), "First device"));
        assert!(app.connecting);
    }

    #[test]
    fn worker_loss_is_reported_and_restart_recovers() {
        let ctx = egui::Context::default();
        let mut app = CadMouseStudioApp::new(
            &ctx,
            StartupOptions {
                simulate_hid: true,
                simulate_serial: false,
            },
        );
        app.is_scanning = true;
        app.connecting = true;
        app.handle_worker_disconnected();
        assert!(app.worker_dead);
        assert!(!app.is_scanning);
        assert!(!app.connecting);
        assert!(app.connected.is_none());
        assert!(app.status_message.contains("Restart HID worker"));
        assert!(
            app.last_error
                .as_deref()
                .is_some_and(|error| error.contains("stopped unexpectedly"))
        );
        assert!(!app.begin_connect(b"path".to_vec(), "Device"));
        app.refresh();
        assert!(!app.is_scanning);

        app.restart_worker(&ctx);
        assert!(!app.worker_dead);
        assert!(app.is_scanning);
        assert!(app.last_error.is_none());
        drop(app);
    }
}
