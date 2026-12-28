use std::path::PathBuf;
use std::time::{Duration, Instant};

use cad_mouse_core::led::{
    ACTION_COUNT, ActionAnim, LED_DIRECTIONS, LED_PRESETS, LedAction, LedConfig, LedInfo,
    LedMessage, LedMode, LedSubMode, NUM_LEDS, PreviewInputs, Rgb, action_preview_playable,
    format_all_pixels_cmd, format_preview_cmd, format_test_action_cmd, format_watch_cmd,
    sample_action_preview_colors, sample_ring_colors,
};
use eframe::egui::{self, Color32, Pos2, RichText, Sense, Stroke, StrokeKind, Vec2};

use crate::serial_view::SerialPanel;

const COLOR_OK: Color32 = Color32::from_rgb(80, 190, 110);
const COLOR_WARN: Color32 = Color32::from_rgb(235, 170, 70);
const COLOR_ERROR: Color32 = Color32::from_rgb(235, 95, 80);

const LIVE_DEBOUNCE: Duration = Duration::from_millis(60);
const LIVE_FEED_TIMEOUT: Duration = Duration::from_millis(500);
const SYNC_TIMEOUT: Duration = Duration::from_secs(3);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LedSubTab {
    Base,
    Pixels,
    Glow,
    Actions,
}

struct ActivePreview {
    anim: ActionAnim,
    action: Option<LedAction>,
    label: String,
    started: Instant,
    duration: Duration,
}

pub struct LedPanel {
    config: LedConfig,
    dirty_cfg: bool,
    dirty_pixels: [bool; NUM_LEDS],
    dirty_actions: [bool; ACTION_COUNT],
    last_live_send: Instant,
    live_apply: bool,

    sub_tab: LedSubTab,
    selected_led: usize,
    selected_action: usize,
    hex_buffers: HexBuffers,

    use_live_hid: bool,
    manual_inputs: PreviewInputs,
    started: Instant,
    active_preview: Option<ActivePreview>,

    last_conn_gen: u64,
    fw_info: Option<LedInfo>,
    synced_with_device: bool,
    syncing: bool,
    sync_started: Option<Instant>,
    sync_completed: bool,
    watch_registered: bool,
    last_debug_stream_on: bool,
    live_active: bool,
    status_text: String,
    status_color: Color32,
    confirm_factory_reset: bool,

    profile_path: String,
    last_action_sent_label: String,
}

struct HexBuffers {
    primary: String,
    secondary: String,
    glow: String,
    pixel: String,
    action: String,
}

impl HexBuffers {
    fn from_config(cfg: &LedConfig, selected_led: usize, selected_action: usize) -> Self {
        Self {
            primary: cfg.color.to_hex_string(),
            secondary: cfg.color2.to_hex_string(),
            glow: cfg.input_glow_color.to_hex_string(),
            pixel: cfg.pixels[selected_led].color.to_hex_string(),
            action: cfg.actions[selected_action].color.to_hex_string(),
        }
    }
}

impl LedPanel {
    pub fn new() -> Self {
        let config = LedConfig::factory_default();
        let hex_buffers = HexBuffers::from_config(&config, 0, 0);
        Self {
            config,
            dirty_cfg: false,
            dirty_pixels: [false; NUM_LEDS],
            dirty_actions: [false; ACTION_COUNT],
            last_live_send: Instant::now(),
            live_apply: true,
            sub_tab: LedSubTab::Base,
            selected_led: 0,
            selected_action: 0,
            hex_buffers,
            use_live_hid: false,
            manual_inputs: PreviewInputs::default(),
            started: Instant::now(),
            active_preview: None,
            last_conn_gen: 0,
            fw_info: None,
            synced_with_device: false,
            syncing: false,
            sync_started: None,
            sync_completed: false,
            watch_registered: false,
            last_debug_stream_on: false,
            live_active: false,
            status_text: "Not connected to serial port. Preview works offline.".to_owned(),
            status_color: Color32::GRAY,
            confirm_factory_reset: false,
            profile_path: "led_profiles/custom.json".to_owned(),
            last_action_sent_label: String::new(),
        }
    }

    pub fn wants_repaint(&self) -> bool {
        self.live_active
            || self.active_preview.is_some()
            || (self.config.enabled
                && matches!(
                    self.config.mode,
                    LedMode::Blinking
                        | LedMode::Pulse
                        | LedMode::Spinner
                        | LedMode::Rainbow
                        | LedMode::Wave
                ))
            || (self.config.enabled && self.config.input_glow_enabled && self.use_live_hid)
    }

    fn can_talk_to_device(&self, serial: &SerialPanel) -> bool {
        serial.is_connected() && !self.syncing
    }

    fn begin_sync(&mut self, now: Instant) {
        self.syncing = true;
        self.sync_started = Some(now);
        self.sync_completed = false;
    }

    pub fn tick(&mut self, now: Instant, serial: &mut SerialPanel) {
        let conn_gen = serial.connection_generation();
        if serial.is_connected() && conn_gen != self.last_conn_gen {
            self.last_conn_gen = conn_gen;
            self.begin_connection_sync(now);
            serial.send_command("LED INFO\n");
            serial.send_command("LED GET\n");
            serial.send_command(format_watch_cmd(true));
            let status = if self.has_pending_changes() {
                (
                    "Connected. Reading LED configuration (keeping unsent local edits)...",
                    COLOR_WARN,
                )
            } else {
                (
                    "Connected. Reading LED configuration from mouse...",
                    COLOR_WARN,
                )
            };
            self.set_status(status.0, status.1);
        } else if !serial.is_connected()
            && (self.synced_with_device
                || self.syncing
                || self.fw_info.is_some()
                || self.watch_registered)
        {
            self.synced_with_device = false;
            self.syncing = false;
            self.sync_started = None;
            self.fw_info = None;
            self.watch_registered = false;
            self.last_debug_stream_on = false;
            self.live_active = false;
            self.sync_completed = false;
            self.set_status(
                "Serial disconnected. Offline preview active.",
                Color32::GRAY,
            );
        }

        if serial.is_connected() {
            let debug_on = serial.debug_stream_on();
            if debug_on && !self.last_debug_stream_on {
                // Firmware disables the LED watch whenever the debug stream
                // stops, so always register it on every OFF -> ON transition.
                // Re-sending after the initial connect command also recovers
                // if the stream was toggled off before its first ack arrived.
                serial.send_command(format_watch_cmd(true));
                self.watch_registered = true;
            } else if !debug_on && self.last_debug_stream_on {
                self.watch_registered = false;
            }
            self.last_debug_stream_on = debug_on;
        }

        for msg in serial.drain_led_messages() {
            self.handle_led_message(msg);
        }

        if let Some(preview) = &self.active_preview
            && now.saturating_duration_since(preview.started) >= preview.duration
        {
            self.active_preview = None;
        }

        if self.syncing
            && self
                .sync_started
                .is_some_and(|started| now.saturating_duration_since(started) >= SYNC_TIMEOUT)
        {
            self.syncing = false;
            self.sync_started = None;
            self.set_status(
                "Timed out waiting for LED snapshot from mouse.",
                COLOR_ERROR,
            );
        }

        self.live_active = serial.latest_led_live(now, LIVE_FEED_TIMEOUT).is_some();

        if self.live_apply
            && serial.is_connected()
            && !self.syncing
            && self.has_pending_changes()
            && (self.sync_completed
                || now.saturating_duration_since(self.last_live_send) >= LIVE_DEBOUNCE)
        {
            self.flush_dirty(serial);
            self.sync_completed = false;
            self.last_live_send = now;
        }
    }

    fn begin_connection_sync(&mut self, now: Instant) {
        self.synced_with_device = false;
        self.fw_info = None;
        // Keep offline edits marked dirty. Incoming snapshot fields skip dirty
        // entries and tick() flushes them once the snapshot finishes.
        self.refresh_hex_buffers_respecting_dirty();
        self.sync_completed = false;
        self.begin_sync(now);
        self.live_active = false;
        self.last_debug_stream_on = false;
        self.watch_registered = true;
    }

    fn has_pending_changes(&self) -> bool {
        self.dirty_cfg
            || self.dirty_pixels.iter().any(|&d| d)
            || self.dirty_actions.iter().any(|&d| d)
    }

    fn clear_dirty(&mut self) {
        self.dirty_cfg = false;
        self.dirty_pixels = [false; NUM_LEDS];
        self.dirty_actions = [false; ACTION_COUNT];
    }

    fn mark_all_dirty(&mut self) {
        self.dirty_cfg = true;
        self.dirty_pixels = [true; NUM_LEDS];
        self.dirty_actions = [true; ACTION_COUNT];
    }

    fn flush_dirty(&mut self, serial: &SerialPanel) {
        if self.dirty_cfg {
            serial.send_command(self.config.format_set_cmd());
            self.dirty_cfg = false;
        }
        for i in 0..NUM_LEDS {
            if self.dirty_pixels[i] {
                serial.send_command(self.config.format_pix_cmd(i));
                self.dirty_pixels[i] = false;
            }
        }
        for action in LedAction::ALL {
            let idx = usize::from(action.as_u8());
            if self.dirty_actions[idx] {
                serial.send_command(self.config.format_act_cmd(action));
                self.dirty_actions[idx] = false;
            }
        }
    }

    fn push_full_config(&mut self, serial: &SerialPanel) {
        for cmd in self.config.format_all_sync_cmds() {
            serial.send_command(cmd);
        }
        self.clear_dirty();
        self.set_status("Applied full LED configuration to mouse RAM.", COLOR_OK);
    }

    fn handle_led_message(&mut self, msg: LedMessage) {
        match msg {
            LedMessage::Info(info) => {
                self.fw_info = Some(info);
            }
            LedMessage::Cfg(fields) => {
                if !self.dirty_cfg {
                    self.config.apply_cfg_fields(&fields);
                    self.hex_buffers.primary = self.config.color.to_hex_string();
                    self.hex_buffers.secondary = self.config.color2.to_hex_string();
                    self.hex_buffers.glow = self.config.input_glow_color.to_hex_string();
                }
            }
            LedMessage::Pix { index, pixel } => {
                let idx = usize::from(index);
                if idx < NUM_LEDS && !self.dirty_pixels[idx] {
                    self.config.pixels[idx] = pixel;
                    if idx == self.selected_led {
                        self.hex_buffers.pixel = pixel.color.to_hex_string();
                    }
                }
            }
            LedMessage::Act { action_id, anim } => {
                let idx = usize::from(action_id);
                if idx < ACTION_COUNT && !self.dirty_actions[idx] {
                    self.config.actions[idx] = anim;
                    if idx == self.selected_action {
                        self.hex_buffers.action = anim.color.to_hex_string();
                    }
                }
            }
            LedMessage::End => {
                self.syncing = false;
                self.sync_started = None;
                self.synced_with_device = true;
                self.refresh_hex_buffers_respecting_dirty();
                self.sync_completed = self.has_pending_changes();
                if self.has_pending_changes() {
                    self.set_status(
                        "Synced LED configuration from mouse (keeping unsent local edits).",
                        COLOR_WARN,
                    );
                } else {
                    self.set_status("Synced LED configuration from mouse.", COLOR_OK);
                }
            }
            LedMessage::Ok(detail) => {
                if detail == "SAVE"
                    && let Some(info) = &mut self.fw_info
                {
                    info.saved = true;
                }
                if detail == "FACTORY"
                    && let Some(info) = &mut self.fw_info
                {
                    info.saved = false;
                }
                match detail.as_str() {
                    "SET" | "ALL" => {}
                    d if d.starts_with("PIX ")
                        || d.starts_with("ACT ")
                        || d.starts_with("WATCH ") => {}
                    "SAVE" => self.set_status(
                        "Saved LED config to mouse flash (/led_config.bin).",
                        COLOR_OK,
                    ),
                    "LOAD" => self.set_status("Reloaded LED config from mouse flash.", COLOR_OK),
                    "RESET" => {
                        self.set_status("Reset in-RAM LED config to factory defaults.", COLOR_OK)
                    }
                    "FACTORY" => {
                        self.set_status("Factory reset complete (flash file removed).", COLOR_OK)
                    }
                    "PREVIEW" => self.set_status("Playing custom preview on mouse.", COLOR_OK),
                    d if d.starts_with("TEST ") => {
                        let text =
                            format!("Triggered action test ({}).", self.last_action_sent_label);
                        self.set_status(&text, COLOR_OK);
                    }
                    _ => {
                        let text = format!("Mouse OK: {detail}");
                        self.set_status(&text, COLOR_OK);
                    }
                }
            }
            LedMessage::Err(err) => {
                self.syncing = false;
                self.sync_started = None;
                self.set_status(&format!("Mouse LED error: {err}"), COLOR_ERROR);
            }
            // Live frames are consumed separately by `SerialPanel` so they
            // never starve configuration replies from the message queue.
            LedMessage::Live(_) => {}
        }
    }

    fn refresh_hex_buffers(&mut self) {
        self.hex_buffers =
            HexBuffers::from_config(&self.config, self.selected_led, self.selected_action);
    }

    fn refresh_hex_buffers_respecting_dirty(&mut self) {
        if !self.dirty_cfg {
            self.hex_buffers.primary = self.config.color.to_hex_string();
            self.hex_buffers.secondary = self.config.color2.to_hex_string();
            self.hex_buffers.glow = self.config.input_glow_color.to_hex_string();
        }
        if !self.dirty_pixels[self.selected_led] {
            self.hex_buffers.pixel = self.config.pixels[self.selected_led].color.to_hex_string();
        }
        if !self.dirty_actions[self.selected_action] {
            self.hex_buffers.action = self.config.actions[self.selected_action]
                .color
                .to_hex_string();
        }
    }

    fn set_status(&mut self, text: &str, color: Color32) {
        self.status_text = text.to_owned();
        self.status_color = color;
    }

    fn start_preview(&mut self, anim: ActionAnim, label: impl Into<String>) {
        self.active_preview = Some(ActivePreview {
            anim,
            action: None,
            label: label.into(),
            started: Instant::now(),
            duration: Duration::from_millis(anim.preview_duration_ms()),
        });
    }

    fn start_action_preview(&mut self, action: LedAction, anim: ActionAnim, label: &str) {
        self.active_preview = Some(ActivePreview {
            anim,
            action: Some(action),
            label: label.to_owned(),
            started: Instant::now(),
            duration: Duration::from_millis(anim.action_preview_duration_ms(action, &self.config)),
        });
    }

    pub fn ui(
        &mut self,
        ui: &mut egui::Ui,
        now: Instant,
        serial: &mut SerialPanel,
        live_hid: PreviewInputs,
    ) {
        egui::ScrollArea::vertical()
            .id_salt("led_studio_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                self.render_header(ui, serial);
                ui.separator();

                let avail_w = ui.available_width();
                if avail_w >= 860.0 {
                    ui.horizontal_top(|ui| {
                        ui.vertical(|ui| {
                            ui.set_width(340.0);
                            self.render_ring_panel(ui, now, live_hid, serial);
                        });
                        ui.separator();
                        ui.vertical(|ui| {
                            ui.set_min_width(480.0);
                            self.render_editor_panel(ui, serial);
                        });
                    });
                } else {
                    self.render_ring_panel(ui, now, live_hid, serial);
                    ui.separator();
                    self.render_editor_panel(ui, serial);
                }
            });
    }

    fn render_header(&mut self, ui: &mut egui::Ui, serial: &mut SerialPanel) {
        ui.horizontal_wrapped(|ui| {
            ui.heading("LED Lighting Studio");
            if serial.is_simulated() {
                ui.colored_label(
                    COLOR_WARN,
                    RichText::new("[SIMULATED LED FIRMWARE]").strong(),
                );
            }
            if let Some(info) = &self.fw_info {
                ui.separator();
                ui.monospace(format!(
                    "fw v{} | {} LEDs | {} actions | flash: {}",
                    info.version,
                    info.leds,
                    info.actions,
                    if info.saved { "saved" } else { "default" }
                ));
            }
        });

        serial.render_compact_port_bar(ui);

        let connected = serial.is_connected();
        let can_use_device = self.can_talk_to_device(serial);
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut self.live_apply, "Live apply")
                .on_hover_text("Automatically send edits to the mouse RAM while connected");

            if ui
                .add_enabled(can_use_device, egui::Button::new("Read from Mouse"))
                .clicked()
            {
                self.clear_dirty();
                self.refresh_hex_buffers();
                self.begin_sync(Instant::now());
                serial.send_command("LED INFO\n");
                serial.send_command("LED GET\n");
                self.set_status("Reading LED config from mouse...", COLOR_WARN);
            }
            if ui
                .add_enabled(can_use_device, egui::Button::new("Apply Now"))
                .clicked()
            {
                self.push_full_config(serial);
            }
            if ui
                .add_enabled(can_use_device, egui::Button::new("Save to Flash"))
                .on_hover_text("Persist current LED configuration to LittleFS (/led_config.bin)")
                .clicked()
            {
                self.push_full_config(serial);
                serial.send_command("LED SAVE\n");
            }
            if ui
                .add_enabled(can_use_device, egui::Button::new("Reload Flash"))
                .clicked()
            {
                self.clear_dirty();
                self.refresh_hex_buffers();
                self.begin_sync(Instant::now());
                serial.send_command("LED LOAD\n");
                self.set_status("Reloading LED config from mouse flash...", COLOR_WARN);
            }
            if ui.button("Reset Defaults").clicked() {
                self.config = LedConfig::factory_default();
                self.refresh_hex_buffers();
                if can_use_device {
                    self.clear_dirty();
                    self.begin_sync(Instant::now());
                    serial.send_command("LED RESET\n");
                    self.set_status(
                        "Requested factory default lighting from mouse...",
                        COLOR_WARN,
                    );
                } else {
                    // Offline, or a snapshot exchange is in flight: keep the
                    // defaults as pending local edits so the incoming snapshot
                    // cannot overwrite them and they flush afterwards.
                    self.mark_all_dirty();
                    self.set_status("Loaded factory default lighting.", COLOR_WARN);
                }
            }
            if !self.confirm_factory_reset {
                if ui
                    .add_enabled(can_use_device, egui::Button::new("Factory Reset..."))
                    .clicked()
                {
                    self.confirm_factory_reset = true;
                }
            } else {
                ui.colored_label(COLOR_ERROR, "Erase saved flash LED config?");
                if ui
                    .add_enabled(can_use_device, egui::Button::new("Confirm Erase"))
                    .clicked()
                {
                    self.confirm_factory_reset = false;
                    self.config = LedConfig::factory_default();
                    self.refresh_hex_buffers();
                    self.clear_dirty();
                    self.begin_sync(Instant::now());
                    serial.send_command("LED FACTORY\n");
                    self.set_status("Factory reset in progress...", COLOR_WARN);
                }
                if ui.button("Cancel").clicked() {
                    self.confirm_factory_reset = false;
                }
            }
        });

        ui.horizontal_wrapped(|ui| {
            let badge = if !connected {
                (Color32::GRAY, "Offline")
            } else if self.syncing {
                (COLOR_WARN, "Syncing...")
            } else if self.synced_with_device {
                (COLOR_OK, "Synced")
            } else {
                (COLOR_WARN, "Connected")
            };
            ui.colored_label(badge.0, RichText::new(badge.1).strong());
            ui.colored_label(self.status_color, &self.status_text);
            if connected && self.has_pending_changes() {
                ui.colored_label(COLOR_WARN, "• unsent changes");
            }
            if self.live_active {
                ui.colored_label(COLOR_OK, RichText::new("• live ring feed").small());
            }
        });

        ui.horizontal_wrapped(|ui| {
            ui.label("PC profile JSON:");
            ui.add(
                egui::TextEdit::singleline(&mut self.profile_path)
                    .desired_width(240.0)
                    .hint_text("led_profiles/my_theme.json"),
            );
            if ui.button("Export JSON").clicked() {
                self.export_json();
            }
            if ui.button("Import JSON").clicked() {
                self.import_json(serial);
            }
        });
    }

    fn export_json(&mut self) {
        let path = PathBuf::from(self.profile_path.trim());
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
            && let Err(err) = std::fs::create_dir_all(parent)
        {
            self.set_status(&format!("Could not create folder: {err}"), COLOR_ERROR);
            return;
        }
        match serde_json::to_string_pretty(&self.config) {
            Ok(json) => match std::fs::write(&path, json) {
                Ok(()) => {
                    self.set_status(&format!("Exported profile to {}", path.display()), COLOR_OK)
                }
                Err(err) => self.set_status(&format!("Export failed: {err}"), COLOR_ERROR),
            },
            Err(err) => self.set_status(&format!("Serialize failed: {err}"), COLOR_ERROR),
        }
    }

    fn import_json(&mut self, serial: &SerialPanel) {
        let path = PathBuf::from(self.profile_path.trim());
        let text = match std::fs::read_to_string(&path) {
            Ok(text) => text,
            Err(err) => {
                self.set_status(&format!("Import failed: {err}"), COLOR_ERROR);
                return;
            }
        };
        match serde_json::from_str::<LedConfig>(&text) {
            Ok(mut cfg) => {
                cfg.sanitize();
                self.config = cfg;
                self.refresh_hex_buffers();
                self.mark_all_dirty();
                if self.live_apply && self.can_talk_to_device(serial) {
                    self.push_full_config(serial);
                }
                self.set_status(
                    &format!("Imported profile from {}", path.display()),
                    COLOR_OK,
                );
            }
            Err(err) => self.set_status(&format!("Invalid profile JSON: {err}"), COLOR_ERROR),
        }
    }

    fn render_ring_panel(
        &mut self,
        ui: &mut egui::Ui,
        now: Instant,
        live_hid: PreviewInputs,
        serial: &SerialPanel,
    ) {
        ui.heading("Live Ring Preview (D1–D8)");
        ui.label(
            RichText::new("Click any LED on the ring to select & edit it individually.")
                .small()
                .weak(),
        );

        let live_colors = serial.latest_led_live(now, LIVE_FEED_TIMEOUT);
        if live_colors.is_some() {
            let label = if serial.is_simulated() {
                "LIVE: simulated firmware pixel feed (~20 Hz)"
            } else {
                "LIVE: mouse hardware pixel feed (~20 Hz)"
            };
            ui.colored_label(COLOR_OK, RichText::new(label).small().strong());
        } else if serial.is_connected() {
            ui.colored_label(
                COLOR_WARN,
                RichText::new("No live feed yet — showing local simulator preview.").small(),
            );
        } else {
            ui.colored_label(
                Color32::GRAY,
                RichText::new("Offline preview (local simulator, no live feed).").small(),
            );
        }

        let inputs = if self.use_live_hid {
            live_hid
        } else {
            self.manual_inputs
        };
        let t_s = now.saturating_duration_since(self.started).as_secs_f64();
        let override_anim = self.active_preview.as_ref().map(|p| {
            (
                p.anim,
                now.saturating_duration_since(p.started).as_secs_f64(),
            )
        });

        let colors = live_colors.unwrap_or_else(|| {
            if let Some(preview) = &self.active_preview
                && let Some(action) = preview.action
            {
                return sample_action_preview_colors(
                    &self.config,
                    t_s,
                    inputs,
                    action,
                    preview.anim,
                    now.saturating_duration_since(preview.started).as_secs_f64(),
                );
            }
            sample_ring_colors(&self.config, t_s, inputs, override_anim)
        });

        // Draw interactive circular LED ring matching hardware layout (D1 at 11 o'clock CCW)
        let size = Vec2::splat(300.0);
        let (rect, response) = ui.allocate_exact_size(size, Sense::click());
        let painter = ui.painter_at(rect);
        let center = rect.center();
        let ring_r = 104.0;
        let knob_r = 68.0;

        // Outer base body
        painter.circle_filled(center, 138.0, Color32::from_rgb(24, 26, 32));
        painter.circle_stroke(
            center,
            138.0,
            Stroke::new(1.5, Color32::from_rgb(60, 66, 80)),
        );

        // Subtle diffuser track
        painter.circle_stroke(
            center,
            ring_r,
            Stroke::new(18.0, Color32::from_rgb(16, 18, 22)),
        );

        // Center CAD mouse knob with simulated tilt offset
        let knob_offset = Vec2::new(
            (inputs.x + inputs.ry).clamp(-1.0, 1.0) * 10.0,
            -(inputs.y - inputs.rx).clamp(-1.0, 1.0) * 10.0,
        );
        let knob_center = center + knob_offset;
        painter.circle_filled(knob_center, knob_r, Color32::from_rgb(38, 42, 50));
        painter.circle_stroke(
            knob_center,
            knob_r,
            Stroke::new(2.0, Color32::from_rgb(80, 88, 104)),
        );
        painter.text(
            knob_center,
            egui::Align2::CENTER_CENTER,
            "CAD\nMOUSE",
            egui::FontId::monospace(13.0),
            Color32::from_rgb(160, 170, 190),
        );

        // Top USB notch marker
        painter.rect_filled(
            egui::Rect::from_center_size(
                Pos2::new(center.x, rect.top() + 8.0),
                Vec2::new(28.0, 7.0),
            ),
            2.0,
            Color32::from_rgb(90, 96, 110),
        );

        // Click detection + LED rendering
        let clicked_pos = if response.clicked() {
            response.interact_pointer_pos()
        } else {
            None
        };

        for (i, &(dx, dy)) in LED_DIRECTIONS.iter().enumerate() {
            // Note: firmware +Y is forward (up on screen), so screen_y = -dy
            let pos = Pos2::new(center.x + dx * ring_r, center.y - dy * ring_r);

            if let Some(cp) = clicked_pos
                && cp.distance(pos) <= 26.0
            {
                self.selected_led = i;
                self.hex_buffers.pixel = self.config.pixels[i].color.to_hex_string();
                self.sub_tab = LedSubTab::Pixels;
            }

            let rgb = colors[i];
            let lum = f32::from(rgb.r).max(f32::from(rgb.g)).max(f32::from(rgb.b));
            let led_col = Color32::from_rgb(rgb.r, rgb.g, rgb.b);

            // Soft outer glow halo scaled by brightness
            if lum > 4.0 {
                let glow_alpha = ((lum / 255.0) * 95.0).clamp(12.0, 95.0) as u8;
                let glow_col = Color32::from_rgba_unmultiplied(rgb.r, rgb.g, rgb.b, glow_alpha);
                painter.circle_filled(pos, 29.0, glow_col);
                let inner_glow = Color32::from_rgba_unmultiplied(
                    rgb.r,
                    rgb.g,
                    rgb.b,
                    glow_alpha.saturating_mul(2),
                );
                painter.circle_filled(pos, 21.0, inner_glow);
            }

            // LED chip dot
            painter.circle_filled(pos, 14.0, led_col);
            let is_sel = self.sub_tab == LedSubTab::Pixels && self.selected_led == i;
            let border = if is_sel {
                Stroke::new(2.5, Color32::WHITE)
            } else {
                Stroke::new(1.2, Color32::from_rgb(100, 108, 125))
            };
            painter.circle_stroke(pos, 14.0, border);

            // Label D1..D8 just outside
            let label_pos = Pos2::new(
                center.x + dx * (ring_r + 25.0),
                center.y - dy * (ring_r + 25.0),
            );
            painter.text(
                label_pos,
                egui::Align2::CENTER_CENTER,
                format!("D{}", i + 1),
                egui::FontId::monospace(10.5),
                if is_sel {
                    Color32::WHITE
                } else {
                    Color32::from_rgb(170, 178, 195)
                },
            );
        }

        let mut stop_preview = false;
        if let Some(preview) = &self.active_preview {
            let rem = preview
                .duration
                .saturating_sub(now.saturating_duration_since(preview.started))
                .as_secs_f32();
            ui.horizontal(|ui| {
                ui.colored_label(
                    COLOR_OK,
                    RichText::new(format!("Previewing: {} ({rem:.2}s)", preview.label)).strong(),
                );
                if ui.small_button("Stop").clicked() {
                    stop_preview = true;
                }
            });
            if live_colors.is_some() {
                ui.label(
                    RichText::new("Live mouse pixels have priority until the feed stops.")
                        .small()
                        .weak(),
                );
            }
        }
        if stop_preview {
            self.active_preview = None;
        }

        ui.separator();
        ui.label(RichText::new("Input glow test simulator").strong());
        ui.checkbox(&mut self.use_live_hid, "Use live HID mouse input");
        ui.add_enabled_ui(!self.use_live_hid, |ui| {
            let slider = |ui: &mut egui::Ui, label: &str, value: &mut f32| {
                ui.horizontal(|ui| {
                    ui.label(label);
                    ui.add(egui::Slider::new(value, -1.0..=1.0).fixed_decimals(2));
                });
            };
            slider(ui, "X:", &mut self.manual_inputs.x);
            slider(ui, "Y:", &mut self.manual_inputs.y);
            slider(ui, "Z:", &mut self.manual_inputs.z);
            slider(ui, "RX:", &mut self.manual_inputs.rx);
            slider(ui, "RY:", &mut self.manual_inputs.ry);
            slider(ui, "RZ:", &mut self.manual_inputs.rz);
            if ui.small_button("Center knob").clicked() {
                self.manual_inputs = PreviewInputs::default();
            }
        });

        ui.separator();
        ui.label(RichText::new("Quick presets").strong());
        ui.horizontal_wrapped(|ui| {
            for preset in &LED_PRESETS {
                if ui.button(preset.name).clicked() {
                    (preset.apply)(&mut self.config);
                    self.config.sanitize();
                    self.refresh_hex_buffers();
                    self.mark_all_dirty();
                    if self.live_apply && self.can_talk_to_device(serial) {
                        self.push_full_config(serial);
                    }
                    self.set_status(&format!("Applied preset: {}", preset.name), COLOR_OK);
                }
            }
        });
    }

    fn render_editor_panel(&mut self, ui: &mut egui::Ui, serial: &SerialPanel) {
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.sub_tab, LedSubTab::Base, "Base & Mode");
            ui.selectable_value(&mut self.sub_tab, LedSubTab::Pixels, "Per-LED (D1–D8)");
            ui.selectable_value(&mut self.sub_tab, LedSubTab::Glow, "Input Glow");
            ui.selectable_value(&mut self.sub_tab, LedSubTab::Actions, "Action Animations");
        });
        ui.separator();

        match self.sub_tab {
            LedSubTab::Base => self.render_base_tab(ui, serial),
            LedSubTab::Pixels => self.render_pixels_tab(ui, serial),
            LedSubTab::Glow => self.render_glow_tab(ui),
            LedSubTab::Actions => self.render_actions_tab(ui, serial),
        }
    }

    fn render_base_tab(&mut self, ui: &mut egui::Ui, serial: &SerialPanel) {
        let mut changed = false;

        ui.heading("Master & Base Mode");
        changed |= ui
            .checkbox(&mut self.config.enabled, "Enable mouse lighting")
            .changed();

        ui.horizontal(|ui| {
            ui.label("Global brightness:");
            changed |= ui
                .add(egui::Slider::new(&mut self.config.brightness, 0..=255))
                .changed();
            let pct = (f32::from(self.config.brightness) / 255.0 * 100.0).round();
            ui.monospace(format!("{pct:.0}%"));
        });

        ui.horizontal(|ui| {
            ui.label("Base mode:");
            egui::ComboBox::from_id_salt("led_base_mode")
                .selected_text(self.config.mode.label())
                .show_ui(ui, |ui| {
                    for mode in LedMode::BASE_MODES {
                        if ui
                            .selectable_value(&mut self.config.mode, mode, mode.label())
                            .changed()
                        {
                            changed = true;
                            self.config.custom_leds_enabled = mode == LedMode::CustomLeds;
                        }
                    }
                });
        });

        if self.config.mode == LedMode::Spinner {
            ui.horizontal(|ui| {
                ui.label("Spinner style:");
                let current = if self.config.submode == LedSubMode::None {
                    LedSubMode::SpinnerSingle
                } else {
                    self.config.submode
                };
                egui::ComboBox::from_id_salt("led_base_submode")
                    .selected_text(current.label())
                    .show_ui(ui, |ui| {
                        for sub in LedSubMode::SPINNER_OPTIONS {
                            if ui
                                .selectable_value(&mut self.config.submode, sub, sub.label())
                                .changed()
                            {
                                changed = true;
                            }
                        }
                    });
            });
        }

        if matches!(
            self.config.mode,
            LedMode::Spinner | LedMode::Rainbow | LedMode::Wave
        ) {
            ui.horizontal(|ui| {
                ui.label("Direction:");
                changed |= ui
                    .radio_value(&mut self.config.clockwise, true, "Clockwise (CW)")
                    .changed();
                changed |= ui
                    .radio_value(&mut self.config.clockwise, false, "Counter-clockwise (CCW)")
                    .changed();
            });
        }

        ui.separator();
        ui.label(RichText::new("Primary color").strong());
        changed |= edit_rgb_color(
            ui,
            "primary_col",
            &mut self.config.color,
            &mut self.hex_buffers.primary,
        );

        ui.add_space(6.0);
        ui.label(RichText::new("Secondary color (Wave / gradient)").strong());
        changed |= edit_rgb_color(
            ui,
            "secondary_col",
            &mut self.config.color2,
            &mut self.hex_buffers.secondary,
        );

        ui.separator();
        ui.label(RichText::new("Timing & speed").strong());
        let step1_label = match self.config.mode {
            LedMode::Blinking => "Blink ON duration (ms):",
            LedMode::Pulse => "Pulse cycle period (ms):",
            LedMode::Spinner => "Spinner step time (ms):",
            LedMode::Rainbow => "Rainbow step time (ms):",
            LedMode::Wave => "Wave step time (ms):",
            _ => "Step 1 (ms):",
        };
        ui.horizontal(|ui| {
            ui.label(step1_label);
            changed |= ui
                .add(egui::Slider::new(&mut self.config.step1_ms, 10..=5000).logarithmic(true))
                .changed();
        });
        if self.config.mode == LedMode::Blinking {
            ui.horizontal(|ui| {
                ui.label("Blink OFF duration (ms):");
                changed |= ui
                    .add(egui::Slider::new(&mut self.config.step2_ms, 10..=5000).logarithmic(true))
                    .changed();
            });
        }

        ui.separator();
        ui.label(RichText::new("Power transitions").strong());
        ui.label(
            RichText::new(
                "Wake/Sleep fade durations are edited on the Actions tab (per-action fade duration). The legacy fade_on/fade_off fields are only a firmware fallback when an action duration is 0.",
            )
            .small()
            .weak(),
        );

        ui.add_space(8.0);
        let preview_mode = if self.config.custom_leds_enabled {
            LedMode::CustomLeds
        } else {
            self.config.mode
        };
        let preview_anim = ActionAnim {
            enabled: true,
            mode: preview_mode,
            submode: self.config.submode,
            clockwise: self.config.clockwise,
            color: self.config.color,
            step1_ms: self.config.step1_ms,
            step2_ms: self.config.step2_ms,
            repeats: 2,
            brightness: 0,
        };
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(
                    preview_mode != LedMode::Off,
                    egui::Button::new("Preview mode on ring"),
                )
                .on_disabled_hover_text("Mode OFF has no animation to preview.")
                .clicked()
            {
                self.start_preview(preview_anim, preview_mode.label());
            }
            if ui
                .add_enabled(
                    self.can_talk_to_device(serial) && preview_mode != LedMode::Off,
                    egui::Button::new("Test on Mouse"),
                )
                .on_disabled_hover_text(
                    "Connect to the mouse and choose a mode other than OFF to preview.",
                )
                .clicked()
            {
                self.flush_dirty(serial);
                serial.send_command(format_preview_cmd(preview_anim));
            }
            ui.label(
                RichText::new(format!(
                    "Ring duration: {:.2}s",
                    preview_anim.preview_duration_s()
                ))
                .small()
                .weak(),
            );
        });

        if changed {
            self.config.sanitize();
            self.dirty_cfg = true;
        }
    }

    fn render_pixels_tab(&mut self, ui: &mut egui::Ui, serial: &SerialPanel) {
        ui.heading("Individual Per-LED Control (D1–D8)");
        if ui
            .checkbox(
                &mut self.config.custom_leds_enabled,
                "Use per-LED custom colors & brightnesses as base layer",
            )
            .on_hover_text("When enabled, each LED D1..D8 keeps its own color, brightness and on/off state. Input glow still blends on top if enabled.")
            .changed()
        {
            if self.config.custom_leds_enabled {
                self.config.mode = LedMode::CustomLeds;
            } else if self.config.mode == LedMode::CustomLeds {
                self.config.mode = LedMode::Solid;
            }
            self.dirty_cfg = true;
        }

        ui.horizontal_wrapped(|ui| {
            for i in 0..NUM_LEDS {
                let p = self.config.pixels[i];
                let swatch = if p.enabled {
                    let s = p.color.scale(p.brightness);
                    Color32::from_rgb(s.r, s.g, s.b)
                } else {
                    Color32::from_rgb(20, 20, 24)
                };
                let selected = self.selected_led == i;
                let btn = egui::Button::new(format!("D{}", i + 1))
                    .fill(if selected {
                        Color32::from_rgb(60, 75, 105)
                    } else {
                        Color32::from_rgb(35, 38, 45)
                    })
                    .stroke(Stroke::new(if selected { 2.0 } else { 1.0 }, swatch));
                if ui.add(btn).clicked() {
                    self.selected_led = i;
                    self.hex_buffers.pixel = self.config.pixels[i].color.to_hex_string();
                }
            }
        });

        ui.separator();
        let idx = self.selected_led;
        let mut pix_changed = false;
        ui.heading(format!("Editing LED D{}", idx + 1));
        {
            let p = &mut self.config.pixels[idx];
            pix_changed |= ui.checkbox(&mut p.enabled, "LED enabled").changed();
            pix_changed |= edit_rgb_color(
                ui,
                "selected_pix_col",
                &mut p.color,
                &mut self.hex_buffers.pixel,
            );
            ui.horizontal(|ui| {
                ui.label("Individual brightness:");
                pix_changed |= ui
                    .add(egui::Slider::new(&mut p.brightness, 0..=255))
                    .changed();
                let pct = (f32::from(p.brightness) / 255.0 * 100.0).round();
                ui.monospace(format!("{pct:.0}%"));
            });
        }
        if pix_changed {
            self.dirty_pixels[idx] = true;
        }

        ui.separator();
        ui.label(RichText::new("Ring tools").strong());
        ui.horizontal_wrapped(|ui| {
            if ui
                .button("Copy D{} → All".replace("{}", &(idx + 1).to_string()))
                .clicked()
            {
                let src = self.config.pixels[idx];
                self.config.pixels = [src; NUM_LEDS];
                self.dirty_pixels = [true; NUM_LEDS];
                if self.live_apply && self.can_talk_to_device(serial) {
                    serial.send_command(format_all_pixels_cmd(
                        src.enabled,
                        src.color,
                        src.brightness,
                    ));
                    self.dirty_pixels = [false; NUM_LEDS];
                }
            }
            if ui.button("Rainbow spread").clicked() {
                for (i, pixel) in self.config.pixels.iter_mut().enumerate() {
                    let hue = ((i as u32 * 1536) / NUM_LEDS as u32) as u16;
                    pixel.enabled = true;
                    pixel.color = Rgb::hsv_1536(hue);
                    pixel.brightness = 255;
                }
                self.hex_buffers.pixel = self.config.pixels[idx].color.to_hex_string();
                self.dirty_pixels = [true; NUM_LEDS];
            }
            if ui.button("Gradient D1→D8").clicked() {
                let c1 = self.config.color;
                let c2 = self.config.color2;
                for (i, pixel) in self.config.pixels.iter_mut().enumerate() {
                    let t = i as f32 / (NUM_LEDS - 1) as f32;
                    pixel.enabled = true;
                    pixel.color = c1.lerp(c2, t);
                    pixel.brightness = 255;
                }
                self.hex_buffers.pixel = self.config.pixels[idx].color.to_hex_string();
                self.dirty_pixels = [true; NUM_LEDS];
            }
            if ui.button("Rotate CW").clicked() {
                self.config.pixels.rotate_left(1);
                self.hex_buffers.pixel = self.config.pixels[idx].color.to_hex_string();
                self.dirty_pixels = [true; NUM_LEDS];
            }
            if ui.button("Rotate CCW").clicked() {
                self.config.pixels.rotate_right(1);
                self.hex_buffers.pixel = self.config.pixels[idx].color.to_hex_string();
                self.dirty_pixels = [true; NUM_LEDS];
            }
            if ui.button("Mirror L/R").clicked() {
                let pairs = [(0, 7), (1, 6), (2, 5), (3, 4)];
                for (l, r) in pairs {
                    self.config.pixels[r] = self.config.pixels[l];
                }
                self.hex_buffers.pixel = self.config.pixels[idx].color.to_hex_string();
                self.dirty_pixels = [true; NUM_LEDS];
            }
            if ui.button("All On").clicked() {
                for p in &mut self.config.pixels {
                    p.enabled = true;
                }
                self.dirty_pixels = [true; NUM_LEDS];
            }
            if ui.button("All Off").clicked() {
                for p in &mut self.config.pixels {
                    p.enabled = false;
                }
                self.dirty_pixels = [true; NUM_LEDS];
            }
        });

        ui.separator();
        egui::Grid::new("led_pixels_table")
            .num_columns(5)
            .striped(true)
            .show(ui, |ui| {
                ui.strong("LED");
                ui.strong("On");
                ui.strong("Color");
                ui.strong("Hex");
                ui.strong("Brightness");
                ui.end_row();
                for i in 0..NUM_LEDS {
                    let mut row_changed = false;
                    let is_sel = self.selected_led == i;
                    if ui.selectable_label(is_sel, format!("D{}", i + 1)).clicked() {
                        self.selected_led = i;
                        self.hex_buffers.pixel = self.config.pixels[i].color.to_hex_string();
                    }
                    let p = &mut self.config.pixels[i];
                    row_changed |= ui.checkbox(&mut p.enabled, "").changed();
                    let mut rgb_arr = [p.color.r, p.color.g, p.color.b];
                    if ui.color_edit_button_srgb(&mut rgb_arr).changed() {
                        p.color = Rgb::new(rgb_arr[0], rgb_arr[1], rgb_arr[2]);
                        row_changed = true;
                        if is_sel {
                            self.hex_buffers.pixel = p.color.to_hex_string();
                        }
                    }
                    ui.monospace(p.color.to_hex_string());
                    row_changed |= ui
                        .add(egui::Slider::new(&mut p.brightness, 0..=255))
                        .changed();
                    if row_changed {
                        self.dirty_pixels[i] = true;
                    }
                    ui.end_row();
                }
            });
    }

    fn render_glow_tab(&mut self, ui: &mut egui::Ui) {
        let mut changed = false;
        ui.heading("Reactive 6-DoF Input Glow");
        ui.label(
            "When enabled in Solid or Per-LED Custom mode, the ring reacts dynamically to knob translation, tilt, push/pull (Z), and twist (RZ).",
        );
        ui.add_space(4.0);

        changed |= ui
            .checkbox(
                &mut self.config.input_glow_enabled,
                "Enable reactive input glow",
            )
            .changed();
        changed |= ui
            .checkbox(
                &mut self.config.input_glow_z_enabled,
                "Z-axis push/pull brightness & color scaling",
            )
            .changed();
        changed |= ui
            .checkbox(
                &mut self.config.input_glow_rz_enabled,
                "RZ-axis rotation 4-LED arc indicator",
            )
            .changed();

        ui.separator();
        ui.label(RichText::new("Glow color").strong());
        changed |= edit_rgb_color(
            ui,
            "glow_col",
            &mut self.config.input_glow_color,
            &mut self.hex_buffers.glow,
        );

        ui.separator();
        ui.horizontal(|ui| {
            ui.label("Min brightness (pressed down):");
            changed |= ui
                .add(egui::Slider::new(
                    &mut self.config.input_glow_min_brightness,
                    0..=255,
                ))
                .changed();
        });
        ui.horizontal(|ui| {
            ui.label("Max brightness (peak glow):");
            changed |= ui
                .add(egui::Slider::new(
                    &mut self.config.input_glow_max_brightness,
                    0..=255,
                ))
                .changed();
        });
        ui.horizontal(|ui| {
            ui.label("Sensitivity:");
            changed |= ui
                .add(
                    egui::Slider::new(&mut self.config.input_glow_sensitivity_pct, 10..=300)
                        .suffix("%"),
                )
                .changed();
        });

        ui.add_space(6.0);
        ui.label(
            RichText::new(
                "Tip: use the 'Input glow test simulator' sliders under the ring on the left to test X, Y, Z, RX, RY and RZ response live.",
            )
            .small()
            .weak(),
        );

        if changed {
            self.config.sanitize();
            self.dirty_cfg = true;
        }
    }

    fn render_actions_tab(&mut self, ui: &mut egui::Ui, serial: &SerialPanel) {
        ui.heading("Per-Action Animations (States, Events, Buttons, Power)");
        ui.label("Customize the exact LED animation played for every mouse state, button press, calibration event, and sleep/wake transition.");
        ui.add_space(4.0);

        ui.horizontal_wrapped(|ui| {
            for action in LedAction::ALL {
                let idx = usize::from(action.as_u8());
                let a = self.config.actions[idx];
                let selected = self.selected_action == idx;
                let swatch = if a.enabled && a.mode != LedMode::Off {
                    Color32::from_rgb(a.color.r, a.color.g, a.color.b)
                } else {
                    Color32::from_rgb(65, 68, 75)
                };
                let label = format!("{} • {}", action.category(), action.label());
                let btn = egui::Button::new(label)
                    .fill(if selected {
                        Color32::from_rgb(55, 72, 102)
                    } else {
                        Color32::from_rgb(33, 36, 42)
                    })
                    .stroke(Stroke::new(if selected { 2.0 } else { 1.0 }, swatch));
                if ui.add(btn).clicked() {
                    self.selected_action = idx;
                    self.hex_buffers.action = a.color.to_hex_string();
                }
            }
        });

        ui.separator();
        let idx = self.selected_action;
        let action = LedAction::from_u8(idx as u8).unwrap_or(LedAction::Boot);
        let mut changed = false;

        ui.horizontal(|ui| {
            ui.heading(format!("{} — {}", action.category(), action.label()));
            ui.label(
                RichText::new(if action.is_one_shot() {
                    "(one-shot animation)"
                } else {
                    "(state / transition)"
                })
                .weak(),
            );
        });

        {
            let a = &mut self.config.actions[idx];
            changed |= ui.checkbox(&mut a.enabled, "Animation enabled").changed();

            ui.horizontal(|ui| {
                ui.label("Mode:");
                egui::ComboBox::from_id_salt("led_action_mode")
                    .selected_text(a.mode.label())
                    .show_ui(ui, |ui| {
                        for mode in LedMode::ALL {
                            changed |= ui
                                .selectable_value(&mut a.mode, mode, mode.label())
                                .changed();
                        }
                    });
            });

            if a.mode == LedMode::Spinner {
                ui.horizontal(|ui| {
                    ui.label("Spinner style:");
                    let cur = if a.submode == LedSubMode::None {
                        LedSubMode::SpinnerFull
                    } else {
                        a.submode
                    };
                    egui::ComboBox::from_id_salt("led_action_submode")
                        .selected_text(cur.label())
                        .show_ui(ui, |ui| {
                            for sub in LedSubMode::SPINNER_OPTIONS {
                                changed |= ui
                                    .selectable_value(&mut a.submode, sub, sub.label())
                                    .changed();
                            }
                        });
                });
            }

            if matches!(a.mode, LedMode::Spinner | LedMode::Rainbow | LedMode::Wave) {
                ui.horizontal(|ui| {
                    ui.label("Direction:");
                    changed |= ui.radio_value(&mut a.clockwise, true, "CW").changed();
                    changed |= ui.radio_value(&mut a.clockwise, false, "CCW").changed();
                });
            }

            if !matches!(
                a.mode,
                LedMode::Off | LedMode::Rainbow | LedMode::CustomLeds
            ) {
                ui.add_space(4.0);
                ui.label(RichText::new("Action color").strong());
                changed |=
                    edit_rgb_color(ui, "action_col", &mut a.color, &mut self.hex_buffers.action);
            }

            ui.add_space(4.0);
            if action.is_power_transition() {
                ui.horizontal(|ui| {
                    ui.label("Fade duration (ms):");
                    changed |= ui
                        .add(egui::Slider::new(&mut a.step1_ms, 10..=5000).logarithmic(true))
                        .changed();
                });
            } else if matches!(
                a.mode,
                LedMode::Blinking
                    | LedMode::Pulse
                    | LedMode::Spinner
                    | LedMode::Rainbow
                    | LedMode::Wave
            ) {
                let s1_label = match a.mode {
                    LedMode::Blinking => "ON duration (ms):",
                    LedMode::Pulse => "Pulse period (ms):",
                    _ => "Step speed (ms):",
                };
                ui.horizontal(|ui| {
                    ui.label(s1_label);
                    changed |= ui
                        .add(egui::Slider::new(&mut a.step1_ms, 10..=5000).logarithmic(true))
                        .changed();
                });
            }
            if a.mode == LedMode::Blinking {
                ui.horizontal(|ui| {
                    ui.label("OFF duration (ms):");
                    changed |= ui
                        .add(egui::Slider::new(&mut a.step2_ms, 10..=5000).logarithmic(true))
                        .changed();
                });
            }
            if action.is_one_shot() && a.mode != LedMode::Off {
                ui.horizontal(|ui| {
                    ui.label("Repeats:");
                    changed |= ui.add(egui::Slider::new(&mut a.repeats, 1..=20)).changed();
                });
            }

            let mut use_global_bri = a.brightness == 0;
            ui.horizontal(|ui| {
                if ui
                    .checkbox(&mut use_global_bri, "Use global brightness")
                    .changed()
                {
                    a.brightness = if use_global_bri {
                        0
                    } else {
                        self.config.brightness.max(1)
                    };
                    changed = true;
                }
                if !use_global_bri {
                    changed |= ui
                        .add(egui::Slider::new(&mut a.brightness, 1..=255))
                        .changed();
                }
            });

            if changed {
                a.sanitize();
            }
        }

        if changed {
            self.dirty_actions[idx] = true;
        }

        ui.add_space(8.0);
        let current_anim = self.config.actions[idx];
        ui.horizontal_wrapped(|ui| {
            let preview_playable = action_preview_playable(action, current_anim);
            if ui
                .add_enabled(preview_playable, egui::Button::new("Preview in Ring"))
                .on_disabled_hover_text(
                    "Firmware rejects previews for disabled actions or mode OFF (except Sleep, which still fades out).",
                )
                .clicked()
            {
                self.start_action_preview(action, current_anim, action.label());
            }
            if ui
                .add_enabled(
                    self.can_talk_to_device(serial),
                    egui::Button::new("Test on Mouse"),
                )
                .clicked()
            {
                self.flush_dirty(serial);
                self.last_action_sent_label = action.label().to_owned();
                serial.send_command(format_test_action_cmd(action));
            }
            if ui.button("Copy to All Buttons").clicked() {
                for target in [LedAction::BtnLeft, LedAction::BtnRight, LedAction::BtnCombo] {
                    let ti = usize::from(target.as_u8());
                    self.config.actions[ti] = current_anim;
                    self.dirty_actions[ti] = true;
                }
            }
            ui.label(
                RichText::new(format!(
                    "Ring duration: {:.2}s",
                    current_anim.action_preview_duration_s(action, &self.config)
                ))
                .small()
                .weak(),
            );
        });
    }
}

fn edit_rgb_color(ui: &mut egui::Ui, id_salt: &str, color: &mut Rgb, hex_buf: &mut String) -> bool {
    let mut changed = false;

    ui.horizontal(|ui| {
        let mut srgb = [color.r, color.g, color.b];
        if ui.color_edit_button_srgb(&mut srgb).changed() {
            *color = Rgb::new(srgb[0], srgb[1], srgb[2]);
            *hex_buf = color.to_hex_string();
            changed = true;
        }
        ui.label("Hex:");
        let resp = ui.add(
            egui::TextEdit::singleline(hex_buf)
                .id_salt(id_salt)
                .desired_width(86.0)
                .font(egui::TextStyle::Monospace),
        );
        if resp.changed()
            && let Some(parsed) = Rgb::from_hex_str(hex_buf)
        {
            *color = parsed;
            changed = true;
        }
        if resp.lost_focus() {
            *hex_buf = color.to_hex_string();
        }

        // Color swatch preview bar
        let (swatch_rect, _) = ui.allocate_exact_size(Vec2::new(48.0, 20.0), Sense::hover());
        ui.painter().rect_filled(
            swatch_rect,
            4.0,
            Color32::from_rgb(color.r, color.g, color.b),
        );
        ui.painter().rect_stroke(
            swatch_rect,
            4.0,
            Stroke::new(1.0, Color32::from_rgb(120, 125, 138)),
            StrokeKind::Inside,
        );
    });

    ui.horizontal(|ui| {
        ui.colored_label(Color32::from_rgb(240, 100, 100), "R");
        if ui.add(egui::Slider::new(&mut color.r, 0..=255)).changed() {
            *hex_buf = color.to_hex_string();
            changed = true;
        }
    });
    ui.horizontal(|ui| {
        ui.colored_label(Color32::from_rgb(100, 220, 120), "G");
        if ui.add(egui::Slider::new(&mut color.g, 0..=255)).changed() {
            *hex_buf = color.to_hex_string();
            changed = true;
        }
    });
    ui.horizontal(|ui| {
        ui.colored_label(Color32::from_rgb(100, 165, 250), "B");
        if ui.add(egui::Slider::new(&mut color.b, 0..=255)).changed() {
            *hex_buf = color.to_hex_string();
            changed = true;
        }
    });

    changed
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_mouse_core::led::{LedCfgFields, LedPixel};

    fn cfg_fields() -> LedCfgFields {
        let mut cfg = LedConfig::factory_default();
        cfg.mode = LedMode::Solid;
        cfg.step1_ms = 123;
        cfg.color = Rgb::new(10, 20, 30);
        match cad_mouse_core::led::parse_led_line(
            &cfg.format_set_cmd().replace("LED SET ", "LED CFG "),
        ) {
            Some(LedMessage::Cfg(fields)) => fields,
            other => panic!("expected LED CFG, got {other:?}"),
        }
    }

    #[test]
    fn reconnecting_preserves_offline_dirty_edits_and_skips_snapshot_fields() {
        let mut panel = LedPanel::new();
        panel.config.mode = LedMode::Blinking;
        panel.config.step1_ms = 777;
        panel.config.color = Rgb::new(1, 2, 3);
        panel.dirty_cfg = true;
        panel.config.pixels[2].color = Rgb::new(4, 5, 6);
        panel.dirty_pixels[2] = true;
        panel.config.actions[12].step1_ms = 4321;
        panel.dirty_actions[12] = true;

        panel.begin_connection_sync(Instant::now());
        assert!(panel.dirty_cfg);
        assert!(panel.dirty_pixels[2]);
        assert!(panel.dirty_actions[12]);
        assert!(panel.syncing);

        // Incoming snapshot must not overwrite dirty entries.
        panel.handle_led_message(LedMessage::Cfg(cfg_fields()));
        assert_eq!(panel.config.mode, LedMode::Blinking);
        assert_eq!(panel.config.step1_ms, 777);
        assert_eq!(panel.config.color, Rgb::new(1, 2, 3));

        panel.handle_led_message(LedMessage::Pix {
            index: 2,
            pixel: LedPixel {
                enabled: true,
                color: Rgb::new(9, 9, 9),
                brightness: 255,
            },
        });
        assert_eq!(panel.config.pixels[2].color, Rgb::new(4, 5, 6));

        // Clean fields still follow the device snapshot.
        panel.handle_led_message(LedMessage::Pix {
            index: 3,
            pixel: LedPixel {
                enabled: true,
                color: Rgb::new(7, 8, 9),
                brightness: 255,
            },
        });
        assert_eq!(panel.config.pixels[3].color, Rgb::new(7, 8, 9));

        // Act snapshot for a clean action applies, dirty action stays local.
        let anim = ActionAnim::new(
            true,
            LedMode::Pulse,
            LedSubMode::None,
            true,
            0x112233,
            250,
            250,
            1,
        );
        panel.handle_led_message(LedMessage::Act {
            action_id: 12,
            anim,
        });
        assert_eq!(panel.config.actions[12].step1_ms, 4321);
        panel.handle_led_message(LedMessage::Act { action_id: 0, anim });
        assert_eq!(panel.config.actions[0], anim);

        panel.handle_led_message(LedMessage::End);
        assert!(!panel.syncing);
        assert!(panel.synced_with_device);
        assert!(panel.sync_completed);
        assert!(panel.has_pending_changes());
        assert!(panel.status_text.contains("keeping unsent local edits"));
    }

    #[test]
    fn action_preview_playability_matches_firmware_power_rules() {
        let sleep = ActionAnim::new(true, LedMode::Off, LedSubMode::None, true, 0, 2000, 200, 1);
        assert!(action_preview_playable(LedAction::Sleep, sleep));
        let mut other = sleep;
        assert!(!action_preview_playable(LedAction::Boot, other));
        other.enabled = false;
        assert!(!action_preview_playable(LedAction::Sleep, other));
    }
}
