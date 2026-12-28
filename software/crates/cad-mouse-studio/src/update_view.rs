//! Optional firmware update tab (Milestone 6 / Phase 4).
//!
//! The user explicitly scans for a mounted RP2040/RP2350 UF2 bootloader drive,
//! chooses a `.uf2`, inspects its hash/size/family, optionally selects a
//! previous firmware to back up, prepares a plan and ticks an explicit
//! confirmation checkbox before the write starts in a background thread.
//! Nothing is flashed on startup, on connection or automatically; normal HID
//! operation never touches this panel.

use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread;
use std::time::Instant;

use cad_mouse_core::firmware_update::{
    BootloaderDrive, UpdateError, UpdateOutcome, UpdatePlan, default_backup_dir,
    discover_bootloader_drives, execute_update, inspect_uf2, plan_update,
};
use eframe::egui::{self, Color32, RichText};

const COLOR_OK: Color32 = Color32::from_rgb(80, 190, 110);
const COLOR_WARN: Color32 = Color32::from_rgb(235, 170, 70);
const COLOR_ERROR: Color32 = Color32::from_rgb(235, 95, 80);

/// Events sent from a background update thread to the UI.
#[derive(Debug)]
enum UpdateEvent {
    Progress {
        done: u64,
        total: u64,
    },
    Finished(Result<UpdateOutcome, String>),
    ScanFinished(Result<Vec<BootloaderDrive>, String>),
    InspectFinished {
        path: PathBuf,
        result: Result<cad_mouse_core::firmware_update::Uf2Info, String>,
    },
    PlanFinished(Result<UpdatePlan, String>),
}

/// Background operation currently owned by the update worker.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PendingOp {
    Scan,
    Inspect,
    Plan,
}

/// Background copy/scan/inspect/plan worker receiver.
struct UpdateWorker {
    receiver: Receiver<UpdateEvent>,
}

/// UI state for the Firmware Update tab.
pub struct UpdatePanel {
    drives: Vec<BootloaderDrive>,
    selected_drive: usize,
    uf2_path: String,
    previous_path: String,
    backup_dir: String,
    inspected: Option<(PathBuf, cad_mouse_core::firmware_update::Uf2Info)>,
    plan: Option<UpdatePlan>,
    confirm_checked: bool,
    busy: bool,
    progress_done: u64,
    progress_total: u64,
    last_outcome: Option<Result<UpdateOutcome, String>>,
    pending_op: Option<PendingOp>,
    worker: Option<UpdateWorker>,
    log: Vec<String>,
    log_started: Instant,
    status: String,
    error: Option<String>,
}

impl Default for UpdatePanel {
    fn default() -> Self {
        Self::new()
    }
}

impl UpdatePanel {
    /// Creates an idle panel; no drive scan or file write happens on startup.
    pub fn new() -> Self {
        Self {
            drives: Vec::new(),
            selected_drive: 0,
            uf2_path: String::new(),
            previous_path: String::new(),
            backup_dir: default_backup_dir().display().to_string(),
            inspected: None,
            plan: None,
            confirm_checked: false,
            busy: false,
            progress_done: 0,
            progress_total: 0,
            last_outcome: None,
            pending_op: None,
            worker: None,
            log: Vec::new(),
            log_started: Instant::now(),
            status: "No bootloader drive scanned yet. Put the mouse into UF2 bootloader mode (BOOTSEL while connecting/resetting), then scan.".to_owned(),
            error: None,
        }
    }

    fn push_log(&mut self, message: impl Into<String>) {
        let elapsed = self.log_started.elapsed().as_secs_f64();
        self.log
            .push(format!("[{elapsed:6.2}s] {}", message.into()));
    }

    fn invalidate_plan(&mut self) {
        self.plan = None;
        self.confirm_checked = false;
    }

    fn adopt_drives(&mut self, drives: Vec<BootloaderDrive>) {
        self.drives = drives;
        if self.selected_drive >= self.drives.len() {
            self.selected_drive = 0;
        }
        self.invalidate_plan();
    }

    fn operation_pending(&self) -> bool {
        self.busy || self.pending_op.is_some()
    }

    /// Spawns a background scan/inspect/plan thread. Returns `false` when
    /// another operation is active or the thread cannot start.
    fn spawn_operation<F>(&mut self, op: PendingOp, name: &'static str, task: F) -> bool
    where
        F: FnOnce() -> UpdateEvent + Send + 'static,
    {
        if self.operation_pending() {
            return false;
        }
        let (sender, receiver) = mpsc::channel();
        let spawn_result = thread::Builder::new().name(name.to_owned()).spawn(move || {
            let _ = sender.send(task());
        });
        if let Err(error) = spawn_result {
            let message = format!("Failed to start update worker: {error}");
            self.push_log(message.clone());
            self.error = Some(message);
            self.status = "Background operation could not start.".to_owned();
            return false;
        }
        self.worker = Some(UpdateWorker { receiver });
        self.pending_op = Some(op);
        true
    }

    fn scan_drives(&mut self) {
        if self.busy {
            return;
        }
        self.error = None;
        self.status = "Scanning for UF2 bootloader drives...".to_owned();
        self.push_log("Bootloader scan started.");
        let spawned = self.spawn_operation(PendingOp::Scan, "cadm-uf2-scan", || {
            UpdateEvent::ScanFinished(Ok(discover_bootloader_drives()))
        });
        if !spawned && self.error.is_none() {
            self.status = "Another update operation is already in progress.".to_owned();
        }
    }

    fn inspect_choice(&mut self) {
        if self.busy {
            return;
        }
        let text = self.uf2_path.trim();
        if text.is_empty() {
            self.error = Some("Enter the path of a .uf2 firmware file first.".to_owned());
            self.inspected = None;
            self.invalidate_plan();
            return;
        }
        let path = PathBuf::from(text);
        self.invalidate_plan();
        self.inspected = None;
        self.error = None;
        self.status = format!("Inspecting {}...", path.display());
        let thread_path = path.clone();
        let spawned = self.spawn_operation(PendingOp::Inspect, "cadm-uf2-inspect", move || {
            let result = inspect_uf2(&thread_path).map_err(|error| error.to_string());
            UpdateEvent::InspectFinished {
                path: thread_path,
                result,
            }
        });
        if !spawned && self.error.is_none() {
            self.status = "Another update operation is already in progress.".to_owned();
        }
    }

    fn prepare_plan(&mut self) {
        if self.operation_pending() {
            return;
        }
        let Some(drive) = self.drives.get(self.selected_drive).cloned() else {
            self.error = Some("Scan for and select a bootloader drive first.".to_owned());
            self.invalidate_plan();
            return;
        };
        let uf2_text = self.uf2_path.trim();
        if uf2_text.is_empty() {
            self.error = Some("Enter the path of a .uf2 firmware file first.".to_owned());
            self.invalidate_plan();
            return;
        }
        let uf2_path = PathBuf::from(uf2_text);
        let backup_text = self.backup_dir.trim();
        let backup_dir = if backup_text.is_empty() {
            default_backup_dir()
        } else {
            PathBuf::from(backup_text)
        };
        let previous_text = self.previous_path.trim();
        let previous = if previous_text.is_empty() {
            None
        } else {
            Some(PathBuf::from(previous_text))
        };

        self.invalidate_plan();
        self.error = None;
        self.status = "Preparing update plan...".to_owned();
        self.push_log(format!(
            "Preparing update plan: {} -> {}",
            uf2_path.display(),
            drive.path.display()
        ));
        let spawned = self.spawn_operation(PendingOp::Plan, "cadm-uf2-plan", move || {
            let result = plan_update(&uf2_path, &drive, &backup_dir, previous.as_deref())
                .map_err(|error| error.to_string());
            UpdateEvent::PlanFinished(result)
        });
        if !spawned && self.error.is_none() {
            self.status = "Another update operation is already in progress.".to_owned();
        }
    }

    /// Starts the confirmed background write. Returns `false` (and leaves the
    /// drive untouched) when there is no plan, confirmation is missing, an
    /// update is already running, or the worker thread cannot start.
    fn start_update(&mut self) -> bool {
        if self.operation_pending() {
            self.error = Some("An update operation is already in progress.".to_owned());
            return false;
        }
        let Some(plan) = self.plan.clone() else {
            self.error = Some("Prepare an update plan first.".to_owned());
            return false;
        };
        if !self.confirm_checked {
            self.error = Some("Tick the confirmation checkbox before writing.".to_owned());
            return false;
        }

        let (sender, receiver) = mpsc::channel();
        let thread_plan = plan.clone();
        let spawn_result = thread::Builder::new()
            .name("cadm-uf2-update".to_owned())
            .spawn(move || {
                let mut last_done = 0u64;
                let mut last_total = 0u64;
                let result = execute_update(&thread_plan, true, &mut |done, total| {
                    if done != last_done || total != last_total {
                        last_done = done;
                        last_total = total;
                        let _ = sender.send(UpdateEvent::Progress { done, total });
                    }
                })
                .map_err(|error: UpdateError| error.to_string());
                let _ = sender.send(UpdateEvent::Finished(result));
            });
        if let Err(error) = spawn_result {
            self.error = Some(format!("Failed to start update worker: {error}"));
            self.push_log(format!("Update worker failed to start: {error}"));
            return false;
        }

        self.busy = true;
        self.worker = Some(UpdateWorker { receiver });
        self.progress_done = 0;
        self.progress_total = plan.uf2.size;
        self.last_outcome = None;
        self.error = None;
        self.status = format!(
            "Writing {} to {}...",
            plan.uf2_path.display(),
            plan.destination.display()
        );
        self.push_log(format!(
            "Confirmed write started: {} -> {}",
            plan.uf2_path.display(),
            plan.destination.display()
        ));
        true
    }

    /// Drains worker events and detects a worker that exited without reporting
    /// a terminal event. Safe to call every frame.
    pub fn tick(&mut self) {
        let mut events = Vec::new();
        let mut disconnected = false;
        if let Some(worker) = &self.worker {
            loop {
                match worker.receiver.try_recv() {
                    Ok(event) => events.push(event),
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => {
                        disconnected = true;
                        break;
                    }
                }
            }
        }
        let mut terminal_event = false;
        for event in events {
            match event {
                UpdateEvent::Progress { done, total } => {
                    self.progress_done = done;
                    self.progress_total = total;
                }
                UpdateEvent::Finished(result) => {
                    terminal_event = true;
                    self.handle_finished(result);
                }
                UpdateEvent::ScanFinished(result) => {
                    terminal_event = true;
                    self.pending_op = None;
                    match result {
                        Ok(drives) => self.handle_scan_finished(drives),
                        Err(message) => {
                            self.push_log(format!("Bootloader scan failed: {message}"));
                            self.error = Some(message);
                            self.status = "Bootloader scan failed; see the error above.".to_owned();
                        }
                    }
                }
                UpdateEvent::InspectFinished { path, result } => {
                    terminal_event = true;
                    self.pending_op = None;
                    match result {
                        Ok(info) => {
                            self.push_log(format!(
                                "Inspected {}: {} byte(s), {} block(s), SHA-256 {}, CRC32 {:08X}",
                                path.display(),
                                info.size,
                                info.blocks,
                                info.sha256,
                                info.crc32
                            ));
                            self.status =
                                "UF2 image validated. Review the metadata and prepare the update plan."
                                    .to_owned();
                            self.error = None;
                            self.inspected = Some((path, info));
                            self.invalidate_plan();
                        }
                        Err(message) => {
                            self.push_log(format!("UF2 inspection failed: {message}"));
                            self.error = Some(message);
                            self.inspected = None;
                            self.invalidate_plan();
                        }
                    }
                }
                UpdateEvent::PlanFinished(result) => {
                    terminal_event = true;
                    self.pending_op = None;
                    match result {
                        Ok(plan) => {
                            self.push_log(format!(
                                "Planned update: {} (SHA-256 {}) -> {}",
                                plan.uf2_path.display(),
                                plan.uf2.sha256,
                                plan.destination.display()
                            ));
                            if let Some(hint) = plan.backup_hint() {
                                self.push_log(format!(
                                    "Previous firmware backup will be written to {}",
                                    hint.display()
                                ));
                            }
                            self.inspected = Some((plan.uf2_path.clone(), plan.uf2.clone()));
                            self.status = "Update plan ready. Review it and tick the confirmation checkbox before writing.".to_owned();
                            self.error = None;
                            self.last_outcome = None;
                            self.confirm_checked = false;
                            self.plan = Some(plan);
                        }
                        Err(message) => {
                            self.push_log(format!("Could not prepare update plan: {message}"));
                            self.error = Some(message);
                            self.invalidate_plan();
                        }
                    }
                }
            }
        }
        if terminal_event {
            self.worker = None;
        } else if disconnected && self.worker.is_some() {
            // The thread exited or panicked without sending a terminal event.
            // Do not leave the UI stuck in a busy state forever.
            self.worker = None;
            let message =
                "Update worker stopped unexpectedly before reporting a result.".to_owned();
            if self.busy {
                self.push_log(message.clone());
                self.handle_finished(Err(message));
            } else if self.pending_op.take().is_some() {
                self.push_log(format!("Background operation failed: {message}"));
                self.error = Some(message);
                self.status = "Background operation failed; see the error above.".to_owned();
            }
        }
    }

    fn handle_scan_finished(&mut self, drives: Vec<BootloaderDrive>) {
        let count = drives.len();
        if count == 0 {
            self.push_log("Bootloader scan: no UF2 drive with INFO_UF2.TXT found.");
            self.status = "No bootloader drive found. Hold BOOTSEL while connecting or resetting the mouse, then scan again.".to_owned();
        } else {
            for drive in &drives {
                self.push_log(format!(
                    "Bootloader scan: found {} ({})",
                    drive.path.display(),
                    drive.chip.map_or("chip unknown", |chip| chip.label())
                ));
            }
            self.status = format!("Found {count} UF2 bootloader drive(s).");
        }
        self.error = None;
        self.adopt_drives(drives);
    }

    fn handle_finished(&mut self, result: Result<UpdateOutcome, String>) {
        self.busy = false;
        self.confirm_checked = false;
        match &result {
            Ok(outcome) => {
                self.progress_done = outcome.bytes_written;
                let readback = match outcome.readback_verified {
                    Some(true) => "Read-back verification matched the source UF2.",
                    Some(false) => {
                        "The bootloader drive disappeared after the write (expected reboot); read-back verification was not possible."
                    }
                    None => "Read-back verification was not possible.",
                };
                self.push_log(format!(
                    "Wrote {} byte(s) to {}; SHA-256 {}. {readback}",
                    outcome.bytes_written,
                    outcome.destination.display(),
                    outcome.sha256
                ));
                if let Some(backup) = &outcome.backup_path {
                    self.push_log(format!(
                        "Previous firmware backed up to {}",
                        backup.display()
                    ));
                }
                self.status = format!(
                    "Update copy finished: {} byte(s) written to {}. The mouse should reboot into the new firmware.",
                    outcome.bytes_written,
                    outcome.destination.display()
                );
                self.error = None;
                self.plan = None;
            }
            Err(message) => {
                self.push_log(format!("Update failed: {message}"));
                self.error = Some(message.clone());
                self.status = "Update was not completed; see the log and error above.".to_owned();
            }
        }
        self.last_outcome = Some(result);
    }

    /// Whether any background operation is still pending (used by tests).
    #[cfg(test)]
    fn is_working(&self) -> bool {
        self.operation_pending() || self.worker.is_some()
    }

    /// Whether the tab needs frequent repaints (active copy or background I/O).
    pub fn wants_repaint(&self) -> bool {
        self.operation_pending() || self.worker.is_some()
    }

    fn render_drive_section(&mut self, ui: &mut egui::Ui) {
        ui.heading("1. Bootloader drive");
        ui.label(
            "Put the mouse into UF2 bootloader mode (hold BOOTSEL while connecting/resetting) so a removable drive exposing INFO_UF2.TXT appears, then scan. Scanning only reads drive contents.",
        );
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(
                    !self.operation_pending(),
                    egui::Button::new("Scan for bootloader drives"),
                )
                .clicked()
            {
                self.scan_drives();
            }
            if self.drives.is_empty() {
                ui.label("No UF2 bootloader drive found yet.");
            } else {
                let current = self
                    .drives
                    .get(self.selected_drive)
                    .map(|drive| {
                        format!(
                            "{} ({})",
                            drive.path.display(),
                            drive.chip.map_or("chip unknown", |chip| chip.label())
                        )
                    })
                    .unwrap_or_else(|| "Select a drive".to_owned());
                let previous_selection = self.selected_drive;
                egui::ComboBox::from_id_salt("update_bootloader_drive")
                    .width(360.0)
                    .selected_text(current)
                    .show_ui(ui, |ui| {
                        for (index, drive) in self.drives.iter().enumerate() {
                            let label = format!(
                                "{} ({})",
                                drive.path.display(),
                                drive.chip.map_or("chip unknown", |chip| chip.label())
                            );
                            ui.selectable_value(&mut self.selected_drive, index, label);
                        }
                    });
                if self.selected_drive != previous_selection {
                    self.invalidate_plan();
                    self.error = None;
                    self.status =
                        "Bootloader drive selection changed; prepare the plan again.".to_owned();
                }
            }
        });
        if let Some(drive) = self.drives.get(self.selected_drive) {
            ui.monospace(format!("Drive root: {}", drive.path.display()));
            if let Some(first_line) = drive.info.lines().next() {
                ui.monospace(format!("INFO_UF2.TXT: {first_line}"));
            }
        }
    }

    fn render_image_section(&mut self, ui: &mut egui::Ui) {
        ui.heading("2. Firmware image (.uf2)");
        let pending = self.operation_pending();
        ui.horizontal(|ui| {
            ui.label("UF2 file:");
            let response = ui.add_enabled(
                !pending,
                egui::TextEdit::singleline(&mut self.uf2_path)
                    .desired_width(460.0)
                    .hint_text("firmware/cad-mouse-mk2-rp2040-tli493d-a1b6.uf2"),
            );
            if response.changed() {
                self.inspected = None;
                self.invalidate_plan();
                self.error = None;
            }
            if ui
                .add_enabled(!pending, egui::Button::new("Inspect UF2"))
                .clicked()
            {
                self.inspect_choice();
            }
        });
        ui.label(
            "Only structurally valid UF2 files with RP2040 or RP2350 family IDs are accepted; the file is checked again right before writing.",
        );

        if let Some((path, info)) = &self.inspected {
            ui.add_space(2.0);
            egui::Grid::new("update_uf2_metadata")
                .num_columns(2)
                .striped(true)
                .spacing([16.0, 3.0])
                .show(ui, |ui| {
                    ui.strong("File");
                    ui.monospace(path.display().to_string());
                    ui.end_row();
                    ui.strong("Size");
                    ui.monospace(format!("{} byte(s)", info.size));
                    ui.end_row();
                    ui.strong("Blocks");
                    ui.monospace(format!("{} x 512 bytes", info.blocks));
                    ui.end_row();
                    ui.strong("Family");
                    ui.monospace(
                        info.family
                            .map_or("not set in UF2 blocks", |family| family.label()),
                    );
                    ui.end_row();
                    ui.strong("Target range");
                    ui.monospace(format!(
                        "0x{:08X}..0x{:08X}",
                        info.target_start, info.target_end
                    ));
                    ui.end_row();
                    ui.strong("CRC-32");
                    ui.monospace(format!("{:08X}", info.crc32));
                    ui.end_row();
                    ui.strong("SHA-256");
                    ui.monospace(&info.sha256);
                    ui.end_row();
                });
        }
    }

    fn render_backup_section(&mut self, ui: &mut egui::Ui) {
        ui.heading("3. Backup previous firmware (optional)");
        ui.label(
            "Select the previously flashed .uf2 to keep a copy on the PC before writing. Existing backups are never overwritten. Leave empty if there is no previous firmware to back up.",
        );
        let pending = self.operation_pending();
        ui.horizontal(|ui| {
            ui.label("Previous firmware (optional):");
            let response = ui.add_enabled(
                !pending,
                egui::TextEdit::singleline(&mut self.previous_path)
                    .desired_width(420.0)
                    .hint_text("firmware_backups/previous.uf2"),
            );
            if response.changed() {
                self.invalidate_plan();
                self.error = None;
            }
        });
        ui.horizontal(|ui| {
            ui.label("Backup folder:");
            let response = ui.add_enabled(
                !pending,
                egui::TextEdit::singleline(&mut self.backup_dir)
                    .desired_width(300.0)
                    .hint_text("firmware_backups"),
            );
            if response.changed() {
                self.invalidate_plan();
                self.error = None;
            }
        });
    }

    fn render_plan_section(&mut self, ui: &mut egui::Ui) {
        ui.heading("4. Plan, confirmation and write");
        let pending = self.operation_pending();
        ui.horizontal_wrapped(|ui| {
            let can_prepare = !pending && !self.drives.is_empty();
            if ui
                .add_enabled(can_prepare, egui::Button::new("Prepare update plan"))
                .clicked()
            {
                self.prepare_plan();
            }
            if ui
                .add_enabled(
                    !pending && self.plan.is_some(),
                    egui::Button::new("Clear plan"),
                )
                .clicked()
            {
                self.invalidate_plan();
                self.status = "Update plan cleared; nothing was written.".to_owned();
                self.error = None;
            }
        });
        if self.drives.is_empty() {
            ui.label("Scan for a bootloader drive and choose a .uf2 before preparing a plan.");
        }

        if let Some(plan) = &self.plan {
            egui::Grid::new("update_plan_details")
                .num_columns(2)
                .striped(true)
                .spacing([16.0, 3.0])
                .show(ui, |ui| {
                    ui.strong("Source");
                    ui.monospace(plan.uf2_path.display().to_string());
                    ui.end_row();
                    ui.strong("Destination");
                    ui.monospace(plan.destination.display().to_string());
                    ui.end_row();
                    ui.strong("SHA-256");
                    ui.monospace(&plan.uf2.sha256);
                    ui.end_row();
                    ui.strong("Previous firmware backup");
                    match plan.backup_hint() {
                        Some(hint) => ui.monospace(hint.display().to_string()),
                        None => ui.label("none selected (no backup will be made)"),
                    };
                    ui.end_row();
                });

            ui.add_space(4.0);
            ui.add_enabled_ui(!pending, |ui| {
                ui.checkbox(
                    &mut self.confirm_checked,
                    RichText::new(format!(
                        "I confirm writing {} to the bootloader drive {} (the mouse will reboot and run the new firmware).",
                        plan.uf2_path.display(),
                        plan.drive.path.display()
                    ))
                    .strong(),
                );
            });
            if ui
                .add_enabled(
                    !pending && self.confirm_checked,
                    egui::Button::new("Write UF2 to bootloader"),
                )
                .clicked()
            {
                self.start_update();
            }
            ui.colored_label(
                COLOR_WARN,
                "No automatic flashing: the copy starts only after this button is clicked with the checkbox ticked.",
            );
        } else if !pending {
            ui.label("No update plan yet. Inspect the UF2, choose the drive and press \"Prepare update plan\".");
        }
    }

    fn render_progress_and_log(&mut self, ui: &mut egui::Ui) {
        ui.separator();
        ui.heading("Progress and log");
        if self.progress_total > 0 {
            let fraction = (self.progress_done as f32 / self.progress_total as f32).clamp(0.0, 1.0);
            ui.add(egui::ProgressBar::new(fraction).text(format!(
                "{} / {} byte(s) ({:.1}%)",
                self.progress_done,
                self.progress_total,
                fraction * 100.0
            )));
        }
        if self.busy {
            ui.colored_label(COLOR_WARN, "Writing to the bootloader drive...");
        }
        if let Some(Ok(outcome)) = &self.last_outcome {
            ui.colored_label(
                COLOR_OK,
                format!(
                    "Last update: {} byte(s) written to {}.",
                    outcome.bytes_written,
                    outcome.destination.display()
                ),
            );
        }
        if let Some(Err(message)) = &self.last_outcome {
            ui.colored_label(COLOR_ERROR, format!("Last update error: {message}"));
        }

        let max_height = 170.0;
        egui::ScrollArea::vertical()
            .id_salt("update_log_scroll")
            .max_height(max_height)
            .stick_to_bottom(true)
            .auto_shrink([false, false])
            .show(ui, |ui| {
                if self.log.is_empty() {
                    ui.label("No log entries yet.");
                } else {
                    for line in &self.log {
                        ui.monospace(line);
                    }
                }
            });
    }

    /// Renders the Firmware Update tab.
    pub fn ui(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical()
            .id_salt("update_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.heading("Optional firmware update (UF2)");
                ui.colored_label(
                    COLOR_WARN,
                    RichText::new(
                        "This tab only copies a UF2 you choose to a mounted RP2040/RP2350 bootloader drive after explicit confirmation. It never flashes automatically on startup or connect and does not touch the serial/CADM protocols.",
                    )
                    .strong(),
                );
                ui.label(
                    "Normal HID operation is unaffected when this tab is unused. If the write fails, the partial destination file is removed and the error is logged; a backed-up previous UF2 can be copied back the same way.",
                );
                ui.separator();

                self.render_drive_section(ui);
                ui.separator();
                self.render_image_section(ui);
                ui.separator();
                self.render_backup_section(ui);
                ui.separator();
                self.render_plan_section(ui);

                if let Some(error) = &self.error {
                    ui.colored_label(COLOR_ERROR, format!("Error: {error}"));
                }
                ui.label(&self.status);

                self.render_progress_and_log(ui);
            });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_mouse_core::firmware_update::{
        BootloaderChip, UF2_BLOCK_SIZE, discover_drives_in, sha256_hex,
    };
    use std::fs;
    use std::path::Path;
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::time::{Duration, Instant};

    static TEMP_COUNTER: AtomicU64 = AtomicU64::new(0);

    fn temp_dir(label: &str) -> PathBuf {
        let counter = TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "cad-mouse-update-view-{label}-{}-{counter}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        dir
    }

    fn make_uf2(blocks: usize) -> Vec<u8> {
        let mut bytes = Vec::with_capacity(blocks * UF2_BLOCK_SIZE);
        for index in 0..blocks {
            let mut block = [0u8; UF2_BLOCK_SIZE];
            block[0..4].copy_from_slice(&0x0A32_4655u32.to_le_bytes());
            block[4..8].copy_from_slice(&0x9E5D_5157u32.to_le_bytes());
            block[8..12].copy_from_slice(&0x0000_2000u32.to_le_bytes());
            block[12..16].copy_from_slice(&(0x1000_0000u32 + index as u32 * 256).to_le_bytes());
            block[16..20].copy_from_slice(&256u32.to_le_bytes());
            block[20..24].copy_from_slice(&(index as u32).to_le_bytes());
            block[24..28].copy_from_slice(&(blocks as u32).to_le_bytes());
            block[28..32].copy_from_slice(&0xE48B_FF56u32.to_le_bytes());
            for (offset, byte) in block[32..288].iter_mut().enumerate() {
                *byte = ((index * 17 + offset) & 0xFF) as u8;
            }
            block[508..512].copy_from_slice(&0x0AB1_6F30u32.to_le_bytes());
            bytes.extend_from_slice(&block);
        }
        bytes
    }

    fn bootloader_drive(dir: &Path) -> (BootloaderDrive, PathBuf) {
        let root = dir.join("RPI-RP2");
        fs::create_dir_all(&root).expect("create drive dir");
        fs::write(
            root.join("INFO_UF2.TXT"),
            "UF2 Bootloader v1.0\nModel: Raspberry Pi RP2040\n",
        )
        .expect("write info");
        let drive = BootloaderDrive {
            path: root.clone(),
            info: "UF2 Bootloader v1.0".to_owned(),
            chip: Some(BootloaderChip::Rp2040),
        };
        (drive, root)
    }

    fn wait_until_idle(panel: &mut UpdatePanel, timeout: Duration) {
        let deadline = Instant::now() + timeout;
        while panel.is_working() && Instant::now() < deadline {
            panel.tick();
            thread::sleep(Duration::from_millis(5));
        }
        panel.tick();
        assert!(!panel.is_working(), "update worker did not finish in time");
    }

    #[test]
    fn startup_is_idle_with_no_scan_and_no_plan() {
        let panel = UpdatePanel::new();
        assert!(panel.drives.is_empty());
        assert!(panel.plan.is_none());
        assert!(!panel.confirm_checked);
        assert!(!panel.busy);
        assert!(!panel.wants_repaint());
        assert!(panel.log.is_empty());
        // Default backup directory is a plain relative folder.
        assert_eq!(panel.backup_dir, "firmware_backups");
    }

    #[test]
    fn scan_finds_bootloader_drive_and_inspect_reports_metadata() {
        let dir = temp_dir("scan");
        let (drive, root) = bootloader_drive(&dir);
        let mut panel = UpdatePanel::new();
        panel.adopt_drives(discover_drives_in(vec![root.clone()]));
        assert_eq!(panel.drives.len(), 1);
        assert_eq!(panel.drives[0].path, drive.path);

        let uf2 = dir.join("test.uf2");
        let bytes = make_uf2(2);
        fs::write(&uf2, &bytes).expect("write uf2");
        panel.uf2_path = uf2.display().to_string();
        panel.inspect_choice();
        assert!(
            panel.is_working(),
            "UF2 inspection must run in the background"
        );
        wait_until_idle(&mut panel, Duration::from_secs(5));
        let (path, info) = panel.inspected.as_ref().expect("inspected");
        assert_eq!(path, &uf2);
        assert_eq!(info.sha256, sha256_hex(&bytes));
        assert_eq!(info.blocks, 2);
        assert!(panel.error.is_none(), "{:?}", panel.error);
        assert!(panel.log.iter().any(|line| line.contains("SHA-256")));

        // Bad input is rejected without a plan.
        panel.uf2_path = dir.join("missing.uf2").display().to_string();
        panel.inspect_choice();
        wait_until_idle(&mut panel, Duration::from_secs(5));
        assert!(panel.inspected.is_none());
        assert!(panel.error.is_some());
        assert!(panel.plan.is_none());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn plan_requires_drive_and_does_not_overwrite_existing_destination() {
        let dir = temp_dir("plan");
        let (drive, root) = bootloader_drive(&dir);
        let uf2 = dir.join("new.uf2");
        fs::write(&uf2, make_uf2(1)).expect("write uf2");
        let mut panel = UpdatePanel::new();
        panel.uf2_path = uf2.display().to_string();
        panel.backup_dir = dir.join("backups").display().to_string();

        // No drive selected yet.
        panel.prepare_plan();
        assert!(panel.plan.is_none());
        assert!(
            panel
                .error
                .as_deref()
                .is_some_and(|error| error.contains("drive"))
        );

        panel.adopt_drives(discover_drives_in(vec![root.clone()]));
        panel.prepare_plan();
        assert!(panel.is_working(), "planning must run in the background");
        wait_until_idle(&mut panel, Duration::from_secs(5));
        let plan = panel.plan.as_ref().expect("plan");
        assert_eq!(plan.drive.path, drive.path);
        assert_eq!(plan.destination, root.join("new.uf2"));
        assert!(plan.previous_firmware.is_none());
        assert!(!panel.confirm_checked);

        // Existing destination is refused.
        fs::write(root.join("new.uf2"), b"existing").expect("write existing");
        panel.prepare_plan();
        wait_until_idle(&mut panel, Duration::from_secs(5));
        assert!(panel.plan.is_none());
        assert!(
            panel
                .error
                .as_deref()
                .is_some_and(|error| error.contains("already exists"))
        );
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn write_without_confirmation_is_refused_and_leaves_drive_untouched() {
        let dir = temp_dir("noconfirm");
        let (_drive, root) = bootloader_drive(&dir);
        let uf2 = dir.join("new.uf2");
        fs::write(&uf2, make_uf2(1)).expect("write uf2");
        let mut panel = UpdatePanel::new();
        panel.uf2_path = uf2.display().to_string();
        panel.backup_dir = dir.join("backups").display().to_string();
        panel.adopt_drives(discover_drives_in(vec![root.clone()]));
        panel.prepare_plan();
        wait_until_idle(&mut panel, Duration::from_secs(5));
        assert!(panel.plan.is_some());

        assert!(!panel.start_update());
        assert!(!panel.busy);
        assert!(!root.join("new.uf2").exists());
        assert!(
            panel
                .error
                .as_deref()
                .is_some_and(|error| error.contains("confirmation"))
        );
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn confirmed_update_runs_in_worker_with_backup_progress_and_log() {
        let dir = temp_dir("confirmed");
        let (_drive, root) = bootloader_drive(&dir);
        let bytes = make_uf2(40);
        let uf2 = dir.join("new.uf2");
        fs::write(&uf2, &bytes).expect("write uf2");
        let previous = dir.join("previous.uf2");
        fs::write(&previous, b"previous firmware bytes").expect("write previous");
        let backup_dir = dir.join("backups");

        let mut panel = UpdatePanel::new();
        panel.uf2_path = uf2.display().to_string();
        panel.previous_path = previous.display().to_string();
        panel.backup_dir = backup_dir.display().to_string();
        panel.adopt_drives(discover_drives_in(vec![root.clone()]));
        panel.prepare_plan();
        wait_until_idle(&mut panel, Duration::from_secs(5));
        assert!(panel.plan.is_some());
        assert_eq!(
            panel.plan.as_ref().and_then(UpdatePlan::backup_hint),
            Some(backup_dir.join("previous.uf2"))
        );

        panel.confirm_checked = true;
        assert!(panel.start_update());
        assert!(panel.busy);
        wait_until_idle(&mut panel, Duration::from_secs(10));

        let outcome = panel
            .last_outcome
            .as_ref()
            .expect("outcome")
            .as_ref()
            .expect("successful update");
        assert_eq!(outcome.bytes_written, bytes.len() as u64);
        assert_eq!(fs::read(root.join("new.uf2")).expect("read dest"), bytes);
        assert_eq!(
            fs::read(backup_dir.join("previous.uf2")).expect("read backup"),
            b"previous firmware bytes"
        );
        assert_eq!(panel.progress_done, bytes.len() as u64);
        assert_eq!(panel.progress_total, bytes.len() as u64);
        assert!(
            panel.plan.is_none(),
            "plan is cleared after a successful write"
        );
        assert!(
            !panel.confirm_checked,
            "confirmation must be ticked again for another write"
        );
        assert!(panel.error.is_none(), "{:?}", panel.error);
        assert!(
            panel
                .log
                .iter()
                .any(|line| line.contains("Confirmed write started"))
        );
        assert!(
            panel
                .log
                .iter()
                .any(|line| line.contains("Previous firmware backed up"))
        );
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn failed_worker_copy_reports_error_and_keeps_drive_clean() {
        let dir = temp_dir("fail");
        let (_drive, root) = bootloader_drive(&dir);
        let uf2 = dir.join("new.uf2");
        fs::write(&uf2, make_uf2(1)).expect("write uf2");
        let previous = dir.join("previous.uf2");
        fs::write(&previous, b"old").expect("write previous");

        let mut panel = UpdatePanel::new();
        panel.uf2_path = uf2.display().to_string();
        panel.previous_path = previous.display().to_string();
        panel.backup_dir = dir.join("backups").display().to_string();
        panel.adopt_drives(discover_drives_in(vec![root.clone()]));
        panel.prepare_plan();
        wait_until_idle(&mut panel, Duration::from_secs(5));
        assert!(panel.plan.is_some());

        // Remove the previous firmware after planning so the backup step fails.
        fs::remove_file(&previous).expect("remove previous");
        panel.confirm_checked = true;
        assert!(panel.start_update());
        wait_until_idle(&mut panel, Duration::from_secs(10));

        assert!(
            panel
                .last_outcome
                .as_ref()
                .is_some_and(|result| result.is_err())
        );
        assert!(panel.error.is_some());
        assert!(
            !root.join("new.uf2").exists(),
            "no partial destination left behind"
        );
        assert!(panel.log.iter().any(|line| line.contains("Update failed")));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn scan_runs_in_background_and_unlocks_ui() {
        let mut panel = UpdatePanel::new();
        panel.scan_drives();
        assert!(panel.is_working());
        wait_until_idle(&mut panel, Duration::from_secs(10));
        assert!(panel.error.is_none(), "{:?}", panel.error);
        assert!(!panel.wants_repaint());
    }

    #[test]
    fn worker_disconnect_clears_busy_write_and_reports_error() {
        let mut panel = UpdatePanel::new();
        let (sender, receiver) = mpsc::channel();
        drop(sender);
        panel.worker = Some(UpdateWorker { receiver });
        panel.busy = true;
        panel.tick();
        assert!(!panel.busy);
        assert!(panel.worker.is_none());
        assert!(!panel.wants_repaint());
        assert!(matches!(
            panel.last_outcome,
            Some(Err(ref message)) if message.contains("stopped unexpectedly")
        ));
        assert!(
            panel
                .log
                .iter()
                .any(|line| line.contains("stopped unexpectedly"))
        );
    }

    #[test]
    fn worker_disconnect_during_scan_reports_error_and_unlocks_ui() {
        let mut panel = UpdatePanel::new();
        let (sender, receiver) = mpsc::channel();
        drop(sender);
        panel.worker = Some(UpdateWorker { receiver });
        panel.pending_op = Some(PendingOp::Scan);
        panel.tick();
        assert!(panel.pending_op.is_none());
        assert!(panel.worker.is_none());
        assert!(!panel.wants_repaint());
        assert!(
            panel
                .error
                .as_deref()
                .is_some_and(|error| error.contains("stopped unexpectedly"))
        );
    }

    #[test]
    fn path_helpers_detect_bootloader_root() {
        let dir = temp_dir("helper");
        let (_drive, root) = bootloader_drive(&dir);
        assert!(cad_mouse_core::firmware_update::inspect_bootloader_dir(&root).is_some());
        assert!(cad_mouse_core::firmware_update::inspect_bootloader_dir(&dir).is_none());
        let _ = fs::remove_dir_all(&dir);
    }
}
