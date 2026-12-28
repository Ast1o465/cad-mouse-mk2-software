//! Host-only profiles tab: PC-side axis remapping and per-application profiles.
//!
//! Everything here is local to the PC. Profiles change how the studio maps live
//! HID axes for the HID monitor, the 3D pose trail and the LED live preview;
//! nothing is written to the mouse and no firmware feature is required.

use std::path::PathBuf;
use std::time::{Duration, Instant};

use cad_mouse_core::hid::AXIS_NAMES;
use cad_mouse_core::profiles::{
    AXIS_COUNT, AxisRemap, MAX_PROFILE_NAME_LEN, MAX_PROFILES, Profile, ProfileStore,
    default_profiles_path, load_profiles_or_default, save_profiles,
};
use eframe::egui::{self, Color32};

const COLOR_OK: Color32 = Color32::from_rgb(80, 190, 110);
const COLOR_WARN: Color32 = Color32::from_rgb(235, 170, 70);
const COLOR_ERROR: Color32 = Color32::from_rgb(235, 95, 80);

const POLL_INTERVAL: Duration = Duration::from_millis(400);

/// UI state for the Profiles tab.
pub struct ProfilesPanel {
    path: PathBuf,
    store: ProfileStore,
    selected: usize,
    applications_edit: String,
    dirty: bool,
    error: Option<String>,
    status: String,
    detected_application: Option<String>,
    own_process: Option<String>,
    last_poll: Option<Instant>,
}

impl ProfilesPanel {
    /// Creates the panel using the default per-user profiles file.
    pub fn new() -> Self {
        Self::with_path(default_profiles_path())
    }

    /// Creates the panel backed by an explicit profiles file (used by tests).
    pub fn with_path(path: PathBuf) -> Self {
        let own_process = std::env::current_exe().ok().and_then(|exe| {
            exe.file_name()
                .map(|name| name.to_string_lossy().to_ascii_lowercase())
        });
        let mut panel = Self {
            path,
            store: ProfileStore::default(),
            selected: 0,
            applications_edit: String::new(),
            dirty: false,
            error: None,
            status: String::new(),
            detected_application: None,
            own_process,
            last_poll: None,
        };
        panel.load_on_startup();
        panel
    }

    fn load_on_startup(&mut self) {
        if !self.path.exists() {
            self.store = ProfileStore::default();
            self.dirty = false;
            self.error = None;
            self.status =
                "No profiles file yet; saving will create it. Without profiles the identity mapping applies."
                    .to_owned();
        } else {
            match load_profiles_or_default(&self.path) {
                Ok(store) => {
                    self.store = store;
                    self.dirty = false;
                    self.error = None;
                    self.status = format!("Loaded profiles from {}", self.path.display());
                }
                Err(error) => {
                    self.store = ProfileStore::default();
                    self.dirty = false;
                    self.status =
                        "Profiles file could not be loaded; using an empty in-memory store."
                            .to_owned();
                    self.error = Some(error.to_string());
                }
            }
        }
        self.clamp_selected();
        self.sync_applications_edit();
    }

    /// Polls the foreground application (at most every 400 ms) and refreshes
    /// the effective profile. Safe to call every frame.
    pub fn tick(&mut self, now: Instant) {
        let due = self
            .last_poll
            .is_none_or(|last| now.saturating_duration_since(last) >= POLL_INTERVAL);
        if !due {
            return;
        }
        self.last_poll = Some(now);
        let application = foreground_application();
        self.observe_foreground(application);
    }

    fn observe_foreground(&mut self, application: Option<String>) {
        // No foreground window (locked desktop, query failure, or a platform
        // without detection) must not leave a stale application matched forever.
        let Some(application) = application else {
            self.detected_application = None;
            return;
        };
        let lower = application.to_ascii_lowercase();
        if self.own_process.as_deref() == Some(lower.as_str()) {
            // The Studio's own window is not a meaningful target application;
            // keep showing the last external foreground application.
            return;
        }
        if self.detected_application.as_deref() != Some(application.as_str()) {
            self.detected_application = Some(application);
        }
    }

    /// Mapping currently applied to live HID axes.
    pub fn current_remap(&self) -> AxisRemap {
        self.store
            .resolve(self.detected_application.as_deref())
            .map(|(profile, _)| profile.remap)
            .unwrap_or_default()
    }

    fn clamp_selected(&mut self) {
        if self.store.profiles.is_empty() {
            self.selected = 0;
        } else {
            self.selected = self.selected.min(self.store.profiles.len() - 1);
        }
    }

    fn sync_applications_edit(&mut self) {
        self.applications_edit = self
            .store
            .profiles
            .get(self.selected)
            .map(|profile| profile.applications.join("\n"))
            .unwrap_or_default();
    }

    fn new_profile(&mut self) {
        if self.store.profiles.len() >= MAX_PROFILES {
            self.error = Some(format!(
                "Cannot add more than {MAX_PROFILES} profiles; delete one first."
            ));
            return;
        }
        let name = self.store.unique_name("Profile");
        self.store.profiles.push(Profile::new(name));
        self.selected = self.store.profiles.len() - 1;
        self.dirty = true;
        self.error = None;
        self.sync_applications_edit();
    }

    fn duplicate_selected(&mut self) {
        let Some(source) = self.store.profiles.get(self.selected).cloned() else {
            return;
        };
        if self.store.profiles.len() >= MAX_PROFILES {
            self.error = Some(format!(
                "Cannot add more than {MAX_PROFILES} profiles; delete one first."
            ));
            return;
        }
        let suffix = " copy";
        let max_base = MAX_PROFILE_NAME_LEN.saturating_sub(suffix.chars().count());
        let base: String = source.name.chars().take(max_base).collect();
        let name = self.store.unique_name(&format!("{base}{suffix}"));
        let mut copy = source;
        copy.name = name.clone();
        // Application patterns must be unique across profiles, so the copy
        // starts without patterns; the user assigns distinct rules before save.
        copy.applications.clear();
        self.store.profiles.push(copy);
        self.selected = self.store.profiles.len() - 1;
        self.dirty = true;
        self.error = None;
        self.status = format!(
            "Duplicated as '{name}'; application patterns were cleared so the copy stays valid."
        );
        self.sync_applications_edit();
    }

    fn delete_selected(&mut self) {
        if self.selected >= self.store.profiles.len() {
            return;
        }
        let removed = self.store.profiles.remove(self.selected);
        if self
            .store
            .active
            .as_deref()
            .is_some_and(|active| active.eq_ignore_ascii_case(&removed.name))
        {
            self.store.active = None;
        }
        self.clamp_selected();
        self.dirty = true;
        self.error = None;
        self.sync_applications_edit();
    }

    fn move_selected(&mut self, delta: isize) {
        let len = self.store.profiles.len();
        if len < 2 {
            return;
        }
        let target = if delta < 0 {
            self.selected.checked_sub(1)
        } else if self.selected + 1 < len {
            Some(self.selected + 1)
        } else {
            None
        };
        if let Some(target) = target {
            self.store.profiles.swap(self.selected, target);
            self.selected = target;
            self.dirty = true;
        }
    }

    /// Renames the selected profile. If it was the manually active profile
    /// (names are case-insensitive), `active` follows the new name.
    fn rename_selected(&mut self, new_name: String) {
        let Some(profile) = self.store.profiles.get_mut(self.selected) else {
            return;
        };
        if profile.name == new_name {
            return;
        }
        let old_name = std::mem::replace(&mut profile.name, new_name.clone());
        if self
            .store
            .active
            .as_deref()
            .is_some_and(|active| active.eq_ignore_ascii_case(&old_name))
        {
            self.store.active = Some(new_name);
        }
        self.dirty = true;
    }

    fn set_selected_applications(&mut self, text: &str) {
        self.applications_edit = text.to_owned();
        let patterns: Vec<String> = text
            .lines()
            .map(str::trim)
            .filter(|line| !line.is_empty())
            .map(str::to_owned)
            .collect();
        if let Some(profile) = self.store.profiles.get_mut(self.selected)
            && profile.applications != patterns
        {
            profile.applications = patterns;
            self.dirty = true;
        }
    }

    fn set_selected_remap(&mut self, remap: AxisRemap) {
        if let Some(profile) = self.store.profiles.get_mut(self.selected)
            && profile.remap != remap
        {
            profile.remap = remap;
            self.dirty = true;
        }
    }

    fn save(&mut self) -> bool {
        match save_profiles(&self.path, &self.store) {
            Ok(()) => {
                self.dirty = false;
                self.error = None;
                self.status = format!("Saved profiles to {}", self.path.display());
                true
            }
            Err(error) => {
                self.error = Some(error.to_string());
                self.status = "Profiles were not saved.".to_owned();
                false
            }
        }
    }

    fn reload(&mut self) {
        match load_profiles_or_default(&self.path) {
            Ok(store) => {
                self.store = store;
                self.dirty = false;
                self.error = None;
                self.status = format!("Reloaded profiles from {}", self.path.display());
                self.clamp_selected();
                self.sync_applications_edit();
            }
            Err(error) => {
                self.error = Some(error.to_string());
                self.status = "Reload failed; keeping the profiles currently in memory.".to_owned();
            }
        }
    }

    /// Renders the Profiles tab.
    pub fn ui(&mut self, ui: &mut egui::Ui, raw_axes: [i16; AXIS_COUNT]) {
        egui::ScrollArea::vertical()
            .id_salt("profiles_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.heading("Host profiles (PC-side)");
                ui.label(
                    "Profiles remap how the studio interprets live HID axes in the HID monitor, the 3D pose trail and the LED live preview. They are stored on this PC only and are never sent to the mouse; the on-device firmware CFG block is not implemented yet.",
                );
                ui.add_space(4.0);

                ui.horizontal_wrapped(|ui| {
                    ui.label("Profiles file:");
                    ui.monospace(self.path.display().to_string());
                });
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .add_enabled(self.dirty, egui::Button::new("Save profiles"))
                        .clicked()
                    {
                        self.save();
                    }
                    if ui
                        .add_enabled(self.dirty, egui::Button::new("Reload from disk"))
                        .clicked()
                    {
                        self.reload();
                    }
                    if self.dirty {
                        ui.colored_label(
                            COLOR_WARN,
                            "Unsaved changes (currently applied in memory)",
                        );
                    }
                });
                ui.label(&self.status);
                if let Some(error) = &self.error {
                    ui.colored_label(COLOR_ERROR, error);
                }
                if let Err(error) = self.store.validate() {
                    ui.colored_label(
                        COLOR_WARN,
                        format!("Profiles are not valid yet: {error}"),
                    );
                }

                ui.separator();
                self.render_current_section(ui, raw_axes);
                ui.separator();
                self.render_profiles_section(ui);

                ui.add_space(6.0);
                ui.label(
                    "Raw HID reports and recorded/replayed CSV sessions are never rewritten by profiles; only the live mapped axes, live 3D pose trail and LED live preview use the current profile.",
                );
            });
    }

    fn render_current_section(&mut self, ui: &mut egui::Ui, raw_axes: [i16; AXIS_COUNT]) {
        ui.heading("Current profile");

        let mut auto_switch = self.store.auto_switch;
        if ui
            .checkbox(&mut auto_switch, "Auto-switch by foreground application")
            .changed()
        {
            self.store.auto_switch = auto_switch;
            self.dirty = true;
        }

        ui.horizontal_wrapped(|ui| {
            ui.label("Detected foreground application:");
            match &self.detected_application {
                Some(application) => {
                    ui.monospace(application.clone());
                }
                None => {
                    ui.label("none yet");
                }
            }
            if cfg!(windows) {
                ui.label("(the studio's own window is ignored)");
            } else {
                ui.colored_label(
                    COLOR_WARN,
                    "(foreground detection is available on Windows builds only; select a profile manually)",
                );
            }
        });

        ui.horizontal_wrapped(|ui| {
            ui.label("Manual profile (also fallback):");
            let current = self
                .store
                .active
                .clone()
                .unwrap_or_else(|| "None (identity)".to_owned());
            let mut chosen = self.store.active.clone();
            let mut changed = false;
            egui::ComboBox::from_id_salt("profiles_active_selector")
                .selected_text(current)
                .width(260.0)
                .show_ui(ui, |ui| {
                    if ui
                        .selectable_label(chosen.is_none(), "None (identity)")
                        .clicked()
                    {
                        chosen = None;
                        changed = true;
                    }
                    for profile in &self.store.profiles {
                        let selected = chosen.as_deref() == Some(profile.name.as_str());
                        if ui.selectable_label(selected, &profile.name).clicked() {
                            chosen = Some(profile.name.clone());
                            changed = true;
                        }
                    }
                });
            if changed && self.store.active != chosen {
                self.store.active = chosen;
                self.dirty = true;
            }
        });

        let resolved = self
            .store
            .resolve(self.detected_application.as_deref())
            .map(|(profile, reason)| (profile.name.clone(), profile.remap, reason));
        let remap = if let Some((name, remap, reason)) = &resolved {
            ui.colored_label(COLOR_OK, format!("Applying profile \"{name}\" ({reason})"));
            ui.monospace(format!("Mapping: {}", remap.summary()));
            *remap
        } else {
            ui.label("Applying the identity mapping (no profile selected or matched).");
            AxisRemap::identity()
        };

        let mapped = remap.apply_values(raw_axes);
        ui.add_space(2.0);
        egui::Grid::new("profiles_live_preview")
            .num_columns(4)
            .striped(true)
            .spacing([16.0, 3.0])
            .show(ui, |ui| {
                ui.strong("Axis");
                ui.strong("Raw HID");
                ui.strong("Mapped");
                ui.strong("Uses");
                ui.end_row();
                for axis in 0..AXIS_COUNT {
                    ui.monospace(AXIS_NAMES[axis]);
                    ui.monospace(format!("{:+}", raw_axes[axis]));
                    ui.monospace(format!("{:+}", mapped[axis]));
                    let source = usize::from(remap.sources()[axis]);
                    let sign = if remap.invert()[axis] { "-" } else { "+" };
                    ui.monospace(format!("{sign}{}", AXIS_NAMES[source]));
                    ui.end_row();
                }
            });
    }

    fn render_profiles_section(&mut self, ui: &mut egui::Ui) {
        ui.heading("Profiles");
        ui.label(
            "Profiles are checked in list order; the first profile whose application patterns match the foreground app wins. Patterns are case-insensitive, support * and ? wildcards, and match the executable name only (for example blender.exe or *.exe).",
        );

        let has_selected = !self.store.profiles.is_empty();
        ui.horizontal_wrapped(|ui| {
            if ui.button("New profile").clicked() {
                self.new_profile();
            }
            if ui
                .add_enabled(has_selected, egui::Button::new("Duplicate"))
                .clicked()
            {
                self.duplicate_selected();
            }
            if ui
                .add_enabled(has_selected, egui::Button::new("Delete selected"))
                .clicked()
            {
                self.delete_selected();
            }
            if ui
                .add_enabled(
                    has_selected && self.selected > 0,
                    egui::Button::new("Move up"),
                )
                .clicked()
            {
                self.move_selected(-1);
            }
            if ui
                .add_enabled(
                    has_selected && self.selected + 1 < self.store.profiles.len(),
                    egui::Button::new("Move down"),
                )
                .clicked()
            {
                self.move_selected(1);
            }
        });

        if self.store.profiles.is_empty() {
            ui.label(
                "No profiles yet. Click \"New profile\" to create one; without profiles the identity mapping applies.",
            );
            return;
        }

        ui.add_space(4.0);
        let mut selected_new = None;
        for (index, profile) in self.store.profiles.iter().enumerate() {
            let applications = if profile.applications.is_empty() {
                "(manual only)".to_owned()
            } else {
                profile.applications.join(", ")
            };
            let label = format!("{}. {} — {}", index + 1, profile.name, applications);
            if ui.selectable_label(index == self.selected, label).clicked() {
                selected_new = Some(index);
            }
        }
        if let Some(index) = selected_new
            && index != self.selected
        {
            self.selected = index;
            self.sync_applications_edit();
        }
        self.clamp_selected();
        let selected = self.selected;

        ui.separator();
        ui.horizontal(|ui| {
            ui.label("Name:");
            let mut edited_name = self.store.profiles[selected].name.clone();
            let response =
                ui.add(egui::TextEdit::singleline(&mut edited_name).desired_width(340.0));
            if response.changed() {
                self.rename_selected(edited_name);
            }
        });

        ui.label("Applications (one pattern per line, for example blender.exe):");
        let response = ui.add(
            egui::TextEdit::multiline(&mut self.applications_edit)
                .desired_rows(3)
                .desired_width(520.0)
                .hint_text("blender.exe"),
        );
        if response.changed() {
            let text = self.applications_edit.clone();
            self.set_selected_applications(&text);
        }

        ui.add_space(4.0);
        ui.label(
            "Axis mapping (output ← source; choosing a source swaps with the axis that used it):",
        );
        let mut next_remap = self.store.profiles[selected].remap;
        let mut remap_changed = false;
        egui::Grid::new("profiles_axis_editor")
            .num_columns(4)
            .spacing([14.0, 6.0])
            .striped(true)
            .show(ui, |ui| {
                ui.strong("Output");
                ui.strong("Source");
                ui.strong("Invert");
                ui.strong("Expression");
                ui.end_row();
                for (output, output_name) in AXIS_NAMES.iter().enumerate() {
                    ui.monospace(*output_name);
                    let current_source = usize::from(next_remap.sources()[output]);
                    let mut chosen_source = current_source;
                    egui::ComboBox::from_id_salt(("profiles_source", selected, output))
                        .selected_text(AXIS_NAMES[current_source])
                        .width(82.0)
                        .show_ui(ui, |ui| {
                            for (index, name) in AXIS_NAMES.iter().enumerate() {
                                ui.selectable_value(&mut chosen_source, index, *name);
                            }
                        });
                    if chosen_source != current_source
                        && let Some(updated) = next_remap.with_source(output, chosen_source as u8)
                    {
                        next_remap = updated;
                        remap_changed = true;
                    }
                    let mut inverted = next_remap.invert()[output];
                    if ui.checkbox(&mut inverted, "").changed()
                        && let Some(updated) = next_remap.with_inverted(output, inverted)
                    {
                        next_remap = updated;
                        remap_changed = true;
                    }
                    let source = usize::from(next_remap.sources()[output]);
                    let sign = if next_remap.invert()[output] {
                        "-"
                    } else {
                        "+"
                    };
                    ui.monospace(format!(
                        "{} ← {sign}{}",
                        AXIS_NAMES[output], AXIS_NAMES[source]
                    ));
                    ui.end_row();
                }
            });
        if remap_changed {
            self.store.profiles[selected].remap = next_remap;
            self.dirty = true;
        }

        ui.horizontal_wrapped(|ui| {
            ui.label("Presets:");
            if ui.button("Identity").clicked() {
                self.set_selected_remap(AxisRemap::identity());
            }
            if ui.button("Swap X/Y + invert Y").clicked()
                && let Ok(remap) = AxisRemap::new(
                    [1, 0, 2, 3, 4, 5],
                    [false, true, false, false, false, false],
                )
            {
                self.set_selected_remap(remap);
            }
            if ui.button("Invert X/Y/Z").clicked()
                && let Ok(remap) =
                    AxisRemap::new([0, 1, 2, 3, 4, 5], [true, true, true, false, false, false])
            {
                self.set_selected_remap(remap);
            }
            if ui.button("Invert rotations").clicked()
                && let Ok(remap) =
                    AxisRemap::new([0, 1, 2, 3, 4, 5], [false, false, false, true, true, true])
            {
                self.set_selected_remap(remap);
            }
            if ui.button("Invert all").clicked()
                && let Ok(remap) = AxisRemap::new([0, 1, 2, 3, 4, 5], [true; AXIS_COUNT])
            {
                self.set_selected_remap(remap);
            }
        });
        if let Some(profile) = self.store.profiles.get(selected) {
            ui.monospace(format!("Current mapping: {}", profile.remap.summary()));
        }
    }
}

/// Returns the executable file name of the current foreground window's process.
///
/// Implemented with direct Win32 calls on Windows. Other platforms return
/// `None`; profiles can still be selected manually there.
pub fn foreground_application() -> Option<String> {
    #[cfg(windows)]
    {
        windows_foreground::foreground_application()
    }
    #[cfg(not(windows))]
    {
        None
    }
}

#[cfg(windows)]
mod windows_foreground {
    use std::ffi::OsString;
    use std::os::windows::ffi::OsStringExt;
    use std::path::PathBuf;

    const PROCESS_QUERY_LIMITED_INFORMATION: u32 = 0x1000;

    #[link(name = "user32")]
    unsafe extern "system" {
        fn GetForegroundWindow() -> *mut core::ffi::c_void;
        fn GetWindowThreadProcessId(window: *mut core::ffi::c_void, process_id: *mut u32) -> u32;
    }

    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn OpenProcess(
            desired_access: u32,
            inherit_handle: i32,
            process_id: u32,
        ) -> *mut core::ffi::c_void;
        fn QueryFullProcessImageNameW(
            process: *mut core::ffi::c_void,
            flags: u32,
            exe_name: *mut u16,
            size: *mut u32,
        ) -> i32;
        fn CloseHandle(handle: *mut core::ffi::c_void) -> i32;
    }

    pub fn foreground_application() -> Option<String> {
        // SAFETY: all pointers are valid for the duration of each call, the
        // buffer length is passed to QueryFullProcessImageNameW, and the
        // process handle is closed on every path after a successful open.
        unsafe {
            let window = GetForegroundWindow();
            if window.is_null() {
                return None;
            }
            let mut process_id = 0u32;
            GetWindowThreadProcessId(window, &mut process_id);
            if process_id == 0 {
                return None;
            }
            let process = OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, 0, process_id);
            if process.is_null() {
                return None;
            }
            let mut buffer = [0u16; 1024];
            let mut length = buffer.len() as u32;
            let ok = QueryFullProcessImageNameW(process, 0, buffer.as_mut_ptr(), &mut length);
            CloseHandle(process);
            if ok == 0 || length == 0 {
                return None;
            }
            let path = PathBuf::from(OsString::from_wide(&buffer[..length as usize]));
            path.file_name()
                .map(|name| name.to_string_lossy().into_owned())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_mouse_core::profiles::ResolveReason;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEMP_COUNTER: AtomicU64 = AtomicU64::new(0);

    fn temp_file(label: &str) -> (PathBuf, PathBuf) {
        let counter = TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "cad-mouse-profiles-view-{label}-{}-{counter}",
            std::process::id()
        ));
        std::fs::create_dir_all(&dir).expect("create temp dir");
        let path = dir.join("profiles.json");
        (dir, path)
    }

    #[test]
    fn missing_file_loads_empty_store_without_error() {
        let (dir, path) = temp_file("missing");
        let panel = ProfilesPanel::with_path(path);
        assert!(panel.store.profiles.is_empty());
        assert!(!panel.dirty);
        assert!(panel.error.is_none(), "{:?}", panel.error);
        assert!(panel.current_remap().is_identity());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn new_duplicate_delete_and_reorder_work() {
        let (dir, path) = temp_file("actions");
        let mut panel = ProfilesPanel::with_path(path);

        panel.new_profile();
        panel.new_profile();
        assert_eq!(panel.store.profiles.len(), 2);
        assert_eq!(panel.store.profiles[0].name, "Profile");
        assert_eq!(panel.store.profiles[1].name, "Profile 2");
        assert_eq!(panel.selected, 1);
        assert!(panel.dirty);

        panel.duplicate_selected();
        assert_eq!(panel.store.profiles.len(), 3);
        assert_eq!(panel.store.profiles[2].name, "Profile 2 copy");
        assert_eq!(panel.selected, 2);

        panel.move_selected(-1);
        assert_eq!(panel.store.profiles[1].name, "Profile 2 copy");
        assert_eq!(panel.selected, 1);

        panel.store.active = Some("Profile 2 copy".to_owned());
        panel.delete_selected();
        assert_eq!(panel.store.profiles.len(), 2);
        assert!(panel.store.active.is_none());
        assert!(panel.dirty);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn duplicating_profile_with_patterns_clears_patterns_and_stays_valid() {
        let (dir, path) = temp_file("duplicate_patterns");
        let mut panel = ProfilesPanel::with_path(path.clone());

        panel.new_profile();
        panel.store.profiles[0].name = "Blender".to_owned();
        panel.set_selected_applications("blender.exe\n*.blend\n");
        let remap = AxisRemap::new(
            [1, 0, 2, 3, 4, 5],
            [false, true, false, false, false, false],
        )
        .expect("swap remap");
        panel.set_selected_remap(remap);
        assert!(panel.store.validate().is_ok());

        panel.duplicate_selected();
        assert_eq!(panel.store.profiles.len(), 2);
        let copy = &panel.store.profiles[1];
        assert_eq!(copy.name, "Blender copy");
        assert!(copy.applications.is_empty());
        assert_eq!(copy.remap, remap);
        assert!(panel.applications_edit.trim().is_empty());
        assert!(panel.dirty);
        assert!(
            panel.store.validate().is_ok(),
            "duplicated store must remain valid: {:?}",
            panel.store.validate()
        );
        assert!(panel.save(), "{:?}", panel.error);
        assert!(!panel.dirty);
        let loaded = ProfilesPanel::with_path(path);
        assert_eq!(loaded.store.profiles.len(), 2);
        assert_eq!(loaded.store.profiles[1].name, "Blender copy");
        assert!(loaded.store.profiles[1].applications.is_empty());
        assert!(loaded.store.profiles[1].remap == remap);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn save_and_reload_roundtrip_with_validation() {
        let (dir, path) = temp_file("save");
        let mut panel = ProfilesPanel::with_path(path.clone());

        panel.new_profile();
        panel.store.profiles[0].name = "Blender".to_owned();
        panel.set_selected_applications("blender.exe\n*.blend\n");
        let remap = AxisRemap::new(
            [1, 0, 2, 3, 4, 5],
            [false, true, false, false, false, false],
        )
        .expect("swap remap");
        panel.set_selected_remap(remap);
        panel.store.active = Some("Blender".to_owned());
        assert_eq!(
            panel.store.profiles[0].applications,
            vec!["blender.exe", "*.blend"]
        );

        assert!(panel.save());
        assert!(!panel.dirty);
        assert!(panel.error.is_none(), "{:?}", panel.error);
        assert!(path.exists());

        let loaded = ProfilesPanel::with_path(path.clone());
        assert_eq!(loaded.store, panel.store);
        assert_eq!(loaded.store.profiles[0].remap, remap);
        assert!(loaded.error.is_none(), "{:?}", loaded.error);

        // An invalid store is rejected before writing, and the file is untouched.
        let before = std::fs::read_to_string(&path).expect("read saved file");
        panel.new_profile();
        panel.set_selected_applications("blender.exe");
        assert!(!panel.save());
        assert!(panel.dirty);
        assert!(
            panel.error.as_deref().is_some_and(
                |error| error.contains("DuplicatePattern") || error.contains("used by both")
            ),
            "{:?}",
            panel.error
        );
        assert_eq!(
            std::fs::read_to_string(&path).expect("read saved file"),
            before
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn auto_switch_uses_foreground_application_and_falls_back_to_manual() {
        let (dir, path) = temp_file("resolve");
        let mut panel = ProfilesPanel::with_path(path);

        panel.new_profile();
        panel.store.profiles[0].name = "Blender".to_owned();
        panel.set_selected_applications("blender.exe");
        panel.set_selected_remap(
            AxisRemap::new(
                [1, 0, 2, 3, 4, 5],
                [false, true, false, false, false, false],
            )
            .expect("swap remap"),
        );
        panel.new_profile();
        panel.store.profiles[1].name = "Default".to_owned();
        panel.set_selected_remap(
            AxisRemap::identity()
                .with_inverted(2, true)
                .expect("invert z"),
        );
        panel.store.active = Some("Default".to_owned());

        // Nothing detected yet: manual fallback applies.
        let (profile, reason) = panel
            .store
            .resolve(panel.detected_application.as_deref())
            .expect("manual fallback");
        assert_eq!(profile.name, "Default");
        assert_eq!(reason, ResolveReason::Manual);

        panel.observe_foreground(Some("C:\\Apps\\Blender\\blender.exe".to_owned()));
        let (profile, reason) = panel
            .store
            .resolve(panel.detected_application.as_deref())
            .expect("application match");
        assert_eq!(profile.name, "Blender");
        assert_eq!(reason, ResolveReason::Application);
        assert_eq!(panel.current_remap().sources(), [1, 0, 2, 3, 4, 5]);

        // The studio's own window is ignored and does not overwrite the last
        // external foreground application.
        if let Some(own) = panel.own_process.clone() {
            panel.observe_foreground(Some(own));
        }
        assert_eq!(
            panel.detected_application.as_deref(),
            Some("C:\\Apps\\Blender\\blender.exe")
        );

        panel.observe_foreground(Some("notepad.exe".to_owned()));
        assert_eq!(panel.detected_application.as_deref(), Some("notepad.exe"));
        assert!(panel.current_remap().invert()[2]);
        assert_eq!(panel.current_remap().sources(), [0, 1, 2, 3, 4, 5]);

        panel.store.auto_switch = false;
        assert!(panel.current_remap().invert()[2]);

        panel.reload();
        assert!(panel.store.profiles.is_empty());
        assert!(panel.current_remap().is_identity());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn renaming_active_profile_updates_active_case_insensitively() {
        let (dir, path) = temp_file("rename_active");
        let mut panel = ProfilesPanel::with_path(path);
        panel.new_profile();
        panel.rename_selected("Blender".to_owned());
        panel.new_profile();
        panel.rename_selected("Default".to_owned());
        panel.store.active = Some("blender".to_owned());
        panel.selected = 0;

        panel.rename_selected("Blender Pro".to_owned());
        assert_eq!(panel.store.profiles[0].name, "Blender Pro");
        assert_eq!(panel.store.active.as_deref(), Some("Blender Pro"));
        assert!(panel.store.validate().is_ok());

        // Renaming a non-active profile leaves the active selection alone.
        panel.selected = 1;
        panel.rename_selected("Fallback".to_owned());
        assert_eq!(panel.store.active.as_deref(), Some("Blender Pro"));
        assert!(panel.store.validate().is_ok());

        // The active name is stored and survives a reload.
        assert!(panel.save(), "{:?}", panel.error);
        let loaded = ProfilesPanel::with_path(panel.path.clone());
        assert_eq!(loaded.store.active.as_deref(), Some("Blender Pro"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn clearing_foreground_application_clears_stale_detection() {
        let (dir, path) = temp_file("foreground_clear");
        let mut panel = ProfilesPanel::with_path(path);
        panel.new_profile();
        panel.rename_selected("Blender".to_owned());
        panel.store.profiles[0].applications = vec!["blender.exe".to_owned()];
        panel.store.active = Some("Blender".to_owned());
        panel.observe_foreground(Some("blender.exe".to_owned()));
        assert_eq!(panel.detected_application.as_deref(), Some("blender.exe"));

        panel.observe_foreground(None);
        assert!(panel.detected_application.is_none());
        let resolved = panel
            .store
            .resolve(panel.detected_application.as_deref())
            .map(|(profile, reason)| (profile.name.as_str(), reason));
        assert_eq!(resolved, Some(("Blender", ResolveReason::Manual)));

        panel.observe_foreground(Some("blender.exe".to_owned()));
        if let Some(own) = panel.own_process.clone() {
            panel.observe_foreground(Some(own));
        }
        assert_eq!(panel.detected_application.as_deref(), Some("blender.exe"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn reload_reports_broken_file_and_keeps_memory_store() {
        let (dir, path) = temp_file("broken");
        let mut panel = ProfilesPanel::with_path(path.clone());
        panel.new_profile();
        std::fs::write(&path, "{ broken").expect("write garbage");
        panel.reload();
        assert_eq!(panel.store.profiles.len(), 1);
        assert!(panel.error.is_some());
        assert!(panel.dirty);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
