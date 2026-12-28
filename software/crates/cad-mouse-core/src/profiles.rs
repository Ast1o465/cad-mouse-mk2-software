//! Host-only input profiles: PC-side axis remapping and per-application rules.
//!
//! Everything in this module runs on the computer. Profiles never send data to
//! the mouse and do not change the firmware: they only remap how the studio
//! interprets live HID axes (HID monitor, 3D pose view, LED live preview). The
//! validated on-device `CFG` block is a separate, later firmware feature.
//!
//! # Mapping model
//!
//! [`AxisRemap`] maps six output axes (`X, Y, Z, RX, RY, RZ`) from the six HID
//! input axes. Each output axis selects one source axis and may invert its
//! sign; the source axes must form a permutation of `0..6`, so no axis is
//! duplicated or silently dropped.
//!
//! # Store model
//!
//! A [`ProfileStore`] is stored as a small JSON document on the PC. Profiles are
//! checked in list order; the first profile whose application patterns match the
//! foreground application wins when auto-switching is enabled. Otherwise the
//! manually selected profile ([`ProfileStore::active`]) applies. With no matching
//! or selected profile the identity mapping is used.

use std::collections::HashSet;
use std::fmt;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::hid::AxesReport;

/// Current on-disk profiles schema version.
pub const PROFILES_SCHEMA_VERSION: u32 = 1;
/// Maximum number of profiles kept in one store.
pub const MAX_PROFILES: usize = 64;
/// Maximum profile name length in characters.
pub const MAX_PROFILE_NAME_LEN: usize = 64;
/// Maximum application pattern length in characters.
pub const MAX_PATTERN_LEN: usize = 128;
/// Number of HID axes (X, Y, Z, RX, RY, RZ).
pub const AXIS_COUNT: usize = 6;
/// Maximum accepted size of a profiles JSON file on disk.
pub const MAX_PROFILES_FILE_BYTES: u64 = 1024 * 1024;

/// Errors produced by the axis remapping helpers.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum AxisRemapError {
    #[error("source axes must be a permutation of 0..{AXIS_COUNT}")]
    InvalidSources,
}

/// Wire representation of [`AxisRemap`] used by Serde.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct AxisRemapWire {
    sources: [u8; AXIS_COUNT],
    invert: [bool; AXIS_COUNT],
}

/// Validated six-axis host remapping.
///
/// For each output axis `i`: `output[i] = ±input[sources[i]]`, saturated to the
/// `i16` range. The `sources` array is always a permutation of `0..6`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(try_from = "AxisRemapWire", into = "AxisRemapWire")]
pub struct AxisRemap {
    sources: [u8; AXIS_COUNT],
    invert: [bool; AXIS_COUNT],
}

impl Default for AxisRemap {
    fn default() -> Self {
        Self::identity()
    }
}

impl AxisRemap {
    /// Identity mapping (`X→X, Y→Y, ...`, no inversions).
    pub const fn identity() -> Self {
        Self {
            sources: [0, 1, 2, 3, 4, 5],
            invert: [false; AXIS_COUNT],
        }
    }

    /// Validates a source permutation and inversion flags.
    pub fn new(
        sources: [u8; AXIS_COUNT],
        invert: [bool; AXIS_COUNT],
    ) -> Result<Self, AxisRemapError> {
        let mut seen = [false; AXIS_COUNT];
        for &source in &sources {
            let index = usize::from(source);
            if index >= AXIS_COUNT || seen[index] {
                return Err(AxisRemapError::InvalidSources);
            }
            seen[index] = true;
        }
        Ok(Self { sources, invert })
    }

    /// Source axis index for each output axis.
    pub const fn sources(&self) -> [u8; AXIS_COUNT] {
        self.sources
    }

    /// Inversion flag for each output axis.
    pub const fn invert(&self) -> [bool; AXIS_COUNT] {
        self.invert
    }

    /// Source axis index for one output axis (`0..6`), if in range.
    pub fn source_for(&self, output_axis: usize) -> Option<u8> {
        self.sources.get(output_axis).copied()
    }

    /// Whether one output axis is inverted, if in range.
    pub fn is_inverted(&self, output_axis: usize) -> Option<bool> {
        self.invert.get(output_axis).copied()
    }

    /// Returns a mapping where `output_axis` is fed by `source`.
    ///
    /// If another output axis already uses `source`, the two outputs swap their
    /// sources so the mapping stays a permutation. Returns `None` when either
    /// index is out of range.
    pub fn with_source(self, output_axis: usize, source: u8) -> Option<Self> {
        let source_index = usize::from(source);
        if output_axis >= AXIS_COUNT || source_index >= AXIS_COUNT {
            return None;
        }
        let mut next = self;
        if let Some(previous_source) = next.sources.iter().position(|&s| s == source)
            && previous_source != output_axis
        {
            next.sources[previous_source] = next.sources[output_axis];
        }
        next.sources[output_axis] = source;
        Some(next)
    }

    /// Returns a mapping with the inversion flag of one output axis changed.
    pub fn with_inverted(mut self, output_axis: usize, inverted: bool) -> Option<Self> {
        if output_axis >= AXIS_COUNT {
            return None;
        }
        self.invert[output_axis] = inverted;
        Some(self)
    }

    /// Returns `true` when this is the identity mapping.
    pub fn is_identity(&self) -> bool {
        self.sources == AxisRemap::identity().sources && self.invert.iter().all(|flag| !*flag)
    }

    /// Applies this mapping to six raw axis values.
    pub fn apply_values(&self, values: [i16; AXIS_COUNT]) -> [i16; AXIS_COUNT] {
        let mut output = [0i16; AXIS_COUNT];
        for (output_axis, slot) in output.iter_mut().enumerate() {
            let source = usize::from(self.sources[output_axis]);
            let mut value = i32::from(values[source]);
            if self.invert[output_axis] {
                value = -value;
            }
            *slot = value.clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16;
        }
        output
    }

    /// Applies this mapping to an HID axes report.
    pub fn apply(&self, report: AxesReport) -> AxesReport {
        AxesReport {
            values: self.apply_values(report.values),
        }
    }

    /// Human-readable one-line summary such as `X←Y, Y←X, Z←Z`.
    pub fn summary(&self) -> String {
        use crate::hid::AXIS_NAMES;
        (0..AXIS_COUNT)
            .map(|output| {
                let source = usize::from(self.sources[output]);
                let sign = if self.invert[output] { "-" } else { "" };
                format!("{}←{}{}", AXIS_NAMES[output], sign, AXIS_NAMES[source])
            })
            .collect::<Vec<_>>()
            .join(", ")
    }
}

impl TryFrom<AxisRemapWire> for AxisRemap {
    type Error = AxisRemapError;

    fn try_from(wire: AxisRemapWire) -> Result<Self, Self::Error> {
        Self::new(wire.sources, wire.invert)
    }
}

impl From<AxisRemap> for AxisRemapWire {
    fn from(remap: AxisRemap) -> Self {
        Self {
            sources: remap.sources,
            invert: remap.invert,
        }
    }
}

/// One named host profile.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Profile {
    /// Unique profile name (case-insensitive), shown in the studio.
    pub name: String,
    /// Foreground application patterns (for example `blender.exe` or
    /// `*.blend`), matched case-insensitively against the executable name.
    #[serde(default)]
    pub applications: Vec<String>,
    /// Axis remapping applied while this profile is active.
    pub remap: AxisRemap,
}

impl Profile {
    /// Creates a profile with the identity mapping and no application rules.
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            applications: Vec::new(),
            remap: AxisRemap::identity(),
        }
    }

    /// Returns `true` when any application pattern matches `application`.
    pub fn matches_application(&self, application: &str) -> bool {
        self.applications
            .iter()
            .any(|pattern| pattern_matches(pattern, application))
    }
}

/// Why a profile was selected for the current state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResolveReason {
    /// Auto-switching matched the foreground application.
    Application,
    /// The manually selected fallback profile applies.
    Manual,
}

/// Validation errors for a [`ProfileStore`].
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum ProfileError {
    #[error("unsupported profiles schema version {0} (expected {PROFILES_SCHEMA_VERSION})")]
    UnsupportedVersion(u32),
    #[error("too many profiles ({0}); the limit is {MAX_PROFILES}")]
    TooManyProfiles(usize),
    #[error("profile name must not be empty")]
    EmptyName,
    #[error("profile name {0:?} is longer than {MAX_PROFILE_NAME_LEN} characters")]
    NameTooLong(String),
    #[error("profile name {0:?} must not contain control characters or surrounding whitespace")]
    InvalidName(String),
    #[error("duplicate profile name {0:?} (names are compared case-insensitively)")]
    DuplicateName(String),
    #[error("profile {profile:?} has an invalid application pattern {pattern:?}")]
    InvalidPattern { profile: String, pattern: String },
    #[error("application pattern {pattern:?} is longer than {MAX_PATTERN_LEN} characters")]
    PatternTooLong { pattern: String },
    #[error("application pattern {pattern:?} is used by both {first:?} and {second:?}")]
    DuplicatePattern {
        pattern: String,
        first: String,
        second: String,
    },
    #[error("active profile {0:?} does not exist")]
    UnknownActive(String),
}

/// Host profiles persisted as JSON on the PC.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProfileStore {
    /// On-disk schema version.
    pub version: u32,
    /// Automatically select a profile from the foreground application.
    pub auto_switch: bool,
    /// Manually selected profile (also the fallback when no application
    /// pattern matches).
    #[serde(default)]
    pub active: Option<String>,
    /// Profiles in precedence order.
    #[serde(default)]
    pub profiles: Vec<Profile>,
}

impl Default for ProfileStore {
    fn default() -> Self {
        Self {
            version: PROFILES_SCHEMA_VERSION,
            auto_switch: true,
            active: None,
            profiles: Vec::new(),
        }
    }
}

impl ProfileStore {
    /// Finds a profile by name (case-insensitive).
    pub fn profile(&self, name: &str) -> Option<&Profile> {
        self.profiles
            .iter()
            .find(|profile| profile.name.eq_ignore_ascii_case(name))
    }

    /// Index of a profile by name (case-insensitive).
    pub fn profile_index(&self, name: &str) -> Option<usize> {
        self.profiles
            .iter()
            .position(|profile| profile.name.eq_ignore_ascii_case(name))
    }

    /// Chooses the effective profile for the current foreground application.
    ///
    /// With auto-switching enabled, the first profile (in list order) with a
    /// matching application pattern wins. Otherwise the manually selected
    /// profile applies, or `None` for the identity mapping.
    pub fn resolve(&self, application: Option<&str>) -> Option<(&Profile, ResolveReason)> {
        if self.auto_switch
            && let Some(application) = application
            && let Some(profile) = self
                .profiles
                .iter()
                .find(|profile| profile.matches_application(application))
        {
            return Some((profile, ResolveReason::Application));
        }
        self.active
            .as_deref()
            .and_then(|name| self.profile(name))
            .map(|profile| (profile, ResolveReason::Manual))
    }

    /// Validates the store before it is saved or used.
    pub fn validate(&self) -> Result<(), ProfileError> {
        if self.version != PROFILES_SCHEMA_VERSION {
            return Err(ProfileError::UnsupportedVersion(self.version));
        }
        if self.profiles.len() > MAX_PROFILES {
            return Err(ProfileError::TooManyProfiles(self.profiles.len()));
        }

        let mut names = HashSet::new();
        let mut patterns: Vec<(String, &str)> = Vec::new();
        for profile in &self.profiles {
            validate_name(&profile.name)?;
            if !names.insert(profile.name.to_ascii_lowercase()) {
                return Err(ProfileError::DuplicateName(profile.name.clone()));
            }
            for pattern in &profile.applications {
                validate_pattern(&profile.name, pattern)?;
                let key = pattern.to_ascii_lowercase();
                if let Some((_, first)) = patterns.iter().find(|(existing, _)| *existing == key) {
                    return Err(ProfileError::DuplicatePattern {
                        pattern: pattern.clone(),
                        first: (*first).to_owned(),
                        second: profile.name.clone(),
                    });
                }
                patterns.push((key, profile.name.as_str()));
            }
        }

        if let Some(active) = &self.active
            && self.profile(active).is_none()
        {
            return Err(ProfileError::UnknownActive(active.clone()));
        }
        Ok(())
    }

    /// Returns a profile name that is not yet used, based on `base`, and that
    /// always satisfies the name validation rules (length, trimming).
    pub fn unique_name(&self, base: &str) -> String {
        let base = base.trim();
        let base = if base.is_empty() { "Profile" } else { base };
        let base = truncate_name(base, MAX_PROFILE_NAME_LEN);
        if self.profile(&base).is_none() {
            return base;
        }
        for suffix in 2..=u32::MAX {
            let suffix_text = format!(" {suffix}");
            let suffix_len = suffix_text.chars().count();
            let Some(stem_limit) = MAX_PROFILE_NAME_LEN.checked_sub(suffix_len) else {
                continue;
            };
            let stem = truncate_name(&base, stem_limit);
            let candidate = format!("{stem}{suffix_text}");
            if self.profile(&candidate).is_none() {
                return candidate;
            }
        }
        base
    }
}

/// Truncates `text` to at most `max_chars` characters and removes trailing
/// whitespace so the result is a valid profile name stem. Falls back to
/// `"Profile"` if nothing remains.
fn truncate_name(text: &str, max_chars: usize) -> String {
    let truncated: String = text.chars().take(max_chars).collect();
    let trimmed = truncated.trim_end();
    if trimmed.is_empty() {
        "Profile".chars().take(max_chars).collect()
    } else {
        trimmed.to_owned()
    }
}

fn validate_name(name: &str) -> Result<(), ProfileError> {
    if name.trim().is_empty() {
        return Err(ProfileError::EmptyName);
    }
    if name.chars().count() > MAX_PROFILE_NAME_LEN {
        return Err(ProfileError::NameTooLong(name.to_owned()));
    }
    if name != name.trim() || name.chars().any(char::is_control) {
        return Err(ProfileError::InvalidName(name.to_owned()));
    }
    Ok(())
}

fn validate_pattern(profile: &str, pattern: &str) -> Result<(), ProfileError> {
    if pattern.trim().is_empty()
        || pattern != pattern.trim()
        || pattern.chars().count() > MAX_PATTERN_LEN
    {
        if pattern.chars().count() > MAX_PATTERN_LEN {
            return Err(ProfileError::PatternTooLong {
                pattern: pattern.to_owned(),
            });
        }
        return Err(ProfileError::InvalidPattern {
            profile: profile.to_owned(),
            pattern: pattern.to_owned(),
        });
    }
    if pattern
        .chars()
        .any(|ch| ch.is_control() || ch == '/' || ch == '\\')
    {
        return Err(ProfileError::InvalidPattern {
            profile: profile.to_owned(),
            pattern: pattern.to_owned(),
        });
    }
    Ok(())
}

/// Returns the executable file name from a full path (or the input itself).
pub fn application_basename(application: &str) -> &str {
    application
        .rsplit(['/', '\\'])
        .next()
        .unwrap_or(application)
}

/// Case-insensitive wildcard match (`*` = any run, `?` = one character)
/// against the executable name of `application`.
pub fn pattern_matches(pattern: &str, application: &str) -> bool {
    let pattern: Vec<char> = pattern.to_lowercase().chars().collect();
    let text: Vec<char> = application_basename(application)
        .to_lowercase()
        .chars()
        .collect();
    wildcard_match(&pattern, &text)
}

fn wildcard_match(pattern: &[char], text: &[char]) -> bool {
    let mut pattern_index = 0usize;
    let mut text_index = 0usize;
    let mut star: Option<usize> = None;
    let mut star_match_start = 0usize;

    while text_index < text.len() {
        if pattern_index < pattern.len()
            && (pattern[pattern_index] == '?' || pattern[pattern_index] == text[text_index])
        {
            pattern_index += 1;
            text_index += 1;
        } else if pattern_index < pattern.len() && pattern[pattern_index] == '*' {
            star = Some(pattern_index);
            pattern_index += 1;
            star_match_start = text_index;
        } else if let Some(star_index) = star {
            pattern_index = star_index + 1;
            star_match_start += 1;
            text_index = star_match_start;
        } else {
            return false;
        }
    }
    while pattern_index < pattern.len() && pattern[pattern_index] == '*' {
        pattern_index += 1;
    }
    pattern_index == pattern.len()
}

/// Default profiles file location for the current user.
///
/// `CAD_MOUSE_STUDIO_CONFIG_DIR` overrides the directory when set. Otherwise:
/// `%APPDATA%\cad-mouse-studio\profiles.json` on Windows, or
/// `$XDG_CONFIG_HOME/cad-mouse-studio/profiles.json` (falling back to
/// `$HOME/.config/cad-mouse-studio/profiles.json`) on Unix. If none of those
/// variables exist, a relative `.cad-mouse-studio/profiles.json` is used.
pub fn default_profiles_path() -> PathBuf {
    if let Some(dir) = std::env::var_os("CAD_MOUSE_STUDIO_CONFIG_DIR").filter(|dir| !dir.is_empty())
    {
        return PathBuf::from(dir).join("profiles.json");
    }
    #[cfg(windows)]
    {
        if let Some(appdata) = std::env::var_os("APPDATA").filter(|dir| !dir.is_empty()) {
            return PathBuf::from(appdata)
                .join("cad-mouse-studio")
                .join("profiles.json");
        }
    }
    #[cfg(not(windows))]
    {
        if let Some(xdg) = std::env::var_os("XDG_CONFIG_HOME").filter(|dir| !dir.is_empty()) {
            return PathBuf::from(xdg)
                .join("cad-mouse-studio")
                .join("profiles.json");
        }
        if let Some(home) = std::env::var_os("HOME").filter(|dir| !dir.is_empty()) {
            return PathBuf::from(home)
                .join(".config")
                .join("cad-mouse-studio")
                .join("profiles.json");
        }
    }
    PathBuf::from(".cad-mouse-studio").join("profiles.json")
}

/// Errors returned by the profiles file helpers.
#[derive(Debug, Error)]
pub enum ProfileFileError {
    #[error("failed to read profiles file {path}: {source}")]
    Read {
        path: PathBuf,
        source: std::io::Error,
    },
    #[error(
        "profiles file {path} is {size} bytes; maximum supported is {MAX_PROFILES_FILE_BYTES} bytes"
    )]
    TooLarge { path: PathBuf, size: u64 },
    #[error("failed to write profiles file {path}: {source}")]
    Write {
        path: PathBuf,
        source: std::io::Error,
    },
    #[error("profiles file {path} is not valid JSON: {source}")]
    Json {
        path: PathBuf,
        source: serde_json::Error,
    },
    #[error("profiles file {path} is invalid: {source}")]
    Invalid { path: PathBuf, source: ProfileError },
}

/// Reads a profiles file with a hard byte limit.
fn read_profiles_file(path: &Path) -> Result<Option<Vec<u8>>, ProfileFileError> {
    use std::io::Read;

    let file = match std::fs::File::open(path) {
        Ok(file) => file,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(source) => {
            return Err(ProfileFileError::Read {
                path: path.to_path_buf(),
                source,
            });
        }
    };
    let metadata = file.metadata().map_err(|source| ProfileFileError::Read {
        path: path.to_path_buf(),
        source,
    })?;
    if metadata.is_dir() {
        return Err(ProfileFileError::Read {
            path: path.to_path_buf(),
            source: std::io::Error::new(std::io::ErrorKind::InvalidInput, "is a directory"),
        });
    }
    if metadata.len() > MAX_PROFILES_FILE_BYTES {
        return Err(ProfileFileError::TooLarge {
            path: path.to_path_buf(),
            size: metadata.len(),
        });
    }
    let mut bytes = Vec::with_capacity(metadata.len().min(64 * 1024) as usize);
    file.take(MAX_PROFILES_FILE_BYTES.saturating_add(1))
        .read_to_end(&mut bytes)
        .map_err(|source| ProfileFileError::Read {
            path: path.to_path_buf(),
            source,
        })?;
    if bytes.len() as u64 > MAX_PROFILES_FILE_BYTES {
        return Err(ProfileFileError::TooLarge {
            path: path.to_path_buf(),
            size: bytes.len() as u64,
        });
    }
    Ok(Some(bytes))
}

fn parse_profiles_bytes(path: &Path, bytes: &[u8]) -> Result<ProfileStore, ProfileFileError> {
    let store: ProfileStore =
        serde_json::from_slice(bytes).map_err(|source| ProfileFileError::Json {
            path: path.to_path_buf(),
            source,
        })?;
    store
        .validate()
        .map_err(|source| ProfileFileError::Invalid {
            path: path.to_path_buf(),
            source,
        })?;
    Ok(store)
}

/// Loads and validates a profiles file.
pub fn load_profiles(path: &Path) -> Result<ProfileStore, ProfileFileError> {
    let bytes = read_profiles_file(path)?.ok_or_else(|| ProfileFileError::Read {
        path: path.to_path_buf(),
        source: std::io::Error::new(std::io::ErrorKind::NotFound, "file not found"),
    })?;
    parse_profiles_bytes(path, &bytes)
}

/// Loads a profiles file, returning the default (empty) store if it is missing.
pub fn load_profiles_or_default(path: &Path) -> Result<ProfileStore, ProfileFileError> {
    match read_profiles_file(path)? {
        Some(bytes) => parse_profiles_bytes(path, &bytes),
        None => Ok(ProfileStore::default()),
    }
}

/// Validates and atomically writes a profiles file: creates parent
/// directories, writes and syncs a uniquely named sibling temporary file
/// opened with `create_new`, then renames it over the target.
pub fn save_profiles(path: &Path, store: &ProfileStore) -> Result<(), ProfileFileError> {
    use std::io::Write;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEMP_COUNTER: AtomicU64 = AtomicU64::new(0);

    store
        .validate()
        .map_err(|source| ProfileFileError::Invalid {
            path: path.to_path_buf(),
            source,
        })?;
    let mut text =
        serde_json::to_string_pretty(store).map_err(|source| ProfileFileError::Json {
            path: path.to_path_buf(),
            source,
        })?;
    text.push('\n');

    if let Some(parent) = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
    {
        std::fs::create_dir_all(parent).map_err(|source| ProfileFileError::Write {
            path: path.to_path_buf(),
            source,
        })?;
    }

    let file_name = path
        .file_name()
        .map(|name| name.to_string_lossy().into_owned())
        .unwrap_or_else(|| "profiles.json".to_owned());
    let mut temp_path = None;
    let mut temp_file = None;
    for _ in 0..64 {
        let counter = TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let candidate = path.with_file_name(format!(
            "{file_name}.{}.{}.tmp",
            std::process::id(),
            counter
        ));
        match std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&candidate)
        {
            Ok(file) => {
                temp_path = Some(candidate);
                temp_file = Some(file);
                break;
            }
            Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(source) => {
                return Err(ProfileFileError::Write {
                    path: candidate,
                    source,
                });
            }
        }
    }
    let (Some(temp_path), Some(mut temp_file)) = (temp_path, temp_file) else {
        return Err(ProfileFileError::Write {
            path: path.to_path_buf(),
            source: std::io::Error::new(
                std::io::ErrorKind::AlreadyExists,
                "could not create a temporary profiles file",
            ),
        });
    };
    if let Err(source) = temp_file
        .write_all(text.as_bytes())
        .and_then(|()| temp_file.sync_all())
    {
        drop(temp_file);
        let _ = std::fs::remove_file(&temp_path);
        return Err(ProfileFileError::Write {
            path: temp_path,
            source,
        });
    }
    drop(temp_file);
    if let Err(source) = std::fs::rename(&temp_path, path) {
        let _ = std::fs::remove_file(&temp_path);
        return Err(ProfileFileError::Write {
            path: path.to_path_buf(),
            source,
        });
    }
    #[cfg(unix)]
    if let Some(parent) = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
        && let Ok(dir) = std::fs::File::open(parent)
    {
        let _ = dir.sync_all();
    }
    Ok(())
}

impl fmt::Display for ResolveReason {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Application => formatter.write_str("foreground application match"),
            Self::Manual => formatter.write_str("manual selection"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEMP_COUNTER: AtomicU64 = AtomicU64::new(0);

    fn temp_dir(label: &str) -> PathBuf {
        let counter = TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "cad-mouse-profiles-{label}-{}-{counter}",
            std::process::id()
        ));
        std::fs::create_dir_all(&dir).expect("create temp dir");
        dir
    }

    fn sample_store() -> ProfileStore {
        let swap = AxisRemap::new(
            [1, 0, 2, 3, 4, 5],
            [false, true, false, false, false, false],
        )
        .expect("valid remap");
        let invert_z = AxisRemap::identity()
            .with_inverted(2, true)
            .expect("invert z");
        ProfileStore {
            version: PROFILES_SCHEMA_VERSION,
            auto_switch: true,
            active: Some("Default".to_owned()),
            profiles: vec![
                Profile {
                    name: "Blender".to_owned(),
                    applications: vec!["blender.exe".to_owned(), "*.blend".to_owned()],
                    remap: swap,
                },
                Profile {
                    name: "Default".to_owned(),
                    applications: Vec::new(),
                    remap: invert_z,
                },
            ],
        }
    }

    #[test]
    fn identity_remap_is_a_no_op() {
        let remap = AxisRemap::identity();
        assert!(remap.is_identity());
        let values = [10, -20, 30, -40, 50, -60];
        assert_eq!(remap.apply_values(values), values);
        assert_eq!(remap.summary(), "X←X, Y←Y, Z←Z, RX←RX, RY←RY, RZ←RZ");
    }

    #[test]
    fn remap_swaps_and_inverts_axes() {
        let remap = AxisRemap::new([1, 0, 2, 3, 5, 4], [false, true, false, true, false, true])
            .expect("valid permutation");
        assert!(!remap.is_identity());
        let mapped = remap.apply_values([1, 2, 3, 4, 5, 6]);
        // X <- Y (2), Y <- -X (-1), Z <- Z (3), RX <- -RX (-4), RY <- RZ (6), RZ <- -RY (-5).
        assert_eq!(mapped, [2, -1, 3, -4, 6, -5]);
        assert_eq!(remap.summary(), "X←Y, Y←-X, Z←Z, RX←-RX, RY←RZ, RZ←-RY");
    }

    #[test]
    fn remap_saturates_instead_of_overflowing() {
        let remap = AxisRemap::identity()
            .with_inverted(0, true)
            .expect("invert x");
        let mapped = remap.apply_values([i16::MIN, 0, 0, 0, 0, 0]);
        assert_eq!(mapped[0], i16::MAX);
    }

    #[test]
    fn remap_rejects_non_permutations_and_out_of_range_sources() {
        assert_eq!(
            AxisRemap::new([0, 0, 2, 3, 4, 5], [false; 6]),
            Err(AxisRemapError::InvalidSources)
        );
        assert_eq!(
            AxisRemap::new([0, 1, 2, 3, 4, 6], [false; 6]),
            Err(AxisRemapError::InvalidSources)
        );
    }

    #[test]
    fn changing_one_source_swaps_with_the_previous_owner() {
        let remap = AxisRemap::identity()
            .with_source(0, 1)
            .expect("swap x/y")
            .with_source(2, 5)
            .expect("swap z/rz")
            .with_source(0, 0)
            .expect("restore x");
        assert_eq!(remap.sources(), [0, 1, 5, 3, 4, 2]);
        assert!(remap.with_source(6, 0).is_none());
        assert!(remap.with_source(0, 6).is_none());
        assert!(remap.with_inverted(6, true).is_none());
    }

    #[test]
    fn remap_json_rejects_invalid_permutation_and_unknown_fields() {
        let invalid = r#"{"sources":[0,0,2,3,4,5],"invert":[false,false,false,false,false,false]}"#;
        assert!(serde_json::from_str::<AxisRemap>(invalid).is_err());

        let unknown =
            r#"{"sources":[0,1,2,3,4,5],"invert":[false,false,false,false,false,false],"extra":1}"#;
        assert!(serde_json::from_str::<AxisRemap>(unknown).is_err());

        let valid = AxisRemap::new([1, 0, 2, 3, 4, 5], [true, false, false, false, true, false])
            .expect("valid");
        let json = serde_json::to_string(&valid).expect("serialize");
        let parsed: AxisRemap = serde_json::from_str(&json).expect("deserialize");
        assert_eq!(parsed, valid);
    }

    #[test]
    fn wildcard_patterns_are_case_insensitive_and_use_the_basename() {
        assert!(pattern_matches("blender.exe", "Blender.EXE"));
        assert!(pattern_matches(
            "*.exe",
            r"C:\Program Files\Blender\blender.exe"
        ));
        assert!(pattern_matches("blend?r.*", "/usr/bin/blender.app"));
        assert!(pattern_matches("*", "anything"));
        assert!(pattern_matches("a*b*c", "AxxBxxC"));
        assert!(!pattern_matches("blender.exe", "blender"));
        assert!(!pattern_matches("a?c", "abbc"));
        assert!(!pattern_matches("*.exe", "blender.bat"));
    }

    #[test]
    fn resolve_prefers_first_application_match_then_active_fallback() {
        let store = sample_store();
        let (profile, reason) = store
            .resolve(Some("C:\\Program Files\\Blender\\blender.exe"))
            .expect("application match");
        assert_eq!(profile.name, "Blender");
        assert_eq!(reason, ResolveReason::Application);

        let (profile, reason) = store.resolve(Some("notepad.exe")).expect("manual fallback");
        assert_eq!(profile.name, "Default");
        assert_eq!(reason, ResolveReason::Manual);

        let (profile, reason) = store.resolve(None).expect("manual fallback");
        assert_eq!(profile.name, "Default");
        assert_eq!(reason, ResolveReason::Manual);
    }

    #[test]
    fn resolve_respects_precedence_and_auto_switch_toggle() {
        let mut store = sample_store();
        store.profiles.insert(
            0,
            Profile {
                name: "Any Exe".to_owned(),
                applications: vec!["*.exe".to_owned()],
                remap: AxisRemap::identity(),
            },
        );
        // First matching profile in list order wins.
        let (profile, _) = store.resolve(Some("blender.exe")).expect("match");
        assert_eq!(profile.name, "Any Exe");

        store.auto_switch = false;
        let (profile, reason) = store.resolve(Some("blender.exe")).expect("manual");
        assert_eq!(profile.name, "Default");
        assert_eq!(reason, ResolveReason::Manual);

        store.active = None;
        assert!(store.resolve(Some("blender.exe")).is_none());
    }

    #[test]
    fn validation_accepts_sample_store_and_rejects_bad_data() {
        let store = sample_store();
        assert_eq!(store.validate(), Ok(()));

        let mut duplicate_name = store.clone();
        duplicate_name.profiles[1].name = "blender".to_owned();
        assert_eq!(
            duplicate_name.validate(),
            Err(ProfileError::DuplicateName("blender".to_owned()))
        );

        let mut empty_name = store.clone();
        empty_name.profiles[0].name = "  ".to_owned();
        assert_eq!(empty_name.validate(), Err(ProfileError::EmptyName));

        let mut padded_name = store.clone();
        padded_name.profiles[0].name = " Blender".to_owned();
        assert!(matches!(
            padded_name.validate(),
            Err(ProfileError::InvalidName(_))
        ));

        let mut duplicate_pattern = store.clone();
        duplicate_pattern.profiles[1].applications = vec!["BLENDER.EXE".to_owned()];
        assert!(matches!(
            duplicate_pattern.validate(),
            Err(ProfileError::DuplicatePattern { .. })
        ));

        let mut path_pattern = store.clone();
        path_pattern.profiles[0].applications = vec!["C:\\blender.exe".to_owned()];
        assert!(matches!(
            path_pattern.validate(),
            Err(ProfileError::InvalidPattern { .. })
        ));

        let mut empty_pattern = store.clone();
        empty_pattern.profiles[0].applications = vec!["  ".to_owned()];
        assert!(matches!(
            empty_pattern.validate(),
            Err(ProfileError::InvalidPattern { .. })
        ));

        let mut long_pattern = store.clone();
        long_pattern.profiles[0].applications = vec!["x".repeat(MAX_PATTERN_LEN + 1)];
        assert!(matches!(
            long_pattern.validate(),
            Err(ProfileError::PatternTooLong { .. })
        ));

        let mut unknown_active = store.clone();
        unknown_active.active = Some("Missing".to_owned());
        assert_eq!(
            unknown_active.validate(),
            Err(ProfileError::UnknownActive("Missing".to_owned()))
        );

        let mut wrong_version = store.clone();
        wrong_version.version = 2;
        assert_eq!(
            wrong_version.validate(),
            Err(ProfileError::UnsupportedVersion(2))
        );

        let mut too_many = store;
        for index in 0..=MAX_PROFILES {
            too_many
                .profiles
                .push(Profile::new(format!("Extra {index}")));
        }
        assert!(matches!(
            too_many.validate(),
            Err(ProfileError::TooManyProfiles(_))
        ));
    }

    #[test]
    fn unique_name_appends_a_counter() {
        let store = sample_store();
        assert_eq!(store.unique_name("Game"), "Game");
        assert_eq!(store.unique_name("Blender"), "Blender 2");
        assert_eq!(store.unique_name("  "), "Profile");
    }

    #[test]
    fn unique_name_stays_within_length_limit() {
        let mut store = ProfileStore::default();
        let long = "x".repeat(MAX_PROFILE_NAME_LEN + 20);
        let first = store.unique_name(&long);
        assert_eq!(first.chars().count(), MAX_PROFILE_NAME_LEN);
        store.profiles.push(Profile::new(first.clone()));
        let second = store.unique_name(&long);
        assert!(second.chars().count() <= MAX_PROFILE_NAME_LEN, "{second:?}");
        assert_ne!(second, first);
        store.profiles.push(Profile::new(second.clone()));
        assert_eq!(store.validate(), Ok(()));

        // A long base ending in a space must not produce trailing whitespace
        // after truncation before a suffix is added.
        let mut spaced = ProfileStore::default();
        let base = format!("{} tail", "y".repeat(MAX_PROFILE_NAME_LEN - 1));
        let name = spaced.unique_name(&base);
        assert!(name.chars().count() <= MAX_PROFILE_NAME_LEN, "{name:?}");
        assert_eq!(name, name.trim());
        spaced.profiles.push(Profile::new(name.clone()));
        let with_suffix = spaced.unique_name(&base);
        assert!(with_suffix.chars().count() <= MAX_PROFILE_NAME_LEN);
        assert_eq!(with_suffix, with_suffix.trim());
        spaced.profiles.push(Profile::new(with_suffix));
        assert_eq!(spaced.validate(), Ok(()));
    }

    #[test]
    fn oversized_profiles_file_is_rejected_without_reading_it_all() {
        let dir = temp_dir("oversized");
        let path = dir.join("profiles.json");
        let file = std::fs::File::create(&path).expect("create oversized file");
        file.set_len(MAX_PROFILES_FILE_BYTES + 1)
            .expect("extend oversized file");
        drop(file);

        assert!(matches!(
            load_profiles(&path),
            Err(ProfileFileError::TooLarge { .. })
        ));
        assert!(matches!(
            load_profiles_or_default(&path),
            Err(ProfileFileError::TooLarge { .. })
        ));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn save_and_load_roundtrip_and_missing_file_defaults() {
        let dir = temp_dir("roundtrip");
        let path = dir.join("nested").join("profiles.json");
        assert_eq!(
            load_profiles_or_default(&path).expect("missing file defaults"),
            ProfileStore::default()
        );

        let store = sample_store();
        save_profiles(&path, &store).expect("save profiles");
        assert_eq!(load_profiles(&path).expect("load profiles"), store);
        assert_eq!(
            load_profiles_or_default(&path).expect("load existing"),
            store
        );
        assert!(!dir.join("nested").join("profiles.json.tmp").exists());
        let text = std::fs::read_to_string(&path).expect("read json");
        assert!(!text.contains("\"schema\""));
        assert!(text.contains("\"version\": 1"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn invalid_files_are_rejected_and_bad_save_writes_nothing() {
        let dir = temp_dir("invalid");
        let path = dir.join("profiles.json");
        assert!(matches!(
            load_profiles(&path),
            Err(ProfileFileError::Read { .. })
        ));

        std::fs::write(&path, "{ not json").expect("write garbage");
        assert!(matches!(
            load_profiles(&path),
            Err(ProfileFileError::Json { .. })
        ));

        let mut store = sample_store();
        store.version = 9;
        std::fs::write(&path, "keep me").expect("write sentinel");
        assert!(matches!(
            save_profiles(&path, &store),
            Err(ProfileFileError::Invalid { .. })
        ));
        assert_eq!(
            std::fs::read_to_string(&path).expect("read sentinel"),
            "keep me"
        );
        assert!(!dir.join("profiles.json.tmp").exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn bad_store_json_is_rejected_on_load() {
        let dir = temp_dir("badstore");
        let path = dir.join("profiles.json");
        std::fs::write(
            &path,
            r#"{"version":1,"auto_switch":true,"active":"Nope","profiles":[]}"#,
        )
        .expect("write bad store");
        assert!(matches!(
            load_profiles(&path),
            Err(ProfileFileError::Invalid {
                source: ProfileError::UnknownActive(_),
                ..
            })
        ));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn default_path_has_expected_file_name() {
        let path = default_profiles_path();
        assert_eq!(
            path.file_name().and_then(|name| name.to_str()),
            Some("profiles.json")
        );
    }
}
