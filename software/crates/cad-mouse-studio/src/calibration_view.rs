//! Device & Calibration tab: read-only `CADM v1` device status, calibration
//! backup and confirmed restore / fresh-calibration workflows.
//!
//! All mutating commands (`CAL STAGE ...`, `CAL START`) are sent exclusively as
//! [`CadmRequest::Confirmed`] after an explicit checkbox confirmation in a modal
//! dialog (and, for restore, after a fresh `CAL STATUS` identity re-check).
//! Read-only queries use [`CadmRequest::Read`] and are safe to run on connect.

use std::fs;
use std::io;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use cad_mouse_core::proto::{Command, MAX_STAGED_CALIBRATION_BYTES};
use cad_mouse_core::proto_calibration::{
    RestorePlan, assemble_backup, build_backup_requests, build_restore_plan, crc32,
};
use cad_mouse_core::proto_client::{
    CalReadReply, CalStatusReply, InfoReply, Reply, StatusReply, parse_cal_read, parse_cal_status,
    parse_info, parse_status,
};
use eframe::egui::{self, Color32, RichText};
use thiserror::Error;

use crate::serial_view::SerialPanel;
use crate::serial_worker::{CadmEvent, CadmRequest};

const MAX_IMAGE_BYTES: usize = MAX_STAGED_CALIBRATION_BYTES as usize;

const COLOR_OK: Color32 = Color32::from_rgb(80, 190, 110);
const COLOR_WARN: Color32 = Color32::from_rgb(235, 170, 70);
const COLOR_ERROR: Color32 = Color32::from_rgb(235, 95, 80);

const DISCONNECT_STAGE_WARNING: &str = "The serial port disconnected while a calibration restore staging session may have been active. The staging file can remain on the device until its 30 s idle timeout; reconnect, wait for it to expire (or reset the device), and do not retry the restore until then.";

// ---------------------------------------------------------------------------
// Pure backup / validation / preview helpers (unit-tested without hardware)
// ---------------------------------------------------------------------------

/// Identity of the device's `/calibration.bin` as reported by `CAL STATUS`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CalibrationIdentity {
    pub present: bool,
    pub bytes: u32,
    pub crc32: u32,
}

impl CalibrationIdentity {
    /// Normalizes `CAL STATUS` fields: absent files compare as `(0, 0)`.
    pub fn from_status(status: &CalStatusReply) -> Self {
        if status.present {
            Self {
                present: true,
                bytes: status.bytes,
                crc32: status.crc32,
            }
        } else {
            Self {
                present: false,
                bytes: 0,
                crc32: 0,
            }
        }
    }

    pub fn from_bytes(bytes: &[u8]) -> Self {
        Self {
            present: true,
            bytes: bytes.len() as u32,
            crc32: crc32(bytes),
        }
    }
}

/// Byte-level difference between the cached current calibration and a backup
/// file chosen for restore.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ByteDiff {
    /// Number of overlapping bytes compared (`min(current.len(), file.len())`).
    pub compared_bytes: usize,
    /// Overlapping bytes whose values differ.
    pub differing_bytes: usize,
    /// Offset of the first differing overlapping byte, if any.
    pub first_difference: Option<usize>,
    /// `file.len() - current.len()` in bytes.
    pub size_delta: i64,
}

impl ByteDiff {
    pub fn summary(&self) -> String {
        let mut parts = vec![format!(
            "{} of {} compared byte(s) differ",
            self.differing_bytes, self.compared_bytes
        )];
        if let Some(offset) = self.first_difference {
            parts.push(format!("first difference at offset {offset}"));
        }
        if self.size_delta != 0 {
            parts.push(format!(
                "size delta {:+} byte(s) (file - device)",
                self.size_delta
            ));
        }
        parts.join("; ")
    }

    pub fn identical(&self) -> bool {
        self.differing_bytes == 0 && self.size_delta == 0
    }
}

/// Compares overlapping bytes of the cached current image and a restore file.
pub fn diff_bytes(current: &[u8], file: &[u8]) -> ByteDiff {
    let compared_bytes = current.len().min(file.len());
    let mut differing_bytes = 0usize;
    let mut first_difference = None;
    for index in 0..compared_bytes {
        if current[index] != file[index] {
            differing_bytes += 1;
            if first_difference.is_none() {
                first_difference = Some(index);
            }
        }
    }
    ByteDiff {
        compared_bytes,
        differing_bytes,
        first_difference,
        size_delta: file.len() as i64 - current.len() as i64,
    }
}

/// Preview of what restoring a local backup would change on the device.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RestorePreview {
    pub file_bytes: u32,
    pub file_crc32: u32,
    pub device: CalibrationIdentity,
    /// `file_bytes - device.bytes`.
    pub size_delta: i64,
    /// True when the device has a calibration and its CRC-32 equals the file's.
    pub crc_equal: bool,
    /// Present only when the current device bytes are cached and still match
    /// the identity reported by the fresh `CAL STATUS` reply.
    pub byte_diff: Option<ByteDiff>,
}

impl RestorePreview {
    /// True when writing the file would replace the device calibration with
    /// identical bytes (nothing to do).
    pub fn identical(&self) -> bool {
        self.device.present
            && self.file_bytes == self.device.bytes
            && self.file_crc32 == self.device.crc32
    }
}

/// Builds the restore comparison from a locally validated file, a fresh
/// `CAL STATUS` reply and optionally cached current bytes.
pub fn build_restore_preview(
    file: &[u8],
    device_status: &CalStatusReply,
    cached_current: Option<&[u8]>,
) -> RestorePreview {
    let device = CalibrationIdentity::from_status(device_status);
    let file_bytes = file.len() as u32;
    let file_crc32 = crc32(file);
    let byte_diff = cached_current.and_then(|cached| {
        (CalibrationIdentity::from_bytes(cached) == device).then(|| diff_bytes(cached, file))
    });
    RestorePreview {
        file_bytes,
        file_crc32,
        device,
        size_delta: i64::from(file_bytes) - i64::from(device.bytes),
        crc_equal: device.present && file_crc32 == device.crc32,
        byte_diff,
    }
}

/// Errors from backup file / sidecar validation and saving.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum BackupError {
    #[error("enter a calibration backup file path")]
    EmptyPath,
    #[error("calibration image is empty")]
    EmptyImage,
    #[error("calibration image is {size} bytes; maximum is {max} bytes")]
    TooLarge { size: u64, max: u32 },
    #[error("I/O error for {path}: {message}")]
    Io { path: String, message: String },
    #[error("refusing to overwrite existing file: {path}")]
    AlreadyExists { path: String },
    #[error("CRC-32 sidecar not found: {path}")]
    MissingSidecar { path: String },
    #[error("invalid CRC-32 sidecar {path}: expected 'CRC32 <8 uppercase hex>'")]
    InvalidSidecar { path: String },
    #[error("sidecar CRC-32 {expected:08X} does not match image CRC-32 {actual:08X}")]
    CrcMismatch { expected: u32, actual: u32 },
}

/// A backup loaded from disk together with its verified sidecar checksum.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LoadedBackup {
    pub path: PathBuf,
    pub sidecar: PathBuf,
    pub bytes: Vec<u8>,
    pub crc32: u32,
}

/// A backup successfully written to disk.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SavedBackup {
    pub image_path: PathBuf,
    pub sidecar_path: PathBuf,
    pub bytes: u32,
    pub crc32: u32,
}

/// Sidecar path: `<image path>.crc32`, e.g. `backups/cal.bin.crc32`.
pub fn sidecar_path(image_path: &Path) -> PathBuf {
    let mut text = image_path.as_os_str().to_os_string();
    text.push(".crc32");
    PathBuf::from(text)
}

/// Formats the sidecar body: `CRC32 <8 uppercase hex>\n`.
pub fn format_sidecar(crc: u32) -> String {
    format!("CRC32 {crc:08X}\n")
}

/// Strictly parses the sidecar body. Only `CRC32 <8 uppercase hex>` with an
/// optional trailing newline (LF or CRLF) is accepted.
pub fn parse_sidecar(text: &str) -> Result<u32, &'static str> {
    let line = if let Some(stripped) = text.strip_suffix("\r\n") {
        stripped
    } else if let Some(stripped) = text.strip_suffix('\n') {
        stripped
    } else {
        text
    };
    let Some(hex) = line.strip_prefix("CRC32 ") else {
        return Err("missing 'CRC32 ' prefix");
    };
    if hex.len() != 8 {
        return Err("CRC-32 must be exactly 8 hex digits");
    }
    if !hex
        .bytes()
        .all(|byte| byte.is_ascii_digit() || (b'A'..=b'F').contains(&byte))
    {
        return Err("CRC-32 must use uppercase hex digits");
    }
    u32::from_str_radix(hex, 16).map_err(|_| "invalid CRC-32 value")
}

fn validate_image(image: &[u8]) -> Result<u32, BackupError> {
    if image.is_empty() {
        return Err(BackupError::EmptyImage);
    }
    if image.len() > MAX_IMAGE_BYTES {
        return Err(BackupError::TooLarge {
            size: image.len() as u64,
            max: MAX_STAGED_CALIBRATION_BYTES,
        });
    }
    Ok(crc32(image))
}

fn io_error(path: &Path, error: io::Error) -> BackupError {
    BackupError::Io {
        path: path.display().to_string(),
        message: error.to_string(),
    }
}

/// Maximum accepted sidecar file size (`CRC32 XXXXXXXX\n` is 15 bytes).
const MAX_SIDECAR_BYTES: u64 = 64;

/// True when the target image or its sidecar already exists. This is only a
/// quick check for the UI; `save_backup` itself opens both files with
/// `create_new` so a racing file can never be overwritten.
pub fn backup_target_exists(image_path: &Path) -> bool {
    image_path.exists() || sidecar_path(image_path).exists()
}

/// Creates a new file (failing with [`BackupError::AlreadyExists`] if it
/// already exists), writes `bytes`, flushes and syncs it. A partially written
/// file is removed on error.
fn write_new_file(path: &Path, bytes: &[u8]) -> Result<(), BackupError> {
    use std::io::Write;

    let mut file = match fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(path)
    {
        Ok(file) => file,
        Err(error) if error.kind() == io::ErrorKind::AlreadyExists => {
            return Err(BackupError::AlreadyExists {
                path: path.display().to_string(),
            });
        }
        Err(error) => return Err(io_error(path, error)),
    };
    if let Err(error) = file
        .write_all(bytes)
        .and_then(|()| file.flush())
        .and_then(|()| file.sync_all())
    {
        drop(file);
        let _ = fs::remove_file(path);
        return Err(io_error(path, error));
    }
    Ok(())
}

/// Writes a verified backup image and its `.crc32` sidecar. Both files are
/// created with `create_new`, so existing files are never overwritten even if
/// they appear after the UI check. A failed sidecar write removes the new image
/// (and any partial sidecar) again.
pub fn save_backup(image_path: &Path, image: &[u8]) -> Result<SavedBackup, BackupError> {
    if image_path.as_os_str().is_empty() {
        return Err(BackupError::EmptyPath);
    }
    let crc = validate_image(image)?;
    let sidecar = sidecar_path(image_path);
    if let Some(parent) = image_path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent).map_err(|error| io_error(parent, error))?;
    }
    write_new_file(image_path, image)?;
    if let Err(error) = write_new_file(&sidecar, format_sidecar(crc).as_bytes()) {
        let _ = fs::remove_file(image_path);
        return Err(error);
    }
    Ok(SavedBackup {
        image_path: image_path.to_path_buf(),
        sidecar_path: sidecar,
        bytes: image.len() as u32,
        crc32: crc,
    })
}

fn read_backup_image(path: &Path) -> Result<Vec<u8>, BackupError> {
    use std::io::Read;

    let file = match fs::File::open(path) {
        Ok(file) => file,
        Err(error) => return Err(io_error(path, error)),
    };
    let metadata = file.metadata().map_err(|error| io_error(path, error))?;
    if metadata.len() > MAX_IMAGE_BYTES as u64 {
        return Err(BackupError::TooLarge {
            size: metadata.len(),
            max: MAX_STAGED_CALIBRATION_BYTES,
        });
    }
    let mut bytes = Vec::with_capacity(metadata.len().min(64 * 1024) as usize);
    file.take((MAX_IMAGE_BYTES as u64).saturating_add(1))
        .read_to_end(&mut bytes)
        .map_err(|error| io_error(path, error))?;
    if bytes.len() > MAX_IMAGE_BYTES {
        return Err(BackupError::TooLarge {
            size: bytes.len() as u64,
            max: MAX_STAGED_CALIBRATION_BYTES,
        });
    }
    Ok(bytes)
}

/// Loads a backup image, validates its size and requires a matching strict
/// `.crc32` sidecar. Both reads are bounded (image: `MAX_IMAGE_BYTES`,
/// sidecar: 64 bytes).
pub fn load_backup(image_path: &Path) -> Result<LoadedBackup, BackupError> {
    use std::io::Read;

    if image_path.as_os_str().is_empty() {
        return Err(BackupError::EmptyPath);
    }
    let bytes = read_backup_image(image_path)?;
    let actual = validate_image(&bytes)?;
    let sidecar = sidecar_path(image_path);
    let sidecar_file = match fs::File::open(&sidecar) {
        Ok(file) => file,
        Err(error) if error.kind() == io::ErrorKind::NotFound => {
            return Err(BackupError::MissingSidecar {
                path: sidecar.display().to_string(),
            });
        }
        Err(error) => return Err(io_error(&sidecar, error)),
    };
    let mut sidecar_bytes = Vec::new();
    sidecar_file
        .take(MAX_SIDECAR_BYTES + 1)
        .read_to_end(&mut sidecar_bytes)
        .map_err(|error| io_error(&sidecar, error))?;
    if sidecar_bytes.len() as u64 > MAX_SIDECAR_BYTES {
        return Err(BackupError::InvalidSidecar {
            path: sidecar.display().to_string(),
        });
    }
    let sidecar_text =
        std::str::from_utf8(&sidecar_bytes).map_err(|_| BackupError::InvalidSidecar {
            path: sidecar.display().to_string(),
        })?;
    let expected = parse_sidecar(sidecar_text).map_err(|_| BackupError::InvalidSidecar {
        path: sidecar.display().to_string(),
    })?;
    if expected != actual {
        return Err(BackupError::CrcMismatch { expected, actual });
    }
    Ok(LoadedBackup {
        path: image_path.to_path_buf(),
        sidecar,
        bytes,
        crc32: actual,
    })
}

// ---------------------------------------------------------------------------
// Operation state machine
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FailureKind {
    DeviceError,
    Rejected,
    WriteFailed,
    Timeout,
    ProtocolViolation,
    Cancelled,
}

enum Terminal {
    Reply(Reply),
    Failure { message: String, kind: FailureKind },
}

fn device_error_text(error: &cad_mouse_core::proto_client::DeviceError) -> String {
    if error.detail.is_empty() {
        error.code.clone()
    } else {
        format!("{} ({})", error.code, error.detail)
    }
}

/// Classifies a terminal CADM outcome and checks that a reply matches the
/// command the current operation is waiting for.
fn classify_event(event: CadmEvent, expected: &Command) -> Terminal {
    let failure = |message: String, kind: FailureKind| Terminal::Failure { message, kind };
    match event {
        CadmEvent::Reply { reply, .. } => {
            if reply.command == *expected {
                Terminal::Reply(reply)
            } else {
                failure(
                    format!(
                        "unexpected reply for {} while waiting for {}",
                        reply.command.name(),
                        expected.name()
                    ),
                    FailureKind::ProtocolViolation,
                )
            }
        }
        CadmEvent::DeviceError { error, .. } => failure(
            format!("device error: {}", device_error_text(&error)),
            FailureKind::DeviceError,
        ),
        CadmEvent::Rejected { command, reason } => failure(
            format!("{} was not sent: {reason}", command.name()),
            FailureKind::Rejected,
        ),
        CadmEvent::WriteFailed { command, reason } => failure(
            format!("could not write {}: {reason}", command.name()),
            FailureKind::WriteFailed,
        ),
        CadmEvent::Timeout {
            request,
            elapsed_ms,
        } => failure(
            format!("{} timed out after {elapsed_ms} ms", request.command.name()),
            FailureKind::Timeout,
        ),
        CadmEvent::ProtocolViolation(message) => failure(
            format!("protocol violation: {message}"),
            FailureKind::ProtocolViolation,
        ),
        CadmEvent::Cancelled { request, reason } => failure(
            format!("{} was cancelled: {reason}", request.command.name()),
            FailureKind::Cancelled,
        ),
        CadmEvent::FrameError(error) => failure(
            format!("frame error: {}", device_error_text(&error)),
            FailureKind::DeviceError,
        ),
        CadmEvent::InvalidFrame(message) => failure(
            format!("invalid frame: {message}"),
            FailureKind::ProtocolViolation,
        ),
        CadmEvent::UnexpectedReply { seq, .. } => failure(
            format!("unexpected reply for sequence {seq}"),
            FailureKind::ProtocolViolation,
        ),
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RefreshStep {
    Info,
    Status,
    CalStatus,
}

impl RefreshStep {
    fn command(self) -> Command {
        match self {
            Self::Info => Command::Info,
            Self::Status => Command::Status,
            Self::CalStatus => Command::CalStatus,
        }
    }

    fn label(self) -> &'static str {
        match self {
            Self::Info => "INFO",
            Self::Status => "STATUS",
            Self::CalStatus => "CAL STATUS",
        }
    }
}

struct RefreshOp {
    step: RefreshStep,
    /// True for the follow-up refresh after a confirmed mutation: success must
    /// not overwrite the mutation result message, and a read failure is only a
    /// warning instead of turning the mutation into a failure.
    preserve_message: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BackupPhase {
    Status,
    Read,
}

struct BackupOp {
    path: PathBuf,
    phase: BackupPhase,
    requests: Vec<Command>,
    chunks: Vec<CalReadReply>,
    index: usize,
    total_bytes: u32,
    expected_crc: u32,
    cancel_requested: bool,
}

impl BackupOp {
    fn bytes_read(&self) -> usize {
        self.chunks.iter().map(|chunk| chunk.data.len()).sum()
    }
}

struct PreviewRestoreOp {
    file: LoadedBackup,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RestorePhase {
    RecheckStatus,
    Begin,
    Write { index: usize },
    Commit,
    Abort,
}

struct RestoreOp {
    image: Vec<u8>,
    preview_identity: CalibrationIdentity,
    plan: RestorePlan,
    phase: RestorePhase,
    /// When set, the Abort phase is cleaning up after an error; otherwise it
    /// is cleaning up after a user cancellation.
    after_error: Option<String>,
    /// True when COMMIT may have reached the device but no valid outcome was
    /// observed (timeout/cancel/protocol/write failure). Abort completion then
    /// must not claim the previous calibration is still in use.
    commit_outcome_uncertain: bool,
    cancel_requested: bool,
}

impl RestoreOp {
    fn writes(&self) -> usize {
        self.plan.commands.len().saturating_sub(2)
    }

    fn expected_command(&self) -> Command {
        match self.phase {
            RestorePhase::RecheckStatus => Command::CalStatus,
            RestorePhase::Begin => self.plan.commands[0].clone(),
            RestorePhase::Write { index } => self.plan.commands[1 + index].clone(),
            RestorePhase::Commit => self
                .plan
                .commands
                .last()
                .cloned()
                .unwrap_or(Command::CalStageCommit),
            RestorePhase::Abort => Command::CalStageAbort,
        }
    }

    fn progress(&self) -> (f32, String, bool) {
        let writes = self.writes().max(1);
        match self.phase {
            RestorePhase::RecheckStatus => (
                0.0,
                "Restore: re-checking device calibration identity (CAL STATUS) before any write..."
                    .to_owned(),
                true,
            ),
            RestorePhase::Begin => (
                0.0,
                "Restore: starting staging session (CAL STAGE BEGIN)...".to_owned(),
                true,
            ),
            RestorePhase::Write { index } => (
                index as f32 / writes as f32,
                format!(
                    "Restore: writing chunk {}/{} (CAL STAGE WRITE)...",
                    index + 1,
                    writes
                ),
                false,
            ),
            RestorePhase::Commit => (
                1.0,
                "Restore: committing staged calibration (CAL STAGE COMMIT)...".to_owned(),
                true,
            ),
            RestorePhase::Abort => (
                1.0,
                if self.after_error.is_some() {
                    "Restore: aborting staging after an error (CAL STAGE ABORT)...".to_owned()
                } else {
                    "Restore: aborting staging after cancellation (CAL STAGE ABORT)...".to_owned()
                },
                true,
            ),
        }
    }
}

struct CalStartOp;

enum Operation {
    Refresh(RefreshOp),
    Backup(BackupOp),
    PreviewRestore(PreviewRestoreOp),
    Restore(RestoreOp),
    CalStart(CalStartOp),
}

impl Operation {
    /// True once a mutating request may have created a staging session on the
    /// device, so a disconnect must warn that the stage can remain active.
    fn may_have_active_stage(&self) -> bool {
        matches!(self, Self::Restore(op) if op.phase != RestorePhase::RecheckStatus)
    }
}

#[derive(Debug, Clone)]
struct RestorePreviewState {
    file: LoadedBackup,
    preview: RestorePreview,
}

fn default_backup_path() -> String {
    let millis = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|duration| duration.as_millis())
        .unwrap_or(0);
    format!("backups/calibration_{millis}.bin")
}

fn describe_identity(identity: CalibrationIdentity) -> String {
    if identity.present {
        format!("{} byte(s), CRC32 {:08X}", identity.bytes, identity.crc32)
    } else {
        "no calibration file (absent)".to_owned()
    }
}

#[derive(Default)]
struct UiActions {
    refresh: bool,
    dismiss_warning: bool,
    backup: bool,
    cancel_operation: bool,
    preview_restore: bool,
    review_restore: bool,
    open_cal_start: bool,
}

/// Device & Calibration page state.
pub struct CalibrationPanel {
    simulated: bool,
    connected: bool,
    connected_generation: u64,
    port_label: Option<String>,

    info: Option<InfoReply>,
    status: Option<StatusReply>,
    cal_status: Option<CalStatusReply>,
    cached_current: Option<Vec<u8>>,
    preview: Option<RestorePreviewState>,

    backup_path: String,
    restore_path: String,
    last_backup: Option<SavedBackup>,

    status_message: String,
    last_error: Option<String>,
    diagnostic: Option<String>,
    warning: Option<String>,

    op: Option<Operation>,
    confirm_restore_open: bool,
    confirm_restore_checked: bool,
    confirm_cal_start_open: bool,
    confirm_cal_start_checked: bool,
}

impl CalibrationPanel {
    pub fn new() -> Self {
        Self {
            simulated: false,
            connected: false,
            connected_generation: 0,
            port_label: None,
            info: None,
            status: None,
            cal_status: None,
            cached_current: None,
            preview: None,
            backup_path: default_backup_path(),
            restore_path: String::new(),
            last_backup: None,
            status_message: "Not connected. Connect the mouse's serial port to read device status."
                .to_owned(),
            last_error: None,
            diagnostic: None,
            warning: None,
            op: None,
            confirm_restore_open: false,
            confirm_restore_checked: false,
            confirm_cal_start_open: false,
            confirm_cal_start_checked: false,
        }
    }

    /// True while a CADM operation is in flight (drives 33 ms repaints).
    pub fn wants_repaint(&self) -> bool {
        self.op.is_some()
    }

    /// App-wide logic tick: synchronizes connection state and drives the
    /// current CADM operation from typed worker events.
    pub fn tick(&mut self, serial: &mut SerialPanel) {
        let connected = serial.is_connected();
        let generation = serial.connection_generation();
        self.simulated = serial.is_simulated();
        self.sync_connection(serial, connected, generation);
        let events = serial.drain_cadm_events();
        if !self.connected {
            return;
        }
        for event in events {
            self.handle_event(serial, event);
        }
    }

    fn sync_connection(&mut self, serial: &mut SerialPanel, connected: bool, generation: u64) {
        if !connected {
            if self.connected || self.op.is_some() {
                let stage = self
                    .op
                    .as_ref()
                    .is_some_and(Operation::may_have_active_stage);
                self.reset_state(false);
                if stage {
                    self.warning = Some(DISCONNECT_STAGE_WARNING.to_owned());
                    self.status_message =
                        "Serial port disconnected during an active calibration restore stage."
                            .to_owned();
                }
            }
            self.connected = false;
            self.port_label = None;
            self.connected_generation = generation;
            return;
        }
        if !self.connected || generation != self.connected_generation {
            let stage = self
                .op
                .as_ref()
                .is_some_and(Operation::may_have_active_stage);
            let port_label = serial.connected_port_label();
            self.reset_state(true);
            if stage {
                self.warning = Some(DISCONNECT_STAGE_WARNING.to_owned());
                self.status_message =
                    "Serial connection changed during an active calibration restore stage."
                        .to_owned();
            }
            self.connected = true;
            self.connected_generation = generation;
            self.port_label = port_label;
            self.start_refresh(serial, false);
        } else {
            self.port_label = serial.connected_port_label();
        }
    }

    fn reset_state(&mut self, connected: bool) {
        self.info = None;
        self.status = None;
        self.cal_status = None;
        self.cached_current = None;
        self.preview = None;
        self.last_backup = None;
        self.op = None;
        self.diagnostic = None;
        self.confirm_restore_open = false;
        self.confirm_restore_checked = false;
        self.confirm_cal_start_open = false;
        self.confirm_cal_start_checked = false;
        self.last_error = None;
        self.status_message = if connected {
            "Connected. Reading device status (INFO, STATUS, CAL STATUS)...".to_owned()
        } else {
            "Not connected.".to_owned()
        };
    }

    fn clear_preview(&mut self) {
        self.preview = None;
        self.confirm_restore_open = false;
        self.confirm_restore_checked = false;
    }

    /// Applies a fresh `CAL STATUS` reply to the display and invalidates
    /// cached current bytes / restore preview when the device identity changed.
    fn apply_cal_status(&mut self, status: &CalStatusReply) -> bool {
        let identity = CalibrationIdentity::from_status(status);
        self.cal_status = Some(status.clone());
        let cache_stale = self
            .cached_current
            .as_ref()
            .is_some_and(|cached| CalibrationIdentity::from_bytes(cached) != identity);
        if cache_stale {
            self.cached_current = None;
        }
        let preview_stale = self
            .preview
            .as_ref()
            .is_some_and(|preview| preview.preview.device != identity);
        if preview_stale {
            self.clear_preview();
        }
        preview_stale
    }

    fn enhance_preview_byte_diff(&mut self) {
        let Some(cached) = self.cached_current.as_deref() else {
            return;
        };
        let identity = CalibrationIdentity::from_bytes(cached);
        if let Some(preview) = self.preview.as_mut()
            && preview.preview.device == identity
        {
            preview.preview.byte_diff = Some(diff_bytes(cached, &preview.file.bytes));
        }
    }

    fn finish_success(&mut self, message: impl Into<String>) {
        self.op = None;
        self.last_error = None;
        self.status_message = message.into();
    }

    fn finish_cancelled(&mut self, message: impl Into<String>) {
        self.op = None;
        self.last_error = None;
        self.status_message = message.into();
    }

    fn finish_error(&mut self, message: impl Into<String>) {
        self.op = None;
        self.status_message = "Operation failed; see error detail.".to_owned();
        self.last_error = Some(message.into());
    }

    fn has_capability(&self, capability: &str) -> bool {
        self.info
            .as_ref()
            .is_some_and(|info| info.caps.iter().any(|cap| cap == capability))
    }

    fn supports_backup(&self) -> bool {
        self.has_capability("cal_status") && self.has_capability("cal_read")
    }

    fn supports_restore_preview(&self) -> bool {
        self.has_capability("cal_status")
    }

    fn supports_restore(&self) -> bool {
        self.supports_restore_preview() && self.has_capability("cal_stage")
    }

    fn supports_cal_start(&self) -> bool {
        self.has_capability("cal_start")
    }

    fn capability_requirement_text(&self, workflow: &str, required: &[&str]) -> Option<String> {
        if self.info.is_none() {
            return Some(format!(
                "{workflow} is disabled until INFO reports the device capabilities."
            ));
        }
        let missing: Vec<&str> = required
            .iter()
            .copied()
            .filter(|capability| !self.has_capability(capability))
            .collect();
        if missing.is_empty() {
            None
        } else {
            Some(format!(
                "{workflow} is not supported by this device: INFO caps is missing {}.",
                missing.join(", ")
            ))
        }
    }

    fn start_refresh(&mut self, serial: &mut SerialPanel, preserve_message: bool) -> bool {
        if !self.connected || self.op.is_some() {
            return false;
        }
        if !preserve_message {
            self.last_error = None;
            self.diagnostic = None;
            self.status_message = "Reading device info (INFO)...".to_owned();
        }
        self.op = Some(Operation::Refresh(RefreshOp {
            step: RefreshStep::Info,
            preserve_message,
        }));
        serial.send_cadm(CadmRequest::Read(Command::Info));
        true
    }

    fn refresh_failed(&mut self, op: RefreshOp, message: String) {
        self.clear_preview();
        if op.preserve_message {
            self.finish_preserved_refresh_message(false);
            self.warning = Some(format!("Follow-up device status refresh failed: {message}"));
        } else {
            self.last_error = Some(format!("Device status refresh failed: {message}"));
            self.status_message = "Device status refresh failed.".to_owned();
        }
    }

    /// Replaces the pending "refreshing..." wording in the status message of a
    /// follow-up refresh (started after a restore commit or an accepted
    /// `CAL START`) once that refresh succeeds or fails.
    fn finish_preserved_refresh_message(&mut self, refreshed: bool) {
        const PENDING: [(&str, &str, &str); 2] = [
            (
                " Refreshing device status...",
                " Device status refreshed.",
                " Device status refresh failed.",
            ),
            (
                "; device status is being refreshed.",
                "; device status refreshed.",
                "; device status refresh failed.",
            ),
        ];
        for (pending, ok, failed) in PENDING {
            if let Some(base) = self.status_message.strip_suffix(pending) {
                let suffix = if refreshed { ok } else { failed };
                self.status_message = format!("{base}{suffix}");
                break;
            }
        }
    }

    fn start_backup(&mut self, serial: &mut SerialPanel) {
        if self.op.is_some() {
            return;
        }
        if !self.connected {
            self.last_error =
                Some("Connect to the device before backing up its calibration.".to_owned());
            return;
        }
        if let Some(reason) =
            self.capability_requirement_text("Calibration backup", &["cal_status", "cal_read"])
        {
            self.last_error = Some(reason);
            self.status_message = "Backup not started.".to_owned();
            return;
        }
        let path_text = self.backup_path.trim();
        if path_text.is_empty() {
            self.last_error = Some("Enter a backup file path first.".to_owned());
            self.status_message = "Backup not started.".to_owned();
            return;
        }
        let path = PathBuf::from(path_text);
        if backup_target_exists(&path) {
            self.last_error = Some(format!(
                "Backup target already exists ({}); choose a new path so existing backups are not overwritten.",
                path.display()
            ));
            self.status_message = "Backup not started.".to_owned();
            return;
        }
        self.last_error = None;
        self.diagnostic = None;
        self.status_message = "Backup: reading calibration status (CAL STATUS)...".to_owned();
        self.op = Some(Operation::Backup(BackupOp {
            path,
            phase: BackupPhase::Status,
            requests: Vec::new(),
            chunks: Vec::new(),
            index: 0,
            total_bytes: 0,
            expected_crc: 0,
            cancel_requested: false,
        }));
        serial.send_cadm(CadmRequest::Read(Command::CalStatus));
    }

    fn start_preview_restore(&mut self, serial: &mut SerialPanel) {
        if self.op.is_some() {
            return;
        }
        if !self.connected {
            self.last_error = Some(
                "Connect to the device before validating a restore against CAL STATUS.".to_owned(),
            );
            return;
        }
        if let Some(reason) = self.capability_requirement_text("Restore preview", &["cal_status"]) {
            self.last_error = Some(reason);
            self.status_message = "Restore preview not started.".to_owned();
            return;
        }
        let path_text = self.restore_path.trim();
        if path_text.is_empty() {
            self.last_error = Some("Enter a calibration backup file path first.".to_owned());
            self.status_message = "Restore preview not started.".to_owned();
            return;
        }
        let file = match load_backup(Path::new(path_text)) {
            Ok(file) => file,
            Err(error) => {
                self.clear_preview();
                self.last_error = Some(format!("Restore file rejected: {error}"));
                self.status_message =
                    "Restore file validation failed; no device commands were sent.".to_owned();
                return;
            }
        };
        self.clear_preview();
        self.last_error = None;
        self.diagnostic = None;
        self.status_message =
            "Restore file validated locally; reading device calibration status (CAL STATUS)..."
                .to_owned();
        self.op = Some(Operation::PreviewRestore(PreviewRestoreOp { file }));
        serial.send_cadm(CadmRequest::Read(Command::CalStatus));
    }

    fn start_confirmed_restore(&mut self, serial: &mut SerialPanel) {
        self.confirm_restore_open = false;
        self.confirm_restore_checked = false;
        if self.op.is_some() {
            return;
        }
        if !self.connected {
            self.last_error = Some("Serial port is not connected; nothing was written.".to_owned());
            return;
        }
        if let Some(reason) =
            self.capability_requirement_text("Calibration restore", &["cal_status", "cal_stage"])
        {
            self.last_error = Some(reason);
            return;
        }
        let Some(state) = self.preview.take() else {
            self.last_error = Some(
                "No validated restore preview is available; validate the file again.".to_owned(),
            );
            return;
        };
        let plan = match build_restore_plan(&state.file.bytes) {
            Ok(plan) => plan,
            Err(error) => {
                self.finish_error(format!(
                    "Restore plan could not be built: {error}. Nothing was written."
                ));
                return;
            }
        };
        let op = RestoreOp {
            image: state.file.bytes,
            preview_identity: state.preview.device,
            plan,
            phase: RestorePhase::RecheckStatus,
            after_error: None,
            commit_outcome_uncertain: false,
            cancel_requested: false,
        };
        self.last_error = None;
        self.diagnostic = None;
        self.status_message =
            "Restore: re-checking device calibration identity (CAL STATUS) before any write..."
                .to_owned();
        self.op = Some(Operation::Restore(op));
        serial.send_cadm(CadmRequest::Read(Command::CalStatus));
    }

    fn start_confirmed_cal_start(&mut self, serial: &mut SerialPanel) {
        self.confirm_cal_start_open = false;
        self.confirm_cal_start_checked = false;
        if self.op.is_some() {
            return;
        }
        if !self.connected {
            self.last_error =
                Some("Serial port is not connected; CAL START was not sent.".to_owned());
            return;
        }
        if let Some(reason) = self.capability_requirement_text("Fresh calibration", &["cal_start"])
        {
            self.last_error = Some(reason);
            return;
        }
        self.last_error = None;
        self.diagnostic = None;
        self.status_message = "CAL START: requesting fresh on-device calibration...".to_owned();
        self.op = Some(Operation::CalStart(CalStartOp));
        serial.send_cadm(CadmRequest::Confirmed(Command::CalStart));
    }

    fn request_cancel(&mut self) {
        let Some(op) = self.op.as_mut() else {
            return;
        };
        match op {
            Operation::Backup(op) => {
                if !op.cancel_requested {
                    op.cancel_requested = true;
                    self.status_message =
                        "Cancelling backup after the current request completes; no file will be saved."
                            .to_owned();
                }
            }
            Operation::Restore(op) if !op.cancel_requested && op.phase != RestorePhase::Abort => {
                op.cancel_requested = true;
                self.status_message = match op.phase {
                    RestorePhase::RecheckStatus => {
                        "Cancel requested before any mutating command; cancelling after the pending CAL STATUS reply."
                            .to_owned()
                    }
                    RestorePhase::Begin | RestorePhase::Write { .. } => {
                        "Cancel requested; the staging session will be aborted (CAL STAGE ABORT) once the current request completes."
                            .to_owned()
                    }
                    RestorePhase::Commit => {
                        "Cancel requested while COMMIT is in flight; if COMMIT succeeds the calibration will be replaced, otherwise the staging session is aborted."
                            .to_owned()
                    }
                    RestorePhase::Abort => unreachable!(),
                };
            }
            _ => {}
        }
    }

    fn send_restore_abort(
        &mut self,
        serial: &mut SerialPanel,
        mut op: RestoreOp,
        after_error: Option<String>,
        status: String,
    ) {
        op.phase = RestorePhase::Abort;
        op.after_error = after_error;
        serial.send_cadm(CadmRequest::Confirmed(Command::CalStageAbort));
        self.status_message = status;
        self.op = Some(Operation::Restore(op));
    }

    /// Ends a restore whose COMMIT may or may not have succeeded. Stale
    /// calibration status/cache is invalidated and a read-only refresh is
    /// requested so the device's actual calibration identity is shown.
    fn finish_unknown_commit(&mut self, serial: &mut SerialPanel, detail: String) {
        self.cached_current = None;
        self.clear_preview();
        self.cal_status = None;
        self.op = None;
        self.last_error = Some(detail);
        let refreshed = self.start_refresh(serial, true);
        self.status_message = if refreshed {
            "Restore COMMIT outcome is unknown. Refreshing device status...".to_owned()
        } else {
            "Restore COMMIT outcome is unknown; refresh device status (CAL STATUS) before retrying."
                .to_owned()
        };
    }
}

impl CalibrationPanel {
    fn handle_event(&mut self, serial: &mut SerialPanel, event: CadmEvent) {
        match &event {
            CadmEvent::FrameError(error) => {
                self.diagnostic = Some(format!(
                    "Device reported a CADM frame error: {}",
                    device_error_text(error)
                ));
                return;
            }
            CadmEvent::InvalidFrame(message) => {
                self.diagnostic = Some(format!("Ignored invalid CADM frame: {message}"));
                return;
            }
            CadmEvent::UnexpectedReply { seq, code, .. } => {
                let suffix = code
                    .as_deref()
                    .map(|code| format!(" (error={code})"))
                    .unwrap_or_default();
                self.diagnostic = Some(format!(
                    "Ignored CADM reply for unexpected sequence {seq}{suffix}."
                ));
                return;
            }
            _ => {}
        }
        let Some(op) = self.op.take() else {
            self.diagnostic =
                Some("Ignored a CADM outcome because no host operation is active.".to_owned());
            return;
        };
        match op {
            Operation::Refresh(op) => self.handle_refresh(serial, op, event),
            Operation::Backup(op) => self.handle_backup(serial, op, event),
            Operation::PreviewRestore(op) => self.handle_preview_restore(op, event),
            Operation::Restore(op) => self.handle_restore(serial, op, event),
            Operation::CalStart(op) => self.handle_cal_start(serial, op, event),
        }
    }

    fn handle_refresh(&mut self, serial: &mut SerialPanel, mut op: RefreshOp, event: CadmEvent) {
        let expected = op.step.command();
        match classify_event(event, &expected) {
            Terminal::Reply(reply) => match op.step {
                RefreshStep::Info => match parse_info(&reply) {
                    Ok(info) => {
                        self.info = Some(info);
                        op.step = RefreshStep::Status;
                        if !op.preserve_message {
                            self.status_message = "Reading device status (STATUS)...".to_owned();
                        }
                        serial.send_cadm(CadmRequest::Read(Command::Status));
                        self.op = Some(Operation::Refresh(op));
                    }
                    Err(error) => {
                        self.refresh_failed(op, format!("INFO reply was malformed: {error}"));
                    }
                },
                RefreshStep::Status => match parse_status(&reply) {
                    Ok(status) => {
                        self.status = Some(status);
                        op.step = RefreshStep::CalStatus;
                        if !op.preserve_message {
                            self.status_message =
                                "Reading calibration status (CAL STATUS)...".to_owned();
                        }
                        serial.send_cadm(CadmRequest::Read(Command::CalStatus));
                        self.op = Some(Operation::Refresh(op));
                    }
                    Err(error) => {
                        self.refresh_failed(op, format!("STATUS reply was malformed: {error}"));
                    }
                },
                RefreshStep::CalStatus => match parse_cal_status(&reply) {
                    Ok(status) => {
                        let invalidated = self.apply_cal_status(&status);
                        if op.preserve_message {
                            if invalidated {
                                self.warning = Some(
                                    "Device calibration changed; the restore preview was cleared."
                                        .to_owned(),
                                );
                            }
                            self.finish_preserved_refresh_message(true);
                        } else if invalidated {
                            self.last_error = Some(
                                "Device calibration changed; the restore preview was cleared. Validate the restore file again and confirm a new preview."
                                    .to_owned(),
                            );
                            self.status_message =
                                "Device status refreshed; calibration changed and the restore preview was cleared."
                                    .to_owned();
                        } else {
                            self.last_error = None;
                            self.status_message = "Device status refreshed.".to_owned();
                        }
                    }
                    Err(error) => {
                        self.refresh_failed(op, format!("CAL STATUS reply was malformed: {error}"));
                    }
                },
            },
            Terminal::Failure { mut message, kind } => {
                if op.step == RefreshStep::Info && kind == FailureKind::Timeout {
                    message.push_str(
                        ". The firmware on this board may not include the CADM v1 handler yet; nothing was changed.",
                    );
                }
                self.refresh_failed(op, message);
            }
        }
    }

    fn handle_backup(&mut self, serial: &mut SerialPanel, mut op: BackupOp, event: CadmEvent) {
        let expected = match op.phase {
            BackupPhase::Status => Command::CalStatus,
            BackupPhase::Read => op.requests[op.index].clone(),
        };
        match classify_event(event, &expected) {
            Terminal::Reply(reply) => match op.phase {
                BackupPhase::Status => {
                    let status = match parse_cal_status(&reply) {
                        Ok(status) => status,
                        Err(error) => {
                            self.finish_error(format!(
                                "Backup failed: malformed CAL STATUS reply: {error}. No file was written."
                            ));
                            return;
                        }
                    };
                    self.apply_cal_status(&status);
                    if op.cancel_requested {
                        self.finish_cancelled(
                            "Backup cancelled before reading calibration data; no file was written.",
                        );
                        return;
                    }
                    if !status.present {
                        self.finish_error(
                            "Backup failed: the device reports no calibration file (present=0). No file was written.",
                        );
                        return;
                    }
                    let requests = match build_backup_requests(status.bytes) {
                        Ok(requests) => requests,
                        Err(error) => {
                            self.finish_error(format!(
                                "Backup failed: {error}. No file was written."
                            ));
                            return;
                        }
                    };
                    op.total_bytes = status.bytes;
                    op.expected_crc = status.crc32;
                    op.requests = requests;
                    op.chunks.clear();
                    op.index = 0;
                    op.phase = BackupPhase::Read;
                    self.status_message =
                        format!("Backup: reading chunk 1/{}...", op.requests.len());
                    let command = op.requests[0].clone();
                    serial.send_cadm(CadmRequest::Read(command));
                    self.op = Some(Operation::Backup(op));
                }
                BackupPhase::Read => {
                    let chunk = match parse_cal_read(&reply) {
                        Ok(chunk) => chunk,
                        Err(error) => {
                            self.finish_error(format!(
                                "Backup failed: malformed CAL READ reply: {error}. No file was written."
                            ));
                            return;
                        }
                    };
                    let expected_offset: u32 =
                        op.chunks.iter().map(|chunk| chunk.data.len() as u32).sum();
                    if chunk.total != op.total_bytes || chunk.crc32 != op.expected_crc {
                        self.finish_error(
                            "Backup failed: device calibration metadata changed during the read; no file was written.",
                        );
                        return;
                    }
                    if chunk.offset != expected_offset {
                        self.finish_error(format!(
                            "Backup failed: chunk offset {} does not match expected offset {}; no file was written.",
                            chunk.offset, expected_offset
                        ));
                        return;
                    }
                    op.chunks.push(chunk);
                    if op.cancel_requested {
                        let bytes_read = op.bytes_read();
                        self.finish_cancelled(format!(
                            "Backup cancelled after reading {bytes_read} of {} byte(s); no file was written.",
                            op.total_bytes
                        ));
                        return;
                    }
                    op.index += 1;
                    if op.index < op.requests.len() {
                        let command = op.requests[op.index].clone();
                        self.status_message = format!(
                            "Backup: reading chunk {}/{}...",
                            op.index + 1,
                            op.requests.len()
                        );
                        serial.send_cadm(CadmRequest::Read(command));
                        self.op = Some(Operation::Backup(op));
                        return;
                    }
                    let image = match assemble_backup(&op.chunks) {
                        Ok(image) => image,
                        Err(error) => {
                            self.finish_error(format!(
                                "Backup verification failed: {error}. No file was written."
                            ));
                            return;
                        }
                    };
                    if image.len() != op.total_bytes as usize || crc32(&image) != op.expected_crc {
                        self.finish_error(
                            "Backup verification failed: reassembled image does not match the CAL STATUS size/CRC-32; no file was written.",
                        );
                        return;
                    }
                    match save_backup(&op.path, &image) {
                        Ok(saved) => {
                            self.cached_current = Some(image);
                            self.enhance_preview_byte_diff();
                            self.backup_path = default_backup_path();
                            let message = format!(
                                "Backup verified and saved: {} byte(s), CRC32 {:08X} -> {} (sidecar: {}).",
                                saved.bytes,
                                saved.crc32,
                                saved.image_path.display(),
                                saved.sidecar_path.display()
                            );
                            self.last_backup = Some(saved);
                            self.finish_success(message);
                        }
                        Err(error) => {
                            self.finish_error(format!(
                                "Backup was read and verified, but saving it failed: {error}. No backup file was written."
                            ));
                        }
                    }
                }
            },
            Terminal::Failure { message, .. } => {
                self.finish_error(format!("Backup failed: {message}. No file was written."));
            }
        }
    }

    fn handle_preview_restore(&mut self, op: PreviewRestoreOp, event: CadmEvent) {
        match classify_event(event, &Command::CalStatus) {
            Terminal::Reply(reply) => match parse_cal_status(&reply) {
                Ok(status) => {
                    self.apply_cal_status(&status);
                    let preview = build_restore_preview(
                        &op.file.bytes,
                        &status,
                        self.cached_current.as_deref(),
                    );
                    let identical = preview.identical();
                    self.preview = Some(RestorePreviewState {
                        file: op.file,
                        preview,
                    });
                    self.confirm_restore_checked = false;
                    if identical {
                        self.finish_success(
                            "The backup file matches the calibration currently on the device; no restore is needed.",
                        );
                    } else {
                        self.finish_success(
                            "Restore preview ready. Review the comparison below, then open the confirmation dialog to restore.",
                        );
                    }
                }
                Err(error) => {
                    self.finish_error(format!(
                        "Restore preview failed: malformed CAL STATUS reply: {error}. No device data was changed."
                    ));
                }
            },
            Terminal::Failure { message, .. } => {
                self.finish_error(format!(
                    "Restore preview failed: {message}. No device data was changed."
                ));
            }
        }
    }

    fn handle_restore(&mut self, serial: &mut SerialPanel, op: RestoreOp, event: CadmEvent) {
        let phase = op.phase;
        let expected = op.expected_command();
        match classify_event(event, &expected) {
            Terminal::Reply(reply) => match phase {
                RestorePhase::RecheckStatus => {
                    if op.cancel_requested {
                        self.finish_cancelled(
                            "Restore cancelled before any device changes; no mutating command was sent.",
                        );
                        return;
                    }
                    let status = match parse_cal_status(&reply) {
                        Ok(status) => status,
                        Err(error) => {
                            self.finish_error(format!(
                                "Could not re-check device calibration before restore: malformed CAL STATUS reply: {error}. Nothing was written."
                            ));
                            return;
                        }
                    };
                    self.apply_cal_status(&status);
                    let identity = CalibrationIdentity::from_status(&status);
                    if identity != op.preview_identity {
                        self.finish_error(format!(
                            "Device calibration changed since preview (preview: {}; now: {}); nothing was written. Validate the file again and confirm a fresh preview.",
                            describe_identity(op.preview_identity),
                            describe_identity(identity)
                        ));
                        return;
                    }
                    let mut op = op;
                    op.phase = RestorePhase::Begin;
                    let command = op.plan.commands[0].clone();
                    serial.send_cadm(CadmRequest::Confirmed(command));
                    self.status_message =
                        "Restore: starting staging session (CAL STAGE BEGIN)...".to_owned();
                    self.op = Some(Operation::Restore(op));
                }
                RestorePhase::Begin => {
                    if op.cancel_requested {
                        self.send_restore_abort(
                            serial,
                            op,
                            None,
                            "Cancelling restore: aborting staging (CAL STAGE ABORT)...".to_owned(),
                        );
                        return;
                    }
                    let mut op = op;
                    op.phase = RestorePhase::Write { index: 0 };
                    let command = op.plan.commands[1].clone();
                    serial.send_cadm(CadmRequest::Confirmed(command));
                    self.status_message = format!(
                        "Restore: writing chunk 1/{} (CAL STAGE WRITE)...",
                        op.writes()
                    );
                    self.op = Some(Operation::Restore(op));
                }
                RestorePhase::Write { index } => {
                    if op.cancel_requested {
                        self.send_restore_abort(
                            serial,
                            op,
                            None,
                            "Cancelling restore: aborting staging (CAL STAGE ABORT)...".to_owned(),
                        );
                        return;
                    }
                    let writes = op.writes();
                    let next = index + 1;
                    let mut op = op;
                    if next < writes {
                        op.phase = RestorePhase::Write { index: next };
                        let command = op.plan.commands[1 + next].clone();
                        serial.send_cadm(CadmRequest::Confirmed(command));
                        self.status_message = format!(
                            "Restore: writing chunk {}/{} (CAL STAGE WRITE)...",
                            next + 1,
                            writes
                        );
                    } else {
                        op.phase = RestorePhase::Commit;
                        let command = op
                            .plan
                            .commands
                            .last()
                            .cloned()
                            .unwrap_or(Command::CalStageCommit);
                        serial.send_cadm(CadmRequest::Confirmed(command));
                        self.status_message =
                            "Restore: committing staged calibration (CAL STAGE COMMIT)..."
                                .to_owned();
                    }
                    self.op = Some(Operation::Restore(op));
                }
                RestorePhase::Commit => {
                    let total = op.plan.total_bytes;
                    let crc = op.plan.crc32;
                    let cancelled_note = if op.cancel_requested {
                        " (cancel arrived too late: COMMIT already succeeded)"
                    } else {
                        ""
                    };
                    self.cached_current = Some(op.image);
                    self.clear_preview();
                    let base = format!(
                        "Restore committed: {total} byte(s), CRC32 {crc:08X}{cancelled_note}."
                    );
                    let refreshed = self.start_refresh(serial, true);
                    self.last_error = None;
                    self.status_message = if refreshed {
                        format!("{base} Refreshing device status...")
                    } else {
                        base
                    };
                }
                RestorePhase::Abort => {
                    if op.commit_outcome_uncertain {
                        let base = op
                            .after_error
                            .unwrap_or_else(|| "Restore COMMIT outcome is unknown".to_owned());
                        self.finish_unknown_commit(
                            serial,
                            format!(
                                "{base}. CAL STAGE ABORT completed, but that does not confirm whether COMMIT succeeded; verify the refreshed CAL STATUS before retrying."
                            ),
                        );
                    } else if let Some(error) = op.after_error {
                        self.finish_error(format!(
                            "{error}. Staging was aborted; the previous calibration remains in use."
                        ));
                    } else {
                        self.finish_cancelled(
                            "Restore cancelled; staging was aborted; the previous calibration remains in use.",
                        );
                    }
                }
            },
            Terminal::Failure { message, kind } => match phase {
                RestorePhase::RecheckStatus => {
                    self.finish_error(format!(
                        "Could not re-check device calibration before restore: {message}. Nothing was written."
                    ));
                }
                RestorePhase::Begin => {
                    let uncertain = matches!(
                        kind,
                        FailureKind::Timeout
                            | FailureKind::Cancelled
                            | FailureKind::ProtocolViolation
                            | FailureKind::WriteFailed
                    );
                    if uncertain {
                        self.send_restore_abort(
                            serial,
                            op,
                            Some(format!(
                                "Restore failed: CAL STAGE BEGIN outcome is uncertain ({message})"
                            )),
                            "Restore: BEGIN outcome uncertain; sending CAL STAGE ABORT..."
                                .to_owned(),
                        );
                    } else if op.cancel_requested {
                        self.finish_cancelled(format!(
                            "Restore cancelled; staging was not started ({message}). The existing calibration is untouched."
                        ));
                    } else {
                        self.finish_error(format!(
                            "Restore could not start staging: {message}. No staging session was opened and the existing calibration is untouched."
                        ));
                    }
                }
                RestorePhase::Write { .. } => {
                    self.send_restore_abort(
                        serial,
                        op,
                        Some(format!("Restore failed during CAL STAGE WRITE: {message}")),
                        "Restore failed while writing; aborting staging (CAL STAGE ABORT)..."
                            .to_owned(),
                    );
                }
                RestorePhase::Commit => {
                    let uncertain = matches!(
                        kind,
                        FailureKind::Timeout
                            | FailureKind::Cancelled
                            | FailureKind::ProtocolViolation
                            | FailureKind::WriteFailed
                    );
                    if uncertain {
                        let mut op = op;
                        op.commit_outcome_uncertain = true;
                        self.send_restore_abort(
                            serial,
                            op,
                            Some(format!(
                                "Restore failed during CAL STAGE COMMIT: {message}. The COMMIT outcome is unknown: the device may hold either the restored calibration or the previous one"
                            )),
                            "Restore: COMMIT outcome unknown; sending CAL STAGE ABORT to clear staging..."
                                .to_owned(),
                        );
                    } else {
                        self.send_restore_abort(
                            serial,
                            op,
                            Some(format!(
                                "Restore failed during CAL STAGE COMMIT: {message}"
                            )),
                            "Restore failed while committing; aborting staging (CAL STAGE ABORT)..."
                                .to_owned(),
                        );
                    }
                }
                RestorePhase::Abort => {
                    let prefix = match &op.after_error {
                        Some(error) => {
                            format!("{error}; additionally, CAL STAGE ABORT failed: {message}")
                        }
                        None => {
                            format!("Restore was cancelled, but CAL STAGE ABORT failed: {message}")
                        }
                    };
                    let text = format!(
                        "{prefix}. The staging file may remain active on the device until its 30 s idle timeout; do not retry the restore until it expires or the device is reset."
                    );
                    self.warning = Some(text.clone());
                    if op.commit_outcome_uncertain {
                        self.finish_unknown_commit(
                            serial,
                            format!(
                                "{prefix}. The COMMIT outcome is unknown: the device may hold either the restored calibration or the previous one; verify the refreshed CAL STATUS before retrying."
                            ),
                        );
                    } else {
                        self.finish_error(text);
                    }
                }
            },
        }
    }

    fn handle_cal_start(&mut self, serial: &mut SerialPanel, _op: CalStartOp, event: CadmEvent) {
        match classify_event(event, &Command::CalStart) {
            Terminal::Reply(_) => {
                let refreshed = self.start_refresh(serial, true);
                self.last_error = None;
                self.status_message = if refreshed {
                    "CAL START accepted: fresh calibration requested; device status is being refreshed."
                        .to_owned()
                } else {
                    "CAL START accepted: fresh calibration requested on the device.".to_owned()
                };
            }
            Terminal::Failure { message, kind } => {
                let text = match kind {
                    FailureKind::DeviceError | FailureKind::Rejected => {
                        format!(
                            "CAL START was not accepted: {message}. The device calibration was not changed by the host."
                        )
                    }
                    _ => format!(
                        "CAL START outcome is unknown: {message}. The device may have started calibration; refresh device status before retrying."
                    ),
                };
                self.finish_error(text);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// UI
// ---------------------------------------------------------------------------

fn grid_row(ui: &mut egui::Ui, label: &str, value: &str) {
    ui.strong(label);
    ui.monospace(value);
    ui.end_row();
}

impl CalibrationPanel {
    pub fn ui(&mut self, ui: &mut egui::Ui, serial: &mut SerialPanel) {
        let ctx = ui.ctx().clone();
        let mut actions = UiActions::default();
        egui::ScrollArea::vertical()
            .id_salt("calibration_page_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.heading("Device & Calibration");
                if self.simulated {
                    ui.colored_label(
                        COLOR_WARN,
                        RichText::new(
                            "SIMULATION MODE (serial): synthetic firmware-format log lines and a simulated CADM v1 device are used; no serial port is opened.",
                        )
                        .strong(),
                    );
                }
                ui.label(
                    "CADM v1 device status, verified calibration backup, and confirmed calibration restore / fresh calibration. Read-only queries run automatically on connect; mutating commands are sent only after explicit confirmation.",
                );
                ui.add_space(4.0);

                serial.render_compact_port_bar(ui);
                ui.add_space(4.0);
                self.render_connection_status(ui);

                let idle = self.op.is_none()
                    && !self.confirm_restore_open
                    && !self.confirm_cal_start_open;
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .add_enabled(
                            self.connected && idle,
                            egui::Button::new("Refresh device status"),
                        )
                        .clicked()
                    {
                        actions.refresh = true;
                    }
                    if self.simulated {
                        ui.label(
                            "Simulator: 36-byte calibration image, staged restore and CAL START are emulated locally.",
                        );
                    }
                });

                self.render_messages(ui, &mut actions);

                if self.op.is_some() {
                    ui.add_space(4.0);
                    self.render_operation_status(ui, &mut actions);
                }

                ui.separator();
                self.render_device_status(ui);
                ui.separator();
                self.render_backup_section(ui, &mut actions, idle);
                ui.separator();
                self.render_restore_section(ui, &mut actions, idle);
                ui.separator();
                self.render_cal_start_section(ui, &mut actions, idle);
            });

        self.apply_actions(serial, actions);
        self.render_restore_dialog(&ctx, serial);
        self.render_cal_start_dialog(&ctx, serial);
    }

    fn apply_actions(&mut self, serial: &mut SerialPanel, actions: UiActions) {
        if actions.dismiss_warning {
            self.warning = None;
        }
        if actions.refresh {
            self.start_refresh(serial, false);
        }
        if actions.backup {
            self.start_backup(serial);
        }
        if actions.cancel_operation {
            self.request_cancel();
        }
        if actions.preview_restore {
            self.start_preview_restore(serial);
        }
        if actions.review_restore && self.preview.is_some() {
            self.confirm_restore_open = true;
            self.confirm_restore_checked = false;
        }
        if actions.open_cal_start {
            self.confirm_cal_start_open = true;
            self.confirm_cal_start_checked = false;
        }
    }

    fn render_connection_status(&self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            let (color, label) = if self.connected {
                (COLOR_OK, "Connected")
            } else {
                (Color32::GRAY, "Not connected")
            };
            ui.colored_label(color, RichText::new(label).strong());
            if let Some(port) = &self.port_label {
                ui.monospace(format!("Port: {port}"));
            } else {
                ui.monospace("No serial port open");
            }
            if self.op.is_some() {
                ui.monospace("CADM operation in progress");
            }
        });
        if !self.connected {
            ui.label(
                "Connect the mouse's USB serial port above. Connecting and refreshing only send read-only CADM queries (INFO, STATUS, CAL STATUS).",
            );
        }
    }

    fn render_messages(&mut self, ui: &mut egui::Ui, actions: &mut UiActions) {
        if let Some(error) = &self.last_error {
            ui.colored_label(COLOR_ERROR, RichText::new(error).strong());
        }
        ui.label(&self.status_message);
        if let Some(diagnostic) = &self.diagnostic {
            ui.colored_label(Color32::GRAY, RichText::new(diagnostic).small());
        }
        if let Some(warning) = self.warning.clone() {
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(COLOR_WARN, RichText::new(warning).strong());
                if ui.button("Dismiss warning").clicked() {
                    actions.dismiss_warning = true;
                }
            });
        }
    }

    fn render_device_status(&self, ui: &mut egui::Ui) {
        ui.heading("Device status (read-only)");
        if !self.connected
            && self.info.is_none()
            && self.status.is_none()
            && self.cal_status.is_none()
        {
            ui.label(
                "No device status yet. Connect a firmware build with the CADM v1 handler and the app will read INFO, STATUS and CAL STATUS automatically.",
            );
            return;
        }
        egui::Grid::new("calibration_device_grid")
            .num_columns(2)
            .striped(true)
            .show(ui, |ui| {
                let device = self
                    .info
                    .as_ref()
                    .map(|info| {
                        format!(
                            "fw {} · board {} · proto {}",
                            info.fw, info.board, info.proto
                        )
                    })
                    .unwrap_or_else(|| "Not read yet".to_owned());
                grid_row(ui, "Firmware / board", &device);
                let caps = self
                    .info
                    .as_ref()
                    .map(|info| info.caps.join(", "))
                    .unwrap_or_else(|| "-".to_owned());
                grid_row(ui, "Capabilities", &caps);
                let state = self
                    .status
                    .as_ref()
                    .map(|status| status.state.clone())
                    .unwrap_or_else(|| "-".to_owned());
                grid_row(ui, "State", &state);
                let cal_load = self
                    .status
                    .as_ref()
                    .map(|status| status.cal_load.clone())
                    .unwrap_or_else(|| "-".to_owned());
                grid_row(ui, "Calibration load", &cal_load);
                let sensor = self
                    .status
                    .as_ref()
                    .map(|status| status.sensor.clone())
                    .unwrap_or_else(|| "-".to_owned());
                grid_row(ui, "Sensor health", &sensor);
                let flags = self
                    .status
                    .as_ref()
                    .map(|status| {
                        format!(
                            "debug_stream={} · led_watch={}",
                            u8::from(status.debug_stream),
                            u8::from(status.led_watch)
                        )
                    })
                    .unwrap_or_else(|| "-".to_owned());
                grid_row(ui, "Streams", &flags);
                let calibration = match &self.cal_status {
                    Some(status) if status.present => format!(
                        "present · {} byte(s) · CRC32 {:08X}",
                        status.bytes, status.crc32
                    ),
                    Some(_) => "absent (present=0)".to_owned(),
                    None => "Not read yet".to_owned(),
                };
                grid_row(ui, "Calibration file", &calibration);
                let stats = self
                    .cal_status
                    .as_ref()
                    .and_then(|status| status.stats.as_ref())
                    .map(|stats| {
                        format!(
                            "samples={} · max stddev={:.4} mT · initial RMS={:.4} mT · final RMS={:.4} mT",
                            stats.samples,
                            stats.max_stddev_mt,
                            stats.initial_rms_mt,
                            stats.final_rms_mt
                        )
                    })
                    .unwrap_or_else(|| "Not reported (RAM statistics are only present after an on-device calibration run)".to_owned());
                grid_row(ui, "Last calibration run", &stats);
                let cache = self
                    .cached_current
                    .as_ref()
                    .map(|bytes| {
                        format!(
                            "{} byte(s) cached in this session (enables byte diff)",
                            bytes.len()
                        )
                    })
                    .unwrap_or_else(|| {
                        "none (run a backup to cache the current image for byte diff)".to_owned()
                    });
                grid_row(ui, "Host current-bytes cache", &cache);
            });
    }

    fn render_operation_status(&self, ui: &mut egui::Ui, actions: &mut UiActions) {
        let Some(op) = &self.op else {
            return;
        };
        match op {
            Operation::Refresh(op) => {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label(format!("Reading device status: {}...", op.step.label()));
                });
            }
            Operation::Backup(op) => {
                ui.label(RichText::new("Calibration backup in progress").strong());
                let total = op.requests.len().max(1);
                let (fraction, animate, text) = match op.phase {
                    BackupPhase::Status => {
                        (0.0, true, "Backup: waiting for CAL STATUS...".to_owned())
                    }
                    BackupPhase::Read => (
                        (op.chunks.len() as f32 / total as f32).clamp(0.0, 1.0),
                        false,
                        format!(
                            "Backup: chunk {}/{} · {} / {} byte(s) read · target {}",
                            (op.index + 1).min(total),
                            total,
                            op.bytes_read(),
                            op.total_bytes,
                            op.path.display()
                        ),
                    ),
                };
                ui.add(
                    egui::ProgressBar::new(fraction)
                        .animate(animate)
                        .desired_width(440.0),
                );
                ui.monospace(text);
                if op.cancel_requested {
                    ui.label(
                        "Cancelling after the current request completes; no file will be saved.",
                    );
                } else if ui.button("Cancel backup").clicked() {
                    actions.cancel_operation = true;
                }
            }
            Operation::PreviewRestore(_) => {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label("Restore preview: validating the file against device CAL STATUS...");
                });
            }
            Operation::Restore(op) => {
                ui.label(RichText::new("Calibration restore in progress").strong());
                let (fraction, text, animate) = op.progress();
                ui.add(
                    egui::ProgressBar::new(fraction)
                        .animate(animate)
                        .desired_width(440.0),
                );
                ui.monospace(text);
                ui.monospace(format!(
                    "Image: {} byte(s), CRC32 {:08X}",
                    op.plan.total_bytes, op.plan.crc32
                ));
                if op.phase == RestorePhase::Abort {
                    ui.label("Aborting the staging session; waiting for the device reply...");
                } else if op.cancel_requested {
                    ui.label(
                        "Cancellation requested; waiting for the current request to finish...",
                    );
                } else if ui.button("Cancel restore").clicked() {
                    actions.cancel_operation = true;
                }
            }
            Operation::CalStart(_) => {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label("CAL START sent; waiting for device acknowledgement...");
                });
            }
        }
    }

    fn render_backup_section(&mut self, ui: &mut egui::Ui, actions: &mut UiActions, idle: bool) {
        ui.heading("Backup calibration");
        ui.label(
            "Downloads /calibration.bin using read-only CAL STATUS + CAL READ, verifies the reassembled CRC-32 against CAL STATUS, then writes the image and a .crc32 sidecar.",
        );
        let supported = self.supports_backup();
        ui.horizontal(|ui| {
            ui.label("Backup file:");
            ui.add_enabled(
                idle,
                egui::TextEdit::singleline(&mut self.backup_path)
                    .desired_width(430.0)
                    .hint_text("backups/calibration_....bin"),
            );
            if ui
                .add_enabled(
                    self.connected && idle && supported,
                    egui::Button::new("Backup calibration"),
                )
                .clicked()
            {
                actions.backup = true;
            }
        });
        if self.connected
            && let Some(reason) =
                self.capability_requirement_text("Calibration backup", &["cal_status", "cal_read"])
        {
            ui.colored_label(COLOR_WARN, reason);
        }
        ui.label(
            "The sidecar path is the image path plus .crc32 (for example calibration.bin.crc32) and contains 'CRC32 <8 uppercase hex>\\n'. Existing files are never overwritten.",
        );
        if let Some(saved) = &self.last_backup {
            ui.colored_label(
                COLOR_OK,
                format!(
                    "Last backup: {} byte(s), CRC32 {:08X} -> {} (sidecar: {}).",
                    saved.bytes,
                    saved.crc32,
                    saved.image_path.display(),
                    saved.sidecar_path.display()
                ),
            );
        }
    }

    fn render_restore_section(&mut self, ui: &mut egui::Ui, actions: &mut UiActions, idle: bool) {
        ui.heading("Restore calibration");
        ui.label(
            "Validates the backup image, its size and its .crc32 sidecar locally, compares it with a fresh device CAL STATUS (and shows a byte diff when the current bytes are cached), then requires an explicit confirmation dialog. The device calibration identity is re-checked after confirmation before any mutating command is sent.",
        );
        let preview_supported = self.supports_restore_preview();
        ui.horizontal(|ui| {
            ui.label("Restore file:");
            ui.add_enabled(
                idle,
                egui::TextEdit::singleline(&mut self.restore_path)
                    .desired_width(430.0)
                    .hint_text("backups/calibration_....bin"),
            );
            if ui
                .add_enabled(
                    self.connected && idle && preview_supported,
                    egui::Button::new("Validate & preview"),
                )
                .clicked()
            {
                actions.preview_restore = true;
            }
        });
        if !self.connected {
            ui.label(
                "Connect to the device to compare the restore file with CAL STATUS. Local validation requires the image and its matching .crc32 sidecar.",
            );
        } else if self.preview.is_none()
            && let Some(reason) =
                self.capability_requirement_text("Restore preview", &["cal_status"])
        {
            ui.colored_label(COLOR_WARN, reason);
        }

        if let Some(state) = &self.preview {
            let preview = &state.preview;
            let file = &state.file;
            let restore_supported = self.supports_restore();
            let can_restore = self.connected && idle && restore_supported && !preview.identical();
            egui::Frame::group(ui.style()).show(ui, |ui| {
                ui.label(RichText::new("Restore preview").strong());
                ui.monospace(format!(
                    "File: {} ({} byte(s), CRC32 {:08X})",
                    file.path.display(),
                    file.bytes.len(),
                    file.crc32
                ));
                ui.monospace(format!("Sidecar verified: {}", file.sidecar.display()));
                ui.monospace(format!("Device now: {}", describe_identity(preview.device)));
                if preview.size_delta == 0 {
                    ui.monospace(format!("Size delta: 0 byte(s) ({} bytes)", preview.file_bytes));
                } else {
                    ui.colored_label(
                        COLOR_WARN,
                        format!(
                            "Size delta: {:+} byte(s) (file - device)",
                            preview.size_delta
                        ),
                    );
                }
                if preview.crc_equal {
                    ui.colored_label(COLOR_OK, "CRC-32: matches the device");
                } else if preview.device.present {
                    ui.colored_label(
                        COLOR_WARN,
                        format!(
                            "CRC-32: differs (file {:08X}, device {:08X})",
                            preview.file_crc32, preview.device.crc32
                        ),
                    );
                } else {
                    ui.colored_label(
                        COLOR_WARN,
                        "CRC-32: the device currently has no calibration file",
                    );
                }
                match &preview.byte_diff {
                    Some(diff) if diff.identical() => {
                        ui.colored_label(COLOR_OK, "Byte diff: byte-for-byte identical");
                    }
                    Some(diff) => {
                        ui.monospace(format!("Byte diff: {}", diff.summary()));
                    }
                    None => {
                        ui.label(
                            "Byte diff: current device bytes are not cached in this session; run a backup to enable a byte-level comparison.",
                        );
                    }
                }
                if preview.identical() {
                    ui.colored_label(
                        COLOR_OK,
                        "The backup already matches the calibration on the device; restore is disabled.",
                    );
                } else {
                    ui.colored_label(
                        COLOR_WARN,
                        "Restoring replaces /calibration.bin on the device. You will be asked to confirm explicitly, and the device identity is re-checked first.",
                    );
                    if ui
                        .add_enabled(
                            can_restore,
                            egui::Button::new("Review & confirm restore..."),
                        )
                        .clicked()
                    {
                        actions.review_restore = true;
                    }
                    if let Some(reason) = self.capability_requirement_text(
                        "Calibration restore",
                        &["cal_status", "cal_stage"],
                    ) {
                        ui.colored_label(COLOR_WARN, reason);
                    }
                }
            });
        }
    }

    fn render_cal_start_section(&mut self, ui: &mut egui::Ui, actions: &mut UiActions, idle: bool) {
        ui.heading("Fresh calibration");
        ui.label(
            "CAL START asks the firmware to run its on-device calibration procedure. It can overwrite the current calibration, so the host sends it only after explicit confirmation through the CADM confirmation gate.",
        );
        if ui
            .add_enabled(
                self.connected && idle && self.supports_cal_start(),
                egui::Button::new("Start fresh calibration..."),
            )
            .clicked()
        {
            actions.open_cal_start = true;
        }
        if self.connected
            && let Some(reason) =
                self.capability_requirement_text("Fresh calibration", &["cal_start"])
        {
            ui.colored_label(COLOR_WARN, reason);
        }
        if self.status.as_ref().is_some_and(|status| {
            status.state == "CALIBRATE_COLLECT" || status.state == "CALIBRATE_COMPUTE"
        }) {
            ui.colored_label(
                COLOR_WARN,
                format!(
                    "Device state is {}; keep the mouse still until the on-device calibration finishes.",
                    self.status
                        .as_ref()
                        .map(|status| status.state.as_str())
                        .unwrap_or("CALIBRATE_COLLECT")
                ),
            );
        }
    }

    fn render_restore_dialog(&mut self, ctx: &egui::Context, serial: &mut SerialPanel) {
        if !self.confirm_restore_open {
            return;
        }
        let Some(state) = self.preview.as_ref() else {
            self.confirm_restore_open = false;
            self.confirm_restore_checked = false;
            return;
        };
        let file_path = state.file.path.display().to_string();
        let sidecar = state.file.sidecar.display().to_string();
        let file_bytes = state.file.bytes.len();
        let file_crc = state.file.crc32;
        let preview = state.preview.clone();
        let idle = self.op.is_none();
        let mut checked = self.confirm_restore_checked;
        let mut cancel = false;
        let mut confirm = false;

        egui::Window::new("Confirm calibration restore")
            .id(egui::Id::unique("calibration_confirm_restore_dialog"))
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .show(ctx, |ui| {
                ui.set_max_width(580.0);
                ui.colored_label(
                    COLOR_ERROR,
                    RichText::new("This replaces the calibration file stored on the device.")
                        .strong(),
                );
                ui.add_space(4.0);
                ui.monospace(format!("File: {file_path}"));
                ui.monospace(format!("Sidecar: {sidecar}"));
                ui.monospace(format!(
                    "Restore image: {file_bytes} byte(s), CRC32 {file_crc:08X}"
                ));
                ui.monospace(format!("Device now: {}", describe_identity(preview.device)));
                if preview.size_delta != 0 {
                    ui.monospace(format!(
                        "Size delta: {:+} byte(s) (file - device)",
                        preview.size_delta
                    ));
                }
                if let Some(diff) = &preview.byte_diff {
                    ui.monospace(format!("Byte diff: {}", diff.summary()));
                }
                ui.add_space(4.0);
                ui.label(
                    "After you confirm, the host re-reads CAL STATUS. If the device calibration changed since this preview, nothing is written and you must review a fresh preview. Otherwise it sends CAL STAGE BEGIN, sequential WRITE chunks and COMMIT; any failure or cancellation sends CAL STAGE ABORT. If the serial port disconnects mid-stage, the staging file can remain until the firmware's 30 s idle timeout.",
                );
                ui.add_space(6.0);
                ui.checkbox(
                    &mut checked,
                    "I understand that restoring overwrites the device calibration and I want to continue.",
                );
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    if ui.button("Cancel").clicked() {
                        cancel = true;
                    }
                    if ui
                        .add_enabled(checked && idle, egui::Button::new("Restore calibration"))
                        .clicked()
                    {
                        confirm = true;
                    }
                });
                if ui.input(|input| input.key_pressed(egui::Key::Escape)) {
                    cancel = true;
                }
            });

        self.confirm_restore_checked = checked;
        if cancel {
            self.confirm_restore_open = false;
            self.confirm_restore_checked = false;
            return;
        }
        if confirm {
            self.start_confirmed_restore(serial);
        }
    }

    fn render_cal_start_dialog(&mut self, ctx: &egui::Context, serial: &mut SerialPanel) {
        if !self.confirm_cal_start_open {
            return;
        }
        let idle = self.op.is_none();
        let mut checked = self.confirm_cal_start_checked;
        let mut cancel = false;
        let mut confirm = false;

        egui::Window::new("Confirm fresh calibration")
            .id(egui::Id::unique("calibration_confirm_start_dialog"))
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .show(ctx, |ui| {
                ui.set_max_width(540.0);
                ui.colored_label(
                    COLOR_WARN,
                    RichText::new("This starts the firmware's on-device calibration procedure.")
                        .strong(),
                );
                ui.add_space(4.0);
                ui.label(
                    "The current calibration may be overwritten. Keep the mouse still on a flat surface and do not move or click it while calibration is running. The host sends only the confirmed CADM CAL START request; the firmware performs and stores the calibration. No mutating command is sent until you confirm.",
                );
                ui.add_space(6.0);
                ui.checkbox(
                    &mut checked,
                    "I understand and want to start fresh calibration on the device.",
                );
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    if ui.button("Cancel").clicked() {
                        cancel = true;
                    }
                    if ui
                        .add_enabled(checked && idle, egui::Button::new("Start calibration"))
                        .clicked()
                    {
                        confirm = true;
                    }
                });
                if ui.input(|input| input.key_pressed(egui::Key::Escape)) {
                    cancel = true;
                }
            });

        self.confirm_cal_start_checked = checked;
        if cancel {
            self.confirm_cal_start_open = false;
            self.confirm_cal_start_checked = false;
            return;
        }
        if confirm {
            self.start_confirmed_cal_start(serial);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::thread;
    use std::time::{Duration, Instant};

    static TEST_COUNTER: AtomicU64 = AtomicU64::new(0);

    fn temp_dir(name: &str) -> PathBuf {
        let id = TEST_COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "cad_mouse_calibration_test_{}_{}_{}",
            std::process::id(),
            name,
            id
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        dir
    }

    fn sample_image(len: usize) -> Vec<u8> {
        (0..len)
            .map(|index| ((index * 7 + 3) % 251) as u8)
            .collect()
    }

    fn cal_status_for(present: bool, bytes: &[u8]) -> CalStatusReply {
        CalStatusReply {
            present,
            bytes: if present { bytes.len() as u32 } else { 0 },
            crc32: if present { crc32(bytes) } else { 0 },
            stats: None,
        }
    }

    #[test]
    fn sidecar_path_format_and_strict_parse() {
        assert_eq!(
            sidecar_path(Path::new("backups/cal.bin")),
            PathBuf::from("backups/cal.bin.crc32")
        );
        let text = format_sidecar(0xDEADBEEF);
        assert_eq!(text, "CRC32 DEADBEEF\n");
        assert_eq!(parse_sidecar(&text), Ok(0xDEADBEEF));
        assert_eq!(parse_sidecar("CRC32 DEADBEEF"), Ok(0xDEADBEEF));
        assert_eq!(parse_sidecar("CRC32 DEADBEEF\r\n"), Ok(0xDEADBEEF));
        assert!(parse_sidecar("CRC32 DEADBEEF\r").is_err());
        assert!(parse_sidecar("CRC32 deadbeef\n").is_err());
        assert!(parse_sidecar("deadbeef\n").is_err());
        assert!(parse_sidecar("CRC32 DEADBEE\n").is_err());
        assert!(parse_sidecar("CRC32 0xDEADBEEF\n").is_err());
        assert!(parse_sidecar("CRC32 DEADBEEF \n").is_err());
        assert!(parse_sidecar("CRC32 DEADBEEF\n\n").is_err());
        assert!(parse_sidecar("").is_err());
    }

    #[test]
    fn backup_save_and_load_round_trip() {
        let dir = temp_dir("roundtrip");
        let image = sample_image(36);
        let path = dir.join("calibration.bin");
        let saved = save_backup(&path, &image).expect("save backup");
        assert_eq!(saved.bytes, 36);
        assert_eq!(saved.crc32, crc32(&image));
        assert_eq!(saved.image_path, path);
        assert_eq!(saved.sidecar_path, sidecar_path(&path));
        assert_eq!(
            fs::read_to_string(&saved.sidecar_path).expect("read sidecar"),
            format_sidecar(saved.crc32)
        );
        assert!(backup_target_exists(&path));

        let loaded = load_backup(&path).expect("load backup");
        assert_eq!(loaded.bytes, image);
        assert_eq!(loaded.crc32, saved.crc32);
        assert_eq!(loaded.path, path);
        assert_eq!(loaded.sidecar, saved.sidecar_path);

        let again = save_backup(&path, &image);
        assert!(matches!(again, Err(BackupError::AlreadyExists { .. })));
        assert_eq!(fs::read(&path).expect("original intact"), image);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn backup_save_never_overwrites_an_existing_sidecar_or_image() {
        let dir = temp_dir("no_overwrite");
        let image = sample_image(36);
        let path = dir.join("calibration.bin");
        let sidecar = sidecar_path(&path);
        fs::write(&sidecar, "keep sidecar").expect("write existing sidecar");
        let result = save_backup(&path, &image);
        assert!(matches!(result, Err(BackupError::AlreadyExists { .. })));
        assert!(
            !path.exists(),
            "image must not be created when sidecar exists"
        );
        assert_eq!(
            fs::read_to_string(&sidecar).expect("read sidecar"),
            "keep sidecar"
        );

        fs::remove_file(&sidecar).expect("remove sidecar");
        fs::write(&path, "keep image").expect("write existing image");
        let result = save_backup(&path, &image);
        assert!(matches!(result, Err(BackupError::AlreadyExists { .. })));
        assert_eq!(fs::read_to_string(&path).expect("read image"), "keep image");
        assert!(
            !sidecar.exists(),
            "sidecar must not be created when image exists"
        );
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn backup_load_rejects_oversized_sidecar() {
        let dir = temp_dir("sidecar_size");
        let image = sample_image(36);
        let path = dir.join("calibration.bin");
        let saved = save_backup(&path, &image).expect("save backup");
        let mut huge = format_sidecar(saved.crc32);
        huge.push_str(&" ".repeat(MAX_SIDECAR_BYTES as usize));
        fs::write(&saved.sidecar_path, huge).expect("write oversized sidecar");
        assert!(matches!(
            load_backup(&path),
            Err(BackupError::InvalidSidecar { .. })
        ));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn backup_load_rejects_tampered_image_sidecar_and_missing_sidecar() {
        let dir = temp_dir("tamper");
        let image = sample_image(36);
        let path = dir.join("calibration.bin");
        let saved = save_backup(&path, &image).expect("save backup");

        let mut tampered = image.clone();
        tampered[5] ^= 0x01;
        fs::write(&path, &tampered).expect("write tampered image");
        match load_backup(&path) {
            Err(BackupError::CrcMismatch { expected, actual }) => {
                assert_eq!(expected, saved.crc32);
                assert_eq!(actual, crc32(&tampered));
                assert_ne!(expected, actual);
            }
            other => panic!("expected CRC mismatch, got {other:?}"),
        }

        fs::write(&path, &image).expect("restore image");
        fs::write(&saved.sidecar_path, "CRC32 00000000\n").expect("tamper sidecar crc");
        assert!(matches!(
            load_backup(&path),
            Err(BackupError::CrcMismatch { expected: 0, .. })
        ));

        fs::write(&saved.sidecar_path, "CRC32 deadbeef\n").expect("lowercase sidecar");
        assert!(matches!(
            load_backup(&path),
            Err(BackupError::InvalidSidecar { .. })
        ));

        fs::remove_file(&saved.sidecar_path).expect("remove sidecar");
        assert!(matches!(
            load_backup(&path),
            Err(BackupError::MissingSidecar { .. })
        ));

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn backup_validation_rejects_empty_path_empty_image_and_oversized_image() {
        let dir = temp_dir("sizes");
        assert_eq!(
            save_backup(Path::new(""), &sample_image(4)),
            Err(BackupError::EmptyPath)
        );
        assert_eq!(load_backup(Path::new("")), Err(BackupError::EmptyPath));
        assert_eq!(
            save_backup(&dir.join("empty.bin"), &[]),
            Err(BackupError::EmptyImage)
        );
        let oversized = vec![0u8; MAX_IMAGE_BYTES + 1];
        assert_eq!(
            save_backup(&dir.join("big.bin"), &oversized),
            Err(BackupError::TooLarge {
                size: (MAX_IMAGE_BYTES + 1) as u64,
                max: MAX_STAGED_CALIBRATION_BYTES,
            })
        );

        let empty_path = dir.join("zero.bin");
        fs::write(&empty_path, []).expect("write empty");
        fs::write(sidecar_path(&empty_path), format_sidecar(crc32(&[]))).expect("write sidecar");
        assert_eq!(load_backup(&empty_path), Err(BackupError::EmptyImage));

        let big_path = dir.join("load_big.bin");
        fs::write(&big_path, &oversized).expect("write oversized");
        fs::write(sidecar_path(&big_path), format_sidecar(crc32(&oversized)))
            .expect("write sidecar");
        assert_eq!(
            load_backup(&big_path),
            Err(BackupError::TooLarge {
                size: (MAX_IMAGE_BYTES + 1) as u64,
                max: MAX_STAGED_CALIBRATION_BYTES,
            })
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn diff_bytes_reports_overlap_changes_and_length_delta() {
        let same_prefix_longer = diff_bytes(&[1, 2, 3], &[1, 2, 3, 4, 5]);
        assert_eq!(same_prefix_longer.compared_bytes, 3);
        assert_eq!(same_prefix_longer.differing_bytes, 0);
        assert_eq!(same_prefix_longer.first_difference, None);
        assert_eq!(same_prefix_longer.size_delta, 2);
        assert!(!same_prefix_longer.identical());

        let shorter = diff_bytes(&[1, 2, 3, 4], &[1, 2]);
        assert_eq!(shorter.compared_bytes, 2);
        assert_eq!(shorter.differing_bytes, 0);
        assert_eq!(shorter.first_difference, None);
        assert_eq!(shorter.size_delta, -2);
        assert!(!shorter.identical());

        let changed = diff_bytes(&[1, 2, 3], &[1, 9, 3]);
        assert_eq!(changed.compared_bytes, 3);
        assert_eq!(changed.differing_bytes, 1);
        assert_eq!(changed.first_difference, Some(1));
        assert_eq!(changed.size_delta, 0);
        assert!(changed.summary().contains("offset 1"));
        assert!(!changed.identical());
    }

    #[test]
    fn restore_preview_compares_file_status_and_cached_bytes() {
        let current = sample_image(10);
        let mut file = current.clone();
        file[2] ^= 0xFF;
        file[9] ^= 0x01;
        file.extend_from_slice(&[0xAA, 0xBB]);
        let device = cal_status_for(true, &current);

        let preview = build_restore_preview(&file, &device, Some(&current));
        assert_eq!(preview.file_bytes, 12);
        assert_eq!(preview.file_crc32, crc32(&file));
        assert_eq!(preview.device, CalibrationIdentity::from_bytes(&current));
        assert_eq!(preview.size_delta, 2);
        assert!(!preview.crc_equal);
        assert!(!preview.identical());
        let diff = preview.byte_diff.expect("cached byte diff");
        assert_eq!(diff.compared_bytes, 10);
        assert_eq!(diff.differing_bytes, 2);
        assert_eq!(diff.first_difference, Some(2));
        assert_eq!(diff.size_delta, 2);

        let no_cache = build_restore_preview(&file, &device, None);
        assert_eq!(no_cache.byte_diff, None);

        let wrong_cache = sample_image(9);
        let ignored_cache = build_restore_preview(&file, &device, Some(&wrong_cache));
        assert_eq!(ignored_cache.byte_diff, None);

        let identical = build_restore_preview(&current, &device, Some(&current));
        assert!(identical.identical());
        assert!(identical.crc_equal);
        assert_eq!(identical.size_delta, 0);
        let diff = identical.byte_diff.expect("cached byte diff");
        assert!(diff.identical());
        assert_eq!(diff.differing_bytes, 0);
        assert_eq!(diff.first_difference, None);
    }

    #[test]
    fn restore_preview_for_absent_device_reports_creation() {
        let file = sample_image(5);
        let device = cal_status_for(false, &[]);
        let preview = build_restore_preview(&file, &device, Some(&file));
        assert!(!preview.device.present);
        assert_eq!(preview.device.bytes, 0);
        assert_eq!(preview.device.crc32, 0);
        assert_eq!(preview.size_delta, 5);
        assert!(!preview.crc_equal);
        assert!(!preview.identical());
        assert_eq!(preview.byte_diff, None);
    }

    #[test]
    fn calibration_identity_matches_presence_size_and_crc() {
        let current = sample_image(36);
        let status = cal_status_for(true, &current);
        let identity = CalibrationIdentity::from_status(&status);
        assert_eq!(identity, CalibrationIdentity::from_bytes(&current));

        let mut changed_crc = status.clone();
        changed_crc.crc32 ^= 1;
        assert_ne!(identity, CalibrationIdentity::from_status(&changed_crc));

        let mut changed_size = status.clone();
        changed_size.bytes += 1;
        assert_ne!(identity, CalibrationIdentity::from_status(&changed_size));

        let mut absent = status.clone();
        absent.present = false;
        absent.bytes = 99;
        absent.crc32 = 123;
        assert_eq!(
            CalibrationIdentity::from_status(&absent),
            CalibrationIdentity {
                present: false,
                bytes: 0,
                crc32: 0,
            }
        );
        assert_ne!(identity, CalibrationIdentity::from_status(&absent));

        let mut absent_other = absent.clone();
        absent_other.bytes = 0;
        absent_other.crc32 = 0;
        assert_eq!(
            CalibrationIdentity::from_status(&absent),
            CalibrationIdentity::from_status(&absent_other)
        );
    }

    #[test]
    fn classify_event_rejects_unexpected_reply_command() {
        let reply = Reply {
            seq: 7,
            command: Command::Ping,
            fields: Default::default(),
        };
        match classify_event(
            CadmEvent::Reply {
                reply,
                elapsed_ms: 3,
            },
            &Command::Info,
        ) {
            Terminal::Failure { kind, message } => {
                assert_eq!(kind, FailureKind::ProtocolViolation);
                assert!(message.contains("PING"));
                assert!(message.contains("INFO"));
            }
            Terminal::Reply(_) => panic!("mismatched reply command must not be accepted"),
        }
    }

    #[test]
    fn capability_requirements_disable_unsupported_workflows() {
        let panel = CalibrationPanel::new();
        assert!(!panel.supports_backup());
        assert!(!panel.supports_restore_preview());
        assert!(!panel.supports_restore());
        assert!(!panel.supports_cal_start());
        let reason = panel
            .capability_requirement_text("Restore preview", &["cal_status"])
            .expect("missing INFO disables workflows");
        assert!(reason.contains("until INFO"));

        let mut panel = CalibrationPanel::new();
        panel.info = Some(InfoReply {
            proto: 1,
            fw: "test".to_owned(),
            board: "rp2040".to_owned(),
            caps: vec!["cal_status".to_owned(), "cal_read".to_owned()],
        });
        assert!(panel.supports_backup());
        assert!(panel.supports_restore_preview());
        assert!(!panel.supports_restore());
        assert!(!panel.supports_cal_start());
        assert!(
            panel
                .capability_requirement_text("Backup", &["cal_status", "cal_read"])
                .is_none()
        );
        let reason = panel
            .capability_requirement_text("Calibration restore", &["cal_status", "cal_stage"])
            .expect("missing cal_stage disables restore");
        assert!(reason.contains("cal_stage"));
        let reason = panel
            .capability_requirement_text("Fresh calibration", &["cal_start"])
            .expect("missing cal_start disables CAL START");
        assert!(reason.contains("cal_start"));
    }

    fn pump_until(
        serial: &mut SerialPanel,
        panel: &mut CalibrationPanel,
        done: impl Fn(&CalibrationPanel) -> bool,
    ) {
        for _ in 0..5_000 {
            serial.tick(Instant::now());
            panel.tick(serial);
            if done(panel) {
                return;
            }
            thread::sleep(Duration::from_millis(1));
        }
        panic!(
            "timed out waiting for simulated CADM operation (connected={}, op_active={}, status={:?}, error={:?})",
            panel.connected,
            panel.op.is_some(),
            panel.status_message,
            panel.last_error
        );
    }

    fn pump_idle(serial: &mut SerialPanel, panel: &mut CalibrationPanel) {
        pump_until(serial, panel, |panel| panel.connected && panel.op.is_none());
    }

    #[test]
    fn confirmed_restore_rechecks_identity_before_any_mutating_command() {
        let previewed_device = sample_image(36);
        let restore_image = sample_image(20);
        let changed_device = sample_image(35);
        let plan = build_restore_plan(&restore_image).expect("restore plan");
        let op = RestoreOp {
            image: restore_image,
            preview_identity: CalibrationIdentity::from_bytes(&previewed_device),
            plan,
            phase: RestorePhase::RecheckStatus,
            after_error: None,
            commit_outcome_uncertain: false,
            cancel_requested: false,
        };
        let mut panel = CalibrationPanel::new();
        panel.connected = true;
        panel.op = Some(Operation::Restore(op));

        let mut fields = std::collections::BTreeMap::new();
        fields.insert("present".to_owned(), "1".to_owned());
        fields.insert("bytes".to_owned(), changed_device.len().to_string());
        fields.insert(
            "crc32".to_owned(),
            format!("{:08X}", crc32(&changed_device)),
        );
        let event = CadmEvent::Reply {
            reply: Reply {
                seq: 1,
                command: Command::CalStatus,
                fields,
            },
            elapsed_ms: 2,
        };
        let _ctx = egui::Context::default();
        let mut serial = SerialPanel::new(&_ctx, true);
        let Some(Operation::Restore(op)) = panel.op.take() else {
            panic!("restore operation missing");
        };
        panel.handle_restore(&mut serial, op, event);

        assert!(
            panel.op.is_none(),
            "identity mismatch must end the operation"
        );
        assert!(panel.cal_status.is_some());
        let error = panel
            .last_error
            .as_deref()
            .expect("identity mismatch error");
        assert!(error.contains("changed since preview"), "{error}");
        assert!(error.contains("nothing was written"), "{error}");
    }

    #[test]
    fn simulated_device_backup_preview_restore_cancel_and_cal_start_flow() {
        let dir = temp_dir("sim_flow");
        let _ctx = egui::Context::default();
        let mut serial = SerialPanel::new(&_ctx, true);
        let mut panel = CalibrationPanel::new();

        // Connecting only runs the read-only INFO -> STATUS -> CAL STATUS refresh.
        pump_until(&mut serial, &mut panel, |panel| {
            panel.connected
                && panel.info.is_some()
                && panel.status.is_some()
                && panel.cal_status.is_some()
                && panel.op.is_none()
        });
        assert!(panel.simulated);
        assert!(panel.last_error.is_none(), "{:?}", panel.last_error);
        assert!(
            panel
                .info
                .as_ref()
                .expect("INFO")
                .caps
                .iter()
                .any(|cap| cap == "cal_stage")
        );
        assert!(panel.supports_backup());
        assert!(panel.supports_restore());
        assert!(panel.supports_cal_start());
        assert!(
            panel.cached_current.is_none(),
            "connect must not read calibration data"
        );
        let cal_status = panel.cal_status.as_ref().expect("CAL STATUS");
        assert!(cal_status.present);
        assert_eq!(cal_status.bytes, 36);
        let cal_status_crc = cal_status.crc32;

        // Verified backup: CAL STATUS -> CAL READ -> assemble -> image + sidecar.
        let first_path = dir.join("device_backup.bin");
        panel.backup_path = first_path.display().to_string();
        panel.start_backup(&mut serial);
        pump_idle(&mut serial, &mut panel);
        assert!(panel.last_error.is_none(), "{:?}", panel.last_error);
        assert!(panel.status_message.contains("Backup verified and saved"));
        let first = load_backup(&first_path).expect("backup round-trip");
        assert_eq!(first.bytes.len(), 36);
        assert_eq!(first.crc32, cal_status_crc);
        assert_eq!(
            panel.cached_current.as_deref(),
            Some(first.bytes.as_slice())
        );
        assert_eq!(
            panel
                .last_backup
                .as_ref()
                .map(|saved| saved.image_path.clone()),
            Some(first_path.clone())
        );

        // A tampered image whose bytes no longer match its sidecar is rejected
        // locally, before any CADM command is sent.
        let mut tampered = first.bytes.clone();
        tampered[0] ^= 0x55;
        fs::write(&first_path, &tampered).expect("write tampered backup");
        panel.restore_path = first_path.display().to_string();
        panel.start_preview_restore(&mut serial);
        assert!(
            panel.op.is_none(),
            "tampered file must be rejected before CADM I/O"
        );
        assert!(panel.preview.is_none());
        assert!(
            panel
                .last_error
                .as_deref()
                .is_some_and(|error| error.contains("does not match")),
            "{:?}",
            panel.last_error
        );
        assert_eq!(
            panel.cal_status.as_ref().expect("status").crc32,
            first.crc32
        );

        // Build a valid, multi-chunk alternate backup and preview it against the
        // simulated device; cached current bytes enable the byte-level diff.
        let mut alternate = first.bytes.clone();
        for (index, byte) in alternate.iter_mut().enumerate() {
            *byte ^= (index as u8).wrapping_mul(3).wrapping_add(1);
        }
        alternate.extend((0..140).map(|index| ((index * 5) % 256) as u8));
        assert!(alternate.len() > 64);
        let alternate_path = dir.join("alternate.bin");
        let saved_alternate = save_backup(&alternate_path, &alternate).expect("save alternate");
        panel.restore_path = alternate_path.display().to_string();
        panel.start_preview_restore(&mut serial);
        pump_idle(&mut serial, &mut panel);
        assert!(panel.last_error.is_none(), "{:?}", panel.last_error);
        let preview = panel.preview.as_ref().expect("restore preview");
        assert_eq!(
            preview.preview.device,
            CalibrationIdentity::from_bytes(&first.bytes)
        );
        assert_eq!(preview.preview.file_bytes as usize, alternate.len());
        assert_eq!(preview.preview.file_crc32, saved_alternate.crc32);
        assert_eq!(
            preview.preview.size_delta,
            alternate.len() as i64 - first.bytes.len() as i64
        );
        assert!(!preview.preview.crc_equal);
        assert!(!preview.preview.identical());
        assert!(preview.preview.byte_diff.is_some());

        // Confirmed restore, then cancel while a WRITE chunk is in flight: the
        // host sends CAL STAGE ABORT and the simulated calibration stays intact.
        panel.start_confirmed_restore(&mut serial);
        let mut cancelled_during_write = false;
        for _ in 0..5_000 {
            serial.tick(Instant::now());
            panel.tick(&mut serial);
            if matches!(
                panel.op,
                Some(Operation::Restore(ref op))
                    if matches!(op.phase, RestorePhase::Write { .. })
            ) {
                panel.request_cancel();
                cancelled_during_write = true;
                break;
            }
            if panel.op.is_none() {
                break;
            }
            thread::sleep(Duration::from_millis(1));
        }
        assert!(
            cancelled_during_write,
            "restore should still be in a WRITE phase when cancelled: {:?}",
            panel.status_message
        );
        pump_idle(&mut serial, &mut panel);
        assert!(panel.last_error.is_none(), "{:?}", panel.last_error);
        assert!(panel.status_message.contains("cancelled"));
        assert_eq!(
            panel.cal_status.as_ref().expect("status").crc32,
            first.crc32
        );
        assert_eq!(
            panel.cached_current.as_deref(),
            Some(first.bytes.as_slice())
        );
        assert!(panel.preview.is_none());

        // Preview again, confirm, and complete BEGIN -> WRITEs -> COMMIT.
        panel.start_preview_restore(&mut serial);
        pump_idle(&mut serial, &mut panel);
        assert!(panel.preview.is_some());
        panel.start_confirmed_restore(&mut serial);
        pump_idle(&mut serial, &mut panel);
        assert!(panel.last_error.is_none(), "{:?}", panel.last_error);
        assert!(
            panel.status_message.contains("Restore committed"),
            "{:?}",
            panel.status_message
        );
        assert!(
            panel.status_message.ends_with("Device status refreshed."),
            "{:?}",
            panel.status_message
        );
        assert!(
            !panel.status_message.contains("Refreshing"),
            "stale refresh text: {:?}",
            panel.status_message
        );
        let restored_status = panel.cal_status.as_ref().expect("status");
        assert_eq!(restored_status.bytes as usize, alternate.len());
        assert_eq!(restored_status.crc32, saved_alternate.crc32);
        assert_eq!(panel.cached_current.as_deref(), Some(alternate.as_slice()));
        assert!(panel.preview.is_none());

        // Read the simulated device back to prove the committed bytes persisted.
        let verify_path = dir.join("after_restore.bin");
        panel.backup_path = verify_path.display().to_string();
        panel.start_backup(&mut serial);
        pump_idle(&mut serial, &mut panel);
        assert!(panel.last_error.is_none(), "{:?}", panel.last_error);
        let verified = load_backup(&verify_path).expect("restored backup");
        assert_eq!(verified.bytes, alternate);
        assert_eq!(verified.crc32, saved_alternate.crc32);

        // CAL START is sent only as a confirmed request; a second request while
        // the simulated device is calibrating reports the busy error clearly.
        panel.start_confirmed_cal_start(&mut serial);
        pump_idle(&mut serial, &mut panel);
        assert!(panel.last_error.is_none(), "{:?}", panel.last_error);
        assert!(panel.status_message.contains("CAL START accepted"));
        assert!(
            panel.status_message.ends_with("device status refreshed."),
            "{:?}",
            panel.status_message
        );
        assert!(
            !panel.status_message.contains("being refreshed"),
            "stale refresh text: {:?}",
            panel.status_message
        );
        panel.start_confirmed_cal_start(&mut serial);
        pump_idle(&mut serial, &mut panel);
        let error = panel.last_error.as_deref().expect("busy error");
        assert!(error.contains("CAL START was not accepted"), "{error}");
        assert!(error.contains("busy"), "{error}");

        drop(serial);
        let _ = fs::remove_dir_all(&dir);
    }

    fn restore_op_for_test(image: Vec<u8>, phase: RestorePhase) -> RestoreOp {
        let plan = build_restore_plan(&image).expect("restore plan");
        RestoreOp {
            image,
            preview_identity: CalibrationIdentity::from_bytes(&sample_image(36)),
            plan,
            phase,
            after_error: None,
            commit_outcome_uncertain: false,
            cancel_requested: false,
        }
    }

    #[test]
    fn restore_begin_write_failure_is_uncertain_and_sends_abort() {
        let image = sample_image(20);
        let op = restore_op_for_test(image, RestorePhase::Begin);
        let begin_cmd = op.plan.commands[0].clone();
        let mut panel = CalibrationPanel::new();
        panel.connected = true;
        let _ctx = egui::Context::default();
        let mut serial = SerialPanel::new(&_ctx, true);

        panel.handle_restore(
            &mut serial,
            op,
            CadmEvent::WriteFailed {
                command: begin_cmd,
                reason: "port write failed after line queued".to_owned(),
            },
        );
        let Some(Operation::Restore(op)) = panel.op.take() else {
            panic!("expected restore abort phase");
        };
        assert_eq!(op.phase, RestorePhase::Abort);
        assert!(
            op.after_error
                .as_deref()
                .is_some_and(|e| e.contains("uncertain"))
        );
        assert!(panel.status_message.contains("BEGIN outcome uncertain"));

        panel.handle_restore(
            &mut serial,
            op,
            CadmEvent::Reply {
                reply: Reply {
                    seq: 1,
                    command: Command::CalStageAbort,
                    fields: Default::default(),
                },
                elapsed_ms: 1,
            },
        );
        assert!(panel.op.is_none());
        let error = panel.last_error.as_deref().expect("error detail");
        assert!(error.contains("outcome is uncertain"), "{error}");
        assert!(
            error.contains("previous calibration remains in use"),
            "{error}"
        );
    }

    #[test]
    fn restore_commit_uncertain_failure_refreshes_status_without_claiming_old_calibration() {
        let image = sample_image(20);
        let op = restore_op_for_test(image, RestorePhase::Commit);
        let commit_cmd = op.plan.commands.last().cloned().expect("commit command");
        let mut panel = CalibrationPanel::new();
        panel.connected = true;
        let old = sample_image(36);
        panel.cal_status = Some(cal_status_for(true, &old));
        panel.cached_current = Some(old);
        let _ctx = egui::Context::default();
        let mut serial = SerialPanel::new(&_ctx, true);

        panel.handle_restore(
            &mut serial,
            op,
            CadmEvent::WriteFailed {
                command: commit_cmd,
                reason: "write timed out".to_owned(),
            },
        );
        let Some(Operation::Restore(op)) = panel.op.take() else {
            panic!("expected restore abort phase");
        };
        assert_eq!(op.phase, RestorePhase::Abort);
        assert!(op.commit_outcome_uncertain);
        assert!(panel.status_message.contains("COMMIT outcome unknown"));

        panel.handle_restore(
            &mut serial,
            op,
            CadmEvent::Reply {
                reply: Reply {
                    seq: 1,
                    command: Command::CalStageAbort,
                    fields: Default::default(),
                },
                elapsed_ms: 1,
            },
        );
        assert!(panel.cached_current.is_none());
        assert!(panel.cal_status.is_none());
        assert!(panel.preview.is_none());
        let error = panel.last_error.as_deref().expect("error detail");
        assert!(error.contains("COMMIT outcome is unknown"), "{error}");
        assert!(
            error.contains("does not confirm whether COMMIT succeeded"),
            "{error}"
        );
        assert!(
            !error.contains("previous calibration remains in use"),
            "{error}"
        );
        assert!(matches!(
            panel.op,
            Some(Operation::Refresh(ref op)) if op.preserve_message
        ));
        assert!(
            panel
                .status_message
                .contains("Restore COMMIT outcome is unknown")
        );
        assert!(
            panel
                .status_message
                .ends_with("Refreshing device status...")
        );
    }

    #[test]
    fn restore_commit_definitive_rejection_keeps_previous_calibration_wording() {
        use cad_mouse_core::proto_client::DeviceError;

        let image = sample_image(20);
        let op = restore_op_for_test(image, RestorePhase::Commit);
        let mut panel = CalibrationPanel::new();
        panel.connected = true;
        let _ctx = egui::Context::default();
        let mut serial = SerialPanel::new(&_ctx, true);

        panel.handle_restore(
            &mut serial,
            op,
            CadmEvent::DeviceError {
                error: DeviceError {
                    seq: 1,
                    code: "commit_failed".to_owned(),
                    detail: "staging invalid".to_owned(),
                },
                elapsed_ms: 1,
            },
        );
        let Some(Operation::Restore(op)) = panel.op.take() else {
            panic!("expected restore abort phase");
        };
        assert_eq!(op.phase, RestorePhase::Abort);
        assert!(!op.commit_outcome_uncertain);
        assert!(
            op.after_error
                .as_deref()
                .is_some_and(|e| e.contains("CAL STAGE COMMIT"))
        );

        panel.handle_restore(
            &mut serial,
            op,
            CadmEvent::Reply {
                reply: Reply {
                    seq: 2,
                    command: Command::CalStageAbort,
                    fields: Default::default(),
                },
                elapsed_ms: 1,
            },
        );
        assert!(panel.op.is_none());
        let error = panel.last_error.as_deref().expect("error detail");
        assert!(
            error.contains("previous calibration remains in use"),
            "{error}"
        );
    }

    #[test]
    fn cal_start_write_failure_reports_unknown_outcome() {
        let mut panel = CalibrationPanel::new();
        panel.connected = true;
        let _ctx = egui::Context::default();
        let mut serial = SerialPanel::new(&_ctx, true);

        panel.handle_cal_start(
            &mut serial,
            CalStartOp,
            CadmEvent::WriteFailed {
                command: Command::CalStart,
                reason: "line may have been partially sent".to_owned(),
            },
        );
        assert!(panel.op.is_none());
        let error = panel.last_error.as_deref().expect("error detail");
        assert!(error.contains("CAL START outcome is unknown"), "{error}");
        assert!(error.contains("may have started calibration"), "{error}");
        assert!(!error.contains("was not accepted"), "{error}");
    }
}
