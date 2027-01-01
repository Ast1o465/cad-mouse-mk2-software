//! Versioned CAD Mouse MK2 device protocol (`CADM v1`), host-side model.
//!
//! This module only builds and validates ASCII protocol lines. It performs no
//! I/O and is not wired to the device yet; firmware support for these commands
//! will be added on a separate development build and flashed only with explicit
//! user consent.
//!
//! Wire format (one message per `\n`-terminated line, fields separated by single
//! spaces, printable ASCII only):
//!
//! ```text
//! CADM v1 <seq> <COMMAND> [<arguments>...] *<CRC16>
//! CADM v1 <seq> OK <COMMAND> [<key=value>...] *<CRC16>
//! CADM v1 <seq> ERR <error_code> [<detail>...] *<CRC16>
//! ```
//!
//! `<CRC16>` is CRC-16/CCITT-FALSE (polynomial `0x1021`, initial value
//! `0xFFFF`, no final XOR) over the ASCII bytes of the frame before the
//! separating space and `*<CRC16>`, formatted as four uppercase hex digits.
//! For example, the checksum of `CADM v1 1 PING` covers exactly those 15 bytes.
//!
//! Read-only commands (`PING`, `INFO`, `STATUS`, `CAL STATUS`, `CAL READ`)
//! never change device state. Mutating commands (`CAL START` and the
//! `CAL STAGE ...` restore flow) must only run after an explicit user action.

use std::collections::BTreeMap;

use thiserror::Error;

/// Fixed prefix of every protocol line.
pub const PROTOCOL_PREFIX: &str = "CADM";
/// Protocol version described by this module.
pub const PROTOCOL_VERSION: u32 = 1;
/// Maximum payload bytes carried in one `CAL READ` reply or `CAL STAGE WRITE`.
pub const MAX_CHUNK_BYTES: usize = 64;
/// Maximum protocol line length (excluding the terminating newline).
pub const MAX_LINE_LEN: usize = 256;
/// Upper bound on a staged calibration restore image (`CAL STAGE BEGIN`).
///
/// The current `/calibration.bin` is 36 bytes (`float[3]` magnetic moments plus
/// `float[6]` offsets); the limit leaves room for future format growth while
/// keeping a restore bounded in flash and RAM.
pub const MAX_STAGED_CALIBRATION_BYTES: u32 = 4096;
/// Upper bound on a staged configuration block (`CFG STAGE BEGIN`).
///
/// A version 1 block is 84 bytes; the limit leaves room for format growth
/// while keeping the staging file and transfer bounded.
pub const MAX_STAGED_CONFIG_BYTES: u32 = 256;

/// Error codes used in `CADM v1` `ERR` replies.
///
/// The payload layout is `ERR <error_code> [detail...]`; the host treats unknown
/// codes as generic failures and shows the code plus detail to the user.
pub mod error_codes {
    /// Line checksum did not match (always sent with sequence `0`).
    pub const BAD_CHECKSUM: &str = "bad_checksum";
    /// Line could not be decoded (framing, characters, length; sequence `0`).
    pub const BAD_LINE: &str = "bad_line";
    /// Command arguments are missing, malformed, or out of range.
    pub const BAD_ARGS: &str = "bad_args";
    /// The command name is not supported by this firmware.
    pub const UNKNOWN_COMMAND: &str = "unknown_command";
    /// The protocol version in the line is not supported.
    pub const UNSUPPORTED_VERSION: &str = "unsupported_version";
    /// A calibration run or another blocking operation is in progress.
    pub const BUSY: &str = "busy";
    /// No `/calibration.bin` exists on the device.
    pub const NO_CALIBRATION: &str = "no_calibration";
    /// No `/config.bin` exists on the device.
    pub const NO_CONFIG: &str = "no_config";
    /// Offset or length is outside the target file or image.
    pub const OUT_OF_RANGE: &str = "out_of_range";
    /// A calibration stage (restore upload) is already active.
    pub const STAGE_ACTIVE: &str = "stage_active";
    /// No calibration stage is active.
    pub const NO_STAGE: &str = "no_stage";
    /// `CAL STAGE COMMIT` was sent before all announced bytes were written.
    pub const STAGE_INCOMPLETE: &str = "stage_incomplete";
    /// Staged image CRC-32 does not match the value from `CAL STAGE BEGIN`.
    pub const STAGE_CRC_MISMATCH: &str = "stage_crc_mismatch";
    /// Staged configuration block failed magic/version/CRC-32/range validation.
    pub const INVALID_CONFIG: &str = "invalid_config";
    /// LittleFS read/write/rename failed.
    pub const STORAGE_ERROR: &str = "storage_error";
    /// Calibration collection or optimization failed (existing file kept).
    pub const CALIBRATION_FAILED: &str = "calibration_failed";
    /// Unexpected internal firmware error.
    pub const INTERNAL: &str = "internal";
}

/// CRC-16/CCITT-FALSE over `data`.
pub fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc = 0xFFFFu16;
    for &byte in data {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// Message direction/kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MessageKind {
    /// Host-to-device command.
    Command,
    /// Device success reply.
    Ok,
    /// Device error reply.
    Error,
}

/// Decoded protocol line.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Message {
    /// Sequence number chosen by the host and echoed by the device (`0` is
    /// reserved for device-originated errors about unparseable requests).
    pub seq: u16,
    /// Message kind.
    pub kind: MessageKind,
    /// Command with arguments for [`MessageKind::Command`], or the reply
    /// payload for `OK`/`ERR` (including the command name).
    pub body: String,
}

impl Message {
    /// Splits the body into its first token and the remaining text.
    pub fn split_first(&self) -> (&str, &str) {
        self.body
            .split_once(' ')
            .unwrap_or((self.body.as_str(), ""))
    }

    /// Returns `(error_code, detail)` for an error reply.
    pub fn error_details(&self) -> Option<(&str, &str)> {
        if self.kind != MessageKind::Error {
            return None;
        }
        Some(self.split_first())
    }
}

/// Errors from parsing or building protocol lines.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum ProtocolError {
    /// Line exceeds [`MAX_LINE_LEN`].
    #[error("line is longer than {MAX_LINE_LEN} bytes")]
    LineTooLong,
    /// Line does not start with `CADM`.
    #[error("line must start with 'CADM'")]
    BadPrefix,
    /// Version token is missing or not `v<number>`.
    #[error("invalid protocol version token")]
    BadVersion,
    /// Protocol version is not supported by this build.
    #[error("unsupported protocol version {0}")]
    UnsupportedVersion(u32),
    /// Sequence number is missing or not a decimal `u16`.
    #[error("invalid sequence number")]
    InvalidSequence,
    /// Sequence number `0` is reserved for device-originated errors.
    #[error("sequence number 0 is reserved for device-originated errors")]
    ReservedSequence,
    /// Message body or required reply payload is empty.
    #[error("message body is empty")]
    EmptyBody,
    /// Text contains forbidden characters, double spaces or leading/trailing spaces.
    #[error("invalid spacing or token characters")]
    InvalidToken,
    /// Checksum delimiter or digits are missing.
    #[error("missing *CCCC checksum")]
    MissingChecksum,
    /// Checksum is not exactly four hex digits.
    #[error("checksum must be 4 hex digits")]
    BadChecksumFormat,
    /// CRC does not match the payload.
    #[error("checksum mismatch: expected {expected:04X}, computed {actual:04X}")]
    ChecksumMismatch {
        /// Checksum written in the line.
        expected: u16,
        /// Checksum computed over the payload.
        actual: u16,
    },
    /// Unknown command name.
    #[error("unknown command '{0}'")]
    UnknownCommand(String),
    /// Command arguments are missing, malformed or out of range.
    #[error("bad arguments: {0}")]
    BadArguments(String),
}

/// One host command supported by the protocol.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Command {
    /// Liveness check: `PING`.
    Ping,
    /// Firmware, board and capability information: `INFO`.
    Info,
    /// Runtime state and sensor health: `STATUS`.
    Status,
    /// Calibration presence and statistics: `CAL STATUS`.
    CalStatus,
    /// Read a chunk of the saved calibration file (backup): `CAL READ`.
    CalRead {
        /// Byte offset into `/calibration.bin`.
        offset: u32,
        /// Number of bytes to read, `1..=MAX_CHUNK_BYTES`.
        length: u16,
    },
    /// Start a fresh calibration (mutating; requires explicit user action).
    CalStart,
    /// Begin staging a calibration restore (mutating).
    CalStageBegin {
        /// Total size of the calibration file to restore.
        total_bytes: u32,
        /// CRC-32 of the complete calibration file.
        crc32: u32,
    },
    /// Write one chunk to the staging file (mutating).
    CalStageWrite {
        /// Byte offset within the calibration file.
        offset: u32,
        /// Chunk bytes, `1..=MAX_CHUNK_BYTES`.
        data: Vec<u8>,
    },
    /// Validate and atomically replace `/calibration.bin` (mutating).
    CalStageCommit,
    /// Discard the staging file (mutating).
    CalStageAbort,
    /// Stored configuration presence, CRC and active source: `CFG STATUS`.
    CfgStatus,
    /// Read a chunk of the stored configuration file: `CFG READ`.
    CfgRead {
        /// Byte offset into `/config.bin`.
        offset: u32,
        /// Number of bytes to read, `1..=MAX_CHUNK_BYTES`.
        length: u16,
    },
    /// Erase the stored configuration and restore defaults (mutating).
    CfgReset,
    /// Begin staging a configuration write (mutating).
    CfgStageBegin {
        /// Total size of the configuration block to write.
        total_bytes: u32,
        /// CRC-32 of the complete configuration block.
        crc32: u32,
    },
    /// Write one chunk to the configuration staging file (mutating).
    CfgStageWrite {
        /// Byte offset within the configuration block.
        offset: u32,
        /// Chunk bytes, `1..=MAX_CHUNK_BYTES`.
        data: Vec<u8>,
    },
    /// Validate, replace and atomically commit the configuration (mutating).
    CfgStageCommit,
    /// Discard the configuration staging file (mutating).
    CfgStageAbort,
}

impl Command {
    /// Canonical command name as it appears in frames and `OK` reply bodies.
    pub fn name(&self) -> &'static str {
        match self {
            Self::Ping => "PING",
            Self::Info => "INFO",
            Self::Status => "STATUS",
            Self::CalStatus => "CAL STATUS",
            Self::CalRead { .. } => "CAL READ",
            Self::CalStart => "CAL START",
            Self::CalStageBegin { .. } => "CAL STAGE BEGIN",
            Self::CalStageWrite { .. } => "CAL STAGE WRITE",
            Self::CalStageCommit => "CAL STAGE COMMIT",
            Self::CalStageAbort => "CAL STAGE ABORT",
            Self::CfgStatus => "CFG STATUS",
            Self::CfgRead { .. } => "CFG READ",
            Self::CfgReset => "CFG RESET",
            Self::CfgStageBegin { .. } => "CFG STAGE BEGIN",
            Self::CfgStageWrite { .. } => "CFG STAGE WRITE",
            Self::CfgStageCommit => "CFG STAGE COMMIT",
            Self::CfgStageAbort => "CFG STAGE ABORT",
        }
    }

    /// True for commands that change device state or stored calibration.
    ///
    /// Every mutating command requires an explicit user confirmation in the
    /// host application; nothing here runs automatically on connect.
    pub fn is_mutating(&self) -> bool {
        matches!(
            self,
            Self::CalStart
                | Self::CalStageBegin { .. }
                | Self::CalStageWrite { .. }
                | Self::CalStageCommit
                | Self::CalStageAbort
                | Self::CfgReset
                | Self::CfgStageBegin { .. }
                | Self::CfgStageWrite { .. }
                | Self::CfgStageCommit
                | Self::CfgStageAbort
        )
    }

    /// Formats the command and arguments without frame, sequence or checksum.
    pub fn encode_body(&self) -> Result<String, ProtocolError> {
        match self {
            Self::Ping => Ok("PING".to_owned()),
            Self::Info => Ok("INFO".to_owned()),
            Self::Status => Ok("STATUS".to_owned()),
            Self::CalStatus => Ok("CAL STATUS".to_owned()),
            Self::CalRead { offset, length } => {
                if *length == 0 || usize::from(*length) > MAX_CHUNK_BYTES {
                    return Err(ProtocolError::BadArguments(format!(
                        "CAL READ length must be 1..={MAX_CHUNK_BYTES}"
                    )));
                }
                if offset.checked_add(u32::from(*length)).is_none() {
                    return Err(ProtocolError::BadArguments(
                        "CAL READ offset+length overflows".to_owned(),
                    ));
                }
                Ok(format!("CAL READ {offset} {length}"))
            }
            Self::CalStart => Ok("CAL START".to_owned()),
            Self::CalStageBegin { total_bytes, crc32 } => {
                if *total_bytes == 0 || *total_bytes > MAX_STAGED_CALIBRATION_BYTES {
                    return Err(ProtocolError::BadArguments(format!(
                        "CAL STAGE BEGIN total_bytes must be 1..={MAX_STAGED_CALIBRATION_BYTES}"
                    )));
                }
                Ok(format!("CAL STAGE BEGIN {total_bytes} {crc32:08X}"))
            }
            Self::CalStageWrite { offset, data } => {
                if data.is_empty() || data.len() > MAX_CHUNK_BYTES {
                    return Err(ProtocolError::BadArguments(format!(
                        "CAL STAGE WRITE data must be 1..={MAX_CHUNK_BYTES} bytes"
                    )));
                }
                if offset.checked_add(data.len() as u32).is_none() {
                    return Err(ProtocolError::BadArguments(
                        "CAL STAGE WRITE offset+length overflows".to_owned(),
                    ));
                }
                Ok(format!("CAL STAGE WRITE {offset} {}", encode_hex(data)))
            }
            Self::CalStageCommit => Ok("CAL STAGE COMMIT".to_owned()),
            Self::CalStageAbort => Ok("CAL STAGE ABORT".to_owned()),
            Self::CfgStatus => Ok("CFG STATUS".to_owned()),
            Self::CfgRead { offset, length } => {
                if *length == 0 || usize::from(*length) > MAX_CHUNK_BYTES {
                    return Err(ProtocolError::BadArguments(format!(
                        "CFG READ length must be 1..={MAX_CHUNK_BYTES}"
                    )));
                }
                if offset.checked_add(u32::from(*length)).is_none() {
                    return Err(ProtocolError::BadArguments(
                        "CFG READ offset+length overflows".to_owned(),
                    ));
                }
                Ok(format!("CFG READ {offset} {length}"))
            }
            Self::CfgReset => Ok("CFG RESET".to_owned()),
            Self::CfgStageBegin { total_bytes, crc32 } => {
                if *total_bytes == 0 || *total_bytes > MAX_STAGED_CONFIG_BYTES {
                    return Err(ProtocolError::BadArguments(format!(
                        "CFG STAGE BEGIN total_bytes must be 1..={MAX_STAGED_CONFIG_BYTES}"
                    )));
                }
                Ok(format!("CFG STAGE BEGIN {total_bytes} {crc32:08X}"))
            }
            Self::CfgStageWrite { offset, data } => {
                if data.is_empty() || data.len() > MAX_CHUNK_BYTES {
                    return Err(ProtocolError::BadArguments(format!(
                        "CFG STAGE WRITE data must be 1..={MAX_CHUNK_BYTES} bytes"
                    )));
                }
                if offset.checked_add(data.len() as u32).is_none() {
                    return Err(ProtocolError::BadArguments(
                        "CFG STAGE WRITE offset+length overflows".to_owned(),
                    ));
                }
                Ok(format!("CFG STAGE WRITE {offset} {}", encode_hex(data)))
            }
            Self::CfgStageCommit => Ok("CFG STAGE COMMIT".to_owned()),
            Self::CfgStageAbort => Ok("CFG STAGE ABORT".to_owned()),
        }
    }

    /// Parses a command body (without frame, sequence or checksum).
    pub fn parse(body: &str) -> Result<Self, ProtocolError> {
        let tokens: Vec<&str> = body.split(' ').collect();
        match tokens.as_slice() {
            ["PING"] => Ok(Self::Ping),
            ["INFO"] => Ok(Self::Info),
            ["STATUS"] => Ok(Self::Status),
            ["CAL", "STATUS"] => Ok(Self::CalStatus),
            ["CAL", "READ", offset, length] => Ok(Self::CalRead {
                offset: parse_u32(offset, "CAL READ offset")?,
                length: parse_u32(length, "CAL READ length").and_then(|value| {
                    u16::try_from(value).map_err(|_| {
                        ProtocolError::BadArguments("CAL READ length is out of range".to_owned())
                    })
                })?,
            }),
            ["CAL", "START"] => Ok(Self::CalStart),
            ["CAL", "STAGE", "BEGIN", total_bytes, crc32] => Ok(Self::CalStageBegin {
                total_bytes: parse_u32(total_bytes, "CAL STAGE BEGIN total_bytes")?,
                crc32: parse_hex_u32(crc32, "CAL STAGE BEGIN crc32")?,
            }),
            ["CAL", "STAGE", "WRITE", offset, data] => Ok(Self::CalStageWrite {
                offset: parse_u32(offset, "CAL STAGE WRITE offset")?,
                data: decode_hex(data)?,
            }),
            ["CAL", "STAGE", "COMMIT"] => Ok(Self::CalStageCommit),
            ["CAL", "STAGE", "ABORT"] => Ok(Self::CalStageAbort),
            ["CFG", "STATUS"] => Ok(Self::CfgStatus),
            ["CFG", "READ", offset, length] => Ok(Self::CfgRead {
                offset: parse_u32(offset, "CFG READ offset")?,
                length: parse_u32(length, "CFG READ length").and_then(|value| {
                    u16::try_from(value).map_err(|_| {
                        ProtocolError::BadArguments("CFG READ length is out of range".to_owned())
                    })
                })?,
            }),
            ["CFG", "RESET"] => Ok(Self::CfgReset),
            ["CFG", "STAGE", "BEGIN", total_bytes, crc32] => Ok(Self::CfgStageBegin {
                total_bytes: parse_u32(total_bytes, "CFG STAGE BEGIN total_bytes")?,
                crc32: parse_hex_u32(crc32, "CFG STAGE BEGIN crc32")?,
            }),
            ["CFG", "STAGE", "WRITE", offset, data] => Ok(Self::CfgStageWrite {
                offset: parse_u32(offset, "CFG STAGE WRITE offset")?,
                data: decode_hex(data)?,
            }),
            ["CFG", "STAGE", "COMMIT"] => Ok(Self::CfgStageCommit),
            ["CFG", "STAGE", "ABORT"] => Ok(Self::CfgStageAbort),
            [first, ..] if !matches!(*first, "PING" | "INFO" | "STATUS" | "CAL" | "CFG") => {
                Err(ProtocolError::UnknownCommand((*first).to_owned()))
            }
            _ => Err(ProtocolError::BadArguments(format!(
                "unrecognized or malformed command '{body}'"
            ))),
        }
    }

    /// Validates parsed arguments the same way [`Self::encode_body`] does.
    pub fn validate(&self) -> Result<(), ProtocolError> {
        if let Self::CalRead { length, .. } = self
            && (*length == 0 || usize::from(*length) > MAX_CHUNK_BYTES)
        {
            return Err(ProtocolError::BadArguments(format!(
                "CAL READ length must be 1..={MAX_CHUNK_BYTES}"
            )));
        }
        if let Self::CalStageBegin { total_bytes, .. } = self
            && (*total_bytes == 0 || *total_bytes > MAX_STAGED_CALIBRATION_BYTES)
        {
            return Err(ProtocolError::BadArguments(format!(
                "CAL STAGE BEGIN total_bytes must be 1..={MAX_STAGED_CALIBRATION_BYTES}"
            )));
        }
        if let Self::CalStageWrite { data, .. } = self
            && (data.is_empty() || data.len() > MAX_CHUNK_BYTES)
        {
            return Err(ProtocolError::BadArguments(format!(
                "CAL STAGE WRITE data must be 1..={MAX_CHUNK_BYTES} bytes"
            )));
        }
        self.encode_body().map(|_| ())
    }
}

/// Encodes a host request line (including the trailing `\n`).
///
/// `seq` must be non-zero; sequence `0` is reserved for device-originated
/// errors about lines that could not be associated with a request.
pub fn encode_request(seq: u16, command: &Command) -> Result<String, ProtocolError> {
    if seq == 0 {
        return Err(ProtocolError::ReservedSequence);
    }
    let body = command.encode_body()?;
    encode_frame(seq, None, &body)
}

/// Encodes a successful device reply line (including the trailing `\n`).
///
/// `body` is the command name plus optional `key=value` fields, for example
/// `"INFO proto=1 fw=0.3.0-dev board=rp2040"`.
pub fn encode_ok(seq: u16, body: &str) -> Result<String, ProtocolError> {
    validate_body(body)?;
    encode_frame(seq, Some("OK"), body)
}

/// Encodes an error device reply line (including the trailing `\n`).
///
/// `detail` may be empty; `code` should be a lowercase snake_case token.
pub fn encode_error(seq: u16, code: &str, detail: &str) -> Result<String, ProtocolError> {
    if code.is_empty() || code.contains(' ') {
        return Err(ProtocolError::InvalidToken);
    }
    let body = if detail.is_empty() {
        code.to_owned()
    } else {
        format!("{code} {detail}")
    };
    validate_body(&body)?;
    encode_frame(seq, Some("ERR"), &body)
}

fn encode_frame(seq: u16, kind: Option<&str>, body: &str) -> Result<String, ProtocolError> {
    let payload = match kind {
        Some(kind) => format!("{PROTOCOL_PREFIX} v{PROTOCOL_VERSION} {seq} {kind} {body}"),
        None => format!("{PROTOCOL_PREFIX} v{PROTOCOL_VERSION} {seq} {body}"),
    };
    if payload.len() + " *CCCC".len() > MAX_LINE_LEN {
        return Err(ProtocolError::LineTooLong);
    }
    let crc = crc16_ccitt(payload.as_bytes());
    Ok(format!("{payload} *{crc:04X}\n"))
}

fn validate_body(body: &str) -> Result<(), ProtocolError> {
    if body.is_empty() {
        return Err(ProtocolError::EmptyBody);
    }
    if !body
        .bytes()
        .all(|byte| byte == b' ' || (0x21..=0x7E).contains(&byte))
    {
        return Err(ProtocolError::InvalidToken);
    }
    if body.starts_with(' ') || body.ends_with(' ') || body.contains("  ") {
        return Err(ProtocolError::InvalidToken);
    }
    Ok(())
}

/// Decodes and validates one protocol line (with or without trailing newline).
///
/// `OK` bodies contain the command name and payload fields; `ERR` bodies
/// contain the error code and optional detail; command bodies contain the
/// command name and arguments.
pub fn decode_line(line: &str) -> Result<Message, ProtocolError> {
    let line = line.trim_end_matches(['\r', '\n']);
    if line.len() > MAX_LINE_LEN {
        return Err(ProtocolError::LineTooLong);
    }
    if !line
        .bytes()
        .all(|byte| byte == b' ' || (0x21..=0x7E).contains(&byte))
    {
        return Err(ProtocolError::InvalidToken);
    }
    let Some((payload_and_space, crc_text)) = line.rsplit_once('*') else {
        return Err(ProtocolError::MissingChecksum);
    };
    let Some(payload) = payload_and_space.strip_suffix(' ') else {
        return Err(ProtocolError::InvalidToken);
    };
    if crc_text.len() != 4 || !crc_text.bytes().all(|byte| byte.is_ascii_hexdigit()) {
        return Err(ProtocolError::BadChecksumFormat);
    }
    let expected =
        u16::from_str_radix(crc_text, 16).map_err(|_| ProtocolError::BadChecksumFormat)?;
    let actual = crc16_ccitt(payload.as_bytes());
    if actual != expected {
        return Err(ProtocolError::ChecksumMismatch { expected, actual });
    }
    if payload.split(' ').any(|part| part.is_empty()) {
        return Err(ProtocolError::InvalidToken);
    }

    let mut parts = payload.split(' ');
    if parts.next() != Some(PROTOCOL_PREFIX) {
        return Err(ProtocolError::BadPrefix);
    }
    let version_token = parts.next().ok_or(ProtocolError::BadVersion)?;
    let version_text = version_token
        .strip_prefix('v')
        .ok_or(ProtocolError::BadVersion)?;
    if version_text.is_empty() || !version_text.bytes().all(|byte| byte.is_ascii_digit()) {
        return Err(ProtocolError::BadVersion);
    }
    let version: u32 = version_text
        .parse()
        .map_err(|_| ProtocolError::BadVersion)?;
    if version != PROTOCOL_VERSION {
        return Err(ProtocolError::UnsupportedVersion(version));
    }

    let seq_token = parts.next().ok_or(ProtocolError::InvalidSequence)?;
    if seq_token.is_empty() || !seq_token.bytes().all(|byte| byte.is_ascii_digit()) {
        return Err(ProtocolError::InvalidSequence);
    }
    let seq: u16 = seq_token
        .parse()
        .map_err(|_| ProtocolError::InvalidSequence)?;

    let kind_token = parts.next().ok_or(ProtocolError::EmptyBody)?;
    let rest = parts.collect::<Vec<_>>().join(" ");
    let (kind, body) = match kind_token {
        "OK" => {
            if rest.is_empty() {
                return Err(ProtocolError::EmptyBody);
            }
            (MessageKind::Ok, rest)
        }
        "ERR" => {
            if rest.is_empty() {
                return Err(ProtocolError::EmptyBody);
            }
            (MessageKind::Error, rest)
        }
        command => {
            let body = if rest.is_empty() {
                command.to_owned()
            } else {
                format!("{command} {rest}")
            };
            (MessageKind::Command, body)
        }
    };
    Ok(Message { seq, kind, body })
}

/// Parses space-separated `key=value` tokens into a map.
///
/// Keys and values must be non-empty, every token must contain exactly one
/// `=`, and duplicate keys are rejected.
pub fn parse_fields(text: &str) -> Result<BTreeMap<&str, &str>, ProtocolError> {
    if text.is_empty() {
        return Ok(BTreeMap::new());
    }
    if text.starts_with(' ') || text.ends_with(' ') || text.contains("  ") {
        return Err(ProtocolError::InvalidToken);
    }
    let mut fields = BTreeMap::new();
    for token in text.split(' ') {
        let Some((key, value)) = token.split_once('=') else {
            return Err(ProtocolError::InvalidToken);
        };
        if key.is_empty() || value.is_empty() || value.contains('=') {
            return Err(ProtocolError::InvalidToken);
        }
        if fields.insert(key, value).is_some() {
            return Err(ProtocolError::InvalidToken);
        }
    }
    Ok(fields)
}

fn parse_u32(text: &str, name: &str) -> Result<u32, ProtocolError> {
    if text.is_empty() || !text.bytes().all(|byte| byte.is_ascii_digit()) {
        return Err(ProtocolError::BadArguments(format!(
            "{name} must be a decimal u32"
        )));
    }
    text.parse::<u32>()
        .map_err(|_| ProtocolError::BadArguments(format!("{name} is out of range")))
}

fn parse_hex_u32(text: &str, name: &str) -> Result<u32, ProtocolError> {
    if text.len() != 8 || !text.bytes().all(|byte| byte.is_ascii_hexdigit()) {
        return Err(ProtocolError::BadArguments(format!(
            "{name} must be 8 hex digits"
        )));
    }
    u32::from_str_radix(text, 16)
        .map_err(|_| ProtocolError::BadArguments(format!("{name} is out of range")))
}

fn encode_hex(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len() * 2);
    for &byte in bytes {
        out.push(char::from(b"0123456789ABCDEF"[usize::from(byte >> 4)]));
        out.push(char::from(b"0123456789ABCDEF"[usize::from(byte & 0x0F)]));
    }
    out
}

fn decode_hex(text: &str) -> Result<Vec<u8>, ProtocolError> {
    if text.is_empty() || !text.len().is_multiple_of(2) {
        return Err(ProtocolError::BadArguments(
            "hex data must have an even, non-zero number of digits".to_owned(),
        ));
    }
    if !text.bytes().all(|byte| byte.is_ascii_hexdigit()) {
        return Err(ProtocolError::BadArguments(
            "hex data contains a non-hex digit".to_owned(),
        ));
    }
    let bytes = text.as_bytes();
    let mut out = Vec::with_capacity(bytes.len() / 2);
    for pair in bytes.as_chunks::<2>().0 {
        let high = hex_nibble(pair[0])
            .ok_or_else(|| ProtocolError::BadArguments("invalid hex byte".to_owned()))?;
        let low = hex_nibble(pair[1])
            .ok_or_else(|| ProtocolError::BadArguments("invalid hex byte".to_owned()))?;
        out.push((high << 4) | low);
    }
    Ok(out)
}

fn hex_nibble(byte: u8) -> Option<u8> {
    match byte {
        b'0'..=b'9' => Some(byte - b'0'),
        b'a'..=b'f' => Some(byte - b'a' + 10),
        b'A'..=b'F' => Some(byte - b'A' + 10),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn raw_frame(payload: &str) -> String {
        format!("{payload} *{:04X}", crc16_ccitt(payload.as_bytes()))
    }

    #[test]
    fn crc16_ccitt_matches_standard_test_vector() {
        assert_eq!(crc16_ccitt(b"123456789"), 0x29B1);
        assert_eq!(crc16_ccitt(b""), 0xFFFF);
    }

    #[test]
    fn all_command_variants_round_trip_through_frames() {
        let commands = vec![
            Command::Ping,
            Command::Info,
            Command::Status,
            Command::CalStatus,
            Command::CalRead {
                offset: 0,
                length: MAX_CHUNK_BYTES as u16,
            },
            Command::CalStart,
            Command::CalStageBegin {
                total_bytes: 1024,
                crc32: 0xDEAD_BEEF,
            },
            Command::CalStageWrite {
                offset: 128,
                data: (0..MAX_CHUNK_BYTES as u8).collect(),
            },
            Command::CalStageCommit,
            Command::CalStageAbort,
            Command::CfgStatus,
            Command::CfgRead {
                offset: 0,
                length: MAX_CHUNK_BYTES as u16,
            },
            Command::CfgReset,
            Command::CfgStageBegin {
                total_bytes: MAX_STAGED_CONFIG_BYTES,
                crc32: 0xDEAD_BEEF,
            },
            Command::CfgStageWrite {
                offset: 64,
                data: (0..MAX_CHUNK_BYTES as u8).collect(),
            },
            Command::CfgStageCommit,
            Command::CfgStageAbort,
        ];
        for command in commands {
            let line = encode_request(7, &command).expect("encode request");
            assert!(line.ends_with('\n'));
            assert!(
                line.len() <= MAX_LINE_LEN + 1,
                "line too long: {}",
                line.len()
            );
            let decoded = decode_line(&line).expect("decode request");
            assert_eq!(decoded.seq, 7);
            assert_eq!(decoded.kind, MessageKind::Command);
            let parsed = Command::parse(&decoded.body).expect("parse command");
            assert_eq!(parsed, command);
            assert_eq!(parsed.encode_body().expect("encode body"), decoded.body);
        }
    }

    #[test]
    fn ok_and_error_replies_decode_fields_and_details() {
        let ok = encode_ok(42, "INFO proto=1 fw=0.3.0-dev board=rp2040 caps=led,cal")
            .expect("encode ok");
        let decoded = decode_line(ok.trim_end()).expect("decode ok");
        assert_eq!(decoded.seq, 42);
        assert_eq!(decoded.kind, MessageKind::Ok);
        assert_eq!(decoded.split_first().0, "INFO");
        let fields = parse_fields(decoded.split_first().1).expect("fields");
        assert_eq!(fields.get("proto"), Some(&"1"));
        assert_eq!(fields.get("fw"), Some(&"0.3.0-dev"));
        assert_eq!(fields.get("board"), Some(&"rp2040"));
        assert_eq!(fields.get("caps"), Some(&"led,cal"));

        let error = encode_error(42, "bad_checksum", "").expect("encode error");
        let decoded = decode_line(&error).expect("decode error");
        assert_eq!(decoded.kind, MessageKind::Error);
        assert_eq!(decoded.error_details(), Some(("bad_checksum", "")));

        let error = encode_error(0, "bad_args", "length must be 1..=64").expect("encode error");
        let decoded = decode_line(&error).expect("decode error");
        assert_eq!(decoded.seq, 0);
        assert_eq!(
            decoded.error_details(),
            Some(("bad_args", "length must be 1..=64"))
        );
    }

    #[test]
    fn decoder_rejects_corrupted_unsupported_and_malformed_lines() {
        let valid = raw_frame("CADM v1 9 PING");
        assert_eq!(
            decode_line(&valid).expect("decode").kind,
            MessageKind::Command
        );

        let corrupted = raw_frame("CADM v1 9 PING").replace("PING", "PONG");
        assert!(matches!(
            decode_line(&corrupted),
            Err(ProtocolError::ChecksumMismatch { .. })
        ));
        assert_eq!(
            decode_line("CADM v1 9 PING"),
            Err(ProtocolError::MissingChecksum)
        );
        assert_eq!(
            decode_line("CADM v1 9 PING *XYZ"),
            Err(ProtocolError::BadChecksumFormat)
        );
        assert_eq!(
            decode_line(&raw_frame("XXXX v1 9 PING")),
            Err(ProtocolError::BadPrefix)
        );
        assert_eq!(
            decode_line(&raw_frame("CADM v2 9 PING")),
            Err(ProtocolError::UnsupportedVersion(2))
        );
        assert_eq!(
            decode_line(&raw_frame("CADM one 9 PING")),
            Err(ProtocolError::BadVersion)
        );
        assert_eq!(
            decode_line(&raw_frame("CADM v1 x PING")),
            Err(ProtocolError::InvalidSequence)
        );
        assert_eq!(
            decode_line(&raw_frame("CADM v1 65536 PING")),
            Err(ProtocolError::InvalidSequence)
        );
        assert_eq!(
            decode_line(&raw_frame("CADM v1 9  PING")),
            Err(ProtocolError::InvalidToken)
        );
        assert_eq!(
            decode_line(&raw_frame("CADM v1 9 OK")),
            Err(ProtocolError::EmptyBody)
        );
        let long_payload = format!("CADM v1 9 {}", "A".repeat(MAX_LINE_LEN));
        assert_eq!(
            decode_line(&raw_frame(&long_payload)),
            Err(ProtocolError::LineTooLong)
        );
    }

    #[test]
    fn command_validation_and_mutation_classification() {
        assert_eq!(
            encode_request(0, &Command::Ping),
            Err(ProtocolError::ReservedSequence)
        );
        assert!(matches!(
            Command::parse("CAL READ 0 0"),
            Ok(Command::CalRead { length: 0, .. })
        ));
        assert!(matches!(
            Command::parse("CAL READ 0 0").expect("parsed").validate(),
            Err(ProtocolError::BadArguments(_))
        ));
        assert!(
            Command::parse("CAL READ 0 65")
                .expect("parsed")
                .validate()
                .is_err()
        );
        assert!(
            Command::parse("CAL STAGE WRITE 0 ABCD")
                .expect("parsed")
                .validate()
                .is_ok()
        );
        assert!(matches!(
            Command::parse("CAL STAGE WRITE 0 ABC"),
            Err(ProtocolError::BadArguments(_))
        ));
        assert!(matches!(
            Command::parse("CAL STAGE BEGIN 0 00000000"),
            Ok(Command::CalStageBegin { total_bytes: 0, .. })
        ));
        assert!(matches!(
            Command::parse("CAL STAGE BEGIN 0 00000000")
                .expect("parsed")
                .validate(),
            Err(ProtocolError::BadArguments(_))
        ));
        let too_large = vec![0u8; MAX_CHUNK_BYTES + 1];
        assert!(matches!(
            Command::CalStageWrite {
                offset: 0,
                data: too_large
            }
            .encode_body(),
            Err(ProtocolError::BadArguments(_))
        ));
        assert_eq!(
            Command::parse("BOGUS"),
            Err(ProtocolError::UnknownCommand("BOGUS".to_owned()))
        );
        assert!(matches!(
            Command::parse("PING extra"),
            Err(ProtocolError::BadArguments(_))
        ));
        assert!(matches!(
            Command::parse("CFG READ 0 0").expect("parsed").validate(),
            Err(ProtocolError::BadArguments(_))
        ));
        assert!(matches!(
            Command::parse("CFG STAGE BEGIN 257 00000000")
                .expect("parsed")
                .validate(),
            Err(ProtocolError::BadArguments(_))
        ));
        assert!(matches!(
            Command::parse("CFG STAGE WRITE 0 ABC"),
            Err(ProtocolError::BadArguments(_))
        ));
        assert!(matches!(
            Command::parse("CFG BOGUS"),
            Err(ProtocolError::BadArguments(_))
        ));

        for read_only in [
            Command::Ping,
            Command::Info,
            Command::Status,
            Command::CalStatus,
            Command::CalRead {
                offset: 0,
                length: 16,
            },
            Command::CfgStatus,
            Command::CfgRead {
                offset: 0,
                length: 16,
            },
        ] {
            assert!(!read_only.is_mutating());
        }
        for mutating in [
            Command::CalStart,
            Command::CalStageBegin {
                total_bytes: 16,
                crc32: 0,
            },
            Command::CalStageWrite {
                offset: 0,
                data: vec![1, 2, 3],
            },
            Command::CalStageCommit,
            Command::CalStageAbort,
            Command::CfgReset,
            Command::CfgStageBegin {
                total_bytes: 84,
                crc32: 0,
            },
            Command::CfgStageWrite {
                offset: 0,
                data: vec![1, 2, 3],
            },
            Command::CfgStageCommit,
            Command::CfgStageAbort,
        ] {
            assert!(mutating.is_mutating());
        }
    }

    #[test]
    fn documented_example_frames_match_encoder_and_decoder() {
        let examples = [
            ("CADM v1 1 PING", "8ADC"),
            ("CADM v1 2 INFO", "21DD"),
            ("CADM v1 3 STATUS", "CFC5"),
            ("CADM v1 4 CAL STATUS", "EAAE"),
            ("CADM v1 5 CAL READ 0 16", "6695"),
            ("CADM v1 5 CAL READ 32 16", "3A2C"),
            ("CADM v1 6 CAL START", "2133"),
            ("CADM v1 7 CAL STAGE BEGIN 36 1A2B3C4D", "88F1"),
            (
                "CADM v1 8 CAL STAGE WRITE 0 00112233445566778899AABBCCDDEEFF",
                "F764",
            ),
            ("CADM v1 9 CAL STAGE COMMIT", "7340"),
            ("CADM v1 10 CAL STAGE ABORT", "3DD6"),
            ("CADM v1 11 CFG STATUS", "8825"),
            ("CADM v1 12 CFG READ 0 16", "1925"),
            ("CADM v1 13 CFG RESET", "B459"),
            ("CADM v1 14 CFG STAGE BEGIN 84 DDC0FE0B", "22DC"),
            (
                "CADM v1 15 CFG STAGE WRITE 0 434D434601005400CDCC4C3DCDCC4C3D0000404060EA0000",
                "D574",
            ),
            ("CADM v1 16 CFG STAGE COMMIT", "681B"),
            ("CADM v1 17 CFG STAGE ABORT", "FB81"),
            ("CADM v1 1 OK PING", "9321"),
            (
                "CADM v1 2 OK INFO proto=1 fw=0.3.0-dev board=rp2040 caps=debug_stream,led,cal_status,cal_read,cal_start,cal_stage",
                "AC7F",
            ),
            (
                "CADM v1 3 OK STATUS state=RUNNING cal_load=file sensor=ok debug_stream=1 led_watch=0",
                "5614",
            ),
            (
                "CADM v1 4 OK CAL STATUS present=1 bytes=36 crc32=1A2B3C4D",
                "2F4C",
            ),
            (
                "CADM v1 5 OK CAL READ offset=0 len=16 total=36 crc32=1A2B3C4D data=00112233445566778899AABBCCDDEEFF",
                "4FFA",
            ),
            ("CADM v1 6 OK CAL START", "7265"),
            ("CADM v1 7 OK CAL STAGE BEGIN next=0", "28A0"),
            ("CADM v1 8 OK CAL STAGE WRITE next=16", "89AE"),
            (
                "CADM v1 9 OK CAL STAGE COMMIT bytes=36 crc32=1A2B3C4D",
                "11BE",
            ),
            ("CADM v1 10 OK CAL STAGE ABORT", "77C9"),
            (
                "CADM v1 11 OK CFG STATUS present=1 bytes=84 crc32=DDC0FE0B source=stored",
                "B6DA",
            ),
            ("CADM v1 13 OK CFG RESET source=factory", "B373"),
            ("CADM v1 14 OK CFG STAGE BEGIN next=0", "4445"),
            (
                "CADM v1 5 ERR out_of_range offset=32 len=16 total=36",
                "4149",
            ),
            ("CADM v1 0 ERR bad_checksum", "3324"),
        ];
        for (payload, crc) in examples {
            assert_eq!(raw_frame(payload), format!("{payload} *{crc}"));
            let decoded = decode_line(&raw_frame(payload)).expect("decode documented frame");
            let mut parts = payload.split(' ');
            assert_eq!(parts.next(), Some("CADM"));
            assert_eq!(parts.next(), Some("v1"));
            assert_eq!(decoded.seq.to_string(), parts.next().expect("seq"));
            let kind = parts.next().expect("kind");
            let rest = parts.collect::<Vec<_>>().join(" ");
            match kind {
                "OK" => {
                    assert_eq!(decoded.kind, MessageKind::Ok);
                    assert_eq!(decoded.body, rest);
                }
                "ERR" => {
                    assert_eq!(decoded.kind, MessageKind::Error);
                    assert_eq!(decoded.body, rest);
                }
                _ => {
                    assert_eq!(decoded.kind, MessageKind::Command);
                    let with_kind = if rest.is_empty() {
                        kind.to_owned()
                    } else {
                        format!("{kind} {rest}")
                    };
                    assert_eq!(decoded.body, with_kind);
                }
            }
        }

        assert_eq!(
            encode_request(1, &Command::Ping).expect("encode ping"),
            "CADM v1 1 PING *8ADC\n"
        );
        assert_eq!(
            encode_ok(1, "PING").expect("encode ok"),
            "CADM v1 1 OK PING *9321\n"
        );
        assert_eq!(
            encode_error(0, error_codes::BAD_CHECKSUM, "").expect("encode error"),
            "CADM v1 0 ERR bad_checksum *3324\n"
        );
    }

    #[test]
    fn staged_calibration_size_is_bounded() {
        let max = Command::CalStageBegin {
            total_bytes: MAX_STAGED_CALIBRATION_BYTES,
            crc32: 0,
        };
        assert!(max.validate().is_ok());
        let too_big = Command::CalStageBegin {
            total_bytes: MAX_STAGED_CALIBRATION_BYTES + 1,
            crc32: 0,
        };
        assert!(matches!(
            too_big.encode_body(),
            Err(ProtocolError::BadArguments(_))
        ));
        assert!(matches!(
            too_big.validate(),
            Err(ProtocolError::BadArguments(_))
        ));
        assert!(matches!(
            Command::parse("CAL STAGE BEGIN 4097 00000000")
                .expect("parsed")
                .validate(),
            Err(ProtocolError::BadArguments(_))
        ));

        let max_cfg = Command::CfgStageBegin {
            total_bytes: MAX_STAGED_CONFIG_BYTES,
            crc32: 0,
        };
        assert!(max_cfg.validate().is_ok());
        let too_big_cfg = Command::CfgStageBegin {
            total_bytes: MAX_STAGED_CONFIG_BYTES + 1,
            crc32: 0,
        };
        assert!(matches!(
            too_big_cfg.encode_body(),
            Err(ProtocolError::BadArguments(_))
        ));
        assert!(matches!(
            too_big_cfg.validate(),
            Err(ProtocolError::BadArguments(_))
        ));
    }

    #[test]
    fn key_value_parser_rejects_malformed_fields() {
        assert!(parse_fields("").expect("empty").is_empty());
        assert_eq!(
            parse_fields("a=1 b=2").expect("fields").get("b"),
            Some(&"2")
        );
        assert_eq!(parse_fields("a=1 a=2"), Err(ProtocolError::InvalidToken));
        assert_eq!(parse_fields("a=1 bad"), Err(ProtocolError::InvalidToken));
        assert_eq!(parse_fields("=1"), Err(ProtocolError::InvalidToken));
        assert_eq!(parse_fields("a="), Err(ProtocolError::InvalidToken));
        assert_eq!(parse_fields("a=1  b=2"), Err(ProtocolError::InvalidToken));
    }
}
