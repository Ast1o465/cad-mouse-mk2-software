//! Transport-agnostic `CADM v1` request/reply client state machine.
//!
//! No I/O happens here. Code using this module writes the line returned by
//! [`ProtocolClient::begin`] / [`ProtocolClient::begin_confirmed`] to the serial
//! port, feeds every complete incoming line to [`ProtocolClient::handle_line`],
//! and polls [`ProtocolClient::poll_timeout`] for requests whose reply did not
//! arrive in time. Keeping this logic free of serial-port code makes sequence
//! allocation, reply matching, timeouts, and the mutating-command confirmation
//! gate testable with a mock transport.
//!
//! Safety: [`ProtocolClient::begin`] refuses mutating commands with
//! [`ClientError::ConfirmationRequired`]. Only [`ProtocolClient::begin_confirmed`]
//! lets a mutating command through, so UI code has to call it from an explicit
//! user-confirmed action and can never send it accidentally on connect/startup.

use std::collections::BTreeMap;

use thiserror::Error;

use crate::proto::{
    Command, MAX_CHUNK_BYTES, MessageKind, PROTOCOL_VERSION, ProtocolError, decode_line,
    encode_request, parse_fields,
};

/// Default time in milliseconds the client waits for a reply before timing out.
pub const REPLY_TIMEOUT_MS: u64 = 500;

/// A request that has been framed and sent, awaiting its reply.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PendingRequest {
    /// Sequence number used in the request frame.
    pub seq: u16,
    /// Command that was sent.
    pub command: Command,
    /// Monotonic time (milliseconds) after which the request times out.
    pub deadline_ms: u64,
    /// True when the request was allowed through [`ProtocolClient::begin_confirmed`].
    pub confirmed: bool,
}

/// A framed request ready to be written to the serial port.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OutgoingRequest {
    /// Sequence number chosen for the request.
    pub seq: u16,
    /// Command being sent.
    pub command: Command,
    /// Complete frame including the trailing `\n`.
    pub line: String,
    /// When the request expires (same value stored in [`PendingRequest`]).
    pub deadline_ms: u64,
}

/// A successful `OK` reply matched to its request.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Reply {
    /// Sequence number copied from the request.
    pub seq: u16,
    /// Command that was requested.
    pub command: Command,
    /// Parsed `key=value` fields after the reply command name.
    pub fields: BTreeMap<String, String>,
}

/// An error reply (`ERR <error_code> [detail]`) from the device.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DeviceError {
    /// Sequence number echoed by the device (`0` for frame-level errors).
    pub seq: u16,
    /// Lowercase `snake_case` error code (see `proto::error_codes`).
    pub code: String,
    /// Optional free-form detail text (empty when absent).
    pub detail: String,
}

/// Result of feeding one incoming line to [`ProtocolClient::handle_line`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LineOutcome {
    /// Line is not a `CADM` frame (debug log, `LED ...` reply, empty line, ...).
    Ignored,
    /// `OK` reply matched the pending request; the pending slot is now free.
    Reply(Reply),
    /// `ERR` reply matched the pending request; the pending slot is now free.
    DeviceError(DeviceError),
    /// Device-originated error with sequence `0` (bad checksum/line). The pending
    /// request is kept until a matching reply arrives or it times out.
    FrameError(DeviceError),
    /// Valid `CADM` frame for a sequence number we are not waiting for.
    UnexpectedReply {
        /// Sequence number in the reply.
        seq: u16,
        /// Reply kind.
        kind: MessageKind,
        /// Error code when the reply was `ERR`.
        code: Option<String>,
    },
    /// Line started with `CADM ` but failed frame validation (bad checksum,
    /// unsupported version, malformed spacing, ...). Pending request is kept.
    InvalidFrame(ProtocolError),
    /// Reply matched our sequence number but arrived at or after its deadline.
    /// The pending slot is cleared; the caller should report a timeout.
    LateReply {
        /// The request whose reply was too late.
        request: PendingRequest,
        /// Reply kind that arrived too late.
        kind: MessageKind,
        /// Error code when the late reply was `ERR`.
        code: Option<String>,
    },
    /// Protocol violation (device sent a command frame or an unusable matched
    /// reply). The pending slot is always cleared.
    ProtocolViolation(String),
}

/// Errors returned when starting a request.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum ClientError {
    /// Another request is still waiting for its reply.
    #[error("request already pending (seq {0})")]
    Busy(u16),
    /// A mutating command was attempted without explicit confirmation.
    #[error("mutating command {0} requires explicit user confirmation")]
    ConfirmationRequired(&'static str),
    /// The command could not be framed (invalid arguments or length limit).
    #[error("protocol error: {0}")]
    Protocol(#[from] ProtocolError),
}

/// Request/reply state machine for one serial connection.
///
/// v1 allows one outstanding request at a time; this keeps correlation simple
/// and prevents a chatty UI from queuing mutating commands unintentionally.
#[derive(Debug, Clone)]
pub struct ProtocolClient {
    next_seq: u16,
    pending: Option<PendingRequest>,
}

impl Default for ProtocolClient {
    fn default() -> Self {
        Self::new()
    }
}

impl ProtocolClient {
    /// Creates a client whose first request uses sequence number `1`.
    pub fn new() -> Self {
        Self {
            next_seq: 1,
            pending: None,
        }
    }

    /// The request currently waiting for a reply, if any.
    pub fn pending(&self) -> Option<&PendingRequest> {
        self.pending.as_ref()
    }

    /// Frames and records a read-only command.
    ///
    /// Returns [`ClientError::ConfirmationRequired`] for mutating commands; use
    /// [`Self::begin_confirmed`] only after explicit user confirmation.
    pub fn begin(
        &mut self,
        command: &Command,
        now_ms: u64,
    ) -> Result<OutgoingRequest, ClientError> {
        if command.is_mutating() {
            return Err(ClientError::ConfirmationRequired(command.name()));
        }
        self.begin_inner(command, now_ms, false)
    }

    /// Frames and records any command, including mutating ones.
    ///
    /// The caller is responsible for obtaining explicit user confirmation before
    /// invoking this for a command where [`Command::is_mutating`] is true.
    pub fn begin_confirmed(
        &mut self,
        command: &Command,
        now_ms: u64,
    ) -> Result<OutgoingRequest, ClientError> {
        self.begin_inner(command, now_ms, command.is_mutating())
    }

    fn begin_inner(
        &mut self,
        command: &Command,
        now_ms: u64,
        confirmed: bool,
    ) -> Result<OutgoingRequest, ClientError> {
        if let Some(pending) = &self.pending {
            return Err(ClientError::Busy(pending.seq));
        }
        let seq = self.next_seq;
        let line = encode_request(seq, command)?;
        let deadline_ms = now_ms.saturating_add(REPLY_TIMEOUT_MS);
        self.next_seq = if seq == u16::MAX { 1 } else { seq + 1 };
        self.pending = Some(PendingRequest {
            seq,
            command: command.clone(),
            deadline_ms,
            confirmed,
        });
        Ok(OutgoingRequest {
            seq,
            command: command.clone(),
            line,
            deadline_ms,
        })
    }

    /// Cancels the pending request without touching the device (for example when
    /// the serial port closes). Returns the cancelled request, if any.
    pub fn cancel(&mut self) -> Option<PendingRequest> {
        self.pending.take()
    }

    /// Expires the pending request if its deadline has been reached.
    pub fn poll_timeout(&mut self, now_ms: u64) -> Option<PendingRequest> {
        match &self.pending {
            Some(pending) if now_ms >= pending.deadline_ms => self.pending.take(),
            _ => None,
        }
    }

    /// Feeds one complete incoming line (without requiring the trailing newline).
    ///
    /// Lines that do not start with `CADM ` are ignored so debug-log and LED
    /// output can share the same serial stream.
    pub fn handle_line(&mut self, line: &str, now_ms: u64) -> LineOutcome {
        let trimmed = line.trim_end_matches(['\r', '\n']);
        if !trimmed.starts_with("CADM ") {
            return LineOutcome::Ignored;
        }
        let message = match decode_line(trimmed) {
            Ok(message) => message,
            Err(error) => return LineOutcome::InvalidFrame(error),
        };
        match message.kind {
            MessageKind::Command => {
                self.pending = None;
                LineOutcome::ProtocolViolation(format!(
                    "device sent a command frame (seq {})",
                    message.seq
                ))
            }
            MessageKind::Error => {
                let (code, detail) = message.error_details().unwrap_or(("", ""));
                let code = code.to_owned();
                let detail = detail.to_owned();
                if message.seq == 0 {
                    return LineOutcome::FrameError(DeviceError {
                        seq: 0,
                        code,
                        detail,
                    });
                }
                let Some(deadline_ms) = self
                    .pending
                    .as_ref()
                    .filter(|pending| pending.seq == message.seq)
                    .map(|pending| pending.deadline_ms)
                else {
                    return LineOutcome::UnexpectedReply {
                        seq: message.seq,
                        kind: MessageKind::Error,
                        code: Some(code),
                    };
                };
                let request = self.pending.take().expect("matched pending request");
                if now_ms >= deadline_ms {
                    return LineOutcome::LateReply {
                        request,
                        kind: MessageKind::Error,
                        code: Some(code),
                    };
                }
                LineOutcome::DeviceError(DeviceError {
                    seq: message.seq,
                    code,
                    detail,
                })
            }
            MessageKind::Ok => {
                let Some((deadline_ms, expected_name)) = self
                    .pending
                    .as_ref()
                    .filter(|pending| pending.seq == message.seq)
                    .map(|pending| (pending.deadline_ms, pending.command.name()))
                else {
                    return LineOutcome::UnexpectedReply {
                        seq: message.seq,
                        kind: MessageKind::Ok,
                        code: None,
                    };
                };
                if now_ms >= deadline_ms {
                    let request = self.pending.take().expect("matched pending request");
                    return LineOutcome::LateReply {
                        request,
                        kind: MessageKind::Ok,
                        code: None,
                    };
                }
                let fields_text = match strip_reply_name(&message.body, expected_name) {
                    Some(text) => text,
                    None => {
                        let body = message.body;
                        self.pending = None;
                        return LineOutcome::ProtocolViolation(format!(
                            "OK reply for seq {} does not start with '{expected_name}': '{body}'",
                            message.seq
                        ));
                    }
                };
                let fields = match parse_fields(fields_text) {
                    Ok(fields) => fields
                        .into_iter()
                        .map(|(key, value)| (key.to_owned(), value.to_owned()))
                        .collect::<BTreeMap<_, _>>(),
                    Err(error) => {
                        self.pending = None;
                        return LineOutcome::ProtocolViolation(format!(
                            "malformed OK reply fields for seq {}: {error}",
                            message.seq
                        ));
                    }
                };
                let command = match self.pending.take() {
                    Some(pending) => pending.command,
                    None => return LineOutcome::Ignored,
                };
                LineOutcome::Reply(Reply {
                    seq: message.seq,
                    command,
                    fields,
                })
            }
        }
    }
}

fn strip_reply_name<'a>(body: &'a str, expected_name: &str) -> Option<&'a str> {
    if body == expected_name {
        Some("")
    } else {
        body.strip_prefix(expected_name)?.strip_prefix(' ')
    }
}

/// Errors from converting a matched [`Reply`] into a typed device reply.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum ReplyParseError {
    /// The reply belongs to a different command than the typed parser expects.
    #[error("reply is for {actual}, expected {expected}")]
    WrongCommand {
        /// Command name required by the parser.
        expected: &'static str,
        /// Command name of the reply that was supplied.
        actual: &'static str,
    },
    /// A required `key=value` field is absent.
    #[error("missing field '{0}'")]
    MissingField(&'static str),
    /// A field value could not be parsed or failed validation.
    #[error("invalid value for '{name}': '{value}'")]
    InvalidValue {
        /// Field name.
        name: &'static str,
        /// Offending value as received.
        value: String,
    },
}

fn require_command(reply: &Reply, expected: &'static str) -> Result<(), ReplyParseError> {
    if reply.command.name() == expected {
        Ok(())
    } else {
        Err(ReplyParseError::WrongCommand {
            expected,
            actual: reply.command.name(),
        })
    }
}

fn required<'a>(reply: &'a Reply, name: &'static str) -> Result<&'a str, ReplyParseError> {
    reply
        .fields
        .get(name)
        .map(String::as_str)
        .ok_or(ReplyParseError::MissingField(name))
}

fn parse_flag(reply: &Reply, name: &'static str) -> Result<bool, ReplyParseError> {
    match required(reply, name)? {
        "0" => Ok(false),
        "1" => Ok(true),
        value => Err(ReplyParseError::InvalidValue {
            name,
            value: value.to_owned(),
        }),
    }
}

fn parse_u32_field(reply: &Reply, name: &'static str) -> Result<u32, ReplyParseError> {
    let value = required(reply, name)?;
    if value.is_empty() || !value.bytes().all(|byte| byte.is_ascii_digit()) {
        return Err(ReplyParseError::InvalidValue {
            name,
            value: value.to_owned(),
        });
    }
    value.parse().map_err(|_| ReplyParseError::InvalidValue {
        name,
        value: value.to_owned(),
    })
}

fn parse_hex8_field(reply: &Reply, name: &'static str) -> Result<u32, ReplyParseError> {
    let value = required(reply, name)?;
    if value.len() != 8 || !value.bytes().all(|byte| byte.is_ascii_hexdigit()) {
        return Err(ReplyParseError::InvalidValue {
            name,
            value: value.to_owned(),
        });
    }
    u32::from_str_radix(value, 16).map_err(|_| ReplyParseError::InvalidValue {
        name,
        value: value.to_owned(),
    })
}

fn parse_f64_field(reply: &Reply, name: &'static str) -> Result<f64, ReplyParseError> {
    let value = required(reply, name)?;
    let parsed = value.parse::<f64>().ok().filter(|value| value.is_finite());
    parsed.ok_or_else(|| ReplyParseError::InvalidValue {
        name,
        value: value.to_owned(),
    })
}

/// Parsed `OK INFO` reply.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct InfoReply {
    /// Protocol version reported by the device (validated as `1`).
    pub proto: u32,
    /// Firmware version string.
    pub fw: String,
    /// Board identifier (`rp2040` / `rp2350`).
    pub board: String,
    /// Capability tokens from the comma-separated `caps` field.
    pub caps: Vec<String>,
}

/// Parses an `OK INFO ...` reply.
pub fn parse_info(reply: &Reply) -> Result<InfoReply, ReplyParseError> {
    require_command(reply, "INFO")?;
    let proto = parse_u32_field(reply, "proto")?;
    if proto != PROTOCOL_VERSION {
        return Err(ReplyParseError::InvalidValue {
            name: "proto",
            value: proto.to_string(),
        });
    }
    let fw = required(reply, "fw")?.to_owned();
    let board = required(reply, "board")?.to_owned();
    if fw.is_empty() {
        return Err(ReplyParseError::InvalidValue {
            name: "fw",
            value: fw,
        });
    }
    if board.is_empty() {
        return Err(ReplyParseError::InvalidValue {
            name: "board",
            value: board,
        });
    }
    let caps_value = required(reply, "caps")?;
    let mut caps = Vec::new();
    for token in caps_value.split(',') {
        if token.is_empty() {
            return Err(ReplyParseError::InvalidValue {
                name: "caps",
                value: caps_value.to_owned(),
            });
        }
        caps.push(token.to_owned());
    }
    Ok(InfoReply {
        proto,
        fw,
        board,
        caps,
    })
}

/// Parsed `OK STATUS ...` reply.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StatusReply {
    /// Firmware state-machine state name.
    pub state: String,
    /// Calibration load state (`missing`, `file`, `failed`, `saved`, `save_failed`).
    pub cal_load: String,
    /// Sensor health (`ok`, `error`, `unknown`).
    pub sensor: String,
    /// Whether the debug stream is active.
    pub debug_stream: bool,
    /// Whether live LED telemetry is enabled.
    pub led_watch: bool,
}

/// Parses an `OK STATUS ...` reply.
pub fn parse_status(reply: &Reply) -> Result<StatusReply, ReplyParseError> {
    require_command(reply, "STATUS")?;
    let state = required(reply, "state")?.to_owned();
    let cal_load = required(reply, "cal_load")?.to_owned();
    let sensor = required(reply, "sensor")?.to_owned();
    if state.is_empty() {
        return Err(ReplyParseError::InvalidValue {
            name: "state",
            value: state,
        });
    }
    if cal_load.is_empty() {
        return Err(ReplyParseError::InvalidValue {
            name: "cal_load",
            value: cal_load,
        });
    }
    if sensor.is_empty() {
        return Err(ReplyParseError::InvalidValue {
            name: "sensor",
            value: sensor,
        });
    }
    Ok(StatusReply {
        state,
        cal_load,
        sensor,
        debug_stream: parse_flag(reply, "debug_stream")?,
        led_watch: parse_flag(reply, "led_watch")?,
    })
}

/// Optional last-calibration-run statistics (RAM only, not persisted).
#[derive(Debug, Clone, PartialEq)]
pub struct CalibrationRunStats {
    /// Number of collected calibration samples.
    pub samples: u32,
    /// Maximum axis standard deviation in mT.
    pub max_stddev_mt: f64,
    /// Initial model RMS error in mT.
    pub initial_rms_mt: f64,
    /// Final model RMS error in mT.
    pub final_rms_mt: f64,
}

/// Parsed `OK CAL STATUS ...` reply.
#[derive(Debug, Clone, PartialEq)]
pub struct CalStatusReply {
    /// Whether `/calibration.bin` exists and is readable.
    pub present: bool,
    /// File size in bytes (`0` when absent).
    pub bytes: u32,
    /// CRC-32 of the full calibration file (`0` when absent).
    pub crc32: u32,
    /// Last-run statistics when the firmware reports them.
    pub stats: Option<CalibrationRunStats>,
}

/// Parses an `OK CAL STATUS ...` reply.
pub fn parse_cal_status(reply: &Reply) -> Result<CalStatusReply, ReplyParseError> {
    require_command(reply, "CAL STATUS")?;
    let present = parse_flag(reply, "present")?;
    let bytes = parse_u32_field(reply, "bytes")?;
    let crc32 = parse_hex8_field(reply, "crc32")?;
    let stats_keys = ["samples", "max_stddev_mt", "initial_rms_mt", "final_rms_mt"];
    let stats = if stats_keys.iter().any(|key| reply.fields.contains_key(*key)) {
        Some(CalibrationRunStats {
            samples: parse_u32_field(reply, "samples")?,
            max_stddev_mt: parse_f64_field(reply, "max_stddev_mt")?,
            initial_rms_mt: parse_f64_field(reply, "initial_rms_mt")?,
            final_rms_mt: parse_f64_field(reply, "final_rms_mt")?,
        })
    } else {
        None
    };
    Ok(CalStatusReply {
        present,
        bytes,
        crc32,
        stats,
    })
}

/// Parsed `OK CAL READ ...` reply.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CalReadReply {
    /// Offset of this chunk within the calibration file.
    pub offset: u32,
    /// Number of bytes returned in `data`.
    pub len: u32,
    /// Size of the complete calibration file.
    pub total: u32,
    /// CRC-32 of the complete calibration file.
    pub crc32: u32,
    /// Chunk bytes decoded from the `data` hex field.
    pub data: Vec<u8>,
}

/// Parses an `OK CAL READ ...` reply.
pub fn parse_cal_read(reply: &Reply) -> Result<CalReadReply, ReplyParseError> {
    require_command(reply, "CAL READ")?;
    let offset = parse_u32_field(reply, "offset")?;
    let len = parse_u32_field(reply, "len")?;
    let total = parse_u32_field(reply, "total")?;
    let crc32 = parse_hex8_field(reply, "crc32")?;
    let data_text = required(reply, "data")?;
    if len as usize > MAX_CHUNK_BYTES {
        return Err(ReplyParseError::InvalidValue {
            name: "len",
            value: len.to_string(),
        });
    }
    let data = decode_hex_field(data_text, "data")?;
    if data.len() != len as usize {
        return Err(ReplyParseError::InvalidValue {
            name: "data",
            value: data_text.to_owned(),
        });
    }
    if offset.checked_add(len).is_none_or(|end| end > total) {
        return Err(ReplyParseError::InvalidValue {
            name: "offset",
            value: offset.to_string(),
        });
    }
    Ok(CalReadReply {
        offset,
        len,
        total,
        crc32,
        data,
    })
}

/// Source of the active configuration reported by `CFG STATUS`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CfgSource {
    /// A valid stored `/config.bin` is active.
    Stored,
    /// No stored configuration (or an invalid one) is present; factory
    /// defaults are active.
    Factory,
}

/// Parsed `OK CFG STATUS ...` reply.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CfgStatusReply {
    /// Whether `/config.bin` exists on the device.
    pub present: bool,
    /// Stored configuration size in bytes (`0` when absent).
    pub bytes: u32,
    /// CRC-32 of the stored configuration (`0` when absent).
    pub crc32: u32,
    /// Active configuration source.
    pub source: CfgSource,
}

/// Parses an `OK CFG STATUS ...` reply.
pub fn parse_cfg_status(reply: &Reply) -> Result<CfgStatusReply, ReplyParseError> {
    require_command(reply, "CFG STATUS")?;
    let present = parse_flag(reply, "present")?;
    let bytes = parse_u32_field(reply, "bytes")?;
    let crc32 = parse_hex8_field(reply, "crc32")?;
    let source = match required(reply, "source")? {
        "stored" => CfgSource::Stored,
        "factory" => CfgSource::Factory,
        value => {
            return Err(ReplyParseError::InvalidValue {
                name: "source",
                value: value.to_owned(),
            });
        }
    };
    Ok(CfgStatusReply {
        present,
        bytes,
        crc32,
        source,
    })
}

/// Parsed `OK CFG READ ...` reply.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CfgReadReply {
    /// Offset of this chunk within `/config.bin`.
    pub offset: u32,
    /// Number of bytes returned in `data`.
    pub len: u32,
    /// Size of the complete configuration file.
    pub total: u32,
    /// CRC-32 of the complete configuration file.
    pub crc32: u32,
    /// Chunk bytes decoded from the `data` hex field.
    pub data: Vec<u8>,
}

/// Parses an `OK CFG READ ...` reply.
pub fn parse_cfg_read(reply: &Reply) -> Result<CfgReadReply, ReplyParseError> {
    require_command(reply, "CFG READ")?;
    let offset = parse_u32_field(reply, "offset")?;
    let len = parse_u32_field(reply, "len")?;
    let total = parse_u32_field(reply, "total")?;
    let crc32 = parse_hex8_field(reply, "crc32")?;
    let data_text = required(reply, "data")?;
    if len == 0 || len as usize > MAX_CHUNK_BYTES {
        return Err(ReplyParseError::InvalidValue {
            name: "len",
            value: len.to_string(),
        });
    }
    let data = decode_hex_field(data_text, "data")?;
    if data.len() != len as usize {
        return Err(ReplyParseError::InvalidValue {
            name: "data",
            value: data_text.to_owned(),
        });
    }
    if offset.checked_add(len).is_none_or(|end| end > total) {
        return Err(ReplyParseError::InvalidValue {
            name: "offset",
            value: offset.to_string(),
        });
    }
    Ok(CfgReadReply {
        offset,
        len,
        total,
        crc32,
        data,
    })
}

fn decode_hex_field(text: &str, name: &'static str) -> Result<Vec<u8>, ReplyParseError> {
    if text.is_empty() || !text.len().is_multiple_of(2) {
        return Err(ReplyParseError::InvalidValue {
            name,
            value: text.to_owned(),
        });
    }
    if !text.bytes().all(|byte| byte.is_ascii_hexdigit()) {
        return Err(ReplyParseError::InvalidValue {
            name,
            value: text.to_owned(),
        });
    }
    let mut out = Vec::with_capacity(text.len() / 2);
    for pair in text.as_bytes().as_chunks::<2>().0 {
        let digit = |byte: u8| -> u8 {
            match byte {
                b'0'..=b'9' => byte - b'0',
                b'a'..=b'f' => byte - b'a' + 10,
                _ => byte - b'A' + 10,
            }
        };
        out.push((digit(pair[0]) << 4) | digit(pair[1]));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::proto::{encode_error, encode_ok};

    /// Minimal mock device: decodes a request line, validates the command and
    /// returns a reply frame (or `None` for lines it does not understand).
    fn mock_device(request_line: &str, reply_body: &str) -> String {
        let decoded = decode_line(request_line.trim_end()).expect("valid request frame");
        assert_eq!(decoded.kind, MessageKind::Command);
        let command = Command::parse(&decoded.body).expect("known command");
        command.validate().expect("valid arguments");
        assert_eq!(command.encode_body().expect("body"), decoded.body);
        encode_ok(decoded.seq, reply_body).expect("reply frame")
    }

    #[test]
    fn read_only_exchange_round_trips_through_mock_device() {
        let mut client = ProtocolClient::new();
        let request = client.begin(&Command::Ping, 1_000).expect("begin ping");
        assert_eq!(request.seq, 1);
        assert_eq!(request.deadline_ms, 1_000 + REPLY_TIMEOUT_MS);
        assert!(request.line.ends_with('\n'));
        let serialized = mock_device(&request.line, "PING");
        assert!(serialized.contains(" OK PING "));

        // Interleaved log/LED lines are ignored.
        assert_eq!(
            client.handle_line("Raw Sensor Data: 1, 2, 3", 1_010),
            LineOutcome::Ignored
        );
        assert_eq!(
            client.handle_line("LED LIVE 000000 ...", 1_011),
            LineOutcome::Ignored
        );

        match client.handle_line(&serialized, 1_012) {
            LineOutcome::Reply(reply) => {
                assert_eq!(reply.seq, 1);
                assert_eq!(reply.command, Command::Ping);
                assert!(reply.fields.is_empty());
            }
            other => panic!("unexpected outcome: {other:?}"),
        }
        assert!(client.pending().is_none());
        assert!(client.poll_timeout(2_000).is_none());
    }

    #[test]
    fn mutation_gate_requires_explicit_confirmed_call() {
        let mut client = ProtocolClient::new();
        let error = client
            .begin(&Command::CalStart, 0)
            .expect_err("must reject unconfirmed mutation");
        assert_eq!(error, ClientError::ConfirmationRequired("CAL START"));
        assert!(client.pending().is_none());

        let request = client
            .begin_confirmed(&Command::CalStart, 0)
            .expect("confirmed request");
        assert_eq!(request.seq, 1);
        assert!(client.pending().expect("pending").confirmed);
        assert_eq!(
            client.begin(&Command::Ping, 10),
            Err(ClientError::Busy(1)),
            "only one request may be in flight"
        );
    }

    #[test]
    fn errors_timeouts_and_unexpected_replies_are_classified() {
        let mut client = ProtocolClient::new();
        let request = client
            .begin(
                &Command::CalRead {
                    offset: 0,
                    length: 16,
                },
                0,
            )
            .expect("read request");
        let error_frame = encode_error(request.seq, "out_of_range", "offset too large").unwrap();
        match client.handle_line(&error_frame, 10) {
            LineOutcome::DeviceError(error) => {
                assert_eq!(error.seq, 1);
                assert_eq!(error.code, "out_of_range");
                assert_eq!(error.detail, "offset too large");
            }
            other => panic!("unexpected outcome: {other:?}"),
        }
        assert!(client.pending().is_none());

        // Sequence 0 frame errors keep the request pending until timeout.
        let request = client.begin(&Command::Info, 100).expect("info");
        let frame_error = encode_error(0, "bad_checksum", "").unwrap();
        match client.handle_line(&frame_error, 110) {
            LineOutcome::FrameError(error) => {
                assert_eq!(error.seq, 0);
                assert_eq!(error.code, "bad_checksum");
            }
            other => panic!("unexpected outcome: {other:?}"),
        }
        assert!(client.pending().is_some());

        // Stale reply for a different sequence is reported but does not clear.
        let stale = encode_ok(99, "INFO proto=1").unwrap();
        match client.handle_line(&stale, 120) {
            LineOutcome::UnexpectedReply {
                seq: 99,
                kind: MessageKind::Ok,
                code: None,
            } => {}
            other => panic!("unexpected outcome: {other:?}"),
        }
        assert!(client.pending().is_some());

        // Corrupted checksum is rejected without clearing the pending request.
        let valid = encode_ok(
            request.seq,
            "INFO proto=1 fw=dev board=rp2040 caps=cal_read",
        )
        .unwrap();
        let corrupted = valid.replace("caps=cal_read", "caps=cal_writ");
        assert!(matches!(
            client.handle_line(&corrupted, 130),
            LineOutcome::InvalidFrame(ProtocolError::ChecksumMismatch { .. })
        ));
        assert!(client.pending().is_some());

        // Timeout fires exactly once at/after the deadline.
        assert!(client.poll_timeout(100 + REPLY_TIMEOUT_MS - 1).is_none());
        let expired = client
            .poll_timeout(100 + REPLY_TIMEOUT_MS)
            .expect("expired request");
        assert_eq!(expired.seq, request.seq);
        assert_eq!(expired.command, Command::Info);
        assert!(client.poll_timeout(u64::MAX).is_none());
    }

    #[test]
    fn sequence_numbers_wrap_without_using_zero() {
        let mut client = ProtocolClient::new();
        client.next_seq = u16::MAX;
        let last = client.begin(&Command::Ping, 0).expect("ping");
        assert_eq!(last.seq, u16::MAX);
        let reply = encode_ok(last.seq, "PING").unwrap();
        assert!(matches!(
            client.handle_line(&reply, 1),
            LineOutcome::Reply(_)
        ));
        let wrapped = client.begin(&Command::Ping, 2).expect("next ping");
        assert_eq!(wrapped.seq, 1);
    }

    #[test]
    fn protocol_violations_clear_the_pending_slot() {
        let mut client = ProtocolClient::new();
        let request = client.begin(&Command::Status, 0).expect("status");
        let wrong_command = encode_ok(request.seq, "INFO proto=1").unwrap();
        assert!(matches!(
            client.handle_line(&wrong_command, 1),
            LineOutcome::ProtocolViolation(_)
        ));
        assert!(client.pending().is_none());

        let request = client.begin(&Command::Info, 2).expect("info");
        let bad_fields = encode_ok(request.seq, "INFO proto=1 badtoken").unwrap();
        assert!(matches!(
            client.handle_line(&bad_fields, 3),
            LineOutcome::ProtocolViolation(_)
        ));
        assert!(client.pending().is_none());

        // A device-sent command frame is a protocol violation and also clears
        // the pending slot, so the client cannot stay busy until timeout.
        let request = client.begin(&Command::Status, 10).expect("status");
        let command_frame = encode_request(request.seq, &Command::Ping).unwrap();
        assert!(matches!(
            client.handle_line(&command_frame, 11),
            LineOutcome::ProtocolViolation(_)
        ));
        assert!(client.pending().is_none());
    }

    #[test]
    fn replies_at_or_after_deadline_are_rejected_as_late() {
        let mut client = ProtocolClient::new();
        let request = client.begin(&Command::Ping, 1_000).expect("ping");
        let late_ok = encode_ok(request.seq, "PING").unwrap();
        match client.handle_line(&late_ok, 1_000 + REPLY_TIMEOUT_MS) {
            LineOutcome::LateReply {
                request: late,
                kind: MessageKind::Ok,
                code: None,
            } => {
                assert_eq!(late.seq, request.seq);
                assert_eq!(late.command, Command::Ping);
            }
            other => panic!("unexpected outcome: {other:?}"),
        }
        assert!(client.pending().is_none());

        let request = client.begin(&Command::Info, 2_000).expect("info");
        let late_err = encode_error(request.seq, "busy", "still calibrating").unwrap();
        match client.handle_line(&late_err, 2_000 + REPLY_TIMEOUT_MS + 1) {
            LineOutcome::LateReply {
                request: late,
                kind: MessageKind::Error,
                code: Some(code),
            } => {
                assert_eq!(late.seq, request.seq);
                assert_eq!(late.command, Command::Info);
                assert_eq!(code, "busy");
            }
            other => panic!("unexpected outcome: {other:?}"),
        }
        assert!(client.pending().is_none());
        // The client is immediately reusable after a late reply.
        let next = client.begin(&Command::Ping, 3_000).expect("next ping");
        assert_eq!(next.seq, 3);
    }

    #[test]
    fn typed_info_status_and_cal_status_replies_parse() {
        let mut client = ProtocolClient::new();
        let request = client.begin(&Command::Info, 0).unwrap();
        let line = mock_device(
            &request.line,
            "INFO proto=1 fw=0.3.0-dev board=rp2040 caps=debug_stream,led,cal_status,cal_read",
        );
        let reply = match client.handle_line(&line, 1) {
            LineOutcome::Reply(reply) => reply,
            other => panic!("unexpected outcome: {other:?}"),
        };
        let info = parse_info(&reply).expect("parse info");
        assert_eq!(info.proto, 1);
        assert_eq!(info.fw, "0.3.0-dev");
        assert_eq!(info.board, "rp2040");
        assert_eq!(info.caps, ["debug_stream", "led", "cal_status", "cal_read"]);
        assert!(matches!(
            parse_status(&reply),
            Err(ReplyParseError::WrongCommand {
                expected: "STATUS",
                actual: "INFO"
            })
        ));

        let request = client.begin(&Command::Status, 2).unwrap();
        let line = mock_device(
            &request.line,
            "STATUS state=RUNNING cal_load=file sensor=ok debug_stream=1 led_watch=0",
        );
        let reply = match client.handle_line(&line, 3) {
            LineOutcome::Reply(reply) => reply,
            other => panic!("unexpected outcome: {other:?}"),
        };
        let status = parse_status(&reply).expect("parse status");
        assert_eq!(status.state, "RUNNING");
        assert_eq!(status.cal_load, "file");
        assert_eq!(status.sensor, "ok");
        assert!(status.debug_stream);
        assert!(!status.led_watch);

        let request = client.begin(&Command::CalStatus, 4).unwrap();
        let line = mock_device(
            &request.line,
            "CAL STATUS present=1 bytes=36 crc32=1A2B3C4D samples=100 max_stddev_mt=0.118 initial_rms_mt=0.532 final_rms_mt=0.084",
        );
        let reply = match client.handle_line(&line, 5) {
            LineOutcome::Reply(reply) => reply,
            other => panic!("unexpected outcome: {other:?}"),
        };
        let cal = parse_cal_status(&reply).expect("parse cal status");
        assert!(cal.present);
        assert_eq!(cal.bytes, 36);
        assert_eq!(cal.crc32, 0x1A2B_3C4D);
        let stats = cal.stats.expect("stats");
        assert_eq!(stats.samples, 100);
        assert!((stats.max_stddev_mt - 0.118).abs() < 1e-12);
        assert!((stats.initial_rms_mt - 0.532).abs() < 1e-12);
        assert!((stats.final_rms_mt - 0.084).abs() < 1e-12);
    }

    #[test]
    fn typed_cal_read_validates_length_offset_and_hex() {
        let mut client = ProtocolClient::new();
        let request = client
            .begin(
                &Command::CalRead {
                    offset: 0,
                    length: 16,
                },
                0,
            )
            .unwrap();
        let line = mock_device(
            &request.line,
            "CAL READ offset=0 len=16 total=36 crc32=1A2B3C4D data=00112233445566778899AABBCCDDEEFF",
        );
        let reply = match client.handle_line(&line, 1) {
            LineOutcome::Reply(reply) => reply,
            other => panic!("unexpected outcome: {other:?}"),
        };
        let chunk = parse_cal_read(&reply).expect("parse cal read");
        assert_eq!(chunk.offset, 0);
        assert_eq!(chunk.len, 16);
        assert_eq!(chunk.total, 36);
        assert_eq!(chunk.crc32, 0x1A2B_3C4D);
        assert_eq!(
            chunk.data,
            [
                0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD,
                0xEE, 0xFF
            ]
        );

        // Wrong data length for len=2 and out-of-range offsets are rejected.
        let bad_len = Reply {
            seq: 1,
            command: Command::CalRead {
                offset: 0,
                length: 2,
            },
            fields: [
                ("offset", "0"),
                ("len", "2"),
                ("total", "36"),
                ("crc32", "1A2B3C4D"),
                ("data", "0011"),
            ]
            .into_iter()
            .map(|(k, v)| (k.to_owned(), v.to_owned()))
            .collect(),
        };
        assert!(parse_cal_read(&bad_len).is_ok());
        let mut wrong = bad_len.clone();
        wrong.fields.insert("len".to_owned(), "3".to_owned());
        assert!(matches!(
            parse_cal_read(&wrong),
            Err(ReplyParseError::InvalidValue { name: "data", .. })
        ));
        let mut odd_hex = bad_len.clone();
        odd_hex.fields.insert("len".to_owned(), "1".to_owned());
        odd_hex.fields.insert("data".to_owned(), "0".to_owned());
        assert!(matches!(
            parse_cal_read(&odd_hex),
            Err(ReplyParseError::InvalidValue { name: "data", .. })
        ));
        let mut past_end = bad_len;
        past_end.fields.insert("offset".to_owned(), "35".to_owned());
        assert!(matches!(
            parse_cal_read(&past_end),
            Err(ReplyParseError::InvalidValue { name: "offset", .. })
        ));
    }

    #[test]
    fn typed_parsers_reject_malformed_fields() {
        let base = |command: Command, pairs: &[(&str, &str)]| Reply {
            seq: 1,
            command,
            fields: pairs
                .iter()
                .map(|(k, v)| ((*k).to_owned(), (*v).to_owned()))
                .collect(),
        };

        assert_eq!(
            parse_info(&base(
                Command::Info,
                &[
                    ("proto", "2"),
                    ("fw", "dev"),
                    ("board", "rp2040"),
                    ("caps", "led")
                ]
            )),
            Err(ReplyParseError::InvalidValue {
                name: "proto",
                value: "2".to_owned()
            })
        );
        assert_eq!(
            parse_info(&base(
                Command::Info,
                &[
                    ("proto", "1"),
                    ("fw", "dev"),
                    ("board", "rp2040"),
                    ("caps", "led,")
                ]
            )),
            Err(ReplyParseError::InvalidValue {
                name: "caps",
                value: "led,".to_owned()
            })
        );
        assert_eq!(
            parse_status(&base(
                Command::Status,
                &[
                    ("state", "RUNNING"),
                    ("cal_load", "file"),
                    ("sensor", "ok"),
                    ("debug_stream", "2"),
                    ("led_watch", "0")
                ]
            )),
            Err(ReplyParseError::InvalidValue {
                name: "debug_stream",
                value: "2".to_owned()
            })
        );
        assert_eq!(
            parse_status(&base(
                Command::Status,
                &[
                    ("state", "RUNNING"),
                    ("cal_load", "file"),
                    ("sensor", "ok"),
                    ("debug_stream", "1")
                ]
            )),
            Err(ReplyParseError::MissingField("led_watch"))
        );
        assert_eq!(
            parse_cal_status(&base(
                Command::CalStatus,
                &[("present", "0"), ("bytes", "0"), ("crc32", "0000000")]
            )),
            Err(ReplyParseError::InvalidValue {
                name: "crc32",
                value: "0000000".to_owned()
            })
        );
        assert_eq!(
            parse_cal_status(&base(
                Command::CalStatus,
                &[
                    ("present", "1"),
                    ("bytes", "36"),
                    ("crc32", "1A2B3C4D"),
                    ("samples", "100")
                ]
            )),
            Err(ReplyParseError::MissingField("max_stddev_mt"))
        );
    }
}
