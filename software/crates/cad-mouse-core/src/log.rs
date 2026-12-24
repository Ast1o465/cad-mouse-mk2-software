//! Incremental parser for the firmware's USB serial debug log.
//!
//! The firmware prints human-readable lines such as `Raw Sensor Data: ...`,
//! `Position (x, y, z): ...` and calibration summaries (see
//! `firmware/lib/helpers/helpers.cpp` and `firmware/lib/calibration/`).
//! USB packets do not line up with lines, so [`LineSplitter`] buffers bytes
//! until a complete `\n`-terminated line is available.

use crate::led::{LedMessage, parse_led_line};

/// Maximum accepted line length. Longer lines are discarded to keep memory
/// bounded if a device emits binary garbage without newlines.
pub const MAX_LOG_LINE_LEN: usize = 4096;

/// Buffers incoming serial bytes and yields complete lines.
#[derive(Debug, Default)]
pub struct LineSplitter {
    buffer: Vec<u8>,
    discarding: bool,
    max_len: usize,
    dropped_overlong_lines: u64,
}

impl LineSplitter {
    /// Creates a splitter with [`MAX_LOG_LINE_LEN`].
    pub fn new() -> Self {
        Self::with_max_len(MAX_LOG_LINE_LEN)
    }

    /// Creates a splitter with a custom maximum line length.
    pub fn with_max_len(max_len: usize) -> Self {
        Self {
            buffer: Vec::new(),
            discarding: false,
            max_len: max_len.max(1),
            dropped_overlong_lines: 0,
        }
    }

    /// Number of lines discarded because they exceeded the maximum length.
    pub fn dropped_overlong_lines(&self) -> u64 {
        self.dropped_overlong_lines
    }

    /// Bytes currently buffered for an incomplete line.
    pub fn pending_len(&self) -> usize {
        self.buffer.len()
    }

    /// Feeds bytes and returns every complete, non-empty line found.
    ///
    /// `\r` before `\n` is stripped, as are trailing NUL bytes. Invalid UTF-8
    /// is replaced lossily rather than dropping the line.
    pub fn feed(&mut self, bytes: &[u8]) -> Vec<String> {
        let mut lines = Vec::new();

        for &byte in bytes {
            if byte == b'\n' {
                if self.discarding {
                    self.discarding = false;
                    self.buffer.clear();
                    continue;
                }
                let line = self.take_line();
                if !line.is_empty() {
                    lines.push(line);
                }
            } else if self.discarding {
                continue;
            } else if self.buffer.len() >= self.max_len {
                self.buffer.clear();
                self.discarding = true;
                self.dropped_overlong_lines += 1;
            } else {
                self.buffer.push(byte);
            }
        }

        lines
    }

    /// Returns a trailing line that was not terminated by a newline, if any.
    pub fn take_partial(&mut self) -> Option<String> {
        if self.discarding {
            self.discarding = false;
            self.buffer.clear();
            return None;
        }
        let line = self.take_line();
        if line.is_empty() { None } else { Some(line) }
    }

    fn take_line(&mut self) -> String {
        let mut bytes = std::mem::take(&mut self.buffer);
        while bytes
            .last()
            .is_some_and(|byte| *byte == b'\r' || *byte == 0)
        {
            bytes.pop();
        }
        if bytes.is_empty() {
            return String::new();
        }
        let text = String::from_utf8_lossy(&bytes).into_owned();
        text.trim().to_owned()
    }
}

/// One parsed or unrecognized firmware log line.
///
/// Values are kept in the firmware's order:
/// - raw sensors: sensor 1 (x, y, z), sensor 2 (x, y, z), sensor 3 (x, y, z);
/// - temperatures: sensor 1, sensor 2, sensor 3 in degrees Celsius;
/// - estimated state: position, orientation, velocity, angular velocity;
/// - position: x, y, z;
/// - orientation: rx, ry, rz;
/// - velocity: vx, vy, vz;
/// - angular velocity: vrx, vry, vrz.
#[derive(Debug, Clone, PartialEq)]
pub enum LogEvent {
    RawSensors([f32; 9]),
    Temperatures([f32; 3]),
    EstimatedState([f32; 12]),
    Position([f32; 3]),
    Orientation([f32; 3]),
    Velocity([f32; 3]),
    AngularVelocity([f32; 3]),
    DebugStream(bool),
    StateHeader,
    CalibrationSamples(u32),
    CalibrationMaxAxisStddev(f32),
    CalibrationInitialRms(f32),
    CalibrationFinalRms(f32),
    CalibrationFailed(String),
    Led(LedMessage),
    Malformed { expected: &'static str },
    Other,
}

impl LogEvent {
    /// Maps a numeric sample event to its numeric values and a CSV kind name.
    pub fn numeric_samples(&self) -> Option<(&'static str, Vec<f32>)> {
        match self {
            Self::RawSensors(values) => Some(("raw_sensors", values.to_vec())),
            Self::Temperatures(values) => Some(("temperatures", values.to_vec())),
            Self::EstimatedState(values) => Some(("estimated_state", values.to_vec())),
            Self::Position(values) => Some(("position", values.to_vec())),
            Self::Orientation(values) => Some(("orientation", values.to_vec())),
            Self::Velocity(values) => Some(("velocity", values.to_vec())),
            Self::AngularVelocity(values) => Some(("angular_velocity", values.to_vec())),
            _ => None,
        }
    }

    /// Short type name used in CSV files and UI counters.
    pub fn kind_name(&self) -> &'static str {
        if let Some((kind, _)) = self.numeric_samples() {
            return kind;
        }
        match self {
            Self::DebugStream(_) => "debug_stream",
            Self::StateHeader => "state_header",
            Self::CalibrationSamples(_) => "calibration_samples",
            Self::CalibrationMaxAxisStddev(_) => "calibration_max_stddev",
            Self::CalibrationInitialRms(_) => "calibration_initial_rms",
            Self::CalibrationFinalRms(_) => "calibration_final_rms",
            Self::CalibrationFailed(_) => "calibration_failed",
            Self::Led(_) => "led",
            Self::Malformed { .. } => "malformed",
            Self::Other => "other",
            _ => unreachable!("numeric variants handled above"),
        }
    }

    /// True for complete numeric data samples that are worth plotting.
    pub fn is_sample(&self) -> bool {
        matches!(
            self,
            Self::RawSensors(_)
                | Self::Temperatures(_)
                | Self::EstimatedState(_)
                | Self::Position(_)
                | Self::Orientation(_)
                | Self::Velocity(_)
                | Self::AngularVelocity(_)
        )
    }
}

/// Parses one complete firmware debug line.
///
/// Unrecognized lines become [`LogEvent::Other`]. Lines with a known prefix
/// but wrong count or non-finite values become [`LogEvent::Malformed`].
pub fn parse_log_line(line: &str) -> LogEvent {
    let trimmed = line.trim();
    if trimmed.is_empty() {
        return LogEvent::Other;
    }

    if let Some(rest) = trimmed.strip_prefix("Raw Sensor Data:") {
        return match parse_floats::<9>(rest) {
            Some(values) => LogEvent::RawSensors(values),
            None => LogEvent::Malformed {
                expected: "Raw Sensor Data: 9 finite numbers",
            },
        };
    }
    if let Some(rest) = trimmed.strip_prefix("Sensor Temperatures (C):") {
        return match parse_three(rest, "Sensor Temperatures (C): 3 finite numbers") {
            Ok(values) => LogEvent::Temperatures(values),
            Err(expected) => LogEvent::Malformed { expected },
        };
    }
    if let Some(rest) = trimmed.strip_prefix("Debug stream:") {
        let state = rest.trim();
        if state == "ON" {
            return LogEvent::DebugStream(true);
        }
        if state == "OFF" || state.starts_with("OFF ") {
            return LogEvent::DebugStream(false);
        }
        return LogEvent::Malformed {
            expected: "Debug stream: ON or OFF",
        };
    }
    if let Some(rest) = trimmed.strip_prefix("Estimated State:") {
        if rest.trim().is_empty() {
            return LogEvent::StateHeader;
        }
        return match parse_floats::<12>(rest) {
            Some(values) => LogEvent::EstimatedState(values),
            None => LogEvent::Malformed {
                expected: "Estimated State: 12 finite numbers",
            },
        };
    }
    if let Some(rest) = trimmed.strip_prefix("Position (x, y, z):") {
        return match parse_three(rest, "Position (x, y, z): 3 finite numbers") {
            Ok(values) => LogEvent::Position(values),
            Err(expected) => LogEvent::Malformed { expected },
        };
    }
    if let Some(rest) = trimmed.strip_prefix("Orientation (rx, ry, rz):") {
        return match parse_three(rest, "Orientation (rx, ry, rz): 3 finite numbers") {
            Ok(values) => LogEvent::Orientation(values),
            Err(expected) => LogEvent::Malformed { expected },
        };
    }
    if let Some(rest) = trimmed.strip_prefix("Velocity (vx, vy, vz):") {
        return match parse_three(rest, "Velocity (vx, vy, vz): 3 finite numbers") {
            Ok(values) => LogEvent::Velocity(values),
            Err(expected) => LogEvent::Malformed { expected },
        };
    }
    if let Some(rest) = trimmed.strip_prefix("Angular Velocity (vrx, vry, vrz):") {
        return match parse_three(rest, "Angular Velocity (vrx, vry, vrz): 3 finite numbers") {
            Ok(values) => LogEvent::AngularVelocity(values),
            Err(expected) => LogEvent::Malformed { expected },
        };
    }
    if let Some(rest) = trimmed.strip_prefix("Calibration samples:") {
        return match rest.trim().parse::<u32>() {
            Ok(samples) => LogEvent::CalibrationSamples(samples),
            Err(_) => LogEvent::Malformed {
                expected: "Calibration samples: <integer>",
            },
        };
    }
    if let Some(rest) = trimmed.strip_prefix("Calibration max axis stddev (mT):") {
        return match parse_finite_f32(rest) {
            Some(value) => LogEvent::CalibrationMaxAxisStddev(value),
            None => LogEvent::Malformed {
                expected: "Calibration max axis stddev (mT): <number>",
            },
        };
    }
    if let Some(rest) = trimmed.strip_prefix("Calibration initial model RMS error (mT):") {
        return match parse_finite_f32(rest) {
            Some(value) => LogEvent::CalibrationInitialRms(value),
            None => LogEvent::Malformed {
                expected: "Calibration initial model RMS error (mT): <number>",
            },
        };
    }
    if let Some(rest) = trimmed.strip_prefix("Calibration final model RMS error (mT):") {
        return match parse_finite_f32(rest) {
            Some(value) => LogEvent::CalibrationFinalRms(value),
            None => LogEvent::Malformed {
                expected: "Calibration final model RMS error (mT): <number>",
            },
        };
    }
    if trimmed.starts_with("Calibration failed") {
        return LogEvent::CalibrationFailed(trimmed.to_owned());
    }
    if let Some(msg) = parse_led_line(trimmed) {
        return LogEvent::Led(msg);
    }

    LogEvent::Other
}

fn parse_three(rest: &str, expected: &'static str) -> Result<[f32; 3], &'static str> {
    parse_floats::<3>(rest).ok_or(expected)
}

fn parse_finite_f32(text: &str) -> Option<f32> {
    let value: f32 = text.trim().parse().ok()?;
    value.is_finite().then_some(value)
}

fn parse_floats<const N: usize>(text: &str) -> Option<[f32; N]> {
    let mut values = [0.0f32; N];
    let mut parts = text.trim().split(',').map(str::trim);
    for slot in &mut values {
        let value: f32 = parts.next()?.parse().ok()?;
        if !value.is_finite() {
            return None;
        }
        *slot = value;
    }
    if parts.next().is_some() {
        return None;
    }
    Some(values)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn splits_lines_across_packets() {
        let mut splitter = LineSplitter::new();
        assert!(splitter.feed(b"Raw Sensor Da").is_empty());
        assert_eq!(splitter.pending_len(), 13);
        let lines = splitter.feed(b"ta: 1.000, 2.000\r\nPosition (x");
        assert_eq!(lines, vec!["Raw Sensor Data: 1.000, 2.000"]);
        let lines = splitter.feed(b", y, z): 1.000, 2.000, 3.000\n");
        assert_eq!(lines, vec!["Position (x, y, z): 1.000, 2.000, 3.000"]);
        assert_eq!(splitter.pending_len(), 0);
    }

    #[test]
    fn skips_empty_lines_and_handles_partial_tail() {
        let mut splitter = LineSplitter::new();
        let lines = splitter.feed(b"\r\n\nhello\r\nworld");
        assert_eq!(lines, vec!["hello"]);
        assert_eq!(splitter.take_partial().as_deref(), Some("world"));
        assert_eq!(splitter.take_partial(), None);
    }

    #[test]
    fn drops_overlong_lines_without_growing_memory() {
        let mut splitter = LineSplitter::with_max_len(16);
        let overlong = vec![b'x'; 100];
        assert!(splitter.feed(&overlong).is_empty());
        assert_eq!(splitter.pending_len(), 0);
        let lines = splitter.feed(b"still junk\nok\r\n");
        assert_eq!(lines, vec!["ok"]);
        assert_eq!(splitter.dropped_overlong_lines(), 1);
    }

    #[test]
    fn lossy_decoding_does_not_drop_invalid_utf8() {
        let mut splitter = LineSplitter::new();
        let lines = splitter.feed(&[b'a', 0xFF, b'b', b'\n']);
        assert_eq!(lines.len(), 1);
        assert!(lines[0].starts_with('a') && lines[0].ends_with('b'));
    }

    #[test]
    fn parses_raw_sensor_line() {
        let event = parse_log_line(
            "Raw Sensor Data: 25.123, -3.456, 0.001, -2.500, 4.250, 5.000, 0.000, 0.000, -9.999",
        );
        assert_eq!(
            event,
            LogEvent::RawSensors([25.123, -3.456, 0.001, -2.5, 4.25, 5.0, 0.0, 0.0, -9.999])
        );
        assert!(event.is_sample());
        assert_eq!(event.kind_name(), "raw_sensors");
    }

    #[test]
    fn parses_sensor_temperatures_and_debug_stream_state() {
        let temperatures = parse_log_line("Sensor Temperatures (C): 25.125, 26.500, -3.250");
        assert_eq!(temperatures, LogEvent::Temperatures([25.125, 26.5, -3.25]));
        assert!(temperatures.is_sample());
        assert_eq!(temperatures.kind_name(), "temperatures");
        assert_eq!(
            parse_log_line("Debug stream: ON"),
            LogEvent::DebugStream(true)
        );
        assert_eq!(
            parse_log_line("Debug stream: OFF"),
            LogEvent::DebugStream(false)
        );
        assert_eq!(
            parse_log_line("Debug stream: OFF (host timeout)"),
            LogEvent::DebugStream(false)
        );
        assert_eq!(
            parse_log_line("Sensor Temperatures (C): 25.0"),
            LogEvent::Malformed {
                expected: "Sensor Temperatures (C): 3 finite numbers"
            }
        );
        assert_eq!(
            parse_log_line("Debug stream: maybe"),
            LogEvent::Malformed {
                expected: "Debug stream: ON or OFF"
            }
        );
    }

    #[test]
    fn parses_estimated_state_header_and_condensed_line() {
        assert_eq!(parse_log_line("Estimated State:"), LogEvent::StateHeader);
        let condensed = parse_log_line(
            "Estimated State: 1.000, 2.000, 3.000, 4.000, 5.000, 6.000, 7.000, 8.000, 9.000, 10.000, 11.000, 12.000",
        );
        assert_eq!(
            condensed,
            LogEvent::EstimatedState([
                1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0
            ])
        );
    }

    #[test]
    fn parses_pose_lines_in_firmware_order() {
        assert_eq!(
            parse_log_line("Position (x, y, z): 1.250, -0.500, 0.125"),
            LogEvent::Position([1.25, -0.5, 0.125])
        );
        assert_eq!(
            parse_log_line("Orientation (rx, ry, rz): -6.500, 0.000, 6.500"),
            LogEvent::Orientation([-6.5, 0.0, 6.5])
        );
        assert_eq!(
            parse_log_line("Velocity (vx, vy, vz): 0.100, 0.200, -0.300"),
            LogEvent::Velocity([0.1, 0.2, -0.3])
        );
        assert_eq!(
            parse_log_line("Angular Velocity (vrx, vry, vrz): 1.000, -2.000, 3.000"),
            LogEvent::AngularVelocity([1.0, -2.0, 3.0])
        );
    }

    #[test]
    fn parses_calibration_summary_lines() {
        assert_eq!(
            parse_log_line("Calibration samples: 100"),
            LogEvent::CalibrationSamples(100)
        );
        assert_eq!(
            parse_log_line("Calibration max axis stddev (mT): 0.1234"),
            LogEvent::CalibrationMaxAxisStddev(0.1234)
        );
        assert_eq!(
            parse_log_line("Calibration initial model RMS error (mT): 0.5432"),
            LogEvent::CalibrationInitialRms(0.5432)
        );
        assert_eq!(
            parse_log_line("Calibration final model RMS error (mT): 0.0456"),
            LogEvent::CalibrationFinalRms(0.0456)
        );
        assert_eq!(
            parse_log_line("Calibration failed: insufficient samples (3)"),
            LogEvent::CalibrationFailed("Calibration failed: insufficient samples (3)".to_owned())
        );
    }

    #[test]
    fn rejects_truncated_and_malformed_lines() {
        assert_eq!(
            parse_log_line("Raw Sensor Data: 1.000, 2.000"),
            LogEvent::Malformed {
                expected: "Raw Sensor Data: 9 finite numbers"
            }
        );
        assert_eq!(
            parse_log_line("Position (x, y, z): 1.0, oops, 3.0"),
            LogEvent::Malformed {
                expected: "Position (x, y, z): 3 finite numbers"
            }
        );
        assert_eq!(
            parse_log_line("Position (x, y, z): 1.0, 2.0, 3.0, 4.0"),
            LogEvent::Malformed {
                expected: "Position (x, y, z): 3 finite numbers"
            }
        );
        assert_eq!(
            parse_log_line("Velocity (vx, vy, vz): 1.0, 2.0"),
            LogEvent::Malformed {
                expected: "Velocity (vx, vy, vz): 3 finite numbers"
            }
        );
        assert_eq!(
            parse_log_line("Raw Sensor Data: NaN, 1, 2, 3, 4, 5, 6, 7, 8"),
            LogEvent::Malformed {
                expected: "Raw Sensor Data: 9 finite numbers"
            }
        );
        assert_eq!(
            parse_log_line("Calibration samples: many"),
            LogEvent::Malformed {
                expected: "Calibration samples: <integer>"
            }
        );
    }

    #[test]
    fn recognizes_firmware_startup_messages_as_other() {
        assert_eq!(
            parse_log_line("Failed to mount LittleFS, attempting to format..."),
            LogEvent::Other
        );
        assert_eq!(parse_log_line(""), LogEvent::Other);
        assert!(!parse_log_line("just some text").is_sample());
    }

    #[test]
    fn malformed_events_report_names() {
        let event = parse_log_line("Velocity (vx, vy, vz): 1.0");
        assert_eq!(event.kind_name(), "malformed");
        assert!(!event.is_sample());
    }
}
