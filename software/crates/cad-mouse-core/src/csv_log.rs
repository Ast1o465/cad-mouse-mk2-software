//! CSV schema and streaming writer/reader for recorded serial log sessions.
//!
//! The CSV has a fixed set of columns so it opens cleanly in spreadsheets:
//!
//! `time_s,kind,v0,v1,v2,v3,v4,v5,v6,v7,v8,v9,v10,v11,raw_line`
//!
//! Numeric events fill `v0..vN-1`; the raw firmware line is always preserved
//! in `raw_line`. Rows for unrecognized/calibration lines have empty value
//! columns and are reconstructed from `raw_line` when read back.

use std::fs::File;
use std::path::Path;

use thiserror::Error;

use crate::log::{LogEvent, parse_log_line};

const HEADER: [&str; 15] = [
    "time_s", "kind", "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7", "v8", "v9", "v10", "v11",
    "raw_line",
];

const VALUE_COLUMNS: usize = 12;

/// One timestamped serial log line.
#[derive(Debug, Clone, PartialEq)]
pub struct LogRecord {
    /// Seconds since the start of the recording/session.
    pub time_s: f64,
    /// Parsed event.
    pub event: LogEvent,
    /// Original line as received from the serial port.
    pub raw: String,
}

impl LogRecord {
    /// Creates a record from a raw line, parsing it for its event.
    pub fn from_raw(time_s: f64, raw: impl Into<String>) -> Self {
        let raw = raw.into();
        let event = parse_log_line(&raw);
        Self { time_s, event, raw }
    }
}

/// Default safety limits for reading a session CSV into memory.
pub const DEFAULT_CSV_READ_LIMITS: CsvReadLimits = CsvReadLimits {
    max_file_bytes: 64 * 1024 * 1024,
    max_records: 1_000_000,
    max_raw_bytes: 64 * 1024,
};

/// Limits applied while reading a session CSV file so a corrupt or hostile
/// file cannot exhaust memory or block the caller indefinitely.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CsvReadLimits {
    /// Largest accepted CSV file size in bytes.
    pub max_file_bytes: u64,
    /// Largest accepted number of data rows.
    pub max_records: usize,
    /// Largest accepted `raw_line` cell length in bytes.
    pub max_raw_bytes: usize,
}

/// Errors produced while writing or reading session CSV files.
#[derive(Debug, Error)]
pub enum CsvLogError {
    #[error("CSV error: {0}")]
    Csv(#[from] csv::Error),
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("invalid CSV row {row}: {reason}")]
    InvalidRow { row: u64, reason: String },
    #[error("CSV limit exceeded: {0}")]
    LimitExceeded(String),
}

/// Streaming CSV recorder with bounded memory (one row per `write`).
pub struct CsvRecorder {
    writer: csv::Writer<File>,
    count: u64,
}

impl CsvRecorder {
    /// Creates a CSV file (truncating any existing file) and writes the header.
    pub fn create(path: impl AsRef<Path>) -> Result<Self, CsvLogError> {
        let file = File::create(path)?;
        let mut writer = csv::WriterBuilder::new().from_writer(file);
        writer.write_record(HEADER)?;
        Ok(Self { writer, count: 0 })
    }

    /// Appends one record and returns immediately (the CSV crate buffers rows).
    pub fn write(&mut self, record: &LogRecord) -> Result<(), CsvLogError> {
        write_row(&mut self.writer, record)?;
        self.count += 1;
        Ok(())
    }

    /// Flushes buffered rows to the operating system.
    pub fn flush(&mut self) -> Result<(), CsvLogError> {
        self.writer.flush()?;
        Ok(())
    }

    /// Number of data rows written so far.
    pub fn count(&self) -> u64 {
        self.count
    }
}

/// Writes a complete list of records to a CSV file.
pub fn write_records_csv(path: impl AsRef<Path>, records: &[LogRecord]) -> Result<(), CsvLogError> {
    let mut recorder = CsvRecorder::create(path)?;
    for record in records {
        recorder.write(record)?;
    }
    recorder.flush()?;
    Ok(())
}

/// Reads all records from a session CSV file created by [`CsvRecorder`],
/// applying [`DEFAULT_CSV_READ_LIMITS`].
pub fn read_records_csv(path: impl AsRef<Path>) -> Result<Vec<LogRecord>, CsvLogError> {
    read_records_csv_with_limits(path, DEFAULT_CSV_READ_LIMITS)
}

/// Reads all records from a session CSV file while enforcing explicit size,
/// row-count and raw-line-length limits.
pub fn read_records_csv_with_limits(
    path: impl AsRef<Path>,
    limits: CsvReadLimits,
) -> Result<Vec<LogRecord>, CsvLogError> {
    let path = path.as_ref();
    let metadata = std::fs::metadata(path)?;
    if metadata.len() > limits.max_file_bytes {
        return Err(CsvLogError::LimitExceeded(format!(
            "file is {} bytes, maximum is {} bytes",
            metadata.len(),
            limits.max_file_bytes
        )));
    }

    let mut reader = csv::ReaderBuilder::new()
        .has_headers(true)
        .flexible(false)
        .from_path(path)?;

    let headers = reader.headers()?.clone();
    if headers.len() != HEADER.len()
        || headers
            .iter()
            .zip(HEADER)
            .any(|(actual, expected)| actual != expected)
    {
        return Err(CsvLogError::InvalidRow {
            row: 0,
            reason: "unexpected CSV header; expected time_s,kind,v0..v11,raw_line".to_owned(),
        });
    }

    let mut records = Vec::new();
    let mut last_time: Option<f64> = None;
    for (index, result) in reader.records().enumerate() {
        let row_number = index as u64 + 2;
        if records.len() >= limits.max_records {
            return Err(CsvLogError::LimitExceeded(format!(
                "more than {} data rows",
                limits.max_records
            )));
        }
        let row = result?;
        if row.len() != HEADER.len() {
            return Err(CsvLogError::InvalidRow {
                row: row_number,
                reason: format!("expected {} columns, got {}", HEADER.len(), row.len()),
            });
        }

        let time_s: f64 = row[0].trim().parse().map_err(|_| CsvLogError::InvalidRow {
            row: row_number,
            reason: format!("invalid time_s '{}'", &row[0]),
        })?;
        if !time_s.is_finite() {
            return Err(CsvLogError::InvalidRow {
                row: row_number,
                reason: "time_s is not finite".to_owned(),
            });
        }
        if let Some(previous) = last_time
            && time_s < previous
        {
            return Err(CsvLogError::InvalidRow {
                row: row_number,
                reason: format!(
                    "time_s {time_s} goes backwards (previous record was {previous}); replay requires non-decreasing timestamps"
                ),
            });
        }
        last_time = Some(time_s);

        let kind = row[1].trim();
        let raw_cell = &row[HEADER.len() - 1];
        if raw_cell.len() > limits.max_raw_bytes {
            return Err(CsvLogError::LimitExceeded(format!(
                "row {row_number} raw_line is {} bytes, maximum is {} bytes",
                raw_cell.len(),
                limits.max_raw_bytes
            )));
        }
        let raw = raw_cell.to_owned();

        let mut values = Vec::new();
        for column in 2..2 + VALUE_COLUMNS {
            let cell = row[column].trim();
            if cell.is_empty() {
                continue;
            }
            let value: f32 = cell.parse().map_err(|_| CsvLogError::InvalidRow {
                row: row_number,
                reason: format!("invalid numeric value '{}' in column {}", cell, column),
            })?;
            if !value.is_finite() {
                return Err(CsvLogError::InvalidRow {
                    row: row_number,
                    reason: format!("non-finite value in column {}", column),
                });
            }
            values.push(value);
        }

        let event =
            event_from_row(kind, &values, &raw).map_err(|reason| CsvLogError::InvalidRow {
                row: row_number,
                reason,
            })?;
        records.push(LogRecord { time_s, event, raw });
    }

    Ok(records)
}

fn write_row<W: std::io::Write>(
    writer: &mut csv::Writer<W>,
    record: &LogRecord,
) -> Result<(), csv::Error> {
    let mut row = vec![String::new(); HEADER.len()];
    row[0] = record.time_s.to_string();
    row[1] = record.event.kind_name().to_owned();
    if let Some((_, values)) = record.event.numeric_samples() {
        for (index, value) in values.into_iter().take(VALUE_COLUMNS).enumerate() {
            row[2 + index] = value.to_string();
        }
    }
    row[HEADER.len() - 1] = record.raw.clone();
    writer.write_record(&row)
}

fn event_from_row(kind: &str, values: &[f32], raw: &str) -> Result<LogEvent, String> {
    fn array<const N: usize>(values: &[f32]) -> Result<[f32; N], String> {
        values
            .try_into()
            .map_err(|_| format!("expected {N} values, got {}", values.len()))
    }

    let event = match kind {
        "raw_sensors" => LogEvent::RawSensors(array(values)?),
        "temperatures" => LogEvent::Temperatures(array(values)?),
        "estimated_state" => LogEvent::EstimatedState(array(values)?),
        "position" => LogEvent::Position(array(values)?),
        "orientation" => LogEvent::Orientation(array(values)?),
        "velocity" => LogEvent::Velocity(array(values)?),
        "angular_velocity" => LogEvent::AngularVelocity(array(values)?),
        _ if !values.is_empty() => {
            return Err(format!(
                "kind '{kind}' must not have numeric values, got {}",
                values.len()
            ));
        }
        "debug_stream"
        | "state_header"
        | "calibration_samples"
        | "calibration_max_stddev"
        | "calibration_initial_rms"
        | "calibration_final_rms"
        | "calibration_failed"
        | "led"
        | "malformed"
        | "other" => {
            let parsed = parse_log_line(raw);
            let actual = parsed.kind_name();
            if actual != kind {
                return Err(format!(
                    "raw_line parses as kind '{actual}', but the row declares kind '{kind}'"
                ));
            }
            parsed
        }
        other => return Err(format!("unknown record kind '{other}'")),
    };
    Ok(event)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::log::LogEvent;

    fn sample_records() -> Vec<LogRecord> {
        vec![
            LogRecord {
                time_s: 0.0,
                event: LogEvent::RawSensors([1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0]),
                raw: "Raw Sensor Data: 1.000, 2.000, 3.000, 4.000, 5.000, 6.000, 7.000, 8.000, 9.000".to_owned(),
            },
            LogRecord::from_raw(0.1, "Sensor Temperatures (C): 25.125, 26.500, -3.250"),
            LogRecord::from_raw(0.2, "State with, comma and \"quotes\""),
            LogRecord::from_raw(0.25, "Debug stream: ON"),
            LogRecord::from_raw(0.3, "Estimated State:"),
            LogRecord {
                time_s: 1.0 / 3.0,
                event: LogEvent::EstimatedState([
                    -0.125, 2.5, 3.75, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0,
                ]),
                raw: "Estimated State: -0.125, 2.500, 3.750, 4.000, 5.000, 6.000, 7.000, 8.000, 9.000, 10.000, 11.000, 12.000".to_owned(),
            },
            LogRecord::from_raw(1.5, "Position (x, y, z): 1.250, -0.500, 0.125"),
            LogRecord::from_raw(1.75, "Orientation (rx, ry, rz): -6.500, 0.000, 6.500"),
            LogRecord::from_raw(2.0, "Velocity (vx, vy, vz): 0.100, 0.200, -0.300"),
            LogRecord::from_raw(2.25, "Angular Velocity (vrx, vry, vrz): 1.000, -2.000, 3.000"),
            LogRecord::from_raw(2.5, "Calibration samples: 100"),
            LogRecord::from_raw(2.75, "Calibration max axis stddev (mT): 0.1234"),
            LogRecord::from_raw(3.0, "Calibration initial model RMS error (mT): 0.5432"),
            LogRecord::from_raw(3.25, "Calibration final model RMS error (mT): 0.0456"),
            LogRecord::from_raw(3.5, "Calibration failed: insufficient samples (3)"),
            LogRecord::from_raw(3.75, "Velocity (vx, vy, vz): broken"),
        ]
    }

    fn temp_csv_path(name: &str) -> std::path::PathBuf {
        let mut path = std::env::temp_dir();
        path.push(format!(
            "cad_mouse_core_{name}_{}_{}.csv",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_nanos())
                .unwrap_or(0)
        ));
        path
    }

    #[test]
    fn csv_round_trip_preserves_all_record_kinds() {
        let records = sample_records();
        let path = temp_csv_path("round_trip");
        write_records_csv(&path, &records).expect("write CSV");
        let read_back = read_records_csv(&path).expect("read CSV");
        std::fs::remove_file(&path).ok();
        assert_eq!(read_back, records);
    }

    #[test]
    fn streaming_recorder_writes_header_and_rows() {
        let path = temp_csv_path("streaming");
        let records = sample_records();
        let mut recorder = CsvRecorder::create(&path).expect("create recorder");
        for record in &records[..4] {
            recorder.write(record).expect("write row");
        }
        assert_eq!(recorder.count(), 4);
        recorder.flush().expect("flush");

        let text = std::fs::read_to_string(&path).expect("read text");
        std::fs::remove_file(&path).ok();
        let mut lines = text.lines();
        assert!(
            lines
                .next()
                .expect("header")
                .starts_with("time_s,kind,v0,v1")
        );
        assert!(text.contains("\"State with, comma and \"\"quotes\"\"\""));
        let read_back = read_records_csv_from_text(&text).expect("parse text");
        assert_eq!(read_back, records[..4]);
    }

    fn read_records_csv_from_text(text: &str) -> Result<Vec<LogRecord>, CsvLogError> {
        let path = temp_csv_path("from_text");
        std::fs::write(&path, text)?;
        let result = read_records_csv(&path);
        std::fs::remove_file(&path).ok();
        result
    }

    fn csv_text(row: &[&str]) -> String {
        let mut text = HEADER.join(",");
        text.push('\n');
        text.push_str(&row.join(","));
        text.push('\n');
        text
    }

    #[test]
    fn rejects_bad_csv_rows() {
        let mut row = ["", "", "", "", "", "", "", "", "", "", "", "", "", "", ""];
        row[0] = "not_a_number";
        row[1] = "position";
        row[2] = "1";
        row[3] = "2";
        row[4] = "3";
        row[14] = "raw";
        let path = temp_csv_path("bad");
        std::fs::write(&path, csv_text(&row)).expect("write bad CSV");
        let error = read_records_csv(&path).expect_err("should reject bad time");
        std::fs::remove_file(&path).ok();
        assert!(matches!(error, CsvLogError::InvalidRow { row: 2, .. }));

        let mut row = ["", "", "", "", "", "", "", "", "", "", "", "", "", "", ""];
        row[0] = "1.0";
        row[1] = "position";
        row[2] = "1";
        row[3] = "2";
        row[14] = "raw";
        let path = temp_csv_path("bad_count");
        std::fs::write(&path, csv_text(&row)).expect("write bad CSV");
        let error = read_records_csv(&path).expect_err("should reject wrong value count");
        std::fs::remove_file(&path).ok();
        assert!(matches!(error, CsvLogError::InvalidRow { row: 2, .. }));
    }

    #[test]
    fn rejects_backwards_timestamps_and_mismatched_kind() {
        let header = HEADER.join(",");
        let mut backwards = String::new();
        backwards.push_str(&header);
        backwards.push('\n');
        backwards.push_str("2.0,other,,,,,,,,,,,,,Some line\n");
        backwards.push_str("1.0,other,,,,,,,,,,,,,Another line\n");
        let path = temp_csv_path("backwards_time");
        std::fs::write(&path, backwards).expect("write CSV");
        let error = read_records_csv(&path).expect_err("backwards time must be rejected");
        std::fs::remove_file(&path).ok();
        assert!(matches!(error, CsvLogError::InvalidRow { row: 3, .. }));

        // Equal timestamps are allowed (several lines can share a timestamp).
        let equal =
            format!("{header}\n1.0,other,,,,,,,,,,,,,First\n1.0,other,,,,,,,,,,,,,Second\n");
        let path = temp_csv_path("equal_time");
        std::fs::write(&path, equal).expect("write CSV");
        let records = read_records_csv(&path).expect("equal times accepted");
        std::fs::remove_file(&path).ok();
        assert_eq!(records.len(), 2);

        // A row whose raw_line parses as a different kind is rejected.
        let mismatched =
            format!("{header}\n1.0,other,,,,,,,,,,,,,\"Position (x, y, z): 1, 2, 3\"\n");
        let path = temp_csv_path("mismatched_kind");
        std::fs::write(&path, mismatched).expect("write CSV");
        let error = read_records_csv(&path).expect_err("kind mismatch must be rejected");
        std::fs::remove_file(&path).ok();
        assert!(
            matches!(error, CsvLogError::InvalidRow { row: 2, .. }),
            "{error}"
        );

        let unknown = format!("{header}\n1.0,unknown_kind,,,,,,,,,,,,,raw\n");
        let path = temp_csv_path("unknown_kind");
        std::fs::write(&path, unknown).expect("write CSV");
        let error = read_records_csv(&path).expect_err("unknown kind must be rejected");
        std::fs::remove_file(&path).ok();
        assert!(matches!(error, CsvLogError::InvalidRow { row: 2, .. }));
    }

    #[test]
    fn rejects_unexpected_header() {
        let path = temp_csv_path("header");
        std::fs::write(&path, "a,b,c\n1,2,3\n").expect("write bad header");
        let error = read_records_csv(&path).expect_err("should reject header");
        std::fs::remove_file(&path).ok();
        assert!(matches!(error, CsvLogError::InvalidRow { row: 0, .. }));
    }

    #[test]
    fn read_limits_reject_oversized_files_rows_and_raw_lines() {
        let records = sample_records();
        let path = temp_csv_path("limits");
        write_records_csv(&path, &records).expect("write CSV");
        let file_len = std::fs::metadata(&path).expect("metadata").len();

        let error = read_records_csv_with_limits(
            &path,
            CsvReadLimits {
                max_file_bytes: file_len - 1,
                ..DEFAULT_CSV_READ_LIMITS
            },
        )
        .expect_err("oversized file should be rejected");
        assert!(matches!(error, CsvLogError::LimitExceeded(_)), "{error}");

        let error = read_records_csv_with_limits(
            &path,
            CsvReadLimits {
                max_records: 2,
                ..DEFAULT_CSV_READ_LIMITS
            },
        )
        .expect_err("too many rows should be rejected");
        assert!(matches!(error, CsvLogError::LimitExceeded(_)), "{error}");

        let error = read_records_csv_with_limits(
            &path,
            CsvReadLimits {
                max_raw_bytes: 8,
                ..DEFAULT_CSV_READ_LIMITS
            },
        )
        .expect_err("long raw line should be rejected");
        assert!(matches!(error, CsvLogError::LimitExceeded(_)), "{error}");

        // Exactly at the limits, the file still reads successfully.
        let loaded = read_records_csv_with_limits(
            &path,
            CsvReadLimits {
                max_file_bytes: file_len,
                max_records: records.len(),
                max_raw_bytes: 1024,
            },
        )
        .expect("within limits");
        assert_eq!(loaded, records);
        std::fs::remove_file(&path).ok();
    }
}
