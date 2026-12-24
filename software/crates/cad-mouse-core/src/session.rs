//! Pose session extraction, summary statistics and report formatting.
//!
//! Serial debug recordings contain pose data in one of two forms:
//!
//! - separate `Position (x, y, z):` and `Orientation (rx, ry, rz):` lines emitted
//!   back-to-back for each ~20 Hz debug-stream sample;
//! - a condensed `Estimated State: ...` line carrying all 12 values.
//!
//! [`extract_pose_samples`] combines the separate lines into one uniform stream
//! of [`PoseSample`] values so the 3D pose view, time plots and session
//! comparison can analyze any recording without touching the input data.

use std::fs;
use std::io;
use std::path::Path;

use thiserror::Error;

use crate::csv_log::{CsvLogError, LogRecord, read_records_csv};
use crate::log::LogEvent;

/// Maximum time gap between a `Position` and `Orientation` line that still
/// lets them be paired into one pose sample.
pub const POSE_PAIR_TOLERANCE_S: f64 = 0.25;

/// Names of the six pose channels: translation X/Y/Z, then rotation RX/RY/RZ.
pub const POSE_CHANNEL_NAMES: [&str; 6] = ["X", "Y", "Z", "RX", "RY", "RZ"];

/// Units of the six pose channels: millimetres for translation, degrees for
/// rotation.
pub const POSE_CHANNEL_UNITS: [&str; 6] = ["mm", "mm", "mm", "deg", "deg", "deg"];

/// One six-degree-of-freedom pose sample in firmware units.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PoseSample {
    /// Seconds relative to the start of the session.
    pub time_s: f64,
    /// Position (x, y, z) in millimetres.
    pub position: [f32; 3],
    /// Orientation (rx, ry, rz) in degrees.
    pub orientation_deg: [f32; 3],
}

impl PoseSample {
    /// Returns the six pose channels in [`POSE_CHANNEL_NAMES`] order.
    pub fn channels(&self) -> [f64; 6] {
        [
            f64::from(self.position[0]),
            f64::from(self.position[1]),
            f64::from(self.position[2]),
            f64::from(self.orientation_deg[0]),
            f64::from(self.orientation_deg[1]),
            f64::from(self.orientation_deg[2]),
        ]
    }

    /// Returns one pose channel by index (`0..6`) as `f64`.
    pub fn channel(&self, index: usize) -> Option<f64> {
        self.channels().get(index).copied()
    }
}

/// Extracts a time-ordered pose stream from recorded serial log lines.
///
/// `Position` and `Orientation` lines within [`POSE_PAIR_TOLERANCE_S`] of each
/// other are paired; an unpaired line at the end of the recording is kept with
/// zeros for the missing half so partial recordings remain visible. Samples
/// are returned with times relative to the first record in `records`.
pub fn extract_pose_samples(records: &[LogRecord]) -> Vec<PoseSample> {
    let Some(base_time) = records
        .iter()
        .map(|record| record.time_s)
        .filter(|time| time.is_finite())
        .reduce(f64::min)
    else {
        return Vec::new();
    };

    let mut samples = Vec::new();
    let mut pending_position: Option<(f64, [f32; 3])> = None;
    let mut pending_orientation: Option<(f64, [f32; 3])> = None;

    for record in records {
        if !record.time_s.is_finite() {
            continue;
        }
        let relative = (record.time_s - base_time).max(0.0);

        match &record.event {
            LogEvent::EstimatedState(values) => {
                samples.push(PoseSample {
                    time_s: relative,
                    position: [values[0], values[1], values[2]],
                    orientation_deg: [values[3], values[4], values[5]],
                });
                pending_position = None;
                pending_orientation = None;
            }
            LogEvent::Position(position) => {
                if let Some((orientation_time, orientation)) = pending_orientation.take()
                    && (relative - orientation_time).abs() <= POSE_PAIR_TOLERANCE_S
                {
                    samples.push(PoseSample {
                        time_s: relative.max(orientation_time),
                        position: *position,
                        orientation_deg: orientation,
                    });
                } else {
                    pending_position = Some((relative, *position));
                }
            }
            LogEvent::Orientation(orientation) => {
                if let Some((position_time, position)) = pending_position.take()
                    && (relative - position_time).abs() <= POSE_PAIR_TOLERANCE_S
                {
                    samples.push(PoseSample {
                        time_s: relative.max(position_time),
                        position,
                        orientation_deg: *orientation,
                    });
                } else {
                    pending_orientation = Some((relative, *orientation));
                }
            }
            _ => {}
        }
    }

    if let Some((time_s, position)) = pending_position {
        samples.push(PoseSample {
            time_s,
            position,
            orientation_deg: [0.0; 3],
        });
    }
    if let Some((time_s, orientation_deg)) = pending_orientation {
        samples.push(PoseSample {
            time_s,
            position: [0.0; 3],
            orientation_deg,
        });
    }

    samples.sort_by(|left, right| left.time_s.total_cmp(&right.time_s));
    samples
}

/// Statistics for one pose channel across a session.
#[derive(Debug, Clone, PartialEq)]
pub struct ChannelSummary {
    /// Channel name (`X`, `Y`, `Z`, `RX`, `RY`, `RZ`).
    pub name: &'static str,
    /// Channel unit (`mm` or `deg`).
    pub unit: &'static str,
    /// Number of finite samples included.
    pub count: usize,
    /// Minimum value.
    pub min: f64,
    /// Maximum value.
    pub max: f64,
    /// Arithmetic mean.
    pub mean: f64,
    /// Root mean square around zero: `sqrt(mean(value^2))`.
    pub rms: f64,
    /// Sample-to-sample noise estimate: standard deviation of first
    /// differences divided by `sqrt(2)`.
    pub noise: f64,
}

impl ChannelSummary {
    /// `max - min`.
    pub fn peak_to_peak(&self) -> f64 {
        self.max - self.min
    }
}

/// Summary of a complete pose session.
#[derive(Debug, Clone, PartialEq)]
pub struct SessionSummary {
    /// Number of pose samples included.
    pub sample_count: usize,
    /// Duration from the first to the last sample in seconds.
    pub duration_s: f64,
    /// Mean sample rate between the first and last sample.
    pub mean_rate_hz: f64,
    /// Per-channel statistics in [`POSE_CHANNEL_NAMES`] order.
    pub channels: [ChannelSummary; 6],
}

impl SessionSummary {
    /// Computes a summary from pose samples (empty input returns `None`).
    pub fn from_pose_samples(samples: &[PoseSample]) -> Option<Self> {
        let first = samples.first()?;
        let last = samples.last()?;
        let sample_count = samples.len();
        let duration_s = (last.time_s - first.time_s).max(0.0);
        let mean_rate_hz = if duration_s > 0.0 && sample_count > 1 {
            (sample_count - 1) as f64 / duration_s
        } else {
            0.0
        };
        let channels = std::array::from_fn(|channel| summarize_channel(channel, samples));
        Some(Self {
            sample_count,
            duration_s,
            mean_rate_hz,
            channels,
        })
    }
}

fn summarize_channel(channel: usize, samples: &[PoseSample]) -> ChannelSummary {
    let mut count = 0usize;
    let mut sum = 0.0f64;
    let mut sum_squares = 0.0f64;
    let mut min = f64::INFINITY;
    let mut max = f64::NEG_INFINITY;
    let mut previous: Option<f64> = None;
    let mut difference_squares = 0.0f64;
    let mut difference_count = 0usize;

    for sample in samples {
        let Some(value) = sample.channel(channel) else {
            continue;
        };
        if !value.is_finite() {
            continue;
        }
        count += 1;
        sum += value;
        sum_squares += value * value;
        min = min.min(value);
        max = max.max(value);
        if let Some(previous) = previous {
            let difference = value - previous;
            difference_squares += difference * difference;
            difference_count += 1;
        }
        previous = Some(value);
    }

    let (min, max, mean, rms, noise) = if count == 0 {
        (0.0, 0.0, 0.0, 0.0, 0.0)
    } else {
        let mean = sum / count as f64;
        let rms = (sum_squares / count as f64).sqrt();
        let noise = if difference_count > 0 {
            (difference_squares / (2.0 * difference_count as f64)).sqrt()
        } else {
            0.0
        };
        (min, max, mean, rms, noise)
    };

    ChannelSummary {
        name: POSE_CHANNEL_NAMES[channel],
        unit: POSE_CHANNEL_UNITS[channel],
        count,
        min,
        max,
        mean,
        rms,
        noise,
    }
}

/// Pose data loaded from one recorded session CSV.
#[derive(Debug, Clone, PartialEq)]
pub struct PoseSession {
    /// Time-ordered pose samples.
    pub samples: Vec<PoseSample>,
    /// Statistics over `samples`.
    pub summary: SessionSummary,
    /// Largest absolute translation value across all samples, in millimetres.
    pub max_abs_translation: f32,
}

impl PoseSession {
    /// Builds a pose session from parsed log records.
    ///
    /// Returns `None` when the records contain no pose samples.
    pub fn from_records(records: &[LogRecord]) -> Option<Self> {
        let samples = extract_pose_samples(records);
        let summary = SessionSummary::from_pose_samples(&samples)?;
        let max_abs_translation = samples
            .iter()
            .flat_map(|sample| sample.position.iter())
            .fold(0.0f32, |acc, value| acc.max(value.abs()));
        Some(Self {
            samples,
            summary,
            max_abs_translation,
        })
    }

    /// Reads a recorded CSV file and extracts its pose samples and summary.
    pub fn load_csv(path: impl AsRef<Path>) -> Result<Self, SessionLoadError> {
        let path = path.as_ref();
        let records = read_records_csv(path).map_err(|source| SessionLoadError::Csv {
            path: path.display().to_string(),
            source,
        })?;
        Self::from_records(&records).ok_or_else(|| SessionLoadError::NoPoseSamples {
            path: path.display().to_string(),
        })
    }
}

/// Errors returned when loading a recorded session CSV for pose analysis.
#[derive(Debug, Error)]
pub enum SessionLoadError {
    /// The CSV file could not be read or does not follow the recording schema.
    #[error("could not read {path}: {source}")]
    Csv {
        /// Path that failed to load.
        path: String,
        /// Underlying CSV schema or I/O error.
        #[source]
        source: CsvLogError,
    },
    /// The CSV file is valid but contains no pose samples.
    #[error("{path} has no pose samples (Position/Orientation or Estimated State rows)")]
    NoPoseSamples {
        /// Path that contained no pose samples.
        path: String,
    },
}

/// One named session supplied to the report formatter.
#[derive(Debug, Clone, Copy)]
pub struct SessionReport<'a> {
    /// Human-readable label, e.g. `Session A`.
    pub label: &'a str,
    /// Path or name of the CSV file the session was loaded from.
    pub source: &'a str,
    /// Computed session summary.
    pub summary: &'a SessionSummary,
}

/// Formats a Markdown summary report with min/max/noise/RMS per channel and an
/// optional `B - A` comparison table.
pub fn format_summary_report(
    session_a: &SessionReport<'_>,
    session_b: Option<&SessionReport<'_>>,
) -> String {
    let mut out = String::new();
    out.push_str("# CAD Mouse MK2 session summary report\n\n");
    out.push_str(
        "RMS is the root mean square around zero; noise is the standard deviation \
         of first differences divided by sqrt(2) (sample-to-sample noise estimate).\n\n",
    );
    push_session_section(&mut out, session_a);
    if let Some(session_b) = session_b {
        push_session_section(&mut out, session_b);
        push_comparison_section(&mut out, session_a.summary, session_b.summary);
    }
    out
}

fn push_session_section(out: &mut String, session: &SessionReport<'_>) {
    out.push_str(&format!("## {} — {}\n\n", session.label, session.source));
    out.push_str(&format!("- Samples: {}\n", session.summary.sample_count));
    out.push_str(&format!(
        "- Duration: {:.3} s\n",
        session.summary.duration_s
    ));
    out.push_str(&format!(
        "- Mean sample rate: {:.2} Hz\n\n",
        session.summary.mean_rate_hz
    ));
    out.push_str("| Channel | Unit | Count | Min | Max | Peak-to-peak | Mean | RMS | Noise |\n");
    out.push_str("| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |\n");
    for channel in &session.summary.channels {
        if channel.count == 0 {
            out.push_str(&format!(
                "| {} | {} | 0 | - | - | - | - | - | - |\n",
                channel.name, channel.unit
            ));
        } else {
            out.push_str(&format!(
                "| {} | {} | {} | {:.4} | {:.4} | {:.4} | {:.4} | {:.4} | {:.4} |\n",
                channel.name,
                channel.unit,
                channel.count,
                channel.min,
                channel.max,
                channel.peak_to_peak(),
                channel.mean,
                channel.rms,
                channel.noise
            ));
        }
    }
    out.push('\n');
}

fn push_comparison_section(out: &mut String, a: &SessionSummary, b: &SessionSummary) {
    out.push_str("## Comparison (B − A)\n\n");
    out.push_str(
        "| Channel | RMS A | RMS B | Δ RMS | Noise A | Noise B | Δ Noise | Δ Peak-to-peak |\n",
    );
    out.push_str("| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |\n");
    for channel in 0..POSE_CHANNEL_NAMES.len() {
        let left = &a.channels[channel];
        let right = &b.channels[channel];
        out.push_str(&format!(
            "| {} | {:.4} | {:.4} | {:+.4} | {:.4} | {:.4} | {:+.4} | {:+.4} |\n",
            left.name,
            left.rms,
            right.rms,
            right.rms - left.rms,
            left.noise,
            right.noise,
            right.noise - left.noise,
            right.peak_to_peak() - left.peak_to_peak()
        ));
    }
    out.push('\n');
}

/// Writes [`format_summary_report`] to `path`, creating missing parent folders.
pub fn write_summary_report(
    path: impl AsRef<Path>,
    session_a: &SessionReport<'_>,
    session_b: Option<&SessionReport<'_>>,
) -> io::Result<()> {
    let path = path.as_ref();
    if let Some(parent) = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
    {
        fs::create_dir_all(parent)?;
    }
    fs::write(path, format_summary_report(session_a, session_b))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pairs_position_and_orientation_lines_into_pose_samples() {
        let records = vec![
            LogRecord::from_raw(10.0, "Estimated State:"),
            LogRecord::from_raw(10.0, "Position (x, y, z): 1.000, 2.000, 3.000"),
            LogRecord::from_raw(10.0, "Orientation (rx, ry, rz): 4.000, 5.000, 6.000"),
            LogRecord::from_raw(10.05, "Raw Sensor Data: 1, 2, 3, 4, 5, 6, 7, 8, 9"),
            LogRecord::from_raw(10.05, "Position (x, y, z): 1.500, 2.500, 3.500"),
            LogRecord::from_raw(10.05, "Orientation (rx, ry, rz): 4.500, 5.500, 6.500"),
        ];
        let samples = extract_pose_samples(&records);
        assert_eq!(samples.len(), 2);
        assert!((samples[0].time_s - 0.0).abs() < 1e-9);
        assert_eq!(samples[0].position, [1.0, 2.0, 3.0]);
        assert_eq!(samples[0].orientation_deg, [4.0, 5.0, 6.0]);
        assert!((samples[1].time_s - 0.05).abs() < 1e-9);
        assert_eq!(samples[1].position, [1.5, 2.5, 3.5]);
        assert_eq!(samples[1].orientation_deg, [4.5, 5.5, 6.5]);
    }

    #[test]
    fn accepts_orientation_before_position_and_condensed_state_lines() {
        let records = vec![
            LogRecord::from_raw(0.0, "Orientation (rx, ry, rz): -1.000, 0.000, 1.000"),
            LogRecord::from_raw(0.01, "Position (x, y, z): 0.200, -0.300, 0.400"),
            LogRecord::from_raw(
                0.2,
                "Estimated State: 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12",
            ),
        ];
        let samples = extract_pose_samples(&records);
        assert_eq!(samples.len(), 2);
        assert_eq!(samples[0].position, [0.2, -0.3, 0.4]);
        assert_eq!(samples[0].orientation_deg, [-1.0, 0.0, 1.0]);
        assert!((samples[0].time_s - 0.01).abs() < 1e-9);
        assert_eq!(samples[1].position, [1.0, 2.0, 3.0]);
        assert_eq!(samples[1].orientation_deg, [4.0, 5.0, 6.0]);
        assert!((samples[1].time_s - 0.2).abs() < 1e-9);
    }

    #[test]
    fn keeps_unpaired_far_apart_lines_and_drops_stale_pending_values() {
        let records = vec![
            LogRecord::from_raw(0.0, "Position (x, y, z): 1.000, 0.000, 0.000"),
            LogRecord::from_raw(0.5, "Orientation (rx, ry, rz): 10.000, 0.000, 0.000"),
            LogRecord::from_raw(0.6, "Position (x, y, z): 2.000, 0.000, 0.000"),
            LogRecord::from_raw(0.65, "Orientation (rx, ry, rz): 20.000, 0.000, 0.000"),
            LogRecord::from_raw(0.7, "Orientation (rx, ry, rz): 30.000, 0.000, 0.000"),
        ];
        let samples = extract_pose_samples(&records);
        assert_eq!(samples.len(), 2);
        // The 0.0 position goes stale when the 0.5 orientation arrives and is
        // dropped; the 0.6 position then pairs with that pending 0.5
        // orientation. The 0.65 orientation is overwritten by the 0.7 one,
        // which stays unpaired and is emitted with a zero position.
        assert_eq!(samples[0].position, [2.0, 0.0, 0.0]);
        assert_eq!(samples[0].orientation_deg, [10.0, 0.0, 0.0]);
        assert!((samples[0].time_s - 0.6).abs() < 1e-9);
        assert_eq!(samples[1].position, [0.0; 3]);
        assert_eq!(samples[1].orientation_deg, [30.0, 0.0, 0.0]);
        assert!((samples[1].time_s - 0.7).abs() < 1e-9);
    }

    #[test]
    fn sorts_samples_and_returns_empty_for_empty_input() {
        assert!(extract_pose_samples(&[]).is_empty());
        let records = vec![
            LogRecord::from_raw(1.0, "Estimated State: 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0"),
            LogRecord::from_raw(0.5, "Estimated State: 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0"),
            LogRecord::from_raw(2.0, "Estimated State: 4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0"),
        ];
        let samples = extract_pose_samples(&records);
        let times: Vec<f64> = samples.iter().map(|sample| sample.time_s).collect();
        let xs: Vec<f32> = samples.iter().map(|sample| sample.position[0]).collect();
        assert_eq!(times, vec![0.0, 0.5, 1.5]);
        assert_eq!(xs, vec![2.0, 3.0, 4.0]);
    }

    #[test]
    fn summary_computes_min_max_mean_rms_and_noise() {
        let samples: Vec<PoseSample> = [1.0f32, 2.0, 3.0, 2.0]
            .into_iter()
            .enumerate()
            .map(|(index, x)| PoseSample {
                time_s: index as f64 * 0.5,
                position: [x, 2.0, -1.0],
                orientation_deg: [10.0, 20.0, 30.0],
            })
            .collect();
        let summary = SessionSummary::from_pose_samples(&samples).expect("summary");
        assert_eq!(summary.sample_count, 4);
        assert_eq!(summary.duration_s, 1.5);
        assert!((summary.mean_rate_hz - 2.0).abs() < 1e-12);

        let x = &summary.channels[0];
        assert_eq!(x.name, "X");
        assert_eq!(x.unit, "mm");
        assert_eq!(x.count, 4);
        assert_eq!(x.min, 1.0);
        assert_eq!(x.max, 3.0);
        assert_eq!(x.peak_to_peak(), 2.0);
        assert_eq!(x.mean, 2.0);
        assert!((x.rms - 4.5f64.sqrt()).abs() < 1e-12);
        // Differences: 1, 1, -1 => sqrt(3 / (2 * 3)) = sqrt(0.5).
        assert!((x.noise - 0.5f64.sqrt()).abs() < 1e-12);

        let rz = &summary.channels[5];
        assert_eq!(rz.name, "RZ");
        assert_eq!(rz.unit, "deg");
        assert_eq!(rz.mean, 30.0);
        assert_eq!(rz.rms, 30.0);
        assert_eq!(rz.noise, 0.0);
    }

    #[test]
    fn empty_and_single_sample_summaries_are_handled() {
        assert!(SessionSummary::from_pose_samples(&[]).is_none());
        let single = [PoseSample {
            time_s: 0.25,
            position: [1.0, -2.0, 3.0],
            orientation_deg: [0.0; 3],
        }];
        let summary = SessionSummary::from_pose_samples(&single).expect("summary");
        assert_eq!(summary.sample_count, 1);
        assert_eq!(summary.duration_s, 0.0);
        assert_eq!(summary.mean_rate_hz, 0.0);
        assert_eq!(summary.channels[0].noise, 0.0);
        assert_eq!(summary.channels[1].rms, 2.0);
    }

    #[test]
    fn pose_session_loads_csv_and_reports_clear_errors() {
        use crate::csv_log::write_records_csv;

        let records = vec![
            LogRecord::from_raw(
                5.0,
                "Estimated State: 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12",
            ),
            LogRecord::from_raw(5.5, "Position (x, y, z): 6.000, -9.000, 0.000"),
            LogRecord::from_raw(5.5, "Orientation (rx, ry, rz): 0, 0, 0"),
        ];
        let expected = PoseSession::from_records(&records).expect("pose session");
        assert_eq!(expected.samples.len(), 2);
        assert_eq!(expected.summary.sample_count, 2);
        assert_eq!(expected.max_abs_translation, 9.0);
        assert!(PoseSession::from_records(&[]).is_none());
        assert!(
            PoseSession::from_records(&[LogRecord::from_raw(0.0, "Debug stream: ON")]).is_none()
        );

        let mut path = std::env::temp_dir();
        path.push(format!(
            "cad_mouse_pose_session_core_{}_{}.csv",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|duration| duration.as_nanos())
                .unwrap_or(0)
        ));
        write_records_csv(&path, &records).expect("write session CSV");
        let loaded = PoseSession::load_csv(&path).expect("load session CSV");
        assert_eq!(loaded, expected);
        std::fs::remove_file(&path).ok();

        let non_pose = vec![LogRecord::from_raw(0.0, "Debug stream: ON")];
        write_records_csv(&path, &non_pose).expect("write non-pose CSV");
        let error = PoseSession::load_csv(&path).expect_err("no pose samples");
        assert!(matches!(error, SessionLoadError::NoPoseSamples { .. }));
        std::fs::remove_file(&path).ok();

        let error = PoseSession::load_csv(&path).expect_err("missing file");
        assert!(matches!(error, SessionLoadError::Csv { .. }));
    }

    #[test]
    fn report_contains_tables_comparison_and_is_written_to_disk() {
        let make = |offset: f32| {
            let samples: Vec<PoseSample> = (0..5)
                .map(|index| PoseSample {
                    time_s: index as f64 * 0.1,
                    position: [index as f32 + offset, 0.0, 0.0],
                    orientation_deg: [0.0, 0.0, 0.0],
                })
                .collect();
            SessionSummary::from_pose_samples(&samples).expect("summary")
        };
        let summary_a = make(0.0);
        let summary_b = make(10.0);
        let report_a = SessionReport {
            label: "Session A",
            source: "a.csv",
            summary: &summary_a,
        };
        let report_b = SessionReport {
            label: "Session B",
            source: "b.csv",
            summary: &summary_b,
        };
        let report = format_summary_report(&report_a, Some(&report_b));
        assert!(report.contains("# CAD Mouse MK2 session summary report"));
        assert!(report.contains("## Session A — a.csv"));
        assert!(report.contains("## Session B — b.csv"));
        assert!(report.contains("| X | mm | 5 |"));
        assert!(report.contains("## Comparison (B − A)"));
        assert!(
            report.contains(
                "| X | 2.4495 | 12.0830 | +9.6336 | 0.7071 | 0.7071 | +0.0000 | +0.0000 |"
            )
        );
        assert!(!format_summary_report(&report_a, None).contains("Comparison"));

        let mut path = std::env::temp_dir();
        path.push(format!(
            "cad_mouse_session_report_{}_{}/report.md",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|duration| duration.as_nanos())
                .unwrap_or(0)
        ));
        write_summary_report(&path, &report_a, Some(&report_b)).expect("write report");
        let written = fs::read_to_string(&path).expect("read report");
        assert_eq!(written, report);
        if let Some(parent) = path.parent() {
            fs::remove_dir_all(parent).ok();
        }
    }
}
