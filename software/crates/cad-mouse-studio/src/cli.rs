//! Headless command-line report generation.
//!
//! `--report <session.csv>` summarizes a recorded session and writes the
//! Markdown report to stdout or to `--out <file>`; `--compare <session_b.csv>`
//! adds a second session and a `B − A` comparison table. No window or device is
//! opened in this mode, so reports can be generated offline or from scripts.

use std::path::PathBuf;

use cad_mouse_core::session::{
    PoseSession, SessionReport, format_summary_report, write_summary_report,
};

/// Command-line help text shown for `--help`.
pub const USAGE: &str = "\
CAD Mouse Studio — diagnostics and LED control for the CAD Mouse MK2

Usage:
  cad-mouse-studio [--simulate | --simulate-serial]
  cad-mouse-studio --report <session.csv> [--compare <session_b.csv>] [--out <report.md>]
  cad-mouse-studio --help

GUI options:
  --simulate          Simulate both HID and serial devices (no hardware opened)
  --simulate-serial   Simulate only the serial debug stream (real HID)

Headless report (no window opened):
  --report <csv>      Recorded session CSV to summarize (Session A)
  --compare <csv>     Optional second session (Session B) with a B - A comparison
  --out <md>          Write the Markdown report to this file instead of stdout

With no options the desktop application starts normally.";

#[derive(Debug, Clone, PartialEq, Eq)]
struct ReportArgs {
    session_a: PathBuf,
    session_b: Option<PathBuf>,
    output: Option<PathBuf>,
}

#[derive(Debug, PartialEq, Eq)]
struct ReportOutput {
    markdown: String,
    written_to: Option<PathBuf>,
}

/// Runs the headless CLI when `--report` is present.
///
/// Returns `None` when the arguments are for the normal GUI; otherwise returns
/// the process exit code (0 on success, 2 on invalid arguments or I/O errors).
pub fn run(args: &[String]) -> Option<i32> {
    if !args.iter().any(|arg| arg == "--report") {
        return None;
    }
    match build_report(args) {
        Ok(output) => {
            match &output.written_to {
                Some(path) => println!("Summary report written to {}", path.display()),
                None => print!("{}", output.markdown),
            }
            Some(0)
        }
        Err(message) => {
            eprintln!("error: {message}");
            Some(2)
        }
    }
}

fn parse_report_args(args: &[String]) -> Result<ReportArgs, String> {
    let mut session_a: Option<PathBuf> = None;
    let mut session_b: Option<PathBuf> = None;
    let mut output: Option<PathBuf> = None;
    let mut index = 0usize;

    while index < args.len() {
        let flag = args[index].as_str();
        match flag {
            "--report" => {
                let value = args
                    .get(index + 1)
                    .ok_or_else(|| "--report requires a CSV path".to_owned())?;
                if session_a.replace(PathBuf::from(value)).is_some() {
                    return Err("--report was given more than once".to_owned());
                }
                index += 2;
            }
            "--compare" => {
                let value = args
                    .get(index + 1)
                    .ok_or_else(|| "--compare requires a CSV path".to_owned())?;
                if session_b.replace(PathBuf::from(value)).is_some() {
                    return Err("--compare was given more than once".to_owned());
                }
                index += 2;
            }
            "--out" => {
                let value = args
                    .get(index + 1)
                    .ok_or_else(|| "--out requires a file path".to_owned())?;
                if output.replace(PathBuf::from(value)).is_some() {
                    return Err("--out was given more than once".to_owned());
                }
                index += 2;
            }
            other => {
                return Err(format!(
                    "unexpected argument '{other}' in report mode\n\n{USAGE}"
                ));
            }
        }
    }

    let session_a = session_a.ok_or_else(|| format!("--report <csv> is required\n\n{USAGE}"))?;
    Ok(ReportArgs {
        session_a,
        session_b,
        output,
    })
}

fn build_report(args: &[String]) -> Result<ReportOutput, String> {
    let parsed = parse_report_args(args)?;
    let session_a =
        PoseSession::load_csv(&parsed.session_a).map_err(|error| format!("session A: {error}"))?;
    let session_b = parsed
        .session_b
        .as_ref()
        .map(|path| PoseSession::load_csv(path).map_err(|error| format!("session B: {error}")))
        .transpose()?;

    let source_a = parsed.session_a.to_string_lossy().into_owned();
    let source_b = parsed
        .session_b
        .as_ref()
        .map(|path| path.to_string_lossy().into_owned());
    let report_a = SessionReport {
        label: "Session A",
        source: &source_a,
        summary: &session_a.summary,
    };
    let report_b = session_b
        .as_ref()
        .zip(source_b.as_deref())
        .map(|(session, source)| SessionReport {
            label: "Session B",
            source,
            summary: &session.summary,
        });

    let markdown = format_summary_report(&report_a, report_b.as_ref());

    let written_to = match &parsed.output {
        Some(path) => {
            write_summary_report(path, &report_a, report_b.as_ref())
                .map_err(|error| format!("could not write {}: {error}", path.display()))?;
            Some(path.clone())
        }
        None => None,
    };

    Ok(ReportOutput {
        markdown,
        written_to,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp_path(name: &str, extension: &str) -> PathBuf {
        let mut path = std::env::temp_dir();
        path.push(format!(
            "cad_mouse_cli_{name}_{}_{}.{extension}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|duration| duration.as_nanos())
                .unwrap_or(0)
        ));
        path
    }

    fn write_pose_csv(path: &std::path::Path, xs: &[f32]) {
        let mut text = String::from("time_s,kind,v0,v1,v2,v3,v4,v5,v6,v7,v8,v9,v10,v11,raw_line\n");
        for (index, x) in xs.iter().enumerate() {
            let time_s = index as f64 * 0.1;
            let raw = format!("Estimated State: {x:.3}, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0");
            text.push_str(&format!(
                "{time_s:.3},estimated_state,{x},0,0,0,0,0,0,0,0,0,0,0,\"{raw}\"\n"
            ));
        }
        std::fs::write(path, text).expect("write test CSV");
    }

    #[test]
    fn report_to_stdout_contains_summary_without_comparison() {
        let path_a = temp_path("single_a", "csv");
        write_pose_csv(&path_a, &[1.0, 2.0, 3.0]);
        let args = vec!["--report".to_owned(), path_a.to_string_lossy().into_owned()];
        let output = build_report(&args).expect("report");
        std::fs::remove_file(&path_a).ok();

        assert!(output.written_to.is_none());
        assert!(
            output
                .markdown
                .contains("# CAD Mouse MK2 session summary report")
        );
        assert!(output.markdown.contains("## Session A — "));
        assert!(output.markdown.contains("| X | mm | 3 | 1.0000 | 3.0000 |"));
        assert!(!output.markdown.contains("Comparison"));
    }

    #[test]
    fn report_writes_file_with_session_b_comparison() {
        let path_a = temp_path("compare_a", "csv");
        let path_b = temp_path("compare_b", "csv");
        let out_path = temp_path("out", "md");
        write_pose_csv(&path_a, &[1.0, 2.0, 3.0]);
        write_pose_csv(&path_b, &[10.0, 12.0, 14.0]);
        let args = vec![
            "--report".to_owned(),
            path_a.to_string_lossy().into_owned(),
            "--compare".to_owned(),
            path_b.to_string_lossy().into_owned(),
            "--out".to_owned(),
            out_path.to_string_lossy().into_owned(),
        ];
        let output = build_report(&args).expect("report");
        let written = std::fs::read_to_string(&out_path).expect("read report file");
        std::fs::remove_file(&path_a).ok();
        std::fs::remove_file(&path_b).ok();
        std::fs::remove_file(&out_path).ok();

        assert_eq!(output.written_to.as_deref(), Some(out_path.as_path()));
        assert_eq!(written, output.markdown);
        assert!(output.markdown.contains("## Session B — "));
        assert!(output.markdown.contains("## Comparison (B − A)"));
        assert!(
            output
                .markdown
                .contains("| X | 2.1602 | 12.1106 | +9.9504 |")
        );
    }

    #[test]
    fn invalid_report_arguments_and_missing_files_are_errors() {
        let error = build_report(&["--report".to_owned()]).expect_err("missing path");
        assert!(error.contains("--report requires a CSV path"));

        let path_a = temp_path("bad_args", "csv");
        write_pose_csv(&path_a, &[1.0, 2.0]);
        let error = build_report(&[
            "--report".to_owned(),
            path_a.to_string_lossy().into_owned(),
            "--bogus".to_owned(),
        ])
        .expect_err("unknown flag");
        std::fs::remove_file(&path_a).ok();
        assert!(error.contains("unexpected argument '--bogus'"));

        let missing = temp_path("missing", "csv");
        let error = build_report(&[
            "--report".to_owned(),
            missing.to_string_lossy().into_owned(),
        ])
        .expect_err("missing file");
        assert!(error.contains("session A: could not read"));
    }

    #[test]
    fn report_mode_is_inactive_without_the_flag() {
        assert!(run(&["--simulate".to_owned()]).is_none());
        assert!(run(&[]).is_none());
    }
}
