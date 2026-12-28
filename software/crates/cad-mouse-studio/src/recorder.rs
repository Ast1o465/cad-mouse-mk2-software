use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{
    self, Receiver, RecvTimeoutError, Sender, SyncSender, TryRecvError, TrySendError,
};
use std::thread;
use std::time::Duration;

use anyhow::Context;
use cad_mouse_core::csv_log::{CsvRecorder, LogRecord};

const RECORDER_QUEUE_CAPACITY: usize = 16_384;
const RECORDER_POLL_INTERVAL: Duration = Duration::from_millis(5);

enum RecorderCommand {
    Record(LogRecord),
}

/// Summary returned when a recording is stopped.
#[derive(Debug, Clone)]
pub struct RecorderSummary {
    pub path: PathBuf,
    pub written: u64,
    pub dropped: u64,
    pub error: Option<String>,
}

/// Background CSV recorder. Rows are sent over a bounded queue so disk I/O
/// never blocks the UI thread and memory use stays bounded.
///
/// Stopping is asynchronous: [`Recorder::request_stop`] flags the writer thread
/// and returns immediately, and [`Recorder::poll_summary`] yields the final
/// summary once the writer has flushed and exited. Dropping a recorder also
/// only requests the stop; it never joins the writer on the calling thread.
pub struct Recorder {
    path: PathBuf,
    command_tx: SyncSender<RecorderCommand>,
    stop: Arc<AtomicBool>,
    stop_requested: bool,
    written: Arc<AtomicU64>,
    dropped: Arc<AtomicU64>,
    status_rx: Receiver<RecorderSummary>,
}

impl Recorder {
    /// Creates a CSV file (and its parent directory if needed) and starts the
    /// background writer thread.
    pub fn start(path: impl AsRef<Path>) -> anyhow::Result<Self> {
        let path = path.as_ref().to_path_buf();
        if let Some(parent) = path
            .parent()
            .filter(|parent| !parent.as_os_str().is_empty())
        {
            std::fs::create_dir_all(parent)
                .with_context(|| format!("create recording directory {}", parent.display()))?;
        }
        let csv = CsvRecorder::create(&path)
            .with_context(|| format!("create recording file {}", path.display()))?;

        let (command_tx, command_rx) = mpsc::sync_channel(RECORDER_QUEUE_CAPACITY);
        let (status_tx, status_rx) = mpsc::channel();
        let written = Arc::new(AtomicU64::new(0));
        let dropped = Arc::new(AtomicU64::new(0));
        let stop = Arc::new(AtomicBool::new(false));

        let thread_written = Arc::clone(&written);
        let thread_dropped = Arc::clone(&dropped);
        let thread_stop = Arc::clone(&stop);
        let thread_path = path.clone();

        // The handle is detached: the writer thread exits on its own after the
        // stop flag is observed, drains queued rows, flushes and sends the
        // summary. No caller ever blocks joining it.
        let _ = thread::Builder::new()
            .name("cad-mouse-recorder".to_owned())
            .spawn(move || {
                recorder_main(
                    csv,
                    command_rx,
                    status_tx,
                    thread_path,
                    thread_written,
                    thread_dropped,
                    thread_stop,
                );
            })
            .context("spawn CSV recorder thread")?;

        Ok(Self {
            path,
            command_tx,
            stop,
            stop_requested: false,
            written,
            dropped,
            status_rx,
        })
    }

    /// Destination path of the CSV file being recorded.
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Rows actually written to the CSV file so far.
    pub fn written(&self) -> u64 {
        self.written.load(Ordering::Relaxed)
    }

    /// Rows dropped because the queue was full.
    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }

    /// Queues one row for writing. Returns false if the row was dropped or the
    /// writer thread has already stopped.
    pub fn try_record(&self, record: LogRecord) -> bool {
        match self.command_tx.try_send(RecorderCommand::Record(record)) {
            Ok(()) => true,
            Err(TrySendError::Full(_)) => {
                self.dropped.fetch_add(1, Ordering::Relaxed);
                false
            }
            Err(TrySendError::Disconnected(_)) => false,
        }
    }

    /// Requests the writer to drain queued rows, flush, close the file and
    /// exit. Returns immediately without waiting for disk I/O.
    pub fn request_stop(&mut self) {
        if !self.stop_requested {
            self.stop_requested = true;
            self.stop.store(true, Ordering::Release);
        }
    }

    /// Returns the final summary once the writer thread has finished after
    /// [`Recorder::request_stop`]. Never blocks.
    pub fn poll_summary(&mut self) -> Option<RecorderSummary> {
        if !self.stop_requested {
            return None;
        }
        match self.status_rx.try_recv() {
            Ok(summary) => Some(summary),
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => Some(RecorderSummary {
                path: self.path.clone(),
                written: self.written(),
                dropped: self.dropped(),
                error: Some("recorder thread stopped without a status summary".to_owned()),
            }),
        }
    }
}

impl Drop for Recorder {
    fn drop(&mut self) {
        // Only request the stop; never join the writer on the caller's thread.
        self.request_stop();
    }
}

fn recorder_main(
    mut csv: CsvRecorder,
    command_rx: Receiver<RecorderCommand>,
    status_tx: Sender<RecorderSummary>,
    path: PathBuf,
    written: Arc<AtomicU64>,
    dropped: Arc<AtomicU64>,
    stop: Arc<AtomicBool>,
) {
    let mut error = None;

    while !stop.load(Ordering::Acquire) {
        match command_rx.recv_timeout(RECORDER_POLL_INTERVAL) {
            Ok(RecorderCommand::Record(record)) => {
                record_row(&mut csv, &record, &written, &mut error);
            }
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => break,
        }
    }

    // Drain rows that were queued before the stop request.
    while let Ok(RecorderCommand::Record(record)) = command_rx.try_recv() {
        record_row(&mut csv, &record, &written, &mut error);
    }

    if error.is_none()
        && let Err(err) = csv.flush()
    {
        error = Some(format!("CSV flush failed: {err}"));
    }

    let _ = status_tx.send(RecorderSummary {
        path,
        written: csv.count(),
        dropped: dropped.load(Ordering::Relaxed),
        error,
    });
}

fn record_row(
    csv: &mut CsvRecorder,
    record: &LogRecord,
    written: &AtomicU64,
    error: &mut Option<String>,
) {
    if error.is_some() {
        return;
    }
    match csv.write(record) {
        Ok(()) => {
            written.fetch_add(1, Ordering::Relaxed);
        }
        Err(err) => *error = Some(format!("CSV write failed: {err}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_mouse_core::csv_log::read_records_csv;
    use std::time::Instant;

    fn temp_csv(name: &str) -> PathBuf {
        let mut path = std::env::temp_dir();
        path.push(format!(
            "cad_mouse_studio_recorder_{name}_{}_{}.csv",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_nanos())
                .unwrap_or(0)
        ));
        path
    }

    fn sample_records() -> Vec<LogRecord> {
        vec![
            LogRecord::from_raw(
                0.0,
                "Raw Sensor Data: 1.000, 2.000, 3.000, 4.000, 5.000, 6.000, 7.000, 8.000, 9.000",
            ),
            LogRecord::from_raw(0.05, "Estimated State:"),
            LogRecord::from_raw(0.05, "Position (x, y, z): 1.000, -2.000, 0.500"),
        ]
    }

    fn poll_until_summary(recorder: &mut Recorder) -> RecorderSummary {
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            if let Some(summary) = recorder.poll_summary() {
                return summary;
            }
            assert!(
                Instant::now() < deadline,
                "recorder timed out before reporting summary"
            );
            thread::sleep(Duration::from_millis(5));
        }
    }

    #[test]
    fn background_recorder_writes_valid_csv_via_async_stop() {
        let path = temp_csv("async");
        let mut recorder = Recorder::start(&path).expect("start recorder");
        let records = sample_records();
        for record in &records {
            assert!(recorder.try_record(record.clone()));
        }
        // Requesting the stop returns immediately; completion is polled.
        let started = Instant::now();
        recorder.request_stop();
        assert!(
            started.elapsed() < Duration::from_millis(100),
            "request_stop blocked for {:?}",
            started.elapsed()
        );
        let summary = poll_until_summary(&mut recorder);
        assert_eq!(summary.path, path);
        assert_eq!(summary.written, 3);
        assert_eq!(summary.dropped, 0);
        assert!(summary.error.is_none(), "{:?}", summary.error);

        let read_back = read_records_csv(&path).expect("read CSV back");
        std::fs::remove_file(&path).ok();
        assert_eq!(read_back, records);
    }

    #[test]
    fn drop_only_requests_stop_and_writer_still_flushes() {
        let path = temp_csv("drop");
        let records = sample_records();
        {
            let recorder = Recorder::start(&path).expect("start recorder");
            for record in &records {
                assert!(recorder.try_record(record.clone()));
            }
            // Dropping must not block; the detached writer drains and flushes.
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            if let Ok(read_back) = read_records_csv(&path)
                && read_back == records
            {
                break;
            }
            assert!(Instant::now() < deadline, "writer did not flush after drop");
            thread::sleep(Duration::from_millis(5));
        }
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn stop_with_full_queue_does_not_block_caller() {
        let path = temp_csv("full");
        let mut recorder = Recorder::start(&path).expect("start recorder");
        let record = LogRecord::from_raw(0.0, "Debug stream: OFF");
        // Fill the queue plus overflow until try_record starts dropping.
        for _ in 0..(RECORDER_QUEUE_CAPACITY + 512) {
            recorder.try_record(record.clone());
        }
        let started = Instant::now();
        recorder.request_stop();
        let _ = recorder.poll_summary();
        assert!(
            started.elapsed() < Duration::from_millis(100),
            "request_stop blocked for {:?}",
            started.elapsed()
        );
        let summary = poll_until_summary(&mut recorder);
        assert!(summary.written > 0, "writer wrote nothing: {summary:?}");
        assert!(summary.error.is_none(), "{:?}", summary.error);
        std::fs::remove_file(&path).ok();
    }
}
