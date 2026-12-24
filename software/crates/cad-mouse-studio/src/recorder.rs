use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, Sender, SyncSender, TrySendError};
use std::thread::{self, JoinHandle};

use anyhow::Context;
use cad_mouse_core::csv_log::{CsvRecorder, LogRecord};

const RECORDER_QUEUE_CAPACITY: usize = 16_384;

enum RecorderCommand {
    Record(LogRecord),
    Finish,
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
pub struct Recorder {
    path: PathBuf,
    command_tx: SyncSender<RecorderCommand>,
    written: Arc<AtomicU64>,
    dropped: Arc<AtomicU64>,
    status_rx: Option<Receiver<RecorderSummary>>,
    join_handle: Option<JoinHandle<()>>,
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

        let thread_written = Arc::clone(&written);
        let thread_dropped = Arc::clone(&dropped);
        let thread_path = path.clone();

        let join_handle = thread::Builder::new()
            .name("cad-mouse-recorder".to_owned())
            .spawn(move || {
                recorder_main(
                    csv,
                    command_rx,
                    status_tx,
                    thread_path,
                    thread_written,
                    thread_dropped,
                );
            })
            .context("spawn CSV recorder thread")?;

        Ok(Self {
            path,
            command_tx,
            written,
            dropped,
            status_rx: Some(status_rx),
            join_handle: Some(join_handle),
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

    /// Stops the writer, flushes and closes the file, and returns a summary.
    pub fn finish(mut self) -> RecorderSummary {
        self.stop_inner().unwrap_or(RecorderSummary {
            path: self.path.clone(),
            written: self.written(),
            dropped: self.dropped(),
            error: Some("recorder status unavailable".to_owned()),
        })
    }

    fn stop_inner(&mut self) -> Option<RecorderSummary> {
        let handle = self.join_handle.take()?;
        // Blocking send is safe here: the writer thread keeps draining the
        // queue until it receives Finish, then exits.
        let _ = self.command_tx.send(RecorderCommand::Finish);
        let _ = handle.join();
        self.status_rx.take().and_then(|rx| rx.try_recv().ok())
    }
}

impl Drop for Recorder {
    fn drop(&mut self) {
        if let Some(handle) = self.join_handle.take() {
            let _ = self.command_tx.send(RecorderCommand::Finish);
            let _ = handle.join();
        }
    }
}

fn recorder_main(
    mut csv: CsvRecorder,
    command_rx: Receiver<RecorderCommand>,
    status_tx: Sender<RecorderSummary>,
    path: PathBuf,
    written: Arc<AtomicU64>,
    dropped: Arc<AtomicU64>,
) {
    let mut error = None;

    while let Ok(command) = command_rx.recv() {
        match command {
            RecorderCommand::Record(record) => {
                if error.is_none() {
                    match csv.write(&record) {
                        Ok(()) => {
                            written.fetch_add(1, Ordering::Relaxed);
                        }
                        Err(err) => error = Some(format!("CSV write failed: {err}")),
                    }
                }
            }
            RecorderCommand::Finish => break,
        }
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

#[cfg(test)]
mod tests {
    use super::*;
    use cad_mouse_core::csv_log::read_records_csv;

    #[test]
    fn background_recorder_writes_valid_csv() {
        let mut path = std::env::temp_dir();
        path.push(format!(
            "cad_mouse_studio_recorder_{}_{}.csv",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_nanos())
                .unwrap_or(0)
        ));

        let recorder = Recorder::start(&path).expect("start recorder");
        let records = vec![
            LogRecord::from_raw(
                0.0,
                "Raw Sensor Data: 1.000, 2.000, 3.000, 4.000, 5.000, 6.000, 7.000, 8.000, 9.000",
            ),
            LogRecord::from_raw(0.05, "Estimated State:"),
            LogRecord::from_raw(0.05, "Position (x, y, z): 1.000, -2.000, 0.500"),
        ];
        for record in &records {
            assert!(recorder.try_record(record.clone()));
        }
        let summary = recorder.finish();
        assert_eq!(summary.path, path);
        assert_eq!(summary.written, 3);
        assert_eq!(summary.dropped, 0);
        assert!(summary.error.is_none(), "{:?}", summary.error);

        let read_back = read_records_csv(&path).expect("read CSV back");
        std::fs::remove_file(&path).ok();
        assert_eq!(read_back, records);
    }
}
