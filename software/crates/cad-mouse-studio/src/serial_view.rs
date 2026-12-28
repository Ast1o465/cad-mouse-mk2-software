use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use cad_mouse_core::csv_log::{DEFAULT_CSV_READ_LIMITS, LogRecord, read_records_csv_with_limits};
use cad_mouse_core::led::{LedMessage, NUM_LEDS, Rgb};
use cad_mouse_core::log::LogEvent;
use cad_mouse_core::stats::WindowStats;
use eframe::egui::{self, Color32, RichText};
use egui_plot::{Corner, Legend, Line, Plot, PlotPoints};

use crate::recorder::Recorder;
use crate::serial_worker::{
    CadmEvent, CadmRequest, DEFAULT_BAUD, SerialEvent, SerialPortSummary, SerialWorker,
};

const MAX_LOG_LINES: usize = 200;
const MAX_CADM_EVENTS: usize = 512;
const MAX_POINTS_PER_SERIES: usize = 20_000;
const RATE_WINDOW: Duration = Duration::from_secs(1);
const DEBUG_HINT_DELAY: f32 = 2.5;
const WINDOW_CHOICES: [f64; 3] = [5.0, 10.0, 30.0];

const COLOR_OK: Color32 = Color32::from_rgb(80, 190, 110);
const COLOR_WARN: Color32 = Color32::from_rgb(235, 170, 70);
const COLOR_ERROR: Color32 = Color32::from_rgb(235, 95, 80);

const CHANNEL_COLORS: [Color32; 9] = [
    Color32::from_rgb(230, 90, 80),
    Color32::from_rgb(80, 190, 110),
    Color32::from_rgb(70, 145, 235),
    Color32::from_rgb(230, 140, 60),
    Color32::from_rgb(160, 110, 230),
    Color32::from_rgb(60, 190, 200),
    Color32::from_rgb(220, 200, 70),
    Color32::from_rgb(230, 120, 170),
    Color32::from_rgb(140, 160, 190),
];

const RAW_NAMES: [&str; 9] = [
    "S1 X", "S1 Y", "S1 Z", "S2 X", "S2 Y", "S2 Z", "S3 X", "S3 Y", "S3 Z",
];
const TEMP_NAMES: [&str; 3] = ["S1", "S2", "S3"];
const POS_NAMES: [&str; 3] = ["x", "y", "z"];
const ORI_NAMES: [&str; 3] = ["rx", "ry", "rz"];
const VEL_NAMES: [&str; 3] = ["vx", "vy", "vz"];
const ANG_NAMES: [&str; 3] = ["vrx", "vry", "vrz"];

#[derive(Clone, Copy)]
struct TimedSample<const N: usize> {
    t: f64,
    values: [f32; N],
}

struct LogEntry {
    time_s: f64,
    raw: String,
    event: LogEvent,
}

#[derive(Default)]
struct CalibrationInfo {
    samples: Option<u32>,
    max_stddev: Option<f32>,
    initial_rms: Option<f32>,
    final_rms: Option<f32>,
    failure: Option<String>,
}

impl CalibrationInfo {
    fn reset(&mut self) {
        *self = Self::default();
    }

    fn update(&mut self, event: &LogEvent) {
        match event {
            LogEvent::CalibrationSamples(samples) => {
                self.samples = Some(*samples);
                self.failure = None;
            }
            LogEvent::CalibrationMaxAxisStddev(value) => self.max_stddev = Some(*value),
            LogEvent::CalibrationInitialRms(value) => self.initial_rms = Some(*value),
            LogEvent::CalibrationFinalRms(value) => self.final_rms = Some(*value),
            LogEvent::CalibrationFailed(message) => self.failure = Some(message.clone()),
            _ => {}
        }
    }

    fn has_data(&self) -> bool {
        self.samples.is_some()
            || self.max_stddev.is_some()
            || self.initial_rms.is_some()
            || self.final_rms.is_some()
            || self.failure.is_some()
    }
}

struct RecordingState {
    recorder: Recorder,
    stopping: bool,
}

struct ReplayLoad {
    path: PathBuf,
    rx: Receiver<Result<Vec<LogRecord>, String>>,
}

/// Longest pause reproduced between consecutive replayed records. Larger
/// timestamp gaps are shortened so a recording with idle periods does not
/// appear frozen during replay.
const MAX_REPLAY_GAP_SECS: f64 = 2.0;

/// Builds the playback timeline for records, starting at 0 and clamping each
/// inter-record delta to `0..=MAX_REPLAY_GAP_SECS`. Non-monotonic timestamps
/// are already rejected by the CSV reader; this clamp also guards records
/// constructed in memory.
fn replay_timeline(records: &[LogRecord]) -> Vec<f64> {
    let mut timeline = Vec::with_capacity(records.len());
    let mut current = 0.0f64;
    let mut previous = records.first().map(|record| record.time_s);
    for (index, record) in records.iter().enumerate() {
        if index == 0 {
            timeline.push(0.0);
            continue;
        }
        let previous_time = previous.unwrap_or(record.time_s);
        let delta = record.time_s - previous_time;
        let delta = if delta.is_finite() && delta > 0.0 {
            delta.min(MAX_REPLAY_GAP_SECS)
        } else {
            0.0
        };
        current += delta;
        timeline.push(current);
        previous = Some(record.time_s);
    }
    timeline
}

struct ReplayState {
    records: Vec<LogRecord>,
    /// Playback time for each record in seconds from the first record.
    timeline: Vec<f64>,
    next_index: usize,
    started: Instant,
    offset: f64,
    playing: bool,
    path: PathBuf,
}

impl ReplayState {
    fn position(&self, now: Instant) -> f64 {
        if self.playing {
            self.offset + now.saturating_duration_since(self.started).as_secs_f64()
        } else {
            self.offset
        }
    }

    fn last_time(&self) -> f64 {
        self.timeline.last().copied().unwrap_or(0.0)
    }

    fn toggle(&mut self, now: Instant) {
        if self.playing {
            self.offset = self.position(now);
            self.playing = false;
        } else {
            self.started = now;
            self.playing = true;
        }
    }
}

/// Serial diagnostics page: port connection, live plots, window statistics,
/// CSV recording and CSV replay.
pub struct SerialPanel {
    worker: SerialWorker,
    simulated: bool,
    ports: Vec<SerialPortSummary>,
    selected_port: usize,
    connected: Option<SerialPortSummary>,
    is_scanning: bool,
    initial_scan_handled: bool,
    status_message: String,
    last_error: Option<String>,
    debug_stream_requested: bool,
    debug_stream_ack: Option<bool>,

    window_secs: f64,
    session_started: Option<Instant>,
    last_sample_time: f64,
    raw_samples: VecDeque<TimedSample<9>>,
    temperatures: VecDeque<TimedSample<3>>,
    position: VecDeque<TimedSample<3>>,
    orientation: VecDeque<TimedSample<3>>,
    velocity: VecDeque<TimedSample<3>>,
    angular_velocity: VecDeque<TimedSample<3>>,
    total_lines: u64,
    sample_lines: u64,
    malformed_lines: u64,
    other_lines: u64,
    rate_times: VecDeque<Instant>,
    raw_log: VecDeque<LogEntry>,
    calibration: CalibrationInfo,

    recording: Option<RecordingState>,
    record_path: String,
    recording_message: String,

    replay: Option<ReplayState>,
    replay_loading: Option<ReplayLoad>,
    pending_replay: Option<String>,
    replay_path: String,

    led_messages: VecDeque<LedMessage>,
    latest_led_live: Option<([Rgb; NUM_LEDS], Instant)>,
    connection_generation: u64,
    cadm_events: VecDeque<CadmEvent>,
}

impl SerialPanel {
    pub fn new(ctx: &egui::Context, simulated: bool) -> Self {
        let worker = if simulated {
            SerialWorker::spawn_simulated(ctx.clone())
        } else {
            SerialWorker::spawn(ctx.clone())
        };
        worker.refresh();

        Self {
            worker,
            simulated,
            ports: Vec::new(),
            selected_port: 0,
            connected: None,
            is_scanning: true,
            initial_scan_handled: false,
            status_message: "Scanning for serial ports...".to_owned(),
            last_error: None,
            debug_stream_requested: false,
            debug_stream_ack: None,
            window_secs: 10.0,
            session_started: None,
            last_sample_time: 0.0,
            raw_samples: VecDeque::new(),
            temperatures: VecDeque::new(),
            position: VecDeque::new(),
            orientation: VecDeque::new(),
            velocity: VecDeque::new(),
            angular_velocity: VecDeque::new(),
            total_lines: 0,
            sample_lines: 0,
            malformed_lines: 0,
            other_lines: 0,
            rate_times: VecDeque::new(),
            raw_log: VecDeque::new(),
            calibration: CalibrationInfo::default(),
            recording: None,
            record_path: default_record_path(),
            recording_message: String::new(),
            replay: None,
            replay_loading: None,
            pending_replay: None,
            replay_path: String::new(),
            led_messages: VecDeque::new(),
            latest_led_live: None,
            connection_generation: 0,
            cadm_events: VecDeque::new(),
        }
    }

    pub fn is_connected(&self) -> bool {
        self.connected.is_some()
    }

    pub fn connected_port_label(&self) -> Option<String> {
        self.connected.as_ref().map(SerialPortSummary::display_name)
    }

    pub fn is_simulated(&self) -> bool {
        self.simulated
    }

    pub fn connection_generation(&self) -> u64 {
        self.connection_generation
    }

    pub fn send_command(&self, command: impl Into<String>) {
        self.worker.send_command(command);
    }

    /// Queues one `CADM v1` request for the serial worker. Mutating commands
    /// must be wrapped in [`CadmRequest::Confirmed`] only after the calibration
    /// panel has obtained explicit user confirmation.
    pub fn send_cadm(&self, request: CadmRequest) {
        self.worker.send_cadm(request);
    }

    /// Drains typed `CADM v1` outcomes accumulated since the last tick.
    pub fn drain_cadm_events(&mut self) -> Vec<CadmEvent> {
        self.cadm_events.drain(..).collect()
    }

    pub fn drain_led_messages(&mut self) -> Vec<LedMessage> {
        self.led_messages.drain(..).collect()
    }

    /// Latest `LED LIVE` pixel frame, only while it is fresh enough to be
    /// considered live hardware feedback.
    pub fn latest_led_live(&self, now: Instant, max_age: Duration) -> Option<[Rgb; NUM_LEDS]> {
        self.latest_led_live.and_then(|(colors, at)| {
            (now.saturating_duration_since(at) <= max_age).then_some(colors)
        })
    }

    /// True once the firmware has acknowledged the debug stream as ON.
    pub fn debug_stream_on(&self) -> bool {
        self.debug_stream_requested && self.debug_stream_ack == Some(true)
    }

    pub fn render_compact_port_bar(&mut self, ui: &mut egui::Ui) {
        self.render_connection_bar(ui);
    }

    pub fn wants_repaint(&self) -> bool {
        self.connected.is_some()
            || self.is_scanning
            || self.recording.is_some()
            || self.replay_loading.is_some()
            || self.replay.as_ref().is_some_and(|replay| replay.playing)
    }

    /// App-wide logic tick: drains worker events, advances replay and trims
    /// series to the active time window.
    pub fn tick(&mut self, now: Instant) {
        while let Ok(event) = self.worker.try_recv() {
            self.handle_event(event);
        }

        self.poll_recording();
        self.poll_replay_load(now);
        self.tick_replay(now);

        if let Some(replay) = &self.replay {
            let position = replay.position(now);
            self.trim_window(position);
        } else if self.connected.is_some() {
            let elapsed = self.live_elapsed(now);
            self.trim_window(elapsed);
            let cutoff = now.checked_sub(RATE_WINDOW).unwrap_or(now);
            while self.rate_times.front().is_some_and(|at| *at < cutoff) {
                self.rate_times.pop_front();
            }
        }
    }

    fn live_elapsed(&self, now: Instant) -> f64 {
        self.session_started
            .map(|started| now.saturating_duration_since(started).as_secs_f64())
            .unwrap_or(0.0)
    }

    fn refresh(&mut self) {
        self.is_scanning = true;
        self.last_error = None;
        self.status_message = "Scanning for serial ports...".to_owned();
        self.worker.refresh();
    }

    fn handle_event(&mut self, event: SerialEvent) {
        match event {
            SerialEvent::Ports(ports) => {
                self.is_scanning = false;
                let previous_name = self
                    .ports
                    .get(self.selected_port)
                    .map(|port| port.name.clone());
                self.ports = ports;
                self.selected_port = previous_name
                    .and_then(|name| self.ports.iter().position(|port| port.name == name))
                    .or_else(|| {
                        self.ports
                            .iter()
                            .position(|port| port.simulated || port.label.contains("USB"))
                    })
                    .unwrap_or(0);

                if self.connected.is_none() && self.replay.is_none() {
                    if self.ports.is_empty() {
                        self.status_message =
                            "No serial ports found. Connect CAD Mouse MK2 and press Refresh."
                                .to_owned();
                    } else {
                        self.status_message = format!(
                            "Found {} serial port(s). Select the mouse USB serial port and press Connect.",
                            self.ports.len()
                        );
                    }
                }

                if self.simulated && !self.initial_scan_handled && self.connected.is_none() {
                    self.initial_scan_handled = true;
                    if let Some(index) = self.ports.iter().position(|port| port.simulated) {
                        self.selected_port = index;
                        self.last_error = None;
                        self.status_message =
                            "Opening simulated firmware debug stream...".to_owned();
                        self.worker.open(&self.ports[index].name, DEFAULT_BAUD);
                    }
                }
            }
            SerialEvent::Opened(port) => {
                self.connected = Some(port.clone());
                self.is_scanning = false;
                self.last_error = None;
                self.reset_data();
                self.session_started = Some(Instant::now());
                self.last_sample_time = 0.0;
                self.debug_stream_requested = true;
                self.debug_stream_ack = None;
                self.connection_generation = self.connection_generation.wrapping_add(1);
                self.worker.set_debug_stream(true);
                self.status_message = format!(
                    "Connected to {} at {} baud. Requested firmware debug stream...",
                    port.display_name(),
                    DEFAULT_BAUD
                );
            }
            SerialEvent::Closed { reason } => {
                self.connected = None;
                self.session_started = None;
                self.debug_stream_requested = false;
                self.debug_stream_ack = None;
                self.latest_led_live = None;
                self.led_messages.clear();
                self.cadm_events.clear();
                if self.replay.is_none() {
                    match reason {
                        Some(reason) => {
                            self.status_message = "Serial port closed.".to_owned();
                            self.last_error = Some(reason);
                        }
                        None => {
                            self.status_message =
                                "Disconnected. Select a port and press Connect to record again."
                                    .to_owned();
                            self.last_error = None;
                        }
                    }
                }
            }
            SerialEvent::Line { at, raw, event } => {
                if self.replay.is_some() {
                    return;
                }
                if self.total_lines == 0
                    && let Some(port) = &self.connected
                {
                    self.status_message =
                        format!("Receiving serial log from {}.", port.display_name());
                }
                let time_s = match self.session_started {
                    Some(started) => at.saturating_duration_since(started).as_secs_f64(),
                    None => self.last_sample_time,
                };
                self.ingest_line(time_s, &raw, &event, true);
            }
            SerialEvent::Cadm(event) => {
                if self.cadm_events.len() >= MAX_CADM_EVENTS {
                    self.cadm_events.pop_front();
                }
                self.cadm_events.push_back(event);
            }
            SerialEvent::Error(message) => {
                self.is_scanning = false;
                if self.connected.is_none() && self.replay.is_none() {
                    self.status_message = "Serial port operation failed.".to_owned();
                }
                self.last_error = Some(message);
            }
        }
    }

    fn reset_data(&mut self) {
        self.raw_samples.clear();
        self.temperatures.clear();
        self.position.clear();
        self.orientation.clear();
        self.velocity.clear();
        self.angular_velocity.clear();
        self.rate_times.clear();
        self.raw_log.clear();
        self.calibration.reset();
        self.total_lines = 0;
        self.sample_lines = 0;
        self.malformed_lines = 0;
        self.other_lines = 0;
        self.last_sample_time = 0.0;
        self.led_messages.clear();
        self.latest_led_live = None;
        self.cadm_events.clear();
    }

    fn ingest_line(&mut self, time_s: f64, raw: &str, event: &LogEvent, live: bool) {
        self.last_sample_time = self.last_sample_time.max(time_s);
        self.total_lines += 1;
        match event {
            LogEvent::Malformed { .. } => self.malformed_lines += 1,
            LogEvent::Other => self.other_lines += 1,
            _ => {}
        }
        self.calibration.update(event);
        if live && let LogEvent::DebugStream(enabled) = event {
            self.debug_stream_ack = Some(*enabled);
            self.debug_stream_requested = *enabled;
            if !*enabled {
                // Firmware stops the LED watch when the debug stream ends.
                self.latest_led_live = None;
            }
        }
        if live && let LogEvent::Led(msg) = event {
            match msg {
                LedMessage::Live(colors) => {
                    self.latest_led_live = Some((*colors, Instant::now()));
                }
                _ => {
                    if self.led_messages.len() >= 256 {
                        self.led_messages.pop_front();
                    }
                    self.led_messages.push_back(msg.clone());
                }
            }
        }

        if let Some(recording) = &self.recording
            && !recording.stopping
        {
            recording.recorder.try_record(LogRecord {
                time_s,
                event: event.clone(),
                raw: raw.to_owned(),
            });
        }

        if event.is_sample() {
            if live {
                self.rate_times.push_back(Instant::now());
            }
            match event {
                LogEvent::RawSensors(values) => {
                    self.sample_lines += 1;
                    push_sample(&mut self.raw_samples, time_s, *values);
                }
                LogEvent::Temperatures(values) => {
                    self.sample_lines += 1;
                    push_sample(&mut self.temperatures, time_s, *values);
                }
                LogEvent::EstimatedState(values) => {
                    self.sample_lines += 1;
                    push_sample(
                        &mut self.position,
                        time_s,
                        [values[0], values[1], values[2]],
                    );
                    push_sample(
                        &mut self.orientation,
                        time_s,
                        [values[3], values[4], values[5]],
                    );
                    push_sample(
                        &mut self.velocity,
                        time_s,
                        [values[6], values[7], values[8]],
                    );
                    push_sample(
                        &mut self.angular_velocity,
                        time_s,
                        [values[9], values[10], values[11]],
                    );
                }
                LogEvent::Position(values) => {
                    self.sample_lines += 1;
                    push_sample(&mut self.position, time_s, *values);
                }
                LogEvent::Orientation(values) => {
                    self.sample_lines += 1;
                    push_sample(&mut self.orientation, time_s, *values);
                }
                LogEvent::Velocity(values) => {
                    self.sample_lines += 1;
                    push_sample(&mut self.velocity, time_s, *values);
                }
                LogEvent::AngularVelocity(values) => {
                    self.sample_lines += 1;
                    push_sample(&mut self.angular_velocity, time_s, *values);
                }
                _ => {}
            }
        }

        if self.raw_log.len() >= MAX_LOG_LINES {
            self.raw_log.pop_front();
        }
        self.raw_log.push_back(LogEntry {
            time_s,
            raw: raw.to_owned(),
            event: event.clone(),
        });
    }

    fn trim_window(&mut self, now: f64) {
        let cutoff = now - self.window_secs;
        trim_queue(&mut self.raw_samples, cutoff);
        trim_queue(&mut self.temperatures, cutoff);
        trim_queue(&mut self.position, cutoff);
        trim_queue(&mut self.orientation, cutoff);
        trim_queue(&mut self.velocity, cutoff);
        trim_queue(&mut self.angular_velocity, cutoff);
    }

    fn tick_replay(&mut self, now: Instant) {
        let Some(replay) = self.replay.as_mut() else {
            return;
        };
        if !replay.playing {
            return;
        }

        let position = replay.position(now);
        let mut due: Vec<(f64, LogRecord)> = Vec::new();
        while let Some(&t) = replay.timeline.get(replay.next_index) {
            if t > position {
                break;
            }
            if let Some(record) = replay.records.get(replay.next_index) {
                due.push((t, record.clone()));
            }
            replay.next_index += 1;
        }

        let finished = replay.next_index >= replay.records.len();
        let last_time = replay.last_time();
        let total = replay.records.len();
        if finished {
            replay.playing = false;
            replay.offset = last_time;
        }

        for (time_s, record) in due {
            self.ingest_line(time_s, &record.raw, &record.event, false);
        }

        if finished {
            self.last_sample_time = last_time;
            self.status_message = format!("Replay finished: {total} line(s).");
        }
    }

    fn start_recording(&mut self) {
        let path_text = self.record_path.trim();
        if path_text.is_empty() {
            self.recording_message = "Enter a CSV file path first.".to_owned();
            return;
        }
        let path = PathBuf::from(path_text);
        match Recorder::start(&path) {
            Ok(recorder) => {
                let display = recorder.path().display().to_string();
                self.recording_message = format!("Recording to {display}...");
                self.last_error = None;
                self.recording = Some(RecordingState {
                    recorder,
                    stopping: false,
                });
            }
            Err(err) => {
                self.recording_message = format!("Could not start recording: {err:#}");
                self.last_error = Some(format!("Could not start recording: {err:#}"));
            }
        }
    }

    /// Requests the background writer to stop without waiting for disk I/O.
    /// The summary is collected later from [`SerialPanel::tick`].
    fn stop_recording(&mut self) {
        let Some(recording) = self.recording.as_mut() else {
            return;
        };
        if recording.stopping {
            return;
        }
        recording.stopping = true;
        recording.recorder.request_stop();
        let written = recording.recorder.written();
        self.recording_message = format!("Stopping recording (flushing {written} row(s))...");
    }

    fn poll_recording(&mut self) {
        let summary = {
            let Some(recording) = self.recording.as_mut() else {
                return;
            };
            if !recording.stopping {
                return;
            }
            let Some(summary) = recording.recorder.poll_summary() else {
                return;
            };
            summary
        };
        self.recording = None;
        let path_text = summary.path.display().to_string();
        self.replay_path = path_text.clone();
        let mut message = format!(
            "Recorded {} row(s) to {}{}",
            summary.written,
            path_text,
            if summary.dropped > 0 {
                format!(
                    " ({} row(s) dropped because the disk writer fell behind)",
                    summary.dropped
                )
            } else {
                String::new()
            }
        );
        if let Some(error) = &summary.error {
            message.push_str(&format!(" | {error}"));
            self.last_error = Some(error.clone());
        }
        self.recording_message = message;
        self.record_path = default_record_path();
        if let Some(path) = self.pending_replay.take() {
            self.start_replay_loading(path);
        }
    }

    fn start_replay(&mut self) {
        let path_text = self.replay_path.trim().to_owned();
        if path_text.is_empty() {
            self.last_error = Some("Enter a CSV path or record a session first.".to_owned());
            return;
        }
        if self.replay.is_some() || self.replay_loading.is_some() {
            return;
        }
        if self.recording.is_some() {
            // Wait for the writer to flush before reading the recorded file.
            self.pending_replay = Some(path_text);
            self.stop_recording();
            return;
        }
        self.start_replay_loading(path_text);
    }

    /// Loads and parses a replay CSV on a background thread with core limits.
    fn start_replay_loading(&mut self, path_text: String) {
        let path = PathBuf::from(&path_text);
        let thread_path = path.clone();
        let (tx, rx) = mpsc::channel();
        let result = thread::Builder::new()
            .name("cad-mouse-replay-load".to_owned())
            .spawn(move || {
                let result = read_records_csv_with_limits(&thread_path, DEFAULT_CSV_READ_LIMITS)
                    .map_err(|err| err.to_string());
                let _ = tx.send(result);
            });
        match result {
            Ok(_) => {
                self.replay_loading = Some(ReplayLoad { path, rx });
                self.status_message = format!("Loading {path_text}...");
                self.last_error = None;
            }
            Err(err) => {
                self.last_error = Some(format!(
                    "Replay load failed for {path_text}: could not start loader: {err}"
                ));
            }
        }
    }

    /// Polls the background replay loader; never blocks the UI thread.
    fn poll_replay_load(&mut self, now: Instant) {
        let Some(load) = self.replay_loading.as_ref() else {
            return;
        };
        let outcome = match load.rx.try_recv() {
            Ok(outcome) => outcome,
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => {
                Err("loader thread stopped without a result".to_owned())
            }
        };
        let path = load.path.clone();
        self.replay_loading = None;
        let path_text = path.display().to_string();
        match outcome {
            Ok(records) => {
                if records.is_empty() {
                    self.status_message = "Replay load failed.".to_owned();
                    self.last_error = Some(format!("CSV file {path_text} has no records."));
                    return;
                }
                if self.connected.is_some() {
                    self.worker.close();
                    self.connected = None;
                    self.session_started = None;
                }
                self.debug_stream_requested = false;
                self.debug_stream_ack = None;
                self.reset_data();
                let timeline = replay_timeline(&records);
                let total = records.len();
                self.replay = Some(ReplayState {
                    records,
                    timeline,
                    next_index: 0,
                    started: now,
                    offset: 0.0,
                    playing: true,
                    path,
                });
                self.status_message = format!("Replaying {path_text} ({total} line(s))...");
                self.last_error = None;
            }
            Err(err) => {
                self.status_message = "Replay load failed.".to_owned();
                self.last_error = Some(format!("Replay load failed for {path_text}: {err}"));
            }
        }
    }

    fn stop_replay(&mut self) {
        if self.replay.take().is_some() {
            self.status_message =
                "Replay stopped. Graphs keep the last replayed window.".to_owned();
        }
    }

    pub fn ui(&mut self, ui: &mut egui::Ui, now: Instant) {
        egui::ScrollArea::vertical()
            .id_salt("serial_page_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.heading("Serial diagnostics & graphs");
                if self.simulated {
                    ui.colored_label(
                        COLOR_WARN,
                        RichText::new(
                            "SIMULATION MODE (serial): synthetic firmware-format log lines are shown; no serial port is opened.",
                        )
                        .strong(),
                    );
                }
                ui.label("Read-only USB serial diagnostics for the CAD Mouse MK2 firmware debug log.");
                ui.add_space(4.0);

                self.render_connection_bar(ui);
                ui.add_space(4.0);
                self.render_status(ui, now);
                ui.separator();
                self.render_controls(ui, now);
                ui.separator();
                self.render_calibration(ui);
                self.render_graphs(ui);
                ui.separator();
                self.render_statistics(ui);
                ui.separator();
                self.render_raw_log(ui);
            });
    }

    fn render_connection_bar(&mut self, ui: &mut egui::Ui) {
        let mut refresh_clicked = false;
        let mut connect_clicked = false;
        let mut disconnect_clicked = false;

        ui.horizontal(|ui| {
            ui.label("Port:");
            let selected_text = self
                .ports
                .get(self.selected_port)
                .map(SerialPortSummary::display_name)
                .unwrap_or_else(|| "No serial ports found".to_owned());

            egui::ComboBox::from_id_salt("serial_port_selector")
                .width(430.0)
                .selected_text(selected_text)
                .show_ui(ui, |ui| {
                    if self.ports.is_empty() {
                        ui.label("No ports found");
                    } else {
                        for index in 0..self.ports.len() {
                            let label = self.ports[index].display_name();
                            ui.selectable_value(&mut self.selected_port, index, label);
                        }
                    }
                });

            if ui
                .add_enabled(!self.is_scanning, egui::Button::new("Refresh"))
                .clicked()
            {
                refresh_clicked = true;
            }

            if self.connected.is_some() {
                if ui.button("Disconnect").clicked() {
                    disconnect_clicked = true;
                }
            } else if ui
                .add_enabled(
                    self.ports.get(self.selected_port).is_some() && self.replay.is_none(),
                    egui::Button::new("Connect"),
                )
                .clicked()
            {
                connect_clicked = true;
            }

            ui.monospace(format!("{DEFAULT_BAUD} baud, 8N1"));
        });

        if refresh_clicked {
            self.refresh();
        }
        if disconnect_clicked {
            self.worker.close();
        }
        if connect_clicked && let Some(port) = self.ports.get(self.selected_port).cloned() {
            self.last_error = None;
            self.status_message =
                format!("Opening {} at {DEFAULT_BAUD} baud...", port.display_name());
            self.worker.open(&port.name, DEFAULT_BAUD);
        }
    }

    fn render_status(&self, ui: &mut egui::Ui, now: Instant) {
        ui.horizontal_wrapped(|ui| {
            let (color, label) = if self.replay.is_some() {
                (COLOR_OK, "Replay")
            } else if self.connected.is_some() {
                (COLOR_OK, "Connected")
            } else if self.is_scanning {
                (COLOR_WARN, "Scanning")
            } else {
                (Color32::GRAY, "Not connected")
            };
            ui.colored_label(color, RichText::new(label).strong());
            ui.label(&self.status_message);
        });

        if let Some(port) = &self.connected {
            ui.monospace(format!("Port: {}", port.display_name()));
        }
        if let Some(error) = &self.last_error {
            ui.colored_label(COLOR_ERROR, RichText::new(format!("Error: {error}")));
        }

        if self.connected.is_some() || self.replay.is_some() {
            let rate = self.rate_times.len() as f32 / RATE_WINDOW.as_secs_f32();
            ui.horizontal_wrapped(|ui| {
                ui.monospace(format!("Lines: {}", self.total_lines));
                ui.separator();
                ui.monospace(format!("Samples: {}", self.sample_lines));
                ui.separator();
                ui.monospace(format!("Malformed: {}", self.malformed_lines));
                ui.separator();
                ui.monospace(format!("Other: {}", self.other_lines));
                if self.replay.is_none() {
                    ui.separator();
                    ui.monospace(format!("Rate: {rate:5.1} lines/s"));
                }
            });
        }

        if self.connected.is_some()
            && self.replay.is_none()
            && self.malformed_lines > 0
            && self.sample_lines == 0
        {
            ui.colored_label(
                COLOR_WARN,
                format!(
                    "{} malformed line(s) and no valid samples yet; check baud rate (115200) and firmware log format.",
                    self.malformed_lines
                ),
            );
        }

        if self.connected.is_some()
            && self.replay.is_none()
            && self.sample_lines == 0
            && self.live_elapsed(now) > f64::from(DEBUG_HINT_DELAY)
        {
            ui.colored_label(
                COLOR_WARN,
                RichText::new(
                    "No CAD Mouse sample lines parsed yet. Make sure this is the mouse's USB serial port and that it runs a firmware build with the runtime debug stream (DBG ON/OFF). If your board still has the old firmware, flash a development build with the new debug stream support.",
                )
                .strong(),
            );
        }
    }

    fn render_controls(&mut self, ui: &mut egui::Ui, now: Instant) {
        let live_connected = self.connected.is_some() && self.replay.is_none();
        let mut toggle_debug_stream = false;
        ui.horizontal_wrapped(|ui| {
            let label = if self.debug_stream_requested {
                "Stop debug stream"
            } else {
                "Start debug stream"
            };
            if ui
                .add_enabled(live_connected, egui::Button::new(label))
                .clicked()
            {
                toggle_debug_stream = true;
            }
            let (color, text) = match (self.debug_stream_requested, self.debug_stream_ack) {
                (true, Some(true)) => (COLOR_OK, "Debug stream: ON (firmware acknowledged)"),
                (true, Some(false)) => (
                    COLOR_WARN,
                    "Debug stream: requested ON, firmware reports OFF",
                ),
                (true, None) if live_connected => (
                    COLOR_WARN,
                    "Debug stream: waiting for firmware acknowledgement...",
                ),
                (true, None) => (
                    COLOR_WARN,
                    "Debug stream: pending (not connected or replaying a recording)",
                ),
                (false, Some(false)) => {
                    (Color32::GRAY, "Debug stream: OFF (firmware acknowledged)")
                }
                (false, _) => (Color32::GRAY, "Debug stream: OFF"),
            };
            ui.colored_label(color, RichText::new(text).strong());
            ui.label("Firmware streams raw sensors, temperatures and estimated state at ~20 Hz.");
        });
        if toggle_debug_stream {
            let enable = !self.debug_stream_requested;
            self.debug_stream_requested = enable;
            self.debug_stream_ack = None;
            self.worker.set_debug_stream(enable);
            self.status_message = if enable {
                "Requested firmware debug stream ON.".to_owned()
            } else {
                "Requested firmware debug stream OFF.".to_owned()
            };
        }

        ui.horizontal_wrapped(|ui| {
            ui.label("Plot window:");
            for option in WINDOW_CHOICES {
                ui.selectable_value(&mut self.window_secs, option, format!("{option:.0} s"));
            }
            ui.label(
                "Samples older than the selected window are dropped from plots and statistics.",
            );
        });

        // CSV recording row.
        let mut start_recording = false;
        let mut stop_recording = false;
        ui.horizontal(|ui| {
            ui.label("Record CSV:");
            ui.add_enabled(
                self.recording.is_none(),
                egui::TextEdit::singleline(&mut self.record_path)
                    .desired_width(360.0)
                    .hint_text("recordings/session_....csv"),
            );
            match &self.recording {
                None => {
                    if ui.button("Record").clicked() {
                        start_recording = true;
                    }
                }
                Some(recording) if recording.stopping => {
                    ui.label("Stopping...");
                }
                Some(_) => {
                    if ui.button("Stop recording").clicked() {
                        stop_recording = true;
                    }
                }
            }
            if let Some(recording) = &self.recording {
                ui.monospace(format!(
                    "{}{} row(s) written, {} dropped -> {}",
                    if recording.stopping { "stopping; " } else { "" },
                    recording.recorder.written(),
                    recording.recorder.dropped(),
                    recording.recorder.path().display()
                ));
            }
        });
        if start_recording {
            self.start_recording();
        }
        if stop_recording {
            self.stop_recording();
        }
        if !self.recording_message.is_empty() {
            ui.label(&self.recording_message);
        }

        // CSV replay row.
        let mut start_replay = false;
        let mut stop_replay = false;
        let replay_busy = self.replay.is_some() || self.replay_loading.is_some();
        ui.horizontal(|ui| {
            ui.label("Replay CSV:");
            ui.add_enabled(
                !replay_busy,
                egui::TextEdit::singleline(&mut self.replay_path)
                    .desired_width(360.0)
                    .hint_text("recordings/session_....csv"),
            );
            let load_label = if self.replay_loading.is_some() {
                "Loading..."
            } else {
                "Load & Replay"
            };
            if ui
                .add_enabled(!replay_busy, egui::Button::new(load_label))
                .clicked()
            {
                start_replay = true;
            }
            if self.replay.is_some() && ui.button("Stop replay").clicked() {
                stop_replay = true;
            }
        });
        if start_replay {
            self.start_replay();
        }
        if stop_replay {
            self.stop_replay();
        }

        if let Some(replay) = &mut self.replay {
            let position = replay.position(now);
            let total = replay.last_time().max(0.001);
            let playing = replay.playing;
            let done = replay.next_index;
            let count = replay.records.len();
            let path = replay.path.display().to_string();
            let mut toggle = false;
            ui.horizontal(|ui| {
                ui.monospace(format!("{position:6.2} / {total:6.2} s"));
                ui.add(
                    egui::ProgressBar::new((position / total).clamp(0.0, 1.0) as f32)
                        .desired_width(220.0),
                );
                if ui
                    .button(if playing { "Pause" } else { "Resume" })
                    .clicked()
                {
                    toggle = true;
                }
                ui.monospace(format!("{done}/{count} lines"));
                ui.monospace(path);
            });
            if toggle {
                replay.toggle(now);
            }
        }
    }

    fn render_calibration(&self, ui: &mut egui::Ui) {
        if !self.calibration.has_data() {
            return;
        }
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Calibration:").strong());
            let calibration = &self.calibration;
            if let Some(samples) = calibration.samples {
                ui.monospace(format!("samples={samples}"));
            }
            if let Some(value) = calibration.max_stddev {
                ui.monospace(format!("max stddev={value:.4} mT"));
            }
            if let Some(value) = calibration.initial_rms {
                ui.monospace(format!("initial RMS={value:.4} mT"));
            }
            if let Some(value) = calibration.final_rms {
                ui.monospace(format!("final RMS={value:.4} mT"));
            }
        });
        if let Some(failure) = &self.calibration.failure {
            ui.colored_label(COLOR_ERROR, failure);
        }
        ui.add_space(2.0);
    }

    fn render_graphs(&self, ui: &mut egui::Ui) {
        let empty = self.raw_samples.is_empty()
            && self.temperatures.is_empty()
            && self.position.is_empty()
            && self.orientation.is_empty()
            && self.velocity.is_empty()
            && self.angular_velocity.is_empty();
        if empty {
            ui.label(
                "No samples in the selected window yet. Connect a firmware build with the runtime debug stream or use --simulate.",
            );
        }

        ui.columns(2, |cols| {
            plot_series::<3>(
                &mut cols[0],
                "plot_position",
                "Position",
                "mm",
                165.0,
                &self.position,
                &POS_NAMES,
            );
            plot_series::<3>(
                &mut cols[1],
                "plot_orientation",
                "Orientation",
                "deg",
                165.0,
                &self.orientation,
                &ORI_NAMES,
            );
        });
        ui.columns(2, |cols| {
            plot_series::<3>(
                &mut cols[0],
                "plot_velocity",
                "Velocity",
                "mm/s",
                165.0,
                &self.velocity,
                &VEL_NAMES,
            );
            plot_series::<3>(
                &mut cols[1],
                "plot_angular_velocity",
                "Angular velocity",
                "deg/s",
                165.0,
                &self.angular_velocity,
                &ANG_NAMES,
            );
        });
        plot_series::<9>(
            ui,
            "plot_raw_sensors",
            "Raw sensor data",
            "value",
            190.0,
            &self.raw_samples,
            &RAW_NAMES,
        );
        plot_series::<3>(
            ui,
            "plot_temperatures",
            "Sensor temperatures",
            "deg C",
            165.0,
            &self.temperatures,
            &TEMP_NAMES,
        );
    }

    fn render_statistics(&self, ui: &mut egui::Ui) {
        egui::CollapsingHeader::new(format!(
            "Window statistics (last {:.0} s)",
            self.window_secs
        ))
        .default_open(true)
        .id_salt("serial_window_stats")
        .show(ui, |ui| {
            ui.columns(2, |cols| {
                cols[0].label(RichText::new("Raw sensors").strong());
                render_stat_series::<9>(&mut cols[0], "stats_raw", &RAW_NAMES, &self.raw_samples);
                cols[0].add_space(4.0);
                cols[0].label(RichText::new("Temperatures (deg C)").strong());
                render_stat_series::<3>(
                    &mut cols[0],
                    "stats_temperatures",
                    &TEMP_NAMES,
                    &self.temperatures,
                );
                cols[1].label(RichText::new("Position").strong());
                render_stat_series::<3>(&mut cols[1], "stats_position", &POS_NAMES, &self.position);
                cols[1].add_space(4.0);
                cols[1].label(RichText::new("Orientation").strong());
                render_stat_series::<3>(
                    &mut cols[1],
                    "stats_orientation",
                    &ORI_NAMES,
                    &self.orientation,
                );
            });
            ui.columns(2, |cols| {
                cols[0].label(RichText::new("Velocity").strong());
                render_stat_series::<3>(&mut cols[0], "stats_velocity", &VEL_NAMES, &self.velocity);
                cols[1].label(RichText::new("Angular velocity").strong());
                render_stat_series::<3>(
                    &mut cols[1],
                    "stats_angular_velocity",
                    &ANG_NAMES,
                    &self.angular_velocity,
                );
            });
        });
    }

    fn render_raw_log(&self, ui: &mut egui::Ui) {
        egui::CollapsingHeader::new(format!("Raw serial log ({} line(s))", self.raw_log.len()))
            .default_open(false)
            .id_salt("serial_raw_log")
            .show(ui, |ui| {
                egui::ScrollArea::both()
                    .id_salt("serial_raw_scroll")
                    .max_height(180.0)
                    .stick_to_bottom(true)
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        if self.raw_log.is_empty() {
                            ui.label("No serial lines yet.");
                            return;
                        }
                        for entry in &self.raw_log {
                            let line = format!(
                                "{:8.2} s  {:<22} {}",
                                entry.time_s,
                                entry.event.kind_name(),
                                entry.raw
                            );
                            if matches!(entry.event, LogEvent::Malformed { .. }) {
                                ui.colored_label(
                                    COLOR_ERROR,
                                    egui::RichText::new(line).monospace(),
                                );
                            } else {
                                ui.monospace(line);
                            }
                        }
                    });
            });
    }
}

fn default_record_path() -> String {
    let millis = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|duration| duration.as_millis())
        .unwrap_or(0);
    format!("recordings/session_{millis}.csv")
}

fn push_sample<const N: usize>(queue: &mut VecDeque<TimedSample<N>>, t: f64, values: [f32; N]) {
    queue.push_back(TimedSample { t, values });
    while queue.len() > MAX_POINTS_PER_SERIES {
        queue.pop_front();
    }
}

fn trim_queue<const N: usize>(queue: &mut VecDeque<TimedSample<N>>, cutoff: f64) {
    while queue.front().is_some_and(|sample| sample.t < cutoff) {
        queue.pop_front();
    }
}

fn plot_series<const N: usize>(
    ui: &mut egui::Ui,
    id: &'static str,
    title: &str,
    y_label: &str,
    height: f32,
    samples: &VecDeque<TimedSample<N>>,
    names: &[&str],
) {
    ui.label(RichText::new(title).strong());
    Plot::new(id)
        .height(height)
        .legend(Legend::default().position(Corner::LeftTop))
        .allow_drag(false)
        .allow_zoom(false)
        .allow_scroll(false)
        .x_axis_label("t, s")
        .y_axis_label(y_label)
        .show(ui, |plot_ui| {
            for (channel, name) in names.iter().enumerate() {
                let mut points: Vec<[f64; 2]> = Vec::with_capacity(samples.len());
                for sample in samples {
                    let Some(&value) = sample.values.get(channel) else {
                        continue;
                    };
                    points.push([sample.t, f64::from(value)]);
                }
                if points.is_empty() {
                    continue;
                }
                let color = CHANNEL_COLORS[channel % CHANNEL_COLORS.len()];
                plot_ui.line(
                    Line::new(*name, PlotPoints::new(points))
                        .color(color)
                        .width(1.5),
                );
            }
        });
}

fn render_stat_series<const N: usize>(
    ui: &mut egui::Ui,
    grid_id: &'static str,
    names: &[&str],
    samples: &VecDeque<TimedSample<N>>,
) {
    egui::Grid::new(grid_id)
        .num_columns(5)
        .striped(true)
        .show(ui, |ui| {
            ui.strong("Ch");
            ui.strong("Mean");
            ui.strong("Std dev");
            ui.strong("P2P");
            ui.strong("Drift");
            ui.end_row();

            for (channel, name) in names.iter().enumerate() {
                let values: Vec<f64> = samples
                    .iter()
                    .filter_map(|sample| sample.values.get(channel).map(|value| f64::from(*value)))
                    .collect();
                ui.monospace(*name);
                if let Some(stats) = WindowStats::from_samples(&values) {
                    ui.monospace(format!("{:>9.3}", stats.mean));
                    ui.monospace(format!("{:>9.3}", stats.std_dev));
                    ui.monospace(format!("{:>9.3}", stats.peak_to_peak));
                    ui.monospace(format!("{:>+9.3}", stats.drift));
                } else {
                    for _ in 0..4 {
                        ui.monospace("        -");
                    }
                }
                ui.end_row();
            }
        });
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_mouse_core::csv_log::write_records_csv;
    use cad_mouse_core::log::parse_log_line;

    fn temp_dir(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "cad_mouse_studio_serial_{name}_{}_{}",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map(|d| d.as_nanos())
                .unwrap_or(0)
        ));
        std::fs::create_dir_all(&dir).expect("create temp dir");
        dir
    }

    fn pump_until(
        panel: &mut SerialPanel,
        deadline: Instant,
        mut done: impl FnMut(&SerialPanel) -> bool,
    ) {
        while !done(panel) {
            assert!(
                Instant::now() < deadline,
                "timed out waiting for async state"
            );
            panel.tick(Instant::now());
            thread::sleep(Duration::from_millis(5));
        }
    }

    #[test]
    fn recording_stop_returns_immediately_and_tick_collects_summary() {
        let dir = temp_dir("recording_async");
        let path = dir.join("session.csv");
        let ctx = egui::Context::default();
        let mut panel = SerialPanel::new(&ctx, true);
        panel.record_path = path.display().to_string();
        panel.start_recording();
        assert!(panel.recording.is_some());

        let raw = "Debug stream: ON";
        panel.ingest_line(0.0, raw, &parse_log_line(raw), true);

        let started = Instant::now();
        panel.stop_recording();
        assert!(
            started.elapsed() < Duration::from_millis(100),
            "stop_recording blocked for {:?}",
            started.elapsed()
        );
        assert!(
            panel
                .recording
                .as_ref()
                .is_some_and(|recording| recording.stopping),
            "summary must be collected asynchronously on tick"
        );
        assert!(panel.recording_message.contains("Stopping recording"));
        assert!(panel.wants_repaint());

        let deadline = Instant::now() + Duration::from_secs(5);
        pump_until(&mut panel, deadline, |panel| panel.recording.is_none());
        assert!(
            panel.recording_message.starts_with("Recorded 1 row(s)"),
            "{}",
            panel.recording_message
        );
        assert_eq!(panel.replay_path, path.display().to_string());
        let loaded = cad_mouse_core::csv_log::read_records_csv(&path).expect("read CSV");
        assert_eq!(loaded.len(), 1);
        assert_eq!(loaded[0].raw, raw);
        assert!(panel.last_error.is_none(), "{:?}", panel.last_error);

        drop(panel);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn replay_load_runs_in_background_and_tick_starts_replay() {
        let dir = temp_dir("replay_async");
        let path = dir.join("session.csv");
        let records = vec![
            LogRecord::from_raw(0.0, "Debug stream: ON"),
            LogRecord::from_raw(1.0, "Debug stream: OFF"),
        ];
        write_records_csv(&path, &records).expect("write CSV");

        let ctx = egui::Context::default();
        let mut panel = SerialPanel::new(&ctx, true);
        panel.replay_path = path.display().to_string();
        panel.start_replay();
        assert!(
            panel.replay_loading.is_some(),
            "CSV load must be scheduled in the background"
        );
        assert!(panel.replay.is_none());
        assert!(panel.wants_repaint());
        assert!(panel.replay_path.ends_with("session.csv"));

        let deadline = Instant::now() + Duration::from_secs(5);
        pump_until(&mut panel, deadline, |panel| panel.replay.is_some());
        assert!(panel.replay_loading.is_none());
        assert!(panel.last_error.is_none(), "{:?}", panel.last_error);
        let replay = panel.replay.as_ref().expect("replay active");
        assert_eq!(replay.records, records);
        assert_eq!(replay.path, path);

        drop(panel);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn replay_shortens_large_timestamp_gaps_and_finishes_quickly() {
        let dir = temp_dir("replay_gap");
        let path = dir.join("gap.csv");
        let records = vec![
            LogRecord::from_raw(10.0, "Debug stream: ON"),
            LogRecord::from_raw(10.5, "Debug stream: OFF"),
            LogRecord::from_raw(5_000.0, "Debug stream: ON"),
        ];
        let timeline = replay_timeline(&records);
        assert_eq!(timeline, vec![0.0, 0.5, 2.5]);
        write_records_csv(&path, &records).expect("write CSV");

        let ctx = egui::Context::default();
        let mut panel = SerialPanel::new(&ctx, true);
        panel.replay_path = path.display().to_string();
        panel.start_replay();
        let deadline = Instant::now() + Duration::from_secs(5);
        pump_until(&mut panel, deadline, |panel| panel.replay.is_some());
        {
            let replay = panel.replay.as_mut().expect("replay active");
            assert_eq!(replay.last_time(), 2.5);
            // Simulate the replay having been running for 10 seconds; the
            // 5000 s CSV gap must not keep the last record pending.
            replay.started = Instant::now() - Duration::from_secs(10);
        }
        panel.tick(Instant::now());
        let replay = panel.replay.as_ref().expect("replay active");
        assert!(!replay.playing);
        assert_eq!(replay.next_index, 3);
        assert_eq!(replay.last_time(), 2.5);
        assert_eq!(panel.total_lines, 3);
        assert_eq!(panel.last_sample_time, 2.5);

        drop(panel);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn replay_load_failure_is_reported_asynchronously() {
        let dir = temp_dir("replay_missing");
        let missing = dir.join("missing.csv");
        let ctx = egui::Context::default();
        let mut panel = SerialPanel::new(&ctx, true);
        panel.replay_path = missing.display().to_string();
        panel.start_replay();
        assert!(panel.replay_loading.is_some());

        let deadline = Instant::now() + Duration::from_secs(5);
        pump_until(&mut panel, deadline, |panel| {
            panel.replay_loading.is_none() && panel.last_error.is_some()
        });
        assert!(panel.replay.is_none());
        let error = panel.last_error.as_deref().expect("error");
        assert!(error.contains("Replay load failed for"), "{error}");

        drop(panel);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
