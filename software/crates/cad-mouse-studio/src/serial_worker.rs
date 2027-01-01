use std::collections::VecDeque;
use std::io::{ErrorKind, Write};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender, SyncSender, TryRecvError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use cad_mouse_core::led::{
    ActionAnim, LedAction, LedConfig, LedMessage, LedMode, NUM_LEDS, PROTOCOL_VERSION,
    PreviewInputs, Rgb, parse_bool_token, parse_hex_token, parse_led_line, parse_uint_token,
    sample_ring_colors, tokenize_single_spaces,
};
use cad_mouse_core::log::{LineSplitter, LogEvent, parse_log_line};
use cad_mouse_core::proto::{
    Command, MessageKind, ProtocolError, decode_line, encode_error, encode_ok, error_codes,
};
use cad_mouse_core::proto_calibration::crc32;
use cad_mouse_core::proto_cfg::CfgBlock;
use cad_mouse_core::proto_client::{
    ClientError, DeviceError, LineOutcome, OutgoingRequest, PendingRequest, ProtocolClient, Reply,
};
use eframe::egui;
use serialport::{SerialPort, SerialPortInfo, SerialPortType};

/// Baud rate used by the current firmware's USB serial debug log.
pub const DEFAULT_BAUD: u32 = 115_200;
const EVENT_QUEUE_CAPACITY: usize = 8192;
const SIMULATED_PORT_NAME: &str = "SIMULATED";
const SIMULATED_READ_PERIOD_MS: u64 = 50;
const SIMULATED_STATE_DIVIDER: u64 = 2;

/// Firmware runtime debug stream commands (newline-terminated ASCII lines).
pub const CMD_DEBUG_ON: &str = "DBG ON\n";
pub const CMD_DEBUG_OFF: &str = "DBG OFF\n";

/// How often the host refreshes the firmware's debug stream keepalive by
/// re-sending `DBG ON`. Re-sending is idempotent on the firmware (it only
/// acknowledges state changes), and it also covers the case where the board is
/// still booting when the port is opened and misses the first command.
pub const DEBUG_KEEPALIVE_PERIOD: Duration = Duration::from_millis(500);
/// Short delay so the final DBG OFF command leaves the USB CDC buffer before closing.
const DEBUG_CLOSE_GRACE: Duration = Duration::from_millis(30);

/// Summary of a serial port candidate shown in the UI.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SerialPortSummary {
    pub name: String,
    pub label: String,
    pub simulated: bool,
}

impl SerialPortSummary {
    fn from_info(info: &SerialPortInfo) -> Self {
        let label = match &info.port_type {
            SerialPortType::UsbPort(usb) => {
                let mut label = format!("{} - USB {:04X}:{:04X}", info.port_name, usb.vid, usb.pid);
                if let Some(product) = usb.product.as_deref().filter(|text| !text.is_empty()) {
                    label.push(' ');
                    label.push_str(product);
                } else if let Some(manufacturer) =
                    usb.manufacturer.as_deref().filter(|text| !text.is_empty())
                {
                    label.push(' ');
                    label.push_str(manufacturer);
                }
                if let Some(serial) = usb.serial_number.as_deref().filter(|text| !text.is_empty()) {
                    label.push_str(&format!(" (serial {serial})"));
                }
                label
            }
            SerialPortType::BluetoothPort => format!("{} - Bluetooth", info.port_name),
            SerialPortType::PciPort => format!("{} - PCI", info.port_name),
            SerialPortType::Unknown => {
                format!("{} - serial port (type unknown)", info.port_name)
            }
        };
        Self {
            name: info.port_name.clone(),
            label,
            simulated: false,
        }
    }

    fn simulated() -> Self {
        Self {
            name: SIMULATED_PORT_NAME.to_owned(),
            label: "SIMULATED - scripted firmware debug log".to_owned(),
            simulated: true,
        }
    }

    pub fn display_name(&self) -> String {
        self.label.clone()
    }
}

/// A `CADM v1` request handed to the serial worker.
///
/// Read-only commands use [`CadmRequest::Read`]. Mutating commands must use
/// [`CadmRequest::Confirmed`] and only after an explicit user confirmation in
/// the UI; the worker never upgrades a read request into a mutating one.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CadmRequest {
    /// Read-only command sent through `ProtocolClient::begin`.
    Read(Command),
    /// User-confirmed command sent through `ProtocolClient::begin_confirmed`.
    Confirmed(Command),
}

impl CadmRequest {
    pub fn command(&self) -> &Command {
        match self {
            Self::Read(command) | Self::Confirmed(command) => command,
        }
    }
}

/// Typed outcome of a `CADM v1` request/reply exchange on the serial worker.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CadmEvent {
    /// Matched `OK` reply for the pending request.
    Reply { reply: Reply, elapsed_ms: u32 },
    /// Matched `ERR` reply for the pending request.
    DeviceError { error: DeviceError, elapsed_ms: u32 },
    /// Device-originated error with sequence `0`; the request stays pending.
    FrameError(DeviceError),
    /// Line starting with `CADM ` that failed frame validation; pending request kept.
    InvalidFrame(String),
    /// Valid frame for a sequence number the client is not waiting for.
    UnexpectedReply {
        seq: u16,
        kind: MessageKind,
        code: Option<String>,
    },
    /// Reply matched the pending request but was malformed; pending slot cleared.
    ProtocolViolation(String),
    /// No valid reply arrived within the reply timeout; pending slot cleared.
    Timeout {
        request: PendingRequest,
        elapsed_ms: u32,
    },
    /// The request was not queued (confirmation gate, busy or not connected).
    Rejected { command: Command, reason: String },
    /// The framed request could not be written to the serial port.
    WriteFailed { command: Command, reason: String },
    /// A pending request was cancelled because the port closed or failed.
    Cancelled {
        request: PendingRequest,
        reason: String,
    },
}

/// Events sent from the serial worker thread to the UI thread.
pub enum SerialEvent {
    Ports(Vec<SerialPortSummary>),
    Opened(SerialPortSummary),
    Closed {
        reason: Option<String>,
    },
    Line {
        at: Instant,
        raw: String,
        event: LogEvent,
    },
    /// Typed `CADM v1` protocol event produced by the serial worker router.
    Cadm(CadmEvent),
    Error(String),
}

enum SerialCommand {
    Refresh,
    Open { name: String, baud: u32 },
    Close,
    SetDebugStream(bool),
    SendRaw(String),
    Cadm(CadmRequest),
    Shutdown,
}

/// Owns the background serial reader thread and its channels.
pub struct SerialWorker {
    command_tx: Sender<SerialCommand>,
    event_rx: Receiver<SerialEvent>,
    join_handle: Option<JoinHandle<()>>,
}

impl SerialWorker {
    /// Starts the real serial worker. It performs an initial port scan.
    pub fn spawn(repaint_ctx: egui::Context) -> Self {
        Self::spawn_with(move |command_rx, event_tx| {
            worker_main(command_rx, event_tx, repaint_ctx);
        })
    }

    /// Starts a worker that emits firmware-format log lines without opening
    /// a real port. Used by `--simulate` / `--simulate-serial`.
    pub fn spawn_simulated(repaint_ctx: egui::Context) -> Self {
        Self::spawn_with(move |command_rx, event_tx| {
            simulated_main(command_rx, event_tx, repaint_ctx);
        })
    }

    fn spawn_with(
        run: impl FnOnce(Receiver<SerialCommand>, SyncSender<SerialEvent>) + Send + 'static,
    ) -> Self {
        let (command_tx, command_rx) = mpsc::channel();
        let (event_tx, event_rx) = mpsc::sync_channel(EVENT_QUEUE_CAPACITY);

        let join_handle = thread::Builder::new()
            .name("cad-mouse-serial".to_owned())
            .spawn(move || run(command_rx, event_tx))
            .expect("failed to spawn serial worker thread");

        Self {
            command_tx,
            event_rx,
            join_handle: Some(join_handle),
        }
    }

    pub fn refresh(&self) {
        let _ = self.command_tx.send(SerialCommand::Refresh);
    }

    pub fn open(&self, name: &str, baud: u32) {
        let _ = self.command_tx.send(SerialCommand::Open {
            name: name.to_owned(),
            baud,
        });
    }

    pub fn close(&self) {
        let _ = self.command_tx.send(SerialCommand::Close);
    }

    /// Asks the firmware to start or stop streaming debug samples.
    pub fn set_debug_stream(&self, enabled: bool) {
        let _ = self.command_tx.send(SerialCommand::SetDebugStream(enabled));
    }

    /// Sends a raw newline-terminated ASCII command (e.g. `LED SET ...`) to the firmware.
    pub fn send_command(&self, command: impl Into<String>) {
        let _ = self.command_tx.send(SerialCommand::SendRaw(command.into()));
    }

    /// Queues one `CADM v1` request. The worker frames it, enforces the single
    /// in-flight rule and emits [`SerialEvent::Cadm`] outcomes.
    pub fn send_cadm(&self, request: CadmRequest) {
        let _ = self.command_tx.send(SerialCommand::Cadm(request));
    }

    pub fn try_recv(&self) -> Result<SerialEvent, TryRecvError> {
        self.event_rx.try_recv()
    }
}

impl Drop for SerialWorker {
    fn drop(&mut self) {
        let _ = self.command_tx.send(SerialCommand::Shutdown);
        if let Some(handle) = self.join_handle.take() {
            // The worker can be blocked sending a state event into a full
            // queue. Drain events while waiting so shutdown cannot deadlock.
            while !handle.is_finished() {
                while self.event_rx.try_recv().is_ok() {}
                thread::sleep(Duration::from_millis(1));
            }
            let _ = handle.join();
        }
    }
}

fn send_event(event_tx: &SyncSender<SerialEvent>, repaint_ctx: &egui::Context, event: SerialEvent) {
    let queued = if matches!(event, SerialEvent::Line { .. }) {
        event_tx.try_send(event).is_ok()
    } else {
        event_tx.send(event).is_ok()
    };
    if queued {
        repaint_ctx.request_repaint();
    }
}

/// Transport-side router around [`ProtocolClient`]: frames requests with
/// [`CadmRequest`], feeds only `CADM ` lines into the client and returns typed
/// events instead of panicking or blocking. One request may be pending.
struct CadmRouter {
    client: ProtocolClient,
    pending_started_ms: Option<u64>,
}

impl CadmRouter {
    fn new() -> Self {
        Self {
            client: ProtocolClient::new(),
            pending_started_ms: None,
        }
    }

    fn queue(&mut self, request: CadmRequest, now_ms: u64) -> Result<OutgoingRequest, CadmEvent> {
        let result = match &request {
            CadmRequest::Read(command) => self.client.begin(command, now_ms),
            CadmRequest::Confirmed(command) => self.client.begin_confirmed(command, now_ms),
        };
        match result {
            Ok(outgoing) => {
                self.pending_started_ms = Some(now_ms);
                Ok(outgoing)
            }
            Err(error) => Err(CadmEvent::Rejected {
                command: request.command().clone(),
                reason: client_error_text(&error),
            }),
        }
    }

    fn cancel(&mut self, reason: &str) -> Option<CadmEvent> {
        let request = self.client.cancel()?;
        self.pending_started_ms = None;
        Some(CadmEvent::Cancelled {
            request,
            reason: reason.to_owned(),
        })
    }

    fn poll_timeout(&mut self, now_ms: u64) -> Option<CadmEvent> {
        let request = self.client.poll_timeout(now_ms)?;
        let started = self.pending_started_ms.take().unwrap_or(now_ms);
        Some(CadmEvent::Timeout {
            request,
            elapsed_ms: elapsed_ms(started, now_ms),
        })
    }

    /// Feeds one incoming line. Returns `None` for non-`CADM ` lines.
    fn handle_line(&mut self, line: &str, now_ms: u64) -> Option<CadmEvent> {
        if !line.starts_with("CADM ") {
            return None;
        }
        let outcome = self.client.handle_line(line, now_ms);
        match outcome {
            LineOutcome::Ignored => None,
            LineOutcome::Reply(reply) => {
                let started = self.pending_started_ms.take().unwrap_or(now_ms);
                Some(CadmEvent::Reply {
                    reply,
                    elapsed_ms: elapsed_ms(started, now_ms),
                })
            }
            LineOutcome::DeviceError(error) => {
                let started = self.pending_started_ms.take().unwrap_or(now_ms);
                Some(CadmEvent::DeviceError {
                    error,
                    elapsed_ms: elapsed_ms(started, now_ms),
                })
            }
            LineOutcome::FrameError(error) => Some(CadmEvent::FrameError(error)),
            LineOutcome::InvalidFrame(error) => Some(CadmEvent::InvalidFrame(error.to_string())),
            LineOutcome::UnexpectedReply { seq, kind, code } => {
                Some(CadmEvent::UnexpectedReply { seq, kind, code })
            }
            LineOutcome::LateReply { request, .. } => {
                let started = self.pending_started_ms.take().unwrap_or(now_ms);
                Some(CadmEvent::Timeout {
                    request,
                    elapsed_ms: elapsed_ms(started, now_ms),
                })
            }
            LineOutcome::ProtocolViolation(message) => {
                self.pending_started_ms = None;
                Some(CadmEvent::ProtocolViolation(message))
            }
        }
    }
}

fn elapsed_ms(started_ms: u64, now_ms: u64) -> u32 {
    now_ms.saturating_sub(started_ms).min(u64::from(u32::MAX)) as u32
}

fn client_error_text(error: &ClientError) -> String {
    match error {
        ClientError::Busy(seq) => format!("another CADM request is pending (seq {seq})"),
        ClientError::ConfirmationRequired(name) => {
            format!("mutating command {name} requires explicit user confirmation")
        }
        ClientError::Protocol(error) => format!("protocol error: {error}"),
    }
}

fn monotonic_ms(epoch: Instant) -> u64 {
    epoch.elapsed().as_millis().min(u128::from(u64::MAX)) as u64
}

/// Single writer queue: every host-to-device line (debug keepalive, LED, CADM)
/// goes through here so the serial port has exactly one write path.
fn flush_writer_queue(
    port: &mut Box<dyn SerialPort>,
    queue: &mut VecDeque<String>,
) -> std::io::Result<()> {
    while let Some(line) = queue.pop_front() {
        if let Err(error) = write_command(port, &line) {
            queue.clear();
            return Err(error);
        }
    }
    Ok(())
}

fn worker_main(
    command_rx: Receiver<SerialCommand>,
    event_tx: SyncSender<SerialEvent>,
    repaint_ctx: egui::Context,
) {
    scan_ports(&event_tx, &repaint_ctx);

    let epoch = Instant::now();
    let mut port: Option<Box<dyn SerialPort>> = None;
    let mut port_name = String::new();
    let mut splitter = LineSplitter::new();
    let mut read_buffer = [0u8; 1024];
    let mut debug_stream_on = false;
    let mut last_keepalive = Instant::now();
    let mut router = CadmRouter::new();
    let mut tx_queue: VecDeque<String> = VecDeque::new();

    loop {
        let command = if port.is_some() {
            match command_rx.try_recv() {
                Ok(command) => Some(command),
                Err(TryRecvError::Empty) => None,
                Err(TryRecvError::Disconnected) => break,
            }
        } else {
            match command_rx.recv_timeout(Duration::from_millis(100)) {
                Ok(command) => Some(command),
                Err(RecvTimeoutError::Timeout) => None,
                Err(RecvTimeoutError::Disconnected) => break,
            }
        };

        if let Some(command) = command {
            match command {
                SerialCommand::Shutdown => {
                    if let Some(active_port) = port.as_mut()
                        && debug_stream_on
                    {
                        tx_queue.push_back(CMD_DEBUG_OFF.to_owned());
                        let _ = flush_writer_queue(active_port, &mut tx_queue);
                        thread::sleep(DEBUG_CLOSE_GRACE);
                    }
                    break;
                }
                SerialCommand::Refresh => scan_ports(&event_tx, &repaint_ctx),
                SerialCommand::Close => {
                    if let Some(active_port) = port.as_mut()
                        && debug_stream_on
                    {
                        tx_queue.push_back(CMD_DEBUG_OFF.to_owned());
                        let _ = flush_writer_queue(active_port, &mut tx_queue);
                        thread::sleep(DEBUG_CLOSE_GRACE);
                    }
                    if let Some(event) = router.cancel("serial port closed") {
                        send_event(&event_tx, &repaint_ctx, SerialEvent::Cadm(event));
                    }
                    tx_queue.clear();
                    if port.take().is_some() {
                        debug_stream_on = false;
                        emit_partial_line(&mut splitter, &event_tx, &repaint_ctx, &port_name);
                        send_event(
                            &event_tx,
                            &repaint_ctx,
                            SerialEvent::Closed { reason: None },
                        );
                    }
                }
                SerialCommand::SetDebugStream(enabled) => {
                    if port.is_some() {
                        tx_queue.push_back(
                            if enabled { CMD_DEBUG_ON } else { CMD_DEBUG_OFF }.to_owned(),
                        );
                        let result = port
                            .as_mut()
                            .map(|active_port| flush_writer_queue(active_port, &mut tx_queue))
                            .unwrap_or(Ok(()));
                        match result {
                            Ok(()) => {
                                debug_stream_on = enabled;
                                last_keepalive = Instant::now();
                            }
                            Err(err) => {
                                send_event(
                                    &event_tx,
                                    &repaint_ctx,
                                    SerialEvent::Error(format!(
                                        "Could not send debug stream command: {err}"
                                    )),
                                );
                            }
                        }
                    }
                }
                SerialCommand::SendRaw(mut raw_cmd) => {
                    if port.is_some() {
                        if !raw_cmd.ends_with('\n') {
                            raw_cmd.push('\n');
                        }
                        tx_queue.push_back(raw_cmd);
                        let result = port
                            .as_mut()
                            .map(|active_port| flush_writer_queue(active_port, &mut tx_queue))
                            .unwrap_or(Ok(()));
                        if let Err(err) = result {
                            send_event(
                                &event_tx,
                                &repaint_ctx,
                                SerialEvent::Error(format!("Could not send serial command: {err}")),
                            );
                        }
                    } else {
                        send_event(
                            &event_tx,
                            &repaint_ctx,
                            SerialEvent::Error(
                                "Serial port is not connected; cannot send LED command.".to_owned(),
                            ),
                        );
                    }
                }
                SerialCommand::Cadm(request) => {
                    let command = request.command().clone();
                    if port.is_none() {
                        send_event(
                            &event_tx,
                            &repaint_ctx,
                            SerialEvent::Cadm(CadmEvent::Rejected {
                                command,
                                reason: "serial port is not connected".to_owned(),
                            }),
                        );
                    } else {
                        match router.queue(request, monotonic_ms(epoch)) {
                            Ok(outgoing) => {
                                tx_queue.push_back(outgoing.line.clone());
                                let result = port
                                    .as_mut()
                                    .map(|active_port| {
                                        flush_writer_queue(active_port, &mut tx_queue)
                                    })
                                    .unwrap_or(Ok(()));
                                if let Err(err) = result {
                                    router.cancel("serial write failed");
                                    send_event(
                                        &event_tx,
                                        &repaint_ctx,
                                        SerialEvent::Cadm(CadmEvent::WriteFailed {
                                            command,
                                            reason: err.to_string(),
                                        }),
                                    );
                                }
                            }
                            Err(event) => {
                                send_event(&event_tx, &repaint_ctx, SerialEvent::Cadm(event));
                            }
                        }
                    }
                }
                SerialCommand::Open { name, baud } => {
                    if port.is_some() {
                        send_event(
                            &event_tx,
                            &repaint_ctx,
                            SerialEvent::Error(
                                "Already connected; close the current port first".to_owned(),
                            ),
                        );
                    } else {
                        match open_port(&name, baud) {
                            Ok(opened) => {
                                let summary = port_summary_named(&name);
                                port_name = name;
                                splitter = LineSplitter::new();
                                debug_stream_on = false;
                                last_keepalive = Instant::now();
                                tx_queue.clear();
                                router = CadmRouter::new();
                                send_event(&event_tx, &repaint_ctx, SerialEvent::Opened(summary));
                                port = Some(opened);
                            }
                            Err(err) => {
                                send_event(
                                    &event_tx,
                                    &repaint_ctx,
                                    SerialEvent::Error(format!(
                                        "Could not open serial port {name} at {baud} baud: {err}"
                                    )),
                                );
                            }
                        }
                    }
                }
            }
        }

        if let Some(active_port) = port.as_mut() {
            if debug_stream_on && last_keepalive.elapsed() >= DEBUG_KEEPALIVE_PERIOD {
                tx_queue.push_back(CMD_DEBUG_ON.to_owned());
                if flush_writer_queue(active_port, &mut tx_queue).is_ok() {
                    last_keepalive = Instant::now();
                }
            }
            match active_port.read(&mut read_buffer) {
                Ok(0) => {}
                Ok(length) => {
                    let now_ms = monotonic_ms(epoch);
                    for raw in splitter.feed(&read_buffer[..length]) {
                        if raw.starts_with("CADM ") {
                            if let Some(event) = router.handle_line(&raw, now_ms) {
                                send_event(&event_tx, &repaint_ctx, SerialEvent::Cadm(event));
                            }
                        } else {
                            let event = parse_log_line(&raw);
                            send_event(
                                &event_tx,
                                &repaint_ctx,
                                SerialEvent::Line {
                                    at: Instant::now(),
                                    raw,
                                    event,
                                },
                            );
                        }
                    }
                }
                Err(err)
                    if err.kind() == ErrorKind::TimedOut || err.kind() == ErrorKind::WouldBlock => {
                }
                Err(err) => {
                    emit_partial_line(&mut splitter, &event_tx, &repaint_ctx, &port_name);
                    if let Some(event) = router.cancel(&format!("serial read failed: {err}")) {
                        send_event(&event_tx, &repaint_ctx, SerialEvent::Cadm(event));
                    }
                    tx_queue.clear();
                    port = None;
                    debug_stream_on = false;
                    send_event(
                        &event_tx,
                        &repaint_ctx,
                        SerialEvent::Closed {
                            reason: Some(format!("Serial read failed on {port_name}: {err}")),
                        },
                    );
                    scan_ports(&event_tx, &repaint_ctx);
                }
            }
        }

        if let Some(event) = router.poll_timeout(monotonic_ms(epoch)) {
            send_event(&event_tx, &repaint_ctx, SerialEvent::Cadm(event));
        }
    }
}

fn open_port(name: &str, baud: u32) -> serialport::Result<Box<dyn SerialPort>> {
    // Assert DTR on open: Arduino/TinyUSB CDC treats DTR as "host connected"
    // and drops outgoing Serial data while it is deasserted.
    serialport::new(name, baud)
        .timeout(Duration::from_millis(20))
        .dtr_on_open(true)
        .open()
}

fn write_command(port: &mut Box<dyn SerialPort>, command: &str) -> std::io::Result<()> {
    port.write_all(command.as_bytes())?;
    port.flush()
}

fn port_summary_named(name: &str) -> SerialPortSummary {
    if let Ok(ports) = serialport::available_ports()
        && let Some(info) = ports.into_iter().find(|info| info.port_name == name)
    {
        return SerialPortSummary::from_info(&info);
    }
    SerialPortSummary {
        name: name.to_owned(),
        label: format!("{name} - serial port"),
        simulated: false,
    }
}

fn emit_partial_line(
    splitter: &mut LineSplitter,
    event_tx: &SyncSender<SerialEvent>,
    repaint_ctx: &egui::Context,
    _port_name: &str,
) {
    if let Some(raw) = splitter.take_partial() {
        let event = parse_log_line(&raw);
        send_event(
            event_tx,
            repaint_ctx,
            SerialEvent::Line {
                at: Instant::now(),
                raw,
                event,
            },
        );
    }
}

fn scan_ports(event_tx: &SyncSender<SerialEvent>, repaint_ctx: &egui::Context) {
    match serialport::available_ports() {
        Ok(ports) => {
            let summaries = ports.iter().map(SerialPortSummary::from_info).collect();
            send_event(event_tx, repaint_ctx, SerialEvent::Ports(summaries));
        }
        Err(err) => {
            send_event(
                event_tx,
                repaint_ctx,
                SerialEvent::Error(format!("Serial port enumeration failed: {err}")),
            );
            send_event(event_tx, repaint_ctx, SerialEvent::Ports(Vec::new()));
        }
    }
}

fn simulated_main(
    command_rx: Receiver<SerialCommand>,
    event_tx: SyncSender<SerialEvent>,
    repaint_ctx: egui::Context,
) {
    let simulated = SerialPortSummary::simulated();
    send_event(
        &event_tx,
        &repaint_ctx,
        SerialEvent::Ports(vec![simulated.clone()]),
    );

    let epoch = Instant::now();
    let mut connected = false;
    let mut debug_stream_on = false;
    let mut started = Instant::now();
    let mut last_keepalive = Instant::now();
    let mut tick: u64 = 0;
    let mut sim_led = SimLedState::new();
    let mut sim_live_last: Option<Instant> = None;
    let mut sim_cadm = SimCadmDevice::new();
    let mut router = CadmRouter::new();
    let mut tx_queue: VecDeque<String> = VecDeque::new();

    loop {
        loop {
            match command_rx.try_recv() {
                Ok(SerialCommand::Shutdown) => return,
                Ok(SerialCommand::Refresh) => {
                    send_event(
                        &event_tx,
                        &repaint_ctx,
                        SerialEvent::Ports(vec![simulated.clone()]),
                    );
                }
                Ok(SerialCommand::Open { name, .. }) => {
                    if name != SIMULATED_PORT_NAME {
                        send_event(
                            &event_tx,
                            &repaint_ctx,
                            SerialEvent::Error(format!(
                                "Simulation can only open {SIMULATED_PORT_NAME}"
                            )),
                        );
                    } else if !connected {
                        connected = true;
                        debug_stream_on = false;
                        started = Instant::now();
                        last_keepalive = Instant::now();
                        tick = 0;
                        sim_led.reset_transients();
                        sim_led.watch = false;
                        sim_live_last = None;
                        sim_cadm = SimCadmDevice::new();
                        router = CadmRouter::new();
                        tx_queue.clear();
                        send_event(
                            &event_tx,
                            &repaint_ctx,
                            SerialEvent::Opened(simulated.clone()),
                        );
                        for line in simulated_calibration_lines() {
                            send_simulated_line(&event_tx, &repaint_ctx, line);
                        }
                    }
                }
                Ok(SerialCommand::Close) => {
                    tx_queue.clear();
                    if let Some(event) = router.cancel("serial port closed") {
                        send_event(&event_tx, &repaint_ctx, SerialEvent::Cadm(event));
                    }
                    if connected {
                        connected = false;
                        debug_stream_on = false;
                        sim_led.watch = false;
                        sim_live_last = None;
                        send_event(
                            &event_tx,
                            &repaint_ctx,
                            SerialEvent::Closed { reason: None },
                        );
                    }
                }
                Ok(SerialCommand::SetDebugStream(enabled)) => {
                    if connected {
                        tx_queue.push_back(
                            if enabled { CMD_DEBUG_ON } else { CMD_DEBUG_OFF }.to_owned(),
                        );
                    }
                }
                Ok(SerialCommand::SendRaw(raw_cmd)) => {
                    if connected {
                        tx_queue.push_back(raw_cmd);
                    } else {
                        send_event(
                            &event_tx,
                            &repaint_ctx,
                            SerialEvent::Error(
                                "Serial port is not connected; cannot send LED command.".to_owned(),
                            ),
                        );
                    }
                }
                Ok(SerialCommand::Cadm(request)) => {
                    let command = request.command().clone();
                    if !connected {
                        send_event(
                            &event_tx,
                            &repaint_ctx,
                            SerialEvent::Cadm(CadmEvent::Rejected {
                                command,
                                reason: "serial port is not connected".to_owned(),
                            }),
                        );
                    } else {
                        match router.queue(request, monotonic_ms(epoch)) {
                            Ok(outgoing) => tx_queue.push_back(outgoing.line),
                            Err(event) => {
                                send_event(&event_tx, &repaint_ctx, SerialEvent::Cadm(event));
                            }
                        }
                    }
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => return,
            }
        }

        if connected {
            if debug_stream_on && last_keepalive.elapsed() >= DEBUG_KEEPALIVE_PERIOD {
                tx_queue.push_back(CMD_DEBUG_ON.to_owned());
                last_keepalive = Instant::now();
            }
            flush_simulated_tx_queue(
                &mut tx_queue,
                &mut sim_cadm,
                &mut router,
                &mut debug_stream_on,
                &mut sim_led,
                &mut sim_live_last,
                epoch,
                started,
                &event_tx,
                &repaint_ctx,
            );
        } else {
            tx_queue.clear();
        }

        if connected && debug_stream_on {
            let now_secs = started.elapsed().as_secs_f32();
            send_simulated_line(&event_tx, &repaint_ctx, simulated_raw_sensor_line(now_secs));
            send_simulated_line(
                &event_tx,
                &repaint_ctx,
                simulated_temperature_line(now_secs),
            );
            if tick.is_multiple_of(SIMULATED_STATE_DIVIDER) {
                for line in simulated_state_lines(now_secs) {
                    send_simulated_line(&event_tx, &repaint_ctx, line);
                }
            }
            if sim_led.watch {
                let now = Instant::now();
                let due = sim_live_last.is_none_or(|last| {
                    now.saturating_duration_since(last)
                        >= Duration::from_millis(SIMULATED_READ_PERIOD_MS)
                });
                if due {
                    let line =
                        simulated_led_live_line(&mut sim_led, started.elapsed().as_secs_f64(), now);
                    send_simulated_line(&event_tx, &repaint_ctx, line);
                    sim_live_last = Some(now);
                }
            }
            tick += 1;
        }

        if let Some(event) = router.poll_timeout(monotonic_ms(epoch)) {
            send_event(&event_tx, &repaint_ctx, SerialEvent::Cadm(event));
        }

        thread::sleep(Duration::from_millis(SIMULATED_READ_PERIOD_MS));
    }
}

/// Drains the simulated host-to-device writer queue through one path, like the
/// real worker's [`flush_writer_queue`]. `DBG`/`LED`/raw lines go to the
/// simulated firmware command handler; `CADM ` lines go to [`SimCadmDevice`]
/// and its replies are classified by [`CadmRouter`].
#[allow(clippy::too_many_arguments)]
fn flush_simulated_tx_queue(
    queue: &mut VecDeque<String>,
    device: &mut SimCadmDevice,
    router: &mut CadmRouter,
    debug_stream_on: &mut bool,
    sim_led: &mut SimLedState,
    sim_live_last: &mut Option<Instant>,
    epoch: Instant,
    started: Instant,
    event_tx: &SyncSender<SerialEvent>,
    repaint_ctx: &egui::Context,
) {
    while let Some(raw) = queue.pop_front() {
        let line = raw.trim_end_matches(['\r', '\n']);
        if line.is_empty() {
            continue;
        }
        if line.starts_with("CADM ") {
            if let Some(reply) = device.handle_line(line, *debug_stream_on, sim_led.watch)
                && let Some(event) = router.handle_line(&reply, monotonic_ms(epoch))
            {
                send_event(event_tx, repaint_ctx, SerialEvent::Cadm(event));
            }
            continue;
        }
        let now = Instant::now();
        let base_t_s = started.elapsed().as_secs_f64();
        for reply in
            handle_simulated_command(line, debug_stream_on, sim_led, sim_live_last, now, base_t_s)
        {
            send_simulated_line(event_tx, repaint_ctx, reply);
        }
    }
}

#[derive(Debug)]
struct SimCadmStage {
    total_bytes: u32,
    crc32: u32,
    data: Vec<u8>,
}

/// Simulated `CADM v1` device used by the `SIMULATED` serial port.
///
/// Mirrors the mock device used by `proto_calibration` tests: a default 36-byte
/// calibration image, read-only status/reads, a staged restore whose failures
/// discard only the staging file, and `CAL START` entering a busy calibration
/// state. It also holds a stored `/config.bin` (factory defaults initially)
/// and implements the `CFG` block, including commit-time validation and reset.
/// Reopening the simulated port resets it.
#[derive(Debug)]
struct SimCadmDevice {
    calibration: Option<Vec<u8>>,
    stage: Option<SimCadmStage>,
    calibrating: bool,
    config: Option<Vec<u8>>,
    cfg_stage: Option<SimCadmStage>,
}

impl SimCadmDevice {
    fn new() -> Self {
        let config = CfgBlock::factory_defaults().encode().ok();
        Self {
            calibration: Some(simulated_default_calibration()),
            stage: None,
            calibrating: false,
            config,
            cfg_stage: None,
        }
    }

    /// Handles one complete host line. Returns the framed reply for `CADM `
    /// lines and `None` for debug/LED lines that are not protocol input.
    fn handle_line(&mut self, line: &str, debug_stream: bool, led_watch: bool) -> Option<String> {
        let trimmed = line.trim_end_matches(['\r', '\n']);
        if !trimmed.starts_with("CADM ") {
            return None;
        }
        let message = match decode_line(trimmed) {
            Ok(message) => message,
            Err(error) => {
                let code = match error {
                    ProtocolError::ChecksumMismatch { .. } => error_codes::BAD_CHECKSUM,
                    ProtocolError::UnsupportedVersion(_) => error_codes::UNSUPPORTED_VERSION,
                    _ => error_codes::BAD_LINE,
                };
                return Some(sim_error_frame(0, code, ""));
            }
        };
        if message.kind != MessageKind::Command || message.seq == 0 {
            return Some(sim_error_frame(0, error_codes::BAD_LINE, ""));
        }
        let seq = message.seq;
        let command = match Command::parse(&message.body) {
            Ok(command) => command,
            Err(ProtocolError::UnknownCommand(_)) => {
                return Some(sim_error_frame(seq, error_codes::UNKNOWN_COMMAND, ""));
            }
            Err(_) => return Some(sim_error_frame(seq, error_codes::BAD_ARGS, "")),
        };
        if command.validate().is_err() {
            return Some(sim_error_frame(seq, error_codes::BAD_ARGS, ""));
        }
        Some(self.dispatch(seq, command, debug_stream, led_watch))
    }

    fn dispatch(
        &mut self,
        seq: u16,
        command: Command,
        debug_stream: bool,
        led_watch: bool,
    ) -> String {
        match command {
            Command::Ping => sim_ok_frame(seq, "PING"),
            Command::Info => sim_ok_frame(seq, SIM_CADM_INFO),
            Command::Status => {
                let state = if self.calibrating {
                    "CALIBRATE_COLLECT"
                } else {
                    "RUNNING"
                };
                let cal_load = if self.calibration.is_some() {
                    "file"
                } else {
                    "missing"
                };
                sim_ok_frame(
                    seq,
                    &format!(
                        "STATUS state={state} cal_load={cal_load} sensor=ok debug_stream={} led_watch={}",
                        u8::from(debug_stream),
                        u8::from(led_watch)
                    ),
                )
            }
            Command::CalStatus => match &self.calibration {
                Some(data) => sim_ok_frame(
                    seq,
                    &format!(
                        "CAL STATUS present=1 bytes={} crc32={:08X}",
                        data.len(),
                        crc32(data)
                    ),
                ),
                None => sim_ok_frame(seq, "CAL STATUS present=0 bytes=0 crc32=00000000"),
            },
            Command::CalRead { offset, length } => {
                let Some(data) = &self.calibration else {
                    return sim_error_frame(seq, error_codes::NO_CALIBRATION, "");
                };
                let start = offset as usize;
                let end = start + usize::from(length);
                if end > data.len() {
                    return sim_error_frame(
                        seq,
                        error_codes::OUT_OF_RANGE,
                        &format!("offset={offset} len={length} total={}", data.len()),
                    );
                }
                let chunk = &data[start..end];
                sim_ok_frame(
                    seq,
                    &format!(
                        "CAL READ offset={offset} len={} total={} crc32={:08X} data={}",
                        chunk.len(),
                        data.len(),
                        crc32(data),
                        encode_sim_hex(chunk)
                    ),
                )
            }
            Command::CalStart => {
                if self.stage.is_some() || self.calibrating {
                    return sim_error_frame(seq, error_codes::BUSY, "");
                }
                self.calibrating = true;
                sim_ok_frame(seq, "CAL START")
            }
            Command::CalStageBegin { total_bytes, crc32 } => {
                if self.stage.is_some() {
                    return sim_error_frame(seq, error_codes::STAGE_ACTIVE, "");
                }
                if self.calibrating {
                    return sim_error_frame(seq, error_codes::BUSY, "");
                }
                self.stage = Some(SimCadmStage {
                    total_bytes,
                    crc32,
                    data: Vec::with_capacity(total_bytes as usize),
                });
                sim_ok_frame(seq, "CAL STAGE BEGIN next=0")
            }
            Command::CalStageWrite { offset, data } => {
                let Some(stage) = self.stage.as_mut() else {
                    return sim_error_frame(seq, error_codes::NO_STAGE, "");
                };
                let next = offset.checked_add(data.len() as u32);
                if offset != stage.data.len() as u32
                    || next.is_none_or(|next| next > stage.total_bytes)
                {
                    return sim_error_frame(
                        seq,
                        error_codes::OUT_OF_RANGE,
                        &format!("offset={offset}"),
                    );
                }
                stage.data.extend_from_slice(&data);
                sim_ok_frame(seq, &format!("CAL STAGE WRITE next={}", stage.data.len()))
            }
            Command::CalStageCommit => {
                let Some(stage) = self.stage.take() else {
                    return sim_error_frame(seq, error_codes::NO_STAGE, "");
                };
                if stage.data.len() != stage.total_bytes as usize {
                    return sim_error_frame(seq, error_codes::STAGE_INCOMPLETE, "");
                }
                let actual = crc32(&stage.data);
                if actual != stage.crc32 {
                    return sim_error_frame(seq, error_codes::STAGE_CRC_MISMATCH, "");
                }
                let bytes = stage.data.len();
                self.calibration = Some(stage.data);
                sim_ok_frame(
                    seq,
                    &format!("CAL STAGE COMMIT bytes={bytes} crc32={actual:08X}"),
                )
            }
            Command::CalStageAbort => {
                self.stage = None;
                sim_ok_frame(seq, "CAL STAGE ABORT")
            }
            Command::CfgStatus => match &self.config {
                Some(data) => {
                    let source = if CfgBlock::decode(data).is_ok() {
                        "stored"
                    } else {
                        "factory"
                    };
                    sim_ok_frame(
                        seq,
                        &format!(
                            "CFG STATUS present=1 bytes={} crc32={:08X} source={source}",
                            data.len(),
                            crc32(data)
                        ),
                    )
                }
                None => sim_ok_frame(
                    seq,
                    "CFG STATUS present=0 bytes=0 crc32=00000000 source=factory",
                ),
            },
            Command::CfgRead { offset, length } => {
                let Some(data) = &self.config else {
                    return sim_error_frame(seq, error_codes::NO_CONFIG, "");
                };
                let start = offset as usize;
                let end = start + usize::from(length);
                if end > data.len() {
                    return sim_error_frame(
                        seq,
                        error_codes::OUT_OF_RANGE,
                        &format!("offset={offset} len={length} total={}", data.len()),
                    );
                }
                let chunk = &data[start..end];
                sim_ok_frame(
                    seq,
                    &format!(
                        "CFG READ offset={offset} len={} total={} crc32={:08X} data={}",
                        chunk.len(),
                        data.len(),
                        crc32(data),
                        encode_sim_hex(chunk)
                    ),
                )
            }
            Command::CfgReset => {
                if self.calibrating {
                    return sim_error_frame(seq, error_codes::BUSY, "");
                }
                if self.cfg_stage.is_some() {
                    return sim_error_frame(seq, error_codes::STAGE_ACTIVE, "");
                }
                self.config = None;
                sim_ok_frame(seq, "CFG RESET source=factory")
            }
            Command::CfgStageBegin { total_bytes, crc32 } => {
                if self.cfg_stage.is_some() {
                    return sim_error_frame(seq, error_codes::STAGE_ACTIVE, "");
                }
                if self.calibrating || self.stage.is_some() {
                    return sim_error_frame(seq, error_codes::BUSY, "");
                }
                self.cfg_stage = Some(SimCadmStage {
                    total_bytes,
                    crc32,
                    data: Vec::with_capacity(total_bytes as usize),
                });
                sim_ok_frame(seq, "CFG STAGE BEGIN next=0")
            }
            Command::CfgStageWrite { offset, data } => {
                let Some(stage) = self.cfg_stage.as_mut() else {
                    return sim_error_frame(seq, error_codes::NO_STAGE, "");
                };
                let next = offset.checked_add(data.len() as u32);
                if offset != stage.data.len() as u32
                    || next.is_none_or(|next| next > stage.total_bytes)
                {
                    return sim_error_frame(
                        seq,
                        error_codes::OUT_OF_RANGE,
                        &format!("offset={offset}"),
                    );
                }
                stage.data.extend_from_slice(&data);
                sim_ok_frame(seq, &format!("CFG STAGE WRITE next={}", stage.data.len()))
            }
            Command::CfgStageCommit => {
                let Some(stage) = self.cfg_stage.take() else {
                    return sim_error_frame(seq, error_codes::NO_STAGE, "");
                };
                if stage.data.len() != stage.total_bytes as usize {
                    return sim_error_frame(seq, error_codes::STAGE_INCOMPLETE, "");
                }
                let actual = crc32(&stage.data);
                if actual != stage.crc32 {
                    return sim_error_frame(seq, error_codes::STAGE_CRC_MISMATCH, "");
                }
                if CfgBlock::decode(&stage.data).is_err() {
                    return sim_error_frame(seq, error_codes::INVALID_CONFIG, "");
                }
                let bytes = stage.data.len();
                self.config = Some(stage.data);
                sim_ok_frame(
                    seq,
                    &format!("CFG STAGE COMMIT bytes={bytes} crc32={actual:08X}"),
                )
            }
            Command::CfgStageAbort => {
                self.cfg_stage = None;
                sim_ok_frame(seq, "CFG STAGE ABORT")
            }
        }
    }
}

const SIM_CADM_INFO: &str = "INFO proto=1 fw=0.4.0-dev board=rp2040 caps=debug_stream,led,cal_status,cal_read,cal_start,cal_stage,cfg";

fn simulated_default_calibration() -> Vec<u8> {
    // Current `/calibration.bin`: float[3] magnetic moments + float[6] offsets
    // in little-endian (36 bytes on both RP2040 and RP2350).
    let moments: [f32; 3] = [0.512, 0.498, 0.507];
    let offsets: [f32; 6] = [0.012, -0.008, 0.004, -0.011, 0.006, -0.003];
    let mut image = Vec::with_capacity(36);
    for value in moments.into_iter().chain(offsets) {
        image.extend_from_slice(&value.to_le_bytes());
    }
    image
}

fn encode_sim_hex(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len() * 2);
    for &byte in bytes {
        out.push_str(&format!("{byte:02X}"));
    }
    out
}

fn sim_ok_frame(seq: u16, body: &str) -> String {
    encode_ok(seq, body).expect("simulated CADM OK reply must be a valid frame")
}

fn sim_error_frame(seq: u16, code: &str, detail: &str) -> String {
    encode_error(seq, code, detail).expect("simulated CADM ERR reply must be a valid frame")
}

struct SimPreview {
    anim: ActionAnim,
    started: Instant,
    /// Power state saved before the one-shot preview started. Firmware
    /// `exit_animation()` restores it (and turns the ring off when it was
    /// false).
    base_on: bool,
}

struct SimFade {
    start: [Rgb; NUM_LEDS],
    target: [Rgb; NUM_LEDS],
    started: Instant,
    duration_ms: u64,
    turn_off_when_complete: bool,
    restore_running_when_complete: bool,
}

struct SimLedState {
    cfg: LedConfig,
    saved: Option<LedConfig>,
    watch: bool,
    power_on: bool,
    preview: Option<SimPreview>,
    fade: Option<SimFade>,
}

impl SimLedState {
    fn new() -> Self {
        let cfg = LedConfig::factory_default();
        let power_on = cfg.enabled && cfg.mode != LedMode::Off;
        Self {
            cfg,
            saved: None,
            watch: false,
            power_on,
            preview: None,
            fade: None,
        }
    }

    fn desired_mode(&self) -> LedMode {
        if self.cfg.custom_leds_enabled {
            LedMode::CustomLeds
        } else {
            self.cfg.mode
        }
    }

    fn running_enabled(&self) -> bool {
        self.cfg.enabled && self.desired_mode() != LedMode::Off
    }

    fn is_on(&self) -> bool {
        self.power_on || self.preview.is_some()
    }

    fn reset_transients(&mut self) {
        self.watch = false;
        self.preview = None;
        self.fade = None;
        self.power_on = self.running_enabled();
    }

    /// Mirrors `LEDController::refresh_live_output()` after a live config
    /// change made while no fade or one-shot animation is active: a running
    /// output becomes enabled/disabled according to the new config.
    fn after_config_change(&mut self) {
        if self.fade.is_some() || self.preview.is_some() {
            return;
        }
        self.power_on = self.running_enabled();
    }

    fn preview_clear_expired(&mut self, now: Instant) {
        if let Some(fade) = &self.fade
            && now.saturating_duration_since(fade.started)
                >= Duration::from_millis(fade.duration_ms)
        {
            let turn_off = fade.turn_off_when_complete;
            let restore_running = fade.restore_running_when_complete;
            self.fade = None;
            if turn_off {
                self.power_on = false;
            } else if restore_running {
                self.power_on = self.running_enabled();
            }
        }
        if let Some(preview) = &self.preview
            && now.saturating_duration_since(preview.started)
                >= Duration::from_millis(preview.anim.preview_duration_ms())
        {
            let base_on = preview.base_on;
            self.preview = None;
            self.power_on = base_on && self.running_enabled();
        }
    }

    fn output_colors(&mut self, base_t_s: f64, now: Instant) -> [Rgb; NUM_LEDS] {
        self.preview_clear_expired(now);
        if let Some(preview) = &self.preview {
            let elapsed_s = now.saturating_duration_since(preview.started).as_secs_f64();
            return sample_ring_colors(
                &self.cfg,
                base_t_s,
                PreviewInputs::default(),
                Some((preview.anim, elapsed_s)),
            );
        }
        if let Some(fade) = &self.fade {
            if !self.power_on {
                return [Rgb::BLACK; NUM_LEDS];
            }
            let progress = if fade.duration_ms == 0 {
                1.0f32
            } else {
                let elapsed_ms = now.saturating_duration_since(fade.started).as_secs_f64() * 1000.0;
                (elapsed_ms / fade.duration_ms as f64).clamp(0.0, 1.0) as f32
            };
            let mut colors = [Rgb::BLACK; NUM_LEDS];
            for (i, slot) in colors.iter_mut().enumerate() {
                let lerp = |from: u8, to: u8| -> u8 {
                    (from as f32 + (to as f32 - from as f32) * progress + 0.5f32) as u8
                };
                *slot = Rgb::new(
                    lerp(fade.start[i].r, fade.target[i].r),
                    lerp(fade.start[i].g, fade.target[i].g),
                    lerp(fade.start[i].b, fade.target[i].b),
                );
            }
            return colors;
        }
        if !self.power_on || !self.running_enabled() {
            return [Rgb::BLACK; NUM_LEDS];
        }
        sample_ring_colors(&self.cfg, base_t_s, PreviewInputs::default(), None)
    }

    /// Mirrors `LEDController::preview_animation()`.
    fn start_preview(&mut self, mut anim: ActionAnim, now: Instant) {
        anim.sanitize();
        if let Some(old) = self.preview.take() {
            self.power_on = old.base_on;
        }
        if let Some(fade) = self.fade.take()
            && fade.turn_off_when_complete
        {
            self.power_on = false;
        }
        let base_on = self.power_on;
        self.preview = Some(SimPreview {
            anim,
            started: now,
            base_on,
        });
    }

    /// Mirrors `LEDController::trigger_action(WAKE)`.
    fn trigger_wake(&mut self, now: Instant) -> bool {
        let anim = self.cfg.actions[usize::from(LedAction::Wake.as_u8())];
        if !anim.enabled || !self.running_enabled() {
            return false;
        }
        if self.is_on() {
            // Already awake: firmware updates the running base (if a preview
            // is playing it keeps running) and never fades from black again.
            return true;
        }
        if anim.mode == LedMode::Off {
            // fade_on() applies the running mode immediately.
            self.power_on = true;
            return true;
        }
        self.power_on = true;
        let target =
            sample_ring_colors(&self.cfg, 0.0, PreviewInputs::default(), Some((anim, 0.0)));
        let duration_ms = if anim.step1_ms != 0 {
            u64::from(anim.step1_ms)
        } else {
            u64::from(self.cfg.fade_on_ms)
        };
        self.fade = Some(SimFade {
            start: [Rgb::BLACK; NUM_LEDS],
            target,
            started: now,
            duration_ms,
            turn_off_when_complete: false,
            restore_running_when_complete: true,
        });
        true
    }

    /// Mirrors `LEDController::trigger_action(SLEEP)` / `fade_off()`.
    fn trigger_sleep(&mut self, now: Instant, base_t_s: f64) -> bool {
        let sleep_anim = self.cfg.actions[usize::from(LedAction::Sleep.as_u8())];
        if !sleep_anim.enabled || !self.is_on() {
            return false;
        }
        let start = self.output_colors(base_t_s, now);
        if let Some(old) = self.preview.take() {
            // fade_off() restores the base state that was saved before the
            // one-shot preview; if it was off, live output stays dark.
            self.power_on = old.base_on;
        }
        self.fade = None;
        let duration_ms = if sleep_anim.step1_ms != 0 {
            u64::from(sleep_anim.step1_ms)
        } else {
            u64::from(self.cfg.fade_off_ms)
        };
        self.fade = Some(SimFade {
            start,
            target: [Rgb::BLACK; NUM_LEDS],
            started: now,
            duration_ms,
            turn_off_when_complete: true,
            restore_running_when_complete: false,
        });
        true
    }
}

fn simulated_led_live_line(state: &mut SimLedState, base_t_s: f64, now: Instant) -> String {
    let colors = state.output_colors(base_t_s, now);
    let mut line = String::from("LED LIVE");
    for color in colors {
        line.push(' ');
        line.push_str(&color.to_hex_raw());
    }
    line
}

fn simulated_led_snapshot(cfg: &LedConfig) -> Vec<String> {
    let mut out = Vec::with_capacity(2 + NUM_LEDS + LedAction::ALL.len());
    out.push(
        cfg.format_set_cmd()
            .trim_end()
            .replacen("LED SET ", "LED CFG ", 1),
    );
    for i in 0..NUM_LEDS {
        out.push(cfg.format_pix_cmd(i).trim_end().to_owned());
    }
    for action in LedAction::ALL {
        out.push(cfg.format_act_cmd(action).trim_end().to_owned());
    }
    out.push("LED END".to_owned());
    out
}

fn invalid_led_reply_for_line(line: &str) -> &'static str {
    let rest = line.get(3..).unwrap_or("");
    let rest = rest.trim_start_matches(' ');
    let word = rest.split(' ').next().unwrap_or("");
    match word {
        "SET" => "LED ERR invalid_set",
        "PIX" => "LED ERR invalid_pix",
        "ALL" => "LED ERR invalid_all",
        "ACT" => "LED ERR invalid_act",
        "TEST" => "LED ERR invalid_test",
        "PREVIEW" => "LED ERR invalid_preview",
        "WATCH" => "LED ERR invalid_watch",
        _ => "LED ERR unknown_cmd",
    }
}

/// Handles runtime debug stream commands (`DBG ON/OFF/PING` and their
/// aliases) like firmware. Returns `None` for lines that are not DBG commands.
fn handle_simulated_debug_command(
    line: &str,
    debug_stream_on: &mut bool,
    state: &mut SimLedState,
    live_last: &mut Option<Instant>,
) -> Option<Vec<String>> {
    match line {
        "DBG ON" | "DBG 1" => {
            let was_enabled = *debug_stream_on;
            *debug_stream_on = true;
            // Firmware announces the stream only on the OFF -> ON transition.
            Some(if was_enabled {
                Vec::new()
            } else {
                vec!["Debug stream: ON".to_owned()]
            })
        }
        "DBG OFF" | "DBG 0" => {
            *debug_stream_on = false;
            state.watch = false;
            *live_last = None;
            Some(vec!["Debug stream: OFF".to_owned()])
        }
        "DBG PING" | "DBG KEEPALIVE" => Some(Vec::new()),
        _ => None,
    }
}

/// Routes one raw simulated serial line to the debug stream or LED command
/// handler, mirroring firmware `debug_stream_handle_command()`.
fn handle_simulated_command(
    line: &str,
    debug_stream_on: &mut bool,
    state: &mut SimLedState,
    live_last: &mut Option<Instant>,
    now: Instant,
    base_t_s: f64,
) -> Vec<String> {
    if let Some(replies) = handle_simulated_debug_command(line, debug_stream_on, state, live_last) {
        return replies;
    }
    let replies = handle_simulated_led_command_at(line, state, now, base_t_s);
    if replies
        .iter()
        .any(|reply| reply == "LED OK WATCH ON" || reply == "LED OK WATCH OFF")
    {
        // Firmware resets its live cadence on every accepted WATCH command, so
        // the next live sample is due immediately after WATCH ON.
        *live_last = None;
    }
    replies
}

#[cfg(test)]
fn handle_simulated_led_command(line: &str, state: &mut SimLedState) -> Vec<String> {
    handle_simulated_led_command_at(line, state, Instant::now(), 0.0)
}

fn handle_simulated_led_command_at(
    line: &str,
    state: &mut SimLedState,
    now: Instant,
    base_t_s: f64,
) -> Vec<String> {
    let is_led_line = line == "LED"
        || line
            .strip_prefix("LED")
            .is_some_and(|rest| rest.starts_with(' '));
    if !is_led_line {
        return Vec::new();
    }
    let Some(tokens) = tokenize_single_spaces(line) else {
        return vec![invalid_led_reply_for_line(line).to_owned()];
    };
    if tokens.len() < 2 || tokens[0] != "LED" {
        return vec![invalid_led_reply_for_line(line).to_owned()];
    }

    match tokens[1] {
        "INFO" => {
            if tokens.len() != 2 {
                return vec!["LED ERR unknown_cmd".to_owned()];
            }
            vec![format!(
                "LED INFO v={} leds={} actions={} saved={}",
                PROTOCOL_VERSION,
                NUM_LEDS,
                LedAction::ALL.len(),
                u8::from(state.saved.is_some())
            )]
        }
        "GET" => {
            if tokens.len() != 2 {
                return vec!["LED ERR unknown_cmd".to_owned()];
            }
            simulated_led_snapshot(&state.cfg)
        }
        "SET" => {
            let as_cfg = format!("LED CFG {}", tokens[2..].join(" "));
            if tokens.len() == 21
                && let Some(LedMessage::Cfg(fields)) = parse_led_line(&as_cfg)
            {
                state.cfg.apply_cfg_fields(&fields);
                state.after_config_change();
                return vec!["LED OK SET".to_owned()];
            }
            vec!["LED ERR invalid_set".to_owned()]
        }
        "PIX" => {
            let as_pix = format!("LED PIX {}", tokens[2..].join(" "));
            if tokens.len() == 6
                && let Some(LedMessage::Pix { index, pixel }) = parse_led_line(&as_pix)
            {
                state.cfg.pixels[usize::from(index)] = pixel;
                state.after_config_change();
                return vec![format!("LED OK PIX {index}")];
            }
            vec!["LED ERR invalid_pix".to_owned()]
        }
        "ALL" => {
            if tokens.len() == 5
                && let (Some(en), Some(color), Some(bri)) = (
                    parse_bool_token(tokens[2]),
                    parse_hex_token(tokens[3]),
                    parse_uint_token(tokens[4], 0, 255),
                )
            {
                for pixel in &mut state.cfg.pixels {
                    pixel.enabled = en;
                    pixel.color = color;
                    pixel.brightness = bri as u8;
                }
                state.after_config_change();
                return vec!["LED OK ALL".to_owned()];
            }
            vec!["LED ERR invalid_all".to_owned()]
        }
        "ACT" => {
            let as_act = format!("LED ACT {}", tokens[2..].join(" "));
            if tokens.len() == 12
                && let Some(LedMessage::Act {
                    action_id,
                    mut anim,
                }) = parse_led_line(&as_act)
            {
                anim.sanitize();
                state.cfg.actions[usize::from(action_id)] = anim;
                // Firmware set_action() stores the animation without invoking
                // refresh_live_output(), so the running output (including a
                // dark ring after sleep) is left untouched.
                return vec![format!("LED OK ACT {action_id}")];
            }
            vec!["LED ERR invalid_act".to_owned()]
        }
        "SAVE" => {
            if tokens.len() != 2 {
                return vec!["LED ERR unknown_cmd".to_owned()];
            }
            state.saved = Some(state.cfg.clone());
            vec!["LED OK SAVE".to_owned()]
        }
        "LOAD" => {
            if tokens.len() != 2 {
                return vec!["LED ERR unknown_cmd".to_owned()];
            }
            if let Some(stored) = state.saved.clone() {
                state.cfg = stored;
                state.after_config_change();
                let mut lines = vec!["LED OK LOAD".to_owned()];
                lines.extend(simulated_led_snapshot(&state.cfg));
                return lines;
            }
            vec!["LED ERR load_failed".to_owned()]
        }
        "RESET" => {
            if tokens.len() != 2 {
                return vec!["LED ERR unknown_cmd".to_owned()];
            }
            state.cfg = LedConfig::factory_default();
            state.after_config_change();
            let mut lines = vec!["LED OK RESET".to_owned()];
            lines.extend(simulated_led_snapshot(&state.cfg));
            lines
        }
        "FACTORY" => {
            if tokens.len() != 2 {
                return vec!["LED ERR unknown_cmd".to_owned()];
            }
            state.saved = None;
            state.cfg = LedConfig::factory_default();
            state.after_config_change();
            let mut lines = vec!["LED OK FACTORY".to_owned()];
            lines.extend(simulated_led_snapshot(&state.cfg));
            lines
        }
        "TEST" => {
            if tokens.len() != 3 {
                return vec!["LED ERR invalid_test".to_owned()];
            }
            let Some(id) = parse_uint_token(tokens[2], 0, (LedAction::ALL.len() - 1) as u32) else {
                return vec!["LED ERR invalid_test".to_owned()];
            };
            let id = id as u8;
            let action = LedAction::from_u8(id).expect("validated LED action id");
            let anim = state.cfg.actions[usize::from(id)];
            let started = match action {
                LedAction::Wake => state.trigger_wake(now),
                LedAction::Sleep => state.trigger_sleep(now, base_t_s),
                _ => {
                    if !anim.enabled || anim.mode == LedMode::Off {
                        false
                    } else {
                        state.start_preview(anim, now);
                        true
                    }
                }
            };
            if !started {
                return vec!["LED ERR test_failed".to_owned()];
            }
            vec![format!("LED OK TEST {id}")]
        }
        "PREVIEW" => {
            let as_anim = format!("LED ACT 0 1 {}", tokens[2..].join(" "));
            if tokens.len() == 10
                && let Some(LedMessage::Act { mut anim, .. }) = parse_led_line(&as_anim)
            {
                if anim.mode == LedMode::Off {
                    return vec!["LED ERR preview_failed".to_owned()];
                }
                anim.enabled = true;
                state.start_preview(anim, now);
                return vec!["LED OK PREVIEW".to_owned()];
            }
            vec!["LED ERR invalid_preview".to_owned()]
        }
        "WATCH" => {
            if tokens.len() == 3 && tokens[2] == "ON" {
                state.watch = true;
                return vec!["LED OK WATCH ON".to_owned()];
            }
            if tokens.len() == 3 && tokens[2] == "OFF" {
                state.watch = false;
                return vec!["LED OK WATCH OFF".to_owned()];
            }
            vec!["LED ERR invalid_watch".to_owned()]
        }
        _ => vec!["LED ERR unknown_cmd".to_owned()],
    }
}

fn send_simulated_line(
    event_tx: &SyncSender<SerialEvent>,
    repaint_ctx: &egui::Context,
    raw: String,
) {
    if raw.is_empty() {
        return;
    }
    let event = parse_log_line(&raw);
    send_event(
        event_tx,
        repaint_ctx,
        SerialEvent::Line {
            at: Instant::now(),
            raw,
            event,
        },
    );
}

fn simulated_calibration_lines() -> Vec<String> {
    [
        "Calibration samples: 100",
        "Calibration max axis stddev (mT): 0.1180",
        "Calibration initial model RMS error (mT): 0.5321",
        "Calibration final model RMS error (mT): 0.0842",
    ]
    .into_iter()
    .map(str::to_owned)
    .collect()
}

fn format_values(prefix: &str, values: impl IntoIterator<Item = f32>) -> String {
    let mut line = String::from(prefix);
    for (index, value) in values.into_iter().enumerate() {
        if index > 0 {
            line.push_str(", ");
        }
        line.push_str(&format!("{value:.3}"));
    }
    line
}

/// Synthetic raw magnetic sensor values (9 channels) in firmware format.
pub(crate) fn simulated_raw_sensors(t: f32) -> [f32; 9] {
    let mut values = [0.0f32; 9];
    for (index, slot) in values.iter_mut().enumerate() {
        let base = (index + 1) as f32 * 7.5;
        let phase = index as f32 * 0.9;
        *slot = base + 15.0 * (t * 0.7 + phase).sin() + 3.0 * (t * 2.3 + phase * 0.37).sin();
    }
    values
}

fn simulated_raw_sensor_line(t: f32) -> String {
    format_values("Raw Sensor Data: ", simulated_raw_sensors(t))
}

/// Synthetic TLx493D-A1B6 die temperatures (3 sensors) in degrees Celsius.
pub(crate) fn simulated_temperatures(t: f32) -> [f32; 3] {
    let mut values = [0.0f32; 3];
    for (index, slot) in values.iter_mut().enumerate() {
        let phase = index as f32 * 0.7;
        *slot = 27.5 + 1.8 * (t * 0.15 + phase).sin() + 0.15 * (t * 1.3 + phase).sin();
    }
    values
}

fn simulated_temperature_line(t: f32) -> String {
    format_values("Sensor Temperatures (C): ", simulated_temperatures(t))
}

/// Synthetic 12-component estimated state (position, orientation, velocity,
/// angular velocity) in firmware order and units.
pub(crate) fn simulated_estimated_state(t: f32) -> [f32; 12] {
    let x = 1.2 * (0.6 * t).sin();
    let y = 0.9 * (0.45 * t).cos();
    let z = 0.6 * (0.8 * t).sin();
    let rx = 6.0 * (0.5 * t).sin();
    let ry = 5.0 * (0.35 * t + 1.0).sin();
    let rz = 4.5 * (0.4 * t).cos();
    let vx = 1.2 * 0.6 * (0.6 * t).cos();
    let vy = -0.9 * 0.45 * (0.45 * t).sin();
    let vz = 0.6 * 0.8 * (0.8 * t).cos();
    let vrx = 6.0 * 0.5 * (0.5 * t).cos();
    let vry = 5.0 * 0.35 * (0.35 * t + 1.0).cos();
    let vrz = -4.5 * 0.4 * (0.4 * t).sin();
    [x, y, z, rx, ry, rz, vx, vy, vz, vrx, vry, vrz]
}

fn simulated_state_lines(t: f32) -> Vec<String> {
    let s = simulated_estimated_state(t);
    vec![
        "Estimated State:".to_owned(),
        format_values("Position (x, y, z): ", s[0..3].iter().copied()),
        format_values("Orientation (rx, ry, rz): ", s[3..6].iter().copied()),
        format_values("Velocity (vx, vy, vz): ", s[6..9].iter().copied()),
        format_values(
            "Angular Velocity (vrx, vry, vrz): ",
            s[9..12].iter().copied(),
        ),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_mouse_core::proto_client::REPLY_TIMEOUT_MS;

    #[test]
    fn simulated_lines_parse_as_expected_events() {
        let raw = parse_log_line(&simulated_raw_sensor_line(0.25));
        fn close(actual: &[f32], expected: &[f32]) {
            assert_eq!(actual.len(), expected.len());
            for (actual, expected) in actual.iter().zip(expected) {
                assert!(
                    (actual - expected).abs() <= 0.0006,
                    "parsed {actual} differs from {expected}"
                );
            }
        }

        let LogEvent::RawSensors(raw_values) = raw else {
            panic!("raw sensor line should parse as RawSensors: {raw:?}");
        };
        close(&raw_values, &simulated_raw_sensors(0.25));

        let temperature = parse_log_line(&simulated_temperature_line(0.25));
        let LogEvent::Temperatures(temperature_values) = temperature else {
            panic!("temperature line should parse as Temperatures: {temperature:?}");
        };
        close(&temperature_values, &simulated_temperatures(0.25));

        let lines = simulated_state_lines(1.0);
        assert_eq!(parse_log_line(&lines[0]), LogEvent::StateHeader);
        let LogEvent::Position(position) = parse_log_line(&lines[1]) else {
            panic!("position line did not parse");
        };
        let LogEvent::Orientation(orientation) = parse_log_line(&lines[2]) else {
            panic!("orientation line did not parse");
        };
        let LogEvent::Velocity(velocity) = parse_log_line(&lines[3]) else {
            panic!("velocity line did not parse");
        };
        let LogEvent::AngularVelocity(angular) = parse_log_line(&lines[4]) else {
            panic!("angular velocity line did not parse");
        };
        let state = simulated_estimated_state(1.0);
        close(&position, &state[0..3]);
        close(&orientation, &state[3..6]);
        close(&velocity, &state[6..9]);
        close(&angular, &state[9..12]);

        for line in simulated_calibration_lines() {
            let event = parse_log_line(&line);
            assert!(
                !matches!(event, LogEvent::Other | LogEvent::Malformed { .. }),
                "{line}"
            );
        }
    }

    #[test]
    fn simulated_led_commands_round_trip() {
        let mut state = SimLedState::new();
        let info = handle_simulated_led_command("LED INFO", &mut state);
        assert_eq!(info, vec!["LED INFO v=1 leds=8 actions=14 saved=0"]);

        let mut edited = state.cfg.clone();
        edited.brightness = 180;
        edited.mode = cad_mouse_core::led::LedMode::Rainbow;
        let set_cmd = edited.format_set_cmd();
        assert_eq!(
            handle_simulated_led_command(set_cmd.trim(), &mut state),
            vec!["LED OK SET"]
        );
        assert_eq!(state.cfg.brightness, 180);
        assert_eq!(state.cfg.mode, cad_mouse_core::led::LedMode::Rainbow);

        assert_eq!(
            handle_simulated_led_command("LED SAVE", &mut state),
            vec!["LED OK SAVE"]
        );
        assert_eq!(
            handle_simulated_led_command("LED INFO", &mut state),
            vec!["LED INFO v=1 leds=8 actions=14 saved=1"]
        );
        assert_eq!(
            handle_simulated_led_command("LED RESET", &mut state)[0],
            "LED OK RESET"
        );
        assert_eq!(
            state.cfg.brightness,
            LedConfig::factory_default().brightness
        );
        assert_eq!(
            handle_simulated_led_command("LED LOAD", &mut state)[0],
            "LED OK LOAD"
        );
        assert_eq!(state.cfg.brightness, 180);
        // BtnLeft is disabled by default, so the firmware rejects the test.
        assert_eq!(
            handle_simulated_led_command("LED TEST 9", &mut state),
            vec!["LED ERR test_failed"]
        );
        assert_eq!(
            handle_simulated_led_command("LED TEST 11", &mut state),
            vec!["LED OK TEST 11"]
        );
        assert!(state.preview.is_some());
    }

    #[test]
    fn simulated_led_test_wake_sleep_parity_and_fades() {
        fn live(state: &mut SimLedState, now: Instant) -> [Rgb; NUM_LEDS] {
            let line = simulated_led_live_line(state, 0.0, now);
            let Some(LedMessage::Live(colors)) = parse_led_line(&line) else {
                panic!("simulated live line did not parse: {line}");
            };
            colors
        }
        let t0 = Instant::now();
        let mut state = SimLedState::new();
        let base = live(&mut state, t0);
        assert_eq!(base[0], Rgb::new(40, 40, 40));

        // Default sleep animation fades the running output to black over 2 s.
        assert_eq!(
            handle_simulated_led_command_at("LED TEST 13", &mut state, t0, 0.0),
            vec!["LED OK TEST 13"]
        );
        assert_eq!(live(&mut state, t0), base);
        let mid = live(&mut state, t0 + Duration::from_millis(1000));
        assert_eq!(mid[0], Rgb::new(20, 20, 20));
        let off = live(&mut state, t0 + Duration::from_millis(2000));
        assert_eq!(off, [Rgb::BLACK; NUM_LEDS]);
        assert!(!state.power_on);
        // Already off: sleep test fails just like firmware trigger_action().
        assert_eq!(
            handle_simulated_led_command_at(
                "LED TEST 13",
                &mut state,
                t0 + Duration::from_millis(2100),
                0.0
            ),
            vec!["LED ERR test_failed"]
        );

        // Wake fades from black to the wake target over 1 s, then applies the
        // running mode.
        let wake_start = t0 + Duration::from_millis(2500);
        assert_eq!(
            handle_simulated_led_command_at("LED TEST 12", &mut state, wake_start, 0.0),
            vec!["LED OK TEST 12"]
        );
        assert_eq!(live(&mut state, wake_start), [Rgb::BLACK; NUM_LEDS]);
        let wake_mid = live(&mut state, wake_start + Duration::from_millis(500));
        assert_eq!(wake_mid[0], Rgb::new(20, 20, 20));
        let awake = live(&mut state, wake_start + Duration::from_millis(1000));
        assert_eq!(awake, base);
        assert!(state.fade.is_none() && state.preview.is_none());

        // Disabled lighting rejects both Wake and Sleep tests.
        state.cfg.enabled = false;
        state.after_config_change();
        assert_eq!(
            handle_simulated_led_command_at("LED TEST 12", &mut state, wake_start, 0.0),
            vec!["LED ERR test_failed"]
        );
        assert_eq!(
            handle_simulated_led_command_at("LED TEST 13", &mut state, wake_start, 0.0),
            vec!["LED ERR test_failed"]
        );
        // One-shot action previews do not require global lighting to be on,
        // but restore the dark base afterwards.
        assert_eq!(
            handle_simulated_led_command_at("LED TEST 11", &mut state, wake_start, 0.0),
            vec!["LED OK TEST 11"]
        );
        let previewing = live(&mut state, wake_start);
        assert_ne!(previewing, [Rgb::BLACK; NUM_LEDS]);
        // BtnCombo is a spinner with step1=60ms: 8 steps => 480 ms.
        let after_preview = live(&mut state, wake_start + Duration::from_millis(480));
        assert_eq!(after_preview, [Rgb::BLACK; NUM_LEDS]);

        // A custom preview started during a sleep fade cancels the fade and
        // leaves the ring dark after the preview ends.
        let mut state = SimLedState::new();
        assert_eq!(
            handle_simulated_led_command_at("LED TEST 13", &mut state, t0, 0.0),
            vec!["LED OK TEST 13"]
        );
        let preview_at = t0 + Duration::from_millis(500);
        assert_eq!(
            handle_simulated_led_command_at(
                "LED PREVIEW 0 0 1 FF0000 200 200 1 0",
                &mut state,
                preview_at,
                0.0
            ),
            vec!["LED OK PREVIEW"]
        );
        let red = live(&mut state, preview_at);
        assert_eq!(red[0], Rgb::new(40, 0, 0));
        let red_still = live(&mut state, preview_at + Duration::from_millis(399));
        assert_eq!(red_still[0], Rgb::new(40, 0, 0));
        let dark = live(&mut state, preview_at + Duration::from_millis(400));
        assert_eq!(dark, [Rgb::BLACK; NUM_LEDS]);
    }

    #[test]
    fn simulated_led_commands_strict_validation_and_watch() {
        let mut state = SimLedState::new();
        assert_eq!(
            handle_simulated_led_command(
                "LED SET 1 0 0 1 FFFFFF 00FFFF 40 200 200 1 00FFFF 10 255 100 1 1 1000 2000 0 9",
                &mut state
            ),
            vec!["LED ERR invalid_set"]
        );
        assert_eq!(
            handle_simulated_led_command(
                "LED SET 2 0 0 1 FFFFFF 00FFFF 40 200 200 1 00FFFF 10 255 100 1 1 1000 2000 0",
                &mut state
            ),
            vec!["LED ERR invalid_set"]
        );
        assert_eq!(
            handle_simulated_led_command("LED PIX 0 2 FFFFFF 255", &mut state),
            vec!["LED ERR invalid_pix"]
        );
        assert_eq!(
            handle_simulated_led_command("LED ALL 1 #FFFFFF 255", &mut state),
            vec!["LED ERR invalid_all"]
        );
        assert_eq!(
            handle_simulated_led_command("LED ACT 0 1 0 0 1 FFFFFF 200 200 21 0", &mut state),
            vec!["LED ERR invalid_act"]
        );
        assert_eq!(
            handle_simulated_led_command("LED TEST 14", &mut state),
            vec!["LED ERR invalid_test"]
        );
        assert_eq!(
            handle_simulated_led_command("LED PREVIEW 7 0 1 FFFFFF 200 200 1 0", &mut state),
            vec!["LED ERR preview_failed"]
        );
        assert_eq!(
            handle_simulated_led_command("LED WATCH MAYBE", &mut state),
            vec!["LED ERR invalid_watch"]
        );
        assert_eq!(
            handle_simulated_led_command("LED WATCH ON", &mut state),
            vec!["LED OK WATCH ON"]
        );
        assert!(state.watch);
        state.cfg.input_glow_enabled = false;
        let expected = sample_ring_colors(&state.cfg, 0.0, PreviewInputs::default(), None);
        let live = simulated_led_live_line(&mut state, 0.0, Instant::now());
        let Some(LedMessage::Live(colors)) = parse_led_line(&live) else {
            panic!("simulated live line did not parse: {live}");
        };
        assert_eq!(colors, expected);
        assert_eq!(
            handle_simulated_led_command("LED WATCH OFF", &mut state),
            vec!["LED OK WATCH OFF"]
        );
        assert!(!state.watch);
        assert_eq!(
            handle_simulated_led_command("Non LED command", &mut state),
            Vec::<String>::new()
        );
        assert_eq!(
            handle_simulated_led_command("LED UNKNOWN", &mut state),
            vec!["LED ERR unknown_cmd"]
        );
    }

    #[test]
    fn simulated_led_act_does_not_refresh_running_output() {
        let t0 = Instant::now();
        let mut state = SimLedState::new();
        assert_eq!(
            handle_simulated_led_command_at("LED TEST 13", &mut state, t0, 0.0),
            vec!["LED OK TEST 13"]
        );
        let after_sleep = t0 + Duration::from_millis(2000);
        let dark = "LED LIVE 000000 000000 000000 000000 000000 000000 000000 000000";
        assert_eq!(simulated_led_live_line(&mut state, 0.0, after_sleep), dark);
        assert!(!state.power_on);

        // Editing an action only stores it in firmware set_action(); the ring
        // that sleep turned off must stay dark.
        let act_cmd = {
            let mut edited = state.cfg.clone();
            edited.actions[usize::from(LedAction::Boot.as_u8())].color = Rgb::new(0, 255, 0);
            edited.format_act_cmd(LedAction::Boot)
        };
        assert_eq!(
            handle_simulated_led_command_at(act_cmd.trim(), &mut state, after_sleep, 0.0),
            vec!["LED OK ACT 0"]
        );
        assert_eq!(
            state.cfg.actions[usize::from(LedAction::Boot.as_u8())].color,
            Rgb::new(0, 255, 0)
        );
        assert!(!state.power_on);
        assert_eq!(simulated_led_live_line(&mut state, 0.0, after_sleep), dark);

        // A live config edit (refresh_live_output) does wake the running mode.
        let set_cmd = state.cfg.format_set_cmd();
        assert_eq!(
            handle_simulated_led_command_at(set_cmd.trim(), &mut state, after_sleep, 0.0),
            vec!["LED OK SET"]
        );
        assert!(state.power_on);
        assert_ne!(simulated_led_live_line(&mut state, 0.0, after_sleep), dark);
    }

    #[test]
    fn simulated_raw_debug_and_watch_commands_match_firmware() {
        let t0 = Instant::now();
        let mut state = SimLedState::new();
        let mut debug_on = true;
        let mut live_last = Some(t0);

        // Routine LED commands do not restart the live cadence.
        let set_cmd = state.cfg.format_set_cmd();
        assert_eq!(
            handle_simulated_command(
                set_cmd.trim(),
                &mut debug_on,
                &mut state,
                &mut live_last,
                t0,
                0.0
            ),
            vec!["LED OK SET"]
        );
        assert_eq!(live_last, Some(t0));

        // Every accepted WATCH ON resets the cadence, even when already on.
        for _ in 0..2 {
            live_last = Some(t0);
            assert_eq!(
                handle_simulated_command(
                    "LED WATCH ON",
                    &mut debug_on,
                    &mut state,
                    &mut live_last,
                    t0,
                    0.0
                ),
                vec!["LED OK WATCH ON"]
            );
            assert!(state.watch);
            assert!(live_last.is_none());
        }

        // PING keeps state without producing output.
        live_last = Some(t0);
        assert_eq!(
            handle_simulated_command(
                "DBG PING",
                &mut debug_on,
                &mut state,
                &mut live_last,
                t0,
                0.0
            ),
            Vec::<String>::new()
        );
        assert!(debug_on && state.watch && live_last == Some(t0));

        // Raw DBG OFF disables the stream and watch and acknowledges.
        assert_eq!(
            handle_simulated_command(
                "DBG OFF",
                &mut debug_on,
                &mut state,
                &mut live_last,
                t0,
                0.0
            ),
            vec!["Debug stream: OFF"]
        );
        assert!(!debug_on && !state.watch && live_last.is_none());
        // Already-off DBG OFF still acknowledges, like firmware.
        assert_eq!(
            handle_simulated_command("DBG 0", &mut debug_on, &mut state, &mut live_last, t0, 0.0),
            vec!["Debug stream: OFF"]
        );

        // DBG ON announces only on transition; aliases/repeats stay silent.
        assert_eq!(
            handle_simulated_command("DBG ON", &mut debug_on, &mut state, &mut live_last, t0, 0.0),
            vec!["Debug stream: ON"]
        );
        assert!(debug_on);
        assert_eq!(
            handle_simulated_command("DBG 1", &mut debug_on, &mut state, &mut live_last, t0, 0.0),
            Vec::<String>::new()
        );
        assert_eq!(
            handle_simulated_command(
                "DBG KEEPALIVE",
                &mut debug_on,
                &mut state,
                &mut live_last,
                t0,
                0.0
            ),
            Vec::<String>::new()
        );
    }

    use cad_mouse_core::proto_calibration::{
        assemble_backup, build_backup_requests, build_restore_plan,
    };
    use cad_mouse_core::proto_client::{
        CalStatusReply, parse_cal_read, parse_cal_status, parse_info, parse_status,
    };

    fn sim_exchange(
        router: &mut CadmRouter,
        device: &mut SimCadmDevice,
        request: CadmRequest,
        now_ms: u64,
    ) -> CadmEvent {
        let outgoing = router.queue(request, now_ms).expect("request should queue");
        let reply = device
            .handle_line(&outgoing.line, true, false)
            .expect("simulated device should answer CADM lines");
        router
            .handle_line(&reply, now_ms + 1)
            .expect("router should classify CADM replies")
    }

    fn expect_sim_reply(event: CadmEvent) -> Reply {
        match event {
            CadmEvent::Reply { reply, .. } => reply,
            other => panic!("expected CADM OK reply, got {other:?}"),
        }
    }

    fn expect_sim_device_error(event: CadmEvent) -> DeviceError {
        match event {
            CadmEvent::DeviceError { error, .. } => error,
            other => panic!("expected CADM ERR reply, got {other:?}"),
        }
    }

    fn sim_cal_status(
        router: &mut CadmRouter,
        device: &mut SimCadmDevice,
        now_ms: u64,
    ) -> CalStatusReply {
        let reply = expect_sim_reply(sim_exchange(
            router,
            device,
            CadmRequest::Read(Command::CalStatus),
            now_ms,
        ));
        parse_cal_status(&reply).expect("valid CAL STATUS reply")
    }

    fn sim_backup(
        router: &mut CadmRouter,
        device: &mut SimCadmDevice,
        total_bytes: u32,
        now_ms: u64,
    ) -> Vec<u8> {
        let requests = build_backup_requests(total_bytes).expect("backup request plan");
        let mut chunks = Vec::with_capacity(requests.len());
        for (index, command) in requests.into_iter().enumerate() {
            let reply = expect_sim_reply(sim_exchange(
                router,
                device,
                CadmRequest::Read(command),
                now_ms + index as u64,
            ));
            chunks.push(parse_cal_read(&reply).expect("valid CAL READ reply"));
        }
        assemble_backup(&chunks).expect("valid assembled backup")
    }

    #[test]
    fn simulated_cadm_backup_and_restore_round_trip() {
        let mut device = SimCadmDevice::new();
        let original = device.calibration.clone().expect("default calibration");
        assert_eq!(original.len(), 36);
        let mut router = CadmRouter::new();

        let ping = expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Read(Command::Ping),
            10,
        ));
        assert_eq!(ping.command, Command::Ping);
        assert!(ping.fields.is_empty());

        let reply = expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Read(Command::Info),
            20,
        ));
        let info = parse_info(&reply).expect("INFO reply");
        assert_eq!(info.proto, 1);
        assert_eq!(info.fw, "0.4.0-dev");
        assert_eq!(info.board, "rp2040");
        assert_eq!(
            info.caps,
            [
                "debug_stream",
                "led",
                "cal_status",
                "cal_read",
                "cal_start",
                "cal_stage",
                "cfg"
            ]
        );

        let reply = expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Read(Command::Status),
            30,
        ));
        let status = parse_status(&reply).expect("STATUS reply");
        assert_eq!(status.state, "RUNNING");
        assert_eq!(status.cal_load, "file");
        assert_eq!(status.sensor, "ok");
        assert!(status.debug_stream);
        assert!(!status.led_watch);

        let cal = sim_cal_status(&mut router, &mut device, 40);
        assert!(cal.present);
        assert_eq!(cal.bytes, 36);
        assert_eq!(cal.crc32, crc32(&original));
        assert!(cal.stats.is_none());
        assert_eq!(
            sim_backup(&mut router, &mut device, cal.bytes, 50),
            original
        );

        let out_of_range = expect_sim_device_error(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Read(Command::CalRead {
                offset: 32,
                length: 8,
            }),
            60,
        ));
        assert_eq!(out_of_range.code, error_codes::OUT_OF_RANGE);
        assert!(
            out_of_range.detail.contains("total=36"),
            "{}",
            out_of_range.detail
        );

        let replacement: Vec<u8> = (0..70u32).map(|value| (value * 5 + 3) as u8).collect();
        let plan = build_restore_plan(&replacement).expect("restore plan");
        assert_eq!(plan.commands.len(), 4);
        for (index, command) in plan.commands.iter().cloned().enumerate() {
            let reply = expect_sim_reply(sim_exchange(
                &mut router,
                &mut device,
                CadmRequest::Confirmed(command),
                70 + index as u64,
            ));
            match index {
                0 => {
                    assert_eq!(reply.command.name(), "CAL STAGE BEGIN");
                    assert_eq!(reply.fields.get("next").map(String::as_str), Some("0"));
                }
                1 => {
                    assert_eq!(reply.command.name(), "CAL STAGE WRITE");
                    assert_eq!(reply.fields.get("next").map(String::as_str), Some("64"));
                }
                2 => {
                    assert_eq!(reply.command.name(), "CAL STAGE WRITE");
                    assert_eq!(reply.fields.get("next").map(String::as_str), Some("70"));
                }
                _ => {
                    assert_eq!(reply.command.name(), "CAL STAGE COMMIT");
                    assert_eq!(reply.fields.get("bytes").map(String::as_str), Some("70"));
                    assert_eq!(
                        reply.fields.get("crc32"),
                        Some(&format!("{:08X}", crc32(&replacement)))
                    );
                }
            }
        }
        assert!(device.stage.is_none());
        let cal = sim_cal_status(&mut router, &mut device, 80);
        assert!(cal.present);
        assert_eq!(cal.bytes, 70);
        assert_eq!(cal.crc32, crc32(&replacement));
        assert_eq!(
            sim_backup(&mut router, &mut device, cal.bytes, 90),
            replacement
        );
    }

    #[test]
    fn simulated_cadm_cfg_backup_write_and_reset_round_trip() {
        use cad_mouse_core::proto_cfg::{
            Normalization, assemble_cfg_backup, build_cfg_backup_requests, build_cfg_write_plan,
        };
        use cad_mouse_core::proto_client::{CfgSource, parse_cfg_read, parse_cfg_status};

        let mut device = SimCadmDevice::new();
        let mut router = CadmRouter::new();

        let status = parse_cfg_status(&expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Read(Command::CfgStatus),
            10,
        )))
        .expect("CFG STATUS reply");
        assert!(status.present);
        assert_eq!(status.bytes, 84);
        assert_eq!(status.source, CfgSource::Stored);
        assert_eq!(
            status.crc32,
            crc32(
                &CfgBlock::factory_defaults()
                    .encode()
                    .expect("encode defaults")
            )
        );

        let requests = build_cfg_backup_requests(status.bytes).expect("backup requests");
        let mut chunks = Vec::new();
        for (index, command) in requests.into_iter().enumerate() {
            let reply = expect_sim_reply(sim_exchange(
                &mut router,
                &mut device,
                CadmRequest::Read(command),
                20 + index as u64,
            ));
            chunks.push(parse_cfg_read(&reply).expect("CFG READ reply"));
        }
        let backup = assemble_cfg_backup(&chunks).expect("assemble config backup");
        assert_eq!(
            CfgBlock::decode(&backup).expect("decode backup"),
            CfgBlock::factory_defaults()
        );

        let updated = CfgBlock {
            deadzone_translation: 0.1,
            deadzone_rotation: 0.2,
            isolation_power: 2.0,
            sleep_timeout_ms: 120_000,
            normalization: Normalization {
                x_max: 2.0,
                z_min: 1.8,
                ..Normalization::default()
            },
            axis_map: [1, 0, 2, 3, 5, 4],
            axis_invert: 0x05,
        };
        let plan = build_cfg_write_plan(&updated).expect("write plan");
        for (index, command) in plan.commands.into_iter().enumerate() {
            let reply = expect_sim_reply(sim_exchange(
                &mut router,
                &mut device,
                CadmRequest::Confirmed(command),
                100 + index as u64,
            ));
            if index == 0 {
                assert_eq!(reply.command.name(), "CFG STAGE BEGIN");
                assert_eq!(reply.fields.get("next").map(String::as_str), Some("0"));
            }
        }
        assert!(device.cfg_stage.is_none());
        let status = parse_cfg_status(&expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Read(Command::CfgStatus),
            120,
        )))
        .expect("CFG STATUS reply");
        assert_eq!(status.crc32, plan.crc32);
        assert_eq!(
            CfgBlock::decode(device.config.as_deref().expect("stored config"))
                .expect("decode stored"),
            updated
        );

        // Abort discards a partial stage without touching the stored config.
        expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CfgStageBegin {
                total_bytes: 84,
                crc32: 0,
            }),
            130,
        ));
        expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CfgStageAbort),
            131,
        ));
        assert!(device.cfg_stage.is_none());
        assert_eq!(
            CfgBlock::decode(device.config.as_deref().expect("stored config"))
                .expect("decode stored"),
            updated
        );

        expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CfgReset),
            140,
        ));
        assert!(device.config.is_none());
        let status = parse_cfg_status(&expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Read(Command::CfgStatus),
            141,
        )))
        .expect("CFG STATUS reply");
        assert!(!status.present);
        assert_eq!(status.source, CfgSource::Factory);
        let error = expect_sim_device_error(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Read(Command::CfgRead {
                offset: 0,
                length: 16,
            }),
            142,
        ));
        assert_eq!(error.code, error_codes::NO_CONFIG);
    }

    #[test]
    fn simulated_cadm_mutating_requests_need_confirmation() {
        let mut device = SimCadmDevice::new();
        let original = device.calibration.clone().expect("default calibration");
        let mut router = CadmRouter::new();

        let mutating = [
            Command::CalStart,
            Command::CalStageBegin {
                total_bytes: 36,
                crc32: crc32(&original),
            },
            Command::CalStageWrite {
                offset: 0,
                data: original[..8].to_vec(),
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
                data: vec![1, 2, 3, 4],
            },
            Command::CfgStageCommit,
            Command::CfgStageAbort,
        ];
        for command in mutating {
            match router.queue(CadmRequest::Read(command.clone()), 100) {
                Err(CadmEvent::Rejected {
                    command: rejected,
                    reason,
                }) => {
                    assert_eq!(rejected, command);
                    assert!(
                        reason.contains("requires explicit user confirmation"),
                        "{reason}"
                    );
                }
                other => panic!(
                    "expected {} to require confirmation, got {other:?}",
                    command.name()
                ),
            }
        }

        // Rejected requests never occupy the single pending slot.
        let outgoing = router
            .queue(CadmRequest::Read(Command::Ping), 101)
            .expect("PING should queue");
        assert_eq!(outgoing.seq, 1);
        let reply = device
            .handle_line(&outgoing.line, true, false)
            .expect("PING reply");
        assert!(matches!(
            router.handle_line(&reply, 102),
            Some(CadmEvent::Reply { .. })
        ));
        assert_eq!(device.calibration.as_deref(), Some(original.as_slice()));
        assert!(device.stage.is_none());
        assert!(!device.calibrating);
        let cal = sim_cal_status(&mut router, &mut device, 110);
        assert_eq!(cal.crc32, crc32(&original));
    }

    #[test]
    fn simulated_cadm_failed_commit_and_abort_keep_calibration() {
        let mut device = SimCadmDevice::new();
        let original = device.calibration.clone().expect("default calibration");
        let original_crc = crc32(&original);
        let mut router = CadmRouter::new();
        let candidate: Vec<u8> = (0..70u32).map(|value| (value * 3 + 1) as u8).collect();

        // Tampered chunk: CRC mismatch at commit discards only the stage.
        let mut tampered = build_restore_plan(&candidate).expect("plan");
        if let Command::CalStageWrite { data, .. } = &mut tampered.commands[1] {
            data[0] ^= 0xFF;
        }
        for (index, command) in tampered.commands.iter().cloned().enumerate() {
            let event = sim_exchange(
                &mut router,
                &mut device,
                CadmRequest::Confirmed(command),
                100 + index as u64,
            );
            if index + 1 == tampered.commands.len() {
                let error = expect_sim_device_error(event);
                assert_eq!(error.code, error_codes::STAGE_CRC_MISMATCH);
            } else {
                expect_sim_reply(event);
            }
        }
        assert!(device.stage.is_none());
        assert_eq!(device.calibration.as_deref(), Some(original.as_slice()));
        assert_eq!(
            sim_cal_status(&mut router, &mut device, 110).crc32,
            original_crc
        );
        let write_after_failed_commit = expect_sim_device_error(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CalStageWrite {
                offset: 0,
                data: candidate[..8].to_vec(),
            }),
            111,
        ));
        assert_eq!(write_after_failed_commit.code, error_codes::NO_STAGE);

        // Incomplete commit discards the stage and keeps the old calibration.
        let plan = build_restore_plan(&candidate).expect("plan");
        expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(plan.commands[0].clone()),
            120,
        ));
        expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(plan.commands[1].clone()),
            121,
        ));
        let incomplete = expect_sim_device_error(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CalStageCommit),
            122,
        ));
        assert_eq!(incomplete.code, error_codes::STAGE_INCOMPLETE);
        assert!(device.stage.is_none());
        assert_eq!(device.calibration.as_deref(), Some(original.as_slice()));

        // Abort mid-upload discards the stage and is idempotent.
        expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(plan.commands[0].clone()),
            130,
        ));
        expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(plan.commands[1].clone()),
            131,
        ));
        let aborted = expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CalStageAbort),
            132,
        ));
        assert_eq!(aborted.command, Command::CalStageAbort);
        let aborted_again = expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CalStageAbort),
            133,
        ));
        assert_eq!(aborted_again.command, Command::CalStageAbort);
        assert!(device.stage.is_none());
        assert_eq!(
            sim_cal_status(&mut router, &mut device, 134).crc32,
            original_crc
        );
        let commit_after_abort = expect_sim_device_error(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CalStageCommit),
            135,
        ));
        assert_eq!(commit_after_abort.code, error_codes::NO_STAGE);

        // A non-sequential write is rejected without advancing the stage, and
        // the upload can continue from the unchanged offset and commit cleanly.
        let plan = build_restore_plan(&candidate).expect("plan");
        expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(plan.commands[0].clone()),
            140,
        ));
        let reply = expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CalStageWrite {
                offset: 0,
                data: candidate[..5].to_vec(),
            }),
            141,
        ));
        assert_eq!(reply.fields.get("next").map(String::as_str), Some("5"));
        let error = expect_sim_device_error(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CalStageWrite {
                offset: 6,
                data: candidate[5..12].to_vec(),
            }),
            142,
        ));
        assert_eq!(error.code, error_codes::OUT_OF_RANGE);
        assert_eq!(device.stage.as_ref().map(|stage| stage.data.len()), Some(5));
        let reply = expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CalStageWrite {
                offset: 5,
                data: candidate[5..69].to_vec(),
            }),
            143,
        ));
        assert_eq!(reply.fields.get("next").map(String::as_str), Some("69"));
        let reply = expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CalStageWrite {
                offset: 69,
                data: candidate[69..].to_vec(),
            }),
            144,
        ));
        assert_eq!(reply.fields.get("next").map(String::as_str), Some("70"));
        let committed = expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CalStageCommit),
            145,
        ));
        assert_eq!(
            committed.fields.get("bytes").map(String::as_str),
            Some("70")
        );
        assert_eq!(
            committed.fields.get("crc32"),
            Some(&format!("{:08X}", crc32(&candidate)))
        );
        assert_eq!(device.calibration.as_deref(), Some(candidate.as_slice()));
    }

    #[test]
    fn simulated_cadm_start_busy_and_stage_errors() {
        let mut device = SimCadmDevice::new();
        let original = device.calibration.clone().expect("default calibration");
        let original_crc = crc32(&original);
        let mut router = CadmRouter::new();

        // No stage is open on a fresh device; ABORT is idempotent.
        let error = expect_sim_device_error(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CalStageCommit),
            10,
        ));
        assert_eq!(error.code, error_codes::NO_STAGE);
        let error = expect_sim_device_error(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CalStageWrite {
                offset: 0,
                data: vec![0; 4],
            }),
            11,
        ));
        assert_eq!(error.code, error_codes::NO_STAGE);
        expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CalStageAbort),
            12,
        ));

        // A second BEGIN while staging is active is rejected.
        let begin = Command::CalStageBegin {
            total_bytes: original.len() as u32,
            crc32: original_crc,
        };
        expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(begin.clone()),
            13,
        ));
        let active = expect_sim_device_error(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(begin.clone()),
            14,
        ));
        assert_eq!(active.code, error_codes::STAGE_ACTIVE);
        assert_eq!(
            device.stage.as_ref().map(|stage| stage.total_bytes),
            Some(36)
        );
        expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CalStageAbort),
            15,
        ));
        assert!(device.stage.is_none());

        // CAL START is accepted once; calibration is then busy and BEGIN refused.
        let started = expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CalStart),
            16,
        ));
        assert_eq!(started.command, Command::CalStart);
        let error = expect_sim_device_error(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(Command::CalStart),
            17,
        ));
        assert_eq!(error.code, error_codes::BUSY);
        let error = expect_sim_device_error(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Confirmed(begin),
            18,
        ));
        assert_eq!(error.code, error_codes::BUSY);
        assert!(device.stage.is_none());
        let reply = expect_sim_reply(sim_exchange(
            &mut router,
            &mut device,
            CadmRequest::Read(Command::Status),
            19,
        ));
        let status = parse_status(&reply).expect("STATUS reply");
        assert_eq!(status.state, "CALIBRATE_COLLECT");
        assert_eq!(status.cal_load, "file");
        // CAL START leaves the existing calibration file untouched.
        let cal = sim_cal_status(&mut router, &mut device, 20);
        assert!(cal.present);
        assert_eq!(cal.bytes, 36);
        assert_eq!(cal.crc32, original_crc);
    }

    #[test]
    fn simulated_cadm_rejects_corrupt_frames_and_keeps_pending() {
        let mut device = SimCadmDevice::new();
        let mut router = CadmRouter::new();
        let outgoing = router
            .queue(CadmRequest::Read(Command::Ping), 100)
            .expect("PING queued");
        let payload = outgoing
            .line
            .rsplit_once(" *")
            .expect("checksum separator")
            .0;
        // PING's CRC-16 is 8ADC, so 0000 is guaranteed wrong.
        let bad_checksum_line = format!("{payload} *0000\n");
        let reply = device
            .handle_line(&bad_checksum_line, true, false)
            .expect("bad_checksum reply");
        match router.handle_line(&reply, 101) {
            Some(CadmEvent::FrameError(error)) => {
                assert_eq!(error.seq, 0);
                assert_eq!(error.code, error_codes::BAD_CHECKSUM);
            }
            other => panic!("expected bad_checksum frame error, got {other:?}"),
        }
        assert!(
            router.client.pending().is_some(),
            "sequence-0 error must keep the pending request"
        );
        let reply = device
            .handle_line(&outgoing.line, true, false)
            .expect("PING reply");
        match router.handle_line(&reply, 102) {
            Some(CadmEvent::Reply { reply, elapsed_ms }) => {
                assert_eq!(reply.command, Command::Ping);
                assert_eq!(elapsed_ms, 2);
            }
            other => panic!("expected PING reply, got {other:?}"),
        }

        // A CADM line that cannot be decoded at all gets bad_line, sequence 0.
        let reply = device
            .handle_line("CADM v1 5 PING", true, false)
            .expect("bad_line reply");
        match router.handle_line(&reply, 103) {
            Some(CadmEvent::FrameError(error)) => {
                assert_eq!(error.seq, 0);
                assert_eq!(error.code, error_codes::BAD_LINE);
            }
            other => panic!("expected bad_line frame error, got {other:?}"),
        }

        // A valid CADM frame for an unexpected sequence is surfaced.
        let stray = encode_ok(77, "PING").expect("stray OK frame");
        assert!(matches!(
            router.handle_line(&stray, 104),
            Some(CadmEvent::UnexpectedReply {
                seq: 77,
                kind: MessageKind::Ok,
                code: None
            })
        ));

        // Debug/LED/raw lines are not CADM input.
        assert!(
            device
                .handle_line("Raw Sensor Data: 1, 2, 3", true, false)
                .is_none()
        );
        assert!(device.handle_line("LED INFO", true, false).is_none());
        assert!(device.handle_line("", true, false).is_none());
        assert!(router.handle_line("not a frame", 105).is_none());
    }

    #[test]
    fn cadm_router_times_out_busy_and_cancels() {
        let mut router = CadmRouter::new();
        let outgoing = router
            .queue(CadmRequest::Read(Command::Status), 1_000)
            .expect("queued");
        assert_eq!(outgoing.seq, 1);
        assert_eq!(outgoing.deadline_ms, 1_000 + REPLY_TIMEOUT_MS);
        match router.queue(CadmRequest::Read(Command::Ping), 1_001) {
            Err(CadmEvent::Rejected { command, reason }) => {
                assert_eq!(command, Command::Ping);
                assert!(
                    reason.contains("another CADM request is pending"),
                    "{reason}"
                );
                assert!(reason.contains("seq 1"), "{reason}");
            }
            other => panic!("expected busy rejection, got {other:?}"),
        }
        assert!(router.poll_timeout(1_000 + REPLY_TIMEOUT_MS - 1).is_none());
        match router.poll_timeout(1_000 + REPLY_TIMEOUT_MS) {
            Some(CadmEvent::Timeout {
                request,
                elapsed_ms,
            }) => {
                assert_eq!(request.seq, outgoing.seq);
                assert_eq!(request.command, Command::Status);
                assert_eq!(elapsed_ms, REPLY_TIMEOUT_MS as u32);
                assert!(!request.confirmed);
            }
            other => panic!("expected timeout, got {other:?}"),
        }
        assert!(router.poll_timeout(5_000).is_none());

        // Timeout frees the slot and the sequence advances.
        let next = router
            .queue(CadmRequest::Confirmed(Command::CalStart), 2_000)
            .expect("queued after timeout");
        assert_eq!(next.seq, 2);
        match router.cancel("serial port closed") {
            Some(CadmEvent::Cancelled { request, reason }) => {
                assert_eq!(request.seq, next.seq);
                assert_eq!(request.command, Command::CalStart);
                assert!(request.confirmed);
                assert_eq!(reason, "serial port closed");
            }
            other => panic!("expected cancellation, got {other:?}"),
        }
        assert!(router.cancel("again").is_none());
    }

    #[test]
    fn cadm_router_rejects_late_replies_and_clears_pending_on_protocol_violation() {
        let mut router = CadmRouter::new();
        let outgoing = router
            .queue(CadmRequest::Read(Command::Status), 1_000)
            .expect("queued");
        let late = encode_ok(outgoing.seq, "STATUS state=idle").expect("encode late ok");
        match router.handle_line(&late, 1_000 + REPLY_TIMEOUT_MS) {
            Some(CadmEvent::Timeout {
                request,
                elapsed_ms,
            }) => {
                assert_eq!(request.seq, outgoing.seq);
                assert_eq!(request.command, Command::Status);
                assert_eq!(elapsed_ms, REPLY_TIMEOUT_MS as u32);
            }
            other => panic!("expected timeout for late reply, got {other:?}"),
        }
        assert!(
            router
                .queue(CadmRequest::Read(Command::Ping), 2_000)
                .is_ok(),
            "late reply must free the pending slot"
        );

        let command_frame =
            cad_mouse_core::proto::encode_request(9, &Command::Ping).expect("encode command");
        match router.handle_line(&command_frame, 2_010) {
            Some(CadmEvent::ProtocolViolation(message)) => {
                assert!(message.contains("command frame"), "{message}");
            }
            other => panic!("expected protocol violation, got {other:?}"),
        }
        assert!(
            router
                .queue(CadmRequest::Read(Command::Ping), 2_020)
                .is_ok(),
            "protocol violation must free the pending slot"
        );
    }

    #[test]
    fn dropping_worker_drains_a_full_event_queue_instead_of_deadlocking() {
        let (blocked_tx, blocked_rx) = mpsc::channel();
        let worker = SerialWorker::spawn_with(move |_command_rx, event_tx| {
            let ctx = egui::Context::default();
            while event_tx
                .try_send(SerialEvent::Line {
                    at: Instant::now(),
                    raw: "Estimated State:".to_owned(),
                    event: LogEvent::StateHeader,
                })
                .is_ok()
            {}
            blocked_tx.send(()).expect("signal full queue");
            // This state event uses the blocking path and can only complete
            // once the owner drains the queue during Drop.
            send_event(&event_tx, &ctx, SerialEvent::Error("blocked".to_owned()));
        });
        blocked_rx
            .recv_timeout(Duration::from_secs(2))
            .expect("worker filled the queue");
        thread::sleep(Duration::from_millis(20));

        let (done_tx, done_rx) = mpsc::channel();
        let joiner = thread::spawn(move || {
            drop(worker);
            done_tx.send(()).expect("signal drop finished");
        });
        done_rx
            .recv_timeout(Duration::from_secs(2))
            .expect("worker Drop deadlocked on a full event queue");
        joiner.join().expect("drop thread");
    }

    fn wait_for_simulated_event(
        worker: &SerialWorker,
        deadline: Instant,
        mut predicate: impl FnMut(&SerialEvent) -> bool,
    ) -> SerialEvent {
        loop {
            match worker.try_recv() {
                Ok(event) => {
                    if predicate(&event) {
                        return event;
                    }
                }
                Err(TryRecvError::Empty) => {
                    assert!(
                        Instant::now() < deadline,
                        "timed out waiting for simulated serial event"
                    );
                    thread::sleep(Duration::from_millis(2));
                }
                Err(TryRecvError::Disconnected) => panic!("simulated serial worker disconnected"),
            }
        }
    }

    fn wait_for_cadm_event(worker: &SerialWorker, deadline: Instant) -> CadmEvent {
        match wait_for_simulated_event(worker, deadline, |event| {
            matches!(event, SerialEvent::Cadm(_))
        }) {
            SerialEvent::Cadm(event) => event,
            _ => unreachable!("predicate selected a CADM event"),
        }
    }

    #[test]
    fn simulated_worker_routes_cadm_through_writer_queue() {
        let worker = SerialWorker::spawn_simulated(egui::Context::default());
        let deadline = Instant::now() + Duration::from_secs(10);

        match wait_for_simulated_event(&worker, deadline, |event| {
            matches!(event, SerialEvent::Ports(_))
        }) {
            SerialEvent::Ports(ports) => {
                assert_eq!(ports.len(), 1);
                assert_eq!(ports[0].name, SIMULATED_PORT_NAME);
                assert!(ports[0].simulated);
            }
            _ => unreachable!("predicate selected a ports event"),
        }

        worker.open(SIMULATED_PORT_NAME, DEFAULT_BAUD);
        match wait_for_simulated_event(&worker, deadline, |event| {
            matches!(event, SerialEvent::Opened(_))
        }) {
            SerialEvent::Opened(port) => assert!(port.simulated),
            _ => unreachable!("predicate selected an opened event"),
        }

        // Read-only INFO works without enabling the debug stream.
        worker.send_cadm(CadmRequest::Read(Command::Info));
        let info = match wait_for_cadm_event(&worker, deadline) {
            CadmEvent::Reply { reply, .. } => parse_info(&reply).expect("INFO reply"),
            other => panic!("expected INFO reply, got {other:?}"),
        };
        assert_eq!(info.fw, "0.4.0-dev");
        assert!(info.caps.iter().any(|cap| cap == "cal_stage"));

        // Unconfirmed mutating request is rejected by the worker gate.
        worker.send_cadm(CadmRequest::Read(Command::CalStart));
        match wait_for_cadm_event(&worker, deadline) {
            CadmEvent::Rejected { command, reason } => {
                assert_eq!(command, Command::CalStart);
                assert!(
                    reason.contains("requires explicit user confirmation"),
                    "{reason}"
                );
            }
            other => panic!("expected confirmation rejection, got {other:?}"),
        }

        // Default calibration metadata and read-back.
        let default_image = simulated_default_calibration();
        worker.send_cadm(CadmRequest::Read(Command::CalStatus));
        let cal = match wait_for_cadm_event(&worker, deadline) {
            CadmEvent::Reply { reply, .. } => parse_cal_status(&reply).expect("CAL STATUS"),
            other => panic!("expected CAL STATUS reply, got {other:?}"),
        };
        assert!(cal.present);
        assert_eq!(cal.bytes, 36);
        assert_eq!(cal.crc32, crc32(&default_image));

        // Confirmed restore: BEGIN + WRITE + COMMIT through the worker queue.
        let replacement: Vec<u8> = (0..36u32).map(|value| (value * 7 + 1) as u8).collect();
        let plan = build_restore_plan(&replacement).expect("restore plan");
        assert_eq!(plan.commands.len(), 3);
        for command in &plan.commands {
            worker.send_cadm(CadmRequest::Confirmed(command.clone()));
            match wait_for_cadm_event(&worker, deadline) {
                CadmEvent::Reply { reply, .. } => assert_eq!(&reply.command, command),
                other => panic!(
                    "expected restore reply for {}, got {other:?}",
                    command.name()
                ),
            }
        }

        worker.send_cadm(CadmRequest::Read(Command::CalStatus));
        let cal = match wait_for_cadm_event(&worker, deadline) {
            CadmEvent::Reply { reply, .. } => parse_cal_status(&reply).expect("CAL STATUS"),
            other => panic!("expected CAL STATUS reply, got {other:?}"),
        };
        assert_eq!(cal.bytes, 36);
        assert_eq!(cal.crc32, crc32(&replacement));

        // Read the restored image back through CAL READ.
        worker.send_cadm(CadmRequest::Read(Command::CalRead {
            offset: 0,
            length: 36,
        }));
        let chunk = match wait_for_cadm_event(&worker, deadline) {
            CadmEvent::Reply { reply, .. } => parse_cal_read(&reply).expect("CAL READ"),
            other => panic!("expected CAL READ reply, got {other:?}"),
        };
        assert_eq!(assemble_backup(&[chunk]).expect("reassembled"), replacement);

        // Confirmed CAL START enters calibration; staging then reports busy.
        worker.send_cadm(CadmRequest::Confirmed(Command::CalStart));
        match wait_for_cadm_event(&worker, deadline) {
            CadmEvent::Reply { reply, .. } => assert_eq!(reply.command, Command::CalStart),
            other => panic!("expected CAL START reply, got {other:?}"),
        }
        worker.send_cadm(CadmRequest::Confirmed(Command::CalStageBegin {
            total_bytes: 36,
            crc32: crc32(&replacement),
        }));
        match wait_for_cadm_event(&worker, deadline) {
            CadmEvent::DeviceError { error, .. } => assert_eq!(error.code, error_codes::BUSY),
            other => panic!("expected busy device error, got {other:?}"),
        }

        // Disconnect cancels the flow and rejects further CADM requests.
        worker.close();
        match wait_for_simulated_event(&worker, deadline, |event| {
            matches!(event, SerialEvent::Closed { .. })
        }) {
            SerialEvent::Closed { reason } => assert!(reason.is_none()),
            _ => unreachable!("predicate selected a closed event"),
        }
        worker.send_cadm(CadmRequest::Read(Command::Ping));
        match wait_for_cadm_event(&worker, deadline) {
            CadmEvent::Rejected { command, reason } => {
                assert_eq!(command, Command::Ping);
                assert!(reason.contains("not connected"), "{reason}");
            }
            other => panic!("expected not-connected rejection, got {other:?}"),
        }
    }
}
