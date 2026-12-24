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
    Error(String),
}

enum SerialCommand {
    Refresh,
    Open { name: String, baud: u32 },
    Close,
    SetDebugStream(bool),
    SendRaw(String),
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

    pub fn try_recv(&self) -> Result<SerialEvent, TryRecvError> {
        self.event_rx.try_recv()
    }
}

impl Drop for SerialWorker {
    fn drop(&mut self) {
        let _ = self.command_tx.send(SerialCommand::Shutdown);
        if let Some(handle) = self.join_handle.take() {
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

fn worker_main(
    command_rx: Receiver<SerialCommand>,
    event_tx: SyncSender<SerialEvent>,
    repaint_ctx: egui::Context,
) {
    scan_ports(&event_tx, &repaint_ctx);

    let mut port: Option<Box<dyn SerialPort>> = None;
    let mut port_name = String::new();
    let mut splitter = LineSplitter::new();
    let mut read_buffer = [0u8; 1024];
    let mut debug_stream_on = false;
    let mut last_keepalive = Instant::now();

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
                        let _ = write_command(active_port, CMD_DEBUG_OFF);
                        thread::sleep(DEBUG_CLOSE_GRACE);
                    }
                    break;
                }
                SerialCommand::Refresh => scan_ports(&event_tx, &repaint_ctx),
                SerialCommand::Close => {
                    if let Some(active_port) = port.as_mut()
                        && debug_stream_on
                    {
                        let _ = write_command(active_port, CMD_DEBUG_OFF);
                        thread::sleep(DEBUG_CLOSE_GRACE);
                    }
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
                    if let Some(active_port) = port.as_mut() {
                        let command = if enabled { CMD_DEBUG_ON } else { CMD_DEBUG_OFF };
                        match write_command(active_port, command) {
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
                    if !raw_cmd.ends_with('\n') {
                        raw_cmd.push('\n');
                    }
                    if let Some(active_port) = port.as_mut() {
                        if let Err(err) = write_command(active_port, &raw_cmd) {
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
            if debug_stream_on
                && last_keepalive.elapsed() >= DEBUG_KEEPALIVE_PERIOD
                && write_command(active_port, CMD_DEBUG_ON).is_ok()
            {
                last_keepalive = Instant::now();
            }
            match active_port.read(&mut read_buffer) {
                Ok(0) => {}
                Ok(length) => {
                    for raw in splitter.feed(&read_buffer[..length]) {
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
                Err(err)
                    if err.kind() == ErrorKind::TimedOut || err.kind() == ErrorKind::WouldBlock => {
                }
                Err(err) => {
                    emit_partial_line(&mut splitter, &event_tx, &repaint_ctx, &port_name);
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

    let mut connected = false;
    let mut debug_stream_on = false;
    let mut started = Instant::now();
    let mut tick: u64 = 0;
    let mut sim_led = SimLedState::new();
    let mut sim_live_last: Option<Instant> = None;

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
                        tick = 0;
                        sim_led.reset_transients();
                        sim_live_last = None;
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
                        let was_enabled = debug_stream_on;
                        debug_stream_on = enabled;
                        if !enabled {
                            // Firmware disables the LED watch on DBG OFF.
                            sim_led.watch = false;
                            sim_live_last = None;
                        }
                        // Firmware only announces the transition to ON, but
                        // always acknowledges OFF.
                        if enabled && !was_enabled {
                            send_simulated_line(
                                &event_tx,
                                &repaint_ctx,
                                "Debug stream: ON".to_owned(),
                            );
                        } else if !enabled {
                            send_simulated_line(
                                &event_tx,
                                &repaint_ctx,
                                "Debug stream: OFF".to_owned(),
                            );
                        }
                    }
                }
                Ok(SerialCommand::SendRaw(raw_cmd)) => {
                    if connected {
                        // Preserve all characters except line terminators so
                        // strict command validation behaves like firmware.
                        let line = raw_cmd.trim_end_matches(['\r', '\n']);
                        let now = Instant::now();
                        let base_t_s = started.elapsed().as_secs_f64();
                        for reply in handle_simulated_command(
                            line,
                            &mut debug_stream_on,
                            &mut sim_led,
                            &mut sim_live_last,
                            now,
                            base_t_s,
                        ) {
                            send_simulated_line(&event_tx, &repaint_ctx, reply);
                        }
                    }
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => return,
            }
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

        thread::sleep(Duration::from_millis(SIMULATED_READ_PERIOD_MS));
    }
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
}
