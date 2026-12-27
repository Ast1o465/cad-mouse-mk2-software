use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender, SyncSender, TryRecvError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use anyhow::{Context, bail};
use cad_mouse_core::hid::{self, ParsedReport, ReportError};
use eframe::egui;
use hidapi::{DeviceInfo, HidApi, HidDevice};

/// Summary of a HID Multi-axis Controller candidate shown in the UI.
#[derive(Debug, Clone)]
pub struct HidDeviceSummary {
    pub path: Vec<u8>,
    pub vendor_id: u16,
    pub product_id: u16,
    pub manufacturer: Option<String>,
    pub product: Option<String>,
    pub serial: Option<String>,
    pub interface_number: i32,
    pub usage_page: u16,
    pub usage: u16,
    pub descriptor_matches: bool,
    pub descriptor_error: Option<String>,
}

impl HidDeviceSummary {
    fn from_info(
        info: &DeviceInfo,
        descriptor_matches: bool,
        descriptor_error: Option<String>,
    ) -> Self {
        Self {
            path: info.path().to_bytes().to_vec(),
            vendor_id: info.vendor_id(),
            product_id: info.product_id(),
            manufacturer: info.manufacturer_string().map(str::to_owned),
            product: info.product_string().map(str::to_owned),
            serial: info.serial_number().map(str::to_owned),
            interface_number: info.interface_number(),
            usage_page: info.usage_page(),
            usage: info.usage(),
            descriptor_matches,
            descriptor_error,
        }
    }

    /// Human-readable label for the device selector.
    pub fn display_name(&self) -> String {
        let product = self
            .product
            .as_deref()
            .filter(|name| !name.is_empty())
            .unwrap_or("HID Multi-axis Controller");
        let verified = if self.descriptor_matches {
            ""
        } else {
            " [descriptor not verified]"
        };
        format!(
            "{product} ({:04X}:{:04X}, interface {}){verified}",
            self.vendor_id, self.product_id, self.interface_number
        )
    }
}

/// Events sent from the HID worker thread to the UI thread.
pub enum HidEvent {
    Devices(Vec<HidDeviceSummary>),
    Connected(HidDeviceSummary),
    Disconnected {
        reason: Option<String>,
    },
    Report {
        at: Instant,
        raw: Vec<u8>,
        parsed: Result<ParsedReport, ReportError>,
    },
    Error(String),
}

enum HidCommand {
    Refresh,
    Connect { path: Vec<u8> },
    Disconnect,
    Shutdown,
}

/// Owns the background HID thread and its command/event channels.
pub struct HidWorker {
    command_tx: Sender<HidCommand>,
    event_rx: Receiver<HidEvent>,
    join_handle: Option<JoinHandle<()>>,
}

impl HidWorker {
    /// Starts the worker thread. The worker performs an initial device scan.
    pub fn spawn(repaint_ctx: egui::Context) -> Self {
        let (command_tx, command_rx) = mpsc::channel();
        // Bounded so a stalled UI cannot let the event queue grow without limit.
        let (event_tx, event_rx) = mpsc::sync_channel(EVENT_QUEUE_CAPACITY);

        let join_handle = thread::Builder::new()
            .name("cad-mouse-hid".to_owned())
            .spawn(move || worker_main(command_rx, event_tx, repaint_ctx))
            .expect("failed to spawn HID worker thread");

        Self {
            command_tx,
            event_rx,
            join_handle: Some(join_handle),
        }
    }

    /// Starts a worker that generates scripted reports instead of opening a
    /// real HID device. Used by `--simulate` to exercise the UI without a mouse.
    pub fn spawn_simulated(repaint_ctx: egui::Context) -> Self {
        let (command_tx, command_rx) = mpsc::channel();
        let (event_tx, event_rx) = mpsc::sync_channel(EVENT_QUEUE_CAPACITY);

        let join_handle = thread::Builder::new()
            .name("cad-mouse-sim".to_owned())
            .spawn(move || simulated_main(command_rx, event_tx, repaint_ctx))
            .expect("failed to spawn simulation worker thread");

        Self {
            command_tx,
            event_rx,
            join_handle: Some(join_handle),
        }
    }

    pub fn refresh(&self) {
        let _ = self.command_tx.send(HidCommand::Refresh);
    }

    pub fn connect(&self, path: Vec<u8>) {
        let _ = self.command_tx.send(HidCommand::Connect { path });
    }

    pub fn disconnect(&self) {
        let _ = self.command_tx.send(HidCommand::Disconnect);
    }

    pub fn try_recv(&self) -> Result<HidEvent, TryRecvError> {
        self.event_rx.try_recv()
    }
}

impl Drop for HidWorker {
    fn drop(&mut self) {
        let _ = self.command_tx.send(HidCommand::Shutdown);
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

const EVENT_QUEUE_CAPACITY: usize = 4096;

/// Queues an event for the UI thread and wakes it up. Reports are dropped when
/// the queue is full (UI stalled); state/status events block until there is
/// room, which cannot deadlock because the UI drains the queue independently.
fn send_event(event_tx: &SyncSender<HidEvent>, repaint_ctx: &egui::Context, event: HidEvent) {
    let queued = if matches!(event, HidEvent::Report { .. }) {
        event_tx.try_send(event).is_ok()
    } else {
        event_tx.send(event).is_ok()
    };
    if queued {
        repaint_ctx.request_repaint();
    }
}

fn worker_main(
    command_rx: Receiver<HidCommand>,
    event_tx: SyncSender<HidEvent>,
    repaint_ctx: egui::Context,
) {
    let mut api = match HidApi::new() {
        Ok(api) => api,
        Err(err) => {
            send_event(
                &event_tx,
                &repaint_ctx,
                HidEvent::Error(format!("HID initialization failed: {err}")),
            );
            return;
        }
    };

    scan_devices(&mut api, &event_tx, &repaint_ctx);

    let mut connected: Option<HidDevice> = None;

    loop {
        let command = if connected.is_some() {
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
                HidCommand::Shutdown => break,
                HidCommand::Refresh => scan_devices(&mut api, &event_tx, &repaint_ctx),
                HidCommand::Disconnect => {
                    if connected.take().is_some() {
                        send_event(
                            &event_tx,
                            &repaint_ctx,
                            HidEvent::Disconnected { reason: None },
                        );
                    }
                }
                HidCommand::Connect { path } => {
                    if connected.is_some() {
                        send_event(
                            &event_tx,
                            &repaint_ctx,
                            HidEvent::Error(
                                "Already connected; disconnect before opening another device"
                                    .to_owned(),
                            ),
                        );
                    } else {
                        match open_device(&api, &path) {
                            Ok((device, summary)) => {
                                send_event(&event_tx, &repaint_ctx, HidEvent::Connected(summary));
                                connected = Some(device);
                            }
                            Err(err) => {
                                send_event(
                                    &event_tx,
                                    &repaint_ctx,
                                    HidEvent::Error(format!("Could not open device: {err:#}")),
                                );
                            }
                        }
                    }
                }
            }
        }

        if let Some(device) = connected.as_ref() {
            let mut buffer = [0u8; 64];
            match device.read_timeout(&mut buffer, 10) {
                Ok(0) => {}
                Ok(length) => {
                    let raw = buffer[..length].to_vec();
                    let parsed = hid::parse_report(&raw);
                    send_event(
                        &event_tx,
                        &repaint_ctx,
                        HidEvent::Report {
                            at: Instant::now(),
                            raw,
                            parsed,
                        },
                    );
                }
                Err(err) => {
                    connected = None;
                    send_event(
                        &event_tx,
                        &repaint_ctx,
                        HidEvent::Disconnected {
                            reason: Some(format!("HID read failed: {err}")),
                        },
                    );
                    scan_devices(&mut api, &event_tx, &repaint_ctx);
                }
            }
        }
    }
}

fn scan_devices(api: &mut HidApi, event_tx: &SyncSender<HidEvent>, repaint_ctx: &egui::Context) {
    if let Err(err) = api.refresh_devices() {
        send_event(
            event_tx,
            repaint_ctx,
            HidEvent::Error(format!("HID device enumeration failed: {err}")),
        );
        return;
    }

    let mut found = Vec::new();
    for info in api.device_list() {
        if info.usage_page() != hid::USAGE_PAGE_GENERIC_DESKTOP
            || info.usage() != hid::USAGE_MULTI_AXIS_CONTROLLER
        {
            continue;
        }

        let (descriptor_matches, descriptor_error) = match info.open_device(api) {
            Ok(device) => match descriptor_matches(&device) {
                Ok(matches) => (matches, None),
                Err(err) => (false, Some(format!("descriptor read failed: {err:#}"))),
            },
            Err(err) => (
                false,
                Some(format!("could not open to read descriptor: {err}")),
            ),
        };

        found.push(HidDeviceSummary::from_info(
            info,
            descriptor_matches,
            descriptor_error,
        ));
    }

    send_event(event_tx, repaint_ctx, HidEvent::Devices(found));
}

const SIMULATION_PHASE_SECS: f32 = 0.7;
const SIMULATION_REST_SECS: f32 = 0.5;
const SIMULATION_CYCLE_SECS: f32 = SIMULATION_REST_SECS + 6.0 * SIMULATION_PHASE_SECS;
const SIMULATION_RAMP_SECS: f32 = 0.25;
const SIMULATED_AXIS_TARGETS: [i16; 6] = [350, -350, 350, -350, 350, -350];

fn simulated_device() -> HidDeviceSummary {
    HidDeviceSummary {
        path: b"simulated-cad-mouse".to_vec(),
        vendor_id: 0,
        product_id: 0,
        manufacturer: Some("Simulation".to_owned()),
        product: Some("CAD Mouse MK2 (simulated)".to_owned()),
        serial: Some("SIMULATED".to_owned()),
        interface_number: 0,
        usage_page: hid::USAGE_PAGE_GENERIC_DESKTOP,
        usage: hid::USAGE_MULTI_AXIS_CONTROLLER,
        descriptor_matches: true,
        descriptor_error: None,
    }
}

/// Scripted simulation timeline:
/// 0.5 s rest at zero, then each of the six axes ramps to +350/-350 in turn (0.7 s each),
/// holds at full deflection, and returns on the next phase. Left and right
/// buttons are held during the X and RY holds respectively, then released.
fn simulation_state(elapsed: f32) -> ([i16; 6], u8) {
    let cycle = elapsed.rem_euclid(SIMULATION_CYCLE_SECS);
    let mut values = [0i16; 6];
    if cycle < SIMULATION_REST_SECS {
        return (values, 0);
    }

    let active = cycle - SIMULATION_REST_SECS;
    let phase = ((active / SIMULATION_PHASE_SECS).floor() as usize).min(5);
    let phase_t = active - phase as f32 * SIMULATION_PHASE_SECS;
    let fraction = (phase_t / SIMULATION_RAMP_SECS).min(1.0);
    let target = SIMULATED_AXIS_TARGETS[phase];
    values[phase] = (f32::from(target) * fraction).round() as i16;

    let mut bits = 0u8;
    if fraction >= 1.0 {
        match phase {
            0 => bits |= 0x01,
            4 => bits |= 0x02,
            _ => {}
        }
    }
    (values, bits)
}

fn simulated_main(
    command_rx: Receiver<HidCommand>,
    event_tx: SyncSender<HidEvent>,
    repaint_ctx: egui::Context,
) {
    let summary = simulated_device();
    send_event(
        &event_tx,
        &repaint_ctx,
        HidEvent::Devices(vec![summary.clone()]),
    );

    let mut connected = false;
    let mut started = Instant::now();
    let mut last_buttons: Option<u8> = None;

    loop {
        loop {
            match command_rx.try_recv() {
                Ok(HidCommand::Shutdown) => return,
                Ok(HidCommand::Refresh) => {
                    send_event(
                        &event_tx,
                        &repaint_ctx,
                        HidEvent::Devices(vec![summary.clone()]),
                    );
                }
                Ok(HidCommand::Connect { .. }) => {
                    if !connected {
                        connected = true;
                        started = Instant::now();
                        last_buttons = None;
                        send_event(
                            &event_tx,
                            &repaint_ctx,
                            HidEvent::Connected(summary.clone()),
                        );
                    }
                }
                Ok(HidCommand::Disconnect) => {
                    if connected {
                        connected = false;
                        send_event(
                            &event_tx,
                            &repaint_ctx,
                            HidEvent::Disconnected { reason: None },
                        );
                    }
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => return,
            }
        }

        if connected {
            let (values, bits) = simulation_state(started.elapsed().as_secs_f32());
            let raw = hid::encode_axes_report(values).to_vec();
            let parsed = hid::parse_report(&raw);
            send_event(
                &event_tx,
                &repaint_ctx,
                HidEvent::Report {
                    at: Instant::now(),
                    raw,
                    parsed,
                },
            );

            if last_buttons != Some(bits) {
                last_buttons = Some(bits);
                let raw = hid::encode_buttons_report(bits).to_vec();
                let parsed = hid::parse_report(&raw);
                send_event(
                    &event_tx,
                    &repaint_ctx,
                    HidEvent::Report {
                        at: Instant::now(),
                        raw,
                        parsed,
                    },
                );
            }
        }

        thread::sleep(Duration::from_millis(16));
    }
}

fn open_device(api: &HidApi, path: &[u8]) -> anyhow::Result<(HidDevice, HidDeviceSummary)> {
    let info = api
        .device_list()
        .find(|info| info.path().to_bytes() == path)
        .cloned()
        .context("selected HID device is no longer present; press Refresh")?;

    if info.usage_page() != hid::USAGE_PAGE_GENERIC_DESKTOP
        || info.usage() != hid::USAGE_MULTI_AXIS_CONTROLLER
    {
        bail!("selected HID device is not a Multi-axis Controller");
    }

    let device = info.open_device(api).context("open HID device")?;

    if !descriptor_matches(&device).context("verify HID report descriptor")? {
        bail!("HID report descriptor does not define report IDs 0x01 and 0x03");
    }

    let summary = HidDeviceSummary::from_info(&info, true, None);
    Ok((device, summary))
}

fn descriptor_matches(device: &HidDevice) -> anyhow::Result<bool> {
    let mut buffer = [0u8; hidapi::MAX_REPORT_DESCRIPTOR_SIZE];
    let length = device
        .get_report_descriptor(&mut buffer)
        .context("read HID report descriptor")?;
    let info = hid::parse_report_descriptor(&buffer[..length]);
    Ok(info.supports_cad_mouse())
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_mouse_core::hid::AXIS_LIMIT;

    #[test]
    fn simulation_rests_at_zero() {
        assert_eq!(simulation_state(0.0), ([0; 6], 0));
        assert_eq!(simulation_state(0.25), ([0; 6], 0));
        assert_eq!(simulation_state(SIMULATION_CYCLE_SECS + 0.1), ([0; 6], 0));
    }

    #[test]
    fn simulation_reaches_full_deflection_on_each_axis() {
        for (phase, expected) in SIMULATED_AXIS_TARGETS.into_iter().enumerate() {
            assert_eq!(expected.abs(), AXIS_LIMIT);
            let hold = SIMULATION_REST_SECS
                + phase as f32 * SIMULATION_PHASE_SECS
                + SIMULATION_RAMP_SECS
                + 0.1;
            let (values, bits) = simulation_state(hold);
            let mut expected_values = [0i16; 6];
            expected_values[phase] = expected;
            assert_eq!(values, expected_values, "phase {phase}");

            let expected_bits = match phase {
                0 => 0x01,
                4 => 0x02,
                _ => 0x00,
            };
            assert_eq!(bits, expected_bits, "phase {phase} buttons");
        }
    }

    #[test]
    fn dropping_worker_drains_a_full_event_queue_instead_of_deadlocking() {
        let (command_tx, _command_rx) = mpsc::channel();
        let (event_tx, event_rx) = mpsc::sync_channel(2);
        let (blocked_tx, blocked_rx) = mpsc::channel();
        let handle = thread::spawn(move || {
            let ctx = egui::Context::default();
            while event_tx
                .try_send(HidEvent::Report {
                    at: Instant::now(),
                    raw: Vec::new(),
                    parsed: Err(ReportError::TooShort {
                        id: 1,
                        expected: 2,
                        actual: 0,
                    }),
                })
                .is_ok()
            {}
            blocked_tx.send(()).expect("signal full queue");
            // This state event uses the blocking path and can only complete
            // once the owner drains the queue during Drop.
            send_event(&event_tx, &ctx, HidEvent::Error("blocked".to_owned()));
        });
        blocked_rx
            .recv_timeout(Duration::from_secs(2))
            .expect("worker filled the queue");
        thread::sleep(Duration::from_millis(20));

        let worker = HidWorker {
            command_tx,
            event_rx,
            join_handle: Some(handle),
        };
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

    #[test]
    fn simulation_ramps_smoothly_from_zero() {
        let (values, bits) = simulation_state(SIMULATION_REST_SECS);
        assert_eq!(values, [0; 6]);
        assert_eq!(bits, 0);

        let (values, _) = simulation_state(SIMULATION_REST_SECS + SIMULATION_RAMP_SECS * 0.5);
        assert!(values[0] > 0 && values[0] < AXIS_LIMIT);
        assert_eq!(values[1..], [0; 5]);
    }
}
