# CAD Mouse Studio — Development Plan

## Purpose

Build a native Rust companion application that makes the CAD Mouse MK2 easier to
inspect, calibrate and tune without guesswork, while keeping the working firmware
stable.

Primary use cases:

1. See what the mouse actually sends over USB HID in real time.
2. Inspect raw magnetic sensor readings, estimated pose and calibration statistics
   from the firmware debug log.
3. Record and replay sessions to tune the filter without repeated reflashing.
4. Add calibration and configuration workflows only after a safe, versioned firmware
   protocol exists.

## Guiding constraints

- **Read-only first.** Milestones 1 and 2 must work without changing the firmware.
- **Do not break a working mouse.** The stable RP2040 build and existing
  `calibration.bin` on the board are treated as user data.
- **Explicit actions only.** Calibration reset, calibration overwrite, config write
  and firmware update must require a clear user action and confirmation.
- **Hardware-independent core.** Protocol parsing and data formats live in
  `cad-mouse-core` and are covered by unit tests; GUI code lives in
  `cad-mouse-studio`.
- **No blocking I/O in the UI thread.** HID and serial readers run in worker threads
  and send bounded messages to the UI.
- **Validate before writing.** Any value written to firmware storage must have range
  checks and a factory-reset path.

## Architecture

```text
cad-mouse-core
  hid protocol types and report parsing
  serial debug-log line parser
  LED protocol parser/formatter, config model, exact ring preview renderer
  CADM v1 versioned device protocol host model (frames, CRC-16, command validation,
  request/reply client, typed replies, CRC-32 backup/restore helpers)
  calibration/status data models
  CSV schema and replay data structures
  pose-session extraction, summary statistics and Markdown report
  statistics helpers (mean, stddev, drift, RMS)
  host-only input profiles (six-axis remap, per-application wildcard rules, JSON store)
  optional firmware update helpers (UF2 structure/family validation, SHA-256,
  bootloader drive discovery, non-overwriting backup, confirmed chunked copy)

cad-mouse-studio
  eframe/egui desktop UI
  HID worker (hidapi) and serial worker (serialport)
  ring buffers and plotting (egui_plot)
  CSV recorder/player
  LED Lighting Studio (per-LED / per-action editor, live ring feed, profiles)
  3D pose view & session analysis (glam math, egui painter, A/B replay, report export)
  Device & Calibration tab (CADM v1 status, verified backup, preview/diff,
  confirmation-gated restore and CAL START; serial worker router + simulated device)
  Profiles (PC) tab (host-only remap editor, application rules, live mapped axes)
  Firmware Update tab (UF2 validation, bootloader drive scan, previous-firmware
  backup, explicit confirmation, background chunked copy with progress/log)
  headless report CLI (--report / --compare / --out)
```

### Known firmware facts relevant to the host app

- HID report descriptor is a Generic Desktop Multi-axis Controller.
- Report `0x01`: six signed 16-bit axes in the order `X, Y, Z, RX, RY, RZ`.
- Report `0x03`: two button bits plus padding.
- Current `AXIS_LIMIT` is `350`, so axis values are in `[-350, +350]`.
- Axes reports are sent on change (and periodically at 50 ms when non-zero), so
  "no new report" at rest is normal and must not be shown as an error.
- USB serial runs at `115200` baud in current debug builds. Debug categories are
  compiled in or out by `DEBUG_*` flags in `firmware/include/config.h`.
- Existing calibration is loaded from `/calibration.bin`; when it loads, fresh
  calibration code (and its serial messages) does not run.

## Milestones

### Milestone 0 — Toolchain and scaffold (complete)

- Rust stable GNU toolchain installed with `rustup`.
- Cargo workspace with `cad-mouse-core` and `cad-mouse-studio` crates.
- GUI stack builds successfully on Windows with the installed toolchain.
- Documentation and `.gitignore` in place.

**Acceptance:** `cargo build --workspace` succeeds and the placeholder window starts.

### Milestone 1 — Read-only HID monitor (implemented)

- Enumerate HID devices and identify the mouse by HID usage/usage page and report
  descriptor rather than relying on a hard-coded VID/PID.
- Open the device, read report `0x01` and `0x03`, parse them in `cad-mouse-core`.
- Show numeric values and bar indicators for all six axes, button state, and a
  measured report rate.
- Handle unplug/replug gracefully without freezing the UI; allow manual reconnect.
- Keep raw report bytes visible for debugging.

**Acceptance:**
- Unit tests cover valid, short and malformed reports.
- At rest axes are near zero; full deflection approaches `±350`.
- Buttons report the expected bits.
- Unplugging and reconnecting the mouse does not crash the app.

**Status notes:**
- Report parsing (`cad-mouse-core::hid`) has 14 unit tests for valid, signed,
  short, unknown, empty and padded reports plus report-descriptor parsing.
- Verified on connected hardware: device found by usage page/usage, descriptor IDs
  `0x01`/`0x03` recognized, 13-byte axes reports parsed at ~225 Hz with zero parse
  errors, axes displayed numerically and as bars.
- Full `±350` deflection and button bits `0x01`/`0x02` were verified through the
  built-in `--simulate` scripted timeline; physical full-deflection and button capture
  depends on moving the knob/pressing the buttons during a session.
- Disconnect/Connect was verified in simulation. The background HID read error path
  resets state and rescans on unplug, but a physical unplug/replug cycle has not yet
  been performed.

### Milestone 2 — Serial diagnostics and CSV recording (implemented, no firmware changes)

- List available serial ports and connect at `115200`.
- Buffer incoming bytes and split complete lines; never assume one USB packet equals
  one line.
- Parse the existing firmware log lines, including:
  - `Raw Sensor Data: ...` (9 values)
  - `Orientation`, `Velocity`, `Angular Velocity`
  - `Estimated State`, `Position`
  - `Calibration samples`, `max axis stddev`, `initial/final model RMS error`
- Show live plots for raw channels and estimated pose/velocity.
- Compute window statistics: mean, standard deviation, peak-to-peak range and drift.
- Record parsed samples and raw lines to CSV; open and replay recorded sessions.
- Show a clear hint when debug output is disabled in firmware.

**Acceptance:**
- Parser is tested against real captured logs and truncated/partial lines.
- CSV write → read round-trip preserves samples.
- Recording runs with bounded memory over a multi-minute session.
- No firmware or calibration data is modified.

**Status notes:**
- `cad-mouse-core` now has `log` (incremental `LineSplitter`, strict finite-value
  `parse_log_line` for all firmware log/calibration lines), `stats` (`WindowStats`
  mean/stddev/peak-to-peak/drift) and `csv_log` (wide CSV schema with streaming
  `CsvRecorder` plus `read_records_csv`), covered by 20 unit tests (34 total in core).
- `cad-mouse-studio` adds a background serial worker (real `serialport` ports plus a
  scripted `SIMULATED` port), a background bounded-queue CSV recorder, and the
  **Serial & Graphs** tab with five `egui_plot` plots, window statistics tables,
  calibration summary, raw log, CSV record/stop/load/replay and the disabled-debug
  hint. Workspace tests: 34 core + 5 studio, all passing; clippy clean.
- Verified in `--simulate`: live plots and statistics update from synthetic
  firmware-format lines, calibration summary appears, CSV record produced 190 valid
  rows, and Load & Replay replayed the recorded file with working progress/pause.
- Not yet verified against real firmware serial output: all `DEBUG_*` switches in
  `firmware/include/config.h` are `0` in the current build, so the board emits no
  debug lines and parser fixtures are derived from the firmware log strings rather
  than captured serial logs. No firmware files or calibration data were modified.
- Ring buffers bound per-series points, raw log lines and queue capacities; a
  multi-minute live recording session remains to be measured once debug output is
  available on hardware.

**Runtime debug stream (host-controlled, added later):**

- Development firmware (`DEBUG_STREAM_ENABLE 1`, compile-time `DEBUG_*` still `0`)
  parses newline-terminated `DBG ON` / `DBG OFF` / `DBG PING` commands on `Serial`
  non-blocking, throttles output to one sample per 50 ms in RUNNING (raw sensors +
  TLx493D-A1B6 temperatures + estimated state, ~340 bytes/tick), uses a 1 KiB
  non-blocking TX ring with `availableForWrite()` so it never stalls HID/calibration,
  and auto-disables after 3 s without host keepalive. Button press/release lines are
  forwarded while streaming.
- `HallSensorController::readTemperatures(float[3])` reads the integrated A1B6
  temperature channel via `getTemperature()`; `Helpers::format_debug_sample` formats a
  whole tick into one buffer.
- Host adds `LogEvent::Temperatures([f32; 3])` and `LogEvent::DebugStream(bool)`
  (parsed, CSV round-tripped, 35 core tests), a temperature plot + statistics, a
  **Start/Stop debug stream** button (auto-starts on connect, `DBG ON` every 500 ms as
  keepalive and boot-retry, `DBG OFF` on Stop/Disconnect), and simulated temperature
  lines. Both firmware environments (RP2040/RP2350) build; workspace tests 35 + 5 and
  clippy pass.
- Pending on hardware: flash the development build (needs explicit user consent) and
  verify real A1B6 temperature readings, 20 Hz throughput, ack/timeout behavior and
  that HID/calibration remain unaffected.

### Milestone 3 — LED Lighting Studio (implemented)

Runtime-configurable backlight control for the 8-LED NeoPixel ring with exact
per-LED and per-action editing and a live hardware-mirroring preview.

- Firmware `LEDController` rewritten around a runtime `Config` (global base mode,
  colors, brightness, timing, wake/sleep fades, input glow, per-LED colors and
  14 per-action animations) with factory defaults from `config.h` and optional
  persistence in LittleFS (`/led_config.bin`, magic + version + CRC32).
- Serial protocol v1 (`LED INFO/GET/SET/PIX/ALL/ACT/SAVE/LOAD/RESET/FACTORY/TEST/PREVIEW/WATCH`)
  with strict single-space tokenization, exact field counts, `0/1` booleans,
  1–6 hex-digit colors, bounded ranges and explicit `LED OK ...` / `LED ERR ...`
  replies; `LED WATCH ON` streams `LED LIVE <8 hex RGB>` at ~20 Hz (50 ms) while the
  debug stream is active, using the actual driven pixel bytes (strip brightness
  pinned at 255 and folded into `apply_brightness()`).
- Firmware animation engine matches the desktop renderer: one-shot frame counts
  and durations for Solid/Per-LED Custom/Off (`2 × step1`), Blinking
  (`repeats × (step1 + step2)` starting on), Pulse (`repeats ×` 20 ms-grid duration,
  minimum 40 ms), Spinner (`repeats × 8 × step1`, `None` → Single dot for the base
  mode / Full ring for actions) and Rainbow/Wave (`repeats × 32 × step1`); per-action
  `brightness == 0` inherits global brightness; `Wake`/`Sleep` use their `step1_ms`
  as fade duration and fall back to `fade_on_ms`/`fade_off_ms`.
- `cad-mouse-core::led` mirrors the enums, config model, JSON profiles, protocol
  parser/formatter, strict command validation, `LedMessage::Live` and the exact
  `sample_ring_colors()` / `preview_duration_ms()` renderer used by the simulator.
- `cad-mouse-studio` adds the **LED Lighting** tab: clickable Live Ring Preview
  (D1–D8), Base & Mode, Per-LED, Input Glow (6-DoF manual sliders or live HID),
  Action Animations, quick presets, JSON import/export, live apply, Read/Apply/Save/
  Reload/Reset/Factory commands and sync/dirty coordination (paused flush during
  snapshot, dirty edits protected from incoming snapshots, `LED WATCH ON`
  re-registered on every debug-stream OFF→ON transition, 500 ms live-feed timeout
  with offline simulator fallback).
- `serial_worker` simulates the full LED firmware in `--simulate` (strict replies,
  preview/fade/power model, 20 Hz `LED LIVE` feed).

**Acceptance:**
- Firmware builds for RP2040 and RP2350; `cargo test --workspace`,
  `cargo clippy --workspace --all-targets -- -D warnings` and `cargo fmt --check`
  pass (44 core + 10 studio tests).
- `--simulate` verified: LED tab connects to the simulated firmware, syncs the
  snapshot, shows the live ring feed, per-LED and action editors render and presets
  apply live.
- On real hardware (RP2040, firmware rebuilt and reflashed by the user, verified over
  USB serial `COM3` at `115200` baud, `fw v1 | 8 LEDs | 14 actions | flash: default`):
  - `LED INFO` / `LED GET` snapshot, strict `LED ERR` replies (`unknown_cmd`,
    `invalid_set`, `invalid_pix`, `invalid_test`, `invalid_preview`, `invalid_watch`)
    and 20 Hz `LED LIVE` frames (8 × 6 hex digits) while the debug stream is active.
  - Live pixel bytes match firmware brightness math: `00A8FF` at global brightness
    `155` → `00669B` ×8; red `FF0000` at `64` → `400000` ×8; per-LED `00FF00` at
    pixel brightness `128` × global `64` → `002000` ×8; one `LED PIX` edit changes
    only its slot; `LED SET`/`ALL`/`ACT` update the driven bytes immediately.
  - `LED TEST 9` (blinking green, 2×100/100 ms) emitted four `004000` ×8 on-frames,
    four `000000` ×8 off-frames and restored the base state; `LED PREVIEW` spinner
    single dot (magenta, 100 ms) moved through D1→D8 (eight positions, ~800 ms) and
    restored the base state; `LED TEST 13`/`12` faded to black over ~2.0 s and back
    up over ~1.0 s using the factory `Sleep`/`Wake` actions.
  - Persistence: `LED SAVE` → `saved=1`; after overwriting RAM, `LED LOAD` restored
    the exact saved config on the LEDs; `LED RESET` returned RAM defaults while
    keeping `saved=1`; `LED LOAD` restored the saved file again; `LED FACTORY` →
    `saved=0` and config.h defaults in RAM, and `LED LOAD` afterwards fails; final
    device state left on factory defaults with no `/led_config.bin`.
  - Debug stream host timeout (`DBG PING` absent for ~3 s) prints
    `Debug stream: OFF (host timeout)` and stops `LED LIVE`; `LED WATCH ON` +
    `DBG ON` re-arms the feed.
- Real-hardware UI check: the release app connected to `COM3`, synced the snapshot
  (`Synced LED configuration from mouse. • live ring feed`), displayed
  `LIVE: mouse hardware pixel feed (~20 Hz)` with the hardware colors, and applied
  the `CAD Cyan` preset live.

### Milestone 3 (original plan) — 3D pose view and session analysis (implemented, accepted 2026-12-24)

- Draw a lightweight 3D indicator from the six estimated/ HID pose components:
  translation along X/Y/Z and rotation around RX/RY/RZ.
- Show trails or time plots for selected axes.
- Compare two replay sessions side by side (e.g. before/after calibration or tuning).
- Export a summary report (min/max/noise/RMS) from a recorded session.

**Acceptance:** visualization updates smoothly at HID rate, does not alter input data,
and works during replay without a device connected.

**Implementation status:** implemented in `cad-mouse-core::session` (pose extraction,
summary statistics, Markdown report) and the **Pose & Sessions** tab
(`cad-mouse-studio/src/pose_view.rs`), plus a headless
`--report <csv> [--compare <csv>] [--out <md>]` mode (`cad-mouse-studio/src/cli.rs`)
that generates the report without opening a window. `cad-mouse-core::session`
also provides `PoseSession::load_csv` with typed errors for missing/invalid CSV
files or recordings without pose rows. Unit tests cover line pairing, condensed
`Estimated State` rows, CSV loading, summary math, decimated trails, playback
controls, report writing and CLI argument/error handling (91 workspace tests
passing, `cargo clippy -D warnings` and `cargo fmt --check` clean). The headless
report was verified end-to-end on a 160-sample, 20 Hz synthetic recording pair
(Session A/B, comparison table and Markdown file output).

**Interactive GUI acceptance (2026-12-24, release `0.2.0` build, `--simulate`):**
- Pose & Sessions live view: green HID feed, 3D gizmo with orbit/axes and a live
  position trail (`1500 point(s)`) updating without a device.
- Loaded synthetic Session A and Session B (`160 pose sample(s), 7.95 s.` each);
  shared timeline replay showed both 3D views with trails and axis readouts.
- Play/pause/restart and speed controls verified: pause held at `1.64 / 7.95 s`,
  restart reset and resumed, `2.0x` advanced playback.
- Selected-axis checkboxes and grouped plot buttons verified: `X/Y/Z` plots,
  `Rotation` → RX/RY/RZ plots, `All` restored all six; summary and `B − A`
  comparison tables matched the CLI report values.
- Markdown export from the GUI (`C:\Users\Ast1o\AppData\Local\Temp\opencode\phase0_gui_report.md`)
  was byte-identical to the headless `--report` output (`session_report_cli.md`),
  and the status line confirmed `Summary report written to ...`.
- Acceptance screenshots/evidence kept in the session temp area (`phase0_*.png`,
  `phase0_gui_report.md`); no firmware or calibration data touched.

### Milestone 4 — Versioned device protocol (host + GUI + opt-in dev firmware handler implemented; hardware testing pending)

Only start after Milestones 1–3 are useful and a fresh backup of the stable firmware
exists. Design the protocol first, then implement it on a separate development build;
never flash automatically.

**Status notes:** protocol `CADM v1` is specified in [`PROTOCOL.md`](./PROTOCOL.md)
and its host-side model is implemented in `cad-mouse-core::proto` (8 unit tests):
`CADM v1 <seq> <body> *<CRC16>` frames with CRC-16/CCITT-FALSE, single ASCII-space
tokenization, 256-byte line / 64-byte chunk / 4096-byte restore limits, `OK`/`ERR`
replies with `key=value` fields, strict `decode_line` validation, documented error
codes, and `Command::is_mutating()` separating read-only `PING`, `INFO`, `STATUS`,
`CAL STATUS`, `CAL READ` from mutating `CAL START` and the sequential
`CAL STAGE BEGIN/WRITE/COMMIT/ABORT` restore flow. All wire examples in
`PROTOCOL.md` are asserted by tests. On top of that, `cad-mouse-core::proto_client`
provides the transport-agnostic request/reply state machine (8 unit tests with a
mock device): sequence allocation with wrap and no zero, one in-flight request,
500 ms timeout, `begin` refusing mutating commands unless `begin_confirmed` is
used after user confirmation, line routing that ignores debug/LED lines, reply
matching by sequence and command name, and typed parsers for `INFO`, `STATUS`,
`CAL STATUS` and `CAL READ`. `cad-mouse-core::proto_calibration` adds the CRC-32
implementation, chunked backup request planning, `assemble_backup` verification
and `build_restore_plan` (BEGIN + sequential WRITE chunks + COMMIT); its 4 unit
tests run a full two-way mock-device backup/restore exchange, including
tampered-CRC, incomplete-commit and abort cases that leave the existing
calibration bytes unchanged. Phase 2 host integration is now also implemented:
`CadmRouter` in the serial worker routes `CADM ` lines through `ProtocolClient`
with a single debug/LED/CADM TX queue, a simulated `CADM v1` device (36-byte
synthetic calibration, staged restore, busy `CAL START`) runs inside the
`SIMULATED` serial port, and the **Device & Calibration** tab provides automatic
read-only status, `INFO caps` gating, verified backup with a strict `.crc32`
sidecar, restore validation/preview/diff, explicit checkbox confirmation,
post-confirm calibration identity re-check, staged restore with cancel/`ABORT`
and confirmed `CAL START`. Workspace total: 110 tests (72 core + 38 studio);
studio tests include an end-to-end simulated-serial state-machine flow for
backup, tampered-file refusal, cancel during `WRITE`, confirmed multi-chunk
restore and `CAL START`. No CADM firmware handler exists yet, no CADM firmware
was built or flashed, and the stable firmware is untouched. Interactive GUI
acceptance on the simulator was completed on 2026-12-25 (see below); a hardware
acceptance session still requires explicit user consent. Firmware work also
needs explicit consent for a separate development build.

*(Update 2026-12-29: the opt-in `CADM v1` firmware handler now exists in a
separate development build — see Phase 1 status notes. It has not been flashed
and no hardware session has run yet.)*

**Interactive GUI acceptance (2026-12-25, `--simulate-serial`, `v0.4.0` build):**
- App launched with `cargo run -p cad-mouse-studio -- --simulate-serial`;
  auto-connect showed the simulated port, firmware `0.4.0-dev`, board `rp2040`,
  capabilities `debug_stream, led, cal_status, cal_read, cal_start, cal_stage`,
  `RUNNING` state, calibration load `file`, sensor health `ok`, streams
  `debug_stream=1, led_watch=1` and calibration `present · 36 byte(s) · CRC32
  C427E8D7` after the automatic read-only `INFO` → `STATUS` → `CAL STATUS` refresh.
- Backup: read the 36-byte calibration, verified CRC-32 `C427E8D7`, saved
  `calibration_*.bin` plus the strict `CRC32 C427E8D7` `.crc32` sidecar (files
  checked on disk). A second backup to the same path was refused: *Backup target
  already exists ... existing backups are not overwritten.*
- Tampered file: a backup with one flipped byte and the original sidecar was
  rejected before any device command (*sidecar CRC-32 C427E8D7 does not match
  image CRC-32 97B1113C ... no device commands were sent*).
- Preview/diff: a valid 200-byte alternate backup previewed against fresh
  `CAL STATUS` with `Size delta: +164 byte(s) (file - device)`, CRC mismatch,
  and a byte diff (`36 of 36 compared byte(s) differ; first difference at offset
  0`) using the cached current bytes; later, in a fresh session without cached
  bytes, the preview correctly said the byte-level comparison is unavailable.
- Confirmed restore: checkbox confirmation dialog (confirm disabled until
  checked), post-confirm `CAL STATUS` identity re-check, `BEGIN → WRITE →
  COMMIT`; device became `present · 200 byte(s) · CRC32 1551583B` with
  `Host current-bytes cache 200 byte(s)`; a read-back backup verified the bytes.
- Cancel/`ABORT`: a 4096-byte file reached `writing chunk 15/64 (CAL STAGE
  WRITE)`; clicking *Cancel restore* produced *Restore cancelled; staging was
  aborted; the previous calibration remains in use.* and the device stayed at
  `36 byte(s) · CRC32 C427E8D7`.
- Fresh calibration: `CAL START` via its confirmation dialog was accepted
  (state `CALIBRATE_COLLECT`, "keep the mouse still" warning); a second `CAL
  START` was rejected with `device error: busy` and *The device calibration was
  not changed by the host.*
- Issue found and fixed: after the follow-up status refresh that follows a
  restore commit or an accepted `CAL START`, the status line stayed on
  "Refreshing device status..." / "device status is being refreshed." even after
  the refresh had completed. Fixed in `ab11a4e` (`finish_preserved_refresh_message`)
  with regression assertions in the simulated flow; re-verified live on the
  rebuilt app (`Restore committed: 200 byte(s), CRC32 1551583B. Device status
  refreshed.` and `CAL START accepted: fresh calibration requested; device
  status refreshed.`).

Protocol requirements:

- Human-readable or length-prefixed messages with a protocol version and checksum.
- Separate read-only queries from mutating commands.
- Explicit acknowledgment/error response for every command.
- No accidental calibration reset on connect or app startup.

Planned capabilities:

- Read firmware version, sensor health, calibration loaded/missing status and last
  calibration statistics.
- Start fresh calibration only on explicit user request, with progress and result.
- Backup the current calibration to a host file; restore only after validation and
  confirmation.
- Optionally read/write a small validated configuration block (phase 5).

**Acceptance:** two-way protocol test with mock transport; on hardware, every mutating
command is confirmed, backup is verified, and failure leaves existing calibration
intact.

### Milestone 5 — Configuration and profiles (after Milestone 4)

- Edit safe tuning values from the host with documented ranges and a factory-reset
  button: deadzone thresholds, normalization limits, isolation power, sleep timeout,
  axis inversion/mapping where supported.
- Store configuration in firmware storage with magic, version and checksum; validate
  on load and fall back to factory defaults on error.
- Application profiles can initially live on the host (mapping/remapping) to avoid
  firmware risk; firmware-side profiles come later if needed.
- Note: `AXIS_LIMIT` is encoded in the HID report descriptor and should not be made
  runtime-editable without re-enumeration design.

**Acceptance:** invalid/corrupt config is rejected safely; reset restores known-good
behavior; stable firmware remains flashable at any time.

**Status notes (host-only profiles, Phase 3 step 1, done without firmware
changes):** `cad-mouse-core::profiles` implements a validated six-axis remap
(source permutation + per-output inversion, `i16` saturation), named profiles
with case-insensitive `*`/`?` application patterns matched against the
executable name, first-match-wins resolution with manual/fallback selection and
default identity mapping, strict validation (schema version, limits, unique
names/patterns, no path separators in patterns, active profile exists),
atomic JSON save (sibling `.tmp` + rename) and load/default helpers (15 unit
tests). `cad-mouse-studio` adds the **Profiles (PC)** tab
(`profiles_view.rs`: editor, presets, save/reload, live raw-vs-mapped readout,
Windows foreground detection via Win32; 5 unit tests) and applies the active
mapping to the HID Monitor axis bars (with an active-profile notice), the live
3D pose trail and the LED live preview. Raw HID reports, raw serial data,
recorded/replayed CSV sessions and all device communication are unchanged; no
firmware was modified or flashed. Workspace total: 130 tests (87 core + 43
studio). The on-device `CFG` block (step 2) remains pending and needs explicit
consent for a separate development firmware build.

### Milestone 6 — Optional firmware update helper

- Detect the RP2040 bootloader drive, let the user choose a `.uf2`, show its hash and
  require confirmation before copying.
- Keep a backup copy of the previous firmware and never auto-flash on startup or
  device connect.

**Acceptance:** update flow is user-initiated, copy errors are reported, and normal
HID operation is unaffected when unused.

**Status notes (Phase 4, done on the PC side, no firmware changes):**
`cad-mouse-core::firmware_update` implements pure-Rust SHA-256, strict UF2 block
validation (512-byte blocks, start/end magics, payload sizes, sequential block
numbers/count, consistent RP2040/RP2350 family IDs, 16 MiB cap), `INFO_UF2.TXT`
bootloader drive discovery (Windows drive letters, Unix mount points,
`CAD_MOUSE_UF2_ROOTS` override), non-overwriting previous-firmware backups,
`plan_update` (validates drive, destination, previous file) and
`execute_update` (refuses without `confirmed = true`, re-checks drive,
destination and source SHA-256, backs up first, copies in 16 KiB chunks with
progress, verifies read-back when the drive is still present, removes partial
files on failure); 12 unit tests. `cad-mouse-studio` adds the **Firmware
Update** tab (`update_view.rs`): manual drive scan, UF2 inspect metadata
(size, blocks, family, target range, CRC-32, SHA-256), optional previous
firmware backup folder, plan preview, explicit confirmation checkbox,
background worker with progress bar, timestamped log and error handling; 7 unit
tests including worker-based confirmed copy and unconfirmed refusal on
temporary folders. Workspace total at that release: 149 tests (99 core + 50
studio); after the Phase 5 High review fixes it was 166 tests (102 core + 64
studio), and after the Medium/Low review fixes it is 185 tests (110 core + 75
studio). No real bootloader drive was written to and no firmware was modified
or flashed; the workspace version is bumped to `0.6.0`.

## Forward development roadmap

Baseline (2026-12-24, before the `v0.3.0` release): the host side of Milestones 3
and 4 is implemented and green (91 workspace tests); the workspace version was
`0.2.0`. The order below reflects dependencies and the user gates: opening the GUI,
editing/building a separate development firmware, and touching real hardware.

### Phase 0 — Close Milestone 3 and release v0.3.0 (accepted 2026-12-24)

1. Brief interactive acceptance of **Pose & Sessions**: `--simulate` live 3D pose
   and trail, Session A/B CSV load and replay, selected-axis plots, comparison
   table, Markdown export. The GUI is never launched without the user's go-ahead.
   *(Done 2026-12-24; results recorded under Milestone 3 above.)*
2. Physical HID unplug/replug cycle to confirm the worker resets state and
   recovers after reconnect. *(Done 2026-12-24: user confirmed the unplug/replug
   cycle works; the app reconnected to `CAD Mouse MK2 (2E8A:000A, interface 2)`
   and Pose & Sessions showed a green live feed with `trail 1500 point(s)` and
   stayed responsive.)*
3. Then bump the workspace to `0.3.0`, update docs/version references, run
   `cargo test --workspace`, `cargo clippy --workspace --all-targets -- -D warnings`,
   `cargo fmt --all -- --check`, commit, push annotated tag `v0.3.0`, and verify
   the release workflow produces the four usual assets.
   *(Done 2026-12-24: commits `86b7ebc` and `382ea1f`, annotated tag `v0.3.0`,
   release workflow run `51655969940` succeeded and published
   <https://github.com/Ast1o465/cad-mouse-mk2-software/releases/tag/v0.3.0>
   with Windows/Linux binaries and RP2040/RP2350 UF2 assets.)*

**Exit criteria:** acceptance results recorded in this file; `v0.3.0` published.

### Phase 1 — `CADM v1` firmware handler (separate development build; explicit consent; never auto-flash)

Keep the handler out of the stable build: compile it only behind a development
flag (e.g. `CADM_PROTOCOL_ENABLE`, off for stable builds) and leave
`firmware/Stable_Firmware_RP2040/` untouched. All existing `DEBUG_*` flags stay
`0`; replies go through the non-blocking TX ring with reply priority.

**Status notes (2026-12-29, steps 1–5 done; step 6 hardware check pending explicit
consent):** implemented as an opt-in development build, with no flash and no
hardware access.
- Pure C++ handler in `firmware/lib/cadm_protocol/cadm_protocol.{h,cpp}` (no
  Arduino dependencies; the `.cpp` compiles to nothing unless
  `CADM_PROTOCOL_ENABLE=1`, default `0`) plus a LittleFS `Storage` adapter in
  `cadm_protocol_fs.h`. It implements CRC-16/CCITT-FALSE, CRC-32/IEEE, strict
  frame parsing, every v1 command, the listed error codes and the 200 ms
  sequence-0 error throttle. `INFO` reports `fw=0.7.0-cadm-dev`, the board from
  `BOARD_RP2350`, and `caps=debug_stream,led,cal_status,cal_read,cal_start,cal_stage`.
  Optional `CAL STATUS` last-run statistics and `PING` keepalive refresh are not
  emitted (both optional in the spec).
- `firmware/src/main.cpp`: `CADM ` dispatch inside `debug_stream_handle_command`
  (after `LED`, before `DBG`), 512-byte `kDebugStreamReplyReserve` held back from
  debug/LED/snapshot enqueues while CADM is enabled so replies always fit,
  throttled seq-0 `bad_line` for overlong `CADM ` lines, status fields from real
  state/sensor reads, boot cleanup after filesystem init, `poll(now)` each loop
  for the 30 s stage idle timeout, and deferred `CAL START` consumed after combo
  button handling (re-checks `RUNNING`/`RUNNING_WITHOUT_CALIBRATION`, then uses
  the same `BTN_COMBO` LED action + `enter_CALIBRATE_COLLECT()` path as the dual
  long press). Staging uses `/calibration.stage` with `/calibration.bak` swap
  and boot-time rollback/cleanup; `/calibration.bin` stays byte-for-byte intact
  on any failed/incomplete/tampered/expired stage.
- `platformio.ini`: added development envs `RP2040_cadm_dev` and `RP2350_cadm_dev`
  (`extends` the stable env plus `-DCADM_PROTOCOL_ENABLE=1`). Stable `RP2040` and
  `RP2350` envs are unchanged and compile the handler out (verified: indicator
  string `0.7.0-cadm-dev` absent from stable ELFs, present in dev ELFs; flash
  grew ~10 KB on dev).
- Local verification (no hardware): all four PlatformIO builds succeeded
  (`RP2040` 241560 B flash / 30568 B RAM, `RP2040_cadm_dev` 251724 B / 30620 B;
  `RP2350` 230872 B / 29196 B, `RP2350_cadm_dev` 241308 B / 29236 B). Host test
  `firmware/test/host/test_cadm_protocol.cpp` (in-memory `Storage` fake) passes
  `136 checks` with `g++ -std=c++17 -Wall -Wextra -Werror
  -DCADM_PROTOCOL_ENABLE=1`; it covers CRC vectors, every `PROTOCOL.md` wire
  example, all commands, error/throttle paths, staging commit success/failure/
  rollback/boot cleanup/idle timeout/abort, and the `CAL START` state rules.
- Not done: step 6 on-hardware session (needs explicit consent; no firmware was
  flashed), interactive GUI acceptance against the dev build, and the optional
  last-run statistics/keepalive items. `DEBUG_*` flags in
  `firmware/include/config.h` remain `0`; `firmware/Stable_Firmware_RP2040/` is
  untouched.

1. **Frames and dispatch** — add a small firmware module that validates
   `CADM v1 <seq> <body> *<CRC16>` (CRC-16/CCITT-FALSE), rejects overlong lines
   with an `ERR` reply where a sequence is recoverable, and dispatches `CADM `
   lines from the existing command listener without disturbing `DBG`/`LED`.
2. **Read-only commands** — `PING`, `INFO`, `STATUS`, `CAL STATUS`,
   `CAL READ <offset> <length>` from real state (firmware version, sensor health,
   calibration loaded/size/CRC/statistics, SRAM-safe chunks).
3. **Staging manager** — `/calibration.stage` with `CAL STAGE BEGIN/WRITE/COMMIT/
   ABORT`, sequential offsets, running CRC-32, 30 s idle timeout, boot-time
   cleanup, validation before replacement, and rollback-safe swap of
   `/calibration.bin`. A failed/tampered/expired stage must leave the existing
   calibration bytes intact.
4. **Fresh calibration trigger** — `CAL START` only sets a deferred flag handled
   by the main loop (same path as the dual long button press), only in
   `RUNNING`/`RUNNING_WITHOUT_CALIBRATION` with no active calibration or stage.
5. **Firmware verification without hardware** — build both `RP2040` and `RP2350`
   PlatformIO environments with the development flag (and confirm the stable
   configuration still builds with the handler compiled out); cover frame
   parsing, error codes and staging transitions with host-side/mock tests.
6. **Hardware check (separate consent)** — flash only after explicit approval:
   send read-only queries and back up `/calibration.bin`, comparing the host
   CRC-32 against the device; test a confirmed restore and an aborted restore,
   verifying the original calibration stays in use.

**Exit criteria:** both firmware environments build; mock tests cover every
command and failure path; on-hardware backup matches and a failed restore leaves
calibration unchanged.

### Phase 2 — Host `CADM` integration and calibration workflows (simulated first, no GUI launch required for development)

**Status notes (2026-12-25):** steps 1–3 are implemented and unit/simulator
tested. Step 1+2 were committed as `0a0b060`; step 3 as `708e042`, with
capability gating, strict sidecar parsing and end-to-end simulated-serial
state-machine tests added in `0d87c64`. Interactive GUI acceptance on the
simulator was completed on 2026-12-25 and a stale-refresh-status issue found
there was fixed in `ab11a4e`. Workspace is green at 110 tests (72 core + 38
studio), `cargo clippy --workspace --all-targets -- -D warnings` and `cargo fmt
--all -- --check`. Hardware acceptance has not been run because it requires
explicit user consent and the firmware handler; no `CADM` firmware handler
exists yet. *(Update 2026-12-29: an opt-in development firmware handler now
exists in a separate build, see Phase 1; hardware acceptance still needs
explicit consent and has not run.)*

1. **Serial worker router** *(done)* — route `CADM ` lines to `ProtocolClient`
   while keeping debug-log lines and `LED` handling intact; one writer queue for
   all host-to-device lines (debug keepalive, `LED ...`, `CADM ...`); surface
   typed timeouts/errors to the UI without blocking; keep the client strictly
   single-in-flight. `CadmRequest::Read` / `Confirmed` keep mutations behind
   `begin_confirmed`; `CadmEvent` carries typed outcomes and the router never
   retries mutating requests.
2. **Simulated CADM device** *(done)* — extend the `SIMULATED` serial port to
   answer `CADM` commands (including a staged restore with failure cases) so the
   full flow can be tested without hardware or a GUI. It advertises
   `fw=0.4.0-dev` and all v1 capabilities, starts with a 36-byte calibration
   image, preserves simulation state across a simulated port reopen, and rejects
   a second `CAL START` with `busy`.
3. **Device & Calibration tab** *(done)* — read-only device/calibration status
   panel; auto read-only `INFO` → `STATUS` → `CAL STATUS` on connect; `INFO caps`
   gating for each workflow; backup downloads via `CAL READ` +
   `assemble_backup`, verifies size/CRC-32 and saves image + strict `.crc32`
   sidecar without overwriting; restore validates path/size/sidecar/CRC-32 and a
   fresh `CAL STATUS`, shows size delta/CRC equality/byte diff when cached, and
   requires an explicit checkbox confirmation dialog before
   `begin_confirmed` is used, followed by a fresh `CAL STATUS` identity re-check;
   progress, cancel (`ABORT`) and clear error reporting (including uncertain
   stage warnings on abort failure/disconnect); confirmed `CAL START` dialog.
   Mutating commands are never sent automatically on connect/startup.
4. **Acceptance** — *automated part done:* mock-transport core tests plus
   end-to-end simulated-serial studio tests (auto refresh, backup, tampered-file
   refusal, preview/diff, cancel during `WRITE` with `ABORT` leaving calibration
   intact, confirmed multi-chunk restore verified by read-back, `CAL START`
   accepted/busy, post-confirm identity mismatch). *Interactive GUI part done:*
   the `--simulate-serial` session on 2026-12-25 covered status, backup +
   overwrite refusal, tampered-file refusal, preview/diff, confirmed restore
   with read-back verification, cancel during `WRITE` with `ABORT`, and
   `CAL START` accepted/busy; one stale-status-message issue was fixed in
   `ab11a4e` and re-verified. *Pending explicit consent:* a hardware session
   after the Phase 1 firmware handler exists (query status, verified backup,
   confirmed restore, abort/tamper leaves calibration intact).
5. **Release** — bump to `0.4.0`, update `PROTOCOL.md`/README/PLAN status, tag
   `v0.4.0` and publish. *(Done 2026-12-25: workspace bumped to `0.4.0`, docs
   updated, annotated tag `v0.4.0` pushed on commit `10e6f6f`; release workflow
   run `51787491827` succeeded and published
   <https://github.com/Ast1o465/cad-mouse-mk2-software/releases/tag/v0.4.0>
   with Windows/Linux binaries and RP2040/RP2350 UF2 assets. Host release only:
   the CADM firmware handler and hardware acceptance remain pending and are not
   claimed by this release.)* *Follow-up: `v0.4.1` patch release published
   2026-12-25 with the stale-refresh-status fix `ab11a4e` and the recorded GUI
   simulator acceptance on commit `585db17`; release workflow run `51793878335`
   succeeded and published
   <https://github.com/Ast1o465/cad-mouse-mk2-software/releases/tag/v0.4.1>
   with Windows/Linux binaries and RP2040/RP2350 UF2 assets. No firmware
   changes.*

### Phase 3 — Milestone 5: host profiles, then validated firmware config

1. **Host-only profiles first** — axis mapping/remapping and per-application
   profiles stored on the PC in `cad-mouse-core` + GUI; no firmware risk.
   *Done (no firmware changes): `cad-mouse-core::profiles` + Profiles (PC) tab,
   applied to HID Monitor bars, live 3D pose trail and LED live preview; 20 new
   unit tests (workspace total 130).*
2. **Firmware `CFG` block** (same framing, advertised via `INFO caps`) — range
   checks, magic/version/CRC-32, load-time validation, fallback to factory
   defaults on corruption, factory-reset action, staged write with rollback.
   Mutating config commands need the same confirmation gate. `AXIS_LIMIT` stays
   fixed in the HID report descriptor.
3. **Acceptance:** invalid/corrupt config rejected safely, reset restores known
   behavior, stable firmware remains flashable at any time. Release `0.5.0`.

### Phase 4 — Milestone 6: optional firmware update helper

Detect the RP2040/RP2350 bootloader drive, let the user choose a `.uf2`, show
its hash, keep a backup copy of the previous firmware, require explicit
confirmation before copying, and never auto-flash on startup/connect. Release
`0.6.0`.

*Status 2026-12-27: implemented on the PC side (core `firmware_update` + studio
**Firmware Update** tab, 19 new tests, workspace total 149 at that release) with no firmware
changes and no hardware access. Automated tests run on temporary folders with
synthetic UF2 blocks; a real bootloader copy and interactive GUI inspection
remain pending explicit user go-ahead. Workspace version bumped to `0.6.0`.
Annotated tag `v0.6.0` pushed; release workflow run `52169057216` succeeded and
published
<https://github.com/Ast1o465/cad-mouse-mk2-software/releases/tag/v0.6.0> with
Windows/Linux binaries and RP2040/RP2350 UF2 assets (host release; no firmware
source changes).*

### Phase 5 — Hardening and maintenance (ongoing)

**Status notes (High review findings fixed, 2026-12-28):** six High findings from
the read-only code review were fixed in separate commits with regression tests:
worker `Drop` now drains the bounded event queue before joining (no deadlock on a
full queue in serial/HID workers, `a0d2f90`); offline LED edits are preserved
across reconnect while clean fields refresh, and Wake/Sleep fade editing/preview
matches firmware `fade_on`/`fade_off` (`b220326`); calibration `WriteFailed`
during `BEGIN`/`CAL START` and uncertain `COMMIT` outcomes report unknown status,
invalidate stale calibration cache and refresh status instead of claiming the old
calibration remains (`4b2730d`); duplicating a profile clears copied application
patterns so the store stays valid (`4a89f48`); replay CSV loading and recorder
stop/shutdown are asynchronous with core CSV limits (64 MiB file, 1,000,000 rows,
64 KiB raw line) (`0b5b51c`). Workspace was green at 166 tests (102 core + 64
studio) after the High fixes.

**Status notes (Medium/Low review findings fixed, 2026-12-28):** the update
helper now validates UF2 family vs bootloader chip, re-checks drive identity
before writing, refuses a backup folder inside the bootloader drive, streams
previous-firmware backups with a 16 MiB cap and partial cleanup, runs
scan/inspect/plan on background workers and reports worker disconnects
(`91efb7a`); CADM rejects replies arriving at/after `deadline_ms` as late
(timeout) and clears the pending slot on a device-sent `Command` frame
(`cf7b093`); profiles clamp generated names to 64 characters, track the active
profile across case-insensitive renames, clear stale foreground detection,
save with a unique `create_new` temp file plus sync and refuse files over
1 MiB (`d7f3040`); calibration backups use `create_new` for image and sidecar
(failed sidecar write removes the image and partial sidecar) and bound image
and sidecar reads (`f657445`); CSV loading rejects backwards timestamps and
`raw_line`/`kind` mismatches, replay shortens gaps over 2 s, and window
statistics use scaled summation so extreme finite values stay finite
(`57e0e3e`); HID worker loss is reported with a restart action and duplicate
Connect requests are ignored while opening (`7eceed2`). CI workflow
`.github/workflows/ci.yml` runs fmt, clippy `-D warnings` and workspace tests on
Windows and Linux. Workspace is green at 185 tests (110 core + 75 studio).

**Status notes (host-side `CFG` block model, Phase 3 step 2 host side, 2027-01-01):**
done without firmware changes, flashing or GUI launch. `cad-mouse-core::proto_cfg`
implements the validated version 1 `/config.bin` layout (magic `CMCF`, version,
length, CRC-32, f32/u32 range checks, axis permutation/invert mask, factory
defaults matching `config.h`), staged write planning, chunked backup requests and
verified backup assembly, with a mock-device backup/write/reject/reset test.
`proto` adds `CFG STATUS`, `CFG READ`, `CFG RESET`, `CFG STAGE BEGIN/WRITE/COMMIT/ABORT`,
the `no_config`/`invalid_config` error codes and `MAX_STAGED_CONFIG_BYTES=256`;
`proto_client` adds typed `CfgStatusReply`/`CfgReadReply` parsers and `CfgSource`;
the simulated serial device advertises `cfg` and implements the flow with
commit-time block validation and reset. All config mutations require the
confirmation gate. Workspace is green at 193 tests (117 core + 76 studio), fmt and
clippy `-D warnings` clean. The firmware `CFG` handler and a GUI tab remain
pending (firmware work requires explicit consent).

**Status notes (patch release `v0.6.1`, 2026-12-29):** the new CI workflow passed on
its first run (run `52283215108`, Windows and Ubuntu jobs green). Workspace version
bumped to `0.6.1` so published binaries include every High and Medium/Low review
fix since `v0.6.0`; no behavior or firmware changes, no tag-time test additions.
Annotated tag `v0.6.1` pushed; release workflow run `52595350763` succeeded and
published
<https://github.com/Ast1o465/cad-mouse-mk2-software/releases/tag/v0.6.1> with
Windows/Linux binaries and RP2040/RP2350 UF2 assets (the stable `RP2040`/`RP2350`
firmware build, unchanged from `v0.6.0`). CI on the branch and tag also passed
(runs `52595328959` and `52595350438`).

- Longer soak runs of the serial debug stream, LED live feed and CADM exchanges
  to confirm bounded memory and no timing stalls on the device.
- Keep README, `software/PROTOCOL.md`, `software/README.md`, `NOTICE.md` and this
  plan in sync with every feature commit.

### Immediate work queue

1. Phase 0 and `v0.3.0` are complete; Phase 2 steps 1–3 (serial worker router,
   simulated CADM device, Device & Calibration tab), automated simulator tests,
   and the interactive GUI acceptance on `--simulate-serial` are complete. Host
   releases `v0.4.0` and the `v0.4.1` patch (stale-refresh-status fix) are
   published:
   <https://github.com/Ast1o465/cad-mouse-mk2-software/releases/tag/v0.4.0>,
   <https://github.com/Ast1o465/cad-mouse-mk2-software/releases/tag/v0.4.1>.
2. Phase 3 step 1 (host-only profiles: axis remap + per-application rules stored
   on the PC, Profiles (PC) tab) and Phase 4 (optional UF2 update helper:
   core `firmware_update` + Firmware Update tab, release `0.6.0` version bump)
   are done on 2026-12-27 with no firmware changes, no hardware access and no
   GUI launch required for the automated checks; the workspace builds clean
   with 185 tests (110 core + 75 studio) after the High and Medium/Low review
   fixes, clippy `-D warnings` and fmt `--check`. Release `v0.6.0` was published
   (<https://github.com/Ast1o465/cad-mouse-mk2-software/releases/tag/v0.6.0>),
   followed by the host-only patch release `v0.6.1`
   (<https://github.com/Ast1o465/cad-mouse-mk2-software/releases/tag/v0.6.1>)
   that ships the review fixes. Neither tab has yet been interactively inspected
   under `--simulate`, and no real bootloader drive was written.
3. Phase 1 steps 1–5 (`CADM v1` firmware handler behind `CADM_PROTOCOL_ENABLE`,
   development-only `RP2040_cadm_dev` / `RP2350_cadm_dev` PlatformIO environments,
   stable builds unchanged, host-side mock tests) are implemented and verified
   locally without hardware as of 2026-12-29 (see Phase 1 status notes). Nothing
   has been flashed. The remaining Phase 1 step 6 hardware session (read-only
   status, verified backup, confirmed restore, abort/tamper leaves calibration
   intact) requires explicit user consent, as do the firmware side of Phase 3
   step 2 (`CFG` block; host model and simulated device are done, release
   `0.5.0`), Phase 5 soak hardening, and interactive acceptance of the Profiles
   and Firmware Update tabs.
