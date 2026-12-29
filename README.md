# CAD Mouse MK2 — Custom Firmware & CAD Mouse Studio

> [!IMPORTANT]
> # **THIS PROJECT USES `TLI493D-A1B6` SENSORS — NOT `TLI493D-A2B6`!**
> **Make sure your PCB / build uses Infineon `TLI493D-A1B6` 3D magnetic sensors (NOT `TLI493D-A2B6`).**  
> Firmware builds and sensor temperature/magnetic reading configuration in this repository target **`TLI493D-A1B6`**.

Fork of [`sb-ocr/cad-mouse-mk2`](https://github.com/sb-ocr/cad-mouse-mk2) combining an adapted EKF firmware (based on [`maximweb/cad-mouse-mk2`](https://github.com/maximweb/cad-mouse-mk2)) with **CAD Mouse Studio** — a native Rust (`eframe`/`egui`) companion app for HID/Serial device detection, live 6DoF diagnostics, statistics, and CSV recording/replay.

> **Attribution & Fork Notice**
> - **Original Hardware & Base Project:** Salim Benbouziyane — [`sb-ocr/cad-mouse-mk2`](https://github.com/sb-ocr/cad-mouse-mk2) (**CC BY-NC-SA 4.0**)
> - **EKF Firmware Base:** [`maximweb/cad-mouse-mk2`](https://github.com/maximweb/cad-mouse-mk2) (including EKF/HID/LED PRs by `pfrazer` preserved in git history)
> - **Firmware Adaptations & Companion App:** Modified `firmware/` for runtime telemetry integration and built `software/` (**CAD Mouse Studio**) in Rust.
> - **Full list of modified files:** [`NOTICE.md`](NOTICE.md)

---

## Repository Structure

| Path | Status | Description |
| :--- | :--- | :--- |
| `bom/` | Upstream | Original Bill of Materials from `sb-ocr/cad-mouse-mk2` |
| `enclosure/` | Upstream | Original Fusion 360, STEP, and STL files (spring & shell) |
| `pcbs/` | Upstream | Original PCB sources, BOM, Gerber, and PnP files |
| `firmware/` | **Modified** | EKF dual-core RP2040/RP2350 firmware (**`TLI493D-A1B6`**) with opt-in `DBG ON/OFF/PING` runtime stream, runtime-configurable LED controller and an opt-in `CADM v1` development build (`RP2040_cadm_dev`/`RP2350_cadm_dev`; stable builds unchanged) |
| `software/` | **New (Rust)** | **CAD Mouse Studio** workspace (`cad-mouse-core` + `cad-mouse-studio`): HID monitor, serial diagnostics, CSV replay, LED Lighting Studio, Device & Calibration (`CADM v1` host workflows), 3D pose view & session analysis, host-only input profiles, optional confirmed UF2 firmware update helper |
| `NOTICE.md` | **New** | Attribution, upstream credits, and list of modified files |
| `LICENSE` | Upstream | **CC BY-NC-SA 4.0** license (preserved intact) |

---

## Features — CAD Mouse Studio (`software/`)

Written as a two-crate Rust workspace:
- **`cad-mouse-core`** — hardware-independent HID/log parsers, CSV recording format, pose-session extraction/summary/report helpers, statistics helpers, host-only profile/axis-remap model, and the `CADM v1` frame/client/calibration models (unit-testable without a mouse).
- **`cad-mouse-studio`** — native desktop GUI built with `eframe`/`egui`.

### 1. HID Monitor (Read-Only)
- **Automatic Device Detection:** Scans for Generic Desktop / Multi-axis Controller devices (`usage page 0x0001`, `usage 0x0008`) regardless of VID/PID, and verifies that the report descriptor defines report IDs `0x01` and `0x03`.
- **Smart Auto-Connect:** Automatically connects when exactly one verified device is detected; otherwise lets you choose manually or refresh.
- **Live Telemetry:** Displays all 6 axes (`X, Y, Z, RX, RY, RZ`, full bar = `±350`), button states, report rates, counters, and raw report bytes in a background thread.
- **Resilient Handling:** Treats idle silence as normal (reports sent on change) and survives unplug/replug without crashing.

### 2. Serial & Graphs Diagnostics
- **USB Serial Stream (`115200` baud):** Lists ports with USB descriptions/VID:PID, buffers incoming lines cleanly across USB packet boundaries.
- **Live Plots:** Raw sensor readings, integrated **`TLI493D-A1B6`** temperatures (°C), estimated position, orientation, velocity, and angular velocity.
- **Window Statistics:** Computes mean, standard deviation, peak-to-peak range, and drift over selectable **5 s / 10 s / 30 s** windows.
- **CSV Recording & Replay:** Logs every line to `recordings/` (`time_s,kind,v0..v11,raw_line`) and replays recorded CSV files with pause/resume.

### 3. LED Lighting Studio (Backlight Control)
- **Live Ring Preview (D1–D8):** clickable ring that mirrors the real mouse LEDs in real time. When connected, the firmware streams `LED LIVE` pixels at ~20 Hz (`LED WATCH ON`); if the feed stops for more than 500 ms the ring falls back to the built-in simulator (works offline too).
- **Per-Action Animations:** configure every mouse action (Boot, Sensor error, Calibrating, Running uncalibrated, calibration events, left/right/dual-button, Wake, Sleep) — enabled toggle, mode (Solid, Blinking, Pulse, Spinner, Rainbow, Wave, Per-LED Custom, Off), spinner submode (single / comet tail / full ring), direction, color, timing, repeats and brightness override; preview on the ring or test on the mouse.
- **Per-LED Control (D1–D8):** enable, color and brightness for each LED, custom per-LED base layer, ring tools (copy to all, rainbow spread, gradient, rotate, mirror, all on/off).
- **Input Glow Tuning:** enable, color, min/max brightness, sensitivity and Z / RZ axes; simulate with a live HID mouse or manual `X, Y, Z, RX, RY, RZ` sliders.
- **Base Mode & Power Transitions:** global enable, mode, colors, global brightness, step timing and wake/sleep fade durations.
- **Profiles & Persistence:** JSON import/export, Live apply, Read from Mouse, Apply Now, Save to Flash (`/led_config.bin`), Reload Flash, Reset Defaults and a confirmed Factory Reset. Until you save, the ring behaves exactly like the default firmware.

### 4. Device & Calibration (`CADM v1` host workflows)
- **Read-Only Device Status:** connecting automatically reads `INFO`, `STATUS` and `CAL STATUS` over checksummed `CADM v1` frames, showing firmware/board/capabilities, state, calibration load, sensor health and stored calibration presence/size/CRC-32. Nothing is mutated on connect or startup.
- **Capability Gating:** backup requires `cal_status` + `cal_read`, restore preview requires `cal_status`, confirmed restore also requires `cal_stage`, and fresh calibration requires `cal_start`; unsupported controls stay disabled with an explanation.
- **Verified Backup:** reads `/calibration.bin` in chunks, verifies size and CRC-32 against `CAL STATUS`, and saves the image plus a strict `.crc32` sidecar (`CRC32 <8 uppercase hex>`) without overwriting existing files.
- **Safe Restore:** validates file size and sidecar CRC-32 locally, compares against a fresh `CAL STATUS` (size delta, CRC-32 equality and byte diff when current bytes are cached), requires an explicit checkbox confirmation, re-checks device identity, then sends `CAL STAGE BEGIN/WRITE/COMMIT`; cancel or failure sends `CAL STAGE ABORT` and clear warnings cover uncertain stage state after a disconnect.
- **Fresh Calibration:** sends `CAL START` only after a separate confirmation dialog and reports accepted, busy or unknown outcomes distinctly.
- **Firmware Status:** the `CADM v1` handler is implemented only as an opt-in development firmware build (`pio run -e RP2040_cadm_dev` / `-e RP2350_cadm_dev`, behind `CADM_PROTOCOL_ENABLE=1`); the stable `RP2040`/`RP2350` builds still compile it out, nothing has been flashed, and no hardware has run the protocol yet. Real hardware running the stable firmware will not answer these queries; the host side, simulated device and UI are fully testable with `--simulate` / `--simulate-serial`.

### 5. 3D Pose View & Session Analysis
- **Live 3D Pose Indicator:** lightweight 3D body with X/Y/Z and RX/RY/RZ axes driven by live HID report `0x01` (normalized to `±350`, rotation shown at ±45°), with an orbit camera (drag to rotate, double-click to reset) and a live position trail.
- **Session Replay & Side-by-Side Comparison:** loads one or two recorded serial CSV sessions (Session A / Session B) and replays them with a shared timeline (play/pause, restart, 0.5×/1×/2× speed, seek slider). Each session gets its own 3D view with trail; works fully offline without a mouse connected.
- **Selected-Axis Plots & Summary:** time plots for any combination of X/Y/Z/RX/RY/RZ with a playback cursor, per-session summary tables (min, max, peak-to-peak, mean, RMS, noise) and a `B − A` comparison table.
- **Report Export:** writes a Markdown summary report (per-channel min/max/noise/RMS plus optional `B − A` comparison) to `recordings/session_report.md` by default.
- **Headless Report Mode:** `cad-mouse-studio --report <session.csv> [--compare <session_b.csv>] [--out <report.md>]` generates the same report without opening a window or touching any device (prints to stdout unless `--out` is given); `--help` lists all options.

### 6. Host-Only Input Profiles (PC-side, no firmware changes)
- **Axis Remapping:** per-profile mapping of the six HID axes (swap/route sources as a permutation, invert any output axis) with a live raw-vs-mapped readout.
- **Per-Application Profiles:** JSON store on the PC (`profiles.json`) with case-insensitive wildcard rules (`*`, `?`, executable name such as `blender.exe` or `*.exe`). Profiles are checked in list order; the first match wins when auto-switch is enabled, otherwise the manually selected profile applies; with no profile the identity mapping is used.
- **Scope:** remapping only affects how the studio interprets live HID axes (HID Monitor bars, live 3D pose trail, LED live preview). Raw HID reports, recorded/replayed CSV sessions and the mouse firmware are never modified; the on-device `CFG` block is still planned.
- **Editor:** create/duplicate/delete/reorder profiles, edit name, application patterns, source/invert per axis, presets, save/reload to disk; an invalid store (duplicate names or patterns, bad names, wrong schema) is rejected before writing.

### 7. Optional Firmware Update Helper (UF2, confirmation-gated)
- **Bootloader Drive Discovery:** manual scan for mounted RP2040/RP2350 UF2 bootloader drives (directories with `INFO_UF2.TXT`); nothing is scanned or flashed on startup/connect.
- **UF2 Validation & Metadata:** checks the UF2 block structure, contiguous block numbering and RP2040/RP2350 family ID, then shows size, block count, target range, CRC-32 and SHA-256 before anything is written.
- **Previous Firmware Backup:** optionally pick the previously flashed `.uf2`; it is copied to a PC backup folder first without ever overwriting existing backups, and a backup failure aborts the update before the drive is touched.
- **Explicit Confirmation:** the user prepares a plan, reviews the destination and ticks a confirmation checkbox; only then does a background worker copy the UF2 in chunks with progress and a timestamped log. On failure a partial destination file is removed; no auto-flash, ever.
- **No hardware needed for tests:** UF2 parsing, backup, plan and copy flows are covered by automated tests on temporary folders with synthetic UF2 blocks.

### 8. Hardware-Free Simulation
You can test the full UI, graphs, statistics, CSV replay, Device & Calibration workflows, 3D pose view & session analysis, host-only profiles and the LED Lighting Studio without plugging in a mouse. The simulated serial port includes both the simulated LED firmware with live pixel feed and a simulated `CADM v1` device (36-byte calibration image, staged restores and `CAL START` emulation):
```bash
cd software
cargo run -p cad-mouse-studio -- --simulate          # simulate both HID and serial
cargo run -p cad-mouse-studio -- --simulate-serial   # simulate serial only (real HID)
```

---

## Firmware & Runtime Debug Protocol (`firmware/`)

> **SENSOR REQUIREMENT:** **Uses `TLI493D-A1B6` — NOT `TLI493D-A2B6`.**

The firmware reads the three **`TLI493D-A1B6`** magnetic sensors, estimates full 6DoF pose using a dipole physics model and Extended Kalman Filter (EKF) across both MCU cores, supports persistent calibration, and runs on both **RP2040** and **RP2350**.

See [`firmware/README.md`](firmware/README.md) for implementation details, tuning guidance, and LED status codes.

### Runtime Serial Protocol (`DEBUG_STREAM_ENABLE 1`)
All compile-time `DEBUG_*` switches in `firmware/include/config.h` remain `0`. Instead, the firmware exposes an opt-in, non-blocking ASCII command listener on USB serial (`115200` baud, newline-terminated):

| Command | Effect |
| :--- | :--- |
| `DBG ON` | Enables ~20 Hz streaming (also refreshes keepalive). Replies `Debug stream: ON`. |
| `DBG OFF` | Stops streaming. Replies `Debug stream: OFF`. |
| `DBG PING` | Refreshes the 3 s host keepalive without changing state. |
| `LED INFO` / `LED GET` | Protocol info and full LED configuration snapshot (`LED CFG/PIX/ACT ... LED END`). |
| `LED SET ...`, `LED PIX ...`, `LED ALL ...`, `LED ACT ...` | Set global lighting, one LED (D1–D8), all LEDs, or one action animation. |
| `LED TEST <id>`, `LED PREVIEW ...` | Trigger an action or preview an animation on the real ring. |
| `LED SAVE` / `LED LOAD` / `LED RESET` / `LED FACTORY` | Persist, reload, reset to defaults or erase `/led_config.bin`. |
| `LED WATCH ON` / `LED WATCH OFF` | Enable/disable ~20 Hz live pixel telemetry (`LED LIVE <8 hex RGB>`). |

While enabled and in `RUNNING` state, every ~50 ms the firmware outputs:
- `Raw Sensor Data:`
- `Sensor Temperatures (C):`
- `Estimated State:` (position, orientation, velocity, angular velocity)
- `LED LIVE ...` (when `LED WATCH ON` and the stream is active)

The LED command set uses strict single-space tokenization, exact field counts, `0/1` booleans and 1–6 hex-digit colors; full syntax and ranges are documented in [`software/README.md`](software/README.md#led-serial-protocol-v1).

**Safety defaults:**
- The app sends `DBG ON` every 500 ms as a keepalive; if the host goes silent for **3 s**, streaming stops automatically (`Debug stream: OFF (host timeout)`) and the LED watch is disabled.
- Existing HID reports, button behavior, calibration logic, and saved calibration data remain unchanged. LED settings only change when sent with `LED SET/PIX/ALL/ACT/...` and are only persisted to flash with an explicit `LED SAVE`.
- Nothing is flashed automatically by CAD Mouse Studio.

### Versioned Device Protocol (`CADM v1`, host + GUI implemented; opt-in dev firmware handler implemented, hardware testing pending)
The protocol layer for calibration/status operations is `CADM v1` — checksummed ASCII frames (`CADM v1 <seq> <body> *<CRC16>`) with read-only queries (`PING`, `INFO`, `STATUS`, `CAL STATUS`, `CAL READ`) and confirmation-gated mutating commands (`CAL START`, staged `CAL STAGE BEGIN/WRITE/COMMIT/ABORT` restore). The full specification, wire examples, host integration and `.crc32` sidecar format are in [`software/PROTOCOL.md`](software/PROTOCOL.md).

The host side is implemented in `cad-mouse-core::proto`, `proto_client` and `proto_calibration` (frame/command model, single-in-flight request/reply client with 500 ms timeout and explicit mutation gate, CRC-32, chunked backup verification and restore planning) plus the serial worker's `CadmRouter` (routes `CADM ` lines, unified debug/LED/CADM TX queue, typed events) and the **Device & Calibration** tab (auto read-only status on connect, `INFO caps` gating, verified backup with sidecar, restore validation/preview/diff, explicit checkbox confirmation, post-confirm identity re-check, staged restore with cancel/`ABORT`, disconnect warnings and confirmed `CAL START`). A simulated `CADM v1` device is available with `--simulate` / `--simulate-serial`.

**Firmware support:** the device-side handler lives in `firmware/lib/cadm_protocol/` behind `CADM_PROTOCOL_ENABLE` (default `0`). It is built only by the development environments `RP2040_cadm_dev` / `RP2350_cadm_dev` and covered by host-side mock tests (`firmware/test/host/test_cadm_protocol.cpp`, 136 checks); the stable `RP2040`/`RP2350` builds compile it out and `firmware/Stable_Firmware_RP2040/` is untouched. **No CADM-enabled firmware has been flashed and no hardware has run the protocol yet**; flashing and on-hardware verification happen only with explicit consent, and connecting/starting the app never sends mutating commands automatically.

---

## Getting Started

### Prebuilt Downloads (Releases)
Automated GitHub Actions releases include:
- `cad-mouse-studio-windows-x86_64.exe` — Windows app
- `cad-mouse-studio-linux-x86_64` — Linux app (`chmod +x` before running)
- `cad-mouse-mk2-rp2040-tli493d-a1b6.uf2` — RP2040 firmware (**`TLI493D-A1B6`**)
- `cad-mouse-mk2-rp2350-tli493d-a1b6.uf2` — RP2350 firmware (**`TLI493D-A1B6`**)

### Build Firmware (PlatformIO)
```bash
pio run -e RP2040    # or: pio run -e RP2350 (stable; CADM handler compiled out)
pio run -e RP2040_cadm_dev    # or: pio run -e RP2350_cadm_dev (opt-in CADM v1 dev build)
```
Flash the resulting `.uf2` manually only when ready to use the development build;
nothing is flashed automatically. The CADM host-side handler test is documented in
[`firmware/README.md`](firmware/README.md#platformio-environments).

### Build & Run CAD Mouse Studio
**Requirements (Windows):**
- Rust stable toolchain (`stable-x86_64-pc-windows-gnu`) via `rustup`
- MSYS2 UCRT64 `gcc` on `PATH` (e.g. `C:\msys64\ucrt64\bin`)

**Requirements (Linux):**
- Rust stable toolchain plus system packages: `pkg-config libudev-dev libusb-1.0-0-dev libxkbcommon-dev libxkbcommon-x11-dev libwayland-dev libx11-dev libxcb-randr0-dev libxcb-shape0-dev libxcb-xfixes0-dev libgl1-mesa-dev libegl1-mesa-dev`
- `eframe` is built with both the `x11` and `wayland` window backends, so the binary works on X11 and Wayland desktops.

```bash
cd software
cargo build --workspace
cargo run -p cad-mouse-studio
```

**Checks & Tests:**
```bash
cargo test --workspace
cargo fmt --all -- --check
cargo clippy --workspace --all-targets
```

For full software documentation and roadmap milestones, see [`software/README.md`](software/README.md) and [`software/PLAN.md`](software/PLAN.md).

---

## Original Hardware & Build Instructions

- **Build video:** [CAD Mouse MK2 on YouTube](https://youtu.be/62xlzGs8LXA)
- **Step-by-step guide:** [Instructables — CAD Mouse MK2](https://www.instructables.com/CAD-Mouse-MK2-a-6DoF-Space-Mouse-Using-Magnets)

> ⚠️ *Upstream note:* Several community comments have raised concerns about the long-term durability of the PETG spring; a knob/spring revision may be needed if it wears over time.

---

## License

This repository follows the original **Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International (CC BY-NC-SA 4.0)** license — see [`LICENSE`](LICENSE).

[![CC BY-NC-SA 4.0](https://i.creativecommons.org/l/by-nc-sa/4.0/88x31.png)](http://creativecommons.org/licenses/by-nc-sa/4.0/)

All upstream credits and modification details are tracked in [`NOTICE.md`](NOTICE.md).