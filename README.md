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
| `firmware/` | **Modified** | EKF dual-core RP2040/RP2350 firmware (**`TLI493D-A1B6`**) with opt-in `DBG ON/OFF/PING` runtime stream and runtime-configurable LED controller |
| `software/` | **New (Rust)** | **CAD Mouse Studio** workspace (`cad-mouse-core` + `cad-mouse-studio`): HID monitor, serial diagnostics, CSV replay, LED Lighting Studio, 3D pose view & session analysis |
| `NOTICE.md` | **New** | Attribution, upstream credits, and list of modified files |
| `LICENSE` | Upstream | **CC BY-NC-SA 4.0** license (preserved intact) |

---

## Features — CAD Mouse Studio (`software/`)

Written as a two-crate Rust workspace:
- **`cad-mouse-core`** — hardware-independent HID/log parsers, CSV recording format, pose-session extraction/summary/report helpers, and statistics helpers (unit-testable without a mouse).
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

### 4. 3D Pose View & Session Analysis
- **Live 3D Pose Indicator:** lightweight 3D body with X/Y/Z and RX/RY/RZ axes driven by live HID report `0x01` (normalized to `±350`, rotation shown at ±45°), with an orbit camera (drag to rotate, double-click to reset) and a live position trail.
- **Session Replay & Side-by-Side Comparison:** loads one or two recorded serial CSV sessions (Session A / Session B) and replays them with a shared timeline (play/pause, restart, 0.5×/1×/2× speed, seek slider). Each session gets its own 3D view with trail; works fully offline without a mouse connected.
- **Selected-Axis Plots & Summary:** time plots for any combination of X/Y/Z/RX/RY/RZ with a playback cursor, per-session summary tables (min, max, peak-to-peak, mean, RMS, noise) and a `B − A` comparison table.
- **Report Export:** writes a Markdown summary report (per-channel min/max/noise/RMS plus optional `B − A` comparison) to `recordings/session_report.md` by default.
- **Headless Report Mode:** `cad-mouse-studio --report <session.csv> [--compare <session_b.csv>] [--out <report.md>]` generates the same report without opening a window or touching any device (prints to stdout unless `--out` is given); `--help` lists all options.

### 5. Hardware-Free Simulation
You can test the full UI, graphs, statistics, CSV replay, 3D pose view & session analysis and the LED Lighting Studio (including the simulated LED firmware with live pixel feed) without plugging in a mouse:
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

### Versioned Device Protocol (`CADM v1`, design + host model)
The next protocol layer for calibration/status operations is `CADM v1` — checksummed ASCII frames (`CADM v1 <seq> <body> *<CRC16>`) with read-only queries (`PING`, `INFO`, `STATUS`, `CAL STATUS`, `CAL READ`) and confirmation-gated mutating commands (`CAL START`, staged `CAL STAGE BEGIN/WRITE/COMMIT/ABORT` restore). The full specification and wire examples are in [`software/PROTOCOL.md`](software/PROTOCOL.md); the host-side frame/command model, request/reply client state machine and calibration backup/restore planning/verification helpers (sequence matching, timeouts, explicit mutation gate, mock-transport tests) are implemented in `cad-mouse-core::proto`, `proto_client` and `proto_calibration`. **Firmware support is not implemented yet** — no CADM handler has been built or flashed, the stable firmware is untouched, and nothing in the app sends CADM commands automatically.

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
pio run -e RP2040    # or: pio run -e RP2350
```
Flash the resulting `.uf2` manually only when ready to use the development build.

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