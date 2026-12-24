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
| `firmware/` | **Modified** | EKF dual-core RP2040/RP2350 firmware (**`TLI493D-A1B6`**) with opt-in `DBG ON/OFF/PING` runtime stream |
| `software/` | **New (Rust)** | **CAD Mouse Studio** workspace (`cad-mouse-core` + `cad-mouse-studio`) |
| `NOTICE.md` | **New** | Attribution, upstream credits, and list of modified files |
| `LICENSE` | Upstream | **CC BY-NC-SA 4.0** license (preserved intact) |

---

## Features — CAD Mouse Studio (`software/`)

Written as a two-crate Rust workspace:
- **`cad-mouse-core`** — hardware-independent HID/log parsers, CSV recording format, and statistics helpers (unit-testable without a mouse).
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

### 3. Hardware-Free Simulation
You can test the full UI, graphs, statistics, and CSV replay without plugging in a mouse:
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

While enabled and in `RUNNING` state, every ~50 ms the firmware outputs:
- `Raw Sensor Data:`
- `Sensor Temperatures (C):`
- `Estimated State:` (position, orientation, velocity, angular velocity)

**Safety defaults:**
- The app sends `DBG ON` every 500 ms as a keepalive; if the host goes silent for **3 s**, streaming stops automatically (`Debug stream: OFF (host timeout)`).
- Existing HID reports, button behavior, calibration logic, and saved calibration data remain unchanged.
- Nothing is flashed automatically by CAD Mouse Studio.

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