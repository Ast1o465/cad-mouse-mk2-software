# CAD Mouse MK2 — PC Software

Rust workspace for **CAD Mouse Studio**, a companion diagnostics and configuration
application for the CAD Mouse MK2.

> **Status:** Milestones 1 (read-only HID monitor) and 2 (serial diagnostics, live
> graphs, window statistics, CSV recording/replay) are implemented. Later milestones
> are planned in [`PLAN.md`](./PLAN.md).

## Workspace layout

```text
software/
├── Cargo.toml                     # workspace manifest and shared dependencies
├── PLAN.md                        # phased development plan and acceptance criteria
└── crates/
    ├── cad-mouse-core/            # hardware-independent protocol and data helpers
    └── cad-mouse-studio/          # native desktop application (eframe/egui)
```

`cad-mouse-core` contains no GUI and no hardware I/O, so report parsers, log parsers,
CSV formats and statistical helpers can be unit-tested without a connected mouse.

## Requirements

- Rust stable toolchain, installed with `rustup`:
  - toolchain: `stable-x86_64-pc-windows-gnu`
  - components: `rustc`, `cargo`, `rustfmt`, `clippy` (included in the default profile)
- A C compiler/linker on `PATH` for the GNU toolchain: MSYS2 UCRT64 `gcc` is used on
  this machine (`C:\msys64\ucrt64\bin`).
- The mouse running the current firmware for any hardware-related milestone.

Check the installation from a new terminal:

```powershell
rustc --version
cargo --version
```

If `cargo` is not found immediately after installation, open a new terminal or add
`%USERPROFILE%\.cargo\bin` to `PATH`.

## Build and run

```powershell
cd software
cargo build --workspace
cargo run -p cad-mouse-studio
```

The HID monitor:

- lists Generic Desktop / Multi-axis Controller devices (`usage page 0x0001`,
  `usage 0x0008`) regardless of VID/PID and verifies that the report descriptor
  defines report IDs `0x01` and `0x03`;
- auto-connects when exactly one verified device is present; otherwise select a device
  and press **Connect**, or **Refresh** after plugging the mouse in;
- reads reports in a background thread and shows all six axes (`X, Y, Z, RX, RY, RZ`)
  as numbers and bars (full bar = `±350`), button states, report rates, counters and a
  scrolling log of raw report bytes;
- treats "no reports while idle" as normal (the firmware sends axes reports on change);
- keeps running if the device is unplugged, shows the read error and lets you press
  **Refresh** and **Connect** again after replugging.

The **Serial & Graphs** tab:

- lists serial ports (USB descriptions and VID/PID when available) and connects at
  `115200` baud in a background thread; incoming bytes are buffered until complete
  lines arrive, so USB packet boundaries are irrelevant;
- parses the firmware debug log lines (`Raw Sensor Data`, `Sensor Temperatures (C)`,
  `Estimated State`, `Position`, `Orientation`, `Velocity`, `Angular Velocity`,
  runtime `Debug stream: ON/OFF` acknowledgements and calibration summary lines) and
  shows live plots for raw sensors, sensor temperatures, position, orientation,
  velocity and angular velocity;
- starts/stops the firmware debug stream from the **Start debug stream** /
  **Stop debug stream** button in the app: on connect the app sends `DBG ON` over the
  serial port and repeats it every 500 ms as a keepalive (the firmware stops streaming
  itself if the host is silent for 3 s); **Stop** sends `DBG OFF`. The firmware only
  streams while the mouse is in its RUNNING state, at ~20 Hz (raw sensors,
  temperatures of the three hall sensors and estimated state), using a non-blocking
  send buffer so the control loop and calibration are not disturbed;
- computes window statistics (mean, standard deviation, peak-to-peak range and drift)
  for the selected 5/10/30 s window;
- records every received line to a streaming CSV (`time_s,kind,v0..v11,raw_line` under
  `recordings/` by default) and loads recorded CSV files back for timed replay with
  pause/resume;
- shows a clear hint when connected but no sample lines arrive (for example if the
  board still runs an older firmware without the `DBG ON/OFF` runtime stream; all
  compile-time `DEBUG_*` switches in `firmware/include/config.h` remain `0`).

To try the UI without hardware, run the scripted simulation (clearly marked in the
window, no HID or serial device is opened):

```powershell
cargo run -p cad-mouse-studio -- --simulate
```

`--simulate` simulates both HID and serial; `--simulate-serial` simulates only the
serial debug stream and opens the Serial & Graphs tab while still using real HID.
The serial simulation emits firmware-format lines (raw sensors, sensor temperatures,
estimated pose lines and calibration summary) after the debug stream is started, so
graphs, statistics and CSV recording/replay can be verified without hardware.

## Firmware runtime debug stream

The development firmware in `firmware/` has `DEBUG_STREAM_ENABLE 1` in
`firmware/include/config.h` (compile-time `DEBUG_*` switches stay `0`). It listens on
the USB serial port for newline-terminated ASCII commands:

| Command | Effect |
| --- | --- |
| `DBG ON` | Enable streaming (also refreshes the host keepalive). Acknowledged once with `Debug stream: ON`. |
| `DBG OFF` | Disable streaming. Acknowledged with `Debug stream: OFF`. |
| `DBG PING` | Refresh the host keepalive without changing state. |

While enabled and in RUNNING, every 50 ms the firmware prints a `Raw Sensor Data:`
line, a `Sensor Temperatures (C):` line (degrees Celsius from each TLx493D-A1B6's
integrated temperature channel) and an `Estimated State:` block. If no `DBG ON`/`DBG
PING` arrives for 3 s, the firmware stops streaming by itself and prints
`Debug stream: OFF (host timeout)`. Button press/release lines are forwarded as log
lines too. To use this on the mouse, build with PlatformIO
(`pio run -e RP2040` or `-e RP2350`) and flash the resulting `.uf2` only with explicit
consent; `firmware/Stable_Firmware_RP2040/` is untouched.

Other useful commands:

```powershell
cargo test --workspace
cargo fmt --all -- --check
cargo clippy --workspace --all-targets
```

## Safety rules

- The saved `firmware/Stable_Firmware_RP2040/` build is never modified by this
  workspace, and nothing is flashed automatically.
- The only firmware change for the serial debug stream is the opt-in runtime
  `DBG ON/OFF` listener in `firmware/` (compile-time `DEBUG_*` switches stay `0`); it
  is a development build and must be flashed only with explicit user consent.
- Existing HID reports, button behavior, calibration logic and saved calibration data
  remain unchanged.
- Any future calibration, configuration or firmware-update feature must be explicit,
  versioned and confirmed by the user before it changes data on the board.
