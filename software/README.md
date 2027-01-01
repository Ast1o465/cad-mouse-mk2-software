# CAD Mouse MK2 — PC Software

Rust workspace for **CAD Mouse Studio**, a companion diagnostics and configuration
application for the CAD Mouse MK2.

> **Status:** Milestones 1 (read-only HID monitor), 2 (serial diagnostics, live
> graphs, window statistics, CSV recording/replay), the **LED Lighting Studio**
> (per-LED and per-action backlight control with live ring preview) and
> **Milestone 3 — 3D pose view & session analysis** are implemented.
> The host side of the `CADM v1` device protocol is implemented as well: core
> framing/client/calibration helpers, serial worker router, simulated CADM device
> and the **Device & Calibration** tab with verified backup and confirmation-gated
> restore / fresh calibration. The protocol is specified in
> [`PROTOCOL.md`](./PROTOCOL.md). Host-only input profiles (PC-side axis remap and
> per-application rules, no firmware changes) are implemented in the
> **Profiles (PC)** tab, and the optional confirmation-gated **Firmware Update**
> tab (UF2 validation, bootloader drive scan, previous-firmware backup, chunked
> copy with progress/log) is implemented. The `CADM v1` firmware handler is
> implemented as an opt-in development build (`firmware/lib/cadm_protocol/`,
> `CADM_PROTOCOL_ENABLE=1`, `RP2040_cadm_dev` / `RP2350_cadm_dev` environments),
> host-tested only; it is not part of the stable firmware and has not been
> flashed or run on hardware yet. Later milestones are planned in
> [`PLAN.md`](./PLAN.md).

## Workspace layout

```text
software/
├── Cargo.toml                     # workspace manifest and shared dependencies
├── PLAN.md                        # phased development plan and acceptance criteria
├── PROTOCOL.md                    # CADM v1 versioned device protocol design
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

### Linux build

`eframe` is compiled with both the `x11` and `wayland` window backends. On
Ubuntu/Debian install the build dependencies first:

```bash
sudo apt-get install -y \
  pkg-config libudev-dev libusb-1.0-0-dev \
  libxkbcommon-dev libxkbcommon-x11-dev libwayland-dev libx11-dev \
  libxcb-randr0-dev libxcb-shape0-dev libxcb-xfixes0-dev \
  libgl1-mesa-dev libegl1-mesa-dev libgtk-3-dev
```

The GitHub Actions release workflow installs the same packages and produces a
standalone `cad-mouse-studio-linux-x86_64` binary.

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
  and press **Connect**, or **Refresh** after plugging the mouse in; **Connect** is
  disabled while an open request is in flight so a double click cannot queue two
  opens, and if the HID worker thread exits unexpectedly the UI reports it, disables
  connect/refresh and offers **Restart HID worker**;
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
  for the selected 5/10/30 s window; values are scaled by their maximum magnitude
  before summation so extreme finite inputs cannot overflow or produce `NaN`;
- records every received line to a streaming CSV (`time_s,kind,v0..v11,raw_line` under
  `recordings/` by default) and loads recorded CSV files back for timed replay with
  pause/resume. Recording stops asynchronously (the writer drains, flushes and reports
  its summary on a later UI tick, never blocking the UI thread on join), and replay CSV
  loading/parsing also runs on a background thread with safety limits (64 MiB file,
  1,000,000 rows, 64 KiB per raw line) so the UI stays responsive and oversized files
  are rejected with a clear error. Replay loading rejects backwards timestamps and rows
  whose `raw_line` does not match the declared `kind`; playback shortens inter-record
  gaps longer than 2 s to 2 s so idle periods in a recording do not stall the replay;
- shows a clear hint when connected but no sample lines arrive (for example if the
  board still runs an older firmware without the `DBG ON/OFF` runtime stream; all
  compile-time `DEBUG_*` switches in `firmware/include/config.h` remain `0`).

The **Device & Calibration** tab (`CADM v1` host workflows):

- **Automatic read-only status:** on every new serial connection the app runs only
  `INFO` → `STATUS` → `CAL STATUS` (never a mutating command and never a
  calibration data read) and shows firmware, board, capabilities, state,
  calibration load, sensor health, stream flags, calibration presence/size/CRC-32
  and optional last-run calibration statistics. *Refresh device status* repeats the
  same read-only sequence. If the firmware has no `CADM` handler (stable builds
  compile it out), the `INFO` query times out with an explanation and nothing is
  changed.
- **Capability gating:** workflows are enabled only when `INFO caps` advertises
  the needed tokens: backup needs `cal_status` + `cal_read`; restore preview needs
  `cal_status`; confirmed restore also needs `cal_stage`; fresh calibration needs
  `cal_start`. Otherwise the controls are disabled with the missing tokens listed.
- **Verified backup:** *Backup calibration* reads the calibration in sequential
  `CAL READ` chunks, reassembles and verifies byte count/CRC-32 against
  `CAL STATUS`, then saves the image and a strict sidecar
  (`<image path>.crc32` containing `CRC32 <8 uppercase hex>\n`). Both files are
  opened with `create_new` and synced, so existing files are never overwritten
  (a failed sidecar write removes the new image and partial sidecar), and
  nothing is written when cancelled or when verification fails.
- **Restore preview:** *Validate & preview* checks the backup path, image size
  (`1..=4096` bytes), matching `.crc32` sidecar (bounded read, max 64 bytes) and image CRC-32 locally before
  contacting the device. It then compares the file with a fresh `CAL STATUS`
  (presence, byte count, size delta, CRC-32 equality and a byte-level diff when
  the current bytes are cached from a backup). Tampered, missing-sidecar or
  oversized files are rejected with no device command; an identical file disables
  restore.
- **Confirmed restore:** *Review & confirm restore...* opens a dialog with an
  explicit confirmation checkbox. After confirmation the host re-reads
  `CAL STATUS`; if the device calibration identity changed since the preview,
  nothing is written and a fresh preview is required. Otherwise it sends
  `CAL STAGE BEGIN`, sequential `CAL STAGE WRITE` chunks and `CAL STAGE COMMIT`
  exclusively as confirmed CADM requests. Cancel before writing sends no
  mutation; cancel or error after staging has begun sends `CAL STAGE ABORT`. A
  `WriteFailed` for `BEGIN` or `CAL START` is treated as an uncertain outcome
  (the line may already have reached the device), not as proof it was not sent.
  A successful commit refreshes status. If `COMMIT` times out, is cancelled,
  fails to write or has a protocol violation, the host sends `CAL STAGE ABORT`,
  invalidates stale calibration status/cache, refreshes device status and reports
  that the COMMIT outcome is unknown instead of claiming the previous calibration
  is still active; only a definitive rejection keeps that wording. If the port
  disconnects mid-stage, or `ABORT` itself fails, a warning notes that the
  staging file may remain until the firmware's 30 s idle timeout or a device
  reset.
- **Fresh calibration:** *Start fresh calibration...* opens its own confirmation
  dialog; on confirm it sends `CAL START` as a confirmed request and refreshes
  status. A busy or rejected device reply is reported without claiming success;
  timeout, cancellation, protocol violation and write failure are reported as an
  unknown outcome requiring a status refresh.
- All operations are serialized (one active operation at a time) and driven by
  typed `CadmEvent` outcomes; device frame errors and invalid/unexpected frames
  are diagnostic and non-terminal. Connecting, starting the app and refreshing
  status never mutate calibration data.

The **LED Lighting** tab (**LED Lighting Studio**):

- **Live Ring Preview (D1–D8):** a clickable ring showing the 8 NeoPixel LEDs
  (`D1` at 11 o'clock, indices advancing counter-clockwise). When the serial
  connection is active the app sends `LED WATCH ON` and the firmware streams its
  actual output pixels ~20 Hz (`LED LIVE <RRGGBB> ×8`); the ring renders those
  hardware bytes directly, so animations, previews, input glow and fades appear
  exactly as on the mouse. If no live frame arrives for 500 ms (disconnected,
  debug stream off, older firmware) the ring falls back to the local simulator,
  which uses the same rendering math as the firmware and still animates while
  offline. Clicking any `D1`–`D8` marker selects that LED for editing.
- **Base & Mode:** master enable, base mode (Solid, Blinking, Pulse, Spinner,
  Rainbow, Wave, Per-LED Custom, Off), spinner submode (None / Single dot / Comet
  tail / Full ring), direction, primary/secondary colors (`#RRGGBB` or RGB
  sliders), global brightness, step timing, wake/sleep fade durations, plus
  *Preview mode on ring* / *Test on Mouse* buttons.
- **Per-LED (D1–D8):** custom per-LED base layer (`Use per-LED custom colors &
  brightnesses`), editable table and editor for enabled, color and individual
  brightness of each LED, and ring tools (*Copy Dn → All*, *Rainbow spread*,
  *Gradient D1↔D8*, *Rotate CW/CCW*, *Mirror L/R*, *All On/Off*).
- **Input Glow:** enable, color, minimum/maximum brightness, sensitivity % and
  Z / RZ axes. The **Input glow test simulator** drives the preview either from
  a live HID mouse or from manual `X, Y, Z, RX, RY, RZ` sliders (all six axes).
- **Action Animations:** editor for all 14 actions grouped as State / Event /
  Button / Power. Every action has its own enabled toggle, mode, spinner submode,
  direction, color, `step1`/`step2` timing, repeats, explicit brightness override
  (0 = inherit global) and *Preview in Ring* / *Test on Mouse* / *Copy to All
  Buttons* buttons. `Wake` and `Sleep` edit their fade duration as the action's
  `step1_ms`, are triggered live on the mouse via `LED TEST`, and their local
  *Preview in Ring* plays the fade (including the default `Sleep` action with
  mode OFF).
- **Profiles and device commands:** `Live apply` (debounced ≈60 ms while
  connected), *Read from Mouse*, *Apply Now*, *Save to Flash* (persists to
  `/led_config.bin`), *Reload Flash*, *Reset Defaults*, confirmed *Factory
  Reset...*, plus JSON *Export* / *Import* (`led_profiles/custom.json` by
  default). Quick presets: Classic White, CAD Cyan, Cyberpunk Ring, Rainbow Flow,
  Aurora Wave, Warm Desk, Radar Spinner, Stealth Off.
- **Sync safety:** while a snapshot exchange is in flight (`LED INFO` + `LED GET`,
  `LED LOAD`, `LED RESET`, `LED FACTORY`), live-apply flushes are paused and the
  snapshot ends at `LED END` or after a 3 s timeout. Local edits that have not yet
  been sent are kept dirty and are never overwritten by an incoming snapshot;
  offline edits stay pending until reconnect. Routine `LED OK SET/PIX/ALL/ACT/WATCH`
  acknowledgements do not spam the status line.
- Opening the tab or connecting sends `LED INFO`, `LED GET` and `LED WATCH ON`.
  `LED WATCH ON` is re-sent whenever the debug stream transitions from off to on,
  because the firmware disables the watch when `DBG OFF`/keepalive timeout occurs.

The **Pose & Sessions** tab (**3D pose view & session analysis**, Milestone 3):

- **Live HID pose:** a lightweight 3D body shows the six pose components from HID
  report `0x01` — translation `X/Y/Z` normalized to `±350` and rotation `RX/RY/RZ`
  displayed at `±45°` at full deflection. Each new axes report adds the current
  position to a trail; the readout shows normalized translation, display rotation
  and trail length. Drag any 3D canvas to orbit the camera; double-click resets it.
  Without a device the canvas shows a "No HID device connected" placeholder.
- **Recorded session replay:** load one or two recordings made with **Record** on
  the Serial & Graphs tab (**Session A** and optional **Session B**). Pose samples
  are extracted from `Position (x, y, z)` / `Orientation (rx, ry, rz)` line pairs
  (paired within 0.25 s) or from condensed `Estimated State` rows, using the
  original CSV values unchanged. A single shared timeline drives both sessions
  side by side: Play/Pause, Restart, 0.5×/1×/2× speed and a seek slider. Each
  session has its own 3D view with a decimated position trail, and the canvas
  placeholders explain what is missing when only one session is loaded. Session
  replay works fully offline with no mouse connected.
- **Selected-axis plots:** checkboxes for `X`, `Y`, `Z`, `RX`, `RY`, `RZ` (plus
  `All` / `Translation` / `Rotation` / `None` shortcuts) draw time plots for each
  loaded session with a vertical playback cursor. `X/Y/Z` are in `mm` and
  `RX/RY/RZ` in `deg` as recorded.
- **Summary & comparison tables:** per-session sample count, duration, mean rate
  and a per-channel table of min, max, peak-to-peak, mean, RMS (around zero) and
  noise (standard deviation of first differences divided by `√2`). When both
  sessions are loaded a `Comparison (B − A)` table reports `Δ RMS` and `Δ Noise`.
- **Report export:** *Export report* writes a Markdown report with both session
  tables and the optional comparison to the chosen path (`recordings/session_report.md`
  by default), creating parent folders as needed. Export and summary statistics
  live in `cad-mouse-core::session` and are unit-tested.
- **Headless report mode (no window):** the same report can be generated from a
  terminal, which is handy for scripts and batch comparisons:

  ```powershell
  cargo run -p cad-mouse-studio -- --report recordings/session_a.csv
  cargo run -p cad-mouse-studio -- --report recordings/session_a.csv --compare recordings/session_b.csv --out recordings/session_report.md
  ```

  Without `--out` the Markdown is printed to stdout (exit code `0`); invalid
  arguments or unreadable/pose-less CSVs print `error: ...` to stderr and exit
  with code `2`. `--help` prints the GUI and report-mode options.
- All pose views, plots and reports are strictly read-only; loaded recordings and
  live HID data are never modified.

The **Profiles (PC)** tab (**host-only input profiles**, Phase 3 step 1 — no
firmware changes):

- **Purpose:** remap how the studio interprets live HID report `0x01` axes
  without touching the mouse firmware. Profiles are stored on the PC as JSON
  (`%APPDATA%\cad-mouse-studio\profiles.json` on Windows,
  `$XDG_CONFIG_HOME/cad-mouse-studio/profiles.json` or
  `$HOME/.config/cad-mouse-studio/profiles.json` on Unix; override the directory
  with `CAD_MOUSE_STUDIO_CONFIG_DIR`). The path is shown in the tab.
- **Mapping model:** six output axes (`X, Y, Z, RX, RY, RZ`) each select one HID
  input axis and may invert its sign. Sources form a permutation of all six
  inputs (choosing a source swaps it with the previous owner), so no axis is
  dropped or duplicated. Values are saturated to `i16` (for example inverting
  `-32768`).
- **Per-application rules:** each profile has application patterns matched
  case-insensitively against the foreground executable name only (`*` = any
  run, `?` = one character; for example `blender.exe` or `*.exe`). Patterns are
  checked in profile list order and the first matching profile wins when
  auto-switch is enabled; otherwise the manually selected profile (which is
  also the fallback) applies. With no profile the identity mapping applies.
  Foreground detection is implemented on Windows via Win32; on other platforms
  detection stays unavailable and profiles are selected manually. When no
  foreground window can be queried, the last detected application is cleared
  instead of staying matched forever. The studio's own window is ignored so it
  does not overwrite the last external foreground application.
- **Editor:** create/duplicate/delete/reorder profiles, edit name and
  application patterns (one per line; duplicating a profile copies its remap
  but clears application patterns so the copy stays valid and patterns can be
  assigned uniquely), choose source/invert per output axis,
  apply presets (Identity, Swap X/Y + invert Y, Invert X/Y/Z, Invert rotations,
  Invert all), Save profiles and Reload from disk. Generated names (new,
  duplicate, suffixed) are clamped to 64 characters and trimmed. Renaming the
  manually active profile updates `active` case-insensitively. Unsaved edits
  apply in memory and are marked as unsaved. An invalid store (empty/duplicate
  names, duplicate patterns, path separators or whitespace in patterns, too
  many profiles, wrong schema version, missing active profile) is rejected
  before writing and leaves the file untouched; saves write a uniquely named
  sibling temp file opened with `create_new`, sync it, and rename it into place.
  Loading refuses files larger than 1 MiB.
- **Scope/safety:** the non-identity mapping is applied only to the HID Monitor
  axis bars (with a visible "Host profile active" note), the live 3D pose trail
  and the LED live preview. Raw HID report bytes and the raw report list, raw
  serial data, recorded/replayed CSV sessions and Statistics are unchanged, and
  nothing is ever sent to the mouse. The on-device firmware `CFG` block is not
  implemented yet.

The **Firmware Update** tab (**optional UF2 update helper**, Milestone 6 /
Phase 4):

- **Manual drive scan:** *Scan for bootloader drives* enumerates mounted
  RP2040/RP2350 UF2 bootloader drives by looking for `INFO_UF2.TXT` at the drive
  root (Windows drive letters; usual removable mount points on Linux/macOS;
  `CAD_MOUSE_UF2_ROOTS` overrides the candidate roots with a platform path
  list). Scanning, UF2 inspection and plan preparation run in background
  threads; the UI stays responsive and unlocks even if a worker exits
  unexpectedly. Nothing is scanned, written or flashed when the app starts or
  connects. Put the mouse into bootloader mode (hold BOOTSEL while
  connecting/resetting) and scan explicitly.
- **UF2 inspection:** enter the `.uf2` path and press *Inspect UF2*. The file
  must be non-empty, at most 16 MiB, a multiple of 512 bytes, have valid
  UF2 start/end magics, valid payload sizes (`1..=476`), sequential block
  numbers matching the declared block count, consistent family IDs and only
  RP2040 (`0xE48BFF56`), RP2350 ARM Secure (`0xE48BFF59`) or RP2350 RISC-V
  (`0xE48BFF5A`) family IDs (files without a family flag are accepted with an
  "unknown" family). The tab shows size, block count, target range, CRC-32 and
  SHA-256.
- **Previous firmware backup (optional):** select a previously flashed `.uf2`
  and a backup folder (default `firmware_backups`). The previous firmware is
  streamed in bounded chunks (max 16 MiB) into that folder with `create_new`
  before the new image is written; existing backups are never overwritten (a
  numeric suffix is added instead) and a partial backup file is removed on
  failure. The backup folder must be on the PC, not inside the bootloader
  drive. If the backup fails, the update is aborted before the bootloader drive
  is touched. With no previous firmware selected, no backup is made.
- **Plan & explicit confirmation:** *Prepare update plan* validates the drive
  again (must still contain `INFO_UF2.TXT` and matching drive identity),
  rejects a UF2 family/chip mismatch (RP2040 image on RP2350 or vice versa),
  refuses to overwrite an existing destination file, re-inspects the UF2 and
  shows source, destination, SHA-256 and the planned backup path. Writing is
  enabled only after ticking the confirmation checkbox and pressing *Write UF2
  to bootloader*; changing any path or drive selection clears the plan and the
  checkbox. The worker re-checks the drive identity/`INFO_UF2.TXT`, destination
  and source SHA-256 immediately before copying and refuses if the source or
  drive changed after planning.
- **Progress, log and failure handling:** the copy runs in a background thread
  in 16 KiB chunks with a progress bar, byte counters and a timestamped log.
  After writing, the destination is read back and compared when still present;
  if the bootloader drive disappears right after the write (expected reboot) it
  is reported as "read-back not possible" instead of a failure. On write or
  verification failure the partial destination file is removed and the error is
  logged. A successful write clears the plan and resets the confirmation
  checkbox; a new update requires a fresh confirmation.
- **Scope:** only a user-chosen UF2 is copied to a user-chosen bootloader drive.
  The helper does not reset the mouse, does not talk to the serial/CADM
  protocols, never auto-flashes, and leaves normal HID operation untouched.
  Tests cover synthetic UF2 validation, drive detection, non-overwriting
  backups, plan rejection, unconfirmed refusal, and worker-based confirmed copy
  with progress and logs on temporary folders (no real bootloader drive
  needed). A real hardware bootloader copy has not been performed yet.

## LED serial protocol (v1)

All LED commands share the USB serial port (`115200` baud, newline-terminated)
with the debug stream. The listener is always available while
`DEBUG_STREAM_ENABLE` is `1`, even if streaming itself is off; `LED LIVE` frames
are only emitted while the debug stream is active. Tokenization is strict:
single spaces only (no leading, double or trailing spaces), exact field counts,
booleans are `0` or `1`, integers are plain decimal digits (`u32`), and colors are
1–6 uppercase/lowercase hex digits without `#` or `0x`. Invalid lines are answered
with `LED ERR invalid_<command>` (`invalid_set`, `invalid_pix`, `invalid_all`,
`invalid_act`, `invalid_test`, `invalid_preview`, `invalid_watch`) or
`LED ERR unknown_cmd`.

| Command | Reply | Description |
| --- | --- | --- |
| `LED INFO` | `LED INFO v=1 leds=8 actions=14 saved=0\|1` | Protocol version, LED/action counts and whether a saved config exists in flash. |
| `LED GET` | snapshot | Emits `LED CFG ...`, 8 × `LED PIX ...`, 14 × `LED ACT ...`, then `LED END`. |
| `LED SET ...` | `LED OK SET` | Full global configuration (19 fields, see below). Applies live; RAM only. |
| `LED PIX <idx> <en> <color> <bri>` | `LED OK PIX <idx>` | One LED: index 0..7 (D1..D8), enable 0/1, color hex, individual brightness 0..255. |
| `LED ALL <en> <color> <bri>` | `LED OK ALL` | Same values for all 8 LEDs. |
| `LED ACT <id> <en> <mode> <submode> <cw> <color> <step1> <step2> <repeats> <bri>` | `LED OK ACT <id>` | One action animation (id 0..13, repeats 1..20, brightness 0 = inherit global). |
| `LED SAVE` | `LED OK SAVE` / `LED ERR save_failed` | Persist current config to LittleFS `/led_config.bin` (magic + version + CRC32). |
| `LED LOAD` | `LED OK LOAD` + snapshot / `LED ERR load_failed` | Load `/led_config.bin`, apply it live and emit the snapshot. |
| `LED RESET` | `LED OK RESET` + snapshot | Apply factory defaults from `config.h` in RAM (flash file untouched). |
| `LED FACTORY` | `LED OK FACTORY` + snapshot / `LED ERR factory_failed` | Erase `/led_config.bin` and apply factory defaults. |
| `LED TEST <id>` | `LED OK TEST <id>` / `LED ERR test_failed` | Play the action on the mouse. `WAKE`/`SLEEP` run real transitions; other actions run as one-shot previews. Disabled or `Off` actions fail with `test_failed`. |
| `LED PREVIEW <mode> <submode> <cw> <color> <step1> <step2> <repeats> <bri>` | `LED OK PREVIEW` / `LED ERR preview_failed` | Play an arbitrary enabled animation on the mouse. `mode` 7 (`Off`) fails with `preview_failed`. |
| `LED WATCH ON` / `LED WATCH OFF` | `LED OK WATCH ON` / `LED OK WATCH OFF` | Enable/disable live pixel telemetry. The first `LED LIVE` frame is emitted immediately, then every 50 ms while the debug stream is active. While the mouse is asleep the main loop polls at 10 Hz, so frames arrive at ~10 Hz and report all-zero pixels (the ring is powered off) until motion wakes it. |
| *(unsolicited)* `LED LIVE <RRGGBB> ×8` | — | Actual per-LED RGB bytes currently driven, at 20 Hz. |

`LED SET` field order (19 fields after `SET`):
`en mode submode cw color color2 bri step1 step2 glow_en glow_color glow_min glow_max glow_sens glow_z glow_rz fade_on fade_off custom_en`

- `en`, `cw`, `glow_en`, `glow_z`, `glow_rz`, `custom_en`: `0`/`1`
- `mode`: `0` Solid, `1` Blinking, `2` Pulse, `3` Spinner, `4` Rainbow, `5` Wave, `6` Per-LED Custom, `7` Off
- `submode`: `0` None, `1` Single dot, `2` Comet tail, `3` Full ring (spinner `None` resolves to Single dot for the base mode and to Full ring for actions/previews)
- `color`, `color2`, `glow_color`: hex `000000`–`FFFFFF`
- `bri`, `glow_min`, `glow_max`: 0..255; `step1`, `step2`: 0..5000 (firmware clamps to 10..5000); `glow_sens`: 10..300 %; `fade_on`, `fade_off`: 0..10000 ms

Action ids: `0` Boot, `1` Sensor error, `2` Calibrating, `3` Running uncalibrated,
`4` Sensors OK, `5` Calibration loaded, `6` Calibration load failed, `7` Calibration
saved, `8` Calibration failed, `9` Left button press, `10` Right button press,
`11` Dual button combo, `12` Wake from sleep, `13` Enter sleep.

Animation timing matches the firmware exactly: Solid/Per-LED Custom/Off one-shots
last `2 × step1`; Blinking `repeats × (step1 + step2)` starting on; Pulse
`repeats × max(40, floor(step1 / 20) × 20)` ms in 20 ms frames; Spinner
`repeats × 8 × step1`; Rainbow and Wave `repeats × 32 × step1`. `Wake` fades the
ring in to its configured color/brightness over the `Wake` action's `step1_ms`
(fallback `fade_on_ms`) and `Sleep` fades the current output to black over the
`Sleep` action's `step1_ms` (fallback `fade_off_ms`); if `Wake` is disabled or
mode OFF, wake applies the running mode immediately, and if `Sleep` is disabled,
sleep switches off immediately (`Sleep` with mode OFF still fades to black and
can be previewed). The legacy `fade_on_ms`/`fade_off_ms` config fields remain for
protocol compatibility and zero-duration fallback; the UI edits the action fade
durations on the Actions tab. Without a saved `/led_config.bin`, the defaults from
`firmware/include/config.h` are used, preserving the original LED behavior
(D1–D8 orientation, colors, input glow in Solid/Custom modes).

To try the UI without hardware, run the scripted simulation (clearly marked in the
window, no HID or serial device is opened):

```powershell
cargo run -p cad-mouse-studio -- --simulate
```

`--simulate` simulates both HID and serial; `--simulate-serial` simulates only the
serial debug stream and opens the Serial & Graphs tab while still using real HID.
The serial simulation emits firmware-format lines (raw sensors, sensor temperatures,
estimated pose lines and calibration summary) after the debug stream is started, so
graphs, statistics and CSV recording/replay can be verified without hardware. It
also includes a simulated LED firmware (`[SIMULATED LED FIRMWARE]`): the full
`LED ...` command set is parsed with the same strict rules and replies as the
firmware, and `LED WATCH ON` starts a simulated 20 Hz `LED LIVE` pixel feed (with
previews, wake/sleep fades and power state), so the live ring, per-LED edits and
action previews can be exercised offline.

The simulated serial port also contains a simulated **`CADM v1` device**
(`INFO` advertises `fw=0.4.0-dev` and all v1 capabilities, with a synthetic
36-byte calibration image). It answers `PING`/`INFO`/`STATUS`/`CAL STATUS`/
`CAL READ`, emulates staged `CAL STAGE BEGIN/WRITE/COMMIT/ABORT` restores
(failed/tampered/aborted stages leave the current calibration intact), and handles
`CAL START` (accepted once, then `busy` until the port is reopened). This lets the
**Device & Calibration** tab's status, backup, tamper refusal, preview/diff,
confirmation, cancel/`ABORT` and restore flows be exercised without hardware.

## Firmware runtime debug stream

The development firmware in `firmware/` has `DEBUG_STREAM_ENABLE 1` in
`firmware/include/config.h` (compile-time `DEBUG_*` switches stay `0`). It listens on
the USB serial port for newline-terminated ASCII commands:

| Command | Effect |
| --- | --- |
| `DBG ON` | Enable streaming (also refreshes the host keepalive). Acknowledged once with `Debug stream: ON`. |
| `DBG OFF` | Disable streaming. Acknowledged with `Debug stream: OFF`. |
| `DBG PING` | Refresh the host keepalive without changing state. |
| `LED ...` | LED Lighting protocol (always available while `DEBUG_STREAM_ENABLE` is on, see [LED serial protocol (v1)](#led-serial-protocol-v1)). |

While enabled and in RUNNING, every 50 ms the firmware prints a `Raw Sensor Data:`
line, a `Sensor Temperatures (C):` line (degrees Celsius from each TLx493D-A1B6's
integrated temperature channel) and an `Estimated State:` block. If no `DBG ON`/`DBG
PING` arrives for 3 s, the firmware stops streaming by itself and prints
`Debug stream: OFF (host timeout)`. Button press/release lines are forwarded as log
lines too. `DBG OFF` and the host timeout also disable the `LED WATCH` feed;
`LED WATCH ON` emits `LED LIVE` frames only while the debug stream is active. To use
this on the mouse, build with PlatformIO (`pio run -e RP2040` or `-e RP2350`) and
flash the resulting `.uf2` only with explicit consent;
`firmware/Stable_Firmware_RP2040/` is untouched.

## Device protocol `CADM v1` (host + GUI implemented; opt-in dev firmware handler implemented, hardware testing pending)

The versioned protocol for calibration and status operations is specified in
[`PROTOCOL.md`](./PROTOCOL.md). In short:

- ASCII lines `CADM v1 <seq> <body> *<CRC16>` (CRC-16/CCITT-FALSE) with
  `OK <COMMAND> key=value...` or `ERR <error_code> [detail]` replies; requests and
  replies are correlated by sequence number (`0` is reserved for device-originated
  frame errors).
- Read-only commands `PING`, `INFO`, `STATUS`, `CAL STATUS`, `CAL READ`; mutating
  commands `CAL START` and the staged restore flow `CAL STAGE BEGIN/WRITE/COMMIT/ABORT`
  (sequential chunks up to 64 bytes, size and CRC-32 validated before
  `/calibration.bin` is replaced, existing file kept intact on any failure).
- `cad-mouse-core::proto` implements the host-side frame/command model and
  `cad-mouse-core::proto_client` adds the transport-agnostic request/reply state
  machine (sequence numbers, one in-flight request, 500 ms timeout, reply matching
  and typed `INFO`/`STATUS`/`CAL STATUS`/`CAL READ` parsers, plus a mock-device
  exchange test). `cad-mouse-core::proto_calibration` adds CRC-32, chunked backup
  request planning, verified backup assembly and restore plan generation
  (`CAL STAGE BEGIN` + sequential writes + `COMMIT`), with mock-device
  backup/restore tests. `Command::is_mutating()` / `ProtocolClient::begin` mark
  and reject mutating commands unless the explicit `begin_confirmed` path is
  used after user confirmation.
- The serial worker's `CadmRouter` routes `CADM ` lines through `ProtocolClient`,
  keeps one TX queue for debug keepalive, `LED` and `CADM` writes, surfaces typed
  `CadmEvent` outcomes to the UI and only sends read-only commands via
  `CadmRequest::Read` and user-confirmed mutations via `CadmRequest::Confirmed`.
  Debug log lines and `LED ...` handling are unchanged. A simulated `CADM v1`
  device is part of the simulated serial port.
- The **Device & Calibration** tab consumes these pieces: automatic read-only
  status refresh on connect, `INFO caps` gating, verified backup with a
  `<image>.crc32` sidecar, local validation and preview/diff, explicit checkbox
  confirmation, post-confirm `CAL STATUS` identity re-check, staged restore with
  cancel/`ABORT` and disconnect warnings, and confirmed `CAL START`. See
  [`PROTOCOL.md`](./PROTOCOL.md#host-integration-implemented) for the exact flow
  and sidecar format.
- **Opt-in development firmware handler:** `firmware/lib/cadm_protocol/` implements
  the device side behind `CADM_PROTOCOL_ENABLE` (default `0`), enabled only by the
  PlatformIO environments `RP2040_cadm_dev` / `RP2350_cadm_dev`; the stable
  `RP2040`/`RP2350` builds compile it out. It reports `fw=0.7.0-cadm-dev`,
  advertises all six v1 capabilities, keeps a 512-byte TX-ring reserve for
  replies, stages restores via `/calibration.stage` + `/calibration.bak` swap,
  cleans up at boot and after a 30 s idle timeout, and runs `CAL START` through
  the same deferred path as the dual long button press. Host-side mock tests
  (`firmware/test/host/test_cadm_protocol.cpp`, 136 checks) cover every command
  and failure path. **Nothing has been flashed and no hardware has run the
  protocol yet**; flashing happens only with explicit consent and is never
  automatic. Until such a firmware is flashed, a real board running the stable
  firmware will not answer `CADM` queries; the tab reports the read timeout and
  changes nothing. Existing `DBG ...` / `LED ...` behavior is unchanged.
- Host-side `CFG` configuration model (`cad-mouse-core::proto_cfg`): version 1
  84-byte `/config.bin` block with magic/version/length/CRC-32, range and axis
  permutation validation, factory defaults matching `config.h`, staged write
  planning, chunked backup assembly and mock-device tests. `CFG STATUS`,
  `CFG READ`, `CFG RESET` and `CFG STAGE ...` are in the frame/command model
  (mutations marked `is_mutating`), typed reply parsers are in `proto_client`,
  and the simulated serial port advertises `cfg` and implements the full flow.
  **No firmware implements `CFG` yet** and no GUI tab uses it; see
  [`PROTOCOL.md`](./PROTOCOL.md#configuration-block-cfg-host-model-and-simulated-device-firmware-pending).
- Workspace tests: 193 (117 core + 76 studio), all runnable without hardware;
  studio coverage includes an end-to-end simulated-serial calibration state-machine
  test. Interactive GUI acceptance on `--simulate-serial` was performed on
  2026-12-25 (status, verified backup and overwrite refusal, tampered-file
  refusal, preview/diff, confirmed restore with read-back, cancel during `WRITE`
  with `ABORT`, `CAL START` accepted/busy); hardware acceptance is still pending
  explicit user consent and a flashed CADM development build.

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
- LED lighting changes apply to RAM immediately (like all live config edits), but they
  are only written to flash with an explicit `LED SAVE` / *Save to Flash*; erasing the
  saved LED config requires the confirmed *Factory Reset...* action. Without a saved
  `/led_config.bin` the firmware behaves exactly like the defaults in `config.h`.
- Any future calibration, configuration or firmware-update feature must be explicit,
  versioned and confirmed by the user before it changes data on the board.
- `CADM v1` mutating commands (`CAL START`, `CAL STAGE ...`) are marked
  `is_mutating()` in `cad-mouse-core::proto`; the app sends them only from an
  explicit confirmation dialog as `CadmRequest::Confirmed` (`begin_confirmed`),
  never on connect/startup. Restore re-checks the device calibration identity
  after confirmation, aborts staging on failure/cancel, and is designed to leave
  an existing `/calibration.bin` byte-for-byte intact on any failure. The
  `CADM` firmware handler is only in the opt-in `RP2040_cadm_dev` / `RP2350_cadm_dev`
  development builds (not flashed, not hardware-tested yet); the simulated
  device is only active with `--simulate` / `--simulate-serial`.
