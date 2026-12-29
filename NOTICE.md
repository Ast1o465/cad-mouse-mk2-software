# Attribution & Modifications

This repository is a fork of **CAD Mouse MK2**.

## Upstream Credits
- **Original Hardware & Base Project:** Salim Benbouziyane - [`sb-ocr/cad-mouse-mk2`](https://github.com/sb-ocr/cad-mouse-mk2) (CC BY-NC-SA 4.0)
- **EKF Firmware Base:** [`maximweb/cad-mouse-mk2`](https://github.com/maximweb/cad-mouse-mk2) (including EKF/HID/LED PRs by `pfrazer` preserved in git history)

## Firmware Modifications (`firmware/`)
Modified the following files to integrate with CAD Mouse Studio and the runtime-configurable LED controller:
- `firmware/include/config.h`
- `firmware/lib/calibration/calibration.cpp`
- `firmware/lib/hall_controller/hall_controller.{h,cpp}`
- `firmware/lib/helpers/helpers.{h,cpp}`
- `firmware/lib/led_controller/led_controller.{h,cpp}` (runtime LED config, per-LED/per-action animations, persistence in `/led_config.bin`, live pixel output)
- `firmware/lib/state_machine/state_machine.cpp` (state/event LED triggers mapped to configurable actions)
- `firmware/src/main.cpp` (runtime debug stream, LED serial protocol v1, live `LED LIVE` telemetry, opt-in `CADM v1` dispatch/reply reserve)
- `firmware/lib/cadm_protocol/cadm_protocol.{h,cpp}`, `firmware/lib/cadm_protocol/cadm_protocol_fs.h` (new opt-in `CADM v1` device handler behind `CADM_PROTOCOL_ENABLE=1`; compiles to nothing in stable builds)
- `firmware/test/host/test_cadm_protocol.cpp` (new host-side tests for the CADM handler)
- `platformio.ini` (added development environments `RP2040_cadm_dev` / `RP2350_cadm_dev`; stable `RP2040`/`RP2350` environments unchanged)

## Original Software (`software/`)
- **CAD Mouse Studio** (`software/crates/cad-mouse-core`, `software/crates/cad-mouse-studio`) - companion desktop app written in Rust for HID/Serial device detection, live diagnostics, stats, CSV logging, LED Lighting Studio (per-LED and per-action backlight editing with a live ring preview), Device & Calibration (`CADM v1` host workflows with verified backup, preview/diff and confirmation-gated restore / fresh calibration), and 3D pose visualization & session analysis with summary report export. The `CADM v1` protocol specification, host integration and `.crc32` sidecar format live in `software/PROTOCOL.md`; host models are in `software/crates/cad-mouse-core/src/proto.rs`, `proto_client.rs` and `proto_calibration.rs`, the serial worker router and simulated device are in `software/crates/cad-mouse-studio/src/serial_worker.rs`, and the UI is in `calibration_view.rs`. The opt-in `CADM v1` firmware handler is implemented as a separate development build in `firmware/lib/cadm_protocol/` (enabled only via `CADM_PROTOCOL_ENABLE=1` in the `RP2040_cadm_dev` / `RP2350_cadm_dev` environments, host-tested only, not flashed); the stable firmware builds compile it out and contain no CADM handler.