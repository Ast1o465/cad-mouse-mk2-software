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
- `firmware/src/main.cpp` (runtime debug stream, LED serial protocol v1, live `LED LIVE` telemetry)

## Original Software (`software/`)
- **CAD Mouse Studio** (`software/crates/cad-mouse-core`, `software/crates/cad-mouse-studio`) - companion desktop app written in Rust for HID/Serial device detection, live diagnostics, stats, CSV logging, LED Lighting Studio (per-LED and per-action backlight editing with a live ring preview), and 3D pose visualization & session analysis with summary report export. `CADM v1` device protocol design and host-side model live in `software/PROTOCOL.md`, `software/crates/cad-mouse-core/src/proto.rs`, `proto_client.rs` and `proto_calibration.rs` (not yet wired to firmware or GUI).