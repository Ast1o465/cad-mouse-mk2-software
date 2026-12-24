# Attribution & Modifications

This repository is a fork of **CAD Mouse MK2**.

## Upstream Credits
- **Original Hardware & Base Project:** Salim Benbouziyane - [`sb-ocr/cad-mouse-mk2`](https://github.com/sb-ocr/cad-mouse-mk2) (CC BY-NC-SA 4.0)
- **EKF Firmware Base:** [`maximweb/cad-mouse-mk2`](https://github.com/maximweb/cad-mouse-mk2) (including EKF/HID/LED PRs by `pfrazer` preserved in git history)

## Firmware Modifications (`firmware/`)
Modified the following files to integrate with CAD Mouse Studio:
- `firmware/include/config.h`
- `firmware/lib/calibration/calibration.cpp`
- `firmware/lib/hall_controller/hall_controller.{h,cpp}`
- `firmware/lib/helpers/helpers.{h,cpp}`
- `firmware/lib/led_controller/led_controller.{h,cpp}`
- `firmware/src/main.cpp`

## Original Software (`software/`)
- **CAD Mouse Studio** (`software/crates/cad-mouse-core`, `software/crates/cad-mouse-studio`) - companion desktop app written in Rust for HID/Serial device detection, live diagnostics, stats, and CSV logging.