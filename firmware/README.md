# CAD Mouse MK2 - Alternative Firmware

This is an alternative implementation for the awesome CAD Mouse MK2
([Code](https://github.com/sb-ocr/cad-mouse-mk2), [YouTube Video](https://youtu.be/62xlzGs8LXA), [Instructables](https://www.instructables.com/CAD-Mouse-MK2-a-6DoF-Space-Mouse-Using-Magnets), [preassembled PCB](https://ocrlab.myshopify.com/products/sensor-board-cad-mouse-mk2))

*I am not affiliated with the original author in any kind.*

I opted for a reimplementation rather than a fork because I wanted to learn how it works. Yet, several features closely follow the original implementation.

## Hardware

I chose a (pin compatible) SeeedStudio XIAO RP2350 instead of the original RP2040 because the former has

- generally more processing power
- hardware accelerated floating point capabilities

The PCB is a preassembled one I bought. Only hickup was a broken LED.
Hence my config.h contains setting for 7 instead of original 8 LEDs.

## PlatformIO Environments

The project provides two stable PlatformIO environments:

- `RP2040`
- `RP2350`

`RP2350` is currently the default environment in `platformio.ini`. Both stable
environments compile the `CADM v1` handler out and are the ones used by the
release workflow.

Two additional development-only environments enable the opt-in `CADM v1` serial
handler (`-DCADM_PROTOCOL_ENABLE=1`) on top of the same configuration:

- `RP2040_cadm_dev`
- `RP2350_cadm_dev`

They are never built by the release workflow and nothing is ever flashed
automatically. Build them explicitly with `pio run -e RP2040_cadm_dev` or
`pio run -e RP2350_cadm_dev`, and flash the resulting `.uf2` only with explicit
consent.

### CADM v1 development build (opt-in, host-tested, not yet hardware-tested)

`CADM_PROTOCOL_ENABLE` defaults to `0`. When enabled (only by the `*_cadm_dev`
environments), the firmware answers checksummed `CADM v1 ...` frames on the
existing USB serial command listener alongside `DBG ...` and `LED ...`; see
[`software/PROTOCOL.md`](../software/PROTOCOL.md) for the full wire protocol.

- `firmware/lib/cadm_protocol/cadm_protocol.{h,cpp}` — Arduino-free handler
  (CRC-16/CCITT-FALSE, CRC-32/IEEE, frame parsing, all v1 commands, error codes,
  staging state machine, 30 s stage idle timeout). The `.cpp` compiles to nothing
  when `CADM_PROTOCOL_ENABLE` is `0`.
- `firmware/lib/cadm_protocol/cadm_protocol_fs.h` — LittleFS `Storage` adapter
  used by `main.cpp`.
- `firmware/src/main.cpp` — `CADM ` dispatch, a 512-byte TX-ring reserve for
  replies while CADM is enabled, boot cleanup, loop polling, sensor status notes
  and deferred `CAL START` handled via the same path as the dual long button
  press. All existing `DEBUG_*` switches in `firmware/include/config.h` remain
  `0`, and A1B6 calibration/HID behavior is unchanged.
- Staging uses `/calibration.stage` and swaps `/calibration.bin` via
  `/calibration.bak` only after size and CRC-32 verification; failed, incomplete,
  tampered or timed-out stages leave `/calibration.bin` untouched. Boot cleanup
  removes stale staging files and restores the backup if an interrupted swap left
  the main file missing.
- The development handler reports `fw=0.7.0-cadm-dev` in `INFO` and advertises
  `caps=debug_stream,led,cal_status,cal_read,cal_start,cal_stage`. It omits the
  optional `CAL STATUS` last-run statistics and does not refresh the debug
  keepalive on `PING`.

Host-side tests (no Arduino or hardware needed; 136 checks):

```bash
g++ -std=c++17 -Wall -Wextra -Werror -DCADM_PROTOCOL_ENABLE=1 -I firmware/lib/cadm_protocol firmware/test/host/test_cadm_protocol.cpp firmware/lib/cadm_protocol/cadm_protocol.cpp -o cadm_host_test
./cadm_host_test
```

No CADM-enabled firmware has been flashed to hardware yet, and
`firmware/Stable_Firmware_RP2040/` is untouched.

## Performance Status

- **RP2040 (after recent performance improvements):**
  - Filter runtime is roughly **6.6 ms** on average.
  - HID report interval is set to **7 ms**, which corresponds to about **142.9 Hz**.
- **RP2350 (before recent performance improvements):**
  - HID report interval was set to **4 ms** (**250 Hz**), with a noted Core1 roundtrip time of about **2 ms** (from `config.h` comment).
  - Post-improvement numbers on RP2350 are not measured yet.

## Features

### Concept

The core idea was to improve the sensor processing / motion engine with

- a physics based dipole model
- in combination with an extended Kalman filter
- using dual-core capabilities of the MCU for the filtering

#### Dipole Physics Model

- The physics model represents each magnet by a dipole equation at the center of each magnet.
- The Hall-sensors are assumed to be in an equilateral triangle in a x-y-plane.
- The magnets are assumed to be in an equilateral triangle
  - in a x-y-plane above the sensors in neutral position
  - fixed to each other but transalted or rotated around the springs center
- [An external test recording raw readings at various known fixed positions revealed that a single dipole per magnet is sufficient to predict raw readings](https://github.com/sb-ocr/cad-mouse-mk2/issues/19#issuecomment-4987111997)

#### Kalman Filter and Postprocessing

- The sensor data are read in main loop and sent to Core1 for filtering
- an Extended Kalman filter based on the physics model then filter and predicts smooth x,y,z,rx,ry,rz state, as well as their (angular) velocities vx,vy,vz,vrx,vry,vrz
- Postprocessing does
  - normalize the translation (mm) and rotation (deg / rad) to [-1,1] -> still need to expose the limits
  - translation and rotation vectors are independently deadzones by calculating their vector magnitude, so we don't have any jitter in neutral position
  - to isolate movements, the combined state vector is cubed and renomarlized to pronounce movements of a dominant axis

### Calibration

Calibration is done in firmware by

- collecting and averaging sensor data
- fitting each magnets dipole magnetic moment via the dipole physics engine to best represent the Hall sensor magnetic field data
- fitting tiny x,y,z,rx,ry,rz offsets due to slight assembly inacuracies also using the dipole physics engine
- persisting the calibration results to file with LittleFS

Initial start triggers calibration and attempts to store it to LittleFS. Consecutive calibrations can be manually triggered by long press of both buttons simultaneously.

### LED Color Codes & Runtime LED Controller

The 8-LED NeoPixel ring is driven by `LEDController`
(`firmware/lib/led_controller/`). The factory defaults below come from
`firmware/include/config.h` and are active whenever no `/led_config.bin` is saved
in LittleFS. Every lighting parameter is also runtime-configurable over USB serial
(`LED ...` commands, protocol version 1) and through CAD Mouse Studio's **LED
Lighting** tab: global base mode/colors/brightness/timing, wake/sleep fade
durations, per-LED (`D1–D8`) colors and brightness, input glow (color, range,
sensitivity, Z/RZ axes) and an individual animation for each of the 14 mouse
actions (`Boot`, `Sensor error`, `Calibrating`, `Running uncalibrated`, five
calibration events, left/right/dual button press, `Wake`, `Sleep`). `LED WATCH ON`
streams the actual driven pixel bytes (`LED LIVE <RRGGBB> ×8`) at 20 Hz for the
desktop app's live ring preview. Changes apply to RAM immediately but are only
persisted to `/led_config.bin` (magic + version + CRC32) after an explicit
`LED SAVE`; `LED FACTORY` erases the file and restores the defaults below. Full
protocol reference: `software/README.md` → *LED serial protocol (v1)*.

All firmware LED colors use `0xRRGGBB` values from `firmware/include/config.h`.
Permanent effects describe the current state and remain active until another
state changes them. Queued animations are one-time event notifications and
restore the relevant permanent effect afterwards.

#### Permanent Colors and Effects

| Constant                                | Hex code   | Color  | Effect                     | Meaning                              |
| --------------------------------------- | ---------- | ------ | -------------------------- | ------------------------------------ |
| `LED_BOOT_COLOR`                        | `0xFFFF00` | Yellow | Solid                      | Boot state                           |
| `LED_ERROR_COLOR`                       | `0xFF0000` | Red    | Full spinner               | Sensor error                         |
| `LED_CALIBRATION_COLOR`                 | `0x0000FF` | Blue   | Full spinner               | Calibration in progress              |
| `LED_RUNNING_COLOR`                     | `0xFFFFFF` | White  | Solid; optional input glow | Normal running with calibration      |
| `LED_RUNNING_WITHOUT_CALIBRATION_COLOR` | `0xFF6600` | Orange | Solid                      | Running without calibration          |
| `LED_INPUT_GLOW_COLOR`                  | `0x00FFFF` | Cyan   | Dynamic input glow         | Input feedback during normal running |
| internal `0x000000`                     | `0x000000` | Black  | Off                        | LEDs switched off, including sleep   |

#### One-Time Queued Animations

All entries below use `queue_blinking_animation` with 200 ms on and 200 ms
off durations. The blink count is part of the event code and should remain
unique for different events that use the same color.

| Constant                        | Hex code   | Color   | Blinks | Event                                                          |
| ------------------------------- | ---------- | ------- | -----: | -------------------------------------------------------------- |
| `LED_SUCCESS_COLOR`             | `0x00FF00` | Green   |      1 | Sensor check succeeded                                         |
| `LED_CALIBRATION_SUCCESS_COLOR` | `0x00FFFF` | Cyan    |      1 | Calibration file loaded successfully                           |
| `LED_CALIBRATION_FAILURE_COLOR` | `0xFF00FF` | Magenta |      1 | Filesystem initialization failed at startup                    |
| `LED_CALIBRATION_FAILURE_COLOR` | `0xFF00FF` | Magenta |      2 | Calibration file could not be loaded; fresh calibration starts |
| `LED_CALIBRATION_FAILURE_COLOR` | `0xFF00FF` | Magenta |      3 | Calibration sample collection timed out                        |
| `LED_CALIBRATION_FAILURE_COLOR` | `0xFF00FF` | Magenta |      4 | Fresh calibration succeeded, but saving failed                 |
| `LED_CALIBRATION_FAILURE_COLOR` | `0xFF00FF` | Magenta |      5 | Fresh calibration failed; existing calibration remains active  |
| `LED_CALIBRATION_FAILURE_COLOR` | `0xFF00FF` | Magenta |      6 | Fresh calibration failed; no calibration is available          |
| `LED_SUCCESS_COLOR`             | `0x00FF00` | Green   |      2 | Fresh calibration succeeded and was saved                      |

The blink code is unique for every event within a color. Filesystem and
calibration-file failures intentionally use the same Magenta family because
the filesystem is currently used exclusively for calibration persistence.
`LED_CALIBRATION_SUCCESS_COLOR` and `LED_INPUT_GLOW_COLOR` also share
`0x00FFFF`, but one is a queued event and the other is a permanent dynamic
effect.

In the runtime LED controller these defaults are represented in
`LEDController::default_config()` as the action table (`0` Boot … `13` Sleep) and
per-LED defaults; the tables above remain the factory behavior when no saved
`/led_config.bin` exists.

### Quick Tuning Guide

The filtering pipeline is applied in this order:

1. The dipole model and EKF estimate the physical pose: translation in mm and
   rotation in radians.
   - `EKF_PROCESS_NOISE_STD`: controls how much the estimate can respond to
     model changes. Higher values are more responsive but noisier; lower values
     are smoother but slower.
   - `EKF_SENSOR_NOISE_STD`: controls how much the EKF trusts sensor readings.
     Higher values produce smoother output; lower values follow the sensors more
     directly.
   - For EKF tuning, temporarily use very low thresholds in step 3 (around
     `0.005` to `0.02`); otherwise, the deadzone may hide the residual jitter
     being assessed.
2. Normalization scales pose values relative to their configured limits. Values
   may temporarily exceed `[-1, 1]`; the later isolation step 4 bounds the
   final pose output to that range.
   - `NORMALIZATION_*_MAX` / `NORMALIZATION_*_MIN`: define the physical movement
     required to reach normalized `+1` or `-1`. Translation limits are in mm;
     rotation limits are configured in degrees and converted to radians
     internally. Separate positive and negative limits allow asymmetric
     behavior to be tuned, for example when pulling the knob up requires a
     different effort than pushing it down.
3. Separate translation and rotation deadzones remove small residual drift.
   - `DEADZONE_TRANSLATION_THRESHOLD`: removes small translation movement around
     zero.
   - `DEADZONE_ROTATION_THRESHOLD`: removes small rotation movement around zero.
   - Both thresholds use the magnitude of their respective 3-dimensional
     vector, so a combined translation or rotation movement is evaluated as a
     whole rather than axis by axis.
   - With the current value of `0.05`, magnitudes below 5% of the normalized
     range are treated as zero, filtering residual drift and noise after EKF
     processing.
   - Values outside the deadzone are rescaled to preserve the full usable
     range.
4. 6DoF isolation emphasizes the dominant movement and suppresses unintended
   secondary axes.
   - `ISOLATION_POWER`: controls how strongly the dominant movement is emphasized
     across all six degrees of freedom. Higher values make an isolated shift or
     tilt cleaner by suppressing smaller unintended components; lower values
     preserve more blended movement.
5. The normalized values are converted into HID reports.
   - `AXIS_LIMIT`: sets the maximum HID output value. Higher values produce
     faster maximum on-screen motion; lower values reduce maximum speed without
     changing the physical normalization.

The EKF also estimates velocity components. They retain their physical units;
for example, moving 1 mm in 1 second corresponds to 1 mm/s. During
postprocessing, pose and velocity values use the same configured limits and
then receive the same deadzone and isolation gains. This removes physical units
from the pose representation while keeping velocity changes consistent with
the corresponding pose changes.

For example, with a 2 mm translation limit, 1 mm becomes `0.5` and `0.5 mm/s`
becomes `0.25` normalized units per second.

Only the six pose components are sent in the HID report. We still process
velocities consistently because the additional cost is negligible and keeps
future or alternative uses of the velocity data correct.

### ToDo

The filter settings and normalization limits may need further tuning.
