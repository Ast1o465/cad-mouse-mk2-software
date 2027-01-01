# CAD Mouse MK2 Device Protocol — `CADM v1` (design)

Status: **host-side model, serial worker router, simulated device and Device &
Calibration tab implemented; opt-in firmware handler implemented for a separate
development build and host-tested, not yet run on hardware.**
The Rust model lives in `cad-mouse-core::{proto, proto_client, proto_calibration}`,
the serial worker routes `CADM` lines through `ProtocolClient`, and the app's
**Device & Calibration** tab drives the read-only queries, verified calibration
backup and confirmation-gated restore / fresh-calibration workflows. A simulated
`CADM v1` device is built into `--simulate` / `--simulate-serial` so the complete
host flow can be exercised without hardware. The device-side handler lives in
`firmware/lib/cadm_protocol/` behind `CADM_PROTOCOL_ENABLE` (default `0`; enabled
only by the `RP2040_cadm_dev` / `RP2350_cadm_dev` PlatformIO environments, while
the stable `RP2040` / `RP2350` builds compile it out). It has been built for both
boards and covered by the host-side mock test
`firmware/test/host/test_cadm_protocol.cpp` (136 checks). It has **not** been
flashed, no hardware has run the protocol yet, and the stable firmware in
`firmware/Stable_Firmware_RP2040/` is never touched; flashing happens only with
explicit user consent.

`CADM v1` is a versioned, checksummed ASCII protocol for calibration and status
operations over the existing USB serial debug stream (115200 baud). It coexists with
the existing `DBG ...` commands, the `LED ...` v1 protocol and the free-form debug
log lines; none of those change.

## Goals and non-goals

- Human-readable, line-oriented frames with an explicit protocol version, a
  sequence number and a CRC-16 checksum on every request and reply.
- Strict separation of **read-only** commands from **mutating** commands; the host
  model exposes `Command::is_mutating()` so the UI can require confirmation.
- Every decoded command receives exactly one `OK` or `ERR` reply.
- No command is sent automatically on connect or application startup that changes
  calibration or stored state. A calibration reset or restore only happens after an
  explicit user action and confirmation.
- Out of scope for v1: LED configuration (already covered by the `LED ...` v1
  protocol), firmware updates, and tuning/config profiles (reserved for phase 5,
  see below).

## Transport and framing

One message per `\n`-terminated ASCII line. Fields are separated by single spaces;
characters are printable ASCII (`0x20`–`0x7E`) only. A line carries at most
`MAX_LINE_LEN = 256` bytes excluding the terminating newline; the current firmware
listener buffer holds 255 characters plus the NUL terminator, and every v1 frame is
bounded well below that (the worst case is a 64-byte `CAL READ`/`CAL STAGE WRITE`
frame at about 230 bytes).

```text
CADM v1 <seq> <COMMAND> [<arguments>...] *<CRC16>\n
CADM v1 <seq> OK <COMMAND> [<key=value>...] *<CRC16>\n
CADM v1 <seq> ERR <error_code> [<detail>...] *<CRC16>\n
```

- `CADM` — fixed prefix. Any serial line that does not start with `CADM ` is not a
  protocol frame and is handled by the existing debug-stream/LED code (or ignored).
- `v1` — protocol version. Devices and hosts reject other versions
  (`ERR unsupported_version`). `CADM v2` would be a breaking change.
- `<seq>` — decimal `u16` sequence number chosen by the host for each request.
  Valid host sequence numbers are `1..=65535` (wrapping); `0` is reserved for
  device-originated errors about lines that could not be associated with a request
  (for example a bad checksum). The device echoes the request sequence number in
  its reply.
- `OK` / `ERR` — reply kinds. Request frames have no kind token: the token after
  `<seq>` is the command name. `OK` bodies begin with the command name followed by
  `key=value` fields. `ERR` bodies contain a lowercase `snake_case` error code
  followed by optional free-form detail; the command name is **not** echoed in
  `ERR` replies, only the sequence number links the reply to the request.
- `*<CRC16>` — `*` followed by exactly four hex digits (uppercase emitted,
  case-insensitive accepted).

### Checksum

`CRC16` is CRC-16/CCITT-FALSE: polynomial `0x1021`, initial value `0xFFFF`, no
input/output reflection and no final XOR. It is computed over the ASCII bytes of
the frame from `CADM` up to and including the last payload byte, i.e. everything
before the single space and `*` separator. The space before `*` is not covered.
Test vector: `CRC16("123456789") = 0x29B1`.

### Framing and validation rules

- Body tokens must be separated by exactly one space; leading, trailing and double
  spaces are invalid.
- `key=value` fields have a non-empty key and value, the value contains no `=`,
  and duplicate keys are rejected. Keys and values never contain spaces.
- The decoder trims a trailing `\n`/`\r\n`, verifies length, characters, single
  spaces, frame prefix/version/sequence, checksum format and checksum before
  returning a `Message`.
- The device answers a `CADM ...` line whose checksum is wrong but whose framing
  is parseable enough with `CADM v1 0 ERR bad_checksum *<CRC>`; a line that cannot
  be decoded at all gets `CADM v1 0 ERR bad_line *<CRC>`. Sequence `0` errors are
  rate-limited by the device (at most a few per second) so line noise cannot
  flood the serial link.
- Interleaved debug log lines, `LED ...` replies and `LED LIVE` frames between
  `CADM` frames are normal; the host must reassemble lines and correlate `CADM`
  replies by `<seq>` and checksum, ignoring anything else.

### Reply timing and retries

- Recommended host timeout: 500 ms per request. If no valid reply with the matching
  sequence arrives, the request timed out.
- The host never automatically retries mutating commands; it reports the failure
  and lets the user decide. Read-only commands may be retried once.
- Replies are enqueued as complete lines into the existing non-blocking USB TX
  ring. The firmware implementation must guarantee that a valid request's reply is
  queued even while debug samples are streaming (reserve ring space for replies or
  skip debug output for that tick), without ever blocking the control loop.

## Commands

`RO` = read-only (safe at any time, never changes state), `MUT` = mutating (requires
an explicit confirmed user action in the host; never sent automatically).

| Command | Class | Request body | Successful reply body |
| --- | --- | --- | --- |
| `PING` | RO | `PING` | `OK PING` |
| `INFO` | RO | `INFO` | `OK INFO proto=1 fw=<ver> board=<rp2040\|rp2350> caps=<csv>` |
| `STATUS` | RO | `STATUS` | `OK STATUS state=<name> cal_load=<state> sensor=<state> debug_stream=<0\|1> led_watch=<0\|1>` |
| `CAL STATUS` | RO | `CAL STATUS` | `OK CAL STATUS present=<0\|1> bytes=<n> crc32=<hex8>` (+ optional last-run stats) |
| `CAL READ` | RO | `CAL READ <offset> <length>` | `OK CAL READ offset=<o> len=<n> total=<bytes> crc32=<hex8> data=<hex>` |
| `CAL START` | MUT | `CAL START` | `OK CAL START` |
| `CAL STAGE BEGIN` | MUT | `CAL STAGE BEGIN <total_bytes> <crc32hex8>` | `OK CAL STAGE BEGIN next=0` |
| `CAL STAGE WRITE` | MUT | `CAL STAGE WRITE <offset> <hex>` | `OK CAL STAGE WRITE next=<offset+bytes>` |
| `CAL STAGE COMMIT` | MUT | `CAL STAGE COMMIT` | `OK CAL STAGE COMMIT bytes=<n> crc32=<hex8>` |
| `CAL STAGE ABORT` | MUT | `CAL STAGE ABORT` | `OK CAL STAGE ABORT` |

### `PING` (RO)

Liveness check and also a way for the host to refresh the 3 s debug-stream
keepalive if it wants. Reply: `OK PING` with no fields. (The development firmware
handler currently answers `OK PING` without refreshing the debug keepalive; the
refreshing behavior is optional.)

### `INFO` (RO)

Firmware, board and capability identification. Required reply fields:

| Field | Meaning |
| --- | --- |
| `proto` | Protocol version; must be `1`. |
| `fw` | Firmware version string without spaces, e.g. `0.4.0-dev` (the simulated device) or `0.7.0-cadm-dev` (the development firmware handler). |
| `board` | `rp2040` or `rp2350`. |
| `caps` | Comma-separated capability tokens; unknown tokens are ignored by the host. |

Capability tokens for v1: `debug_stream`, `led`, `cal_status`, `cal_read`,
`cal_start`, `cal_stage` (advertised by the development firmware handler and by
the simulated device), plus `cfg` for the host-model-only configuration block
(advertised by the simulated device only; no firmware implements it yet). The
request/reply client state machine lives in
`cad-mouse-core::proto_client` (sequence allocation/wrap, one in-flight request,
500 ms timeout, explicit confirmation gate for mutating commands, reply matching
and typed `INFO`/`STATUS`/`CAL STATUS`/`CAL READ` parsers, covered by 8
mock-transport unit tests). A host must check `caps` before offering a workflow that
needs those commands.

### `STATUS` (RO)

Runtime snapshot. Required reply fields:

| Field | Values | Meaning |
| --- | --- | --- |
| `state` | `BOOT`, `CHECK_SENSORS`, `SENSOR_ERROR`, `SENSOR_RECONNECT`, `CALIBRATION_FROM_FILE`, `CALIBRATE_COLLECT`, `CALIBRATE_COMPUTE`, `RUNNING`, `RUNNING_WITHOUT_CALIBRATION`, `SLEEP` | Firmware state-machine state (`StateMachine::get_state_name()`). |
| `cal_load` | `missing`, `file`, `failed`, `saved`, `save_failed` | Mapping of `Calibration::LoadState` (`NO_FILE_USING_DEFAULTS`, `FROM_FILE`, `CALIBRATION_FAILED`, `CALIBRATION_SUCCESSFUL_SAVED`, `CALIBRATION_SUCCESSFUL_SAVED_FAILED`). |
| `sensor` | `ok`, `error`, `unknown` | Hall-sensor health as last seen by the main loop. |
| `debug_stream` | `0`, `1` | Whether the existing debug stream is currently active. |
| `led_watch` | `0`, `1` | Whether `LED WATCH` live telemetry is currently enabled. |

Hosts must ignore unknown fields and new enum values gracefully.

### `CAL STATUS` (RO)

Describes `/calibration.bin` and, when available, statistics from the last
calibration run in the current uptime:

- `present` — `1` when `/calibration.bin` exists and can be opened, else `0`.
- `bytes` — file size in bytes (`0` when absent). The current `CalibrationData`
  struct (3 magnetic moments + 6 offsets as `float`) is 36 bytes on both RP2040
  and RP2350.
- `crc32` — standard IEEE 802.3 / zlib CRC-32 of the complete file as 8 uppercase
  hex digits (`00000000` when absent). The same CRC-32 is used for restore
  validation.
- Optional last-run statistics, present only when a calibration run has completed
  in RAM since boot (they are **not** persisted): `samples=<n>`,
  `max_stddev_mt=<float>`, `initial_rms_mt=<float>`, `final_rms_mt=<float>`
  (matching the existing "Calibration samples", "max axis stddev", "initial/final
  model RMS error" debug values, in mT).

A missing file is not an error here; it is reported as
`present=0 bytes=0 crc32=00000000`. `ERR storage_error` is returned if the file
exists but reading it failed.

### `CAL READ <offset> <length>` (RO)

Reads a chunk of the current `/calibration.bin` for backup:

- `offset` — decimal `u32`, byte offset from the start of the file.
- `length` — decimal `u32`, `1..=64` (`MAX_CHUNK_BYTES`).
- Reply: `OK CAL READ offset=<offset> len=<length> total=<file bytes> crc32=<file crc32> data=<uppercase hex>`.
  `data` carries exactly `2 × length` hex digits; `crc32` is over the whole file
  so a backup read in chunks can be verified end to end.
- Errors: `bad_args` (length out of range, overflow), `no_calibration` (no file),
  `out_of_range` (offset + length exceeds file size), `storage_error`.

### `CAL START` (MUT)

Starts a fresh calibration through the same state-machine path as the dual long
button press. The host must show a clear confirmation first, warning that a
successful run replaces `/calibration.bin` and that the mouse should be left
still. Reply: `OK CAL START`. Errors: `busy` when not in `RUNNING` /
`RUNNING_WITHOUT_CALIBRATION` or while a calibration is already running or a
restore stage is active; `storage_error` / `calibration_failed` can be reported
later via `STATUS` / debug output. The existing calibration file stays in place
until a new calibration succeeds and is saved; a failed or aborted run never
deletes or corrupts it.

### `CAL STAGE BEGIN <total_bytes> <crc32hex8>` (MUT)

Starts a calibration restore upload:

- `total_bytes` — decimal size of the image, `1..=4096`
  (`MAX_STAGED_CALIBRATION_BYTES`; the current file is 36 bytes). The limit keeps
  staged restores bounded while leaving room for format growth.
- `crc32` — exactly 8 hex digits, CRC-32 of the whole image (used again at
  `CAL STAGE COMMIT`).
- Effect: creates/truncates `/calibration.stage`, sets next expected offset to
  `0`, and records `total_bytes` and the expected CRC-32. `/calibration.bin` is
  not touched.
- Reply: `OK CAL STAGE BEGIN next=0`.
- Errors: `bad_args`, `stage_active` (a stage is already open), `busy`
  (calibration running), `storage_error`.

### `CAL STAGE WRITE <offset> <hex>` (MUT)

Uploads one sequential chunk:

- `offset` — must equal the next expected offset (strictly sequential, no gaps or
  overlaps); `offset + bytes <= total_bytes`.
- `<hex>` — even number of hex digits encoding `1..=64` bytes.
- Effect: appends the bytes to the staging file, updates the running CRC-32 and
  advances the next expected offset.
- Reply: `OK CAL STAGE WRITE next=<offset + bytes>`.
- Errors: `bad_args` (hex format or chunk size), `out_of_range` (offset is not
  the next expected offset, or the chunk would exceed `total_bytes`),
  `no_stage`, `storage_error`. On any error the received byte count is unchanged,
  so the host can resend the same chunk at the same offset.

### `CAL STAGE COMMIT` (MUT)

Finishes a restore. The host must obtain explicit user confirmation before
sending it (or before starting the restore flow).

- Success requires all `total_bytes` to have been written and the running CRC-32
  to equal the value announced in `CAL STAGE BEGIN`. The device flushes the
  staging file, verifies size and CRC-32, then replaces `/calibration.bin` so that
  either the old file or the complete new file is present; a failure at any step
  leaves the existing calibration byte-for-byte intact.
- Reply on success: `OK CAL STAGE COMMIT bytes=<n> crc32=<hex8>`; staging is
  cleared.
- On any commit failure (`stage_incomplete`, `stage_crc_mismatch`,
  `storage_error`, `no_stage`) the staging state is discarded, the stage file is
  removed and `/calibration.bin` is unchanged. The host reports the error and
  must restart from `CAL STAGE BEGIN` to try again.
- After a successful commit the firmware continues to use the existing in-RAM
  calibration until the next boot/reload; the host should tell the user the new
  calibration becomes active after a power cycle (or reload path) and never reset
  the device automatically.

### `CAL STAGE ABORT` (MUT)

Cancels an upload and removes `/calibration.stage`. Idempotent: replies
`OK CAL STAGE ABORT` even if no stage was active. It never modifies
`/calibration.bin`. Hosts should send it on cancel, timeout, or any error during
staging; because it discards state, the host may send it only when it owns or has
just been interacting with a staging flow (not blindly on connect).

## Error codes

| Code | Meaning |
| --- | --- |
| `bad_checksum` | Checksum mismatch; sent with sequence `0`. |
| `bad_line` | Undecodable line/framing; sent with sequence `0` when possible. |
| `bad_args` | Missing/malformed/out-of-range command arguments. |
| `unknown_command` | Command not supported by this firmware. |
| `unsupported_version` | Protocol version in the frame is not `v1`. |
| `busy` | Calibration or another blocking operation is in progress. |
| `no_calibration` | No `/calibration.bin` exists. |
| `out_of_range` | Offset/length outside the file/image, or non-sequential offset. |
| `stage_active` | A calibration restore stage is already open. |
| `no_stage` | No restore stage is open. |
| `stage_incomplete` | Commit attempted before all announced bytes arrived. |
| `stage_crc_mismatch` | Staged image CRC-32 differs from `CAL STAGE BEGIN`. |
| `no_config` | No `/config.bin` exists. |
| `invalid_config` | Staged configuration failed magic/version/CRC-32/range validation. |
| `storage_error` | LittleFS open/read/write/rename failure. |
| `calibration_failed` | Calibration collection/optimization failed; old file kept. |
| `internal` | Unexpected firmware error. |

Error replies use `ERR <error_code> [detail...]`; `detail` is free-form text
(for example `length must be 1..=64` or `offset=32 len=16 total=36`) and must not
contain double spaces. Hosts treat unknown error codes as a generic failure and
display both the code and detail. The constants are exported as
`cad_mouse_core::proto::error_codes`.

## Wire examples

All checksums below are CRC-16/CCITT-FALSE and are asserted by the unit tests in
`cad-mouse-core::proto`.

```text
# Read-only queries
CADM v1 1 PING *8ADC
CADM v1 1 OK PING *9321

CADM v1 2 INFO *21DD
CADM v1 2 OK INFO proto=1 fw=0.4.0-dev board=rp2040 caps=debug_stream,led,cal_status,cal_read,cal_start,cal_stage *34D5

CADM v1 3 STATUS *CFC5
CADM v1 3 OK STATUS state=RUNNING cal_load=file sensor=ok debug_stream=1 led_watch=0 *5614

CADM v1 4 CAL STATUS *EAAE
CADM v1 4 OK CAL STATUS present=1 bytes=36 crc32=1A2B3C4D *2F4C

# Backup: read a 36-byte calibration file in 16-byte chunks (first chunk shown)
CADM v1 5 CAL READ 0 16 *6695
CADM v1 5 OK CAL READ offset=0 len=16 total=36 crc32=1A2B3C4D data=00112233445566778899AABBCCDDEEFF *4FFA

CADM v1 5 CAL READ 32 16 *3A2C
CADM v1 5 ERR out_of_range offset=32 len=16 total=36 *4149

# Fresh calibration (mutating; explicit confirmation required)
CADM v1 6 CAL START *2133
CADM v1 6 OK CAL START *7265

# Restore a 36-byte image with CRC-32 1A2B3C4D (mutating)
CADM v1 7 CAL STAGE BEGIN 36 1A2B3C4D *88F1
CADM v1 7 OK CAL STAGE BEGIN next=0 *28A0

CADM v1 8 CAL STAGE WRITE 0 00112233445566778899AABBCCDDEEFF *F764
CADM v1 8 OK CAL STAGE WRITE next=16 *89AE

CADM v1 9 CAL STAGE COMMIT *7340
CADM v1 9 OK CAL STAGE COMMIT bytes=36 crc32=1A2B3C4D *11BE

CADM v1 10 CAL STAGE ABORT *3DD6
CADM v1 10 OK CAL STAGE ABORT *77C9

# Device-originated error for a corrupted frame
CADM v1 0 ERR bad_checksum *3324
```

## Host-side model

`software/crates/cad-mouse-core/src/proto.rs` implements:

- `crc16_ccitt`, `encode_request`, `encode_ok`, `encode_error`, `decode_line`
- `Command` with `parse`, `encode_body`, `validate`, `is_mutating`
- `Command::CalRead`, `CalStageBegin`, `CalStageWrite`, etc., with bounds checks
  (`MAX_CHUNK_BYTES = 64`, `MAX_STAGED_CALIBRATION_BYTES = 4096`,
  `MAX_LINE_LEN = 256`)
- `parse_fields` for strict `key=value` reply fields and the `error_codes`
  constants

It performs no I/O. Its 8 unit tests cover the standard CRC vector, round-tripping every command variant,
documented example frames, OK/ERR field and detail decoding, malformed/corrupt
frame rejection, argument validation and the read-only/mutating classification.

`software/crates/cad-mouse-core/src/proto_client.rs` adds a transport-agnostic
request/reply state machine on top of the frame model:

- `ProtocolClient::begin` frames read-only commands and refuses mutating commands
  with `ClientError::ConfirmationRequired`; only `ProtocolClient::begin_confirmed`
  (called from an explicit user-confirmed UI action) lets a mutating command
  through.
- One request may be in flight at a time; sequence numbers start at `1`, wrap
  from `65535` to `1` and never use `0`. `REPLY_TIMEOUT_MS = 500`; the caller
  polls `poll_timeout(now_ms)` to learn when a request expired.
- `handle_line(line, now_ms)` ignores non-`CADM` lines (debug log, `LED ...`),
  validates frames, matches `OK`/`ERR` replies by sequence number and requested
  command name, and keeps the pending request on corrupt/sequence-0 frames. A
  matched reply that arrives at or after its `deadline_ms` is classified as
  `LateReply` (the pending slot is cleared and the serial worker reports a
  timeout), so a late answer can never resolve an expired request. The pending
  slot is also cleared when the device sends a `Command` frame
  (`ProtocolViolation`).
- Typed parsers `parse_info`, `parse_status`, `parse_cal_status` (including
  optional last-run statistics) and `parse_cal_read` validate the documented
  reply fields and `CAL READ` chunk bounds.

Its 9 unit tests drive a mock device over encoded request/reply frames (read-only
exchange with interleaved log lines, mutating-command gate, error/timeout/stale/
corrupt-reply classification, late replies at the deadline, sequence wrap,
protocol violations such as a device-sent command frame, and all typed parsers
including malformed-field rejection). The module performs no I/O; the
serial worker drives it as described under
[Host integration](#host-integration-implemented).

`software/crates/cad-mouse-core/src/proto_calibration.rs` adds the pure
calibration-transfer helpers:

- `crc32` — standard IEEE 802.3 / zlib CRC-32 (test vector
  `crc32(b"123456789") = 0xCBF43926`) used for `CAL STATUS` / `CAL READ` /
  `CAL STAGE BEGIN`.
- `build_backup_requests(total_bytes)` — sequential `CAL READ` requests in
  `1..=64`-byte chunks for a calibration file.
- `assemble_backup(&[CalReadReply])` — verifies contiguous offsets, consistent
  `total`/`crc32`, chunk lengths, complete coverage and the final CRC-32, then
  returns the reassembled bytes.
- `build_restore_plan(image)` — validates the image size and returns
  `RestorePlan { total_bytes, crc32, commands }` containing `CAL STAGE BEGIN`,
  sequential `CAL STAGE WRITE` chunks and `CAL STAGE COMMIT`; every command in
  the plan is mutating and must go through `begin_confirmed` after user
  confirmation.

Its 4 unit tests include an end-to-end two-way mock-device exchange over the
actual encoded frames: `CAL STATUS` → chunked backup `CAL READ` → verified
`assemble_backup`; restore planning and confirmed staged upload → verified
commit; tampered-CRC, incomplete-commit and abort cases all leaving the mock
device's existing calibration bytes unchanged; and invalid image/backup
rejection. Workspace total is 193 tests (117 core + 76 studio); the core
protocol/model tests use mock devices only and no hardware has run the protocol
yet.

## Host integration (implemented)

`software/crates/cad-mouse-studio/src/serial_worker.rs` integrates the host model
with the serial port:

- `CadmRouter` wraps `ProtocolClient` on the serial worker thread. `handle_line`
  consumes only lines starting with `CADM ` and returns every other line to the
  existing debug/LED path, so `DBG ...`, `LED ...` and `LED LIVE ...` keep working
  unchanged while a request is pending.
- Read-only requests use `CadmRequest::Read`; mutating requests use
  `CadmRequest::Confirmed`, which calls `ProtocolClient::begin_confirmed`. The
  worker never upgrades a read into a mutation and never retries a mutating
  command. A single TX queue serializes debug keepalive, LED and `CADM` writes so
  frames are never interleaved on the wire, and the client stays single-in-flight
  with the 500 ms reply timeout.
- Typed `CadmEvent` outcomes (matched reply, device error, frame/invalid-frame and
  unexpected-reply diagnostics, protocol violation, timeout, rejected, write
  failure, cancellation) are forwarded to the UI without blocking. Device-originated
  frame errors and invalid/unexpected frames are non-terminal diagnostics; matched
  errors, protocol violations, timeouts, rejected/write-failed/cancelled requests are
  terminal for the active operation.

### Simulated CADM device

The `SIMULATED` serial port answers `PING`, `INFO`, `STATUS`, `CAL STATUS`,
`CAL READ`, `CAL START`, the full `CAL STAGE BEGIN/WRITE/COMMIT/ABORT` flow, and
the `CFG` block (`CFG STATUS`, `CFG READ`, `CFG RESET`, `CFG STAGE ...`).
Its `INFO` advertises
`debug_stream,led,cal_status,cal_read,cal_start,cal_stage,cfg` and
`fw=0.4.0-dev`; it starts with a synthetic 36-byte calibration image and a stored
84-byte configuration block containing the factory defaults, enforces sequential
offsets, size, CRC-32 and block validation at commit, rejects a second
`CAL START` with busy until the port is reopened, and treats `ABORT` as
idempotent. Failed or aborted stages discard only the staged data and leave the
current calibration/config bytes unchanged. Reconnecting resets the simulator to
its defaults.

### Device & Calibration tab

`software/crates/cad-mouse-studio/src/calibration_view.rs` implements the tab and
its state machine:

- **Connection and status:** on each new connection (generation change) the app
  automatically performs only the read-only sequence `INFO` → `STATUS` →
  `CAL STATUS`. It displays firmware/board/capabilities, state, calibration load,
  sensor health, stream flags, calibration size/CRC-32/presence and optional
  last-run statistics. No mutating command and no calibration data read is issued
  on connect or startup.
- **Capability gating:** workflows are enabled only when `INFO caps` advertises
  what they need: backup requires `cal_status` + `cal_read`; restore preview
  requires `cal_status`; confirmed restore additionally requires `cal_stage`;
  fresh calibration requires `cal_start`. Missing capabilities or a missing
  `INFO` reply disable the corresponding controls with an explanation. Unknown
  capability tokens are ignored.
- **Verified backup:** `CAL STATUS` → `build_backup_requests` → sequential
  `CAL READ` chunks → `assemble_backup` → re-check size and CRC-32 against
  `CAL STATUS` → save image plus sidecar. The backup path must be non-empty and
  must not already exist (nor may its sidecar); existing files are never
  overwritten. The image must be `1..=4096` bytes. The sidecar path is the exact
  image path with `.crc32` appended (`calibration.bin` →
  `calibration.bin.crc32`) and its body is strictly
  `CRC32 <8 uppercase hex>\n` (a single trailing LF or CRLF is accepted, no other
  text, lowercase hex or bare CR). If saving the sidecar fails, the new image is
  removed. Cancel or any verification/read error writes no file.
- **Restore validation and preview:** the chosen file is loaded and validated
  locally (non-empty path, size `1..=4096`, strict sidecar present and matching
  image CRC-32) before any device command. A fresh `CAL STATUS` is then compared
  with the file: presence, byte count, size delta (`file − device`), CRC-32
  equality, and a byte-level diff when the current image bytes are cached in the
  session (for example after a backup). An identical file disables restore.
  Tampered images, wrong/missing/lowercase sidecars and oversized or empty
  images are rejected with no device command.
- **Confirmed restore:** the preview has a *Review & confirm restore...* dialog
  requiring a checked confirmation box before anything is sent. After
  confirmation the host re-reads `CAL STATUS` and compares the device identity
  `(present, bytes, crc32)` with the preview identity. If it changed, the
  operation stops with nothing written and the preview is cleared. Only then are
  `CAL STAGE BEGIN`, sequential `CAL STAGE WRITE` chunks and `CAL STAGE COMMIT`
  sent via `CadmRequest::Confirmed` (single allowed path). A pre-write cancel sends
  no mutation. A cancel after `BEGIN`/while a `WRITE` is in flight, or any error
  during `WRITE`/`COMMIT`, sends `CAL STAGE ABORT`; an uncertain `BEGIN` outcome
  (timeout, cancellation, protocol violation or write failure, since a failed
  write may still have delivered the line) also sends `ABORT`, while an explicit
  `BEGIN` rejection or device error means no stage was opened. A successful
  commit clears the preview, updates the cached current bytes and refreshes
  device status; if a subsequent status refresh fails the commit result is kept
  and a warning is shown. If `COMMIT` itself has an uncertain outcome (timeout,
  cancellation, protocol violation or write failure), abort completion does not
  claim the previous calibration is in use: stale status/cache/preview are
  invalidated, device status is refreshed, and the user is told the COMMIT
  outcome is unknown. Definitive `COMMIT` rejection keeps the previous
  calibration wording.
- **Disconnect / cancel safety:** only one operation (`Refresh`, `Backup`,
  `PreviewRestore`, `Restore` or `CalStart`) can be active. A generation change or
  disconnect resets session state. If a restore had progressed past the
  post-confirm `CAL STATUS` re-check, the UI warns that the staging file may stay
  active on the device until its 30 s idle timeout or a device reset; if
  `CAL STAGE ABORT` itself fails, a similar warning is shown.
- **Fresh calibration:** *Start fresh calibration...* opens a separate
  confirmation checkbox dialog; only on confirm is `CAL START` sent via
  `CadmRequest::Confirmed`, followed by a read-only status refresh. Device errors
  or explicit rejections (for example `busy`) are reported as not accepted;
  timeout, cancellation, protocol violation and `WriteFailed` (which may occur
  after the line reached the device) are reported as an unknown outcome that
  requires a status refresh before retrying.

Automated studio tests cover the sidecar format, backup save/load and overwrite
protection, tampered/empty/oversized rejection, byte diff and preview comparison,
calibration identity matching, capability gating, post-confirm identity mismatch,
and an end-to-end simulated-serial state-machine flow (auto refresh, verified
backup, tampered-file refusal, alternate multi-chunk preview, cancel during a
`WRITE` with `ABORT` leaving calibration intact, confirmed restore verified by a
read-back, and `CAL START` accepted/busy). Interactive GUI acceptance on
`--simulate-serial` was performed on 2026-12-25 (auto-refresh status, verified
backup and overwrite refusal, tampered-file refusal, preview/diff, confirmed
restore with read-back, cancel during a `WRITE` with `ABORT`, and `CAL START`
accepted/busy), which also surfaced and verified the fix in `ab11a4e` that
replaces the pending "refreshing..." status text once the follow-up refresh
finishes. Hardware sessions have not yet been run; hardware needs the Phase 1
firmware handler and explicit consent.

## Coexistence with the current firmware serial interface

- The existing listener in `firmware/src/main.cpp` already assembles lines up to
  256 bytes, strips `\r`, and dispatches `LED ...` and `DBG ...`. Adding `CADM `
  dispatch there keeps the existing commands and debug log output unchanged.
- `CADM` replies go through the same non-blocking TX ring as debug output. They
  are available whenever `DEBUG_STREAM_ENABLE 1` is compiled in, regardless of
  whether debug streaming (`DBG ON`) is active; a host does not need to enable
  debug streaming to query `INFO`, `STATUS` or `CAL ...`. While `CADM_PROTOCOL_ENABLE`
  is enabled the firmware keeps a 512-byte reserve (`kDebugStreamReplyReserve`)
  free in the ring: debug samples, log text and LED snapshots stop short of it,
  and `CADM` replies are enqueued into that reserve, so a valid request's reply
  fits even during a sample burst without blocking the control loop.
- Debug samples are still emitted at up to 20 Hz during a command exchange; the
  host line parser ignores non-`CADM` lines and matches replies by sequence number.
- The 3 s `DBG ON`/`DBG PING` keepalive expiry only stops streaming and
  `LED WATCH`; it does not by itself abort a restore stage. The firmware removes
  any unfinished `/calibration.stage` on boot (and finishes an interrupted swap
  from `/calibration.bak`), and discards a stage that receives no
  `CAL STAGE WRITE`/`COMMIT`/`ABORT` for 30 s (`kStageIdleTimeoutMs`, enforced by
  `Handler::poll(now)` in the main loop) without touching `/calibration.bin`.

## Configuration block `CFG` (host model and simulated device; firmware pending)

The validated `/config.bin` block is specified here and implemented on the host
(`cad-mouse-core::proto` / `proto_client` / `proto_cfg`) and in the simulated
serial device only. **No firmware implements `CFG` yet**; a real device answers
`unknown_command` until a separate development build adds the block with explicit
user consent. `CFG` is advertised by the `cfg` capability token, which hosts must
check before using the workflow.

Commands:

- `CFG STATUS` (RO) → `OK CFG STATUS present=<0|1> bytes=<n> crc32=<hex8> source=<stored|factory>`.
  `source=stored` only when `/config.bin` exists and decodes as a valid block;
  missing or corrupt files report `source=factory` (the device runs factory
  defaults).
- `CFG READ <offset> <length>` (RO, `1..=64` bytes) → same shape as `CAL READ`:
  `OK CFG READ offset=<n> len=<n> total=<n> crc32=<hex8> data=<hex>`, with
  errors `no_config`, `out_of_range`, `bad_args`.
- `CFG RESET` (MUT) → erases `/config.bin` and restores factory defaults:
  `OK CFG RESET source=factory`; errors `busy`, `stage_active`, `storage_error`.
- `CFG STAGE BEGIN <total_bytes> <crc32hex8>` (MUT, `1..=256` bytes) →
  `OK CFG STAGE BEGIN next=0`; errors `bad_args`, `stage_active`, `busy`,
  `storage_error`.
- `CFG STAGE WRITE <offset> <hex>` (MUT, sequential `1..=64`-byte chunks) →
  `OK CFG STAGE WRITE next=<n>`; errors `bad_args`, `out_of_range`, `no_stage`,
  `storage_error`.
- `CFG STAGE COMMIT` (MUT) → verifies size, CRC-32 and block validation, then
  atomically replaces `/config.bin`: `OK CFG STAGE COMMIT bytes=<n> crc32=<hex8>`;
  on failure (`stage_incomplete`, `stage_crc_mismatch`, `invalid_config`,
  `no_stage`, `storage_error`) discards the stage and leaves any stored config
  byte-for-byte intact.
- `CFG STAGE ABORT` (MUT) → discards the stage, idempotent, never touches
  `/config.bin`.

Version 1 block layout (84 bytes, little-endian):

| Offset | Size | Field |
| --- | --- | --- |
| 0 | 4 | magic `CMCF` |
| 4 | 2 | format version (`1`) |
| 6 | 2 | total block length (`84`) |
| 8 | 4 | deadzone translation threshold (`f32`, `0.0..=0.5`) |
| 12 | 4 | deadzone rotation threshold (`f32`, `0.0..=0.5`) |
| 16 | 4 | isolation power (`f32`, `0.25..=8.0`) |
| 20 | 4 | sleep timeout in ms (`u32`, `1000..=3600000`) |
| 24 | 48 | 12 normalization limits (`f32`, `0.05..=100.0`): `x_max, x_min, y_max, y_min, z_max, z_min, rx_max, rx_min, ry_max, ry_min, rz_max, rz_min` |
| 72 | 6 | `axis_map` (permutation of `0..=5`) |
| 78 | 1 | `axis_invert` bitmask (bits 0..=5; bits 6..=7 must be 0) |
| 79 | 1 | reserved (must be 0) |
| 80 | 4 | CRC-32/IEEE of bytes `0..80` |

Factory defaults match `firmware/include/config.h` (`deadzone_translation=0.05`,
`deadzone_rotation=0.05`, `isolation_power=3.0`, `sleep_timeout_ms=60000`, the
`NORMALIZATION_*` limits, identity `axis_map`, `axis_invert=0`). `AXIS_LIMIT`
remains fixed in the HID report descriptor and is not runtime-editable.

`cad-mouse-core::proto_cfg` provides `CfgBlock` (validate/encode/decode with
magic, version, length, CRC-32 and range/permutation checks; corruption or invalid
fields are rejected so callers fall back to factory defaults),
`build_cfg_write_plan` (staged commands, all mutating and confirmation-gated),
`build_cfg_backup_requests` and `assemble_cfg_backup`; unit tests include a
mock-device backup/write/reject/reset flow. A GUI tab for `CFG` is not added yet.

`v1` hosts reject or ignore unknown commands/capabilities; firmware without the
`cfg` capability must not receive `CFG` requests.

The PC-side **Profiles (PC)** tab is independent of this protocol: it stores
host-only axis remapping and per-application rules in a local JSON file and
sends nothing to the mouse, so it works with the unchanged firmware.

## Firmware handler (development build; hardware testing pending consent)

The handler was implemented for a separate development build (PlatformIO envs
`RP2040_cadm_dev` / `RP2350_cadm_dev`, which extend the stable envs with
`-DCADM_PROTOCOL_ENABLE=1`; default is `0`). The stable `RP2040` / `RP2350`
builds are unchanged and compile the handler out. No hardware has run it yet.

1. **Frames and dispatch** *(done)* — `firmware/lib/cadm_protocol/cadm_protocol.{h,cpp}`
   is Arduino-free C++ validated by host tests; `firmware/src/main.cpp` dispatches
   `CADM ` lines inside `debug_stream_handle_command` after `LED` and before
   `DBG`, leaving existing commands unchanged. Overlong lines that started with
   `CADM ` get a throttled sequence-0 `bad_line` on newline. Sequence-0 frame
   errors are rate-limited to one per 200 ms (`kErrorReplyThrottleMs`). Replies
   use the 512-byte TX-ring reply reserve described above.
2. **Read-only commands** *(done)* — `PING`, `INFO`, `STATUS`, `CAL STATUS`,
   `CAL READ` from live firmware state. `INFO` reports `fw=0.7.0-cadm-dev`,
   `board=rp2040|rp2350` (from `BOARD_RP2350`), and all six capability tokens.
   `STATUS` maps the state machine, calibration load state, last hall-sensor read
   (`unknown` before the first read; `error` in `SENSOR_ERROR`/`SENSOR_RECONNECT`),
   debug-stream and LED-watch flags. `CAL STATUS` reports the file size and
   CRC-32 of `/calibration.bin` (or `present=0 bytes=0 crc32=00000000`); it does
   not emit the optional last-run statistics. `PING` does not refresh the debug
   keepalive (optional in the spec).
3. **Staging manager** *(done)* — `/calibration.stage` with strictly sequential
   `CAL STAGE WRITE` offsets, running CRC-32, 30 s idle timeout via
   `Handler::poll(now)`, boot cleanup, and re-read size/CRC-32 verification before
   replacement. `COMMIT` swaps `/calibration.bin` via `/calibration.bak` and
   rolls back on failure; boot cleanup restores the backup when the main file is
   missing and removes stale stage/backup files. A failed, incomplete, tampered or
   expired stage leaves the existing calibration bytes intact.
4. **Fresh calibration trigger** *(done)* — `CAL START` is accepted only in
   `RUNNING` / `RUNNING_WITHOUT_CALIBRATION` with no active stage or pending
   request and sets a deferred flag. The main loop consumes it after combo-button
   handling (re-checking the state first) and performs the same `BTN_COMBO` LED
   action plus `enter_CALIBRATE_COLLECT()` transition as the dual long button
   press.
5. **Verification without hardware** *(done)* — both dev environments and both
   stable environments build with PlatformIO; the stable ELFs do not contain the
   handler. `firmware/test/host/test_cadm_protocol.cpp` uses an in-memory storage
   fake and passes 136 checks with `-Wall -Wextra -Werror`, covering CRC vectors,
   every wire example in this document, all commands, error/throttling paths,
   staging/rollback/cleanup/timeout/abort, and `CAL START` state rules.
6. **Hardware check** *(pending explicit consent)* — no flashing or hardware
   session has happened. A mouse running a dev build still needs to be checked
   under explicit consent: read-only queries, backup CRC vs host, confirmed
   restore, aborted/tampered restore leaving calibration intact.

## Original implementation plan (for reference)

1. Add `CADM` line dispatch in `debug_stream_handle_command`: parse and validate
   the frame (CRC-16/CCITT-FALSE), dispatch read-only queries first (`PING`,
   `INFO`, `STATUS`, `CAL STATUS`, `CAL READ`), reply through a reply-priority
   enqueue helper.
2. Add a staging manager backed by `/calibration.stage` with sequential writes,
   running CRC-32, a 30 s idle timeout and boot-time cleanup; implement
   `CAL STAGE BEGIN/WRITE/COMMIT/ABORT` with validation before the existing
   `/calibration.bin` is replaced and rollback-safe replacement.
3. Add `CAL START` as a deferred flag consumed by the main loop (same path as the
   dual long button press), only when in `RUNNING`/`RUNNING_WITHOUT_CALIBRATION`
   and no calibration/stage is active; all existing `DEBUG_*` flags stay `0`.
4. Host integration *(implemented in Phase 2)*: serial worker line router,
   request/response matching by sequence with 500 ms timeout, read-only device
   info panel, and a calibration tab where every mutating command sits behind an
   explicit confirmation dialog (backup downloads `/calibration.bin` + CRC-32;
   restore validates file size, CRC-32 and on-device `CAL STATUS` before commit).
   Never auto-send mutating commands and never reset the mouse automatically.

Acceptance for Milestone 4 (from `PLAN.md`): two-way protocol tests with a mock
transport; on hardware, every mutating command is confirmed by the user, a backup
is read back and verified, and a failed restore leaves the existing calibration
intact. The mock-transport part is covered by the host-model unit tests
(`proto_client` and `proto_calibration`), the full host workflow by the
simulated-device tests in `serial_worker` and `calibration_view` plus the
interactive `--simulate-serial` GUI session on 2026-12-25, and the device side by
the host-side firmware handler test. On-hardware verification remains pending and
happens only with explicit user consent.
