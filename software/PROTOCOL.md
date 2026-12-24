# CAD Mouse MK2 Device Protocol — `CADM v1` (design)

Status: **host-side model implemented, firmware handler not yet implemented.**
The Rust model lives in `cad-mouse-core::proto` (covered by unit tests). Nothing in
the GUI sends these commands yet, and no firmware for them has been built or flashed.
Firmware support will be developed on a separate development build and flashed only
with explicit user consent; the stable firmware in `firmware/Stable_Firmware_RP2040/`
is never touched.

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
keepalive if it wants. Reply: `OK PING` with no fields.

### `INFO` (RO)

Firmware, board and capability identification. Required reply fields:

| Field | Meaning |
| --- | --- |
| `proto` | Protocol version; must be `1`. |
| `fw` | Firmware version string without spaces, e.g. `0.3.0-dev`. |
| `board` | `rp2040` or `rp2350`. |
| `caps` | Comma-separated capability tokens; unknown tokens are ignored by the host. |

Capability tokens planned for v1: `debug_stream`, `led`, `cal_status`, `cal_read`,
`cal_start`, `cal_stage`. The request/reply client state machine lives in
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
CADM v1 2 OK INFO proto=1 fw=0.3.0-dev board=rp2040 caps=debug_stream,led,cal_status,cal_read,cal_start,cal_stage *AC7F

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

It performs no I/O and is not yet wired to the serial worker or GUI. Its 8 unit
tests cover the standard CRC vector, round-tripping every command variant,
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
- `handle_line` ignores non-`CADM` lines (debug log, `LED ...`), validates frames,
  matches `OK`/`ERR` replies by sequence number and requested command name, keeps
  the pending request on corrupt/sequence-0 frames, and clears it on a matched
  reply, matched error, protocol violation or timeout.
- Typed parsers `parse_info`, `parse_status`, `parse_cal_status` (including
  optional last-run statistics) and `parse_cal_read` validate the documented
  reply fields and `CAL READ` chunk bounds.

Its 8 unit tests drive a mock device over encoded request/reply frames (read-only
exchange with interleaved log lines, mutating-command gate, error/timeout/stale/
corrupt-reply classification, sequence wrap, protocol violations, and all typed
parsers including malformed-field rejection). The module performs no I/O and is
not yet connected to the serial worker or GUI.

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
rejection. Workspace total is 91 tests (72 core + 19 studio); these tests are
host-model tests only — no hardware has run the protocol yet.

## Coexistence with the current firmware serial interface

- The existing listener in `firmware/src/main.cpp` already assembles lines up to
  256 bytes, strips `\r`, and dispatches `LED ...` and `DBG ...`. Adding `CADM `
  dispatch there keeps the existing commands and debug log output unchanged.
- `CADM` replies go through the same non-blocking TX ring as debug output. They
  are available whenever `DEBUG_STREAM_ENABLE 1` is compiled in, regardless of
  whether debug streaming (`DBG ON`) is active; a host does not need to enable
  debug streaming to query `INFO`, `STATUS` or `CAL ...`.
- Debug samples are still emitted at up to 20 Hz during a command exchange; the
  host line parser ignores non-`CADM` lines and matches replies by sequence number.
- The 3 s `DBG ON`/`DBG PING` keepalive expiry only stops streaming and
  `LED WATCH`; it does not by itself abort a restore stage. Firmware must
  however clear/remove any unfinished `/calibration.stage` on boot, and a stage
  that receives no `CAL STAGE WRITE`/`COMMIT`/`ABORT` for a bounded time should
  be discarded by the firmware (planned idle timeout: 30 s) without touching
  `/calibration.bin`.

## Reserved for phase 5 (not part of v1)

A small validated configuration block would use the same framing with new
`CFG ...` commands (for example `CFG STATUS`, `CFG READ`, `CFG STAGE ...`) and
would be advertised via a new `INFO caps` token. `v1` hosts must reject or ignore
unknown commands/capabilities; no configuration commands are implemented or
accepted in v1. `AXIS_LIMIT` remains fixed in the HID report descriptor and is
not runtime-editable.

## Implementation plan (firmware, separate development build)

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
4. Host integration: serial worker line router, request/response matching by
   sequence with 500 ms timeout, read-only device info panel, and a calibration
   tab where every mutating command sits behind an explicit confirmation dialog
   (backup downloads `/calibration.bin` + CRC-32; restore validates file size,
   CRC-32 and on-device `CAL STATUS` before commit). Never auto-send mutating
   commands and never reset the mouse automatically.

Acceptance for Milestone 4 (from `PLAN.md`): two-way protocol tests with a mock
transport; on hardware, every mutating command is confirmed by the user, a backup
is read back and verified, and a failed restore leaves the existing calibration
intact. The mock-transport part is covered by the host-model unit tests
(`proto_client` and `proto_calibration`); hardware testing happens only with
explicit user consent.
