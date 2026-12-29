#pragma once

// CADM v1 device protocol (device side).
//
// Development-only handler behind CADM_PROTOCOL_ENABLE (default 0). The pure
// protocol code has no Arduino dependencies so it can be exercised by the host
// test in firmware/test/host/. Stable RP2040/RP2350 builds compile everything
// out and keep the original serial behavior.
#ifndef CADM_PROTOCOL_ENABLE
#define CADM_PROTOCOL_ENABLE 0
#endif

#include <stddef.h>
#include <stdint.h>

namespace Cadm {
constexpr uint16_t kProtocolVersion = 1;
constexpr size_t kMaxLineLen = 256;
constexpr size_t kMaxChunkBytes = 64;
constexpr uint32_t kMaxStagedCalibrationBytes = 4096;
constexpr uint32_t kStageIdleTimeoutMs = 30000;
constexpr uint32_t kErrorReplyThrottleMs = 200;

constexpr const char* kCalibrationPath = "/calibration.bin";
constexpr const char* kStagePath = "/calibration.stage";
constexpr const char* kBackupPath = "/calibration.bak";

constexpr const char* kFirmwareVersion = "0.7.0-cadm-dev";
constexpr const char* kCapabilities = "debug_stream,led,cal_status,cal_read,cal_start,cal_stage";

// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no final XOR).
uint16_t crc16_ccitt(const char* data, size_t len);

// Standard IEEE 802.3 / zlib CRC-32 helpers. `crc32_update` takes and returns
// the raw (non-finalized) accumulator; start with 0xFFFFFFFF and XOR the result
// with 0xFFFFFFFF when finished. `crc32` does both steps for a whole buffer.
uint32_t crc32_update(uint32_t raw_crc, const uint8_t* data, size_t len);
uint32_t crc32(const uint8_t* data, size_t len);

// Minimal filesystem boundary used by the handler. The firmware implementation
// wraps LittleFS; host tests use an in-memory fake.
class Storage {
public:
    virtual ~Storage() = default;
    virtual bool exists(const char* path) = 0;
    // Returns false on I/O error; `out` is 0 when the file is absent.
    virtual bool size(const char* path, uint32_t& out) = 0;
    // Creates or truncates `path` to zero bytes.
    virtual bool create(const char* path) = 0;
    // Appends bytes at the current end of `path` and flushes.
    virtual bool append(const char* path, const uint8_t* data, uint32_t len) = 0;
    // Reads exactly `len` bytes at `offset`; false on short read or error.
    virtual bool read(const char* path, uint32_t offset, uint8_t* out, uint32_t len) = 0;
    virtual bool flush(const char* path) = 0;
    // Removes `path`; true when the file is absent afterwards.
    virtual bool remove(const char* path) = 0;
    // Renames `from` to `to`; must fail without changing anything if `to` exists.
    virtual bool rename(const char* from, const char* to) = 0;
};

enum class CommandKind : uint8_t {
    Ping,
    Info,
    Status,
    CalStatus,
    CalRead,
    CalStart,
    CalStageBegin,
    CalStageWrite,
    CalStageCommit,
    CalStageAbort,
};

struct ParsedFrame {
    uint16_t seq{0};
    CommandKind kind{CommandKind::Ping};
    uint32_t offset{0};
    uint32_t length{0};
    uint32_t total{0};
    uint32_t crc{0};
    uint8_t data[kMaxChunkBytes]{};
    uint32_t data_len{0};
};

struct DeviceStatus {
    const char* state_name{"BOOT"};
    const char* cal_load{"missing"};
    const char* sensor{"unknown"};
    bool debug_stream{false};
    bool led_watch{false};
    bool fs_ready{false};
    const char* fw_version{kFirmwareVersion};
    const char* board{"rp2040"};
};

class Handler {
public:
    explicit Handler(Storage& storage);

    // Removes any unfinished stage file and restores `/calibration.bin` from a
    // leftover swap backup if needed. Call once at boot before serving lines.
    void boot_cleanup();

    // Call regularly from the control loop: enforces the 30 s stage idle timeout.
    void poll(uint32_t now_ms);

    // Handles one `CADM ...` line (without trailing newline). Returns true when
    // a reply was formatted into `reply` (without trailing newline) and should be
    // transmitted. Device-originated seq=0 errors are throttled and may return
    // false to protect the serial link from line noise.
    bool handle_line(const char* line, uint32_t now_ms, const DeviceStatus& status, char* reply, size_t reply_cap);

    // Emits a throttled `bad_line` error for overlong frames that were dropped by
    // the input line buffer before reaching handle_line().
    bool handle_overlong(uint32_t now_ms, char* reply, size_t reply_cap);

    // Deferred CAL START: set by an accepted `CAL START`, consumed by the main
    // loop which performs the same transition as the dual long button press.
    bool take_cal_start_request();

    bool stage_active() const { return m_stage_active; }
    uint32_t stage_next_offset() const { return m_stage_next; }

private:
    Storage& m_storage;

    bool m_stage_active{false};
    uint32_t m_stage_total{0};
    uint32_t m_stage_expected_crc{0};
    uint32_t m_stage_next{0};
    uint32_t m_stage_crc_raw{0xFFFFFFFFu};
    uint32_t m_stage_last_activity_ms{0};
    bool m_cal_start_requested{false};

    bool m_throttle_sent{false};
    uint32_t m_throttle_last_ms{0};

    bool dispatch(const ParsedFrame& frame, uint32_t now_ms, const DeviceStatus& status, char* reply, size_t reply_cap);
    bool handle_cal_read(const ParsedFrame& frame, const DeviceStatus& status, char* reply, size_t reply_cap);
    bool handle_cal_status(uint16_t seq, const DeviceStatus& status, char* reply, size_t reply_cap);
    bool handle_cal_stage_begin(const ParsedFrame& frame, uint32_t now_ms, const DeviceStatus& status, char* reply, size_t reply_cap);
    bool handle_cal_stage_write(const ParsedFrame& frame, uint32_t now_ms, char* reply, size_t reply_cap);
    bool handle_cal_stage_commit(uint16_t seq, char* reply, size_t reply_cap);
    bool handle_cal_stage_abort(uint16_t seq, char* reply, size_t reply_cap);

    bool throttle_allows(uint32_t now_ms);
    void discard_stage();
    bool compute_file_crc(const char* path, uint32_t size, uint32_t& out_crc);
    void clear_stage_state();
};
} // namespace Cadm
