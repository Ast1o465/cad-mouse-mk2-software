#include "cadm_protocol.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#if CADM_PROTOCOL_ENABLE

namespace Cadm {
namespace {
constexpr size_t kMaxTokens = 10;

struct Token {
    const char* start{nullptr};
    size_t len{0};
};

bool token_is(const Token& token, const char* text)
{
    const size_t len = strlen(text);
    return token.len == len && memcmp(token.start, text, len) == 0;
}

int hex_digit(char ch)
{
    if (ch >= '0' && ch <= '9') {
        return ch - '0';
    }
    if (ch >= 'a' && ch <= 'f') {
        return 10 + (ch - 'a');
    }
    if (ch >= 'A' && ch <= 'F') {
        return 10 + (ch - 'A');
    }
    return -1;
}

// Strict decimal u32: digits only, no sign, overflow rejected.
bool parse_u32(const char* text, size_t len, uint32_t& out)
{
    if (len == 0 || len > 10) {
        return false;
    }
    uint64_t value = 0;
    for (size_t i = 0; i < len; ++i) {
        if (text[i] < '0' || text[i] > '9') {
            return false;
        }
        value = value * 10u + static_cast<uint64_t>(text[i] - '0');
    }
    if (value > 0xFFFFFFFFull) {
        return false;
    }
    out = static_cast<uint32_t>(value);
    return true;
}

bool parse_hex_exact(const char* text, size_t len, size_t hex_digits, uint32_t& out)
{
    if (len != hex_digits) {
        return false;
    }
    uint32_t value = 0;
    for (size_t i = 0; i < len; ++i) {
        const int digit = hex_digit(text[i]);
        if (digit < 0) {
            return false;
        }
        value = (value << 4) | static_cast<uint32_t>(digit);
    }
    out = value;
    return true;
}

bool parse_hex_bytes(const char* text, size_t len, uint8_t* out, uint32_t& out_len)
{
    if (len < 2 || (len % 2) != 0 || len > (kMaxChunkBytes * 2)) {
        return false;
    }
    const size_t bytes = len / 2;
    for (size_t i = 0; i < bytes; ++i) {
        const int high = hex_digit(text[i * 2]);
        const int low = hex_digit(text[i * 2 + 1]);
        if (high < 0 || low < 0) {
            return false;
        }
        out[i] = static_cast<uint8_t>((high << 4) | low);
    }
    out_len = static_cast<uint32_t>(bytes);
    return true;
}

void format_hex_upper(const uint8_t* data, size_t len, char* out, size_t out_cap)
{
    static const char kDigits[] = "0123456789ABCDEF";
    if (out_cap == 0) {
        return;
    }
    size_t pos = 0;
    for (size_t i = 0; i < len && pos + 2 < out_cap; ++i) {
        out[pos++] = kDigits[(data[i] >> 4) & 0x0F];
        out[pos++] = kDigits[data[i] & 0x0F];
    }
    out[pos] = '\0';
}

// Formats `CADM v1 <seq> <body> *<CRC16>` and appends the checksum.
bool format_frame(uint16_t seq, const char* body, char* reply, size_t reply_cap)
{
    if (reply == nullptr || reply_cap < 16 || body == nullptr) {
        return false;
    }
    const int written = snprintf(reply, reply_cap, "CADM v1 %u %s", static_cast<unsigned>(seq), body);
    if (written <= 0 || static_cast<size_t>(written) + 6 >= reply_cap) {
        reply[0] = '\0';
        return false;
    }
    const size_t body_len = static_cast<size_t>(written);
    const uint16_t crc = crc16_ccitt(reply, body_len);
    const int tail = snprintf(reply + body_len, reply_cap - body_len, " *%04X", static_cast<unsigned>(crc));
    if (tail != 6) {
        reply[0] = '\0';
        return false;
    }
    return true;
}

bool format_ok(uint16_t seq, char* reply, size_t reply_cap, const char* fmt, ...)
{
    char body[kMaxLineLen];
    va_list args;
    va_start(args, fmt);
    const int written = vsnprintf(body, sizeof(body), fmt, args);
    va_end(args);
    if (written <= 0 || static_cast<size_t>(written) >= sizeof(body)) {
        return false;
    }
    return format_frame(seq, body, reply, reply_cap);
}

bool format_err(uint16_t seq, const char* code, const char* detail, char* reply, size_t reply_cap)
{
    char body[kMaxLineLen];
    int written = 0;
    if (detail != nullptr && detail[0] != '\0') {
        written = snprintf(body, sizeof(body), "ERR %s %s", code, detail);
    }
    else {
        written = snprintf(body, sizeof(body), "ERR %s", code);
    }
    if (written <= 0 || static_cast<size_t>(written) >= sizeof(body)) {
        return false;
    }
    return format_frame(seq, body, reply, reply_cap);
}

enum class ParseOutcome : uint8_t {
    Ok,
    BadLine,
    BadChecksum,
    UnsupportedVersion,
    UnknownCommand,
    BadArgs,
};

struct ParseResult {
    ParseOutcome outcome{ParseOutcome::BadLine};
    uint16_t seq{0};
    const char* detail{""};
    ParsedFrame frame{};
};

ParseResult bad_args(uint16_t seq, const char* detail)
{
    ParseResult result;
    result.outcome = ParseOutcome::BadArgs;
    result.seq = seq;
    result.detail = detail;
    return result;
}

ParseResult parse_frame(const char* line)
{
    ParseResult result;
    if (line == nullptr) {
        result.outcome = ParseOutcome::BadLine;
        return result;
    }
    const size_t len = strlen(line);
    if (len == 0 || len > kMaxLineLen) {
        result.outcome = ParseOutcome::BadLine;
        return result;
    }
    // Printable ASCII only, no leading/trailing space, no double spaces.
    if (line[0] == ' ' || line[len - 1] == ' ') {
        result.outcome = ParseOutcome::BadLine;
        return result;
    }
    for (size_t i = 0; i < len; ++i) {
        const unsigned char ch = static_cast<unsigned char>(line[i]);
        if (ch < 0x20 || ch > 0x7E) {
            result.outcome = ParseOutcome::BadLine;
            return result;
        }
        if (ch == ' ' && i > 0 && line[i - 1] == ' ') {
            result.outcome = ParseOutcome::BadLine;
            return result;
        }
    }

    Token tokens[kMaxTokens];
    size_t count = 0;
    const char* p = line;
    while (*p != '\0') {
        if (count >= kMaxTokens) {
            result.outcome = ParseOutcome::BadLine;
            return result;
        }
        tokens[count].start = p;
        while (*p != '\0' && *p != ' ') {
            ++p;
        }
        tokens[count].len = static_cast<size_t>(p - tokens[count].start);
        ++count;
        if (*p == ' ') {
            ++p;
        }
    }
    if (count < 5 || !token_is(tokens[0], "CADM")) {
        result.outcome = ParseOutcome::BadLine;
        return result;
    }

    const Token& crc_token = tokens[count - 1];
    uint32_t declared_crc = 0;
    if (crc_token.len != 5 || crc_token.start[0] != '*' || !parse_hex_exact(crc_token.start + 1, 4, 4, declared_crc)) {
        result.outcome = ParseOutcome::BadLine;
        return result;
    }
    // The checksum covers everything before the single space that precedes *CRC.
    const size_t covered_len = static_cast<size_t>((crc_token.start - 1) - line);
    const uint16_t actual_crc = crc16_ccitt(line, covered_len);
    if (actual_crc != static_cast<uint16_t>(declared_crc)) {
        result.outcome = ParseOutcome::BadChecksum;
        return result;
    }

    uint32_t seq_value = 0;
    if (!parse_u32(tokens[2].start, tokens[2].len, seq_value) || seq_value == 0 || seq_value > 0xFFFFu) {
        result.outcome = ParseOutcome::BadLine;
        return result;
    }
    result.seq = static_cast<uint16_t>(seq_value);

    if (!token_is(tokens[1], "v1")) {
        result.outcome = ParseOutcome::UnsupportedVersion;
        return result;
    }

    // Body tokens are tokens[3 .. count-2] (the last token is *CRC).
    const size_t body_count = count - 4;
    const Token* body = &tokens[3];
    ParsedFrame& frame = result.frame;
    frame.seq = result.seq;

    if (token_is(body[0], "PING")) {
        if (body_count != 1) {
            return bad_args(result.seq, "");
        }
        frame.kind = CommandKind::Ping;
    }
    else if (token_is(body[0], "INFO")) {
        if (body_count != 1) {
            return bad_args(result.seq, "");
        }
        frame.kind = CommandKind::Info;
    }
    else if (token_is(body[0], "STATUS")) {
        if (body_count != 1) {
            return bad_args(result.seq, "");
        }
        frame.kind = CommandKind::Status;
    }
    else if (token_is(body[0], "CAL")) {
        if (body_count < 2) {
            return bad_args(result.seq, "");
        }
        if (token_is(body[1], "STATUS")) {
            if (body_count != 2) {
                return bad_args(result.seq, "");
            }
            frame.kind = CommandKind::CalStatus;
        }
        else if (token_is(body[1], "READ")) {
            uint32_t offset = 0;
            uint32_t length = 0;
            if (body_count != 4 || !parse_u32(body[2].start, body[2].len, offset)
                || !parse_u32(body[3].start, body[3].len, length)) {
                return bad_args(result.seq, "");
            }
            if (length < 1 || length > kMaxChunkBytes) {
                return bad_args(result.seq, "length must be 1..64");
            }
            frame.kind = CommandKind::CalRead;
            frame.offset = offset;
            frame.length = length;
        }
        else if (token_is(body[1], "START")) {
            if (body_count != 2) {
                return bad_args(result.seq, "");
            }
            frame.kind = CommandKind::CalStart;
        }
        else if (token_is(body[1], "STAGE")) {
            if (body_count < 3) {
                return bad_args(result.seq, "");
            }
            if (token_is(body[2], "BEGIN")) {
                uint32_t total = 0;
                uint32_t crc = 0;
                if (body_count != 5 || !parse_u32(body[3].start, body[3].len, total)
                    || !parse_hex_exact(body[4].start, body[4].len, 8, crc)) {
                    return bad_args(result.seq, "");
                }
                if (total < 1 || total > kMaxStagedCalibrationBytes) {
                    return bad_args(result.seq, "total must be 1..4096");
                }
                frame.kind = CommandKind::CalStageBegin;
                frame.total = total;
                frame.crc = crc;
            }
            else if (token_is(body[2], "WRITE")) {
                uint32_t offset = 0;
                uint32_t data_len = 0;
                if (body_count != 5 || !parse_u32(body[3].start, body[3].len, offset)
                    || !parse_hex_bytes(body[4].start, body[4].len, frame.data, data_len)) {
                    return bad_args(result.seq, "");
                }
                if (data_len < 1 || data_len > kMaxChunkBytes) {
                    return bad_args(result.seq, "");
                }
                frame.kind = CommandKind::CalStageWrite;
                frame.offset = offset;
                frame.data_len = data_len;
            }
            else if (token_is(body[2], "COMMIT")) {
                if (body_count != 3) {
                    return bad_args(result.seq, "");
                }
                frame.kind = CommandKind::CalStageCommit;
            }
            else if (token_is(body[2], "ABORT")) {
                if (body_count != 3) {
                    return bad_args(result.seq, "");
                }
                frame.kind = CommandKind::CalStageAbort;
            }
            else {
                result.outcome = ParseOutcome::UnknownCommand;
                return result;
            }
        }
        else {
            result.outcome = ParseOutcome::UnknownCommand;
            return result;
        }
    }
    else {
        result.outcome = ParseOutcome::UnknownCommand;
        return result;
    }

    result.outcome = ParseOutcome::Ok;
    return result;
}

bool calibration_running(const DeviceStatus& status)
{
    return status.state_name != nullptr
        && (strcmp(status.state_name, "CALIBRATE_COLLECT") == 0 || strcmp(status.state_name, "CALIBRATE_COMPUTE") == 0);
}

bool cal_start_allowed_state(const DeviceStatus& status)
{
    return status.state_name != nullptr
        && (strcmp(status.state_name, "RUNNING") == 0 || strcmp(status.state_name, "RUNNING_WITHOUT_CALIBRATION") == 0);
}
} // namespace

uint16_t crc16_ccitt(const char* data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(static_cast<uint8_t>(data[i])) << 8;
        for (uint8_t bit = 0; bit < 8; ++bit) {
            if ((crc & 0x8000) != 0) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021);
            }
            else {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

uint32_t crc32_update(uint32_t raw_crc, const uint8_t* data, size_t len)
{
    uint32_t crc = raw_crc;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (uint8_t bit = 0; bit < 8; ++bit) {
            if ((crc & 1u) != 0) {
                crc = (crc >> 1) ^ 0xEDB88320u;
            }
            else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

uint32_t crc32(const uint8_t* data, size_t len)
{
    return crc32_update(0xFFFFFFFFu, data, len) ^ 0xFFFFFFFFu;
}

Handler::Handler(Storage& storage)
    : m_storage(storage)
{
}

void Handler::clear_stage_state()
{
    m_stage_active = false;
    m_stage_total = 0;
    m_stage_next = 0;
    m_stage_crc_raw = 0xFFFFFFFFu;
    m_stage_last_activity_ms = 0;
}

void Handler::discard_stage()
{
    m_storage.remove(kStagePath);
    clear_stage_state();
    m_stage_expected_crc = 0;
}

void Handler::boot_cleanup()
{
    clear_stage_state();
    m_cal_start_requested = false;
    m_storage.remove(kStagePath);
    // Finish an interrupted swap: only restore the backup when the main file is gone.
    if (!m_storage.exists(kCalibrationPath) && m_storage.exists(kBackupPath)) {
        m_storage.rename(kBackupPath, kCalibrationPath);
    }
    if (m_storage.exists(kCalibrationPath) && m_storage.exists(kBackupPath)) {
        m_storage.remove(kBackupPath);
    }
}

void Handler::poll(uint32_t now_ms)
{
    if (!m_stage_active) {
        return;
    }
    if (static_cast<uint32_t>(now_ms - m_stage_last_activity_ms) >= kStageIdleTimeoutMs) {
        discard_stage();
    }
}

bool Handler::take_cal_start_request()
{
    const bool requested = m_cal_start_requested;
    m_cal_start_requested = false;
    return requested;
}

bool Handler::throttle_allows(uint32_t now_ms)
{
    if (m_throttle_sent && static_cast<uint32_t>(now_ms - m_throttle_last_ms) < kErrorReplyThrottleMs) {
        return false;
    }
    m_throttle_sent = true;
    m_throttle_last_ms = now_ms;
    return true;
}

bool Handler::compute_file_crc(const char* path, uint32_t size, uint32_t& out_crc)
{
    uint8_t buffer[kMaxChunkBytes];
    uint32_t raw = 0xFFFFFFFFu;
    uint32_t offset = 0;
    while (offset < size) {
        uint32_t chunk = size - offset;
        if (chunk > sizeof(buffer)) {
            chunk = sizeof(buffer);
        }
        if (!m_storage.read(path, offset, buffer, chunk)) {
            return false;
        }
        raw = crc32_update(raw, buffer, chunk);
        offset += chunk;
    }
    out_crc = raw ^ 0xFFFFFFFFu;
    return true;
}

bool Handler::handle_line(const char* line, uint32_t now_ms, const DeviceStatus& status, char* reply, size_t reply_cap)
{
    const ParseResult parsed = parse_frame(line);
    switch (parsed.outcome) {
        case ParseOutcome::BadLine:
            if (!throttle_allows(now_ms)) {
                return false;
            }
            return format_err(0, "bad_line", "", reply, reply_cap);
        case ParseOutcome::BadChecksum:
            if (!throttle_allows(now_ms)) {
                return false;
            }
            return format_err(0, "bad_checksum", "", reply, reply_cap);
        case ParseOutcome::UnsupportedVersion:
            return format_err(parsed.seq, "unsupported_version", "", reply, reply_cap);
        case ParseOutcome::UnknownCommand:
            return format_err(parsed.seq, "unknown_command", "", reply, reply_cap);
        case ParseOutcome::BadArgs:
            return format_err(parsed.seq, "bad_args", parsed.detail, reply, reply_cap);
        case ParseOutcome::Ok:
            return dispatch(parsed.frame, now_ms, status, reply, reply_cap);
    }
    return false;
}

bool Handler::handle_overlong(uint32_t now_ms, char* reply, size_t reply_cap)
{
    if (!throttle_allows(now_ms)) {
        return false;
    }
    return format_err(0, "bad_line", "", reply, reply_cap);
}

bool Handler::dispatch(const ParsedFrame& frame, uint32_t now_ms, const DeviceStatus& status, char* reply, size_t reply_cap)
{
    switch (frame.kind) {
        case CommandKind::Ping:
            return format_ok(frame.seq, reply, reply_cap, "OK PING");
        case CommandKind::Info:
            return format_ok(
                frame.seq,
                reply,
                reply_cap,
                "OK INFO proto=1 fw=%s board=%s caps=%s",
                status.fw_version,
                status.board,
                kCapabilities);
        case CommandKind::Status:
            return format_ok(
                frame.seq,
                reply,
                reply_cap,
                "OK STATUS state=%s cal_load=%s sensor=%s debug_stream=%d led_watch=%d",
                status.state_name,
                status.cal_load,
                status.sensor,
                status.debug_stream ? 1 : 0,
                status.led_watch ? 1 : 0);
        case CommandKind::CalStatus:
            return handle_cal_status(frame.seq, status, reply, reply_cap);
        case CommandKind::CalRead:
            return handle_cal_read(frame, status, reply, reply_cap);
        case CommandKind::CalStart:
            if (m_stage_active || m_cal_start_requested || !cal_start_allowed_state(status)) {
                return format_err(frame.seq, "busy", "", reply, reply_cap);
            }
            m_cal_start_requested = true;
            return format_ok(frame.seq, reply, reply_cap, "OK CAL START");
        case CommandKind::CalStageBegin:
            return handle_cal_stage_begin(frame, now_ms, status, reply, reply_cap);
        case CommandKind::CalStageWrite:
            return handle_cal_stage_write(frame, now_ms, reply, reply_cap);
        case CommandKind::CalStageCommit:
            return handle_cal_stage_commit(frame.seq, reply, reply_cap);
        case CommandKind::CalStageAbort:
            return handle_cal_stage_abort(frame.seq, reply, reply_cap);
    }
    return format_err(frame.seq, "internal", "", reply, reply_cap);
}

bool Handler::handle_cal_status(uint16_t seq, const DeviceStatus& status, char* reply, size_t reply_cap)
{
    if (!m_storage.exists(kCalibrationPath)) {
        return format_ok(seq, reply, reply_cap, "OK CAL STATUS present=0 bytes=0 crc32=00000000");
    }
    if (!status.fs_ready) {
        return format_err(seq, "storage_error", "", reply, reply_cap);
    }
    uint32_t file_size = 0;
    uint32_t file_crc = 0;
    if (!m_storage.size(kCalibrationPath, file_size) || !compute_file_crc(kCalibrationPath, file_size, file_crc)) {
        return format_err(seq, "storage_error", "", reply, reply_cap);
    }
    return format_ok(
        seq,
        reply,
        reply_cap,
        "OK CAL STATUS present=1 bytes=%lu crc32=%08lX",
        static_cast<unsigned long>(file_size),
        static_cast<unsigned long>(file_crc));
}

bool Handler::handle_cal_read(const ParsedFrame& frame, const DeviceStatus& status, char* reply, size_t reply_cap)
{
    if (!m_storage.exists(kCalibrationPath)) {
        return format_err(frame.seq, "no_calibration", "", reply, reply_cap);
    }
    if (!status.fs_ready) {
        return format_err(frame.seq, "storage_error", "", reply, reply_cap);
    }
    uint32_t file_size = 0;
    if (!m_storage.size(kCalibrationPath, file_size)) {
        return format_err(frame.seq, "storage_error", "", reply, reply_cap);
    }
    if (frame.offset > file_size || frame.length > file_size - frame.offset) {
        char detail[80];
        snprintf(
            detail,
            sizeof(detail),
            "offset=%lu len=%lu total=%lu",
            static_cast<unsigned long>(frame.offset),
            static_cast<unsigned long>(frame.length),
            static_cast<unsigned long>(file_size));
        return format_err(frame.seq, "out_of_range", detail, reply, reply_cap);
    }
    uint8_t data[kMaxChunkBytes];
    if (!m_storage.read(kCalibrationPath, frame.offset, data, frame.length)) {
        return format_err(frame.seq, "storage_error", "", reply, reply_cap);
    }
    uint32_t file_crc = 0;
    if (!compute_file_crc(kCalibrationPath, file_size, file_crc)) {
        return format_err(frame.seq, "storage_error", "", reply, reply_cap);
    }
    char hex[(kMaxChunkBytes * 2) + 1];
    format_hex_upper(data, frame.length, hex, sizeof(hex));
    return format_ok(
        frame.seq,
        reply,
        reply_cap,
        "OK CAL READ offset=%lu len=%lu total=%lu crc32=%08lX data=%s",
        static_cast<unsigned long>(frame.offset),
        static_cast<unsigned long>(frame.length),
        static_cast<unsigned long>(file_size),
        static_cast<unsigned long>(file_crc),
        hex);
}

bool Handler::handle_cal_stage_begin(const ParsedFrame& frame, uint32_t now_ms, const DeviceStatus& status, char* reply, size_t reply_cap)
{
    if (m_stage_active) {
        return format_err(frame.seq, "stage_active", "", reply, reply_cap);
    }
    if (calibration_running(status)) {
        return format_err(frame.seq, "busy", "", reply, reply_cap);
    }
    if (!status.fs_ready) {
        return format_err(frame.seq, "storage_error", "", reply, reply_cap);
    }
    m_storage.remove(kStagePath);
    if (!m_storage.create(kStagePath)) {
        clear_stage_state();
        return format_err(frame.seq, "storage_error", "", reply, reply_cap);
    }
    m_stage_active = true;
    m_stage_total = frame.total;
    m_stage_expected_crc = frame.crc;
    m_stage_next = 0;
    m_stage_crc_raw = 0xFFFFFFFFu;
    m_stage_last_activity_ms = now_ms;
    return format_ok(frame.seq, reply, reply_cap, "OK CAL STAGE BEGIN next=0");
}

bool Handler::handle_cal_stage_write(const ParsedFrame& frame, uint32_t now_ms, char* reply, size_t reply_cap)
{
    if (!m_stage_active) {
        return format_err(frame.seq, "no_stage", "", reply, reply_cap);
    }
    if (frame.offset != m_stage_next || frame.data_len > m_stage_total - m_stage_next) {
        char detail[80];
        snprintf(
            detail,
            sizeof(detail),
            "offset=%lu expected=%lu total=%lu",
            static_cast<unsigned long>(frame.offset),
            static_cast<unsigned long>(m_stage_next),
            static_cast<unsigned long>(m_stage_total));
        return format_err(frame.seq, "out_of_range", detail, reply, reply_cap);
    }
    if (!m_storage.append(kStagePath, frame.data, frame.data_len)) {
        return format_err(frame.seq, "storage_error", "", reply, reply_cap);
    }
    m_stage_crc_raw = crc32_update(m_stage_crc_raw, frame.data, frame.data_len);
    m_stage_next += frame.data_len;
    m_stage_last_activity_ms = now_ms;
    return format_ok(frame.seq, reply, reply_cap, "OK CAL STAGE WRITE next=%lu", static_cast<unsigned long>(m_stage_next));
}

bool Handler::handle_cal_stage_commit(uint16_t seq, char* reply, size_t reply_cap)
{
    if (!m_stage_active) {
        return format_err(seq, "no_stage", "", reply, reply_cap);
    }
    const uint32_t total = m_stage_total;
    const uint32_t expected_crc = m_stage_expected_crc;
    if (m_stage_next != total) {
        discard_stage();
        return format_err(seq, "stage_incomplete", "", reply, reply_cap);
    }
    if ((m_stage_crc_raw ^ 0xFFFFFFFFu) != expected_crc) {
        discard_stage();
        return format_err(seq, "stage_crc_mismatch", "", reply, reply_cap);
    }
    if (!m_storage.flush(kStagePath)) {
        discard_stage();
        return format_err(seq, "storage_error", "", reply, reply_cap);
    }
    // Re-verify the staged file from storage before touching the live calibration.
    uint32_t staged_size = 0;
    uint32_t staged_crc = 0;
    if (!m_storage.size(kStagePath, staged_size) || staged_size != total
        || !compute_file_crc(kStagePath, staged_size, staged_crc) || staged_crc != expected_crc) {
        discard_stage();
        return format_err(seq, "storage_error", "", reply, reply_cap);
    }

    if (!m_storage.exists(kCalibrationPath)) {
        m_storage.remove(kBackupPath);
        if (!m_storage.rename(kStagePath, kCalibrationPath)) {
            discard_stage();
            return format_err(seq, "storage_error", "", reply, reply_cap);
        }
        clear_stage_state();
        return format_ok(
            seq,
            reply,
            reply_cap,
            "OK CAL STAGE COMMIT bytes=%lu crc32=%08lX",
            static_cast<unsigned long>(total),
            static_cast<unsigned long>(expected_crc));
    }

    // Rollback-safe swap: live -> bak, stage -> live, remove bak. Any failure
    // leaves either the original live file or restores it from bak.
    if (!m_storage.remove(kBackupPath)) {
        discard_stage();
        return format_err(seq, "storage_error", "", reply, reply_cap);
    }
    if (!m_storage.rename(kCalibrationPath, kBackupPath)) {
        discard_stage();
        return format_err(seq, "storage_error", "", reply, reply_cap);
    }
    if (!m_storage.rename(kStagePath, kCalibrationPath)) {
        m_storage.rename(kBackupPath, kCalibrationPath); // best-effort rollback; boot_cleanup retries
        discard_stage();
        return format_err(seq, "storage_error", "", reply, reply_cap);
    }
    m_storage.remove(kBackupPath); // leftover backup is harmless and cleaned at boot
    clear_stage_state();
    return format_ok(
        seq,
        reply,
        reply_cap,
        "OK CAL STAGE COMMIT bytes=%lu crc32=%08lX",
        static_cast<unsigned long>(total),
        static_cast<unsigned long>(expected_crc));
}

bool Handler::handle_cal_stage_abort(uint16_t seq, char* reply, size_t reply_cap)
{
    bool ok = true;
    if (m_storage.exists(kStagePath)) {
        ok = m_storage.remove(kStagePath);
    }
    clear_stage_state();
    if (!ok) {
        return format_err(seq, "storage_error", "", reply, reply_cap);
    }
    return format_ok(seq, reply, reply_cap, "OK CAL STAGE ABORT");
}
} // namespace Cadm

#endif // CADM_PROTOCOL_ENABLE
