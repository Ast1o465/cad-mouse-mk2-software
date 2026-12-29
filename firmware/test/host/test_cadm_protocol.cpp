// Host-side tests for the CADM v1 device handler (no Arduino required).
// Build & run from the repository root with:
//   g++ -std=c++17 -Wall -Wextra -Werror -DCADM_PROTOCOL_ENABLE=1 -I firmware/lib/cadm_protocol
//       firmware/test/host/test_cadm_protocol.cpp firmware/lib/cadm_protocol/cadm_protocol.cpp -o cadm_host_test
//   ./cadm_host_test
#include "cadm_protocol.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

using namespace Cadm;

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond)                                                                                  \
    do {                                                                                             \
        ++g_checks;                                                                                  \
        if (!(cond)) {                                                                               \
            ++g_failures;                                                                            \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                     \
        }                                                                                            \
    } while (0)

#define CHECK_EQ(actual, expected)                                                                   \
    do {                                                                                             \
        ++g_checks;                                                                                  \
        const std::string a = (actual);                                                              \
        const std::string e = (expected);                                                            \
        if (a != e) {                                                                                \
            ++g_failures;                                                                            \
            std::fprintf(stderr, "FAIL %s:%d:\n  actual:   %s\n  expected: %s\n", __FILE__, __LINE__, a.c_str(), e.c_str()); \
        }                                                                                            \
    } while (0)

namespace {
std::string make_frame(int seq, const std::string& body)
{
    char head[320];
    std::snprintf(head, sizeof(head), "CADM v1 %d %s", seq, body.c_str());
    char full[340];
    std::snprintf(full, sizeof(full), "%s *%04X", head, static_cast<unsigned>(crc16_ccitt(head, std::strlen(head))));
    return std::string(full);
}

std::string request(int seq, const std::string& body)
{
    return make_frame(seq, body);
}

std::string expect_ok(int seq, const std::string& body)
{
    return make_frame(seq, "OK " + body);
}

std::string expect_err(int seq, const std::string& body)
{
    return make_frame(seq, "ERR " + body);
}

class MemoryStorage : public Storage {
public:
    std::map<std::string, std::vector<uint8_t>> files;
    bool fail_create{false};
    bool fail_append{false};
    bool fail_flush{false};
    bool fail_stage_rename{false};
    bool fail_read{false};
    bool fail_size{false};

    bool exists(const char* path) override
    {
        return files.find(path) != files.end();
    }

    bool size(const char* path, uint32_t& out) override
    {
        if (fail_size) {
            return false;
        }
        auto it = files.find(path);
        out = (it == files.end()) ? 0 : static_cast<uint32_t>(it->second.size());
        return true;
    }

    bool create(const char* path) override
    {
        if (fail_create) {
            return false;
        }
        files[path] = {};
        return true;
    }

    bool append(const char* path, const uint8_t* data, uint32_t len) override
    {
        if (fail_append || files.find(path) == files.end()) {
            return false;
        }
        auto& vec = files[path];
        vec.insert(vec.end(), data, data + len);
        return true;
    }

    bool read(const char* path, uint32_t offset, uint8_t* out, uint32_t len) override
    {
        if (fail_read) {
            return false;
        }
        auto it = files.find(path);
        if (it == files.end() || offset > it->second.size() || len > it->second.size() - offset) {
            return false;
        }
        std::memcpy(out, it->second.data() + offset, len);
        return true;
    }

    bool flush(const char* path) override
    {
        return !fail_flush && files.find(path) != files.end();
    }

    bool remove(const char* path) override
    {
        files.erase(path);
        return true;
    }

    bool rename(const char* from, const char* to) override
    {
        if (fail_stage_rename && std::strcmp(from, kStagePath) == 0 && std::strcmp(to, kCalibrationPath) == 0) {
            return false;
        }
        auto it = files.find(from);
        if (it == files.end() || files.find(to) != files.end()) {
            return false;
        }
        files[to] = it->second;
        files.erase(it);
        return true;
    }
};

std::vector<uint8_t> sample_calibration()
{
    std::vector<uint8_t> bytes(36);
    for (size_t i = 0; i < bytes.size(); ++i) {
        bytes[i] = static_cast<uint8_t>(i);
    }
    return bytes;
}

std::vector<uint8_t> alternate_calibration()
{
    std::vector<uint8_t> bytes(36);
    for (size_t i = 0; i < bytes.size(); ++i) {
        bytes[i] = static_cast<uint8_t>(0xA0 + i);
    }
    return bytes;
}

std::string hex_upper(const std::vector<uint8_t>& bytes, size_t offset, size_t len)
{
    static const char digits[] = "0123456789ABCDEF";
    std::string out;
    for (size_t i = 0; i < len; ++i) {
        uint8_t b = bytes[offset + i];
        out.push_back(digits[(b >> 4) & 0x0F]);
        out.push_back(digits[b & 0x0F]);
    }
    return out;
}

std::string cal_status_body(const std::vector<uint8_t>& bytes)
{
    char body[128];
    std::snprintf(
        body,
        sizeof(body),
        "CAL STATUS present=1 bytes=%lu crc32=%08lX",
        static_cast<unsigned long>(bytes.size()),
        static_cast<unsigned long>(crc32(bytes.data(), bytes.size())));
    return body;
}

DeviceStatus running_status()
{
    DeviceStatus status;
    status.state_name = "RUNNING";
    status.cal_load = "file";
    status.sensor = "ok";
    status.debug_stream = true;
    status.led_watch = false;
    status.fs_ready = true;
    status.board = "rp2040";
    return status;
}

std::string send(Handler& handler, uint32_t now, const DeviceStatus& status, const std::string& line, bool* sent = nullptr)
{
    char reply[512];
    reply[0] = '\0';
    const bool ok = handler.handle_line(line.c_str(), now, status, reply, sizeof(reply));
    if (sent != nullptr) {
        *sent = ok;
    }
    return ok ? std::string(reply) : std::string();
}

bool checksum_matches_frame(const std::string& frame)
{
    const size_t star = frame.rfind(" *");
    if (star == std::string::npos || frame.size() != star + 6) {
        return false;
    }
    const std::string head = frame.substr(0, star);
    char expected[8];
    std::snprintf(expected, sizeof(expected), "*%04X", static_cast<unsigned>(crc16_ccitt(head.c_str(), head.size())));
    return frame.substr(star + 1) == expected;
}

void test_crc_and_wire_examples()
{
    CHECK(crc16_ccitt("123456789", 9) == 0x29B1);
    const uint8_t check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc32(check, sizeof(check)) == 0xCBF43926u);
    uint32_t raw = crc32_update(0xFFFFFFFFu, check, 4);
    raw = crc32_update(raw, check + 4, sizeof(check) - 4);
    CHECK((raw ^ 0xFFFFFFFFu) == 0xCBF43926u);

    // Wire examples from software/PROTOCOL.md.
    CHECK_EQ(request(1, "PING"), "CADM v1 1 PING *8ADC");
    CHECK_EQ(expect_ok(1, "PING"), "CADM v1 1 OK PING *9321");
    CHECK_EQ(request(2, "INFO"), "CADM v1 2 INFO *21DD");
    CHECK_EQ(
        expect_ok(2, "INFO proto=1 fw=0.4.0-dev board=rp2040 caps=debug_stream,led,cal_status,cal_read,cal_start,cal_stage"),
        "CADM v1 2 OK INFO proto=1 fw=0.4.0-dev board=rp2040 caps=debug_stream,led,cal_status,cal_read,cal_start,cal_stage *34D5");
    CHECK_EQ(request(3, "STATUS"), "CADM v1 3 STATUS *CFC5");
    CHECK_EQ(expect_ok(3, "STATUS state=RUNNING cal_load=file sensor=ok debug_stream=1 led_watch=0"), "CADM v1 3 OK STATUS state=RUNNING cal_load=file sensor=ok debug_stream=1 led_watch=0 *5614");
    CHECK_EQ(request(4, "CAL STATUS"), "CADM v1 4 CAL STATUS *EAAE");
    CHECK_EQ(expect_ok(4, "CAL STATUS present=1 bytes=36 crc32=1A2B3C4D"), "CADM v1 4 OK CAL STATUS present=1 bytes=36 crc32=1A2B3C4D *2F4C");
    CHECK_EQ(request(5, "CAL READ 0 16"), "CADM v1 5 CAL READ 0 16 *6695");
    CHECK_EQ(
        expect_ok(5, "CAL READ offset=0 len=16 total=36 crc32=1A2B3C4D data=00112233445566778899AABBCCDDEEFF"),
        "CADM v1 5 OK CAL READ offset=0 len=16 total=36 crc32=1A2B3C4D data=00112233445566778899AABBCCDDEEFF *4FFA");
    CHECK_EQ(request(7, "CAL STAGE BEGIN 36 1A2B3C4D"), "CADM v1 7 CAL STAGE BEGIN 36 1A2B3C4D *88F1");
    CHECK_EQ(expect_ok(7, "CAL STAGE BEGIN next=0"), "CADM v1 7 OK CAL STAGE BEGIN next=0 *28A0");
    CHECK_EQ(
        request(8, "CAL STAGE WRITE 0 00112233445566778899AABBCCDDEEFF"),
        "CADM v1 8 CAL STAGE WRITE 0 00112233445566778899AABBCCDDEEFF *F764");
    CHECK_EQ(expect_ok(8, "CAL STAGE WRITE next=16"), "CADM v1 8 OK CAL STAGE WRITE next=16 *89AE");
    CHECK_EQ(request(9, "CAL STAGE COMMIT"), "CADM v1 9 CAL STAGE COMMIT *7340");
    CHECK_EQ(expect_ok(9, "CAL STAGE COMMIT bytes=36 crc32=1A2B3C4D"), "CADM v1 9 OK CAL STAGE COMMIT bytes=36 crc32=1A2B3C4D *11BE");
    CHECK_EQ(request(10, "CAL STAGE ABORT"), "CADM v1 10 CAL STAGE ABORT *3DD6");
    CHECK_EQ(expect_ok(10, "CAL STAGE ABORT"), "CADM v1 10 OK CAL STAGE ABORT *77C9");
    CHECK_EQ(expect_err(0, "bad_checksum"), "CADM v1 0 ERR bad_checksum *3324");
}

void test_read_only_commands(MemoryStorage& storage)
{
    Handler handler(storage);
    const DeviceStatus status = running_status();

    CHECK_EQ(send(handler, 1000, status, request(1, "PING")), expect_ok(1, "PING"));

    const std::string info = send(handler, 1000, status, request(2, "INFO"));
    CHECK_EQ(info, expect_ok(2, std::string("INFO proto=1 fw=") + kFirmwareVersion + " board=rp2040 caps=debug_stream,led,cal_status,cal_read,cal_start,cal_stage"));
    CHECK(checksum_matches_frame(info));

    CHECK_EQ(
        send(handler, 1000, status, request(3, "STATUS")),
        expect_ok(3, "STATUS state=RUNNING cal_load=file sensor=ok debug_stream=1 led_watch=0"));

    const std::vector<uint8_t> current = sample_calibration();
    CHECK_EQ(
        send(handler, 1000, status, request(4, "CAL STATUS")),
        expect_ok(4, cal_status_body(current)));

    CHECK_EQ(
        send(handler, 1000, status, request(5, "CAL READ 0 16")),
        expect_ok(5, "CAL READ offset=0 len=16 total=36 crc32=" + std::string([&] {
            char buf[16];
            std::snprintf(buf, sizeof(buf), "%08lX", static_cast<unsigned long>(crc32(current.data(), current.size())));
            return std::string(buf);
        }()) + " data=" + hex_upper(current, 0, 16)));

    CHECK_EQ(
        send(handler, 1000, status, request(6, "CAL READ 32 16")),
        expect_err(6, "out_of_range offset=32 len=16 total=36"));
    CHECK_EQ(send(handler, 1000, status, request(7, "CAL READ 0 65")), expect_err(7, "bad_args length must be 1..64"));
    CHECK_EQ(send(handler, 1000, status, request(8, "CAL READ 0 0")), expect_err(8, "bad_args length must be 1..64"));

    DeviceStatus no_cal = status;
    no_cal.cal_load = "missing";
    MemoryStorage empty_storage;
    Handler empty_handler(empty_storage);
    CHECK_EQ(
        send(empty_handler, 1000, no_cal, request(9, "CAL STATUS")),
        expect_ok(9, "CAL STATUS present=0 bytes=0 crc32=00000000"));
    CHECK_EQ(send(empty_handler, 1000, no_cal, request(10, "CAL READ 0 4")), expect_err(10, "no_calibration"));

    DeviceStatus not_ready = status;
    not_ready.fs_ready = false;
    CHECK_EQ(send(handler, 1000, not_ready, request(11, "CAL STATUS")), expect_err(11, "storage_error"));
    CHECK_EQ(send(handler, 1000, not_ready, request(12, "CAL READ 0 4")), expect_err(12, "storage_error"));
}

void test_protocol_errors()
{
    MemoryStorage storage;
    storage.files[kCalibrationPath] = sample_calibration();
    Handler handler(storage);
    const DeviceStatus status = running_status();

    // Bad checksum -> seq 0 reply, throttled for 200 ms.
    std::string bad = request(20, "PING");
    bad[bad.size() - 1] = (bad.back() == '0') ? '1' : '0';
    bool sent = false;
    CHECK_EQ(send(handler, 1000, status, bad, &sent), expect_err(0, "bad_checksum"));
    CHECK(sent);
    send(handler, 1100, status, bad, &sent);
    CHECK(!sent);
    CHECK_EQ(send(handler, 1200, status, bad, &sent), expect_err(0, "bad_checksum"));
    CHECK(sent);

    // Unknown command, unsupported version and malformed args echo the request seq.
    CHECK_EQ(send(handler, 2000, status, request(21, "BOGUS")), expect_err(21, "unknown_command"));
    CHECK_EQ(send(handler, 2000, status, request(22, "PING EXTRA")), expect_err(22, "bad_args"));
    CHECK_EQ(send(handler, 2000, status, request(23, "CAL FOO")), expect_err(23, "unknown_command"));
    CHECK_EQ(send(handler, 2000, status, request(24, "CAL STAGE BEGIN 0 1A2B3C4D")), expect_err(24, "bad_args total must be 1..4096"));
    CHECK_EQ(send(handler, 2000, status, request(25, "CAL STAGE BEGIN 4097 1A2B3C4D")), expect_err(25, "bad_args total must be 1..4096"));

    // Version mismatch: recompute checksum over "CADM v2 26 PING".
    {
        char head[64];
        std::snprintf(head, sizeof(head), "CADM v2 26 PING");
        char frame[80];
        std::snprintf(frame, sizeof(frame), "%s *%04X", head, static_cast<unsigned>(crc16_ccitt(head, std::strlen(head))));
        CHECK_EQ(send(handler, 3000, status, frame), expect_err(26, "unsupported_version"));
    }

    // Structural noise gets seq 0 bad_line (rate limited).
    CHECK_EQ(send(handler, 1000, status, "CADM v1 1  PING *0000", &sent), expect_err(0, "bad_line"));
    CHECK(sent);
    send(handler, 1000, status, "CADM v1 1 PING *0", &sent);
    CHECK(!sent);
    std::string overlong_reply;
    {
        char reply[512];
        CHECK(handler.handle_overlong(1500, reply, sizeof(reply)));
        CHECK_EQ(std::string(reply), expect_err(0, "bad_line"));
    }
}

void test_staging_restore()
{
    MemoryStorage storage;
    const std::vector<uint8_t> current = sample_calibration();
    const std::vector<uint8_t> replacement = alternate_calibration();
    storage.files[kCalibrationPath] = current;
    Handler handler(storage);
    const DeviceStatus status = running_status();
    const uint32_t now = 5000;

    const uint32_t new_crc = crc32(replacement.data(), replacement.size());
    char begin_body[64];
    std::snprintf(begin_body, sizeof(begin_body), "CAL STAGE BEGIN 36 %08lX", static_cast<unsigned long>(new_crc));

    // WRITE before BEGIN -> no_stage.
    CHECK_EQ(send(handler, now, status, request(30, "CAL STAGE WRITE 0 0011")), expect_err(30, "no_stage"));
    // COMMIT/ABORT without a stage.
    CHECK_EQ(send(handler, now, status, request(31, "CAL STAGE COMMIT")), expect_err(31, "no_stage"));
    CHECK_EQ(send(handler, now, status, request(32, "CAL STAGE ABORT")), expect_ok(32, "CAL STAGE ABORT"));

    CHECK_EQ(send(handler, now, status, request(33, begin_body)), expect_ok(33, "CAL STAGE BEGIN next=0"));
    CHECK(handler.stage_active());
    CHECK(storage.exists(kStagePath));
    // A second BEGIN while active is rejected.
    CHECK_EQ(send(handler, now, status, request(34, begin_body)), expect_err(34, "stage_active"));
    // CAL START and a second stage are refused while staging.
    CHECK_EQ(send(handler, now, status, request(35, "CAL START")), expect_err(35, "busy"));

    // Non-sequential offset leaves the received byte count unchanged.
    CHECK_EQ(send(handler, now, status, request(36, "CAL STAGE WRITE 4 00000000")), expect_err(36, "out_of_range offset=4 expected=0 total=36"));
    CHECK(handler.stage_next_offset() == 0);
    // Chunk exceeding total_bytes is out of range and leaves state unchanged.
    CHECK_EQ(
        send(handler, now, status, request(37, "CAL STAGE WRITE 0 " + hex_upper(replacement, 0, 60))),
        expect_err(37, "out_of_range offset=0 expected=0 total=36"));
    CHECK(handler.stage_next_offset() == 0);
    CHECK_EQ(send(handler, now, status, request(38, "CAL STAGE WRITE 0 " + hex_upper(replacement, 0, 16))), expect_ok(38, "CAL STAGE WRITE next=16"));
    CHECK_EQ(send(handler, now, status, request(39, "CAL STAGE WRITE 16 " + hex_upper(replacement, 16, 16))), expect_ok(39, "CAL STAGE WRITE next=32"));
    CHECK_EQ(send(handler, now, status, request(40, "CAL STAGE WRITE 32 " + hex_upper(replacement, 32, 4))), expect_ok(40, "CAL STAGE WRITE next=36"));
    // One more byte would exceed total_bytes.
    CHECK_EQ(send(handler, now, status, request(41, "CAL STAGE WRITE 36 00")), expect_err(41, "out_of_range offset=36 expected=36 total=36"));

    // COMMIT swaps the file and reports the verified size/CRC.
    char commit_body[64];
    std::snprintf(commit_body, sizeof(commit_body), "CAL STAGE COMMIT bytes=36 crc32=%08lX", static_cast<unsigned long>(new_crc));
    CHECK_EQ(send(handler, now, status, request(42, "CAL STAGE COMMIT")), expect_ok(42, commit_body));
    CHECK(!handler.stage_active());
    CHECK(!storage.exists(kStagePath));
    CHECK(!storage.exists(kBackupPath));
    CHECK(storage.files[kCalibrationPath] == replacement);
}

void test_staging_failures_keep_calibration()
{
    const std::vector<uint8_t> current = sample_calibration();
    const std::vector<uint8_t> replacement = alternate_calibration();
    const uint32_t good_crc = crc32(replacement.data(), replacement.size());

    // Incomplete commit discards only the stage file.
    {
        MemoryStorage storage;
        storage.files[kCalibrationPath] = current;
        Handler handler(storage);
        const DeviceStatus status = running_status();
        char begin_body[64];
        std::snprintf(begin_body, sizeof(begin_body), "CAL STAGE BEGIN 36 %08lX", static_cast<unsigned long>(good_crc));
        CHECK_EQ(send(handler, 100, status, request(1, begin_body)), expect_ok(1, "CAL STAGE BEGIN next=0"));
        CHECK_EQ(send(handler, 100, status, request(2, "CAL STAGE WRITE 0 " + hex_upper(replacement, 0, 16))), expect_ok(2, "CAL STAGE WRITE next=16"));
        CHECK_EQ(send(handler, 100, status, request(3, "CAL STAGE COMMIT")), expect_err(3, "stage_incomplete"));
        CHECK(!handler.stage_active());
        CHECK(!storage.exists(kStagePath));
        CHECK(storage.files[kCalibrationPath] == current);
    }

    // Wrong announced CRC -> stage_crc_mismatch.
    {
        MemoryStorage storage;
        storage.files[kCalibrationPath] = current;
        Handler handler(storage);
        const DeviceStatus status = running_status();
        const uint32_t wrong_crc = good_crc ^ 0x00000001u;
        char begin_body[64];
        std::snprintf(begin_body, sizeof(begin_body), "CAL STAGE BEGIN 36 %08lX", static_cast<unsigned long>(wrong_crc));
        CHECK_EQ(send(handler, 100, status, request(1, begin_body)), expect_ok(1, "CAL STAGE BEGIN next=0"));
        CHECK_EQ(send(handler, 100, status, request(2, "CAL STAGE WRITE 0 " + hex_upper(replacement, 0, 36))), expect_ok(2, "CAL STAGE WRITE next=36"));
        CHECK_EQ(send(handler, 100, status, request(3, "CAL STAGE COMMIT")), expect_err(3, "stage_crc_mismatch"));
        CHECK(!handler.stage_active());
        CHECK(storage.files[kCalibrationPath] == current);
    }

    // Failed swap (stage -> calibration) rolls back from the backup.
    {
        MemoryStorage storage;
        storage.files[kCalibrationPath] = current;
        storage.fail_stage_rename = true;
        Handler handler(storage);
        const DeviceStatus status = running_status();
        char begin_body[64];
        std::snprintf(begin_body, sizeof(begin_body), "CAL STAGE BEGIN 36 %08lX", static_cast<unsigned long>(good_crc));
        CHECK_EQ(send(handler, 100, status, request(1, begin_body)), expect_ok(1, "CAL STAGE BEGIN next=0"));
        CHECK_EQ(send(handler, 100, status, request(2, "CAL STAGE WRITE 0 " + hex_upper(replacement, 0, 36))), expect_ok(2, "CAL STAGE WRITE next=36"));
        CHECK_EQ(send(handler, 100, status, request(3, "CAL STAGE COMMIT")), expect_err(3, "storage_error"));
        CHECK(!handler.stage_active());
        CHECK(storage.files[kCalibrationPath] == current);
        CHECK(!storage.exists(kStagePath));
        CHECK(!storage.exists(kBackupPath));
    }

    // Storage flush failure discards the stage and keeps the old calibration.
    {
        MemoryStorage storage;
        storage.files[kCalibrationPath] = current;
        Handler handler(storage);
        const DeviceStatus status = running_status();
        char begin_body[64];
        std::snprintf(begin_body, sizeof(begin_body), "CAL STAGE BEGIN 36 %08lX", static_cast<unsigned long>(good_crc));
        CHECK_EQ(send(handler, 100, status, request(1, begin_body)), expect_ok(1, "CAL STAGE BEGIN next=0"));
        CHECK_EQ(send(handler, 100, status, request(2, "CAL STAGE WRITE 0 " + hex_upper(replacement, 0, 36))), expect_ok(2, "CAL STAGE WRITE next=36"));
        storage.fail_flush = true;
        CHECK_EQ(send(handler, 100, status, request(3, "CAL STAGE COMMIT")), expect_err(3, "storage_error"));
        CHECK(storage.files[kCalibrationPath] == current);
        CHECK(!storage.exists(kStagePath));
    }

    // ABORT while a stage is active removes the stage and keeps calibration.
    {
        MemoryStorage storage;
        storage.files[kCalibrationPath] = current;
        Handler handler(storage);
        const DeviceStatus status = running_status();
        char begin_body[64];
        std::snprintf(begin_body, sizeof(begin_body), "CAL STAGE BEGIN 36 %08lX", static_cast<unsigned long>(good_crc));
        CHECK_EQ(send(handler, 100, status, request(1, begin_body)), expect_ok(1, "CAL STAGE BEGIN next=0"));
        CHECK_EQ(send(handler, 100, status, request(2, "CAL STAGE WRITE 0 " + hex_upper(replacement, 0, 16))), expect_ok(2, "CAL STAGE WRITE next=16"));
        CHECK_EQ(send(handler, 100, status, request(3, "CAL STAGE ABORT")), expect_ok(3, "CAL STAGE ABORT"));
        CHECK(!handler.stage_active());
        CHECK(!storage.exists(kStagePath));
        CHECK(storage.files[kCalibrationPath] == current);
    }
}

void test_idle_timeout_and_boot_cleanup()
{
    const std::vector<uint8_t> current = sample_calibration();
    const std::vector<uint8_t> replacement = alternate_calibration();
    const uint32_t good_crc = crc32(replacement.data(), replacement.size());

    // 30 s idle timeout discards an unfinished stage.
    {
        MemoryStorage storage;
        storage.files[kCalibrationPath] = current;
        Handler handler(storage);
        const DeviceStatus status = running_status();
        char begin_body[64];
        std::snprintf(begin_body, sizeof(begin_body), "CAL STAGE BEGIN 36 %08lX", static_cast<unsigned long>(good_crc));
        CHECK_EQ(send(handler, 1000, status, request(1, begin_body)), expect_ok(1, "CAL STAGE BEGIN next=0"));
        CHECK_EQ(send(handler, 1000, status, request(2, "CAL STAGE WRITE 0 " + hex_upper(replacement, 0, 16))), expect_ok(2, "CAL STAGE WRITE next=16"));
        handler.poll(1000 + kStageIdleTimeoutMs - 1);
        CHECK(handler.stage_active());
        CHECK(storage.exists(kStagePath));
        handler.poll(1000 + kStageIdleTimeoutMs);
        CHECK(!handler.stage_active());
        CHECK(!storage.exists(kStagePath));
        CHECK(storage.files[kCalibrationPath] == current);
        // Subsequent WRITE is rejected.
        CHECK_EQ(send(handler, 1000 + kStageIdleTimeoutMs, status, request(3, "CAL STAGE WRITE 16 00")), expect_err(3, "no_stage"));
    }

    // Activity extends the idle deadline.
    {
        MemoryStorage storage;
        storage.files[kCalibrationPath] = current;
        Handler handler(storage);
        const DeviceStatus status = running_status();
        char begin_body[64];
        std::snprintf(begin_body, sizeof(begin_body), "CAL STAGE BEGIN 36 %08lX", static_cast<unsigned long>(good_crc));
        CHECK_EQ(send(handler, 1000, status, request(1, begin_body)), expect_ok(1, "CAL STAGE BEGIN next=0"));
        CHECK_EQ(send(handler, 20000, status, request(2, "CAL STAGE WRITE 0 " + hex_upper(replacement, 0, 16))), expect_ok(2, "CAL STAGE WRITE next=16"));
        handler.poll(40000);
        CHECK(handler.stage_active());
    }

    // Boot cleanup removes an unfinished stage file.
    {
        MemoryStorage storage;
        storage.files[kCalibrationPath] = current;
        storage.files[kStagePath] = {1, 2, 3};
        Handler handler(storage);
        handler.boot_cleanup();
        CHECK(!storage.exists(kStagePath));
        CHECK(storage.files[kCalibrationPath] == current);
    }

    // Boot cleanup finishes an interrupted swap when the main file is missing.
    {
        MemoryStorage storage;
        storage.files[kBackupPath] = current;
        Handler handler(storage);
        handler.boot_cleanup();
        CHECK(storage.files[kCalibrationPath] == current);
        CHECK(!storage.exists(kBackupPath));
    }

    // Boot cleanup drops a stale backup when the main file is present.
    {
        MemoryStorage storage;
        storage.files[kCalibrationPath] = current;
        storage.files[kBackupPath] = replacement;
        Handler handler(storage);
        handler.boot_cleanup();
        CHECK(storage.files[kCalibrationPath] == current);
        CHECK(!storage.exists(kBackupPath));
    }
}

void test_cal_start()
{
    MemoryStorage storage;
    storage.files[kCalibrationPath] = sample_calibration();
    Handler handler(storage);
    DeviceStatus status = running_status();

    // Allowed only in RUNNING / RUNNING_WITHOUT_CALIBRATION.
    for (const char* state : {"BOOT", "CALIBRATE_COLLECT", "CALIBRATE_COMPUTE", "SLEEP", "SENSOR_ERROR"}) {
        status.state_name = state;
        CHECK_EQ(send(handler, 100, status, request(50, "CAL START")), expect_err(50, "busy"));
        CHECK(!handler.take_cal_start_request());
    }

    status.state_name = "RUNNING_WITHOUT_CALIBRATION";
    CHECK_EQ(send(handler, 100, status, request(51, "CAL START")), expect_ok(51, "CAL START"));
    // A second request before the main loop consumes the flag is busy.
    CHECK_EQ(send(handler, 130, status, request(52, "CAL START")), expect_err(52, "busy"));
    CHECK(handler.take_cal_start_request());
    CHECK(!handler.take_cal_start_request());

    // While a restore stage is open, CAL START is busy.
    status.state_name = "RUNNING";
    char begin_body[64];
    const std::vector<uint8_t> replacement = alternate_calibration();
    std::snprintf(
        begin_body,
        sizeof(begin_body),
        "CAL STAGE BEGIN 36 %08lX",
        static_cast<unsigned long>(crc32(replacement.data(), replacement.size())));
    CHECK_EQ(send(handler, 200, status, request(53, begin_body)), expect_ok(53, "CAL STAGE BEGIN next=0"));
    CHECK_EQ(send(handler, 200, status, request(54, "CAL START")), expect_err(54, "busy"));
    CHECK_EQ(send(handler, 200, status, request(55, "CAL STAGE ABORT")), expect_ok(55, "CAL STAGE ABORT"));

    // Staging is refused while a calibration run is in progress.
    status.state_name = "CALIBRATE_COLLECT";
    CHECK_EQ(send(handler, 300, status, request(56, begin_body)), expect_err(56, "busy"));
}
} // namespace

int main()
{
    test_crc_and_wire_examples();

    {
        MemoryStorage storage;
        storage.files[kCalibrationPath] = sample_calibration();
        test_read_only_commands(storage);
    }
    test_protocol_errors();
    test_staging_restore();
    test_staging_failures_keep_calibration();
    test_idle_timeout_and_boot_cleanup();
    test_cal_start();

    if (g_failures != 0) {
        std::fprintf(stderr, "%d of %d checks failed\n", g_failures, g_checks);
        return 1;
    }
    std::printf("cadm host test: %d checks passed\n", g_checks);
    return 0;
}
