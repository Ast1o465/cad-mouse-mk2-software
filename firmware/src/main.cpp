#include <Arduino.h>

#include <stdio.h>
#include <string.h>

#include "config.h"

#include "button_controller.h"
#include "cadm_protocol.h"
#include "cadm_protocol_fs.h"
#include "calibration.h"
#include "core_mailbox.h"
#include "dipole_model.h"
#include "extended_kalman_filter.h"
#include "hall_controller.h"
#include "hid_controller.h"
#include "led_controller.h"
#include "normalization.h"
#include "performance_profiler.h"
#include "power_manager.h"
#include "sleep_controller.h"
#include "state_machine.h"

#if CADM_PROTOCOL_ENABLE && !DEBUG_STREAM_ENABLE
#error "CADM_PROTOCOL_ENABLE requires DEBUG_STREAM_ENABLE (the serial command listener)"
#endif

#if DEBUG_MAIN_SERIAL || DEBUG_STREAM_ENABLE
#include "helpers.h"
#endif

#if DEBUG_MAIN_SERIAL
#define MAIN_LOG_PRINT(...) Serial.print(__VA_ARGS__)
#define MAIN_LOG_PRINTLN(...) Serial.println(__VA_ARGS__)
#define MAIN_LOG_PRINTF(...) Serial.printf(__VA_ARGS__)
#else
#define MAIN_LOG_PRINT(...)                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                            \
    do {                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                               \
    } while (0)
#define MAIN_LOG_PRINTLN(...)                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                          \
    do {                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                               \
    } while (0)
#define MAIN_LOG_PRINTF(...)                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                           \
    do {                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                               \
    } while (0)
#endif

#if DEBUG_MAIN_PRINT_CORE1_DURATION || DEBUG_MAIN_SERIAL
#define MAIN_TIMING_LOG_PRINT(...) Serial.print(__VA_ARGS__)
#define MAIN_TIMING_LOG_PRINTLN(...) Serial.println(__VA_ARGS__)
#define MAIN_TIMING_LOG_PRINTF(...) Serial.printf(__VA_ARGS__)
#else
#define MAIN_TIMING_LOG_PRINT(...)                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                     \
    do {                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                               \
    } while (0)
#define MAIN_TIMING_LOG_PRINTLN(...)                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                   \
    do {                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                               \
    } while (0)
#define MAIN_TIMING_LOG_PRINTF(...)                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                    \
    do {                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                               \
    } while (0)
#endif

/*
    GLOBAL OBJECTS
*/

#ifdef BOARD_RP2350
// For RP2350, use the alternate I2C pins (SDA1, SCL1) for Wire1
HallSensorController hallController = HallSensorController(Wire1, PIN_MAG1_LS, PIN_MAG2_LS, PIN_MAG3_LS);
#else
// For RP2040, use the default I2C pins (SDA, SCL) for Wire
HallSensorController hallController = HallSensorController(Wire, PIN_MAG1_LS, PIN_MAG2_LS, PIN_MAG3_LS);
#endif
LEDController ledController = LEDController(PIN_LED_LS, PIN_LED_DATA, LED_COUNT);
DipoleModel dipoleModel = DipoleModel();
ExtendedKalmanFilter ekf = ExtendedKalmanFilter();
ButtonController buttonController = ButtonController(PIN_LEFT_BTN, PIN_RIGHT_BTN);
StateMachine stateMachine = StateMachine(ledController, dipoleModel);
HIDController hidController = HIDController();
SleepController sleepController = SleepController();

float latest_estimated_state[12] = {0.0f};

#if DEBUG_STREAM_ENABLE
namespace {
    constexpr size_t kDebugStreamCommandMax = 256;
    constexpr size_t kDebugStreamTxCapacity = 4096;
    constexpr size_t kDebugStreamSampleMax = 512;
    constexpr size_t kLedSnapshotCapacity = 1536;
    constexpr size_t kMaxLedTokens = 24;
#if CADM_PROTOCOL_ENABLE
    // Ring space kept free for CADM replies so debug samples never crowd them out.
    constexpr size_t kDebugStreamReplyReserve = 512;
#else
    constexpr size_t kDebugStreamReplyReserve = 0;
#endif

    bool g_debug_stream_enabled = false;
    uint32_t g_debug_stream_last_host_ms = 0;
    uint32_t g_debug_stream_last_sample_ms = 0;
    bool g_led_watch_enabled = false;
    uint32_t g_led_live_last_ms = 0;
    char g_debug_stream_command[kDebugStreamCommandMax] = {};
    size_t g_debug_stream_command_len = 0;
    bool g_debug_stream_command_overflow = false;
    char g_debug_stream_tx[kDebugStreamTxCapacity] = {};
    size_t g_debug_stream_tx_head = 0;
    size_t g_debug_stream_tx_len = 0;
    char g_led_snapshot[kLedSnapshotCapacity] = {};
    size_t g_led_snapshot_len = 0;
    size_t g_led_snapshot_off = 0;

    // Enqueues a complete message only if it fits; never blocks the control loop.
    // `reserve` bytes at the end of the ring stay free for higher-priority replies.
    void debug_stream_enqueue_with_reserve(const char* data, size_t length, size_t reserve)
    {
        if (!Serial) {
            // Host has not asserted DTR (port closed): drop output instead of
            // letting stale lines pile up in the ring buffer.
            g_debug_stream_tx_head = 0;
            g_debug_stream_tx_len = 0;
            return;
        }
        if (length == 0 || reserve > kDebugStreamTxCapacity || length > kDebugStreamTxCapacity - reserve - g_debug_stream_tx_len) {
            return;
        }
        const size_t tail = (g_debug_stream_tx_head + g_debug_stream_tx_len) % kDebugStreamTxCapacity;
        const size_t first = (length < kDebugStreamTxCapacity - tail) ? length : (kDebugStreamTxCapacity - tail);
        memcpy(g_debug_stream_tx + tail, data, first);
        if (first < length) {
            memcpy(g_debug_stream_tx, data + first, length - first);
        }
        g_debug_stream_tx_len += length;
    }

    void debug_stream_enqueue(const char* data, size_t length)
    {
        debug_stream_enqueue_with_reserve(data, length, kDebugStreamReplyReserve);
    }

    void debug_stream_enqueue_text(const char* text)
    {
        debug_stream_enqueue(text, strlen(text));
    }

    // Drains pending debug bytes into USB CDC only while space is available.
    void debug_stream_drain()
    {
        while (g_debug_stream_tx_len > 0) {
            const int available = Serial.availableForWrite();
            if (available <= 0) {
                return;
            }
            size_t chunk = g_debug_stream_tx_len;
            if (chunk > static_cast<size_t>(available)) {
                chunk = static_cast<size_t>(available);
            }
            const size_t first = (chunk < kDebugStreamTxCapacity - g_debug_stream_tx_head)
                ? chunk
                : (kDebugStreamTxCapacity - g_debug_stream_tx_head);
            const size_t written = Serial.write(
                reinterpret_cast<const uint8_t*>(g_debug_stream_tx + g_debug_stream_tx_head),
                first);
            if (written == 0) {
                return;
            }
            g_debug_stream_tx_head = (g_debug_stream_tx_head + written) % kDebugStreamTxCapacity;
            g_debug_stream_tx_len -= written;
            if (written < chunk) {
                return;
            }
        }
    }

    void led_snapshot_cancel()
    {
        g_led_snapshot_len = 0;
        g_led_snapshot_off = 0;
    }

    bool debug_stream_active(uint32_t now)
    {
        if (!g_debug_stream_enabled) {
            return false;
        }
        if (!Serial) {
            // USB host closed the port (DTR dropped): stop silently.
            g_debug_stream_enabled = false;
            g_debug_stream_last_sample_ms = 0;
            g_led_watch_enabled = false;
            g_led_live_last_ms = 0;
            led_snapshot_cancel();
            g_debug_stream_tx_head = 0;
            g_debug_stream_tx_len = 0;
            return false;
        }
        if ((now - g_debug_stream_last_host_ms) > DEBUG_STREAM_HOST_TIMEOUT_MS) {
            g_debug_stream_enabled = false;
            g_debug_stream_last_sample_ms = 0;
            g_led_watch_enabled = false;
            g_led_live_last_ms = 0;
            led_snapshot_cancel();
            debug_stream_enqueue_text("Debug stream: OFF (host timeout)\n");
            return false;
        }
        return true;
    }

    void debug_stream_log_text(const char* text)
    {
        if (g_debug_stream_enabled && Serial) {
            char line[128];
            const int written = snprintf(line, sizeof(line), "%s\n", text);
            if (written > 0) {
                debug_stream_enqueue(line, static_cast<size_t>(written));
            }
        }
    }

    // Emits one complete line including the trailing newline in a single ring
    // write so the host never observes a partial line split by another message.
    void led_emit_line(const char* text)
    {
        char line[192];
        const int written = snprintf(line, sizeof(line), "%s\n", text);
        if (written <= 0) {
            return;
        }
        size_t length = static_cast<size_t>(written);
        if (length >= sizeof(line)) {
            length = sizeof(line) - 1;
        }
        debug_stream_enqueue(line, length);
    }

    void led_emit_live_sample()
    {
        uint8_t rgb[LEDController::NUM_LEDS][3];
        ledController.get_output_rgb(rgb);
        char line[96];
        int pos = snprintf(line, sizeof(line), "LED LIVE");
        if (pos <= 0 || static_cast<size_t>(pos) >= sizeof(line)) {
            return;
        }
        for (uint8_t i = 0; i < LEDController::NUM_LEDS; ++i) {
            const int written = snprintf(
                line + pos,
                sizeof(line) - static_cast<size_t>(pos),
                " %02X%02X%02X",
                static_cast<unsigned>(rgb[i][0]),
                static_cast<unsigned>(rgb[i][1]),
                static_cast<unsigned>(rgb[i][2]));
            if (written <= 0 || static_cast<size_t>(pos + written) >= sizeof(line)) {
                return;
            }
            pos += written;
        }
        if (static_cast<size_t>(pos) + 1 >= sizeof(line)) {
            return;
        }
        line[pos++] = '\n';
        debug_stream_enqueue(line, static_cast<size_t>(pos));
    }

    struct LedToken {
        const char* start;
        size_t len;
    };

    bool led_token_is(const LedToken& token, const char* text)
    {
        const size_t len = strlen(text);
        return token.len == len && memcmp(token.start, text, len) == 0;
    }

    // Splits on single spaces; rejects leading, double and trailing spaces.
    bool led_tokenize(const char* line, LedToken* tokens, size_t max_tokens, size_t& count)
    {
        count = 0;
        const char* p = line;
        while (*p != '\0') {
            if (*p == ' ') {
                return false;
            }
            if (count >= max_tokens) {
                return false;
            }
            const char* start = p;
            while (*p != '\0' && *p != ' ') {
                ++p;
            }
            tokens[count].start = start;
            tokens[count].len = static_cast<size_t>(p - start);
            ++count;
            if (*p == ' ') {
                ++p;
                if (*p == '\0') {
                    return false;
                }
            }
        }
        return count > 0;
    }

    bool led_parse_u32_range(const LedToken& token, uint32_t max_value, uint32_t& value)
    {
        if (token.len == 0) {
            return false;
        }
        uint32_t parsed = 0;
        for (size_t i = 0; i < token.len; ++i) {
            const char c = token.start[i];
            if (c < '0' || c > '9') {
                return false;
            }
            if (parsed > max_value / 10u) {
                return false;
            }
            parsed *= 10u;
            const uint32_t digit = static_cast<uint32_t>(c - '0');
            if (digit > max_value - parsed) {
                return false;
            }
            parsed += digit;
        }
        value = parsed;
        return true;
    }

    bool led_parse_u32_between(const LedToken& token, uint32_t min_value, uint32_t max_value, uint32_t& value)
    {
        return led_parse_u32_range(token, max_value, value) && value >= min_value;
    }

    bool led_parse_bool(const LedToken& token, bool& value)
    {
        if (token.len != 1) {
            return false;
        }
        if (token.start[0] == '0') {
            value = false;
            return true;
        }
        if (token.start[0] == '1') {
            value = true;
            return true;
        }
        return false;
    }

    int led_hex_digit(char c)
    {
        if (c >= '0' && c <= '9') {
            return c - '0';
        }
        if (c >= 'A' && c <= 'F') {
            return c - 'A' + 10;
        }
        if (c >= 'a' && c <= 'f') {
            return c - 'a' + 10;
        }
        return -1;
    }

    bool led_parse_hex(const LedToken& token, uint32_t& value)
    {
        if (token.len < 1 || token.len > 6) {
            return false;
        }
        uint32_t parsed = 0;
        for (size_t i = 0; i < token.len; ++i) {
            const int digit = led_hex_digit(token.start[i]);
            if (digit < 0) {
                return false;
            }
            parsed = (parsed << 4) | static_cast<uint32_t>(digit);
        }
        value = parsed;
        return true;
    }

    void led_snapshot_append(const char* line, int written)
    {
        if (written <= 0) {
            return;
        }
        size_t length = static_cast<size_t>(written);
        if (length >= 192) {
            length = 191;
        }
        if (g_led_snapshot_len + length > kLedSnapshotCapacity) {
            return;
        }
        memcpy(g_led_snapshot + g_led_snapshot_len, line, length);
        g_led_snapshot_len += length;
    }

    // Builds the full config snapshot into a staging buffer. The staged lines
    // are pumped into the TX ring only when they fit, so slow USB hosts never
    // cause partial snapshots or a missing LED END terminator.
    void led_snapshot_start()
    {
        g_led_snapshot_len = 0;
        g_led_snapshot_off = 0;
        const LEDController::Config& cfg = ledController.get_config();
        char line[192];

        int written = snprintf(
            line,
            sizeof(line),
            "LED CFG %u %u %u %u %06lX %06lX %u %u %u %u %06lX %u %u %u %u %u %u %u %u\n",
            static_cast<unsigned>(cfg.enabled ? 1 : 0),
            static_cast<unsigned>(cfg.mode),
            static_cast<unsigned>(cfg.submode),
            static_cast<unsigned>(cfg.clockwise ? 1 : 0),
            static_cast<unsigned long>(cfg.color & 0xFFFFFFu),
            static_cast<unsigned long>(cfg.color2 & 0xFFFFFFu),
            static_cast<unsigned>(cfg.brightness),
            static_cast<unsigned>(cfg.step1_ms),
            static_cast<unsigned>(cfg.step2_ms),
            static_cast<unsigned>(cfg.input_glow_enabled ? 1 : 0),
            static_cast<unsigned long>(cfg.input_glow_color & 0xFFFFFFu),
            static_cast<unsigned>(cfg.input_glow_min_brightness),
            static_cast<unsigned>(cfg.input_glow_max_brightness),
            static_cast<unsigned>(cfg.input_glow_sensitivity_pct),
            static_cast<unsigned>(cfg.input_glow_z_enabled ? 1 : 0),
            static_cast<unsigned>(cfg.input_glow_rz_enabled ? 1 : 0),
            static_cast<unsigned>(cfg.fade_on_ms),
            static_cast<unsigned>(cfg.fade_off_ms),
            static_cast<unsigned>(cfg.custom_leds_enabled ? 1 : 0));
        led_snapshot_append(line, written);

        for (uint8_t i = 0; i < LEDController::NUM_LEDS; ++i) {
            const LEDController::LedPixel& p = cfg.pixels[i];
            written = snprintf(
                line,
                sizeof(line),
                "LED PIX %u %u %06lX %u\n",
                static_cast<unsigned>(i),
                static_cast<unsigned>(p.enabled ? 1 : 0),
                static_cast<unsigned long>(p.color & 0xFFFFFFu),
                static_cast<unsigned>(p.brightness));
            led_snapshot_append(line, written);
        }

        for (uint8_t id = 0; id < LEDController::ACTION_COUNT; ++id) {
            const LEDController::ActionAnim& a = cfg.actions[id];
            written = snprintf(
                line,
                sizeof(line),
                "LED ACT %u %u %u %u %u %06lX %u %u %u %u\n",
                static_cast<unsigned>(id),
                static_cast<unsigned>(a.enabled ? 1 : 0),
                static_cast<unsigned>(a.mode),
                static_cast<unsigned>(a.submode),
                static_cast<unsigned>(a.clockwise ? 1 : 0),
                static_cast<unsigned long>(a.color & 0xFFFFFFu),
                static_cast<unsigned>(a.step1_ms),
                static_cast<unsigned>(a.step2_ms),
                static_cast<unsigned>(a.repeats),
                static_cast<unsigned>(a.brightness));
            led_snapshot_append(line, written);
        }

        written = snprintf(line, sizeof(line), "LED END\n");
        led_snapshot_append(line, written);
    }

    void led_snapshot_pump()
    {
        if (g_led_snapshot_off >= g_led_snapshot_len) {
            return;
        }
        while (g_led_snapshot_off < g_led_snapshot_len) {
            const size_t remaining = g_led_snapshot_len - g_led_snapshot_off;
            const size_t free_space = kDebugStreamTxCapacity - kDebugStreamReplyReserve - g_debug_stream_tx_len;
            if (remaining <= free_space) {
                debug_stream_enqueue(g_led_snapshot + g_led_snapshot_off, remaining);
                g_led_snapshot_off = g_led_snapshot_len;
                return;
            }
            const char* start = g_led_snapshot + g_led_snapshot_off;
            const char* newline = static_cast<const char*>(memchr(start, '\n', remaining));
            if (newline == nullptr) {
                led_snapshot_cancel();
                return;
            }
            const size_t line_len = static_cast<size_t>(newline - start) + 1;
            if (line_len > free_space) {
                return;
            }
            debug_stream_enqueue(start, line_len);
            g_led_snapshot_off += line_len;
        }
    }

    const char* led_invalid_reply_for_line(const char* line)
    {
        const char* p = line + 3;
        while (*p == ' ') {
            ++p;
        }
        const char* word = p;
        while (*p != '\0' && *p != ' ') {
            ++p;
        }
        const size_t len = static_cast<size_t>(p - word);
        auto word_is = [&](const char* name) {
            return len == strlen(name) && memcmp(word, name, len) == 0;
        };
        if (word_is("SET")) {
            return "LED ERR invalid_set";
        }
        if (word_is("PIX")) {
            return "LED ERR invalid_pix";
        }
        if (word_is("ALL")) {
            return "LED ERR invalid_all";
        }
        if (word_is("ACT")) {
            return "LED ERR invalid_act";
        }
        if (word_is("TEST")) {
            return "LED ERR invalid_test";
        }
        if (word_is("PREVIEW")) {
            return "LED ERR invalid_preview";
        }
        if (word_is("WATCH")) {
            return "LED ERR invalid_watch";
        }
        return "LED ERR unknown_cmd";
    }

    void led_handle_command(const char* line)
    {
        LedToken tokens[kMaxLedTokens];
        size_t count = 0;
        if (!led_tokenize(line, tokens, kMaxLedTokens, count) || count < 2 || !led_token_is(tokens[0], "LED")) {
            led_emit_line(led_invalid_reply_for_line(line));
            return;
        }

        if (led_token_is(tokens[1], "INFO")) {
            if (count != 2) {
                led_emit_line("LED ERR unknown_cmd");
                return;
            }
            char buf[96];
            const int written = snprintf(
                buf,
                sizeof(buf),
                "LED INFO v=%u leds=%u actions=%u saved=%u",
                static_cast<unsigned>(LEDController::PROTOCOL_VERSION),
                static_cast<unsigned>(LEDController::NUM_LEDS),
                static_cast<unsigned>(LEDController::ACTION_COUNT),
                static_cast<unsigned>(ledController.has_saved_config() ? 1 : 0));
            if (written > 0) {
                led_emit_line(buf);
            }
            return;
        }
        if (led_token_is(tokens[1], "GET")) {
            if (count != 2) {
                led_emit_line("LED ERR unknown_cmd");
                return;
            }
            led_snapshot_start();
            return;
        }
        if (led_token_is(tokens[1], "SET")) {
            bool en, cw, glow_en, glow_z, glow_rz, custom_en;
            uint32_t mode_v, sub_v, color, color2, bri, step1, step2;
            uint32_t glow_color, glow_min, glow_max, glow_sens, fade_on, fade_off;
            const bool ok = count == 21
                && led_parse_bool(tokens[2], en)
                && led_parse_u32_range(tokens[3], static_cast<uint32_t>(LEDController::Mode::OFF), mode_v)
                && led_parse_u32_range(tokens[4], static_cast<uint32_t>(LEDController::SubMode::SPINNER_FULL), sub_v)
                && led_parse_bool(tokens[5], cw)
                && led_parse_hex(tokens[6], color)
                && led_parse_hex(tokens[7], color2)
                && led_parse_u32_range(tokens[8], 255, bri)
                && led_parse_u32_range(tokens[9], 5000, step1)
                && led_parse_u32_range(tokens[10], 5000, step2)
                && led_parse_bool(tokens[11], glow_en)
                && led_parse_hex(tokens[12], glow_color)
                && led_parse_u32_range(tokens[13], 255, glow_min)
                && led_parse_u32_range(tokens[14], 255, glow_max)
                && led_parse_u32_between(tokens[15], 10, 300, glow_sens)
                && led_parse_bool(tokens[16], glow_z)
                && led_parse_bool(tokens[17], glow_rz)
                && led_parse_u32_range(tokens[18], 10000, fade_on)
                && led_parse_u32_range(tokens[19], 10000, fade_off)
                && led_parse_bool(tokens[20], custom_en);
            if (!ok) {
                led_emit_line("LED ERR invalid_set");
                return;
            }
            LEDController::Config cfg = ledController.get_config();
            cfg.enabled = en;
            cfg.mode = static_cast<LEDController::Mode>(mode_v);
            cfg.submode = static_cast<LEDController::SubMode>(sub_v);
            cfg.clockwise = cw;
            cfg.color = color;
            cfg.color2 = color2;
            cfg.brightness = static_cast<uint8_t>(bri);
            cfg.step1_ms = static_cast<uint16_t>(step1);
            cfg.step2_ms = static_cast<uint16_t>(step2);
            cfg.input_glow_enabled = glow_en;
            cfg.input_glow_color = glow_color;
            cfg.input_glow_min_brightness = static_cast<uint8_t>(glow_min);
            cfg.input_glow_max_brightness = static_cast<uint8_t>(glow_max);
            cfg.input_glow_sensitivity_pct = static_cast<uint16_t>(glow_sens);
            cfg.input_glow_z_enabled = glow_z;
            cfg.input_glow_rz_enabled = glow_rz;
            cfg.fade_on_ms = static_cast<uint16_t>(fade_on);
            cfg.fade_off_ms = static_cast<uint16_t>(fade_off);
            cfg.custom_leds_enabled = custom_en;
            ledController.apply_config(cfg, true);
            led_emit_line("LED OK SET");
            return;
        }
        if (led_token_is(tokens[1], "PIX")) {
            bool en;
            uint32_t idx, color, bri;
            const bool ok = count == 6
                && led_parse_u32_range(tokens[2], LEDController::NUM_LEDS - 1, idx)
                && led_parse_bool(tokens[3], en)
                && led_parse_hex(tokens[4], color)
                && led_parse_u32_range(tokens[5], 255, bri);
            if (!ok) {
                led_emit_line("LED ERR invalid_pix");
                return;
            }
            ledController.set_pixel(
                static_cast<uint8_t>(idx),
                en,
                color,
                static_cast<uint8_t>(bri),
                true);
            char buf[32];
            snprintf(buf, sizeof(buf), "LED OK PIX %u", static_cast<unsigned>(idx));
            led_emit_line(buf);
            return;
        }
        if (led_token_is(tokens[1], "ALL")) {
            bool en;
            uint32_t color, bri;
            const bool ok = count == 5
                && led_parse_bool(tokens[2], en)
                && led_parse_hex(tokens[3], color)
                && led_parse_u32_range(tokens[4], 255, bri);
            if (!ok) {
                led_emit_line("LED ERR invalid_all");
                return;
            }
            ledController.set_all_pixels(en, color, static_cast<uint8_t>(bri), true);
            led_emit_line("LED OK ALL");
            return;
        }
        if (led_token_is(tokens[1], "ACT")) {
            bool en, cw;
            uint32_t id, mode_v, sub_v, color, step1, step2, repeats, bri;
            const bool ok = count == 12
                && led_parse_u32_range(tokens[2], LEDController::ACTION_COUNT - 1, id)
                && led_parse_bool(tokens[3], en)
                && led_parse_u32_range(tokens[4], static_cast<uint32_t>(LEDController::Mode::OFF), mode_v)
                && led_parse_u32_range(tokens[5], static_cast<uint32_t>(LEDController::SubMode::SPINNER_FULL), sub_v)
                && led_parse_bool(tokens[6], cw)
                && led_parse_hex(tokens[7], color)
                && led_parse_u32_range(tokens[8], 5000, step1)
                && led_parse_u32_range(tokens[9], 5000, step2)
                && led_parse_u32_between(tokens[10], 1, 20, repeats)
                && led_parse_u32_range(tokens[11], 255, bri);
            if (!ok) {
                led_emit_line("LED ERR invalid_act");
                return;
            }
            LEDController::ActionAnim anim{};
            anim.enabled = en;
            anim.mode = static_cast<LEDController::Mode>(mode_v);
            anim.submode = static_cast<LEDController::SubMode>(sub_v);
            anim.clockwise = cw;
            anim.color = color;
            anim.step1_ms = static_cast<uint16_t>(step1);
            anim.step2_ms = static_cast<uint16_t>(step2);
            anim.repeats = static_cast<uint8_t>(repeats);
            anim.brightness = static_cast<uint8_t>(bri);
            ledController.set_action(static_cast<uint8_t>(id), anim);
            char buf[32];
            snprintf(buf, sizeof(buf), "LED OK ACT %u", static_cast<unsigned>(id));
            led_emit_line(buf);
            return;
        }
        if (led_token_is(tokens[1], "SAVE")) {
            if (count != 2) {
                led_emit_line("LED ERR unknown_cmd");
                return;
            }
            led_emit_line(ledController.save_config_to_fs() ? "LED OK SAVE" : "LED ERR save_failed");
            return;
        }
        if (led_token_is(tokens[1], "LOAD")) {
            if (count != 2) {
                led_emit_line("LED ERR unknown_cmd");
                return;
            }
            if (ledController.load_config_from_fs(true)) {
                led_emit_line("LED OK LOAD");
                led_snapshot_start();
            }
            else {
                led_emit_line("LED ERR load_failed");
            }
            return;
        }
        if (led_token_is(tokens[1], "RESET")) {
            if (count != 2) {
                led_emit_line("LED ERR unknown_cmd");
                return;
            }
            ledController.apply_config(LEDController::default_config(), true);
            led_emit_line("LED OK RESET");
            led_snapshot_start();
            return;
        }
        if (led_token_is(tokens[1], "FACTORY")) {
            if (count != 2) {
                led_emit_line("LED ERR unknown_cmd");
                return;
            }
            const bool deleted = ledController.delete_config_from_fs();
            ledController.apply_config(LEDController::default_config(), true);
            led_emit_line(deleted ? "LED OK FACTORY" : "LED ERR factory_failed");
            led_snapshot_start();
            return;
        }
        if (led_token_is(tokens[1], "TEST")) {
            uint32_t id;
            if (count != 3 || !led_parse_u32_range(tokens[2], LEDController::ACTION_COUNT - 1, id)) {
                led_emit_line("LED ERR invalid_test");
                return;
            }
            const LEDController::Action act = static_cast<LEDController::Action>(id);
            const LEDController::ActionAnim& anim = ledController.get_config().actions[id];
            bool started = false;
            if (act == LEDController::Action::WAKE || act == LEDController::Action::SLEEP) {
                started = ledController.trigger_action(act);
            }
            else {
                started = ledController.preview_animation(anim);
            }
            if (!started) {
                led_emit_line("LED ERR test_failed");
                return;
            }
            char buf[32];
            snprintf(buf, sizeof(buf), "LED OK TEST %u", static_cast<unsigned>(id));
            led_emit_line(buf);
            return;
        }
        if (led_token_is(tokens[1], "PREVIEW")) {
            bool cw;
            uint32_t mode_v, sub_v, color, step1, step2, repeats, bri;
            const bool ok = count == 10
                && led_parse_u32_range(tokens[2], static_cast<uint32_t>(LEDController::Mode::OFF), mode_v)
                && led_parse_u32_range(tokens[3], static_cast<uint32_t>(LEDController::SubMode::SPINNER_FULL), sub_v)
                && led_parse_bool(tokens[4], cw)
                && led_parse_hex(tokens[5], color)
                && led_parse_u32_range(tokens[6], 5000, step1)
                && led_parse_u32_range(tokens[7], 5000, step2)
                && led_parse_u32_between(tokens[8], 1, 20, repeats)
                && led_parse_u32_range(tokens[9], 255, bri);
            if (!ok) {
                led_emit_line("LED ERR invalid_preview");
                return;
            }
            LEDController::ActionAnim anim{};
            anim.enabled = true;
            anim.mode = static_cast<LEDController::Mode>(mode_v);
            anim.submode = static_cast<LEDController::SubMode>(sub_v);
            anim.clockwise = cw;
            anim.color = color;
            anim.step1_ms = static_cast<uint16_t>(step1);
            anim.step2_ms = static_cast<uint16_t>(step2);
            anim.repeats = static_cast<uint8_t>(repeats);
            anim.brightness = static_cast<uint8_t>(bri);
            if (!ledController.preview_animation(anim)) {
                led_emit_line("LED ERR preview_failed");
                return;
            }
            led_emit_line("LED OK PREVIEW");
            return;
        }
        if (led_token_is(tokens[1], "WATCH")) {
            if (count != 3) {
                led_emit_line("LED ERR invalid_watch");
                return;
            }
            if (led_token_is(tokens[2], "ON")) {
                g_led_watch_enabled = true;
                g_led_live_last_ms = 0;
                led_emit_line("LED OK WATCH ON");
                return;
            }
            if (led_token_is(tokens[2], "OFF")) {
                g_led_watch_enabled = false;
                g_led_live_last_ms = 0;
                led_emit_line("LED OK WATCH OFF");
                return;
            }
            led_emit_line("LED ERR invalid_watch");
            return;
        }
        led_emit_line("LED ERR unknown_cmd");
    }

#if CADM_PROTOCOL_ENABLE
    Cadm::LittleFsStorage g_cadm_storage;
    Cadm::Handler g_cadm_handler(g_cadm_storage);
    bool g_cadm_fs_ready = false;
    uint8_t g_cadm_last_sensor_status = 0xFF;
    bool g_cadm_overflow_seen = false;

    const char* cadm_state_name(StateMachine::State state)
    {
        switch (state) {
            case StateMachine::State::BOOT:
                return "BOOT";
            case StateMachine::State::CHECK_SENSORS:
                return "CHECK_SENSORS";
            case StateMachine::State::SENSOR_ERROR:
                return "SENSOR_ERROR";
            case StateMachine::State::SENSOR_RECONNECT:
                return "SENSOR_RECONNECT";
            case StateMachine::State::CALIBRATION_FROM_FILE:
                return "CALIBRATION_FROM_FILE";
            case StateMachine::State::CALIBRATE_COLLECT:
                return "CALIBRATE_COLLECT";
            case StateMachine::State::CALIBRATE_COMPUTE:
                return "CALIBRATE_COMPUTE";
            case StateMachine::State::RUNNING:
                return "RUNNING";
            case StateMachine::State::RUNNING_WITHOUT_CALIBRATION:
                return "RUNNING_WITHOUT_CALIBRATION";
            case StateMachine::State::SLEEP:
                return "SLEEP";
        }
        return "UNKNOWN_STATE";
    }

    const char* cadm_cal_load_name(Calibration::LoadState state)
    {
        switch (state) {
            case Calibration::LoadState::NO_FILE_USING_DEFAULTS:
                return "missing";
            case Calibration::LoadState::FROM_FILE:
                return "file";
            case Calibration::LoadState::CALIBRATION_FAILED:
                return "failed";
            case Calibration::LoadState::CALIBRATION_SUCCESSFUL_SAVED:
                return "saved";
            case Calibration::LoadState::CALIBRATION_SUCCESSFUL_SAVED_FAILED:
                return "save_failed";
        }
        return "missing";
    }

    Cadm::DeviceStatus cadm_device_status()
    {
        Cadm::DeviceStatus status;
        const StateMachine::State state = stateMachine.get_state();
        status.state_name = cadm_state_name(state);
        status.cal_load = cadm_cal_load_name(stateMachine.get_calibration_load_state());
        if (state == StateMachine::State::SENSOR_ERROR || state == StateMachine::State::SENSOR_RECONNECT) {
            status.sensor = "error";
        }
        else if (g_cadm_last_sensor_status == 0xFF) {
            status.sensor = "unknown";
        }
        else {
            status.sensor = (g_cadm_last_sensor_status == HALL_STATUS_OK) ? "ok" : "error";
        }
        status.debug_stream = g_debug_stream_enabled;
        status.led_watch = g_led_watch_enabled && g_debug_stream_enabled;
        status.fs_ready = g_cadm_fs_ready;
#ifdef BOARD_RP2350
        status.board = "rp2350";
#else
        status.board = "rp2040";
#endif
        return status;
    }

    void cadm_note_sensor_status(uint8_t status)
    {
        g_cadm_last_sensor_status = status;
    }

    // Replies use the reserved ring space so they are emitted even while a debug
    // sample burst is streaming.
    void cadm_emit_reply(const char* reply)
    {
        char line[Cadm::kMaxLineLen + 2];
        const int written = snprintf(line, sizeof(line), "%s\n", reply);
        if (written <= 0 || static_cast<size_t>(written) >= sizeof(line)) {
            return;
        }
        debug_stream_enqueue_with_reserve(line, static_cast<size_t>(written), 0);
    }

    void cadm_handle_command(const char* line, uint32_t now)
    {
        char reply[Cadm::kMaxLineLen + 1];
        const Cadm::DeviceStatus status = cadm_device_status();
        if (g_cadm_handler.handle_line(line, now, status, reply, sizeof(reply))) {
            cadm_emit_reply(reply);
        }
    }

    // Overlong lines are dropped by the input buffer; report a rate-limited
    // bad_line when the overflowed line started with the CADM prefix.
    void cadm_handle_overflow(uint32_t now)
    {
        char reply[Cadm::kMaxLineLen + 1];
        if (g_cadm_handler.handle_overlong(now, reply, sizeof(reply))) {
            cadm_emit_reply(reply);
        }
    }
#endif

    void debug_stream_handle_command(const char* line, uint32_t now)
    {
        if (strncmp(line, "LED", 3) == 0 && (line[3] == ' ' || line[3] == '\0')) {
            led_handle_command(line);
            return;
        }
#if CADM_PROTOCOL_ENABLE
        if (strncmp(line, "CADM ", 5) == 0) {
            cadm_handle_command(line, now);
            return;
        }
#endif
        if (strcmp(line, "DBG ON") == 0 || strcmp(line, "DBG 1") == 0) {
            const bool was_enabled = g_debug_stream_enabled;
            g_debug_stream_enabled = true;
            g_debug_stream_last_host_ms = now;
            if (!was_enabled) {
                g_debug_stream_last_sample_ms = 0;
                debug_stream_enqueue_text("Debug stream: ON\n");
            }
            return;
        }
        if (strcmp(line, "DBG OFF") == 0 || strcmp(line, "DBG 0") == 0) {
            g_debug_stream_enabled = false;
            g_debug_stream_last_sample_ms = 0;
            g_led_watch_enabled = false;
            g_led_live_last_ms = 0;
            led_snapshot_cancel();
            debug_stream_enqueue_text("Debug stream: OFF\n");
            return;
        }
        if (strcmp(line, "DBG PING") == 0 || strcmp(line, "DBG KEEPALIVE") == 0) {
            g_debug_stream_last_host_ms = now;
        }
    }

    void debug_stream_poll_input(uint32_t now)
    {
        while (Serial.available() > 0) {
            const int value = Serial.read();
            if (value < 0) {
                break;
            }
            const char ch = static_cast<char>(value);
            if (ch == '\r') {
                continue;
            }
            if (ch == '\n') {
                if (!g_debug_stream_command_overflow && g_debug_stream_command_len > 0) {
                    g_debug_stream_command[g_debug_stream_command_len] = '\0';
                    debug_stream_handle_command(g_debug_stream_command, now);
                }
#if CADM_PROTOCOL_ENABLE
                else if (g_debug_stream_command_overflow && g_cadm_overflow_seen) {
                    cadm_handle_overflow(now);
                }
                g_cadm_overflow_seen = false;
#endif
                g_debug_stream_command_len = 0;
                g_debug_stream_command_overflow = false;
            }
            else if (g_debug_stream_command_len + 1 < kDebugStreamCommandMax) {
                g_debug_stream_command[g_debug_stream_command_len++] = ch;
            }
            else {
                g_debug_stream_command_overflow = true;
#if CADM_PROTOCOL_ENABLE
                g_cadm_overflow_seen = (g_debug_stream_command_len >= 5 && strncmp(g_debug_stream_command, "CADM ", 5) == 0);
#endif
            }
        }
    }

    void debug_stream_emit_sample(uint8_t sensor_status, float raw_sensor_data[9], float estimated_state[12])
    {
        char buffer[kDebugStreamSampleMax];
        if (sensor_status != HALL_STATUS_OK) {
            const int written = snprintf(buffer, sizeof(buffer), "Debug: sensor status=0x%02X\n", sensor_status);
            if (written > 0) {
                debug_stream_enqueue(buffer, static_cast<size_t>(written));
            }
            return;
        }

        float temperatures[3] = {NAN, NAN, NAN};
        const uint8_t temperature_status = hallController.readTemperatures(temperatures);
        if (temperature_status != HALL_STATUS_OK) {
            const int written = snprintf(buffer, sizeof(buffer), "Debug: temperature status=0x%02X\n", temperature_status);
            if (written > 0) {
                debug_stream_enqueue(buffer, static_cast<size_t>(written));
            }
            return;
        }

        const int written = Helpers::format_debug_sample(
            buffer,
            sizeof(buffer),
            raw_sensor_data,
            temperatures,
            estimated_state);
        if (written > 0) {
            debug_stream_enqueue(buffer, static_cast<size_t>(written));
        }
    }
}
#endif

#if defined(ENABLE_PERFORMANCE_PROFILING) && (PERFORMANCE_PROFILING_LEVEL == 1)
namespace {
    uint32_t g_lite_last_filtered_arrival_us = 0;
    uint64_t g_lite_sum_interval_us = 0;
    uint32_t g_lite_interval_count = 0;
    uint32_t g_lite_min_interval_us = 0;
    uint32_t g_lite_max_interval_us = 0;
    uint32_t g_lite_last_print_ms = 0;

    void lite_profiler_on_new_filtered_value(uint32_t now_ms)
    {
        const uint32_t now_us = micros();

        if (g_lite_last_filtered_arrival_us != 0) {
            const uint32_t dt_us = now_us - g_lite_last_filtered_arrival_us;
            g_lite_sum_interval_us += dt_us;
            g_lite_interval_count += 1;

            if (g_lite_min_interval_us == 0 || dt_us < g_lite_min_interval_us) {
                g_lite_min_interval_us = dt_us;
            }
            if (dt_us > g_lite_max_interval_us) {
                g_lite_max_interval_us = dt_us;
            }
        }
        g_lite_last_filtered_arrival_us = now_us;

        if (g_lite_last_print_ms == 0) {
            g_lite_last_print_ms = now_ms;
            return;
        }

        if ((now_ms - g_lite_last_print_ms) < PERFORMANCE_PRINT_INTERVAL_MS) {
            return;
        }

        g_lite_last_print_ms = now_ms;
        if (g_lite_interval_count == 0) {
            return;
        }

        const float avg_interval_us = static_cast<float>(g_lite_sum_interval_us) / static_cast<float>(g_lite_interval_count);
        const float avg_hz = 1000000.0f / avg_interval_us;

        Serial.println("[PERFORMANCE][light]");
        Serial.print("  filtered_interval_avg_us: ");
        Serial.printf("%.2f", avg_interval_us);
        Serial.println();
        Serial.print("  filtered_rate_avg_hz: ");
        Serial.printf("%.2f", avg_hz);
        Serial.println();
        Serial.print("  filtered_interval_min_us: ");
        Serial.print(g_lite_min_interval_us);
        Serial.println();
        Serial.print("  filtered_interval_max_us: ");
        Serial.print(g_lite_max_interval_us);
        Serial.println();

        g_lite_sum_interval_us = 0;
        g_lite_interval_count = 0;
        g_lite_min_interval_us = 0;
        g_lite_max_interval_us = 0;
    }
}
#endif

void setup()
{
    PowerManager::begin();

    Serial.begin(115200);

    // Initialize HID controller for USB communication
    hidController.begin();

    // Initialize the hall sensor controller
    hallController.begin();

    // Initialize the LED controller
    ledController.begin();

    // Initialize the button controller
    buttonController.begin();

    // Initialize filesystem before boot state so saved LED config applies at power-on.
    const bool fs_ok = Calibration::initialize_filesystem();
    if (fs_ok) {
        ledController.load_config_from_fs(false);
    }
#if CADM_PROTOCOL_ENABLE
    g_cadm_fs_ready = fs_ok;
    if (fs_ok) {
        // Remove unfinished staging files and finish any interrupted calibration swap.
        g_cadm_handler.boot_cleanup();
    }
#endif

    // Initialize the state machine
    stateMachine.enter_BOOT();

    if (!fs_ok) {
        ledController.queue_blinking_animation(LED_CALIBRATION_FAILURE_COLOR, 200, 200, 1); // blink MAGENTA one time to indicate filesystem initialization failure
    }
}

void loop()
{
    const uint32_t now = millis();
    float rawSensorData[9];
    uint8_t sensor_status;
    bool send_hid_report = false;

#if DEBUG_STREAM_ENABLE
    debug_stream_poll_input(now);
#if CADM_PROTOCOL_ENABLE
    g_cadm_handler.poll(now);
#endif
    debug_stream_active(now);
    debug_stream_drain();
#endif

    StateMachine::State current_state = stateMachine.get_state();

    switch (current_state) {
        case StateMachine::State::BOOT: {
            // Give some time for the system to stabilize, then transition to CHECK_SENSORS

            // Read raw sensor data from the hall sensors, do nothing with it just yet
            sensor_status = hallController.read(rawSensorData);
#if CADM_PROTOCOL_ENABLE
            cadm_note_sensor_status(sensor_status);
#endif

            stateMachine.handle_BOOT(now);
            break;
        }

        case StateMachine::State::CHECK_SENSORS: {
            // Check if the hall sensors are delivering valid data
            sensor_status = hallController.read(rawSensorData);
#if CADM_PROTOCOL_ENABLE
            cadm_note_sensor_status(sensor_status);
#endif
#if DEBUG_MAIN_SERIAL
            Helpers::print_raw_sensor_data(rawSensorData);
#endif

            stateMachine.handle_CHECK_SENSORS(sensor_status == HALL_STATUS_OK);
            break;
        }

        case StateMachine::State::SENSOR_ERROR: {
            // Failed to get hall sensor values, reattempt CHECK_SENSORS repeatedly after a delay
            if (now - stateMachine.get_last_state_change_time_ms() > SENSOR_RECONNECT_DELAY_MS) {
                stateMachine.enter_SENSOR_RECONNECT();
            }
            break;
        }

        case StateMachine::State::SENSOR_RECONNECT: {
            // Reattempt to reconnect to hall sensors
            hallController.begin(); // Reinitialize the hall sensor controller
            stateMachine.enter_CHECK_SENSORS();
            break;
        }

        case StateMachine::State::CALIBRATION_FROM_FILE: {
            // Attempt to load calibration data from file
            stateMachine.handle_CALIBRATION_FROM_FILE();
            break;
        }

        case StateMachine::State::CALIBRATE_COLLECT: {
            // Collect raw sensor data for calibration

            // Handle completeness and timeout checks for calibration collection
            if (stateMachine.handle_CALIBRATE_COLLECT_partial(now)) {
                break;
            }

            // Read raw sensor data from the hall sensors and add it to the calibration samples
            if (now - stateMachine.get_last_calibration_sample_time_ms() >= CALIBRATION_SAMPLE_DELAY_MS) {
                sensor_status = hallController.read(rawSensorData);
#if CADM_PROTOCOL_ENABLE
                cadm_note_sensor_status(sensor_status);
#endif
                if (sensor_status == HALL_STATUS_OK) {
                    Calibration::add_sample(rawSensorData);
                    stateMachine.set_last_calibration_sample_time_ms(now);
                }
            }
            break;
        }

        case StateMachine::State::CALIBRATE_COMPUTE: {
            stateMachine.handle_CALIBRATE_COMPUTE();
            break;
        }

        case StateMachine::State::RUNNING_WITHOUT_CALIBRATION:
        case StateMachine::State::RUNNING: {
            // RUNNING state: Normal operation
            // Check for Core 1 response and update the latest estimated state
            // read raw sensor data, send to Core 1 for processing

            // Ensure modules and Core 1 are in the correct state
            PowerManager::exitSleep();
            hallController.enterFastMode();
            CoreMailbox::setCore1Sleeping(false);

            static uint32_t last_filtered_seq = 0;
            CoreMailbox::FilteredData local_filtered = {};

            if (CoreMailbox::consumeFiltered(last_filtered_seq, local_filtered)) {

                stateMachine.set_last_filtered_data_received_time_ms(now);

#if defined(ENABLE_PERFORMANCE_PROFILING) && (PERFORMANCE_PROFILING_LEVEL == 1)
                lite_profiler_on_new_filtered_value(now);
#endif

                for (int index = 0; index < 12; ++index) {
                    latest_estimated_state[index] = local_filtered.state[index];
                }
                send_hid_report = true;

#if DEBUG_MAIN_PRINT_CORE1_DURATION
                // Print roundtrip time between consecutive readings->filtering->return
                // Implies frequency of HID updates must be less than this
                float dt_ms = local_filtered.dt * 1e3;
                MAIN_TIMING_LOG_PRINT("Filter DT: ");
                MAIN_TIMING_LOG_PRINT(dt_ms);
                MAIN_TIMING_LOG_PRINTLN(" ms");
#endif

#if DEBUG_MAIN_SERIAL
                // Print the latest estimated state for debugging
                Helpers::print_estimated_state(latest_estimated_state);
                // Condensed print for debugging
                // Helpers::print_condensed_estimated_state(latest_estimated_state);
#endif
            }

            PERFORMANCE_BEGIN(0, PerformanceProfiler::Section::CORE0_SENSOR_READ);
            sensor_status = hallController.read(rawSensorData);
            PERFORMANCE_END(0, PerformanceProfiler::Section::CORE0_SENSOR_READ);
#if CADM_PROTOCOL_ENABLE
            cadm_note_sensor_status(sensor_status);
#endif
#if DEBUG_MAIN_SERIAL
            Helpers::print_raw_sensor_data(rawSensorData);
#endif
#if DEBUG_STREAM_ENABLE
            if (debug_stream_active(now)
                && (g_debug_stream_last_sample_ms == 0
                    || (now - g_debug_stream_last_sample_ms) >= DEBUG_STREAM_INTERVAL_MS)) {
                g_debug_stream_last_sample_ms = now;
                debug_stream_emit_sample(sensor_status, rawSensorData, latest_estimated_state);
            }
#endif

            if (sensor_status == HALL_STATUS_OK) {
                PERFORMANCE_BEGIN(0, PerformanceProfiler::Section::CORE0_HANDOVER);
                CoreMailbox::publishRaw(rawSensorData, micros());
                PERFORMANCE_END(0, PerformanceProfiler::Section::CORE0_HANDOVER);
            }

            if (now - stateMachine.get_last_filtered_data_received_time_ms() > RUNNING_STATE_READ_ERROR_TIMEOUT_MS) {
                stateMachine.enter_SENSOR_ERROR();
                break;
            }

            const bool wake_grace_active = sleepController.wakeGraceActive(now);
            if (!wake_grace_active && now - hidController.get_last_report_time_ms() > RUNNING_STATE_INACTIVITY_TIMEOUT_MS) {
                // Transition to SLEEP on inactivity.
                // We can infer inactivity by checking time last HID report was sent
                // as we only send HID on changes in axes or buttons.
                stateMachine.enter_SLEEP();
            }
            else {
                if (stateMachine.get_calibration_load_state() != Calibration::LoadState::NO_FILE_USING_DEFAULTS) {
                    stateMachine.enter_RUNNING(); // does nothing if already in RUNNING state
                }
                else {
                    stateMachine.enter_RUNNING_WITHOUT_CALIBRATION(); // does nothing if already in RUNNING_WITHOUT_CALIBRATION state
                }
            }
            break;
        }

        case StateMachine::State::SLEEP: {
            CoreMailbox::setCore1Sleeping(true);
            const bool host_activity_recent = sleepController.wakeGraceActive(now) || now - hidController.get_last_report_time_ms() <= RUNNING_STATE_INACTIVITY_TIMEOUT_MS;
            const SleepController::Result sleep_result = sleepController.update(now, host_activity_recent, hallController, ledController);

            if (sleep_result == SleepController::Result::SENSOR_TIMEOUT) {
                stateMachine.enter_SENSOR_ERROR();
                break;
            }

            if (sleep_result == SleepController::Result::WAKE_REQUESTED) {
                CoreMailbox::setCore1Sleeping(false);
                for (int i = 0; i < 12; i++) {
                    latest_estimated_state[i] = 0.0;
                }
                hidController.sendReport(latest_estimated_state, 0, true);

                if (stateMachine.get_calibration_load_state() != Calibration::LoadState::NO_FILE_USING_DEFAULTS) {
                    stateMachine.enter_RUNNING(); // does nothing if already in RUNNING state
                }
                else {
                    stateMachine.enter_RUNNING_WITHOUT_CALIBRATION(); // does nothing if already in RUNNING_WITHOUT_CALIBRATION state
                }
            }
            break;
        }

        default: {
            // Serial.println("Unknown state. Should not happen.");
            break;
        }
    }

    // Safe to access latest_estimated_state here for any other processing or output
    // For example, you could use it to update a display, send over serial, etc

    // Updates
    buttonController.update(); // Do first, so we can react to button presses immediately

    // Handle combo button states first
    ButtonController::ComboState combo_state = buttonController.getComboState();
    if (combo_state == ButtonController::ComboState::LONG_PRESSED) {
        ledController.trigger_action(LEDController::Action::BTN_COMBO);
        stateMachine.enter_CALIBRATE_COLLECT();
    }
#if CADM_PROTOCOL_ENABLE
    // Deferred from an accepted `CAL START`: re-check the current state so a
    // simultaneous mode change (sleep, sensor error, calibration) wins.
    if (g_cadm_handler.take_cal_start_request()) {
        const StateMachine::State cadm_start_state = stateMachine.get_state();
        if (cadm_start_state == StateMachine::State::RUNNING
            || cadm_start_state == StateMachine::State::RUNNING_WITHOUT_CALIBRATION) {
            ledController.trigger_action(LEDController::Action::BTN_COMBO);
            stateMachine.enter_CALIBRATE_COLLECT();
        }
    }
#endif

    static uint16_t buttons = 0; // Initialize buttons to 0 (no buttons pressed)

    ButtonController::ButtonState left_button_state = buttonController.getLeftButtonState();
    ButtonController::ButtonState right_button_state = buttonController.getRightButtonState();

    if (left_button_state == ButtonController::ButtonState::PRESSED) {
        MAIN_LOG_PRINTLN("Left button pressed");
#if DEBUG_STREAM_ENABLE
        debug_stream_log_text("Left button pressed");
#endif
        ledController.trigger_action(LEDController::Action::BTN_LEFT);
        buttons |= 0x0001; // Set bit 0 for left button press
        send_hid_report = true;
    }
    else if (left_button_state == ButtonController::ButtonState::RELEASED) {
        MAIN_LOG_PRINTLN("Left button released");
#if DEBUG_STREAM_ENABLE
        debug_stream_log_text("Left button released");
#endif
        buttons &= ~0x0001; // Clear bit 0 for left button release
        send_hid_report = true;
    }
    if (right_button_state == ButtonController::ButtonState::PRESSED) {
        MAIN_LOG_PRINTLN("Right button pressed");
#if DEBUG_STREAM_ENABLE
        debug_stream_log_text("Right button pressed");
#endif
        ledController.trigger_action(LEDController::Action::BTN_RIGHT);
        buttons |= 0x0002; // Set bit 1 for right button press
        send_hid_report = true;
    }
    else if (right_button_state == ButtonController::ButtonState::RELEASED) {
        MAIN_LOG_PRINTLN("Right button released");
#if DEBUG_STREAM_ENABLE
        debug_stream_log_text("Right button released");
#endif
        buttons &= ~0x0002; // Clear bit 1 for right button release
        send_hid_report = true;
    }

    if (send_hid_report) {
        // New data from Core 1 or a button has changed
        hidController.sendReport(latest_estimated_state, buttons, false);
    } else {
        // Data has not changed; just run the HID task
        hidController.task();
    }

    // LED controller update
    ledController.update(latest_estimated_state[0], latest_estimated_state[1], latest_estimated_state[2], latest_estimated_state[3], latest_estimated_state[4], latest_estimated_state[5]);

#if DEBUG_STREAM_ENABLE
    const uint32_t led_live_now = millis();
    if (debug_stream_active(led_live_now) && g_led_watch_enabled) {
        if (g_led_live_last_ms == 0 || (led_live_now - g_led_live_last_ms) >= LED_LIVE_INTERVAL_MS) {
            g_led_live_last_ms = (led_live_now == 0) ? 1u : led_live_now;
            led_emit_live_sample();
        }
    }
    led_snapshot_pump();
    debug_stream_drain();
#endif

#if defined(ENABLE_PERFORMANCE_PROFILING) && (PERFORMANCE_PROFILING_LEVEL >= 2)
    PerformanceProfiler::print_if_due(0, now, PERFORMANCE_PRINT_INTERVAL_MS);
#endif

    // Delay next iteration if sleeping
    if (PowerManager::sleepActive()) {
        delay(SLEEP_SAMPLE_INTERVAL_MS);
    }
}

void setup1()
{
    const float initial_state[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}; // Initial pose: x, y, z, rx, ry, rz
    ekf.init(initial_state, EKF_PROCESS_NOISE_STD, EKF_SENSOR_NOISE_STD);
}

void loop1()
{
    if (CoreMailbox::core1Sleeping()) {
        delay(SLEEP_SAMPLE_INTERVAL_MS);
        return;
    }

    static uint32_t last_time_us = 0;
    static uint32_t last_raw_seq = 0;
    static bool is_first_run = true;
    CoreMailbox::RawSensorData local_sample = {};

    if (!CoreMailbox::consumeRaw(last_raw_seq, local_sample)) {
        return;
    }

    // On first run, we don't have a previous timestamp to calculate dt,
    // but we still can add data to the EKF and establish a baseline.
    if (is_first_run) {
        // Store timestamp of first data
        last_time_us = local_sample.timestamp_us;
        is_first_run = false;

        // Update EKF with the first set of raw sensor data to establish a baseline
        float local_raw[9];
        for (int i = 0; i < 9; ++i) {
            local_raw[i] = local_sample.values[i];
        }
        ekf.update(local_raw, dipoleModel);

        float estimated_state_first[12];
        float deadzone_normalized_state_first[12];
        ekf.get_state(estimated_state_first);
        Normalization::apply_normalization_deadzone_isolation(estimated_state_first, deadzone_normalized_state_first);
        CoreMailbox::publishFiltered(deadzone_normalized_state_first, 0.0f);
        return;
    }

    // Calculate dt based on the timestamp of the latest raw sensor data
    float dt = (local_sample.timestamp_us - last_time_us) * 1e-6f; // Convert microseconds to seconds
    last_time_us = local_sample.timestamp_us;

    // Guard against massive timing spikes or clock hiccups
    if (dt <= 0.0f || dt > 0.1f) {
        dt = 0.001f; // Fallback to a default 1ms step if timing fails
    }

    // Local copy to isolate processing memory
    PERFORMANCE_BEGIN(1, PerformanceProfiler::Section::CORE1_TOTAL);

    float local_raw[9];
    for (int i = 0; i < 9; ++i) {
        local_raw[i] = local_sample.values[i];
    }

    // Step the Kalman Filter math engine forward
    PERFORMANCE_BEGIN(1, PerformanceProfiler::Section::CORE1_PREDICT);
    ekf.predict(dt);
    PERFORMANCE_END(1, PerformanceProfiler::Section::CORE1_PREDICT);

    PERFORMANCE_BEGIN(1, PerformanceProfiler::Section::CORE1_UPDATE);
    ekf.update(local_raw, dipoleModel);
    PERFORMANCE_END(1, PerformanceProfiler::Section::CORE1_UPDATE);

    // Extract the filtered pose from the EKF state vector
    float estimated_state[12];
    ekf.get_state(estimated_state);

    // Apply normalization, deadzone, and curved isolation
    // This
    // - normalizes trans and rot to [-1, 1] and applies same factor to velocities
    // - applies deadzone to trans vector magnitude and rot vector magnitude
    // - applies curved isolation over all 6 DoF combined (power law + renormalization) and applies same factor to velocities
    float deadzone_normalized_state[12];
    PERFORMANCE_BEGIN(1, PerformanceProfiler::Section::CORE1_NORMALIZATION);
    Normalization::apply_normalization_deadzone_isolation(estimated_state, deadzone_normalized_state);
    PERFORMANCE_END(1, PerformanceProfiler::Section::CORE1_NORMALIZATION);

    CoreMailbox::publishFiltered(deadzone_normalized_state, dt);

    PERFORMANCE_END(1, PerformanceProfiler::Section::CORE1_TOTAL);

#if defined(ENABLE_PERFORMANCE_PROFILING) && (PERFORMANCE_PROFILING_LEVEL >= 2)
    PerformanceProfiler::print_if_due(1, millis(), PERFORMANCE_PRINT_INTERVAL_MS);
#endif
}
