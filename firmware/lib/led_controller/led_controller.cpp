#include "config.h"

#include "led_controller.h"

#include <LittleFS.h>
#include <math.h>
#include <string.h>

namespace {
    constexpr const char* kLedConfigPath = "/led_config.bin";
    constexpr uint32_t kLedConfigMagic = 0x434D4C44u; // "CMLD"
    constexpr uint16_t kLedConfigVersion = 1;

    // D1 is at 11 o'clock and the LED indices advance counter-clockwise.
    // These unit vectors point from the center of the ring toward D1-D8.
    constexpr float LED_DIRECTION_X[8] = {
      -0.38268343f,
      -0.92387953f,
      -0.92387953f,
      -0.38268343f,
      0.38268343f,
      0.92387953f,
      0.92387953f,
      0.38268343f,
    };
    constexpr float LED_DIRECTION_Y[8] = {
      0.92387953f,
      0.38268343f,
      -0.38268343f,
      -0.92387953f,
      -0.92387953f,
      -0.38268343f,
      0.38268343f,
      0.92387953f,
    };

    struct StoredLedConfig {
        uint32_t magic;
        uint16_t version;
        uint16_t payload_size;
        uint32_t crc32;
        LEDController::Config data;
    };

    uint32_t compute_crc32(const uint8_t* data, size_t len)
    {
        uint32_t crc = 0xFFFFFFFFu;
        for (size_t i = 0; i < len; ++i) {
            crc ^= data[i];
            for (uint8_t bit = 0; bit < 8; ++bit) {
                if (crc & 1u) {
                    crc = (crc >> 1) ^ 0xEDB88320u;
                }
                else {
                    crc >>= 1;
                }
            }
        }
        return ~crc;
    }

    float clamp_unit(float value)
    {
        if (value < 0.0f) {
            return 0.0f;
        }
        if (value > 1.0f) {
            return 1.0f;
        }
        return value;
    }

    float clamp_signed_unit(float value)
    {
        if (value < -1.0f) {
            return -1.0f;
        }
        if (value > 1.0f) {
            return 1.0f;
        }
        return value;
    }

    uint16_t clamp_u16(uint16_t value, uint16_t min_v, uint16_t max_v)
    {
        if (value < min_v) {
            return min_v;
        }
        if (value > max_v) {
            return max_v;
        }
        return value;
    }

    uint8_t lerp_channel(uint8_t from, uint8_t to, float amount)
    {
        return static_cast<uint8_t>(from + (to - from) * amount + 0.5f);
    }

    uint8_t apply_brightness(uint8_t channel, uint8_t brightness)
    {
        // Match Adafruit_NeoPixel::setBrightness(), including its 255 = full
        // brightness behavior, while allowing a different value per LED.
        // The strip global brightness is always kept at 255 and this scaling
        // is applied to the color channels before writing them to the strip,
        // so getPixelColor() returns the exact bytes sent on the wire.
        return static_cast<uint16_t>(channel) * (brightness + 1u) >> 8;
    }

    uint32_t pulse_duration_grid(uint32_t requested_ms)
    {
        return requested_ms < 40 ? 40 : (requested_ms / 20u) * 20u;
    }

    uint32_t pulse_steps(uint32_t duration_ms)
    {
        return duration_ms / 20u < 2 ? 2 : duration_ms / 20u;
    }

    LEDController::ActionAnim make_action(
        bool enabled,
        LEDController::Mode mode,
        LEDController::SubMode submode,
        bool clockwise,
        uint32_t color,
        uint16_t step1_ms,
        uint16_t step2_ms,
        uint8_t repeats,
        uint8_t brightness = 0)
    {
        LEDController::ActionAnim a{};
        a.enabled = enabled;
        a.mode = mode;
        a.submode = submode;
        a.clockwise = clockwise;
        a.color = color & 0xFFFFFFu;
        a.step1_ms = step1_ms;
        a.step2_ms = step2_ms;
        a.repeats = repeats;
        a.brightness = brightness;
        return a;
    }
}

/*
    GENERAL FUNCTIONS
*/

LEDController::LEDController(uint8_t pin_ls, uint8_t pin_data, uint8_t num_leds)
: m_pinLS(pin_ls)
, m_pinData(pin_data)
, m_numLEDs(num_leds)
, m_leds(num_leds, pin_data, NEO_GRB + NEO_KHZ800)
{
}

bool LEDController::is_valid_mode(uint8_t value)
{
    return value <= static_cast<uint8_t>(Mode::OFF);
}

bool LEDController::is_valid_submode(uint8_t value)
{
    return value <= static_cast<uint8_t>(SubMode::SPINNER_FULL);
}

bool LEDController::is_valid_action(uint8_t value)
{
    return value < ACTION_COUNT;
}

void LEDController::sanitize_action(ActionAnim& anim)
{
    if (!is_valid_mode(static_cast<uint8_t>(anim.mode))) {
        anim.mode = Mode::SOLID;
    }
    if (!is_valid_submode(static_cast<uint8_t>(anim.submode))) {
        anim.submode = SubMode::NONE;
    }
    anim.color &= 0xFFFFFFu;
    anim.step1_ms = clamp_u16(anim.step1_ms, 10, 5000);
    anim.step2_ms = clamp_u16(anim.step2_ms, 10, 5000);
    if (anim.repeats == 0) {
        anim.repeats = 1;
    }
    if (anim.repeats > 20) {
        anim.repeats = 20;
    }
}

void LEDController::sanitize_config(Config& config)
{
    if (!is_valid_mode(static_cast<uint8_t>(config.mode))) {
        config.mode = Mode::SOLID;
    }
    if (!is_valid_submode(static_cast<uint8_t>(config.submode))) {
        config.submode = SubMode::NONE;
    }
    config.color &= 0xFFFFFFu;
    config.color2 &= 0xFFFFFFu;
    config.input_glow_color &= 0xFFFFFFu;
    config.step1_ms = clamp_u16(config.step1_ms, 10, 5000);
    config.step2_ms = clamp_u16(config.step2_ms, 10, 5000);
    if (config.input_glow_min_brightness > config.input_glow_max_brightness) {
        config.input_glow_min_brightness = config.input_glow_max_brightness;
    }
    config.input_glow_sensitivity_pct = clamp_u16(config.input_glow_sensitivity_pct, 10, 300);
    config.fade_on_ms = clamp_u16(config.fade_on_ms, 0, 10000);
    config.fade_off_ms = clamp_u16(config.fade_off_ms, 0, 10000);

    for (uint8_t i = 0; i < NUM_LEDS; ++i) {
        config.pixels[i].color &= 0xFFFFFFu;
    }
    for (uint8_t i = 0; i < ACTION_COUNT; ++i) {
        sanitize_action(config.actions[i]);
    }
}

LEDController::Config LEDController::default_config()
{
    Config cfg{};
    cfg.enabled = true;
    cfg.mode = Mode::SOLID;
    cfg.submode = SubMode::NONE;
    cfg.clockwise = true;
    cfg.color = LED_RUNNING_COLOR;
    cfg.color2 = LED_INPUT_GLOW_COLOR;
    cfg.brightness = LED_BRIGHTNESS;
    cfg.step1_ms = 200;
    cfg.step2_ms = 200;
    cfg.input_glow_enabled = LED_USE_INPUT_GLOW_EFFECT;
    cfg.input_glow_color = LED_INPUT_GLOW_COLOR;
    cfg.input_glow_min_brightness = LED_INPUT_GLOW_MIN_BRIGHTNESS;
    cfg.input_glow_max_brightness = LED_INPUT_GLOW_MAX_BRIGHTNESS;
    cfg.input_glow_sensitivity_pct = 100;
    cfg.input_glow_z_enabled = true;
    cfg.input_glow_rz_enabled = true;
    cfg.fade_on_ms = LED_FADE_ON_DURATION_MS;
    cfg.fade_off_ms = LED_FADE_OFF_DURATION_MS;
    cfg.custom_leds_enabled = false;

    for (uint8_t i = 0; i < NUM_LEDS; ++i) {
        cfg.pixels[i].enabled = true;
        cfg.pixels[i].color = LED_RUNNING_COLOR;
        cfg.pixels[i].brightness = 255;
    }

    // Default per-action animations match the original firmware visuals
    cfg.actions[static_cast<uint8_t>(Action::BOOT)] =
        make_action(true, Mode::SOLID, SubMode::NONE, true, LED_BOOT_COLOR, 200, 200, 1);
    cfg.actions[static_cast<uint8_t>(Action::SENSOR_ERROR)] =
        make_action(true, Mode::SPINNER, SubMode::SPINNER_FULL, true, LED_ERROR_COLOR, 100, 100, 1);
    cfg.actions[static_cast<uint8_t>(Action::CALIBRATION)] =
        make_action(true, Mode::SPINNER, SubMode::SPINNER_FULL, true, LED_CALIBRATION_COLOR, 100, 100, 1);
    cfg.actions[static_cast<uint8_t>(Action::RUNNING_UNCAL)] =
        make_action(true, Mode::SOLID, SubMode::NONE, true, LED_RUNNING_WITHOUT_CALIBRATION_COLOR, 200, 200, 1);
    cfg.actions[static_cast<uint8_t>(Action::SENSOR_OK)] =
        make_action(true, Mode::BLINKING, SubMode::NONE, true, LED_SUCCESS_COLOR, 200, 200, 1);
    cfg.actions[static_cast<uint8_t>(Action::CAL_LOADED)] =
        make_action(true, Mode::BLINKING, SubMode::NONE, true, LED_CALIBRATION_SUCCESS_COLOR, 200, 200, 1);
    cfg.actions[static_cast<uint8_t>(Action::CAL_LOAD_FAIL)] =
        make_action(true, Mode::BLINKING, SubMode::NONE, true, LED_CALIBRATION_FAILURE_COLOR, 200, 200, 2);
    cfg.actions[static_cast<uint8_t>(Action::CAL_SAVE_OK)] =
        make_action(true, Mode::BLINKING, SubMode::NONE, true, LED_SUCCESS_COLOR, 200, 200, 2);
    cfg.actions[static_cast<uint8_t>(Action::CAL_FAIL)] =
        make_action(true, Mode::BLINKING, SubMode::NONE, true, LED_CALIBRATION_FAILURE_COLOR, 200, 200, 3);
    cfg.actions[static_cast<uint8_t>(Action::BTN_LEFT)] =
        make_action(false, Mode::PULSE, SubMode::NONE, true, 0x00FFFF, 240, 20, 1);
    cfg.actions[static_cast<uint8_t>(Action::BTN_RIGHT)] =
        make_action(false, Mode::PULSE, SubMode::NONE, false, 0xFF8800, 240, 20, 1);
    cfg.actions[static_cast<uint8_t>(Action::BTN_COMBO)] =
        make_action(true, Mode::SPINNER, SubMode::SPINNER_TAIL, true, LED_CALIBRATION_COLOR, 60, 60, 1);
    cfg.actions[static_cast<uint8_t>(Action::WAKE)] =
        make_action(true, Mode::SOLID, SubMode::NONE, true, LED_RUNNING_COLOR, LED_FADE_ON_DURATION_MS, 200, 1);
    cfg.actions[static_cast<uint8_t>(Action::SLEEP)] =
        make_action(true, Mode::OFF, SubMode::NONE, true, 0x000000, LED_FADE_OFF_DURATION_MS, 200, 1);

    return cfg;
}

const LEDController::Config& LEDController::get_config() const
{
    return m_config;
}

void LEDController::set_brightness(uint8_t brightness)
{
    m_config.brightness = brightness;
    refresh_live_output();
}

uint8_t LEDController::get_brightness() const
{
    return m_config.brightness;
}

uint8_t LEDController::effective_brightness(uint8_t override_brightness) const
{
    return override_brightness == 0 ? m_config.brightness : override_brightness;
}

void LEDController::apply_config(const Config& config, bool apply_now)
{
    m_config = config;
    sanitize_config(m_config);
    m_custom_dirty = true;

    if (apply_now) {
        refresh_live_output();
    }
}

void LEDController::refresh_live_output()
{
    m_custom_dirty = true;
    if (m_fade_active) {
        // The fade owns the strip until it finishes; wake fades re-apply the
        // running mode when complete, sleep fades leave the mouse dark.
        return;
    }
    if (m_animation_running) {
        if (m_output_context == OutputContext::Running) {
            // Update the saved base state without interrupting the running
            // temporary animation.
            apply_running_mode(true);
        }
        // Re-render the current frame with the latest global brightness,
        // color2 / custom pixel edits while keeping the animation phase.
        render_current_frame();
        return;
    }
    if (m_output_context == OutputContext::Running) {
        apply_running_mode(true);
    }
    else if (m_output_context == OutputContext::Action) {
        apply_action_anim(
            m_config.actions[static_cast<uint8_t>(m_output_action)],
            false,
            true);
    }
}

void LEDController::set_pixel(uint8_t index, bool enabled, uint32_t color, uint8_t brightness, bool apply_now)
{
    if (index >= NUM_LEDS) {
        return;
    }
    m_config.pixels[index].enabled = enabled;
    m_config.pixels[index].color = color & 0xFFFFFFu;
    m_config.pixels[index].brightness = brightness;
    m_custom_dirty = true;

    if (apply_now) {
        refresh_live_output();
    }
}

void LEDController::set_all_pixels(bool enabled, uint32_t color, uint8_t brightness, bool apply_now)
{
    const uint32_t clean_color = color & 0xFFFFFFu;
    for (uint8_t i = 0; i < NUM_LEDS; ++i) {
        m_config.pixels[i].enabled = enabled;
        m_config.pixels[i].color = clean_color;
        m_config.pixels[i].brightness = brightness;
    }
    m_custom_dirty = true;

    if (apply_now) {
        refresh_live_output();
    }
}

void LEDController::set_action(uint8_t action_id, const ActionAnim& anim)
{
    if (!is_valid_action(action_id)) {
        return;
    }
    ActionAnim clean = anim;
    sanitize_action(clean);
    m_config.actions[action_id] = clean;

    if (m_output_context == OutputContext::Action
        && static_cast<uint8_t>(m_output_action) == action_id
        && !m_animation_running
        && !m_fade_active) {
        apply_action_anim(clean, false, true);
    }
}

bool LEDController::has_saved_config() const
{
    return LittleFS.exists(kLedConfigPath);
}

bool LEDController::save_config_to_fs() const
{
    StoredLedConfig stored{};
    stored.magic = kLedConfigMagic;
    stored.version = kLedConfigVersion;
    stored.payload_size = sizeof(Config);
    stored.data = m_config;
    stored.crc32 = compute_crc32(reinterpret_cast<const uint8_t*>(&stored.data), sizeof(Config));

    File file = LittleFS.open(kLedConfigPath, "w");
    if (!file) {
        return false;
    }
    const size_t written = file.write(reinterpret_cast<const uint8_t*>(&stored), sizeof(stored));
    file.flush();
    file.close();
    return written == sizeof(stored);
}

bool LEDController::load_config_from_fs(bool apply_now)
{
    if (!LittleFS.exists(kLedConfigPath)) {
        return false;
    }
    File file = LittleFS.open(kLedConfigPath, "r");
    if (!file) {
        return false;
    }
    StoredLedConfig stored{};
    const size_t read_bytes = file.read(reinterpret_cast<uint8_t*>(&stored), sizeof(stored));
    file.close();

    if (read_bytes != sizeof(stored)) {
        return false;
    }
    if (stored.magic != kLedConfigMagic || stored.version != kLedConfigVersion || stored.payload_size != sizeof(Config)) {
        return false;
    }
    const uint32_t expected_crc = compute_crc32(reinterpret_cast<const uint8_t*>(&stored.data), sizeof(Config));
    if (stored.crc32 != expected_crc) {
        return false;
    }
    apply_config(stored.data, apply_now);
    return true;
}

bool LEDController::delete_config_from_fs() const
{
    if (!LittleFS.exists(kLedConfigPath)) {
        return true;
    }
    return LittleFS.remove(kLedConfigPath);
}

/*
    RUNNING MODE & ACTIONS
*/

void LEDController::apply_running_mode(bool preserve_phase)
{
    m_output_context = OutputContext::Running;
    m_running_active = true;
    m_custom_dirty = true;

    const Mode desired_mode = m_config.custom_leds_enabled ? Mode::CUSTOM_LEDS : m_config.mode;
    const bool output_enabled = m_config.enabled && desired_mode != Mode::OFF;

    if (m_animation_running) {
        // A temporary animation is playing. Update the saved base state so it
        // is restored with the latest settings when the animation finishes.
        if (!output_enabled) {
            m_previous_state.is_running_base = true;
            return;
        }
        switch (desired_mode) {
            case Mode::SOLID:
                set_solid(m_config.color, 0, true);
                break;
            case Mode::BLINKING:
                set_blinking(m_config.color, m_config.step1_ms, m_config.step2_ms, 0, true);
                break;
            case Mode::PULSE:
                set_pulse(m_config.color, m_config.step1_ms, 0, true);
                break;
            case Mode::SPINNER:
                set_spinner(
                    m_config.color,
                    m_config.step1_ms,
                    m_config.clockwise,
                    m_config.submode == SubMode::NONE ? SubMode::SPINNER_SINGLE : m_config.submode,
                    0,
                    true);
                break;
            case Mode::RAINBOW:
                set_rainbow(m_config.step1_ms, m_config.clockwise, 0, true);
                break;
            case Mode::WAVE:
                set_wave(m_config.color, m_config.color2, m_config.step1_ms, m_config.clockwise, 0, true);
                break;
            case Mode::CUSTOM_LEDS:
                set_custom_leds(true);
                break;
            case Mode::OFF:
                break;
        }
        return;
    }

    if (!output_enabled) {
        off();
        return;
    }

    if (!is_on()) {
        on();
        preserve_phase = false;
    }

    const SubMode desired_submode = m_config.submode == SubMode::NONE
        ? (desired_mode == Mode::SPINNER ? SubMode::SPINNER_SINGLE : SubMode::NONE)
        : m_config.submode;

    if (preserve_phase && m_current_state.mode == desired_mode) {
        PermanentState& state = m_current_state;
        if (desired_mode != Mode::SPINNER || state.submode == desired_submode) {
            switch (desired_mode) {
                case Mode::SOLID:
                    state.color = m_config.color;
                    state.color2 = m_config.color2;
                    state.brightness = 0;
                    state.is_running_base = true;
                    render_solid_frame();
                    return;
                case Mode::BLINKING:
                    state.color = m_config.color;
                    state.color2 = m_config.color2;
                    state.step1_ms = m_config.step1_ms == 0 ? 10 : m_config.step1_ms;
                    state.step2_ms = m_config.step2_ms == 0 ? 10 : m_config.step2_ms;
                    state.brightness = 0;
                    state.is_running_base = true;
                    render_blinking_frame();
                    return;
                case Mode::PULSE: {
                    const uint32_t dur = pulse_duration_grid(m_config.step1_ms);
                    const uint32_t steps = pulse_steps(dur);
                    state.color = m_config.color;
                    state.color2 = m_config.color2;
                    state.step1_ms = dur;
                    state.step2_ms = 20;
                    state.brightness = 0;
                    state.is_running_base = true;
                    state.mode_state = static_cast<uint16_t>(state.mode_state % steps);
                    render_pulse_frame();
                    return;
                }
                case Mode::SPINNER:
                    state.color = m_config.color;
                    state.color2 = m_config.color2;
                    state.step1_ms = m_config.step1_ms == 0 ? 10 : m_config.step1_ms;
                    state.mode_clockwise = m_config.clockwise;
                    state.submode = desired_submode;
                    state.brightness = 0;
                    state.is_running_base = true;
                    render_spinner_frame();
                    return;
                case Mode::RAINBOW:
                    state.color = m_config.color;
                    state.color2 = m_config.color2;
                    state.step1_ms = m_config.step1_ms == 0 ? 10 : m_config.step1_ms;
                    state.mode_clockwise = m_config.clockwise;
                    state.brightness = 0;
                    state.is_running_base = true;
                    state.mode_state = static_cast<uint16_t>(state.mode_state % 1536u);
                    render_rainbow_frame();
                    return;
                case Mode::WAVE:
                    state.color = m_config.color;
                    state.color2 = m_config.color2;
                    state.step1_ms = m_config.step1_ms == 0 ? 10 : m_config.step1_ms;
                    state.mode_clockwise = m_config.clockwise;
                    state.brightness = 0;
                    state.is_running_base = true;
                    state.mode_state = static_cast<uint16_t>(state.mode_state % 32u);
                    render_wave_frame();
                    return;
                case Mode::CUSTOM_LEDS:
                    state.brightness = 0;
                    state.is_running_base = true;
                    render_custom_pixels(m_config.brightness);
                    return;
                case Mode::OFF:
                    break;
            }
        }
    }

    switch (desired_mode) {
        case Mode::SOLID:
            set_solid(m_config.color, 0, true);
            break;
        case Mode::BLINKING:
            set_blinking(m_config.color, m_config.step1_ms, m_config.step2_ms, 0, true);
            break;
        case Mode::PULSE:
            set_pulse(m_config.color, m_config.step1_ms, 0, true);
            break;
        case Mode::SPINNER:
            set_spinner(
                m_config.color,
                m_config.step1_ms,
                m_config.clockwise,
                desired_submode,
                0,
                true);
            break;
        case Mode::RAINBOW:
            set_rainbow(m_config.step1_ms, m_config.clockwise, 0, true);
            break;
        case Mode::WAVE:
            set_wave(m_config.color, m_config.color2, m_config.step1_ms, m_config.clockwise, 0, true);
            break;
        case Mode::CUSTOM_LEDS:
            set_custom_leds(true);
            break;
        case Mode::OFF:
            off();
            break;
    }
}

LEDController::AnimationState LEDController::action_to_animation(const ActionAnim& anim) const
{
    AnimationState st{};
    st.mode = anim.mode;
    st.color = anim.color;
    st.color2 = m_config.color2;
    st.step1_ms = anim.step1_ms < 10 ? 10 : anim.step1_ms;
    st.step2_ms = anim.step2_ms < 10 ? 10 : anim.step2_ms;
    st.mode_clockwise = anim.clockwise;
    st.submode = anim.submode;
    st.brightness = anim.brightness;

    const uint32_t repeats = anim.repeats == 0 ? 1 : anim.repeats;

    switch (anim.mode) {
        case Mode::SOLID:
            st.mode_state = 0;
            st.submode = SubMode::NONE;
            st.n_steps = 2;
            break;
        case Mode::BLINKING:
            st.mode_state = 1;
            st.submode = SubMode::NONE;
            st.n_steps = repeats * 2u;
            break;
        case Mode::PULSE: {
            const uint32_t dur = pulse_duration_grid(anim.step1_ms);
            st.step1_ms = dur;
            st.step2_ms = 20;
            st.mode_state = 0;
            st.submode = SubMode::NONE;
            st.n_steps = repeats * pulse_steps(dur);
            break;
        }
        case Mode::SPINNER:
            st.mode_state = first_spinner_LED(anim.clockwise);
            st.submode = anim.submode == SubMode::NONE ? SubMode::SPINNER_FULL : anim.submode;
            st.n_steps = repeats * m_numLEDs;
            break;
        case Mode::RAINBOW:
            st.mode_state = 0;
            st.submode = SubMode::NONE;
            st.n_steps = repeats * 32u;
            break;
        case Mode::WAVE:
            st.mode_state = 0;
            st.submode = SubMode::NONE;
            st.n_steps = repeats * 32u;
            break;
        case Mode::CUSTOM_LEDS:
            st.mode_state = 0;
            st.submode = SubMode::NONE;
            st.n_steps = 2;
            break;
        case Mode::OFF:
            st.mode_state = 0;
            st.submode = SubMode::NONE;
            st.n_steps = 2;
            break;
    }
    if (st.n_steps == 0) {
        st.n_steps = 1;
    }
    return st;
}

void LEDController::apply_action_anim(const ActionAnim& anim, bool is_running_base, bool preserve_phase)
{
    m_running_active = false;

    if (!anim.enabled || anim.mode == Mode::OFF) {
        off();
        return;
    }

    if (!is_on()) {
        on();
        preserve_phase = false;
    }

    const SubMode spinner_submode =
        anim.submode == SubMode::NONE ? SubMode::SPINNER_FULL : anim.submode;

    if (preserve_phase && m_current_state.mode == anim.mode
        && (anim.mode != Mode::SPINNER || m_current_state.submode == spinner_submode)) {
        PermanentState& state = m_current_state;
        state.color = anim.color;
        state.color2 = m_config.color2;
        state.brightness = anim.brightness;
        state.mode_clockwise = anim.clockwise;
        state.is_running_base = is_running_base;
        switch (anim.mode) {
            case Mode::SOLID:
                render_solid_frame();
                return;
            case Mode::BLINKING:
                state.step1_ms = anim.step1_ms == 0 ? 10 : anim.step1_ms;
                state.step2_ms = anim.step2_ms == 0 ? 10 : anim.step2_ms;
                state.mode_state = state.mode_state ? 1 : 0;
                render_blinking_frame();
                return;
            case Mode::PULSE: {
                const uint32_t dur = pulse_duration_grid(anim.step1_ms);
                const uint32_t steps = pulse_steps(dur);
                state.step1_ms = dur;
                state.step2_ms = 20;
                state.mode_state = static_cast<uint16_t>(state.mode_state % steps);
                render_pulse_frame();
                return;
            }
            case Mode::SPINNER:
                state.step1_ms = anim.step1_ms == 0 ? 10 : anim.step1_ms;
                state.submode = spinner_submode;
                state.mode_state = static_cast<uint16_t>(state.mode_state % m_numLEDs);
                render_spinner_frame();
                return;
            case Mode::RAINBOW:
                state.step1_ms = anim.step1_ms == 0 ? 10 : anim.step1_ms;
                state.mode_state = static_cast<uint16_t>(state.mode_state % 1536u);
                render_rainbow_frame();
                return;
            case Mode::WAVE:
                state.step1_ms = anim.step1_ms == 0 ? 10 : anim.step1_ms;
                state.mode_state = static_cast<uint16_t>(state.mode_state % 32u);
                render_wave_frame();
                return;
            case Mode::CUSTOM_LEDS:
                render_custom_pixels(effective_brightness(anim.brightness));
                return;
            case Mode::OFF:
                break;
        }
    }

    switch (anim.mode) {
        case Mode::SOLID:
            set_solid(anim.color, anim.brightness, is_running_base);
            break;
        case Mode::BLINKING:
            set_blinking(anim.color, anim.step1_ms, anim.step2_ms, anim.brightness, is_running_base);
            break;
        case Mode::PULSE:
            set_pulse(anim.color, anim.step1_ms, anim.brightness, is_running_base);
            break;
        case Mode::SPINNER:
            set_spinner(
                anim.color,
                anim.step1_ms,
                anim.clockwise,
                spinner_submode,
                anim.brightness,
                is_running_base);
            break;
        case Mode::RAINBOW:
            set_rainbow(anim.step1_ms, anim.clockwise, anim.brightness, is_running_base);
            break;
        case Mode::WAVE:
            set_wave(anim.color, m_config.color2, anim.step1_ms, anim.clockwise, anim.brightness, is_running_base);
            break;
        case Mode::CUSTOM_LEDS:
            set_custom_leds(is_running_base, anim.brightness);
            break;
        case Mode::OFF:
            off();
            break;
    }
}

void LEDController::enter_action_state(Action action)
{
    const uint8_t id = static_cast<uint8_t>(action);
    if (!is_valid_action(id)) {
        return;
    }
    clear_animation_queue();
    if (m_animation_running) {
        restore_previous_state();
        m_animation_running = false;
    }
    cancel_fade();
    m_output_context = OutputContext::Action;
    m_output_action = action;
    m_running_active = false;
    m_custom_dirty = true;
    apply_action_anim(m_config.actions[id], false, false);
}

bool LEDController::trigger_action(Action action)
{
    const uint8_t id = static_cast<uint8_t>(action);
    if (!is_valid_action(id)) {
        return false;
    }
    const ActionAnim& anim = m_config.actions[id];

    if (action == Action::WAKE) {
        if (!anim.enabled) {
            return false;
        }
        const Mode desired_mode = m_config.custom_leds_enabled ? Mode::CUSTOM_LEDS : m_config.mode;
        if (!m_config.enabled || desired_mode == Mode::OFF) {
            return false;
        }
        if (is_on()) {
            // Already awake: never fade from black again.
            apply_running_mode(true);
            return true;
        }
        fade_on(m_config.color, m_config.fade_on_ms);
        return true;
    }
    if (action == Action::SLEEP) {
        if (!anim.enabled || !is_on()) {
            return false;
        }
        fade_off(m_config.fade_off_ms);
        return true;
    }

    if (!anim.enabled || anim.mode == Mode::OFF) {
        return false;
    }
    if (m_fade_active || is_queue_full()) {
        // Do not pile up one-shot animations behind a power fade.
        return false;
    }
    ActionAnim clean = anim;
    sanitize_action(clean);
    return push_animation(action_to_animation(clean));
}

bool LEDController::preview_animation(const ActionAnim& anim)
{
    ActionAnim clean = anim;
    sanitize_action(clean);
    if (!clean.enabled || clean.mode == Mode::OFF) {
        return false;
    }

    // Cancel an in-flight fade. If it was a sleep fade, keep the base dark so
    // the mouse returns to off after the preview.
    if (m_fade_active && m_fade_turn_off_when_complete) {
        m_current_state.on = false;
    }
    cancel_fade();
    clear_animation_queue();
    if (m_animation_running) {
        restore_previous_state();
        m_animation_running = false;
        m_custom_dirty = true;
    }
    return push_animation(action_to_animation(clean));
}

void LEDController::begin()
{
    digitalWrite(m_pinLS, LOW);
    pinMode(m_pinLS, OUTPUT);
    digitalWrite(m_pinData, LOW);
    m_pin_ls_high = false;

    m_config = default_config();

    m_leds.begin();
    // All brightness scaling is done per-pixel before writing the buffer so
    // the buffer always contains the exact bytes driven on the wire.
    m_leds.setBrightness(255);
    m_leds.show();

    m_current_state = PermanentState{};
    m_current_state.on = false;
    m_current_state.mode = Mode::SOLID;
    m_current_state.color = 0x000000;
    m_current_state.color2 = 0x000000;
    m_current_state.step1_ms = 0;
    m_current_state.step2_ms = 0;
    m_current_state.mode_state = 0;
    m_current_state.mode_clockwise = true;
    m_current_state.submode = SubMode::NONE;
    m_current_state.brightness = 0;
    m_current_state.is_running_base = false;
    m_previous_state = m_current_state;
}

void LEDController::power_rail_on()
{
    if (!m_pin_ls_high) {
        digitalWrite(m_pinLS, HIGH);
        m_pin_ls_high = true;
        delay(10); // Wait for the latch/power switch to stabilize
    }
}

void LEDController::power_rail_off()
{
    if (m_pin_ls_high) {
        digitalWrite(m_pinLS, LOW);
        m_pin_ls_high = false;
        delay(10);
    }
}

void LEDController::on()
{
    cancel_fade();
    m_current_state.on = true;
    m_last_update_time_ms = 0;
    m_custom_dirty = true;
    power_rail_on();
}

void LEDController::off()
{
    cancel_fade();
    clear_animation_queue();
    m_animation_running = false;
    m_current_state.on = false;
    m_last_update_time_ms = 0;
    m_custom_dirty = true;
    // Clear the buffer so stale pixels can never flash on the next wake or
    // pollute live output telemetry.
    m_leds.setBrightness(255);
    for (uint8_t i = 0; i < m_leds.numPixels(); ++i) {
        m_leds.setPixelColor(i, 0);
    }
    m_leds.show();
    power_rail_off();
}

void LEDController::fade_on(uint32_t hex_color, uint32_t duration_ms)
{
    (void)hex_color;
    m_output_context = OutputContext::Running;
    m_running_active = true;
    const Mode desired_mode = m_config.custom_leds_enabled ? Mode::CUSTOM_LEDS : m_config.mode;
    if (!m_config.enabled || desired_mode == Mode::OFF) {
        off();
        return;
    }

    // A power transition always takes over from any transient animation so a
    // stale queued effect cannot fire while the ring is dark or mid-fade.
    cancel_fade();
    clear_animation_queue();
    if (m_animation_running) {
        restore_previous_state();
        m_animation_running = false;
        m_custom_dirty = true;
    }

    const ActionAnim& wake_anim = m_config.actions[static_cast<uint8_t>(Action::WAKE)];
    if (!wake_anim.enabled || wake_anim.mode == Mode::OFF) {
        apply_running_mode();
        return;
    }

    if (!is_on()) {
        on();
    }

    uint8_t target_rgb[MAX_FADE_LEDS][3]{};
    build_anim_target_rgb(wake_anim, target_rgb);
    const uint32_t fade_ms = wake_anim.step1_ms != 0 ? wake_anim.step1_ms : duration_ms;
    start_fade_to_targets(target_rgb, fade_ms, false, true);
}

void LEDController::fade_off(uint32_t duration_ms)
{
    m_running_active = false;
    if (!is_on()) {
        return;
    }
    const ActionAnim& sleep_anim = m_config.actions[static_cast<uint8_t>(Action::SLEEP)];
    if (!sleep_anim.enabled) {
        off();
        return;
    }
    cancel_fade();
    clear_animation_queue();
    if (m_animation_running) {
        restore_previous_state();
        m_animation_running = false;
        m_custom_dirty = true;
    }
    const uint32_t fade_ms = sleep_anim.step1_ms != 0 ? sleep_anim.step1_ms : duration_ms;
    start_fade(0x000000, 0, fade_ms, true);
}

bool LEDController::is_fading() const
{
    return m_fade_active;
}

void LEDController::cancel_fade()
{
    m_fade_active = false;
    m_fade_turn_off_when_complete = false;
    m_fade_restore_running_when_complete = false;
}

void LEDController::clear_animation_queue()
{
    m_queue_head = 0;
    m_queue_tail = 0;
    m_queue_size = 0;
}

void LEDController::get_output_rgb(uint8_t out[NUM_LEDS][3]) const
{
    for (uint8_t i = 0; i < NUM_LEDS; ++i) {
        out[i][0] = 0;
        out[i][1] = 0;
        out[i][2] = 0;
    }
    if (!m_current_state.on || !m_pin_ls_high) {
        return;
    }
    for (uint8_t i = 0; i < m_numLEDs && i < NUM_LEDS; ++i) {
        const uint32_t color = m_leds.getPixelColor(i);
        out[i][0] = static_cast<uint8_t>((color >> 16) & 0xFFu);
        out[i][1] = static_cast<uint8_t>((color >> 8) & 0xFFu);
        out[i][2] = static_cast<uint8_t>(color & 0xFFu);
    }
}


void LEDController::build_anim_target_rgb(const ActionAnim& anim, uint8_t target_rgb[MAX_FADE_LEDS][3]) const
{
    for (uint8_t i = 0; i < MAX_FADE_LEDS; ++i) {
        target_rgb[i][0] = 0;
        target_rgb[i][1] = 0;
        target_rgb[i][2] = 0;
    }
    const uint8_t bri = anim.brightness == 0 ? m_config.brightness : anim.brightness;

    auto put_scaled = [&](uint8_t i, uint8_t r, uint8_t g, uint8_t b, uint8_t brightness) {
        if (i >= m_numLEDs || i >= MAX_FADE_LEDS) {
            return;
        }
        target_rgb[i][0] = apply_brightness(r, brightness);
        target_rgb[i][1] = apply_brightness(g, brightness);
        target_rgb[i][2] = apply_brightness(b, brightness);
    };

    switch (anim.mode) {
        case Mode::SOLID:
        case Mode::BLINKING: {
            uint8_t r, g, b;
            hex_to_rgb(anim.color, r, g, b);
            for (uint8_t i = 0; i < m_numLEDs && i < MAX_FADE_LEDS; ++i) {
                put_scaled(i, r, g, b, bri);
            }
            break;
        }
        case Mode::PULSE: {
            uint8_t r, g, b;
            hex_to_rgb(anim.color, r, g, b);
            r = static_cast<uint8_t>(r * 0.1f);
            g = static_cast<uint8_t>(g * 0.1f);
            b = static_cast<uint8_t>(b * 0.1f);
            for (uint8_t i = 0; i < m_numLEDs && i < MAX_FADE_LEDS; ++i) {
                put_scaled(i, r, g, b, bri);
            }
            break;
        }
        case Mode::SPINNER: {
            uint8_t r, g, b;
            hex_to_rgb(anim.color, r, g, b);
            const SubMode sub = anim.submode == SubMode::NONE ? SubMode::SPINNER_FULL : anim.submode;
            const uint8_t head = first_spinner_LED(anim.clockwise);
            if (sub == SubMode::SPINNER_FULL) {
                for (uint8_t i = 0; i < m_numLEDs && i < MAX_FADE_LEDS; ++i) {
                    put_scaled(i, r / 4, g / 4, b / 4, bri);
                }
            }
            else if (sub == SubMode::SPINNER_TAIL) {
                const uint8_t tail1 = next_spinner_LED(head, !anim.clockwise);
                const uint8_t tail2 = next_spinner_LED(tail1, !anim.clockwise);
                const uint8_t tail3 = next_spinner_LED(tail2, !anim.clockwise);
                put_scaled(tail1, r / 2, g / 2, b / 2, bri);
                put_scaled(tail2, r / 5, g / 5, b / 5, bri);
                put_scaled(tail3, r / 12, g / 12, b / 12, bri);
            }
            put_scaled(head, r, g, b, bri);
            break;
        }
        case Mode::RAINBOW: {
            for (uint8_t i = 0; i < m_numLEDs && i < MAX_FADE_LEDS; ++i) {
                uint8_t r, g, b;
                hsv_to_rgb(static_cast<uint16_t>((static_cast<uint32_t>(i) * 1536u) / m_numLEDs), r, g, b);
                put_scaled(i, r, g, b, bri);
            }
            break;
        }
        case Mode::WAVE: {
            uint8_t r1, g1, b1, r2, g2, b2;
            hex_to_rgb(anim.color, r1, g1, b1);
            hex_to_rgb(m_config.color2, r2, g2, b2);
            for (uint8_t i = 0; i < m_numLEDs && i < MAX_FADE_LEDS; ++i) {
                const float angle = static_cast<float>(i) * (6.2831853f / static_cast<float>(m_numLEDs));
                const float t = 0.5f + 0.5f * sinf(angle);
                put_scaled(i, lerp_channel(r1, r2, t), lerp_channel(g1, g2, t), lerp_channel(b1, b2, t), bri);
            }
            break;
        }
        case Mode::CUSTOM_LEDS: {
            const uint8_t global_bri = anim.brightness == 0 ? m_config.brightness : anim.brightness;
            for (uint8_t i = 0; i < m_numLEDs && i < MAX_FADE_LEDS; ++i) {
                if (!m_config.pixels[i].enabled) {
                    continue;
                }
                uint8_t r, g, b;
                hex_to_rgb(m_config.pixels[i].color, r, g, b);
                const uint8_t eff_bri = static_cast<uint8_t>(
                    (static_cast<uint16_t>(m_config.pixels[i].brightness) * (global_bri + 1u)) >> 8);
                put_scaled(i, r, g, b, eff_bri);
            }
            break;
        }
        case Mode::OFF:
            break;
    }
}

void LEDController::start_fade_to_targets(const uint8_t target_rgb[MAX_FADE_LEDS][3], uint32_t duration_ms, bool turn_off_when_complete, bool restore_running_when_complete)
{
    for (uint8_t i = 0; i < m_numLEDs && i < MAX_FADE_LEDS; ++i) {
        const uint32_t color = m_leds.getPixelColor(i);
        m_fade_start_rgb[i][0] = (color >> 16) & 0xFF;
        m_fade_start_rgb[i][1] = (color >> 8) & 0xFF;
        m_fade_start_rgb[i][2] = color & 0xFF;
        m_fade_target_rgb[i][0] = target_rgb[i][0];
        m_fade_target_rgb[i][1] = target_rgb[i][1];
        m_fade_target_rgb[i][2] = target_rgb[i][2];
    }

    m_leds.setBrightness(255);
    m_fade_start_time_ms = millis();
    m_fade_duration_ms = duration_ms;
    m_fade_turn_off_when_complete = turn_off_when_complete;
    m_fade_restore_running_when_complete = restore_running_when_complete;
    m_fade_active = true;
}

void LEDController::start_fade(uint32_t target_color, uint8_t target_brightness, uint32_t duration_ms, bool turn_off_when_complete)
{
    uint8_t target_r, target_g, target_b;
    hex_to_rgb(target_color, target_r, target_g, target_b);
    target_r = apply_brightness(target_r, target_brightness);
    target_g = apply_brightness(target_g, target_brightness);
    target_b = apply_brightness(target_b, target_brightness);

    uint8_t targets[MAX_FADE_LEDS][3]{};
    for (uint8_t i = 0; i < m_numLEDs && i < MAX_FADE_LEDS; ++i) {
        targets[i][0] = target_r;
        targets[i][1] = target_g;
        targets[i][2] = target_b;
    }
    start_fade_to_targets(targets, duration_ms, turn_off_when_complete, false);
}

void LEDController::update_fade()
{
    const uint32_t elapsed_ms = millis() - m_fade_start_time_ms;
    const float progress = m_fade_duration_ms == 0
                             ? 1.0f
                             : clamp_unit(static_cast<float>(elapsed_ms) / m_fade_duration_ms);

    for (uint8_t i = 0; i < m_numLEDs && i < MAX_FADE_LEDS; ++i) {
        m_leds.setPixelColor(i, m_leds.Color(
                                  lerp_channel(m_fade_start_rgb[i][0], m_fade_target_rgb[i][0], progress),
                                  lerp_channel(m_fade_start_rgb[i][1], m_fade_target_rgb[i][1], progress),
                                  lerp_channel(m_fade_start_rgb[i][2], m_fade_target_rgb[i][2], progress)));
    }
    m_leds.show();

    if (progress >= 1.0f) {
        const bool turn_off = m_fade_turn_off_when_complete;
        const bool restore_running = m_fade_restore_running_when_complete;
        cancel_fade();
        if (turn_off) {
            off();
        }
        else if (restore_running) {
            apply_running_mode();
        }
    }
}

/*
    FRAME RENDERERS
    All renderers write final brightness-scaled bytes with the strip global
    brightness pinned at 255.
*/

void LEDController::render_solid_frame()
{
    m_leds.setBrightness(255);
    uint8_t r, g, b;
    hex_to_rgb(m_current_state.color, r, g, b);
    const uint8_t bri = effective_brightness(m_current_state.brightness);
    for (uint8_t i = 0; i < m_leds.numPixels(); ++i) {
        m_leds.setPixelColor(i, m_leds.Color(
                                  apply_brightness(r, bri),
                                  apply_brightness(g, bri),
                                  apply_brightness(b, bri)));
    }
    m_leds.show();
}

void LEDController::render_blinking_frame()
{
    m_leds.setBrightness(255);
    if (m_current_state.mode_state) {
        uint8_t r, g, b;
        hex_to_rgb(m_current_state.color, r, g, b);
        const uint8_t bri = effective_brightness(m_current_state.brightness);
        for (uint8_t i = 0; i < m_leds.numPixels(); ++i) {
            m_leds.setPixelColor(i, m_leds.Color(
                                      apply_brightness(r, bri),
                                      apply_brightness(g, bri),
                                      apply_brightness(b, bri)));
        }
    }
    else {
        for (uint8_t i = 0; i < m_leds.numPixels(); ++i) {
            m_leds.setPixelColor(i, 0);
        }
    }
    m_leds.show();
}

void LEDController::render_pulse_frame()
{
    m_leds.setBrightness(255);
    const uint32_t step_interval = m_current_state.step2_ms == 0 ? 20 : m_current_state.step2_ms;
    uint32_t steps = m_current_state.step1_ms / step_interval;
    if (steps < 2) {
        steps = 2;
    }
    const uint32_t half = steps / 2;
    const uint32_t phase = m_current_state.mode_state % steps;
    float brightness_factor;
    if (phase < half) {
        brightness_factor = 0.1f + 0.9f * (static_cast<float>(phase) / static_cast<float>(half));
    }
    else {
        brightness_factor = 1.0f - 0.9f * (static_cast<float>(phase - half) / static_cast<float>(steps - half));
    }

    uint8_t r, g, b;
    hex_to_rgb(m_current_state.color, r, g, b);
    r = static_cast<uint8_t>(r * brightness_factor);
    g = static_cast<uint8_t>(g * brightness_factor);
    b = static_cast<uint8_t>(b * brightness_factor);
    const uint8_t bri = effective_brightness(m_current_state.brightness);
    for (uint8_t i = 0; i < m_leds.numPixels(); ++i) {
        m_leds.setPixelColor(i, m_leds.Color(
                                  apply_brightness(r, bri),
                                  apply_brightness(g, bri),
                                  apply_brightness(b, bri)));
    }
    m_leds.show();
}

void LEDController::render_spinner_frame()
{
    m_leds.setBrightness(255);
    for (uint8_t i = 0; i < m_leds.numPixels(); ++i) {
        m_leds.setPixelColor(i, 0);
    }

    uint8_t r, g, b;
    hex_to_rgb(m_current_state.color, r, g, b);
    const uint8_t bri = effective_brightness(m_current_state.brightness);
    const uint8_t head = static_cast<uint8_t>(m_current_state.mode_state % m_numLEDs);

    auto put = [&](uint8_t index, uint8_t cr, uint8_t cg, uint8_t cb) {
        if (index >= m_leds.numPixels()) {
            return;
        }
        m_leds.setPixelColor(index, m_leds.Color(
                                       apply_brightness(cr, bri),
                                       apply_brightness(cg, bri),
                                       apply_brightness(cb, bri)));
    };

    put(head, r, g, b);
    switch (m_current_state.submode) {
        case SubMode::SPINNER_SINGLE:
            break;
        case SubMode::SPINNER_TAIL: {
            const uint8_t tail1 = next_spinner_LED(head, !m_current_state.mode_clockwise);
            const uint8_t tail2 = next_spinner_LED(tail1, !m_current_state.mode_clockwise);
            const uint8_t tail3 = next_spinner_LED(tail2, !m_current_state.mode_clockwise);
            put(tail1, r / 2, g / 2, b / 2);
            put(tail2, r / 5, g / 5, b / 5);
            put(tail3, r / 12, g / 12, b / 12);
            break;
        }
        case SubMode::SPINNER_FULL:
            for (uint8_t i = 0; i < m_leds.numPixels(); ++i) {
                if (i != head) {
                    put(i, r / 4, g / 4, b / 4);
                }
            }
            break;
        default:
            break;
    }
    m_leds.show();
}

void LEDController::render_rainbow_frame()
{
    m_leds.setBrightness(255);
    const uint16_t base_hue = m_current_state.mode_state;
    const uint8_t bri = effective_brightness(m_current_state.brightness);
    for (uint8_t i = 0; i < m_leds.numPixels(); ++i) {
        const uint16_t offset = static_cast<uint16_t>((static_cast<uint32_t>(i) * 1536u) / m_numLEDs);
        const uint16_t hue = static_cast<uint16_t>((base_hue + offset) % 1536u);
        uint8_t r, g, b;
        hsv_to_rgb(hue, r, g, b);
        m_leds.setPixelColor(i, m_leds.Color(
                                  apply_brightness(r, bri),
                                  apply_brightness(g, bri),
                                  apply_brightness(b, bri)));
    }
    m_leds.show();
}

void LEDController::render_wave_frame()
{
    m_leds.setBrightness(255);
    uint8_t r1, g1, b1, r2, g2, b2;
    hex_to_rgb(m_current_state.color, r1, g1, b1);
    hex_to_rgb(m_current_state.color2, r2, g2, b2);
    const float phase = static_cast<float>(m_current_state.mode_state % 32u) * (6.2831853f / 32.0f);
    const uint8_t bri = effective_brightness(m_current_state.brightness);

    for (uint8_t i = 0; i < m_leds.numPixels(); ++i) {
        const float angle = static_cast<float>(i) * (6.2831853f / static_cast<float>(m_numLEDs));
        const float t = 0.5f + 0.5f * sinf(angle + (m_current_state.mode_clockwise ? phase : -phase));
        m_leds.setPixelColor(i, m_leds.Color(
                                  apply_brightness(lerp_channel(r1, r2, t), bri),
                                  apply_brightness(lerp_channel(g1, g2, t), bri),
                                  apply_brightness(lerp_channel(b1, b2, t), bri)));
    }
    m_leds.show();
}

void LEDController::render_off_frame()
{
    m_leds.setBrightness(255);
    for (uint8_t i = 0; i < m_leds.numPixels(); ++i) {
        m_leds.setPixelColor(i, 0);
    }
    m_leds.show();
}

void LEDController::render_current_frame()
{
    switch (m_current_state.mode) {
        case Mode::SOLID:
            render_solid_frame();
            break;
        case Mode::BLINKING:
            render_blinking_frame();
            break;
        case Mode::PULSE:
            render_pulse_frame();
            break;
        case Mode::SPINNER:
            render_spinner_frame();
            break;
        case Mode::RAINBOW:
            render_rainbow_frame();
            break;
        case Mode::WAVE:
            render_wave_frame();
            break;
        case Mode::CUSTOM_LEDS:
            render_custom_pixels(effective_brightness(m_current_state.brightness));
            break;
        case Mode::OFF:
            render_off_frame();
            break;
    }
}

/*
    SOLID MODE FUNCTIONS
*/

void LEDController::set_solid(uint32_t hex_color, uint8_t brightness, bool is_running_base)
{
    PermanentState& target = m_animation_running ? m_previous_state : m_current_state;
    target.mode = Mode::SOLID;
    target.color = hex_color & 0xFFFFFFu;
    target.color2 = m_config.color2;
    target.step1_ms = 0;
    target.step2_ms = 0;
    target.mode_clockwise = true;
    target.mode_state = 0;
    target.submode = SubMode::NONE;
    target.brightness = brightness;
    target.is_running_base = is_running_base;

    if (!m_animation_running) {
        m_last_update_time_ms = millis();
        render_solid_frame();
    }
}

bool LEDController::queue_solid_animation(uint32_t hex_color, uint32_t step1_ms, uint8_t brightness)
{
    AnimationState animation{};
    animation.mode = Mode::SOLID;
    animation.color = hex_color & 0xFFFFFFu;
    animation.step1_ms = step1_ms == 0 ? 10 : step1_ms;
    animation.mode_clockwise = true;
    animation.submode = SubMode::NONE;
    animation.brightness = brightness;
    animation.n_steps = 2;
    return push_animation(animation);
}

void LEDController::update_solid()
{
    if (!m_animation_running) {
        return;
    }
    const uint32_t now = millis();
    const uint32_t interval = m_current_state.step1_ms == 0 ? 10 : m_current_state.step1_ms;
    if (now - m_last_update_time_ms >= interval) {
        m_last_update_time_ms = now;
        if (m_remaining_steps > 0) {
            m_remaining_steps--;
        }
    }
}

/*
    CUSTOM PER-LED MODE FUNCTIONS
*/

void LEDController::set_custom_leds(bool is_running_base, uint8_t brightness)
{
    PermanentState& target = m_animation_running ? m_previous_state : m_current_state;
    target.mode = Mode::CUSTOM_LEDS;
    target.color = m_config.color;
    target.color2 = m_config.color2;
    target.step1_ms = 0;
    target.step2_ms = 0;
    target.mode_clockwise = true;
    target.mode_state = 0;
    target.submode = SubMode::NONE;
    target.brightness = brightness;
    target.is_running_base = is_running_base;
    m_custom_dirty = true;

    if (!m_animation_running) {
        m_last_update_time_ms = millis();
        render_custom_pixels(effective_brightness(m_current_state.brightness));
    }
}

void LEDController::render_custom_pixels(uint8_t global_brightness)
{
    m_leds.setBrightness(255);
    for (uint8_t i = 0; i < m_leds.numPixels() && i < NUM_LEDS; ++i) {
        if (!m_config.pixels[i].enabled) {
            m_leds.setPixelColor(i, 0);
            continue;
        }
        uint8_t r, g, b;
        hex_to_rgb(m_config.pixels[i].color, r, g, b);
        const uint8_t eff_bri = static_cast<uint8_t>((static_cast<uint16_t>(m_config.pixels[i].brightness) * (global_brightness + 1u)) >> 8);
        m_leds.setPixelColor(i, m_leds.Color(
                                  apply_brightness(r, eff_bri),
                                  apply_brightness(g, eff_bri),
                                  apply_brightness(b, eff_bri)));
    }
    m_leds.show();
    m_custom_dirty = false;
}

void LEDController::update_custom_leds()
{
    if (m_animation_running) {
        const uint32_t now = millis();
        const uint32_t interval = m_current_state.step1_ms < 10 ? 10 : m_current_state.step1_ms;
        if (now - m_last_update_time_ms >= interval) {
            m_last_update_time_ms = now;
            if (m_remaining_steps > 0) {
                m_remaining_steps--;
            }
            if (m_remaining_steps == 0) {
                return;
            }
            render_custom_pixels(effective_brightness(m_current_state.brightness));
        }
        return;
    }

    if (m_custom_dirty) {
        render_custom_pixels(effective_brightness(m_current_state.brightness));
    }
}

/*
    INPUT GLOW OVERLAY
*/

void LEDController::update_input(float input_x, float input_y, float input_z, float input_rz)
{
    // Rate limit these non-critical calculations and LED updates to ~60Hz
    uint32_t now = millis();
    if (now - m_last_update_time_ms < 16) {
        return;
    }
    m_last_update_time_ms = now;

    const float sens = static_cast<float>(m_config.input_glow_sensitivity_pct) * 0.01f;
    const float sx = input_x * sens;
    const float sy = input_y * sens;
    const float sz = m_config.input_glow_z_enabled ? clamp_signed_unit(input_z * sens) : 0.0f;
    const float srz = m_config.input_glow_rz_enabled ? clamp_signed_unit(input_rz * sens) : 0.0f;

    const float magnitude = clamp_unit(sqrtf(sx * sx + sy * sy));

    uint8_t base_global_r, base_global_g, base_global_b;
    uint8_t input_r, input_g, input_b;
    hex_to_rgb(m_config.color, base_global_r, base_global_g, base_global_b);
    hex_to_rgb(m_config.input_glow_color, input_r, input_g, input_b);

    // Per-pixel brightness is encoded into the RGB channels so LEDs can have
    // different brightness levels. Global brightness must therefore be 255.
    m_leds.setBrightness(255);

    float direction_x = 0.0f;
    float direction_y = 0.0f;
    float strongest_projection = 1.0f;
    if (magnitude > 0.0f) {
        direction_x = sx / magnitude;
        direction_y = sy / magnitude;

        strongest_projection = 0.0f;
        for (uint8_t i = 0; i < m_numLEDs && i < 8; ++i) {
            const float projection = direction_x * LED_DIRECTION_X[i] + direction_y * LED_DIRECTION_Y[i];
            if (projection > strongest_projection) {
                strongest_projection = projection;
            }
        }
        if (strongest_projection < 0.001f) {
            strongest_projection = 1.0f;
        }
    }

    const float base_bri = m_config.brightness > 0 ? static_cast<float>(m_config.brightness) : 1.0f;
    const float min_brightness_scale = static_cast<float>(m_config.input_glow_min_brightness) / base_bri;
    const float z_brightness_scale = sz < 0.0f
        ? 1.0f + sz * (1.0f - min_brightness_scale)
        : 1.0f + sz;

    static constexpr uint8_t RZ_CW_LEDS[4] = {3, 2, 1, 0};  // D4, D3, D2, D1
    static constexpr uint8_t RZ_CCW_LEDS[4] = {4, 5, 6, 7}; // D5, D6, D7, D8
    const bool rz_clockwise = srz < 0.0f;
    const uint8_t* rz_leds = rz_clockwise ? RZ_CW_LEDS : RZ_CCW_LEDS;
    const float rz_fill = clamp_unit(fabsf(srz)) * 4.0f;

    const bool use_custom_base = m_config.custom_leds_enabled || m_config.mode == Mode::CUSTOM_LEDS;

    for (uint8_t i = 0; i < m_leds.numPixels() && i < NUM_LEDS; ++i) {
        uint8_t running_r = base_global_r;
        uint8_t running_g = base_global_g;
        uint8_t running_b = base_global_b;
        uint8_t led_base_bri = m_config.brightness;

        if (use_custom_base) {
            if (!m_config.pixels[i].enabled) {
                running_r = 0;
                running_g = 0;
                running_b = 0;
                led_base_bri = 0;
            }
            else {
                hex_to_rgb(m_config.pixels[i].color, running_r, running_g, running_b);
                led_base_bri = static_cast<uint8_t>((static_cast<uint16_t>(m_config.pixels[i].brightness) * (m_config.brightness + 1u)) >> 8);
            }
        }

        float influence = 0.0f;
        if (magnitude > 0.0f && i < 8) {
            const float projection = direction_x * LED_DIRECTION_X[i] + direction_y * LED_DIRECTION_Y[i];
            influence = clamp_unit(magnitude * projection / strongest_projection);
        }

        if (m_config.input_glow_rz_enabled) {
            for (uint8_t idx = 0; idx < 4; ++idx) {
                if (rz_leds[idx] == i) {
                    const float rz_influence = clamp_unit(rz_fill - idx);
                    if (rz_influence > influence) {
                        influence = rz_influence;
                    }
                    break;
                }
            }
        }

        uint8_t brightness = lerp_channel(led_base_bri, m_config.input_glow_max_brightness, influence);
        if (m_config.input_glow_z_enabled) {
            const float z_scaled = brightness * z_brightness_scale;
            const float min_f = use_custom_base && !m_config.pixels[i].enabled
                ? 0.0f
                : static_cast<float>(m_config.input_glow_min_brightness);
            const float max_f = static_cast<float>(m_config.input_glow_max_brightness);
            brightness = static_cast<uint8_t>(z_scaled > max_f ? max_f : (z_scaled < min_f ? min_f : z_scaled));
        }

        float color_influence = influence;
        if (m_config.input_glow_z_enabled && sz != 0.0f) {
            const float z_color_influence = clamp_unit(fabsf(sz));
            if (z_color_influence > color_influence) {
                color_influence = z_color_influence;
            }
        }

        const uint8_t r = lerp_channel(running_r, input_r, color_influence);
        const uint8_t g = lerp_channel(running_g, input_g, color_influence);
        const uint8_t b = lerp_channel(running_b, input_b, color_influence);

        m_leds.setPixelColor(i, m_leds.Color(
                                  apply_brightness(r, brightness),
                                  apply_brightness(g, brightness),
                                  apply_brightness(b, brightness)));
    }

    m_leds.show();
}

/*
    BLINKING MODE FUNCTIONS
*/

void LEDController::set_blinking(uint32_t hex_color, uint32_t on_duration_ms, uint32_t off_duration_ms, uint8_t brightness, bool is_running_base)
{
    PermanentState& target = m_animation_running ? m_previous_state : m_current_state;
    target.mode = Mode::BLINKING;
    target.mode_state = 1;
    target.color = hex_color & 0xFFFFFFu;
    target.color2 = m_config.color2;
    target.step1_ms = on_duration_ms == 0 ? 10 : on_duration_ms;
    target.step2_ms = off_duration_ms == 0 ? 10 : off_duration_ms;
    target.mode_clockwise = true;
    target.submode = SubMode::NONE;
    target.brightness = brightness;
    target.is_running_base = is_running_base;

    if (!m_animation_running) {
        m_last_update_time_ms = millis();
        render_blinking_frame();
    }
}

bool LEDController::queue_blinking_animation(uint32_t hex_color, uint32_t on_duration_ms, uint32_t off_duration_ms, uint8_t n_repeats, uint8_t brightness)
{
    AnimationState animation{};
    animation.mode = Mode::BLINKING;
    animation.color = hex_color & 0xFFFFFFu;
    animation.step1_ms = on_duration_ms == 0 ? 10 : on_duration_ms;
    animation.step2_ms = off_duration_ms == 0 ? 10 : off_duration_ms;
    animation.mode_clockwise = true;
    animation.mode_state = 1;
    animation.submode = SubMode::NONE;
    animation.brightness = brightness;
    const uint32_t repeats = n_repeats == 0 ? 1 : n_repeats;
    animation.n_steps = repeats * 2u;
    return push_animation(animation);
}

void LEDController::update_blinking()
{
    const uint32_t now = millis();
    const uint32_t interval = m_current_state.mode_state
        ? (m_current_state.step1_ms == 0 ? 10 : m_current_state.step1_ms)
        : (m_current_state.step2_ms == 0 ? 10 : m_current_state.step2_ms);
    if (now - m_last_update_time_ms < interval) {
        return;
    }
    m_last_update_time_ms = now;
    if (m_animation_running && m_remaining_steps > 0) {
        m_remaining_steps--;
        if (m_remaining_steps == 0) {
            return;
        }
    }
    m_current_state.mode_state = m_current_state.mode_state ? 0 : 1;
    render_blinking_frame();
}

/*
    PULSE MODE FUNCTIONS
*/

void LEDController::set_pulse(uint32_t hex_color, uint32_t pulse_duration_ms, uint8_t brightness, bool is_running_base)
{
    const uint32_t dur = pulse_duration_grid(pulse_duration_ms);
    PermanentState& target = m_animation_running ? m_previous_state : m_current_state;
    target.mode = Mode::PULSE;
    target.color = hex_color & 0xFFFFFFu;
    target.color2 = m_config.color2;
    target.mode_state = 0;
    target.mode_clockwise = true;
    target.submode = SubMode::NONE;
    target.step1_ms = dur;
    target.step2_ms = 20;
    target.brightness = brightness;
    target.is_running_base = is_running_base;

    if (!m_animation_running) {
        m_last_update_time_ms = millis();
        render_pulse_frame();
    }
}

bool LEDController::queue_pulse_animation(uint32_t hex_color, uint32_t pulse_duration_ms, uint8_t n_repeats, uint8_t brightness)
{
    const uint32_t dur = pulse_duration_grid(pulse_duration_ms);
    AnimationState animation{};
    animation.mode = Mode::PULSE;
    animation.color = hex_color & 0xFFFFFFu;
    animation.step1_ms = dur;
    animation.step2_ms = 20;
    animation.mode_clockwise = true;
    animation.mode_state = 0;
    animation.submode = SubMode::NONE;
    animation.brightness = brightness;
    const uint32_t repeats = n_repeats == 0 ? 1 : n_repeats;
    animation.n_steps = repeats * pulse_steps(dur);
    return push_animation(animation);
}

void LEDController::update_pulse()
{
    const uint32_t now = millis();
    const uint32_t interval = m_current_state.step2_ms == 0 ? 20 : m_current_state.step2_ms;
    if (now - m_last_update_time_ms < interval) {
        return;
    }
    m_last_update_time_ms = now;
    if (m_animation_running && m_remaining_steps > 0) {
        m_remaining_steps--;
        if (m_remaining_steps == 0) {
            return;
        }
    }
    const uint32_t steps = pulse_steps(m_current_state.step1_ms);
    m_current_state.mode_state = static_cast<uint16_t>((m_current_state.mode_state + 1u) % steps);
    render_pulse_frame();
}

/*
    SPINNER MODE FUNCTIONS
*/

uint8_t LEDController::first_spinner_LED(bool clockwise) const
{
    return clockwise ? m_numLEDs - 1 : 0;
}

uint8_t LEDController::next_spinner_LED(uint8_t current_LED, bool clockwise) const
{
    // LEDs indices are 0-based counter clockwise.
    if (clockwise) {
        return (current_LED + m_numLEDs - 1) % m_numLEDs;
    }
    else {
        return (current_LED + 1) % m_numLEDs;
    }
}

void LEDController::set_spinner(uint32_t hex_color, uint32_t spin_speed_ms, bool clockwise, SubMode submode, uint8_t brightness, bool is_running_base)
{
    PermanentState& target = m_animation_running ? m_previous_state : m_current_state;
    target.mode = Mode::SPINNER;
    target.color = hex_color & 0xFFFFFFu;
    target.color2 = m_config.color2;
    target.step1_ms = spin_speed_ms == 0 ? 10 : spin_speed_ms;
    target.step2_ms = 0;
    target.mode_clockwise = clockwise;
    target.mode_state = first_spinner_LED(clockwise);
    target.submode = submode == SubMode::NONE ? SubMode::SPINNER_SINGLE : submode;
    target.brightness = brightness;
    target.is_running_base = is_running_base;

    if (!m_animation_running) {
        m_last_update_time_ms = millis();
        render_spinner_frame();
    }
}

bool LEDController::queue_spinner_animation(uint32_t hex_color, uint32_t spin_speed_ms, uint8_t n_repeats, bool clockwise, SubMode submode, uint8_t brightness)
{
    AnimationState animation{};
    animation.mode = Mode::SPINNER;
    animation.color = hex_color & 0xFFFFFFu;
    animation.step1_ms = spin_speed_ms == 0 ? 10 : spin_speed_ms;
    animation.mode_clockwise = clockwise;
    animation.mode_state = first_spinner_LED(clockwise);
    animation.submode = submode == SubMode::NONE ? SubMode::SPINNER_SINGLE : submode;
    animation.brightness = brightness;
    const uint32_t repeats = n_repeats == 0 ? 1 : n_repeats;
    animation.n_steps = repeats * m_numLEDs;
    return push_animation(animation);
}

void LEDController::update_spinner()
{
    const uint32_t now = millis();
    const uint32_t interval = m_current_state.step1_ms == 0 ? 10 : m_current_state.step1_ms;
    if (now - m_last_update_time_ms < interval) {
        return;
    }
    m_last_update_time_ms = now;
    if (m_animation_running && m_remaining_steps > 0) {
        m_remaining_steps--;
        if (m_remaining_steps == 0) {
            return;
        }
    }
    const uint8_t head = static_cast<uint8_t>(m_current_state.mode_state % m_numLEDs);
    m_current_state.mode_state = next_spinner_LED(head, m_current_state.mode_clockwise);
    render_spinner_frame();
}

/*
    RAINBOW MODE FUNCTIONS
*/

void LEDController::set_rainbow(uint32_t step_speed_ms, bool clockwise, uint8_t brightness, bool is_running_base)
{
    PermanentState& target = m_animation_running ? m_previous_state : m_current_state;
    target.mode = Mode::RAINBOW;
    target.color = m_config.color;
    target.color2 = m_config.color2;
    target.step1_ms = step_speed_ms == 0 ? 10 : step_speed_ms;
    target.step2_ms = 0;
    target.mode_clockwise = clockwise;
    target.mode_state = 0;
    target.submode = SubMode::NONE;
    target.brightness = brightness;
    target.is_running_base = is_running_base;

    if (!m_animation_running) {
        m_last_update_time_ms = millis();
        render_rainbow_frame();
    }
}

bool LEDController::queue_rainbow_animation(uint32_t step_speed_ms, uint8_t n_repeats, bool clockwise, uint8_t brightness)
{
    AnimationState animation{};
    animation.mode = Mode::RAINBOW;
    animation.step1_ms = step_speed_ms == 0 ? 10 : step_speed_ms;
    animation.mode_clockwise = clockwise;
    animation.mode_state = 0;
    animation.submode = SubMode::NONE;
    animation.brightness = brightness;
    const uint32_t repeats = n_repeats == 0 ? 1 : n_repeats;
    animation.n_steps = repeats * 32u;
    return push_animation(animation);
}

void LEDController::update_rainbow()
{
    const uint32_t now = millis();
    const uint32_t interval = m_current_state.step1_ms == 0 ? 10 : m_current_state.step1_ms;
    if (now - m_last_update_time_ms < interval) {
        return;
    }
    m_last_update_time_ms = now;
    if (m_animation_running && m_remaining_steps > 0) {
        m_remaining_steps--;
        if (m_remaining_steps == 0) {
            return;
        }
    }
    if (m_current_state.mode_clockwise) {
        m_current_state.mode_state = static_cast<uint16_t>((m_current_state.mode_state + 48u) % 1536u);
    }
    else {
        m_current_state.mode_state = static_cast<uint16_t>((m_current_state.mode_state + 1536u - 48u) % 1536u);
    }
    render_rainbow_frame();
}

/*
    WAVE MODE FUNCTIONS
*/

void LEDController::set_wave(uint32_t hex_color, uint32_t hex_color2, uint32_t step_speed_ms, bool clockwise, uint8_t brightness, bool is_running_base)
{
    PermanentState& target = m_animation_running ? m_previous_state : m_current_state;
    target.mode = Mode::WAVE;
    target.color = hex_color & 0xFFFFFFu;
    target.color2 = hex_color2 & 0xFFFFFFu;
    target.step1_ms = step_speed_ms == 0 ? 10 : step_speed_ms;
    target.step2_ms = 0;
    target.mode_clockwise = clockwise;
    target.mode_state = 0;
    target.submode = SubMode::NONE;
    target.brightness = brightness;
    target.is_running_base = is_running_base;

    if (!m_animation_running) {
        m_last_update_time_ms = millis();
        render_wave_frame();
    }
}

bool LEDController::queue_wave_animation(uint32_t hex_color, uint32_t hex_color2, uint32_t step_speed_ms, uint8_t n_repeats, bool clockwise, uint8_t brightness)
{
    AnimationState animation{};
    animation.mode = Mode::WAVE;
    animation.color = hex_color & 0xFFFFFFu;
    animation.color2 = hex_color2 & 0xFFFFFFu;
    animation.step1_ms = step_speed_ms == 0 ? 10 : step_speed_ms;
    animation.mode_clockwise = clockwise;
    animation.mode_state = 0;
    animation.submode = SubMode::NONE;
    animation.brightness = brightness;
    const uint32_t repeats = n_repeats == 0 ? 1 : n_repeats;
    animation.n_steps = repeats * 32u;
    return push_animation(animation);
}

void LEDController::update_wave()
{
    const uint32_t now = millis();
    const uint32_t interval = m_current_state.step1_ms == 0 ? 10 : m_current_state.step1_ms;
    if (now - m_last_update_time_ms < interval) {
        return;
    }
    m_last_update_time_ms = now;
    if (m_animation_running && m_remaining_steps > 0) {
        m_remaining_steps--;
        if (m_remaining_steps == 0) {
            return;
        }
    }
    m_current_state.mode_state = static_cast<uint16_t>((m_current_state.mode_state + 1u) % 32u);
    render_wave_frame();
}

void LEDController::update_off()
{
    if (!m_animation_running) {
        return;
    }
    const uint32_t now = millis();
    const uint32_t interval = m_current_state.step1_ms < 10 ? 10 : m_current_state.step1_ms;
    if (now - m_last_update_time_ms >= interval) {
        m_last_update_time_ms = now;
        if (m_remaining_steps > 0) {
            m_remaining_steps--;
        }
    }
}

/*
    ANIMATION QUEUE FUNCTIONS
*/

bool LEDController::push_animation(AnimationState animation)
{
    if (m_queue_size >= MAX_ANIMATION_QUEUE_SIZE) {
        return false;
    }

    m_animation_queue[m_queue_tail] = animation;
    m_queue_tail = (m_queue_tail + 1) % MAX_ANIMATION_QUEUE_SIZE;
    m_queue_size++;
    return true;
}

bool LEDController::pop_animation(AnimationState& animation)
{
    if (m_queue_size == 0) {
        return false;
    }

    animation = m_animation_queue[m_queue_head];
    m_queue_head = (m_queue_head + 1) % MAX_ANIMATION_QUEUE_SIZE;
    m_queue_size--;
    return true;
}

uint8_t LEDController::get_queue_size()
{
    return m_queue_size;
}

bool LEDController::is_animation_running()
{
    return m_animation_running;
}

bool LEDController::is_queue_full()
{
    return m_queue_size >= MAX_ANIMATION_QUEUE_SIZE;
}

/*
    ANIMATION FUNCTIONS
*/

void LEDController::enter_animation(AnimationState animation)
{
    if (!m_animation_running) {
        save_current_state();
        m_animation_running = true;
        power_rail_on();
    }

    m_current_state.mode = animation.mode;
    m_current_state.color = animation.color;
    m_current_state.color2 = animation.color2;
    m_current_state.step1_ms = animation.step1_ms < 10 ? 10 : animation.step1_ms;
    m_current_state.step2_ms = animation.step2_ms < 10 ? 10 : animation.step2_ms;
    m_current_state.mode_clockwise = animation.mode_clockwise;
    m_current_state.mode_state = animation.mode_state;
    m_current_state.submode = animation.submode;
    m_current_state.brightness = animation.brightness;
    m_current_state.is_running_base = false;
    m_current_state.on = true;

    m_remaining_steps = animation.n_steps == 0 ? 1 : animation.n_steps;
    m_last_update_time_ms = millis();
    m_custom_dirty = true;
    render_current_frame();
}

void LEDController::exit_animation()
{
    restore_previous_state();
    m_animation_running = false;
    m_custom_dirty = true;
    m_last_update_time_ms = millis();

    if (m_current_state.on) {
        power_rail_on();
        if (m_current_state.is_running_base) {
            apply_running_mode(false);
        }
        else if (m_output_context == OutputContext::Action) {
            apply_action_anim(
                m_config.actions[static_cast<uint8_t>(m_output_action)],
                false,
                false);
        }
        else {
            render_current_frame();
        }
    }
    else {
        render_off_frame();
        power_rail_off();
    }
}

/*
    UPDATE FUNCTION
*/

void LEDController::update(float input_x, float input_y, float input_z, float input_rx, float input_ry, float input_rz)
{
    if (m_fade_active) {
        update_fade();
        return;
    }

    if (!m_animation_running && m_queue_size > 0) {
        AnimationState next_animation;
        if (pop_animation(next_animation)) {
            enter_animation(next_animation);
        }
    }

    if (!is_on()) {
        return;
    }

    const bool running_glow_eligible = m_config.input_glow_enabled
        && !m_animation_running
        && m_current_state.is_running_base
        && (m_current_state.mode == Mode::SOLID || m_current_state.mode == Mode::CUSTOM_LEDS);

    if (running_glow_eligible) {
        // A rightward translation (+X) and a rightward tilt (+RY) point to the
        // same LEDs. Likewise, a forward/up-ring tilt is represented by -RX.
        update_input(input_x + input_ry, input_y - input_rx, input_z, input_rz);
    }
    else if (m_current_state.mode == Mode::SOLID) {
        update_solid();
    }
    else if (m_current_state.mode == Mode::BLINKING) {
        update_blinking();
    }
    else if (m_current_state.mode == Mode::PULSE) {
        update_pulse();
    }
    else if (m_current_state.mode == Mode::SPINNER) {
        update_spinner();
    }
    else if (m_current_state.mode == Mode::RAINBOW) {
        update_rainbow();
    }
    else if (m_current_state.mode == Mode::WAVE) {
        update_wave();
    }
    else if (m_current_state.mode == Mode::CUSTOM_LEDS) {
        update_custom_leds();
    }
    else if (m_current_state.mode == Mode::OFF) {
        update_off();
    }

    if (m_animation_running && m_remaining_steps == 0) {
        AnimationState next_animation;
        if (pop_animation(next_animation)) {
            enter_animation(next_animation);
        }
        else {
            exit_animation();
        }
    }
}

/*
    HELPER FUNCTIONS
*/

void LEDController::save_current_state()
{
    m_previous_state = m_current_state;
}

void LEDController::restore_previous_state()
{
    m_current_state = m_previous_state;
}

bool LEDController::is_on()
{
    return m_current_state.on;
}

void LEDController::hex_to_rgb(uint32_t hex_color, uint8_t& r, uint8_t& g, uint8_t& b)
{
    if (hex_color > 0xFFFFFF) {
        hex_color = 0xFFFFFF;
    }

    r = (hex_color >> 16) & 0xFF;
    g = (hex_color >> 8) & 0xFF;
    b = hex_color & 0xFF;
}

void LEDController::hsv_to_rgb(uint16_t hue_1536, uint8_t& r, uint8_t& g, uint8_t& b)
{
    const uint16_t h = hue_1536 % 1536u;
    const uint8_t region = static_cast<uint8_t>(h / 256u);
    const uint8_t rem = static_cast<uint8_t>(h % 256u);
    switch (region) {
        case 0:
            r = 255; g = rem; b = 0;
            break;
        case 1:
            r = static_cast<uint8_t>(255 - rem); g = 255; b = 0;
            break;
        case 2:
            r = 0; g = 255; b = rem;
            break;
        case 3:
            r = 0; g = static_cast<uint8_t>(255 - rem); b = 255;
            break;
        case 4:
            r = rem; g = 0; b = 255;
            break;
        default:
            r = 255; g = 0; b = static_cast<uint8_t>(255 - rem);
            break;
    }
}
