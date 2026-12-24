#pragma once

#include <Arduino.h>

#include <Adafruit_NeoPixel.h>

class LEDController {
public:
    static constexpr uint8_t NUM_LEDS = 8;
    static constexpr uint8_t ACTION_COUNT = 14;
    static constexpr uint8_t PROTOCOL_VERSION = 1;

    enum class Mode : uint8_t {
        SOLID = 0,
        BLINKING = 1,
        PULSE = 2,
        SPINNER = 3,
        RAINBOW = 4,
        WAVE = 5,
        CUSTOM_LEDS = 6,
        OFF = 7,
    };

    enum class SubMode : uint8_t {
        NONE = 0,
        SPINNER_SINGLE = 1,
        SPINNER_TAIL = 2,
        SPINNER_FULL = 3,
    };

    enum class Action : uint8_t {
        BOOT = 0,
        SENSOR_ERROR = 1,
        CALIBRATION = 2,
        RUNNING_UNCAL = 3,
        SENSOR_OK = 4,
        CAL_LOADED = 5,
        CAL_LOAD_FAIL = 6,
        CAL_SAVE_OK = 7,
        CAL_FAIL = 8,
        BTN_LEFT = 9,
        BTN_RIGHT = 10,
        BTN_COMBO = 11,
        WAKE = 12,
        SLEEP = 13,
    };

    struct LedPixel {
        bool enabled;
        uint32_t color;
        uint8_t brightness;
    };

    struct ActionAnim {
        bool enabled;
        Mode mode;
        SubMode submode;
        bool clockwise;
        uint32_t color;
        uint16_t step1_ms;
        uint16_t step2_ms;
        uint8_t repeats;
        uint8_t brightness; // 0 = use global brightness, 1..255 = override
    };

    // Struct for all permanent animations and their parameters
    // so we can have short animations and then return to the previous permanent animation.
    struct PermanentState {
        bool on;             // Permanent power state (on/off)
        Mode mode;
        uint32_t color;
        uint32_t color2;
        uint32_t step1_ms;   // blink on; spinner/rainbow/wave speed; pulse duration
        uint32_t step2_ms;   // blink off
        uint16_t mode_state; // Blink on/off; spinner pos; pulse step; rainbow/wave phase
        bool mode_clockwise; // Direction (true = clockwise, false = counter-clockwise)
        SubMode submode;     // Spinner submode
        uint8_t brightness;  // 0 = use global config brightness, 1..255 = override
        bool is_running_base;// True when representing normal RUNNING base lighting
    };

    // Runtime-configurable LED parameters (updated over USB serial and
    // optionally persisted to LittleFS at /led_config.bin). Defaults come from config.h.
    struct Config {
        bool enabled;
        Mode mode;
        SubMode submode;
        bool clockwise;
        uint32_t color;
        uint32_t color2;
        uint8_t brightness;
        uint16_t step1_ms;
        uint16_t step2_ms;
        bool input_glow_enabled;
        uint32_t input_glow_color;
        uint8_t input_glow_min_brightness;
        uint8_t input_glow_max_brightness;
        uint16_t input_glow_sensitivity_pct;
        bool input_glow_z_enabled;
        bool input_glow_rz_enabled;
        uint16_t fade_on_ms;
        uint16_t fade_off_ms;
        bool custom_leds_enabled;
        LedPixel pixels[NUM_LEDS];
        ActionAnim actions[ACTION_COUNT];
    };

    // Struct for all temporary animations and their parameters
    struct AnimationState {
        Mode mode;
        uint32_t color;
        uint32_t color2;
        uint32_t step1_ms;
        uint32_t step2_ms;
        uint16_t mode_state;
        bool mode_clockwise;
        SubMode submode;
        uint8_t brightness;  // 0 = use global config brightness, 1..255 = override
        uint32_t n_steps;
    };

    static Config default_config();
    static void sanitize_config(Config& config);
    static void sanitize_action(ActionAnim& anim);
    static bool is_valid_mode(uint8_t value);
    static bool is_valid_submode(uint8_t value);
    static bool is_valid_action(uint8_t value);

    const Config& get_config() const;
    void apply_config(const Config& config, bool apply_now = true);
    void set_pixel(uint8_t index, bool enabled, uint32_t color, uint8_t brightness, bool apply_now = true);
    void set_all_pixels(bool enabled, uint32_t color, uint8_t brightness, bool apply_now = true);
    void set_action(uint8_t action_id, const ActionAnim& anim);
    void set_brightness(uint8_t brightness);
    uint8_t get_brightness() const;

    // Persistence in LittleFS (/led_config.bin with magic + version + CRC32).
    bool save_config_to_fs() const;
    bool load_config_from_fs(bool apply_now = true);
    bool has_saved_config() const;
    bool delete_config_from_fs() const;

    // Running mode & action triggers (driven by StateMachine & main.cpp)
    void apply_running_mode(bool preserve_phase = false);
    void enter_action_state(Action action);
    bool trigger_action(Action action);
    bool preview_animation(const ActionAnim& anim);

    LEDController(uint8_t pin_ls, uint8_t pin_data, uint8_t num_leds);

    void begin();
    void on();
    void off();
    void fade_on(uint32_t hex_color, uint32_t duration_ms);
    void fade_off(uint32_t duration_ms);
    bool is_fading() const;
    // Copies the actual per-LED RGB bytes currently driven to the ring.
    // Returns black while the LED power rail is off.
    void get_output_rgb(uint8_t out[NUM_LEDS][3]) const;
    // Inputs are normalized knob translation/tilt values in the range [-1, 1].
    void update(float input_x = 0.0f, float input_y = 0.0f, float input_z = 0.0f, float input_rx = 0.0f, float input_ry = 0.0f, float input_rz = 0.0f);

    /*
        PERMANENT ANIMATION FUNCTIONS
    */
    void set_solid(uint32_t hex_color, uint8_t brightness = 0, bool is_running_base = false);
    void set_blinking(uint32_t hex_color, uint32_t on_duration_ms, uint32_t off_duration_ms, uint8_t brightness = 0, bool is_running_base = false);
    void set_pulse(uint32_t hex_color, uint32_t pulse_duration_ms, uint8_t brightness = 0, bool is_running_base = false);
    void set_spinner(uint32_t hex_color, uint32_t spin_speed_ms, bool clockwise = true, SubMode spinner_mode = SubMode::SPINNER_SINGLE, uint8_t brightness = 0, bool is_running_base = false);
    void set_rainbow(uint32_t step_speed_ms, bool clockwise = true, uint8_t brightness = 0, bool is_running_base = false);
    void set_wave(uint32_t hex_color, uint32_t hex_color2, uint32_t step_speed_ms, bool clockwise = true, uint8_t brightness = 0, bool is_running_base = false);
    void set_custom_leds(bool is_running_base = true, uint8_t brightness = 0);

    /*
        TEMPORARY ANIMATION FUNCTIONS
    */
    bool push_animation(AnimationState animation);
    bool pop_animation(AnimationState& animation);
    uint8_t get_queue_size();
    bool is_animation_running();
    bool is_queue_full();

    bool queue_solid_animation(uint32_t hex_color, uint32_t step1_ms, uint8_t brightness = 0);
    bool queue_blinking_animation(uint32_t hex_color, uint32_t on_duration_ms, uint32_t off_duration_ms, uint8_t n_repeats, uint8_t brightness = 0);
    bool queue_pulse_animation(uint32_t hex_color, uint32_t pulse_duration_ms, uint8_t n_repeats, uint8_t brightness = 0);
    bool queue_spinner_animation(uint32_t hex_color, uint32_t spin_speed_ms, uint8_t n_repeats, bool clockwise = true, SubMode spinner_mode = SubMode::SPINNER_SINGLE, uint8_t brightness = 0);
    bool queue_rainbow_animation(uint32_t step_speed_ms, uint8_t n_repeats, bool clockwise = true, uint8_t brightness = 0);
    bool queue_wave_animation(uint32_t hex_color, uint32_t hex_color2, uint32_t step_speed_ms, uint8_t n_repeats, bool clockwise = true, uint8_t brightness = 0);

private:
    uint8_t m_pinLS;
    uint8_t m_pinData;
    uint8_t m_numLEDs;
    bool m_pin_ls_high{false};
    bool m_custom_dirty{true};
    bool m_running_active{false};

    enum class OutputContext : uint8_t {
        Idle = 0,
        Running = 1,
        Action = 2,
    };
    OutputContext m_output_context{OutputContext::Idle};
    Action m_output_action{Action::BOOT};

    Adafruit_NeoPixel m_leds;

    // Track the last update time for any animation
    uint32_t m_last_update_time_ms{0};

    // Non-blocking power transition state. Pixel values are stored at their
    // rendered brightness so each channel can be interpolated independently.
    static constexpr uint8_t MAX_FADE_LEDS = 8;
    bool m_fade_active{false};
    bool m_fade_turn_off_when_complete{false};
    bool m_fade_restore_running_when_complete{false};
    uint32_t m_fade_start_time_ms{0};
    uint32_t m_fade_duration_ms{0};
    uint8_t m_fade_start_rgb[MAX_FADE_LEDS][3]{};
    uint8_t m_fade_target_rgb[MAX_FADE_LEDS][3]{};

    // General helper functions
    bool is_on();
    uint8_t effective_brightness(uint8_t override_brightness) const;
    static void hex_to_rgb(uint32_t hex_color, uint8_t& r, uint8_t& g, uint8_t& b);
    static void hsv_to_rgb(uint16_t hue_1536, uint8_t& r, uint8_t& g, uint8_t& b);
    void render_custom_pixels(uint8_t global_brightness);
    void start_fade_to_targets(const uint8_t target_rgb[MAX_FADE_LEDS][3], uint32_t duration_ms, bool turn_off_when_complete, bool restore_running_when_complete);
    void start_fade(uint32_t target_color, uint8_t target_brightness, uint32_t duration_ms, bool turn_off_when_complete);
    void update_fade();
    void cancel_fade();
    void clear_animation_queue();
    void refresh_live_output();
    void apply_action_anim(const ActionAnim& anim, bool is_running_base, bool preserve_phase = false);
    AnimationState action_to_animation(const ActionAnim& anim) const;
    void power_rail_on();
    void power_rail_off();
    void render_current_frame();
    void build_anim_target_rgb(const ActionAnim& anim, uint8_t target_rgb[MAX_FADE_LEDS][3]) const;

    // Frame renderers shared by permanent animations, one-shot animations and
    // live config edits. They always store final brightness-scaled bytes.
    void render_solid_frame();
    void render_blinking_frame();
    void render_pulse_frame();
    void render_spinner_frame();
    void render_rainbow_frame();
    void render_wave_frame();
    void render_off_frame();

    // Permanent animation state variables and functions
    Config m_config{};
    PermanentState m_current_state{};
    PermanentState m_previous_state{};
    void save_current_state();
    void restore_previous_state();

    // Animation queue for temporary animations
    static constexpr uint8_t MAX_ANIMATION_QUEUE_SIZE = 10;
    AnimationState m_animation_queue[MAX_ANIMATION_QUEUE_SIZE]{};
    uint8_t m_queue_head{0};
    uint8_t m_queue_tail{0};
    uint8_t m_queue_size{0};

    // Animation state variables and functions
    bool m_animation_running{false};
    uint32_t m_remaining_steps{0};
    void enter_animation(AnimationState animation);
    void exit_animation();

    // Individual mode functions
    void update_solid();
    void update_input(float direction_x, float direction_y, float direction_z, float direction_rz);
    void update_blinking();
    void update_pulse();
    uint8_t first_spinner_LED(bool clockwise) const;
    uint8_t next_spinner_LED(uint8_t current_LED, bool clockwise) const;
    void update_spinner();
    void update_rainbow();
    void update_wave();
    void update_custom_leds();
    void update_off();
};
