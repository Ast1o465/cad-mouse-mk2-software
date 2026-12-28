//! Protocol definitions, config model, validation, presets and exact ring
//! preview renderer for the CAD Mouse MK2 8-LED NeoPixel ring.
//!
//! All enum discriminants, clamping ranges, LED directions and rendering math
//! mirror `firmware/lib/led_controller/led_controller.{h,cpp}` so the desktop
//! preview matches the physical mouse LEDs.

use serde::{Deserialize, Serialize};

pub const NUM_LEDS: usize = 8;
pub const ACTION_COUNT: usize = 14;
pub const PROTOCOL_VERSION: u8 = 1;

/// Unit vectors from the center of the LED ring toward D1..D8.
/// D1 is at 11 o'clock and indices advance counter-clockwise.
pub const LED_DIRECTIONS: [(f32, f32); NUM_LEDS] = [
    (-0.382_683_43, 0.923_879_5),
    (-0.923_879_5, 0.382_683_43),
    (-0.923_879_5, -0.382_683_43),
    (-0.382_683_43, -0.923_879_5),
    (0.382_683_43, -0.923_879_5),
    (0.923_879_5, -0.382_683_43),
    (0.923_879_5, 0.382_683_43),
    (0.382_683_43, 0.923_879_5),
];

/// RGB color (0..=255 per channel).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct Rgb {
    pub r: u8,
    pub g: u8,
    pub b: u8,
}

impl Rgb {
    pub const BLACK: Self = Self { r: 0, g: 0, b: 0 };
    pub const WHITE: Self = Self {
        r: 255,
        g: 255,
        b: 255,
    };

    pub const fn new(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b }
    }

    pub const fn from_hex_u32(hex: u32) -> Self {
        Self {
            r: ((hex >> 16) & 0xFF) as u8,
            g: ((hex >> 8) & 0xFF) as u8,
            b: (hex & 0xFF) as u8,
        }
    }

    pub const fn to_hex_u32(self) -> u32 {
        ((self.r as u32) << 16) | ((self.g as u32) << 8) | (self.b as u32)
    }

    pub fn to_hex_raw(self) -> String {
        format!("{:02X}{:02X}{:02X}", self.r, self.g, self.b)
    }

    pub fn to_hex_string(self) -> String {
        format!("#{:02X}{:02X}{:02X}", self.r, self.g, self.b)
    }

    pub fn from_hex_str(s: &str) -> Option<Self> {
        let trimmed = s.trim().trim_start_matches('#').trim_start_matches("0x");
        if trimmed.len() != 6 || !trimmed.bytes().all(|b| b.is_ascii_hexdigit()) {
            return None;
        }
        let val = u32::from_str_radix(trimmed, 16).ok()?;
        Some(Self::from_hex_u32(val))
    }

    pub fn scale(self, brightness: u8) -> Self {
        let factor = u16::from(brightness) + 1;
        Self {
            r: ((u16::from(self.r) * factor) >> 8) as u8,
            g: ((u16::from(self.g) * factor) >> 8) as u8,
            b: ((u16::from(self.b) * factor) >> 8) as u8,
        }
    }

    pub fn lerp(self, other: Self, amount: f32) -> Self {
        let t = amount.clamp(0.0, 1.0);
        Self {
            r: lerp_channel(self.r, other.r, t),
            g: lerp_channel(self.g, other.g, t),
            b: lerp_channel(self.b, other.b, t),
        }
    }

    /// Exact port of firmware `LEDController::hsv_to_rgb(hue_1536)`.
    pub fn hsv_1536(hue: u16) -> Self {
        let h = hue % 1536;
        let region = (h / 256) as u8;
        let rem = (h % 256) as u8;
        match region {
            0 => Self::new(255, rem, 0),
            1 => Self::new(255 - rem, 255, 0),
            2 => Self::new(0, 255, rem),
            3 => Self::new(0, 255 - rem, 255),
            4 => Self::new(rem, 0, 255),
            _ => Self::new(255, 0, 255 - rem),
        }
    }
}

fn lerp_channel(from: u8, to: u8, amount: f32) -> u8 {
    (f32::from(from) + (f32::from(to) - f32::from(from)) * amount + 0.5).clamp(0.0, 255.0) as u8
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[repr(u8)]
pub enum LedMode {
    #[default]
    Solid = 0,
    Blinking = 1,
    Pulse = 2,
    Spinner = 3,
    Rainbow = 4,
    Wave = 5,
    CustomLeds = 6,
    Off = 7,
}

impl LedMode {
    pub const ALL: [Self; 8] = [
        Self::Solid,
        Self::Blinking,
        Self::Pulse,
        Self::Spinner,
        Self::Rainbow,
        Self::Wave,
        Self::CustomLeds,
        Self::Off,
    ];

    pub const BASE_MODES: [Self; 7] = [
        Self::Solid,
        Self::Blinking,
        Self::Pulse,
        Self::Spinner,
        Self::Rainbow,
        Self::Wave,
        Self::CustomLeds,
    ];

    pub fn from_u8(value: u8) -> Option<Self> {
        match value {
            0 => Some(Self::Solid),
            1 => Some(Self::Blinking),
            2 => Some(Self::Pulse),
            3 => Some(Self::Spinner),
            4 => Some(Self::Rainbow),
            5 => Some(Self::Wave),
            6 => Some(Self::CustomLeds),
            7 => Some(Self::Off),
            _ => None,
        }
    }

    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Solid => "Solid",
            Self::Blinking => "Blinking",
            Self::Pulse => "Pulse",
            Self::Spinner => "Spinner",
            Self::Rainbow => "Rainbow",
            Self::Wave => "Wave",
            Self::CustomLeds => "Per-LED Custom",
            Self::Off => "Off",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[repr(u8)]
pub enum LedSubMode {
    #[default]
    None = 0,
    SpinnerSingle = 1,
    SpinnerTail = 2,
    SpinnerFull = 3,
}

impl LedSubMode {
    pub const SPINNER_OPTIONS: [Self; 3] =
        [Self::SpinnerSingle, Self::SpinnerTail, Self::SpinnerFull];

    pub fn from_u8(value: u8) -> Option<Self> {
        match value {
            0 => Some(Self::None),
            1 => Some(Self::SpinnerSingle),
            2 => Some(Self::SpinnerTail),
            3 => Some(Self::SpinnerFull),
            _ => None,
        }
    }

    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::None => "None",
            Self::SpinnerSingle => "Single dot",
            Self::SpinnerTail => "Comet tail",
            Self::SpinnerFull => "Full ring",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum LedAction {
    Boot = 0,
    SensorError = 1,
    Calibration = 2,
    RunningUncal = 3,
    SensorOk = 4,
    CalLoaded = 5,
    CalLoadFail = 6,
    CalSaveOk = 7,
    CalFail = 8,
    BtnLeft = 9,
    BtnRight = 10,
    BtnCombo = 11,
    Wake = 12,
    Sleep = 13,
}

impl LedAction {
    pub const ALL: [Self; ACTION_COUNT] = [
        Self::Boot,
        Self::SensorError,
        Self::Calibration,
        Self::RunningUncal,
        Self::SensorOk,
        Self::CalLoaded,
        Self::CalLoadFail,
        Self::CalSaveOk,
        Self::CalFail,
        Self::BtnLeft,
        Self::BtnRight,
        Self::BtnCombo,
        Self::Wake,
        Self::Sleep,
    ];

    pub fn from_u8(value: u8) -> Option<Self> {
        Self::ALL.get(usize::from(value)).copied()
    }

    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Boot => "Boot",
            Self::SensorError => "Sensor error",
            Self::Calibration => "Calibrating",
            Self::RunningUncal => "Running (uncalibrated)",
            Self::SensorOk => "Sensors OK",
            Self::CalLoaded => "Calibration loaded",
            Self::CalLoadFail => "Calibration load failed",
            Self::CalSaveOk => "Calibration saved",
            Self::CalFail => "Calibration failed",
            Self::BtnLeft => "Left button press",
            Self::BtnRight => "Right button press",
            Self::BtnCombo => "Dual button combo",
            Self::Wake => "Wake from sleep",
            Self::Sleep => "Enter sleep",
        }
    }

    pub const fn category(self) -> &'static str {
        match self {
            Self::Boot | Self::SensorError | Self::Calibration | Self::RunningUncal => "State",
            Self::SensorOk
            | Self::CalLoaded
            | Self::CalLoadFail
            | Self::CalSaveOk
            | Self::CalFail => "Event",
            Self::BtnLeft | Self::BtnRight | Self::BtnCombo => "Button",
            Self::Wake | Self::Sleep => "Power",
        }
    }

    pub const fn is_one_shot(self) -> bool {
        matches!(
            self,
            Self::SensorOk
                | Self::CalLoaded
                | Self::CalLoadFail
                | Self::CalSaveOk
                | Self::CalFail
                | Self::BtnLeft
                | Self::BtnRight
                | Self::BtnCombo
        )
    }

    pub const fn is_power_transition(self) -> bool {
        matches!(self, Self::Wake | Self::Sleep)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct LedPixel {
    pub enabled: bool,
    pub color: Rgb,
    pub brightness: u8,
}

impl Default for LedPixel {
    fn default() -> Self {
        Self {
            enabled: true,
            color: Rgb::WHITE,
            brightness: 255,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ActionAnim {
    pub enabled: bool,
    pub mode: LedMode,
    pub submode: LedSubMode,
    pub clockwise: bool,
    pub color: Rgb,
    pub step1_ms: u16,
    pub step2_ms: u16,
    pub repeats: u8,
    /// 0 = inherit global brightness, 1..=255 = explicit override.
    pub brightness: u8,
}

impl ActionAnim {
    #[allow(clippy::too_many_arguments)]
    pub const fn new(
        enabled: bool,
        mode: LedMode,
        submode: LedSubMode,
        clockwise: bool,
        color_hex: u32,
        step1_ms: u16,
        step2_ms: u16,
        repeats: u8,
    ) -> Self {
        Self {
            enabled,
            mode,
            submode,
            clockwise,
            color: Rgb::from_hex_u32(color_hex),
            step1_ms,
            step2_ms,
            repeats,
            brightness: 0,
        }
    }

    pub fn sanitize(&mut self) {
        self.step1_ms = self.step1_ms.clamp(10, 5000);
        self.step2_ms = self.step2_ms.clamp(10, 5000);
        self.repeats = self.repeats.clamp(1, 20);
    }

    /// Exact one-shot duration in milliseconds matching firmware
    /// `action_to_animation()` step counts and timers.
    pub fn preview_duration_ms(self) -> u64 {
        let s1 = u64::from(self.step1_ms.max(10));
        let s2 = u64::from(self.step2_ms.max(10));
        let repeats = u64::from(self.repeats.max(1));
        let total = match self.mode {
            LedMode::Off | LedMode::Solid | LedMode::CustomLeds => 2 * s1,
            LedMode::Blinking => repeats * (s1 + s2),
            LedMode::Pulse => repeats * u64::from(pulse_duration_grid(s1 as u32)),
            LedMode::Spinner => repeats * NUM_LEDS as u64 * s1,
            LedMode::Rainbow | LedMode::Wave => repeats * 32 * s1,
        };
        total.max(1)
    }

    /// Exact one-shot duration in seconds (see [`Self::preview_duration_ms`]).
    pub fn preview_duration_s(self) -> f32 {
        self.preview_duration_ms() as f32 / 1000.0
    }

    /// Preview duration for a concrete action. Wake and Sleep are power
    /// transitions whose `step1_ms` is the fade duration (falling back to the
    /// config `fade_on_ms` / `fade_off_ms` only when `step1_ms == 0`, matching
    /// firmware `fade_on()` / `fade_off()`).
    pub fn action_preview_duration_ms(self, action: LedAction, config: &LedConfig) -> u64 {
        match action {
            LedAction::Wake => u64::from(if self.step1_ms != 0 {
                self.step1_ms
            } else {
                config.fade_on_ms
            })
            .max(1),
            LedAction::Sleep => u64::from(if self.step1_ms != 0 {
                self.step1_ms
            } else {
                config.fade_off_ms
            })
            .max(1),
            _ => self.preview_duration_ms(),
        }
    }

    pub fn action_preview_duration_s(self, action: LedAction, config: &LedConfig) -> f32 {
        self.action_preview_duration_ms(action, config) as f32 / 1000.0
    }
}

/// Matches firmware `pulse_duration_grid()`: minimum 40 ms, otherwise rounded
/// down to the 20 ms pulse tick grid.
fn pulse_duration_grid(requested_ms: u32) -> u32 {
    if requested_ms < 40 {
        40
    } else {
        (requested_ms / 20) * 20
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct LedConfig {
    pub enabled: bool,
    pub mode: LedMode,
    pub submode: LedSubMode,
    pub clockwise: bool,
    pub color: Rgb,
    pub color2: Rgb,
    pub brightness: u8,
    pub step1_ms: u16,
    pub step2_ms: u16,
    pub input_glow_enabled: bool,
    pub input_glow_color: Rgb,
    pub input_glow_min_brightness: u8,
    pub input_glow_max_brightness: u8,
    pub input_glow_sensitivity_pct: u16,
    pub input_glow_z_enabled: bool,
    pub input_glow_rz_enabled: bool,
    pub fade_on_ms: u16,
    pub fade_off_ms: u16,
    pub custom_leds_enabled: bool,
    pub pixels: [LedPixel; NUM_LEDS],
    pub actions: [ActionAnim; ACTION_COUNT],
}

impl Default for LedConfig {
    fn default() -> Self {
        Self::factory_default()
    }
}

impl LedConfig {
    /// Mirrors `LEDController::default_config()` in firmware.
    pub fn factory_default() -> Self {
        Self {
            enabled: true,
            mode: LedMode::Solid,
            submode: LedSubMode::None,
            clockwise: true,
            color: Rgb::from_hex_u32(0xFFFFFF),
            color2: Rgb::from_hex_u32(0x00FFFF),
            brightness: 40,
            step1_ms: 200,
            step2_ms: 200,
            input_glow_enabled: true,
            input_glow_color: Rgb::from_hex_u32(0x00FFFF),
            input_glow_min_brightness: 10,
            input_glow_max_brightness: 255,
            input_glow_sensitivity_pct: 100,
            input_glow_z_enabled: true,
            input_glow_rz_enabled: true,
            fade_on_ms: 1000,
            fade_off_ms: 2000,
            custom_leds_enabled: false,
            pixels: [LedPixel::default(); NUM_LEDS],
            actions: default_actions(),
        }
    }

    pub fn sanitize(&mut self) {
        self.step1_ms = self.step1_ms.clamp(10, 5000);
        self.step2_ms = self.step2_ms.clamp(10, 5000);
        if self.input_glow_min_brightness > self.input_glow_max_brightness {
            self.input_glow_min_brightness = self.input_glow_max_brightness;
        }
        self.input_glow_sensitivity_pct = self.input_glow_sensitivity_pct.clamp(10, 300);
        self.fade_on_ms = self.fade_on_ms.clamp(0, 10000);
        self.fade_off_ms = self.fade_off_ms.clamp(0, 10000);
        for action in &mut self.actions {
            action.sanitize();
        }
    }

    pub fn format_set_cmd(&self) -> String {
        format!(
            "LED SET {} {} {} {} {} {} {} {} {} {} {} {} {} {} {} {} {} {} {}\n",
            u8::from(self.enabled),
            self.mode.as_u8(),
            self.submode.as_u8(),
            u8::from(self.clockwise),
            self.color.to_hex_raw(),
            self.color2.to_hex_raw(),
            self.brightness,
            self.step1_ms,
            self.step2_ms,
            u8::from(self.input_glow_enabled),
            self.input_glow_color.to_hex_raw(),
            self.input_glow_min_brightness,
            self.input_glow_max_brightness,
            self.input_glow_sensitivity_pct,
            u8::from(self.input_glow_z_enabled),
            u8::from(self.input_glow_rz_enabled),
            self.fade_on_ms,
            self.fade_off_ms,
            u8::from(self.custom_leds_enabled),
        )
    }

    pub fn format_pix_cmd(&self, index: usize) -> String {
        let p = self.pixels[index.min(NUM_LEDS - 1)];
        format!(
            "LED PIX {} {} {} {}\n",
            index.min(NUM_LEDS - 1),
            u8::from(p.enabled),
            p.color.to_hex_raw(),
            p.brightness,
        )
    }

    pub fn format_act_cmd(&self, action: LedAction) -> String {
        let a = self.actions[usize::from(action.as_u8())];
        format!(
            "LED ACT {} {} {} {} {} {} {} {} {} {}\n",
            action.as_u8(),
            u8::from(a.enabled),
            a.mode.as_u8(),
            a.submode.as_u8(),
            u8::from(a.clockwise),
            a.color.to_hex_raw(),
            a.step1_ms,
            a.step2_ms,
            a.repeats,
            a.brightness,
        )
    }

    pub fn format_all_sync_cmds(&self) -> Vec<String> {
        let mut cmds = Vec::with_capacity(1 + NUM_LEDS + ACTION_COUNT);
        cmds.push(self.format_set_cmd());
        for i in 0..NUM_LEDS {
            cmds.push(self.format_pix_cmd(i));
        }
        for action in LedAction::ALL {
            cmds.push(self.format_act_cmd(action));
        }
        cmds
    }

    pub fn apply_cfg_fields(&mut self, fields: &LedCfgFields) {
        self.enabled = fields.enabled;
        self.mode = fields.mode;
        self.submode = fields.submode;
        self.clockwise = fields.clockwise;
        self.color = fields.color;
        self.color2 = fields.color2;
        self.brightness = fields.brightness;
        self.step1_ms = fields.step1_ms;
        self.step2_ms = fields.step2_ms;
        self.input_glow_enabled = fields.input_glow_enabled;
        self.input_glow_color = fields.input_glow_color;
        self.input_glow_min_brightness = fields.input_glow_min_brightness;
        self.input_glow_max_brightness = fields.input_glow_max_brightness;
        self.input_glow_sensitivity_pct = fields.input_glow_sensitivity_pct;
        self.input_glow_z_enabled = fields.input_glow_z_enabled;
        self.input_glow_rz_enabled = fields.input_glow_rz_enabled;
        self.fade_on_ms = fields.fade_on_ms;
        self.fade_off_ms = fields.fade_off_ms;
        self.custom_leds_enabled = fields.custom_leds_enabled;
        self.sanitize();
    }
}

pub fn format_all_pixels_cmd(enabled: bool, color: Rgb, brightness: u8) -> String {
    format!(
        "LED ALL {} {} {}\n",
        u8::from(enabled),
        color.to_hex_raw(),
        brightness,
    )
}

pub fn format_test_action_cmd(action: LedAction) -> String {
    format!("LED TEST {}\n", action.as_u8())
}

pub fn format_watch_cmd(enabled: bool) -> String {
    format!("LED WATCH {}\n", if enabled { "ON" } else { "OFF" })
}

pub fn format_preview_cmd(anim: ActionAnim) -> String {
    format!(
        "LED PREVIEW {} {} {} {} {} {} {} {}\n",
        anim.mode.as_u8(),
        anim.submode.as_u8(),
        u8::from(anim.clockwise),
        anim.color.to_hex_raw(),
        anim.step1_ms,
        anim.step2_ms,
        anim.repeats,
        anim.brightness,
    )
}

pub fn default_actions() -> [ActionAnim; ACTION_COUNT] {
    [
        ActionAnim::new(
            true,
            LedMode::Solid,
            LedSubMode::None,
            true,
            0xFFFF00,
            200,
            200,
            1,
        ), // Boot
        ActionAnim::new(
            true,
            LedMode::Spinner,
            LedSubMode::SpinnerFull,
            true,
            0xFF0000,
            100,
            100,
            1,
        ), // SensorError
        ActionAnim::new(
            true,
            LedMode::Spinner,
            LedSubMode::SpinnerFull,
            true,
            0x0000FF,
            100,
            100,
            1,
        ), // Calibration
        ActionAnim::new(
            true,
            LedMode::Solid,
            LedSubMode::None,
            true,
            0xFF6600,
            200,
            200,
            1,
        ), // RunningUncal
        ActionAnim::new(
            true,
            LedMode::Blinking,
            LedSubMode::None,
            true,
            0x00FF00,
            200,
            200,
            1,
        ), // SensorOk
        ActionAnim::new(
            true,
            LedMode::Blinking,
            LedSubMode::None,
            true,
            0x00FFFF,
            200,
            200,
            1,
        ), // CalLoaded
        ActionAnim::new(
            true,
            LedMode::Blinking,
            LedSubMode::None,
            true,
            0xFF00FF,
            200,
            200,
            2,
        ), // CalLoadFail
        ActionAnim::new(
            true,
            LedMode::Blinking,
            LedSubMode::None,
            true,
            0x00FF00,
            200,
            200,
            2,
        ), // CalSaveOk
        ActionAnim::new(
            true,
            LedMode::Blinking,
            LedSubMode::None,
            true,
            0xFF00FF,
            200,
            200,
            3,
        ), // CalFail
        ActionAnim::new(
            false,
            LedMode::Pulse,
            LedSubMode::None,
            true,
            0x00FFFF,
            240,
            20,
            1,
        ), // BtnLeft
        ActionAnim::new(
            false,
            LedMode::Pulse,
            LedSubMode::None,
            false,
            0xFF8800,
            240,
            20,
            1,
        ), // BtnRight
        ActionAnim::new(
            true,
            LedMode::Spinner,
            LedSubMode::SpinnerTail,
            true,
            0x0000FF,
            60,
            60,
            1,
        ), // BtnCombo
        ActionAnim::new(
            true,
            LedMode::Solid,
            LedSubMode::None,
            true,
            0xFFFFFF,
            1000,
            200,
            1,
        ), // Wake
        ActionAnim::new(
            true,
            LedMode::Off,
            LedSubMode::None,
            true,
            0x000000,
            2000,
            200,
            1,
        ), // Sleep
    ]
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LedInfo {
    pub version: u8,
    pub leds: u8,
    pub actions: u8,
    pub saved: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LedCfgFields {
    pub enabled: bool,
    pub mode: LedMode,
    pub submode: LedSubMode,
    pub clockwise: bool,
    pub color: Rgb,
    pub color2: Rgb,
    pub brightness: u8,
    pub step1_ms: u16,
    pub step2_ms: u16,
    pub input_glow_enabled: bool,
    pub input_glow_color: Rgb,
    pub input_glow_min_brightness: u8,
    pub input_glow_max_brightness: u8,
    pub input_glow_sensitivity_pct: u16,
    pub input_glow_z_enabled: bool,
    pub input_glow_rz_enabled: bool,
    pub fade_on_ms: u16,
    pub fade_off_ms: u16,
    pub custom_leds_enabled: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LedMessage {
    Info(LedInfo),
    Cfg(LedCfgFields),
    Pix { index: u8, pixel: LedPixel },
    Act { action_id: u8, anim: ActionAnim },
    Live([Rgb; NUM_LEDS]),
    End,
    Ok(String),
    Err(String),
}

/// Splits a protocol line on single spaces, rejecting leading, trailing and
/// repeated spaces (mirrors firmware `led_tokenize()`).
pub fn tokenize_single_spaces(line: &str) -> Option<Vec<&str>> {
    if line.is_empty() || line.starts_with(' ') || line.ends_with(' ') || line.contains("  ") {
        return None;
    }
    Some(line.split(' ').collect())
}

/// Strict boolean token: only `"0"` or `"1"`.
pub fn parse_bool_token(token: &str) -> Option<bool> {
    match token {
        "0" => Some(false),
        "1" => Some(true),
        _ => None,
    }
}

/// Strict unsigned decimal token: digits only and within `min..=max`.
pub fn parse_uint_token(token: &str, min: u32, max: u32) -> Option<u32> {
    if token.is_empty() || !token.bytes().all(|byte| byte.is_ascii_digit()) {
        return None;
    }
    let value = token.parse::<u32>().ok()?;
    (value >= min && value <= max).then_some(value)
}

/// Strict 1..=6 hexadecimal digit color token (no `#`/`0x` prefix).
pub fn parse_hex_token(token: &str) -> Option<Rgb> {
    if token.is_empty() || token.len() > 6 || !token.bytes().all(|byte| byte.is_ascii_hexdigit()) {
        return None;
    }
    let value = u32::from_str_radix(token, 16).ok()?;
    Some(Rgb::from_hex_u32(value))
}

fn parse_bool_field(token: &str) -> Option<bool> {
    parse_bool_token(token)
}

fn parse_uint8_field(token: &str, min: u32, max: u32) -> Option<u8> {
    parse_uint_token(token, min, max).map(|value| value as u8)
}

fn parse_uint16_field(token: &str, min: u32, max: u32) -> Option<u16> {
    parse_uint_token(token, min, max).map(|value| value as u16)
}

fn parse_info_body(body: &str) -> Option<LedInfo> {
    let parts = tokenize_single_spaces(body)?;
    if parts.len() != 4 {
        return None;
    }
    Some(LedInfo {
        version: parse_uint8_field(parts[0].strip_prefix("v=")?, 0, 255)?,
        leds: parse_uint8_field(parts[1].strip_prefix("leds=")?, 0, 255)?,
        actions: parse_uint8_field(parts[2].strip_prefix("actions=")?, 0, 255)?,
        saved: parse_bool_field(parts[3].strip_prefix("saved=")?)?,
    })
}

fn parse_cfg_body(body: &str) -> Option<LedCfgFields> {
    let parts = tokenize_single_spaces(body)?;
    if parts.len() != 19 {
        return None;
    }
    Some(LedCfgFields {
        enabled: parse_bool_field(parts[0])?,
        mode: LedMode::from_u8(parse_uint8_field(parts[1], 0, 7)?)?,
        submode: LedSubMode::from_u8(parse_uint8_field(parts[2], 0, 3)?)?,
        clockwise: parse_bool_field(parts[3])?,
        color: parse_hex_token(parts[4])?,
        color2: parse_hex_token(parts[5])?,
        brightness: parse_uint8_field(parts[6], 0, 255)?,
        step1_ms: parse_uint16_field(parts[7], 0, 5000)?,
        step2_ms: parse_uint16_field(parts[8], 0, 5000)?,
        input_glow_enabled: parse_bool_field(parts[9])?,
        input_glow_color: parse_hex_token(parts[10])?,
        input_glow_min_brightness: parse_uint8_field(parts[11], 0, 255)?,
        input_glow_max_brightness: parse_uint8_field(parts[12], 0, 255)?,
        input_glow_sensitivity_pct: parse_uint16_field(parts[13], 10, 300)?,
        input_glow_z_enabled: parse_bool_field(parts[14])?,
        input_glow_rz_enabled: parse_bool_field(parts[15])?,
        fade_on_ms: parse_uint16_field(parts[16], 0, 10000)?,
        fade_off_ms: parse_uint16_field(parts[17], 0, 10000)?,
        custom_leds_enabled: parse_bool_field(parts[18])?,
    })
}

fn parse_pix_body(body: &str) -> Option<(u8, LedPixel)> {
    let parts = tokenize_single_spaces(body)?;
    if parts.len() != 4 {
        return None;
    }
    Some((
        parse_uint8_field(parts[0], 0, (NUM_LEDS - 1) as u32)?,
        LedPixel {
            enabled: parse_bool_field(parts[1])?,
            color: parse_hex_token(parts[2])?,
            brightness: parse_uint8_field(parts[3], 0, 255)?,
        },
    ))
}

fn parse_act_body(body: &str) -> Option<(u8, ActionAnim)> {
    let parts = tokenize_single_spaces(body)?;
    if parts.len() != 10 {
        return None;
    }
    Some((
        parse_uint8_field(parts[0], 0, (ACTION_COUNT - 1) as u32)?,
        ActionAnim {
            enabled: parse_bool_field(parts[1])?,
            mode: LedMode::from_u8(parse_uint8_field(parts[2], 0, 7)?)?,
            submode: LedSubMode::from_u8(parse_uint8_field(parts[3], 0, 3)?)?,
            clockwise: parse_bool_field(parts[4])?,
            color: parse_hex_token(parts[5])?,
            step1_ms: parse_uint16_field(parts[6], 0, 5000)?,
            step2_ms: parse_uint16_field(parts[7], 0, 5000)?,
            repeats: parse_uint8_field(parts[8], 1, 20)?,
            brightness: parse_uint8_field(parts[9], 0, 255)?,
        },
    ))
}

fn parse_live_body(body: &str) -> Option<[Rgb; NUM_LEDS]> {
    let parts = tokenize_single_spaces(body)?;
    if parts.len() != NUM_LEDS {
        return None;
    }
    let mut colors = [Rgb::BLACK; NUM_LEDS];
    for (slot, token) in colors.iter_mut().zip(parts) {
        if token.len() != 6 || !token.bytes().all(|byte| byte.is_ascii_hexdigit()) {
            return None;
        }
        let value = u32::from_str_radix(token, 16).ok()?;
        *slot = Rgb::from_hex_u32(value);
    }
    Some(colors)
}

fn parse_ok_body(body: &str) -> Option<String> {
    let parts = tokenize_single_spaces(body)?;
    let valid = match parts.as_slice() {
        ["SET"]
        | ["ALL"]
        | ["SAVE"]
        | ["LOAD"]
        | ["RESET"]
        | ["FACTORY"]
        | ["PREVIEW"]
        | ["WATCH", "ON"]
        | ["WATCH", "OFF"] => true,
        ["PIX", index] => parse_uint_token(index, 0, (NUM_LEDS - 1) as u32).is_some(),
        ["ACT", id] => parse_uint_token(id, 0, (ACTION_COUNT - 1) as u32).is_some(),
        ["TEST", id] => parse_uint_token(id, 0, (ACTION_COUNT - 1) as u32).is_some(),
        _ => false,
    };
    valid.then(|| body.to_owned())
}

fn parse_err_body(body: &str) -> Option<String> {
    let parts = tokenize_single_spaces(body)?;
    if parts.len() != 1 {
        return None;
    }
    Some(body.to_owned())
}

/// Parses a `LED ...` response line from firmware. Returns `None` if the line
/// does not start with `LED `, or `Some(Err(...))` / `Some(LedMessage::...)`.
pub fn parse_led_line(line: &str) -> Option<LedMessage> {
    let line = line.trim_end_matches(['\r', '\n']);
    let rest = line.strip_prefix("LED ")?;

    if let Some(body) = rest.strip_prefix("INFO ") {
        return Some(match parse_info_body(body) {
            Some(info) => LedMessage::Info(info),
            None => LedMessage::Err("malformed LED INFO".to_owned()),
        });
    }

    if let Some(body) = rest.strip_prefix("CFG ") {
        return Some(match parse_cfg_body(body) {
            Some(fields) => LedMessage::Cfg(fields),
            None => LedMessage::Err("malformed LED CFG".to_owned()),
        });
    }

    if let Some(body) = rest.strip_prefix("PIX ") {
        return Some(match parse_pix_body(body) {
            Some((index, pixel)) => LedMessage::Pix { index, pixel },
            None => LedMessage::Err("malformed LED PIX".to_owned()),
        });
    }

    if let Some(body) = rest.strip_prefix("ACT ") {
        return Some(match parse_act_body(body) {
            Some((action_id, anim)) => LedMessage::Act { action_id, anim },
            None => LedMessage::Err("malformed LED ACT".to_owned()),
        });
    }

    if let Some(body) = rest.strip_prefix("LIVE ") {
        return Some(match parse_live_body(body) {
            Some(colors) => LedMessage::Live(colors),
            None => LedMessage::Err("malformed LED LIVE".to_owned()),
        });
    }

    if rest == "END" {
        return Some(LedMessage::End);
    }
    if let Some(body) = rest.strip_prefix("OK ") {
        return Some(match parse_ok_body(body) {
            Some(detail) => LedMessage::Ok(detail),
            None => LedMessage::Err("malformed LED OK".to_owned()),
        });
    }
    if let Some(body) = rest.strip_prefix("ERR ") {
        return Some(match parse_err_body(body) {
            Some(detail) => LedMessage::Err(detail),
            None => LedMessage::Err("malformed LED ERR".to_owned()),
        });
    }

    Some(LedMessage::Err(format!("unknown LED reply: {rest}")))
}

/// Normalized knob inputs for previewing reactive input glow.
#[derive(Debug, Clone, Copy, Default)]
pub struct PreviewInputs {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub rx: f32,
    pub ry: f32,
    pub rz: f32,
}

/// Computes the rendered RGB color of each LED D1..D8 at time `t_s`, matching
/// firmware logic closely so the UI ring gives an accurate live preview.
pub fn sample_ring_colors(
    config: &LedConfig,
    t_s: f64,
    inputs: PreviewInputs,
    override_anim: Option<(ActionAnim, f64)>,
) -> [Rgb; NUM_LEDS] {
    if let Some((anim, elapsed_s)) = override_anim {
        let bri = if anim.brightness == 0 {
            config.brightness
        } else {
            anim.brightness
        };
        // Action animations and previews normalize spinner NONE to FULL in
        // firmware `action_to_animation()`.
        let submode = if anim.mode == LedMode::Spinner && anim.submode == LedSubMode::None {
            LedSubMode::SpinnerFull
        } else {
            anim.submode
        };
        return sample_mode_colors(
            anim.mode,
            submode,
            anim.clockwise,
            anim.color,
            config.color2,
            bri,
            anim.step1_ms,
            anim.step2_ms,
            &config.pixels,
            elapsed_s,
        );
    }

    if !config.enabled {
        return [Rgb::BLACK; NUM_LEDS];
    }
    let use_custom = config.custom_leds_enabled || config.mode == LedMode::CustomLeds;
    let desired_mode = if use_custom {
        LedMode::CustomLeds
    } else {
        config.mode
    };
    if desired_mode == LedMode::Off {
        return [Rgb::BLACK; NUM_LEDS];
    }

    let glow_eligible =
        config.input_glow_enabled && matches!(desired_mode, LedMode::Solid | LedMode::CustomLeds);
    if glow_eligible {
        return sample_input_glow(config, inputs, use_custom);
    }
    if use_custom {
        return sample_custom_pixels(&config.pixels, config.brightness);
    }

    // Running base mode normalizes spinner NONE to SINGLE in firmware
    // `apply_running_mode()`, unlike action/preview animations.
    let submode = if desired_mode == LedMode::Spinner && config.submode == LedSubMode::None {
        LedSubMode::SpinnerSingle
    } else {
        config.submode
    };
    sample_mode_colors(
        desired_mode,
        submode,
        config.clockwise,
        config.color,
        config.color2,
        config.brightness,
        config.step1_ms,
        config.step2_ms,
        &config.pixels,
        t_s,
    )
}

/// True when an action can be shown in the local ring preview. Wake and Sleep
/// are power transitions: Sleep with mode OFF still fades to black, while a
/// disabled action is rejected by firmware.
pub fn action_preview_playable(action: LedAction, anim: ActionAnim) -> bool {
    anim.enabled && (action.is_power_transition() || anim.mode != LedMode::Off)
}

/// Renders an action preview in the ring, modelling Wake/Sleep fades exactly
/// like firmware `fade_on()` / `fade_off()` instead of sampling the action's
/// mode directly.
pub fn sample_action_preview_colors(
    config: &LedConfig,
    t_s: f64,
    inputs: PreviewInputs,
    action: LedAction,
    anim: ActionAnim,
    elapsed_s: f64,
) -> [Rgb; NUM_LEDS] {
    if !action.is_power_transition() {
        return sample_ring_colors(config, t_s, inputs, Some((anim, elapsed_s)));
    }
    if !anim.enabled {
        return [Rgb::BLACK; NUM_LEDS];
    }
    let duration_ms = anim.action_preview_duration_ms(action, config).max(1);
    let elapsed_ms = (elapsed_s.max(0.0) * 1000.0) as u64;
    let progress = (elapsed_ms as f64 / duration_ms as f64).clamp(0.0, 1.0) as f32;

    match action {
        LedAction::Wake => {
            // Firmware `fade_on()` skips the fade when the wake animation is
            // mode OFF and applies the running mode directly.
            if anim.mode == LedMode::Off {
                return sample_ring_colors(config, t_s, inputs, None);
            }
            let target = build_action_fade_target(config, anim);
            let mut out = [Rgb::BLACK; NUM_LEDS];
            for (i, slot) in out.iter_mut().enumerate() {
                *slot = Rgb::BLACK.lerp(target[i], progress);
            }
            out
        }
        LedAction::Sleep => {
            // Firmware `fade_off()` snapshots the currently displayed ring and
            // fades it to black. Reconstruct the running frame at preview start.
            let start_t = (t_s - elapsed_s).max(0.0);
            let start = sample_ring_colors(config, start_t, inputs, None);
            let mut out = [Rgb::BLACK; NUM_LEDS];
            for (i, slot) in out.iter_mut().enumerate() {
                *slot = start[i].lerp(Rgb::BLACK, progress);
            }
            out
        }
        _ => unreachable!(),
    }
}

/// Target frame used by firmware `build_anim_target_rgb()` for power fades.
fn build_action_fade_target(config: &LedConfig, anim: ActionAnim) -> [Rgb; NUM_LEDS] {
    let bri = if anim.brightness == 0 {
        config.brightness
    } else {
        anim.brightness
    };
    let mode = if anim.mode == LedMode::Blinking {
        LedMode::Solid
    } else {
        anim.mode
    };
    let submode = if mode == LedMode::Spinner && anim.submode == LedSubMode::None {
        LedSubMode::SpinnerFull
    } else {
        anim.submode
    };
    sample_mode_colors(
        mode,
        submode,
        anim.clockwise,
        anim.color,
        config.color2,
        bri,
        anim.step1_ms.max(10),
        anim.step2_ms.max(10),
        &config.pixels,
        0.0,
    )
}

fn sample_custom_pixels(pixels: &[LedPixel; NUM_LEDS], global_bri: u8) -> [Rgb; NUM_LEDS] {
    let mut out = [Rgb::BLACK; NUM_LEDS];
    for (i, slot) in out.iter_mut().enumerate() {
        let p = pixels[i];
        if p.enabled {
            let eff_bri = ((u16::from(p.brightness) * (u16::from(global_bri) + 1)) >> 8) as u8;
            *slot = p.color.scale(eff_bri);
        }
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn sample_mode_colors(
    mode: LedMode,
    submode: LedSubMode,
    clockwise: bool,
    color: Rgb,
    color2: Rgb,
    brightness: u8,
    step1_ms: u16,
    step2_ms: u16,
    pixels: &[LedPixel; NUM_LEDS],
    t_s: f64,
) -> [Rgb; NUM_LEDS] {
    let t_ms = (t_s.max(0.0) * 1000.0) as u64;
    let s1 = u64::from(step1_ms.max(10));
    let s2 = u64::from(step2_ms.max(10));

    match mode {
        LedMode::Off => [Rgb::BLACK; NUM_LEDS],
        LedMode::Solid => [color.scale(brightness); NUM_LEDS],
        LedMode::CustomLeds => sample_custom_pixels(pixels, brightness),
        LedMode::Blinking => {
            let cycle = s1 + s2;
            let on = (t_ms % cycle) < s1;
            if on {
                [color.scale(brightness); NUM_LEDS]
            } else {
                [Rgb::BLACK; NUM_LEDS]
            }
        }
        LedMode::Pulse => {
            let step_interval = 20u64;
            let dur = u64::from(pulse_duration_grid(step1_ms as u32));
            let steps = (dur / step_interval).max(2);
            let step = (t_ms / step_interval) % steps;
            let half = steps / 2;
            let factor = if step < half {
                0.1 + 0.9 * (step as f32 / half as f32)
            } else {
                1.0 - 0.9 * ((step - half) as f32 / (steps - half) as f32)
            };
            let pulsed = Rgb::new(
                (f32::from(color.r) * factor) as u8,
                (f32::from(color.g) * factor) as u8,
                (f32::from(color.b) * factor) as u8,
            );
            [pulsed.scale(brightness); NUM_LEDS]
        }
        LedMode::Spinner => {
            let step = (t_ms / s1) as usize % NUM_LEDS;
            let head = if clockwise {
                (NUM_LEDS - 1 + NUM_LEDS - step) % NUM_LEDS
            } else {
                step
            };
            let next_behind = |idx: usize| -> usize {
                if !clockwise {
                    (idx + NUM_LEDS - 1) % NUM_LEDS
                } else {
                    (idx + 1) % NUM_LEDS
                }
            };
            let mut out = [Rgb::BLACK; NUM_LEDS];
            match submode {
                LedSubMode::SpinnerFull => {
                    let dim = Rgb::new(color.r / 4, color.g / 4, color.b / 4).scale(brightness);
                    out = [dim; NUM_LEDS];
                }
                LedSubMode::SpinnerTail => {
                    let t1 = next_behind(head);
                    let t2 = next_behind(t1);
                    let t3 = next_behind(t2);
                    out[t1] = Rgb::new(color.r / 2, color.g / 2, color.b / 2).scale(brightness);
                    out[t2] = Rgb::new(color.r / 5, color.g / 5, color.b / 5).scale(brightness);
                    out[t3] = Rgb::new(color.r / 12, color.g / 12, color.b / 12).scale(brightness);
                }
                LedSubMode::None | LedSubMode::SpinnerSingle => {}
            }
            out[head] = color.scale(brightness);
            out
        }
        LedMode::Rainbow => {
            let step = (t_ms / s1) % 32;
            let base_hue = if clockwise {
                ((step * 48) % 1536) as u16
            } else {
                ((1536 - (step * 48) % 1536) % 1536) as u16
            };
            let mut out = [Rgb::BLACK; NUM_LEDS];
            for (i, slot) in out.iter_mut().enumerate() {
                let offset = ((i as u32 * 1536) / NUM_LEDS as u32) as u16;
                let hue = (base_hue + offset) % 1536;
                *slot = Rgb::hsv_1536(hue).scale(brightness);
            }
            out
        }
        LedMode::Wave => {
            let step = (t_ms / s1) % 32;
            let phase = step as f32 * (std::f32::consts::TAU / 32.0);
            let mut out = [Rgb::BLACK; NUM_LEDS];
            for (i, slot) in out.iter_mut().enumerate() {
                let angle = i as f32 * (std::f32::consts::TAU / NUM_LEDS as f32);
                let t = 0.5 + 0.5 * (angle + if clockwise { phase } else { -phase }).sin();
                *slot = color.lerp(color2, t).scale(brightness);
            }
            out
        }
    }
}

fn sample_input_glow(
    config: &LedConfig,
    inputs: PreviewInputs,
    use_custom_base: bool,
) -> [Rgb; NUM_LEDS] {
    let sens = f32::from(config.input_glow_sensitivity_pct) * 0.01;
    let sx = (inputs.x + inputs.ry) * sens;
    let sy = (inputs.y - inputs.rx) * sens;
    let sz = if config.input_glow_z_enabled {
        (inputs.z * sens).clamp(-1.0, 1.0)
    } else {
        0.0
    };
    let srz = if config.input_glow_rz_enabled {
        (inputs.rz * sens).clamp(-1.0, 1.0)
    } else {
        0.0
    };

    let mag = (sx * sx + sy * sy).sqrt().clamp(0.0, 1.0);
    let (dx, dy, strongest) = if mag > 0.0 {
        let dx = sx / mag;
        let dy = sy / mag;
        let mut best = 0.0f32;
        for &(lx, ly) in &LED_DIRECTIONS {
            let proj = dx * lx + dy * ly;
            if proj > best {
                best = proj;
            }
        }
        (dx, dy, if best < 0.001 { 1.0 } else { best })
    } else {
        (0.0, 0.0, 1.0)
    };

    let base_bri = if config.brightness > 0 {
        f32::from(config.brightness)
    } else {
        1.0
    };
    let min_scale = f32::from(config.input_glow_min_brightness) / base_bri;
    let z_scale = if sz < 0.0 {
        1.0 + sz * (1.0 - min_scale)
    } else {
        1.0 + sz
    };

    const RZ_CW: [usize; 4] = [3, 2, 1, 0];
    const RZ_CCW: [usize; 4] = [4, 5, 6, 7];
    let rz_leds = if srz < 0.0 { RZ_CW } else { RZ_CCW };
    let rz_fill = srz.abs().clamp(0.0, 1.0) * 4.0;

    let mut out = [Rgb::BLACK; NUM_LEDS];
    for (i, slot) in out.iter_mut().enumerate() {
        let (base_col, led_base_bri) = if use_custom_base {
            let p = config.pixels[i];
            if !p.enabled {
                (Rgb::BLACK, 0)
            } else {
                let eff =
                    ((u16::from(p.brightness) * (u16::from(config.brightness) + 1)) >> 8) as u8;
                (p.color, eff)
            }
        } else {
            (config.color, config.brightness)
        };

        let mut influence = if mag > 0.0 {
            let (lx, ly) = LED_DIRECTIONS[i];
            (mag * (dx * lx + dy * ly) / strongest).clamp(0.0, 1.0)
        } else {
            0.0
        };

        if config.input_glow_rz_enabled {
            for (idx, &led_idx) in rz_leds.iter().enumerate() {
                if led_idx == i {
                    let rz_inf = (rz_fill - idx as f32).clamp(0.0, 1.0);
                    if rz_inf > influence {
                        influence = rz_inf;
                    }
                    break;
                }
            }
        }

        let mut bri = lerp_channel(led_base_bri, config.input_glow_max_brightness, influence);
        if config.input_glow_z_enabled {
            let min_f = if use_custom_base && !config.pixels[i].enabled {
                0.0
            } else {
                f32::from(config.input_glow_min_brightness)
            };
            let max_f = f32::from(config.input_glow_max_brightness);
            bri = (f32::from(bri) * z_scale).clamp(min_f, max_f) as u8;
        }

        let mut color_inf = influence;
        if config.input_glow_z_enabled && sz != 0.0 {
            color_inf = color_inf.max(sz.abs().clamp(0.0, 1.0));
        }

        *slot = base_col.lerp(config.input_glow_color, color_inf).scale(bri);
    }
    out
}

/// Named lighting preset that can be applied in one click.
pub struct LedPreset {
    pub name: &'static str,
    pub apply: fn(&mut LedConfig),
}

pub const LED_PRESETS: [LedPreset; 8] = [
    LedPreset {
        name: "Classic White",
        apply: |cfg| {
            *cfg = LedConfig::factory_default();
        },
    },
    LedPreset {
        name: "CAD Cyan",
        apply: |cfg| {
            cfg.enabled = true;
            cfg.mode = LedMode::Solid;
            cfg.custom_leds_enabled = false;
            cfg.color = Rgb::from_hex_u32(0x00A8FF);
            cfg.color2 = Rgb::from_hex_u32(0x00FFE5);
            cfg.brightness = 90;
            cfg.input_glow_enabled = true;
            cfg.input_glow_color = Rgb::from_hex_u32(0x00FFFF);
            cfg.input_glow_min_brightness = 20;
            cfg.input_glow_max_brightness = 255;
            cfg.actions[usize::from(LedAction::BtnLeft.as_u8())] = ActionAnim::new(
                true,
                LedMode::Pulse,
                LedSubMode::None,
                true,
                0x00FFFF,
                180,
                20,
                1,
            );
            cfg.actions[usize::from(LedAction::BtnRight.as_u8())] = ActionAnim::new(
                true,
                LedMode::Pulse,
                LedSubMode::None,
                false,
                0xFFFFFF,
                180,
                20,
                1,
            );
        },
    },
    LedPreset {
        name: "Cyberpunk Ring",
        apply: |cfg| {
            cfg.enabled = true;
            cfg.mode = LedMode::CustomLeds;
            cfg.custom_leds_enabled = true;
            cfg.brightness = 140;
            cfg.input_glow_enabled = true;
            cfg.input_glow_color = Rgb::from_hex_u32(0xFFE600);
            let colors = [
                0xFF00AA, 0xCC00FF, 0x6600FF, 0x0088FF, 0x00FFEE, 0x00FFAA, 0x6600FF, 0xFF0066,
            ];
            for (i, c) in colors.into_iter().enumerate() {
                cfg.pixels[i] = LedPixel {
                    enabled: true,
                    color: Rgb::from_hex_u32(c),
                    brightness: 255,
                };
            }
        },
    },
    LedPreset {
        name: "Rainbow Flow",
        apply: |cfg| {
            cfg.enabled = true;
            cfg.mode = LedMode::Rainbow;
            cfg.custom_leds_enabled = false;
            cfg.clockwise = true;
            cfg.step1_ms = 60;
            cfg.brightness = 120;
            cfg.input_glow_enabled = false;
        },
    },
    LedPreset {
        name: "Aurora Wave",
        apply: |cfg| {
            cfg.enabled = true;
            cfg.mode = LedMode::Wave;
            cfg.custom_leds_enabled = false;
            cfg.clockwise = true;
            cfg.color = Rgb::from_hex_u32(0x00FFB3);
            cfg.color2 = Rgb::from_hex_u32(0x4A00FF);
            cfg.step1_ms = 75;
            cfg.brightness = 110;
            cfg.input_glow_enabled = false;
        },
    },
    LedPreset {
        name: "Warm Desk",
        apply: |cfg| {
            cfg.enabled = true;
            cfg.mode = LedMode::Solid;
            cfg.custom_leds_enabled = false;
            cfg.color = Rgb::from_hex_u32(0xFF9933);
            cfg.color2 = Rgb::from_hex_u32(0xFFD27F);
            cfg.brightness = 55;
            cfg.input_glow_enabled = true;
            cfg.input_glow_color = Rgb::from_hex_u32(0xFFE5B4);
            cfg.input_glow_min_brightness = 15;
            cfg.input_glow_max_brightness = 200;
        },
    },
    LedPreset {
        name: "Radar Spinner",
        apply: |cfg| {
            cfg.enabled = true;
            cfg.mode = LedMode::Spinner;
            cfg.submode = LedSubMode::SpinnerTail;
            cfg.custom_leds_enabled = false;
            cfg.clockwise = true;
            cfg.color = Rgb::from_hex_u32(0x00FF66);
            cfg.step1_ms = 90;
            cfg.brightness = 100;
            cfg.input_glow_enabled = false;
        },
    },
    LedPreset {
        name: "Stealth Off",
        apply: |cfg| {
            cfg.enabled = false;
            cfg.brightness = 0;
        },
    },
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rgb_hex_round_trip() {
        let c = Rgb::from_hex_str("#1A2b3C").expect("valid hex");
        assert_eq!(c, Rgb::new(0x1A, 0x2B, 0x3C));
        assert_eq!(c.to_hex_string(), "#1A2B3C");
        assert_eq!(c.to_hex_raw(), "1A2B3C");
        assert_eq!(Rgb::from_hex_str("0xFF00AA"), Some(Rgb::new(0xFF, 0, 0xAA)));
        assert_eq!(Rgb::from_hex_str("12345"), None);
        assert_eq!(Rgb::from_hex_str("ZZZZZZ"), None);
    }

    #[test]
    fn set_cmd_round_trips_through_parser() {
        let mut cfg = LedConfig::factory_default();
        cfg.mode = LedMode::Wave;
        cfg.submode = LedSubMode::SpinnerTail;
        cfg.clockwise = false;
        cfg.color = Rgb::new(10, 20, 30);
        cfg.color2 = Rgb::new(200, 150, 100);
        cfg.brightness = 123;
        cfg.step1_ms = 77;
        cfg.step2_ms = 333;
        cfg.input_glow_sensitivity_pct = 175;
        cfg.input_glow_z_enabled = false;
        cfg.fade_on_ms = 450;
        cfg.fade_off_ms = 900;
        cfg.custom_leds_enabled = true;

        let line = cfg.format_set_cmd().replace("LED SET ", "LED CFG ");
        let Some(LedMessage::Cfg(parsed)) = parse_led_line(&line) else {
            panic!("expected LedMessage::Cfg from {line}");
        };
        let mut cfg2 = LedConfig::factory_default();
        cfg2.apply_cfg_fields(&parsed);
        assert_eq!(cfg.mode, cfg2.mode);
        assert_eq!(cfg.submode, cfg2.submode);
        assert_eq!(cfg.clockwise, cfg2.clockwise);
        assert_eq!(cfg.color, cfg2.color);
        assert_eq!(cfg.color2, cfg2.color2);
        assert_eq!(cfg.brightness, cfg2.brightness);
        assert_eq!(cfg.step1_ms, cfg2.step1_ms);
        assert_eq!(cfg.step2_ms, cfg2.step2_ms);
        assert_eq!(
            cfg.input_glow_sensitivity_pct,
            cfg2.input_glow_sensitivity_pct
        );
        assert_eq!(cfg.input_glow_z_enabled, cfg2.input_glow_z_enabled);
        assert_eq!(cfg.fade_on_ms, cfg2.fade_on_ms);
        assert_eq!(cfg.fade_off_ms, cfg2.fade_off_ms);
        assert_eq!(cfg.custom_leds_enabled, cfg2.custom_leds_enabled);
    }

    #[test]
    fn pix_and_act_cmds_parse_back() {
        let mut cfg = LedConfig::factory_default();
        cfg.pixels[5] = LedPixel {
            enabled: false,
            color: Rgb::new(0x12, 0x34, 0x56),
            brightness: 180,
        };
        let pix_line = cfg.format_pix_cmd(5);
        assert_eq!(
            parse_led_line(&pix_line),
            Some(LedMessage::Pix {
                index: 5,
                pixel: cfg.pixels[5]
            })
        );

        let act_line = cfg.format_act_cmd(LedAction::BtnLeft);
        assert_eq!(
            parse_led_line(&act_line),
            Some(LedMessage::Act {
                action_id: LedAction::BtnLeft.as_u8(),
                anim: cfg.actions[usize::from(LedAction::BtnLeft.as_u8())],
            })
        );
    }

    #[test]
    fn info_ok_err_end_parse_correctly() {
        assert_eq!(
            parse_led_line("LED INFO v=1 leds=8 actions=14 saved=1"),
            Some(LedMessage::Info(LedInfo {
                version: 1,
                leds: 8,
                actions: 14,
                saved: true,
            }))
        );
        assert_eq!(parse_led_line("LED END"), Some(LedMessage::End));
        assert_eq!(
            parse_led_line("LED OK SAVE"),
            Some(LedMessage::Ok("SAVE".to_owned()))
        );
        assert_eq!(
            parse_led_line("LED OK PIX 3"),
            Some(LedMessage::Ok("PIX 3".to_owned()))
        );
        assert_eq!(
            parse_led_line("LED OK ACT 11"),
            Some(LedMessage::Ok("ACT 11".to_owned()))
        );
        assert_eq!(
            parse_led_line("LED OK TEST 13"),
            Some(LedMessage::Ok("TEST 13".to_owned()))
        );
        assert_eq!(
            parse_led_line("LED OK WATCH ON"),
            Some(LedMessage::Ok("WATCH ON".to_owned()))
        );
        assert!(matches!(
            parse_led_line("LED OK ACT 14"),
            Some(LedMessage::Err(_))
        ));
        assert!(matches!(
            parse_led_line("LED OK PIX 8"),
            Some(LedMessage::Err(_))
        ));
        assert_eq!(
            parse_led_line("LED ERR bad_cmd"),
            Some(LedMessage::Err("bad_cmd".to_owned()))
        );
        assert_eq!(parse_led_line("Raw Sensor Data: 1,2,3"), None);
    }

    #[test]
    fn preview_renders_expected_colors() {
        let mut cfg = LedConfig::factory_default();
        cfg.enabled = false;
        assert_eq!(
            sample_ring_colors(&cfg, 0.0, PreviewInputs::default(), None),
            [Rgb::BLACK; NUM_LEDS]
        );

        cfg.enabled = true;
        cfg.input_glow_enabled = false;
        cfg.color = Rgb::new(255, 0, 0);
        cfg.brightness = 255;
        let solid = sample_ring_colors(&cfg, 0.0, PreviewInputs::default(), None);
        assert_eq!(solid[0], Rgb::new(255, 0, 0));

        cfg.mode = LedMode::Rainbow;
        let rainbow = sample_ring_colors(&cfg, 0.0, PreviewInputs::default(), None);
        assert_ne!(rainbow[0], rainbow[4]);
    }

    #[test]
    fn watch_command_and_live_pixels_parse() {
        assert_eq!(format_watch_cmd(true), "LED WATCH ON\n");
        assert_eq!(format_watch_cmd(false), "LED WATCH OFF\n");

        let line = "LED LIVE 010203 102030 000000 FFFFFF A1B2C3 112233 445566 778899";
        let Some(LedMessage::Live(colors)) = parse_led_line(line) else {
            panic!("expected Live message");
        };
        assert_eq!(colors[0], Rgb::new(1, 2, 3));
        assert_eq!(colors[3], Rgb::WHITE);
        assert_eq!(colors[7], Rgb::new(0x77, 0x88, 0x99));

        assert!(matches!(
            parse_led_line("LED LIVE 010203 102030"),
            Some(LedMessage::Err(_))
        ));
        assert!(matches!(
            parse_led_line("LED LIVE 01023 102030 000000 FFFFFF A1B2C3 112233 445566 778899"),
            Some(LedMessage::Err(_))
        ));
        assert!(matches!(
            parse_led_line("LED LIVE GG0203 102030 000000 FFFFFF A1B2C3 112233 445566 778899"),
            Some(LedMessage::Err(_))
        ));
        assert!(matches!(
            parse_led_line("LED LIVE 010203  102030 000000 FFFFFF A1B2C3 112233 445566 778899"),
            Some(LedMessage::Err(_))
        ));
    }

    #[test]
    fn strict_parser_rejects_malformed_replies() {
        // Booleans must be exactly 0 or 1.
        assert!(matches!(
            parse_led_line("LED PIX 0 2 FFFFFF 255"),
            Some(LedMessage::Err(_))
        ));
        // Hex must be 1..=6 raw hex digits without prefixes.
        assert!(matches!(
            parse_led_line("LED PIX 0 1 #FFFFFF 255"),
            Some(LedMessage::Err(_))
        ));
        // Index out of range.
        assert!(matches!(
            parse_led_line("LED PIX 8 1 FFFFFF 255"),
            Some(LedMessage::Err(_))
        ));
        // Repeats must be 1..=20.
        assert!(matches!(
            parse_led_line("LED ACT 0 1 0 0 1 FFFFFF 200 200 0 0"),
            Some(LedMessage::Err(_))
        ));
        assert!(matches!(
            parse_led_line("LED ACT 0 1 0 0 1 FFFFFF 200 200 21 0"),
            Some(LedMessage::Err(_))
        ));
        // Double spaces and extra tokens are rejected.
        assert!(matches!(
            parse_led_line("LED INFO v=1  leds=8 actions=14 saved=1"),
            Some(LedMessage::Err(_))
        ));
        assert!(matches!(
            parse_led_line("LED INFO v=1 leds=8 actions=14 saved=1 extra"),
            Some(LedMessage::Err(_))
        ));
        // Glow sensitivity range.
        let mut cfg = LedConfig::factory_default();
        cfg.input_glow_sensitivity_pct = 9;
        let line = cfg.format_set_cmd().replace("LED SET ", "LED CFG ");
        assert!(matches!(parse_led_line(&line), Some(LedMessage::Err(_))));
    }

    #[test]
    fn preview_duration_matches_firmware_step_counts() {
        let base = ActionAnim::new(
            true,
            LedMode::Solid,
            LedSubMode::None,
            true,
            0xFFFFFF,
            200,
            200,
            1,
        );
        assert_eq!(base.preview_duration_ms(), 400);
        assert_eq!(base.preview_duration_s(), 0.4);

        let mut solid = base;
        solid.repeats = 5; // Solid/custom/off ignore repeats in firmware.
        assert_eq!(solid.preview_duration_ms(), 400);

        let mut blinking = base;
        blinking.mode = LedMode::Blinking;
        blinking.step1_ms = 200;
        blinking.step2_ms = 150;
        blinking.repeats = 2;
        assert_eq!(blinking.preview_duration_ms(), 700);

        let mut pulse = base;
        pulse.mode = LedMode::Pulse;
        pulse.step1_ms = 219; // Rounded down to the 20 ms grid: 200 ms.
        pulse.repeats = 2;
        assert_eq!(pulse.preview_duration_ms(), 400);
        pulse.step1_ms = 39; // Minimum pulse duration: 40 ms.
        pulse.repeats = 1;
        assert_eq!(pulse.preview_duration_ms(), 40);
        pulse.step1_ms = 59; // Rounds down to 40 ms.
        assert_eq!(pulse.preview_duration_ms(), 40);

        let mut spinner = base;
        spinner.mode = LedMode::Spinner;
        spinner.step1_ms = 100;
        spinner.repeats = 2;
        assert_eq!(spinner.preview_duration_ms(), 1600);

        let mut wave = base;
        wave.mode = LedMode::Wave;
        wave.step1_ms = 75;
        assert_eq!(wave.preview_duration_ms(), 2400);

        let mut rainbow = base;
        rainbow.mode = LedMode::Rainbow;
        rainbow.step1_ms = 60;
        assert_eq!(rainbow.preview_duration_ms(), 1920);

        let mut custom = base;
        custom.mode = LedMode::CustomLeds;
        assert_eq!(custom.preview_duration_ms(), 400);

        let mut off = base;
        off.mode = LedMode::Off;
        assert_eq!(off.preview_duration_ms(), 400);
    }

    #[test]
    fn power_action_preview_duration_uses_action_fade_and_config_fallback() {
        let mut cfg = LedConfig::factory_default();
        cfg.fade_on_ms = 700;
        cfg.fade_off_ms = 900;
        cfg.input_glow_enabled = false;
        cfg.enabled = true;
        cfg.mode = LedMode::Solid;
        cfg.color = Rgb::WHITE;
        cfg.brightness = 255;

        let mut anim = ActionAnim::new(
            true,
            LedMode::Solid,
            LedSubMode::None,
            true,
            0xFFFFFF,
            1200,
            200,
            1,
        );
        assert_eq!(anim.action_preview_duration_ms(LedAction::Wake, &cfg), 1200);
        assert_eq!(anim.action_preview_duration_s(LedAction::Wake, &cfg), 1.2);
        assert_eq!(
            anim.action_preview_duration_ms(LedAction::Sleep, &cfg),
            1200
        );

        anim.step1_ms = 0;
        assert_eq!(anim.action_preview_duration_ms(LedAction::Wake, &cfg), 700);
        assert_eq!(anim.action_preview_duration_ms(LedAction::Sleep, &cfg), 900);
        // Non-power actions keep the regular one-shot preview duration.
        assert_eq!(
            anim.action_preview_duration_ms(LedAction::Boot, &cfg),
            anim.preview_duration_ms()
        );
    }

    #[test]
    fn power_action_preview_models_wake_and_sleep_fades() {
        let mut cfg = LedConfig::factory_default();
        cfg.input_glow_enabled = false;
        cfg.enabled = true;
        cfg.mode = LedMode::Solid;
        cfg.color = Rgb::from_hex_u32(0xFFFFFF);
        cfg.brightness = 255;
        let inputs = PreviewInputs::default();

        let mut wake = ActionAnim::new(
            true,
            LedMode::Solid,
            LedSubMode::None,
            true,
            0xFFFFFF,
            1000,
            200,
            1,
        );
        let at = |elapsed: f64| {
            sample_action_preview_colors(&cfg, elapsed, inputs, LedAction::Wake, wake, elapsed)
        };
        assert_eq!(at(0.0), [Rgb::BLACK; NUM_LEDS]);
        assert_eq!(at(0.5), [Rgb::new(128, 128, 128); NUM_LEDS]);
        assert_eq!(at(1.0), [Rgb::WHITE; NUM_LEDS]);

        // Default Sleep action is enabled with mode OFF and still fades out.
        let mut sleep = ActionAnim::new(
            true,
            LedMode::Off,
            LedSubMode::None,
            true,
            0x000000,
            1000,
            200,
            1,
        );
        assert!(action_preview_playable(LedAction::Sleep, sleep));
        let at = |elapsed: f64| {
            sample_action_preview_colors(&cfg, elapsed, inputs, LedAction::Sleep, sleep, elapsed)
        };
        assert_eq!(at(0.0), [Rgb::WHITE; NUM_LEDS]);
        assert_eq!(at(0.5), [Rgb::new(128, 128, 128); NUM_LEDS]);
        assert_eq!(at(1.0), [Rgb::BLACK; NUM_LEDS]);

        // Disabled actions and non-power OFF actions cannot be previewed.
        wake.enabled = false;
        assert!(!action_preview_playable(LedAction::Wake, wake));
        walk_mode_off_preview_check(&cfg, inputs);
        sleep.enabled = false;
        assert!(!action_preview_playable(LedAction::Sleep, sleep));
    }

    fn walk_mode_off_preview_check(cfg: &LedConfig, inputs: PreviewInputs) {
        let off = ActionAnim::new(
            true,
            LedMode::Off,
            LedSubMode::None,
            true,
            0x000000,
            500,
            500,
            1,
        );
        assert!(!action_preview_playable(LedAction::Boot, off));
        // Wake with mode OFF applies the running mode instead of fading.
        let wake = ActionAnim::new(
            true,
            LedMode::Off,
            LedSubMode::None,
            true,
            0x000000,
            500,
            500,
            1,
        );
        assert!(action_preview_playable(LedAction::Wake, wake));
        assert_eq!(
            sample_action_preview_colors(cfg, 0.0, inputs, LedAction::Wake, wake, 0.25),
            [Rgb::WHITE; NUM_LEDS]
        );
    }

    #[test]
    fn spinner_none_and_blinking_phases_match_hardware() {
        let mut cfg = LedConfig::factory_default();
        cfg.input_glow_enabled = false;
        cfg.brightness = 255;
        cfg.mode = LedMode::Spinner;
        cfg.submode = LedSubMode::None;
        cfg.clockwise = true;
        cfg.color = Rgb::new(200, 0, 0);

        // Running base spinner NONE behaves as SPINNER_SINGLE: only head lit.
        let base = sample_ring_colors(&cfg, 0.0, PreviewInputs::default(), None);
        assert_eq!(base[7], Rgb::new(200, 0, 0));
        assert_eq!(base[0], Rgb::BLACK);
        assert_eq!(base[6], Rgb::BLACK);

        // Action/preview spinner NONE becomes SPINNER_FULL: dim ring + head.
        let mut anim = ActionAnim::new(
            true,
            LedMode::Spinner,
            LedSubMode::None,
            true,
            0xC80000,
            100,
            100,
            1,
        );
        anim.brightness = 0;
        let preview = sample_ring_colors(&cfg, 0.0, PreviewInputs::default(), Some((anim, 0.0)));
        assert_eq!(preview[7], Rgb::new(200, 0, 0));
        assert_eq!(preview[0], Rgb::new(50, 0, 0));

        // Blinking one-shot OFF phase renders black.
        cfg.mode = LedMode::Blinking;
        cfg.submode = LedSubMode::None;
        cfg.step1_ms = 200;
        cfg.step2_ms = 200;
        let mut blink = ActionAnim::new(
            true,
            LedMode::Blinking,
            LedSubMode::None,
            true,
            0xC80000,
            200,
            200,
            1,
        );
        blink.brightness = 0;
        let on = sample_ring_colors(&cfg, 0.0, PreviewInputs::default(), Some((blink, 0.1)));
        let off = sample_ring_colors(&cfg, 0.0, PreviewInputs::default(), Some((blink, 0.3)));
        assert_eq!(on[0], Rgb::new(200, 0, 0));
        assert_eq!(off, [Rgb::BLACK; NUM_LEDS]);
    }
}
