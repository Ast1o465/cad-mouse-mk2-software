//! HID protocol definitions for CAD Mouse MK2.
//!
//! Report layout follows `firmware/lib/hid_controller/hid_controller.cpp`.
//! `hidapi` returns the numbered report ID as the first byte of each input
//! report on Windows, so all parsers in this module expect that byte to be
//! present.

use thiserror::Error;

/// 6 axes, each a signed 16-bit little-endian integer: X, Y, Z, RX, RY, RZ.
pub const REPORT_ID_AXES: u8 = 0x01;
/// Two button bits followed by padding.
pub const REPORT_ID_BUTTONS: u8 = 0x03;

/// Positive logical limit used by the current firmware (`AXIS_LIMIT`).
pub const AXIS_LIMIT: i16 = 350;

/// Axis names in HID report order.
pub const AXIS_NAMES: [&str; 6] = ["X", "Y", "Z", "RX", "RY", "RZ"];

/// HID Generic Desktop usage page.
pub const USAGE_PAGE_GENERIC_DESKTOP: u16 = 0x0001;
/// HID Generic Desktop `Multi-axis Controller` usage.
pub const USAGE_MULTI_AXIS_CONTROLLER: u16 = 0x0008;

/// Payload size of report `0x01` in bytes (six 16-bit axes).
pub const AXES_PAYLOAD_LEN: usize = 12;
/// Minimum payload size of report `0x03` in bytes (button bits plus padding).
///
/// The firmware source descriptor declares two payload bytes, while devices
/// running the current build expose one payload byte. Both are accepted; only
/// the low two bits of the first payload byte carry button state.
pub const BUTTONS_MIN_PAYLOAD_LEN: usize = 1;

/// Six-axis HID report, in raw HID units (`[-AXIS_LIMIT, +AXIS_LIMIT]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AxesReport {
    /// Axis values in report order: X, Y, Z, RX, RY, RZ.
    pub values: [i16; 6],
}

impl AxesReport {
    /// Returns the six values in report order.
    pub fn values(&self) -> [i16; 6] {
        self.values
    }

    /// Returns the value for one axis index (`0..6`).
    pub fn axis(&self, index: usize) -> Option<i16> {
        self.values.get(index).copied()
    }

    /// Returns the six values normalized to `[-1.0, 1.0]` using [`AXIS_LIMIT`].
    pub fn normalized(&self) -> [f32; 6] {
        let limit = f32::from(AXIS_LIMIT);
        self.values
            .map(|value| (f32::from(value) / limit).clamp(-1.0, 1.0))
    }
}

/// Two-button HID report. Bits `0` and `1` are the left and right buttons.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ButtonsReport {
    /// Raw button bits, masked to the two defined buttons.
    pub bits: u8,
}

impl ButtonsReport {
    /// Number of button bits defined by the report descriptor.
    pub const MASK: u8 = 0x03;

    /// Creates a button report from raw bits, ignoring padding bits.
    pub fn from_bits(bits: u8) -> Self {
        Self {
            bits: bits & Self::MASK,
        }
    }

    /// Left button state (bit 0).
    pub fn left(&self) -> bool {
        self.bits & 0x01 != 0
    }

    /// Right button state (bit 1).
    pub fn right(&self) -> bool {
        self.bits & 0x02 != 0
    }
}

/// Parsed input report from the mouse.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParsedReport {
    Axes(AxesReport),
    Buttons(ButtonsReport),
}

/// Error returned when an input report cannot be parsed.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum ReportError {
    #[error("empty HID report")]
    Empty,
    #[error("unsupported HID report ID 0x{0:02X}")]
    UnknownId(u8),
    #[error("HID report 0x{id:02X} is too short: expected at least {expected} bytes, got {actual}")]
    TooShort {
        id: u8,
        expected: usize,
        actual: usize,
    },
}

/// Parses one HID input report returned by `hidapi` (report ID included).
///
/// Trailing bytes beyond the defined payload are ignored so devices with
/// different padding lengths keep working.
pub fn parse_report(report: &[u8]) -> Result<ParsedReport, ReportError> {
    let Some(&id) = report.first() else {
        return Err(ReportError::Empty);
    };

    match id {
        REPORT_ID_AXES => parse_axes_payload(&report[1..]).map(ParsedReport::Axes),
        REPORT_ID_BUTTONS => parse_buttons_payload(&report[1..]).map(ParsedReport::Buttons),
        other => Err(ReportError::UnknownId(other)),
    }
}

/// Parses the payload (without report ID) of report `0x01`.
pub fn parse_axes_payload(payload: &[u8]) -> Result<AxesReport, ReportError> {
    if payload.len() < AXES_PAYLOAD_LEN {
        return Err(ReportError::TooShort {
            id: REPORT_ID_AXES,
            expected: AXES_PAYLOAD_LEN + 1,
            actual: payload.len() + 1,
        });
    }

    let mut values = [0i16; 6];
    for (index, value) in values.iter_mut().enumerate() {
        let offset = index * 2;
        *value = i16::from_le_bytes([payload[offset], payload[offset + 1]]);
    }
    Ok(AxesReport { values })
}

/// Parses the payload (without report ID) of report `0x03`.
pub fn parse_buttons_payload(payload: &[u8]) -> Result<ButtonsReport, ReportError> {
    if payload.len() < BUTTONS_MIN_PAYLOAD_LEN {
        return Err(ReportError::TooShort {
            id: REPORT_ID_BUTTONS,
            expected: BUTTONS_MIN_PAYLOAD_LEN + 1,
            actual: payload.len() + 1,
        });
    }
    Ok(ButtonsReport::from_bits(payload[0]))
}

/// Encodes report `0x01` (report ID included) from six axis values.
///
/// Used by tests and by the studio's built-in simulation mode.
pub fn encode_axes_report(values: [i16; 6]) -> [u8; AXES_PAYLOAD_LEN + 1] {
    let mut report = [0u8; AXES_PAYLOAD_LEN + 1];
    report[0] = REPORT_ID_AXES;
    for (index, value) in values.into_iter().enumerate() {
        let bytes = value.to_le_bytes();
        report[1 + index * 2] = bytes[0];
        report[2 + index * 2] = bytes[1];
    }
    report
}

/// Encodes report `0x03` (report ID included) with the two button bits.
pub fn encode_buttons_report(bits: u8) -> [u8; 2] {
    [REPORT_ID_BUTTONS, bits & ButtonsReport::MASK]
}

/// Report IDs advertised by a HID report descriptor.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct ReportDescriptorInfo {
    /// Report IDs found in global `Report ID` items, in descriptor order.
    pub report_ids: Vec<u8>,
}

impl ReportDescriptorInfo {
    /// Returns true if the descriptor defines the given report ID.
    pub fn has_report_id(&self, id: u8) -> bool {
        self.report_ids.contains(&id)
    }

    /// Returns true if the descriptor defines the CAD Mouse MK2 axes and
    /// buttons report IDs.
    pub fn supports_cad_mouse(&self) -> bool {
        self.has_report_id(REPORT_ID_AXES) && self.has_report_id(REPORT_ID_BUTTONS)
    }
}

/// Extracts global `Report ID` items from a HID report descriptor.
///
/// The parser walks descriptor items using their size field and ignores
/// malformed/truncated trailing bytes. This avoids matching a `0x85` byte that
/// happens to appear inside another item's data.
pub fn parse_report_descriptor(descriptor: &[u8]) -> ReportDescriptorInfo {
    let mut report_ids = Vec::new();
    let mut offset = 0usize;

    while offset < descriptor.len() {
        let prefix = descriptor[offset];
        offset += 1;

        let size_code = prefix & 0x03;
        let size = match size_code {
            3 => 4,
            other => usize::from(other),
        };
        let item_type = (prefix >> 2) & 0x03;
        let tag = (prefix >> 4) & 0x0F;

        if offset + size > descriptor.len() {
            break;
        }

        // Type 1 is Global; tag 8 is Report ID.
        if item_type == 1 && tag == 8 && size >= 1 {
            let mut value = 0u32;
            for (index, byte) in descriptor[offset..offset + size].iter().enumerate() {
                value |= u32::from(*byte) << (8 * index);
            }
            report_ids.push(value as u8);
        }

        offset += size;
    }

    ReportDescriptorInfo { report_ids }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn axes_report(values: [i16; 6]) -> Vec<u8> {
        let mut report = vec![REPORT_ID_AXES];
        for value in values {
            report.extend_from_slice(&value.to_le_bytes());
        }
        report
    }

    #[test]
    fn parses_zero_axes_report() {
        let report = axes_report([0; 6]);
        assert_eq!(
            parse_report(&report),
            Ok(ParsedReport::Axes(AxesReport { values: [0; 6] }))
        );
    }

    #[test]
    fn parses_signed_axes_in_report_order() {
        let values = [-350, 350, -1, 1, 120, -120];
        let report = axes_report(values);
        let parsed = parse_report(&report).expect("valid axes report");
        assert_eq!(parsed, ParsedReport::Axes(AxesReport { values }));
        assert_eq!(
            report,
            vec![
                0x01, 0xA2, 0xFE, 0x5E, 0x01, 0xFF, 0xFF, 0x01, 0x00, 0x78, 0x00, 0x88, 0xFF
            ]
        );
    }

    #[test]
    fn axes_normalization_clamps_to_limit() {
        let report = AxesReport {
            values: [-700, -350, 0, 175, 350, 700],
        };
        assert_eq!(report.normalized(), [-1.0, -1.0, 0.0, 0.5, 1.0, 1.0]);
    }

    #[test]
    fn accepts_axes_report_with_trailing_bytes() {
        let mut report = axes_report([1, 2, 3, 4, 5, 6]);
        report.extend_from_slice(&[0xAA, 0xBB]);
        assert_eq!(
            parse_report(&report),
            Ok(ParsedReport::Axes(AxesReport {
                values: [1, 2, 3, 4, 5, 6]
            }))
        );
    }

    #[test]
    fn rejects_short_axes_report() {
        let report = [REPORT_ID_AXES; 12];
        assert_eq!(
            parse_report(&report),
            Err(ReportError::TooShort {
                id: REPORT_ID_AXES,
                expected: 13,
                actual: 12,
            })
        );
    }

    #[test]
    fn parses_buttons_report_with_one_payload_byte() {
        for bits in 0..=3u8 {
            let report = [REPORT_ID_BUTTONS, bits];
            assert_eq!(
                parse_report(&report),
                Ok(ParsedReport::Buttons(ButtonsReport { bits }))
            );
        }
    }

    #[test]
    fn parses_buttons_report_with_padding_and_masks_high_bits() {
        assert_eq!(
            parse_report(&[REPORT_ID_BUTTONS, 0xFF, 0x00]),
            Ok(ParsedReport::Buttons(ButtonsReport { bits: 0x03 }))
        );
        assert_eq!(
            parse_report(&[REPORT_ID_BUTTONS, 0x04]),
            Ok(ParsedReport::Buttons(ButtonsReport { bits: 0x00 }))
        );
    }

    #[test]
    fn button_helpers_expose_left_and_right() {
        let none = ButtonsReport::from_bits(0);
        assert!(!none.left() && !none.right());

        let left = ButtonsReport::from_bits(0x01);
        assert!(left.left() && !left.right());

        let right = ButtonsReport::from_bits(0x02);
        assert!(!right.left() && right.right());

        let both = ButtonsReport::from_bits(0x03);
        assert!(both.left() && both.right());
    }

    #[test]
    fn rejects_short_buttons_report() {
        assert_eq!(
            parse_report(&[REPORT_ID_BUTTONS]),
            Err(ReportError::TooShort {
                id: REPORT_ID_BUTTONS,
                expected: 2,
                actual: 1,
            })
        );
    }

    #[test]
    fn encoded_reports_round_trip_through_parser() {
        let values = [-350, 350, 0, -1, 1, 42];
        let encoded = encode_axes_report(values);
        assert_eq!(
            parse_report(&encoded),
            Ok(ParsedReport::Axes(AxesReport { values }))
        );

        let encoded_buttons = encode_buttons_report(0x02);
        assert_eq!(
            parse_report(&encoded_buttons),
            Ok(ParsedReport::Buttons(ButtonsReport { bits: 0x02 }))
        );
        assert_eq!(encode_buttons_report(0xFF), [REPORT_ID_BUTTONS, 0x03]);
    }

    #[test]
    fn rejects_empty_and_unknown_reports() {
        assert_eq!(parse_report(&[]), Err(ReportError::Empty));
        assert_eq!(
            parse_report(&[0x42, 0x00]),
            Err(ReportError::UnknownId(0x42))
        );
    }

    const DEVICE_DESCRIPTOR: [u8; 67] = [
        0x05, 0x01, 0x09, 0x08, 0xA1, 0x01, 0x09, 0x00, 0xA1, 0x00, 0x85, 0x01, 0x09, 0x30, 0x09,
        0x31, 0x09, 0x32, 0x09, 0x33, 0x09, 0x34, 0x09, 0x35, 0x16, 0xA2, 0xFE, 0x26, 0x5E, 0x01,
        0x75, 0x10, 0x95, 0x06, 0x81, 0x02, 0xC0, 0x09, 0x00, 0xA1, 0x00, 0x85, 0x03, 0x05, 0x09,
        0x19, 0x01, 0x29, 0x02, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x02, 0x81, 0x02, 0x75,
        0x06, 0x95, 0x01, 0x81, 0x03, 0xC0, 0xC0,
    ];

    #[test]
    fn recognizes_cad_mouse_report_descriptor() {
        let info = parse_report_descriptor(&DEVICE_DESCRIPTOR);
        assert_eq!(info.report_ids, vec![REPORT_ID_AXES, REPORT_ID_BUTTONS]);
        assert!(info.supports_cad_mouse());
    }

    #[test]
    fn rejects_unrelated_or_truncated_descriptors() {
        assert!(!parse_report_descriptor(&[]).supports_cad_mouse());
        assert!(!parse_report_descriptor(&[0x05, 0x01, 0x09, 0x02]).supports_cad_mouse());
        // Truncated right after the axes report ID item's prefix byte.
        let truncated = &DEVICE_DESCRIPTOR[..12];
        assert!(!parse_report_descriptor(truncated).supports_cad_mouse());
    }

    #[test]
    fn ignores_report_id_like_bytes_in_item_data() {
        // Usage Page item with data 0x85 followed by another item byte; should
        // not be mistaken for a Report ID item.
        let descriptor = [0x06, 0x85, 0x01, 0x05, 0x01];
        let info = parse_report_descriptor(&descriptor);
        assert!(info.report_ids.is_empty());
    }
}
