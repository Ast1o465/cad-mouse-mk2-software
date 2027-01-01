//! Validated on-device configuration block (`CFG`) model for CADM v1.
//!
//! This module is host-side only: it defines the binary layout, validation
//! ranges, factory defaults and transfer helpers for the future firmware
//! `CFG` block. No firmware implements these commands yet; the host model and
//! the simulated serial device can exercise the complete flow without
//! hardware.
//!
//! Block layout (version 1, 84 bytes, little-endian):
//!
//! | Offset | Size | Field |
//! | --- | --- | --- |
//! | 0 | 4 | magic `CMCF` |
//! | 4 | 2 | format version (`1`) |
//! | 6 | 2 | total block length (`84`) |
//! | 8 | 4 | deadzone translation threshold (`f32`, `0.0..=0.5`) |
//! | 12 | 4 | deadzone rotation threshold (`f32`, `0.0..=0.5`) |
//! | 16 | 4 | isolation power (`f32`, `0.25..=8.0`) |
//! | 20 | 4 | sleep timeout in ms (`u32`, `1000..=3600000`) |
//! | 24 | 48 | 12 normalization limits (`f32`, `0.05..=100.0`) in the order
//!   `x_max, x_min, y_max, y_min, z_max, z_min, rx_max, rx_min, ry_max,
//!   ry_min, rz_max, rz_min` |
//! | 72 | 6 | `axis_map` (permutation of `0..=5`: output axis `i` reads input
//!   axis `axis_map[i]`) |
//! | 78 | 1 | `axis_invert` bitmask (bit `i` inverts output axis `i`; bits
//!   `6..=7` must be zero) |
//! | 79 | 1 | reserved (must be zero) |
//! | 80 | 4 | CRC-32/IEEE of bytes `0..80` (`u32`) |
//!
//! `AXIS_LIMIT` is fixed in the HID report descriptor and is intentionally not
//! part of this block.

use thiserror::Error;

use crate::proto::{Command, MAX_CHUNK_BYTES, MAX_STAGED_CONFIG_BYTES};
use crate::proto_calibration::crc32;
use crate::proto_client::CfgReadReply;

/// Magic bytes at the start of every stored configuration block.
pub const CFG_MAGIC: [u8; 4] = *b"CMCF";
/// Supported configuration block format version.
pub const CFG_FORMAT_VERSION: u16 = 1;
/// Size of a version 1 configuration block in bytes.
pub const CFG_BLOCK_LEN: usize = 84;

/// Inclusive range for the translation deadzone threshold.
pub const DEADZONE_TRANSLATION_RANGE: std::ops::RangeInclusive<f32> = 0.0..=0.5;
/// Inclusive range for the rotation deadzone threshold.
pub const DEADZONE_ROTATION_RANGE: std::ops::RangeInclusive<f32> = 0.0..=0.5;
/// Inclusive range for the isolation curve power.
pub const ISOLATION_POWER_RANGE: std::ops::RangeInclusive<f32> = 0.25..=8.0;
/// Inclusive range for the inactivity timeout before sleep, in milliseconds.
pub const SLEEP_TIMEOUT_RANGE_MS: std::ops::RangeInclusive<u32> = 1_000..=3_600_000;
/// Inclusive range for each positive normalization limit (mm or degrees).
pub const NORMALIZATION_RANGE: std::ops::RangeInclusive<f32> = 0.05..=100.0;

/// Errors while validating, encoding or decoding configuration data.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum CfgError {
    /// The byte slice is not exactly [`CFG_BLOCK_LEN`] bytes.
    #[error("config block must be {CFG_BLOCK_LEN} bytes, got {0}")]
    WrongLength(usize),
    /// The magic bytes are not [`CFG_MAGIC`].
    #[error("config block has an invalid magic")]
    BadMagic,
    /// The format version is not [`CFG_FORMAT_VERSION`].
    #[error("unsupported config format version {0}")]
    UnsupportedVersion(u16),
    /// The stored total-length field does not match [`CFG_BLOCK_LEN`].
    #[error("config block length field is {stored}, expected {CFG_BLOCK_LEN}")]
    BadLengthField {
        /// Length field read from the block.
        stored: u16,
    },
    /// The stored CRC-32 does not match the block contents.
    #[error("config block CRC-32 mismatch: expected {expected:08X}, computed {actual:08X}")]
    ChecksumMismatch {
        /// CRC-32 stored in the block.
        expected: u32,
        /// CRC-32 computed over bytes `0..80`.
        actual: u32,
    },
    /// A field failed validation.
    #[error("config field '{field}' is invalid: {reason}")]
    InvalidField {
        /// Field that failed validation.
        field: &'static str,
        /// Why the value was rejected.
        reason: String,
    },
    /// A backup/transfer helper was given inconsistent or invalid data.
    #[error("config transfer error: {0}")]
    Transfer(String),
}

/// Twelve normalization limits in the firmware `config.h` order.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Normalization {
    /// Positive x limit (mm) mapped to normalized `+1`.
    pub x_max: f32,
    /// Magnitude of the negative x limit (mm) mapped to normalized `-1`.
    pub x_min: f32,
    /// Positive y limit (mm).
    pub y_max: f32,
    /// Magnitude of the negative y limit (mm).
    pub y_min: f32,
    /// Positive z limit (mm).
    pub z_max: f32,
    /// Magnitude of the negative z limit (mm).
    pub z_min: f32,
    /// Positive rx limit (degrees).
    pub rx_max: f32,
    /// Magnitude of the negative rx limit (degrees).
    pub rx_min: f32,
    /// Positive ry limit (degrees).
    pub ry_max: f32,
    /// Magnitude of the negative ry limit (degrees).
    pub ry_min: f32,
    /// Positive rz limit (degrees).
    pub rz_max: f32,
    /// Magnitude of the negative rz limit (degrees).
    pub rz_min: f32,
}

impl Default for Normalization {
    fn default() -> Self {
        // Defaults from firmware/include/config.h (NORMALIZATION_* values).
        Self {
            x_max: 1.7,
            x_min: 1.7,
            y_max: 1.7,
            y_min: 1.7,
            z_max: 1.0,
            z_min: 1.5,
            rx_max: 6.5,
            rx_min: 6.5,
            ry_max: 6.5,
            ry_min: 6.5,
            rz_max: 5.5,
            rz_min: 5.5,
        }
    }
}

impl Normalization {
    /// Returns the limits in block order.
    pub fn to_array(self) -> [f32; 12] {
        [
            self.x_max,
            self.x_min,
            self.y_max,
            self.y_min,
            self.z_max,
            self.z_min,
            self.rx_max,
            self.rx_min,
            self.ry_max,
            self.ry_min,
            self.rz_max,
            self.rz_min,
        ]
    }

    /// Builds limits from the values in block order.
    pub fn from_array(values: [f32; 12]) -> Self {
        Self {
            x_max: values[0],
            x_min: values[1],
            y_max: values[2],
            y_min: values[3],
            z_max: values[4],
            z_min: values[5],
            rx_max: values[6],
            rx_min: values[7],
            ry_max: values[8],
            ry_min: values[9],
            rz_max: values[10],
            rz_min: values[11],
        }
    }

    fn field_names() -> [&'static str; 12] {
        [
            "normalization.x_max",
            "normalization.x_min",
            "normalization.y_max",
            "normalization.y_min",
            "normalization.z_max",
            "normalization.z_min",
            "normalization.rx_max",
            "normalization.rx_min",
            "normalization.ry_max",
            "normalization.ry_min",
            "normalization.rz_max",
            "normalization.rz_min",
        ]
    }
}

/// Validated device configuration block (version 1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CfgBlock {
    /// Normalized translation deadzone threshold (`0.0..=0.5`).
    pub deadzone_translation: f32,
    /// Normalized rotation deadzone threshold (`0.0..=0.5`).
    pub deadzone_rotation: f32,
    /// Isolation curve power (`0.25..=8.0`; 1 is linear, 3 cubic).
    pub isolation_power: f32,
    /// Inactivity timeout before sleep, in milliseconds (`1000..=3600000`).
    pub sleep_timeout_ms: u32,
    /// Positive normalization limits for all six axes.
    pub normalization: Normalization,
    /// Output-to-input axis permutation (`0..=5`, each used once).
    pub axis_map: [u8; 6],
    /// Bitmask inverting output axes; bits 6 and 7 are reserved (must be zero).
    pub axis_invert: u8,
}

impl Default for CfgBlock {
    fn default() -> Self {
        Self::factory_defaults()
    }
}

impl CfgBlock {
    /// Factory defaults matching the compile-time constants in `config.h`.
    pub fn factory_defaults() -> Self {
        Self {
            deadzone_translation: 0.05,
            deadzone_rotation: 0.05,
            isolation_power: 3.0,
            sleep_timeout_ms: 60_000,
            normalization: Normalization::default(),
            axis_map: [0, 1, 2, 3, 4, 5],
            axis_invert: 0,
        }
    }

    /// Validates every field range and the axis permutation.
    pub fn validate(&self) -> Result<(), CfgError> {
        check_f32(
            "deadzone_translation",
            self.deadzone_translation,
            DEADZONE_TRANSLATION_RANGE,
        )?;
        check_f32(
            "deadzone_rotation",
            self.deadzone_rotation,
            DEADZONE_ROTATION_RANGE,
        )?;
        check_f32(
            "isolation_power",
            self.isolation_power,
            ISOLATION_POWER_RANGE,
        )?;
        if !SLEEP_TIMEOUT_RANGE_MS.contains(&self.sleep_timeout_ms) {
            return Err(CfgError::InvalidField {
                field: "sleep_timeout_ms",
                reason: format!(
                    "must be {}..={}",
                    SLEEP_TIMEOUT_RANGE_MS.start(),
                    SLEEP_TIMEOUT_RANGE_MS.end()
                ),
            });
        }
        let names = Normalization::field_names();
        for (name, value) in names.into_iter().zip(self.normalization.to_array()) {
            check_f32(name, value, NORMALIZATION_RANGE)?;
        }
        let mut seen = [false; 6];
        for &source in &self.axis_map {
            let index = usize::from(source);
            if index >= seen.len() {
                return Err(CfgError::InvalidField {
                    field: "axis_map",
                    reason: format!("axis index {source} is outside 0..=5"),
                });
            }
            if seen[index] {
                return Err(CfgError::InvalidField {
                    field: "axis_map",
                    reason: format!("axis index {source} is duplicated"),
                });
            }
            seen[index] = true;
        }
        if self.axis_invert & !0x3F != 0 {
            return Err(CfgError::InvalidField {
                field: "axis_invert",
                reason: format!(
                    "reserved bits set in 0x{:02X}; only bits 0..=5 are allowed",
                    self.axis_invert
                ),
            });
        }
        Ok(())
    }

    /// Validates and serializes the block, including the trailing CRC-32.
    pub fn encode(&self) -> Result<Vec<u8>, CfgError> {
        self.validate()?;
        let mut bytes = Vec::with_capacity(CFG_BLOCK_LEN);
        bytes.extend_from_slice(&CFG_MAGIC);
        bytes.extend_from_slice(&CFG_FORMAT_VERSION.to_le_bytes());
        bytes.extend_from_slice(&(CFG_BLOCK_LEN as u16).to_le_bytes());
        bytes.extend_from_slice(&self.deadzone_translation.to_le_bytes());
        bytes.extend_from_slice(&self.deadzone_rotation.to_le_bytes());
        bytes.extend_from_slice(&self.isolation_power.to_le_bytes());
        bytes.extend_from_slice(&self.sleep_timeout_ms.to_le_bytes());
        for value in self.normalization.to_array() {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
        bytes.extend_from_slice(&self.axis_map);
        bytes.push(self.axis_invert);
        bytes.push(0);
        let checksum = crc32(&bytes);
        bytes.extend_from_slice(&checksum.to_le_bytes());
        Ok(bytes)
    }

    /// Parses and validates a stored block (magic, version, length, CRC-32 and
    /// every field range). Corrupt or invalid blocks are rejected so callers
    /// can fall back to [`Self::factory_defaults`].
    pub fn decode(bytes: &[u8]) -> Result<Self, CfgError> {
        if bytes.len() != CFG_BLOCK_LEN {
            return Err(CfgError::WrongLength(bytes.len()));
        }
        if bytes[0..4] != CFG_MAGIC {
            return Err(CfgError::BadMagic);
        }
        let version = u16::from_le_bytes([bytes[4], bytes[5]]);
        if version != CFG_FORMAT_VERSION {
            return Err(CfgError::UnsupportedVersion(version));
        }
        let stored_len = u16::from_le_bytes([bytes[6], bytes[7]]);
        if stored_len != CFG_BLOCK_LEN as u16 {
            return Err(CfgError::BadLengthField { stored: stored_len });
        }
        let expected = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]);
        let actual = crc32(&bytes[..80]);
        if expected != actual {
            return Err(CfgError::ChecksumMismatch { expected, actual });
        }
        if bytes[79] != 0 {
            return Err(CfgError::InvalidField {
                field: "reserved",
                reason: format!("must be 0, got 0x{:02X}", bytes[79]),
            });
        }
        let read_f32 = |offset: usize| -> f32 {
            f32::from_le_bytes([
                bytes[offset],
                bytes[offset + 1],
                bytes[offset + 2],
                bytes[offset + 3],
            ])
        };
        let deadzone_translation = read_f32(8);
        let deadzone_rotation = read_f32(12);
        let isolation_power = read_f32(16);
        let sleep_timeout_ms = u32::from_le_bytes([bytes[20], bytes[21], bytes[22], bytes[23]]);
        let mut limits = [0.0f32; 12];
        for (index, limit) in limits.iter_mut().enumerate() {
            *limit = read_f32(24 + index * 4);
        }
        let mut axis_map = [0u8; 6];
        axis_map.copy_from_slice(&bytes[72..78]);
        let axis_invert = bytes[78];
        let block = Self {
            deadzone_translation,
            deadzone_rotation,
            isolation_power,
            sleep_timeout_ms,
            normalization: Normalization::from_array(limits),
            axis_map,
            axis_invert,
        };
        block.validate()?;
        Ok(block)
    }
}

fn check_f32(
    field: &'static str,
    value: f32,
    range: std::ops::RangeInclusive<f32>,
) -> Result<(), CfgError> {
    if !value.is_finite() || !range.contains(&value) {
        return Err(CfgError::InvalidField {
            field,
            reason: format!(
                "must be finite and within {}..={}",
                range.start(),
                range.end()
            ),
        });
    }
    Ok(())
}

/// Validated plan for writing a configuration block with staged rollback.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CfgWritePlan {
    /// Encoded block size in bytes.
    pub total_bytes: u32,
    /// CRC-32 of the encoded block.
    pub crc32: u32,
    /// Mutating commands in send order: `CFG STAGE BEGIN`, sequential
    /// `CFG STAGE WRITE` chunks and `CFG STAGE COMMIT`.
    pub commands: Vec<Command>,
}

/// Encodes `block` and builds the mutating command sequence that stages it.
///
/// Every command in the plan requires the host confirmation gate
/// ([`crate::proto_client::ProtocolClient::begin_confirmed`] or an equivalent
/// confirmed request); nothing here sends anything on its own.
pub fn build_cfg_write_plan(block: &CfgBlock) -> Result<CfgWritePlan, CfgError> {
    let bytes = block.encode()?;
    let checksum = crc32(&bytes);
    let total_bytes = u32::try_from(bytes.len())
        .map_err(|_| CfgError::Transfer("config block length does not fit in u32".to_owned()))?;
    if total_bytes > MAX_STAGED_CONFIG_BYTES {
        return Err(CfgError::Transfer(format!(
            "config block is {total_bytes} bytes, maximum is {MAX_STAGED_CONFIG_BYTES}"
        )));
    }
    let mut commands = Vec::new();
    commands.push(Command::CfgStageBegin {
        total_bytes,
        crc32: checksum,
    });
    for (index, chunk) in bytes.chunks(MAX_CHUNK_BYTES).enumerate() {
        let offset = u32::try_from(index * MAX_CHUNK_BYTES).map_err(|_| {
            CfgError::Transfer("config block offset does not fit in u32".to_owned())
        })?;
        commands.push(Command::CfgStageWrite {
            offset,
            data: chunk.to_vec(),
        });
    }
    commands.push(Command::CfgStageCommit);
    Ok(CfgWritePlan {
        total_bytes,
        crc32: checksum,
        commands,
    })
}

/// Builds sequential `CFG READ` commands for backing up a stored config file.
pub fn build_cfg_backup_requests(total_bytes: u32) -> Result<Vec<Command>, CfgError> {
    if total_bytes == 0 || total_bytes > MAX_STAGED_CONFIG_BYTES {
        return Err(CfgError::Transfer(format!(
            "config size must be 1..={MAX_STAGED_CONFIG_BYTES}, got {total_bytes}"
        )));
    }
    let mut commands = Vec::new();
    let mut offset = 0u32;
    while offset < total_bytes {
        let length = (total_bytes - offset).min(MAX_CHUNK_BYTES as u32) as u16;
        commands.push(Command::CfgRead { offset, length });
        offset += u32::from(length);
    }
    Ok(commands)
}

/// Reassembles `CFG READ` chunks after checking contiguous offsets, chunk
/// lengths, consistent `total`/`crc32` and the final CRC-32.
///
/// Returns the raw stored bytes. Call [`CfgBlock::decode`] to check whether
/// they form a valid configuration block.
pub fn assemble_cfg_backup(chunks: &[CfgReadReply]) -> Result<Vec<u8>, CfgError> {
    let Some(first) = chunks.first() else {
        return Err(CfgError::Transfer("no config chunks supplied".to_owned()));
    };
    let total = first.total;
    let checksum = first.crc32;
    if total == 0 || total > MAX_STAGED_CONFIG_BYTES {
        return Err(CfgError::Transfer(format!(
            "config size {total} is outside 1..={MAX_STAGED_CONFIG_BYTES}"
        )));
    }
    let mut data = Vec::with_capacity(total as usize);
    for chunk in chunks {
        if chunk.total != total || chunk.crc32 != checksum {
            return Err(CfgError::Transfer(
                "chunks disagree on total size or CRC-32".to_owned(),
            ));
        }
        if chunk.len == 0
            || chunk.len as usize > MAX_CHUNK_BYTES
            || chunk.data.len() != chunk.len as usize
        {
            return Err(CfgError::Transfer(format!(
                "chunk at offset {} has an invalid length",
                chunk.offset
            )));
        }
        if chunk.offset as usize != data.len() {
            return Err(CfgError::Transfer(format!(
                "chunk offset {} is not contiguous with expected offset {}",
                chunk.offset,
                data.len()
            )));
        }
        data.extend_from_slice(&chunk.data);
        if data.len() > total as usize {
            return Err(CfgError::Transfer(
                "chunks exceed the announced total size".to_owned(),
            ));
        }
    }
    if data.len() != total as usize {
        return Err(CfgError::Transfer(format!(
            "received {} of {total} bytes",
            data.len()
        )));
    }
    let actual = crc32(&data);
    if actual != checksum {
        return Err(CfgError::Transfer(format!(
            "config CRC-32 mismatch: expected {checksum:08X}, computed {actual:08X}"
        )));
    }
    Ok(data)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::proto::{
        MessageKind, decode_line, encode_error, encode_ok, encode_request, error_codes,
    };
    use crate::proto_client::{LineOutcome, ProtocolClient, parse_cfg_read, parse_cfg_status};

    #[test]
    fn factory_defaults_match_config_h_and_round_trip() {
        let block = CfgBlock::factory_defaults();
        let bytes = block.encode().expect("encode defaults");
        assert_eq!(bytes.len(), CFG_BLOCK_LEN);
        assert_eq!(&bytes[0..4], &CFG_MAGIC);
        assert_eq!(u16::from_le_bytes([bytes[4], bytes[5]]), 1);
        assert_eq!(u16::from_le_bytes([bytes[6], bytes[7]]), 84);
        assert_eq!(bytes[79], 0);
        let stored_crc = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]);
        assert_eq!(stored_crc, crc32(&bytes[..80]));
        assert_eq!(block.deadzone_translation, 0.05);
        assert_eq!(block.deadzone_rotation, 0.05);
        assert_eq!(block.isolation_power, 3.0);
        assert_eq!(block.sleep_timeout_ms, 60_000);
        assert_eq!(block.axis_map, [0, 1, 2, 3, 4, 5]);
        assert_eq!(block.axis_invert, 0);
        assert_eq!(CfgBlock::decode(&bytes).expect("decode defaults"), block);
        assert_eq!(CfgBlock::default(), block);
    }

    #[test]
    fn custom_block_round_trips_and_layout_is_stable() {
        let block = CfgBlock {
            deadzone_translation: 0.1,
            deadzone_rotation: 0.2,
            isolation_power: 2.0,
            sleep_timeout_ms: 120_000,
            normalization: Normalization::from_array([
                2.0, 2.1, 2.2, 2.3, 2.4, 2.5, 7.0, 7.1, 7.2, 7.3, 7.4, 7.5,
            ]),
            axis_map: [1, 0, 3, 2, 5, 4],
            axis_invert: 0b10_0101,
        };
        let bytes = block.encode().expect("encode custom");
        assert_eq!(bytes.len(), CFG_BLOCK_LEN);
        assert_eq!(&bytes[72..78], &[1, 0, 3, 2, 5, 4]);
        assert_eq!(bytes[78], 0b10_0101);
        assert_eq!(CfgBlock::decode(&bytes).expect("decode custom"), block);
        assert_eq!(
            block.normalization.to_array(),
            [2.0, 2.1, 2.2, 2.3, 2.4, 2.5, 7.0, 7.1, 7.2, 7.3, 7.4, 7.5]
        );
    }

    #[test]
    fn decoder_rejects_corruption_and_bad_framing() {
        let defaults = CfgBlock::factory_defaults();
        let good = defaults.encode().expect("encode");

        assert_eq!(
            CfgBlock::decode(&good[..CFG_BLOCK_LEN - 1]),
            Err(CfgError::WrongLength(CFG_BLOCK_LEN - 1))
        );
        let mut extra = good.clone();
        extra.push(0);
        assert_eq!(
            CfgBlock::decode(&extra),
            Err(CfgError::WrongLength(CFG_BLOCK_LEN + 1))
        );

        let mut bad_magic = good.clone();
        bad_magic[0] = b'X';
        assert_eq!(CfgBlock::decode(&bad_magic), Err(CfgError::BadMagic));

        let mut bad_version = good.clone();
        bad_version[4] = 2;
        assert_eq!(
            CfgBlock::decode(&bad_version),
            Err(CfgError::UnsupportedVersion(2))
        );

        let mut bad_len = good.clone();
        bad_len[6] = 83;
        assert_eq!(
            CfgBlock::decode(&bad_len),
            Err(CfgError::BadLengthField { stored: 83 })
        );

        let mut bad_crc = good.clone();
        bad_crc[8] ^= 0x01;
        assert!(matches!(
            CfgBlock::decode(&bad_crc),
            Err(CfgError::ChecksumMismatch { .. })
        ));

        // Recompute the CRC so the reserved-byte check is reached.
        let mut bad_reserved = good[..80].to_vec();
        bad_reserved[79] = 42;
        let checksum = crc32(&bad_reserved);
        bad_reserved.extend_from_slice(&checksum.to_le_bytes());
        assert!(matches!(
            CfgBlock::decode(&bad_reserved),
            Err(CfgError::InvalidField {
                field: "reserved",
                ..
            })
        ));
    }

    fn encode_unchecked(block: &CfgBlock) -> Vec<u8> {
        let mut bytes = Vec::with_capacity(CFG_BLOCK_LEN);
        bytes.extend_from_slice(&CFG_MAGIC);
        bytes.extend_from_slice(&CFG_FORMAT_VERSION.to_le_bytes());
        bytes.extend_from_slice(&(CFG_BLOCK_LEN as u16).to_le_bytes());
        bytes.extend_from_slice(&block.deadzone_translation.to_le_bytes());
        bytes.extend_from_slice(&block.deadzone_rotation.to_le_bytes());
        bytes.extend_from_slice(&block.isolation_power.to_le_bytes());
        bytes.extend_from_slice(&block.sleep_timeout_ms.to_le_bytes());
        for value in block.normalization.to_array() {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
        bytes.extend_from_slice(&block.axis_map);
        bytes.push(block.axis_invert);
        bytes.push(0);
        let checksum = crc32(&bytes);
        bytes.extend_from_slice(&checksum.to_le_bytes());
        bytes
    }

    #[test]
    fn validation_rejects_out_of_range_non_finite_and_bad_maps() {
        let good = CfgBlock::factory_defaults();
        assert!(good.validate().is_ok());

        let cases: [(&str, CfgBlock); 8] = [
            (
                "deadzone_translation",
                CfgBlock {
                    deadzone_translation: 0.51,
                    ..good
                },
            ),
            (
                "deadzone_rotation",
                CfgBlock {
                    deadzone_rotation: -0.01,
                    ..good
                },
            ),
            (
                "isolation_power",
                CfgBlock {
                    isolation_power: 0.1,
                    ..good
                },
            ),
            (
                "normalization.z_max",
                CfgBlock {
                    normalization: Normalization {
                        z_max: f32::NAN,
                        ..good.normalization
                    },
                    ..good
                },
            ),
            (
                "normalization.rz_min",
                CfgBlock {
                    normalization: Normalization {
                        rz_min: f32::INFINITY,
                        ..good.normalization
                    },
                    ..good
                },
            ),
            (
                "sleep_timeout_ms",
                CfgBlock {
                    sleep_timeout_ms: 999,
                    ..good
                },
            ),
            (
                "axis_map",
                CfgBlock {
                    axis_map: [0, 1, 2, 3, 4, 4],
                    ..good
                },
            ),
            (
                "axis_invert",
                CfgBlock {
                    axis_invert: 0x40,
                    ..good
                },
            ),
        ];
        for (expected_field, block) in cases {
            match block.validate() {
                Err(CfgError::InvalidField { field, .. }) => assert_eq!(field, expected_field),
                other => panic!("expected InvalidField({expected_field}), got {other:?}"),
            }
            assert!(block.encode().is_err());
            // A correctly checksummed on-disk block with the same bad value is
            // still rejected by decode (load-time validation).
            let bytes = encode_unchecked(&block);
            assert!(matches!(
                CfgBlock::decode(&bytes),
                Err(CfgError::InvalidField { .. })
            ));
        }

        let bad_axis = CfgBlock {
            axis_map: [0, 1, 2, 3, 4, 6],
            ..good
        };
        assert!(matches!(
            CfgBlock::decode(&encode_unchecked(&bad_axis)),
            Err(CfgError::InvalidField {
                field: "axis_map",
                ..
            })
        ));

        // Inclusive range boundaries are accepted.
        let boundary = CfgBlock {
            deadzone_translation: 0.0,
            deadzone_rotation: 0.5,
            isolation_power: 8.0,
            sleep_timeout_ms: 3_600_000,
            normalization: Normalization::from_array([0.05; 12]),
            axis_map: [5, 4, 3, 2, 1, 0],
            axis_invert: 0x3F,
        };
        let bytes = boundary.encode().expect("boundary block");
        assert_eq!(CfgBlock::decode(&bytes).expect("decode boundary"), boundary);
    }

    #[test]
    fn write_plan_contains_valid_staged_commands() {
        let block = CfgBlock::factory_defaults();
        let plan = build_cfg_write_plan(&block).expect("plan");
        assert_eq!(plan.total_bytes, CFG_BLOCK_LEN as u32);
        assert_eq!(plan.commands.len(), 4);
        assert!(plan.commands.iter().all(Command::is_mutating));
        assert!(matches!(
            plan.commands[0],
            Command::CfgStageBegin { total_bytes: 84, crc32 } if crc32 == plan.crc32
        ));
        assert!(matches!(
            &plan.commands[1],
            Command::CfgStageWrite { offset: 0, data } if data.len() == 64
        ));
        assert!(matches!(
            &plan.commands[2],
            Command::CfgStageWrite { offset: 64, data } if data.len() == 20
        ));
        assert_eq!(plan.commands[3], Command::CfgStageCommit);
        for command in &plan.commands {
            let line = encode_request(11, command).expect("encode command");
            let decoded = decode_line(&line).expect("decode command");
            assert_eq!(decoded.kind, MessageKind::Command);
            assert_eq!(Command::parse(&decoded.body).expect("parse"), *command);
        }
    }

    #[test]
    fn backup_helpers_round_trip_and_reject_inconsistent_chunks() {
        let block = CfgBlock::factory_defaults();
        let bytes = block.encode().expect("encode");
        let requests = build_cfg_backup_requests(bytes.len() as u32).expect("requests");
        assert_eq!(requests.len(), 2);
        assert!(requests.iter().all(|command| !command.is_mutating()));
        let checksum = crc32(&bytes);
        let chunks: Vec<CfgReadReply> = requests
            .iter()
            .map(|command| match command {
                Command::CfgRead { offset, length } => {
                    let start = *offset as usize;
                    let end = start + usize::from(*length);
                    CfgReadReply {
                        offset: *offset,
                        len: u32::from(*length),
                        total: bytes.len() as u32,
                        crc32: checksum,
                        data: bytes[start..end].to_vec(),
                    }
                }
                other => panic!("unexpected backup command {other:?}"),
            })
            .collect();
        let assembled = assemble_cfg_backup(&chunks).expect("assemble");
        assert_eq!(assembled, bytes);
        assert_eq!(CfgBlock::decode(&assembled).expect("decode"), block);

        assert!(matches!(
            assemble_cfg_backup(&[]),
            Err(CfgError::Transfer(_))
        ));
        let mut gap = chunks.clone();
        gap[1].offset = 65;
        assert!(matches!(
            assemble_cfg_backup(&gap),
            Err(CfgError::Transfer(_))
        ));
        let mut bad_crc = chunks.clone();
        bad_crc[1].crc32 ^= 1;
        assert!(matches!(
            assemble_cfg_backup(&bad_crc),
            Err(CfgError::Transfer(_))
        ));
        let mut short = chunks.clone();
        short.pop();
        assert!(matches!(
            assemble_cfg_backup(&short),
            Err(CfgError::Transfer(_))
        ));
        assert!(matches!(
            build_cfg_backup_requests(0),
            Err(CfgError::Transfer(_))
        ));
        assert!(matches!(
            build_cfg_backup_requests(MAX_STAGED_CONFIG_BYTES + 1),
            Err(CfgError::Transfer(_))
        ));
    }

    #[derive(Debug)]
    struct CfgStage {
        total: u32,
        crc: u32,
        data: Vec<u8>,
    }

    #[derive(Debug)]
    struct MockCfgDevice {
        stored: Option<Vec<u8>>,
        stage: Option<CfgStage>,
    }

    impl MockCfgDevice {
        fn handle(&mut self, request_line: &str) -> String {
            let message = decode_line(request_line.trim_end()).expect("valid request");
            let seq = message.seq;
            let ok = |body: String| encode_ok(seq, &body).expect("ok frame");
            let err = |code: &str| encode_error(seq, code, "").expect("error frame");
            let command = Command::parse(&message.body).expect("known command");
            match command {
                Command::CfgStatus => match &self.stored {
                    Some(data) => {
                        let valid = CfgBlock::decode(data).is_ok();
                        let source = if valid { "stored" } else { "factory" };
                        ok(format!(
                            "CFG STATUS present=1 bytes={} crc32={:08X} source={source}",
                            data.len(),
                            crc32(data)
                        ))
                    }
                    None => {
                        ok("CFG STATUS present=0 bytes=0 crc32=00000000 source=factory".to_owned())
                    }
                },
                Command::CfgRead { offset, length } => {
                    let Some(data) = &self.stored else {
                        return err(error_codes::NO_CONFIG);
                    };
                    let start = offset as usize;
                    let end = start + usize::from(length);
                    if end > data.len() {
                        return err(error_codes::OUT_OF_RANGE);
                    }
                    let hex = data[start..end]
                        .iter()
                        .map(|byte| format!("{byte:02X}"))
                        .collect::<String>();
                    ok(format!(
                        "CFG READ offset={offset} len={} total={} crc32={:08X} data={hex}",
                        length,
                        data.len(),
                        crc32(data)
                    ))
                }
                Command::CfgReset => {
                    if self.stage.is_some() {
                        return err(error_codes::BUSY);
                    }
                    self.stored = None;
                    ok("CFG RESET source=factory".to_owned())
                }
                Command::CfgStageBegin { total_bytes, crc32 } => {
                    if self.stage.is_some() {
                        return err(error_codes::STAGE_ACTIVE);
                    }
                    self.stage = Some(CfgStage {
                        total: total_bytes,
                        crc: crc32,
                        data: Vec::new(),
                    });
                    ok("CFG STAGE BEGIN next=0".to_owned())
                }
                Command::CfgStageWrite { offset, data } => {
                    let Some(stage) = self.stage.as_mut() else {
                        return err(error_codes::NO_STAGE);
                    };
                    if offset != stage.data.len() as u32
                        || stage.data.len() + data.len() > stage.total as usize
                    {
                        return err(error_codes::OUT_OF_RANGE);
                    }
                    stage.data.extend_from_slice(&data);
                    ok(format!("CFG STAGE WRITE next={}", stage.data.len()))
                }
                Command::CfgStageCommit => {
                    let Some(stage) = self.stage.take() else {
                        return err(error_codes::NO_STAGE);
                    };
                    if stage.data.len() != stage.total as usize {
                        return err(error_codes::STAGE_INCOMPLETE);
                    }
                    let actual = crc32(&stage.data);
                    if actual != stage.crc {
                        return err(error_codes::STAGE_CRC_MISMATCH);
                    }
                    if CfgBlock::decode(&stage.data).is_err() {
                        return err(error_codes::INVALID_CONFIG);
                    }
                    self.stored = Some(stage.data);
                    ok(format!(
                        "CFG STAGE COMMIT bytes={} crc32={actual:08X}",
                        stage.total
                    ))
                }
                Command::CfgStageAbort => {
                    self.stage = None;
                    ok("CFG STAGE ABORT".to_owned())
                }
                other => panic!("unexpected command {other:?}"),
            }
        }
    }

    fn exchange(
        client: &mut ProtocolClient,
        device: &mut MockCfgDevice,
        command: Command,
        now_ms: u64,
    ) -> LineOutcome {
        let request = if command.is_mutating() {
            client
                .begin_confirmed(&command, now_ms)
                .expect("begin confirmed")
        } else {
            client.begin(&command, now_ms).expect("begin read")
        };
        let reply = device.handle(&request.line);
        client.handle_line(&reply, now_ms + 1)
    }

    fn expect_ok(outcome: LineOutcome) -> crate::proto_client::Reply {
        match outcome {
            LineOutcome::Reply(reply) => reply,
            other => panic!("expected reply, got {other:?}"),
        }
    }

    fn expect_error(outcome: LineOutcome) -> crate::proto_client::DeviceError {
        match outcome {
            LineOutcome::DeviceError(error) => error,
            other => panic!("expected device error, got {other:?}"),
        }
    }

    #[test]
    fn mocked_cfg_flow_backs_up_writes_rejects_invalid_and_resets() {
        let mut device = MockCfgDevice {
            stored: Some(CfgBlock::factory_defaults().encode().expect("encode")),
            stage: None,
        };
        let mut client = ProtocolClient::new();

        let status = parse_cfg_status(&expect_ok(exchange(
            &mut client,
            &mut device,
            Command::CfgStatus,
            10,
        )))
        .expect("status");
        assert!(status.present);
        assert_eq!(status.bytes, CFG_BLOCK_LEN as u32);
        assert_eq!(status.source, crate::proto_client::CfgSource::Stored);

        let requests = build_cfg_backup_requests(status.bytes).expect("backup requests");
        let mut chunks = Vec::new();
        for (index, command) in requests.into_iter().enumerate() {
            let reply = expect_ok(exchange(
                &mut client,
                &mut device,
                command,
                20 + index as u64,
            ));
            chunks.push(parse_cfg_read(&reply).expect("read reply"));
        }
        let backup = assemble_cfg_backup(&chunks).expect("assemble");
        assert_eq!(
            CfgBlock::decode(&backup).expect("decode"),
            CfgBlock::factory_defaults()
        );

        let updated = CfgBlock {
            deadzone_translation: 0.1,
            sleep_timeout_ms: 30_000,
            axis_invert: 0x01,
            ..CfgBlock::factory_defaults()
        };
        let plan = build_cfg_write_plan(&updated).expect("plan");
        for (index, command) in plan.commands.into_iter().enumerate() {
            expect_ok(exchange(
                &mut client,
                &mut device,
                command,
                100 + index as u64,
            ));
        }
        let status = parse_cfg_status(&expect_ok(exchange(
            &mut client,
            &mut device,
            Command::CfgStatus,
            200,
        )))
        .expect("status");
        assert_eq!(status.crc32, plan.crc32);
        let stored = device.stored.as_deref().expect("stored config");
        assert_eq!(CfgBlock::decode(stored).expect("decode stored"), updated);

        // A valid-CRC block with an out-of-range field is rejected at COMMIT
        // and leaves the previously stored configuration intact.
        let invalid = CfgBlock {
            deadzone_translation: 0.9,
            ..CfgBlock::factory_defaults()
        };
        let raw_invalid = encode_unchecked(&invalid);
        let invalid_crc = crc32(&raw_invalid);
        let mut commands = vec![Command::CfgStageBegin {
            total_bytes: raw_invalid.len() as u32,
            crc32: invalid_crc,
        }];
        for (index, chunk) in raw_invalid.chunks(MAX_CHUNK_BYTES).enumerate() {
            commands.push(Command::CfgStageWrite {
                offset: (index * MAX_CHUNK_BYTES) as u32,
                data: chunk.to_vec(),
            });
        }
        commands.push(Command::CfgStageCommit);
        let mut rejected = false;
        for (index, command) in commands.into_iter().enumerate() {
            let outcome = exchange(&mut client, &mut device, command, 300 + index as u64);
            if index == 3 {
                let error = expect_error(outcome);
                assert_eq!(error.code, error_codes::INVALID_CONFIG);
                rejected = true;
            } else {
                expect_ok(outcome);
            }
        }
        assert!(rejected);
        assert_eq!(
            CfgBlock::decode(device.stored.as_deref().expect("stored config")).expect("decode"),
            updated
        );

        // Abort discards a partial stage without touching the stored config.
        expect_ok(exchange(
            &mut client,
            &mut device,
            Command::CfgStageBegin {
                total_bytes: 84,
                crc32: 0,
            },
            400,
        ));
        expect_ok(exchange(
            &mut client,
            &mut device,
            Command::CfgStageAbort,
            401,
        ));
        assert!(device.stage.is_none());
        assert_eq!(
            CfgBlock::decode(device.stored.as_deref().expect("stored config")).expect("decode"),
            updated
        );

        let reset = expect_ok(exchange(&mut client, &mut device, Command::CfgReset, 500));
        assert_eq!(reset.command, Command::CfgReset);
        assert!(device.stored.is_none());
        let status = parse_cfg_status(&expect_ok(exchange(
            &mut client,
            &mut device,
            Command::CfgStatus,
            501,
        )))
        .expect("status");
        assert!(!status.present);
        assert_eq!(status.source, crate::proto_client::CfgSource::Factory);
        let error = expect_error(exchange(
            &mut client,
            &mut device,
            Command::CfgRead {
                offset: 0,
                length: 16,
            },
            502,
        ));
        assert_eq!(error.code, error_codes::NO_CONFIG);
    }
}
