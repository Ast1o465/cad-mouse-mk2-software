//! Optional firmware update helpers (Milestone 6 / Phase 4).
//!
//! Everything in this module is host-side and hardware-independent apart from
//! discovery of mounted RP2040/RP2350 bootloader drives. It validates a chosen
//! UF2 file, finds bootloader drive candidates (directories exposing
//! `INFO_UF2.TXT`), keeps a non-overwriting backup of an optional previous
//! firmware file, and copies the new UF2 only after an explicit confirmation
//! flag is passed to [`execute_update`].
//!
//! Nothing here flashes automatically on startup or device connection: callers
//! must supply the user's chosen file, drive and confirmation.

use std::fs::{self, OpenOptions};
use std::io::{self, Read, Write};
use std::path::{Path, PathBuf};

use thiserror::Error;

use crate::proto_calibration::crc32;

/// Size of one UF2 block in bytes.
pub const UF2_BLOCK_SIZE: usize = 512;
/// Maximum payload bytes in one UF2 block (`512 - 32` header/footer bytes).
pub const UF2_MAX_PAYLOAD: usize = 476;
/// Refuse absurdly large files early (16 MiB is far above RP2040/RP2350 images).
pub const MAX_UF2_BYTES: u64 = 16 * 1024 * 1024;
/// Maximum accepted size of a previous-firmware backup source.
pub const MAX_PREVIOUS_FIRMWARE_BYTES: u64 = MAX_UF2_BYTES;
/// Copy chunk size for progress updates and bounded memory use.
pub const COPY_CHUNK_BYTES: usize = 16 * 1024;

const UF2_MAGIC_START0: u32 = 0x0A32_4655;
const UF2_MAGIC_START1: u32 = 0x9E5D_5157;
const UF2_MAGIC_END: u32 = 0x0AB1_6F30;
const UF2_FLAG_FAMILY_ID: u32 = 0x0000_2000;

const FAMILY_RP2040: u32 = 0xE48B_FF56;
const FAMILY_RP2350_ARM_S: u32 = 0xE48B_FF59;
const FAMILY_RP2350_RISCV: u32 = 0xE48B_FF5A;

const INFO_UF2_FILE: &str = "INFO_UF2.TXT";

// ---------------------------------------------------------------------------
// SHA-256 (small pure-Rust implementation, no extra dependency)
// ---------------------------------------------------------------------------

const SHA256_K: [u32; 64] = [
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
];

/// Computes the SHA-256 digest of `data`.
pub fn sha256(data: &[u8]) -> [u8; 32] {
    let mut state: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
        0x5be0cd19,
    ];

    let bit_len = (data.len() as u64).wrapping_mul(8);
    let mut padded = Vec::with_capacity(data.len() + 72);
    padded.extend_from_slice(data);
    padded.push(0x80);
    while padded.len() % 64 != 56 {
        padded.push(0);
    }
    padded.extend_from_slice(&bit_len.to_be_bytes());

    for chunk in padded.as_chunks::<64>().0 {
        let mut w = [0u32; 64];
        for (index, word) in chunk.as_chunks::<4>().0.iter().enumerate() {
            w[index] = u32::from_be_bytes([word[0], word[1], word[2], word[3]]);
        }
        for index in 16..64 {
            let s0 = w[index - 15].rotate_right(7)
                ^ w[index - 15].rotate_right(18)
                ^ (w[index - 15] >> 3);
            let s1 = w[index - 2].rotate_right(17)
                ^ w[index - 2].rotate_right(19)
                ^ (w[index - 2] >> 10);
            w[index] = w[index - 16]
                .wrapping_add(s0)
                .wrapping_add(w[index - 7])
                .wrapping_add(s1);
        }

        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = state;
        for index in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let temp1 = h
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(SHA256_K[index])
                .wrapping_add(w[index]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let temp2 = s0.wrapping_add(maj);

            h = g;
            g = f;
            f = e;
            e = d.wrapping_add(temp1);
            d = c;
            c = b;
            b = a;
            a = temp1.wrapping_add(temp2);
        }

        state[0] = state[0].wrapping_add(a);
        state[1] = state[1].wrapping_add(b);
        state[2] = state[2].wrapping_add(c);
        state[3] = state[3].wrapping_add(d);
        state[4] = state[4].wrapping_add(e);
        state[5] = state[5].wrapping_add(f);
        state[6] = state[6].wrapping_add(g);
        state[7] = state[7].wrapping_add(h);
    }

    let mut digest = [0u8; 32];
    for (index, word) in state.iter().enumerate() {
        digest[index * 4..index * 4 + 4].copy_from_slice(&word.to_be_bytes());
    }
    digest
}

/// Lowercase hexadecimal SHA-256 digest of `data`.
pub fn sha256_hex(data: &[u8]) -> String {
    sha256(data)
        .iter()
        .map(|byte| format!("{byte:02x}"))
        .collect()
}

// ---------------------------------------------------------------------------
// UF2 validation
// ---------------------------------------------------------------------------

/// UF2 family IDs recognized as RP2040/RP2350 firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Uf2Family {
    Rp2040,
    Rp2350ArmSecure,
    Rp2350RiscV,
}

impl Uf2Family {
    /// Numeric UF2 family ID stored in block offset 28.
    pub const fn id(self) -> u32 {
        match self {
            Self::Rp2040 => FAMILY_RP2040,
            Self::Rp2350ArmSecure => FAMILY_RP2350_ARM_S,
            Self::Rp2350RiscV => FAMILY_RP2350_RISCV,
        }
    }

    /// Maps a UF2 family ID, returning `None` for unrelated microcontrollers.
    pub const fn from_id(id: u32) -> Option<Self> {
        match id {
            FAMILY_RP2040 => Some(Self::Rp2040),
            FAMILY_RP2350_ARM_S => Some(Self::Rp2350ArmSecure),
            FAMILY_RP2350_RISCV => Some(Self::Rp2350RiscV),
            _ => None,
        }
    }

    /// Short human-readable label.
    pub const fn label(self) -> &'static str {
        match self {
            Self::Rp2040 => "RP2040",
            Self::Rp2350ArmSecure => "RP2350 (ARM Secure)",
            Self::Rp2350RiscV => "RP2350 (RISC-V)",
        }
    }
}

impl std::fmt::Display for Uf2Family {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(self.label())
    }
}

/// Validated summary of a UF2 firmware image.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Uf2Info {
    /// Lowercase hexadecimal SHA-256 of the whole file.
    pub sha256: String,
    /// CRC-32 of the whole file.
    pub crc32: u32,
    /// File size in bytes.
    pub size: u64,
    /// Number of 512-byte UF2 blocks.
    pub blocks: u32,
    /// Family ID advertised by the blocks, when the family flag is set.
    pub family: Option<Uf2Family>,
    /// Lowest flash target address written by a block.
    pub target_start: u32,
    /// One past the highest flash target address written by a block.
    pub target_end: u32,
}

/// Errors from UF2 validation, drive discovery, planning and copying.
#[derive(Debug, Error)]
pub enum UpdateError {
    #[error("failed to read {path}: {source}")]
    Read {
        path: PathBuf,
        #[source]
        source: io::Error,
    },
    #[error("failed to write {path}: {source}")]
    Write {
        path: PathBuf,
        #[source]
        source: io::Error,
    },
    #[error("failed to create backup directory {path}: {source}")]
    CreateDir {
        path: PathBuf,
        #[source]
        source: io::Error,
    },
    #[error("UF2 file is empty")]
    EmptyUf2,
    #[error("UF2 size {size} bytes is not a multiple of 512")]
    SizeNotMultipleOfBlock { size: u64 },
    #[error("UF2 file is {size} bytes; maximum supported is {max} bytes", max = MAX_UF2_BYTES)]
    TooLarge { size: u64 },
    #[error("block {index}: bad UF2 start magic 0x{value:08X}")]
    BadMagicStart { index: usize, value: u32 },
    #[error("block {index}: bad UF2 end magic 0x{value:08X}")]
    BadMagicEnd { index: usize, value: u32 },
    #[error("block {index}: invalid payload size {size} (must be 1..={max})", max = UF2_MAX_PAYLOAD)]
    InvalidPayloadSize { index: usize, size: u32 },
    #[error("block {index}: block count {actual} does not match first block count {expected}")]
    BlockCountMismatch {
        index: usize,
        expected: u32,
        actual: u32,
    },
    #[error("block {index}: block number {found} is out of sequence")]
    BlockNumberOutOfRange { index: usize, found: u32 },
    #[error("block {index}: mixed UF2 family IDs 0x{expected:08X} and 0x{actual:08X}")]
    FamilyMismatch {
        index: usize,
        expected: u32,
        actual: u32,
    },
    #[error(
        "block {index}: unsupported UF2 family ID 0x{id:08X} (only RP2040/RP2350 firmware is accepted)"
    )]
    UnsupportedFamily { index: usize, id: u32 },
    #[error("target flash address overflow in block {index}")]
    AddressOverflow { index: usize },
    #[error("file {path} does not have a .uf2 extension")]
    NotUf2Extension { path: PathBuf },
    #[error("{path} is not a UF2 bootloader drive (missing {INFO_UF2_FILE})")]
    NotBootloaderDrive { path: PathBuf },
    #[error("destination {path} already exists; refusing to overwrite it")]
    DestinationExists { path: PathBuf },
    #[error("previous firmware {path} does not exist or is not a file")]
    PreviousFirmwareMissing { path: PathBuf },
    #[error("previous firmware {path} is empty")]
    PreviousFirmwareEmpty { path: PathBuf },
    #[error(
        "previous firmware {path} is {size} bytes; maximum supported is {max} bytes",
        max = MAX_PREVIOUS_FIRMWARE_BYTES
    )]
    PreviousFirmwareTooLarge { path: PathBuf, size: u64 },
    #[error("UF2 image targets {family} but bootloader drive {path} reports {chip}")]
    FamilyChipMismatch {
        family: Uf2Family,
        chip: BootloaderChip,
        path: PathBuf,
    },
    #[error("bootloader drive {path} changed or disappeared after the update was planned")]
    DriveChanged { path: PathBuf },
    #[error(
        "backup folder {backup_dir} must not be inside bootloader drive {drive} (use a folder on the PC)"
    )]
    BackupDirOnBootloaderDrive { backup_dir: PathBuf, drive: PathBuf },
    #[error("update was not confirmed by the user")]
    ConfirmationRequired,
    #[error("source firmware {path} changed after the update was planned")]
    SourceChanged { path: PathBuf },
    #[error("verification failed for {path}: written bytes differ from the source UF2")]
    VerificationFailed { path: PathBuf },
}

/// Validates a UF2 image held in memory and extracts its metadata.
pub fn validate_uf2_bytes(bytes: &[u8]) -> Result<Uf2Info, UpdateError> {
    if bytes.is_empty() {
        return Err(UpdateError::EmptyUf2);
    }
    let size = bytes.len() as u64;
    if size > MAX_UF2_BYTES {
        return Err(UpdateError::TooLarge { size });
    }
    if !bytes.len().is_multiple_of(UF2_BLOCK_SIZE) {
        return Err(UpdateError::SizeNotMultipleOfBlock { size });
    }

    let mut expected_blocks: Option<u32> = None;
    let mut family_id: Option<u32> = None;
    let mut target_start = u32::MAX;
    let mut target_end = 0u32;

    for (index, block) in bytes.as_chunks::<UF2_BLOCK_SIZE>().0.iter().enumerate() {
        let word = |offset: usize| -> u32 {
            u32::from_le_bytes([
                block[offset],
                block[offset + 1],
                block[offset + 2],
                block[offset + 3],
            ])
        };
        let magic_start0 = word(0);
        if magic_start0 != UF2_MAGIC_START0 {
            return Err(UpdateError::BadMagicStart {
                index,
                value: magic_start0,
            });
        }
        let magic_start1 = word(4);
        if magic_start1 != UF2_MAGIC_START1 {
            return Err(UpdateError::BadMagicStart {
                index,
                value: magic_start1,
            });
        }
        let magic_end = word(508);
        if magic_end != UF2_MAGIC_END {
            return Err(UpdateError::BadMagicEnd {
                index,
                value: magic_end,
            });
        }

        let flags = word(8);
        let target_addr = word(12);
        let payload_size = word(16);
        let block_no = word(20);
        let num_blocks = word(24);
        let file_or_family = word(28);

        if payload_size == 0 || payload_size as usize > UF2_MAX_PAYLOAD {
            return Err(UpdateError::InvalidPayloadSize {
                index,
                size: payload_size,
            });
        }
        match expected_blocks {
            None => expected_blocks = Some(num_blocks),
            Some(expected) if expected != num_blocks => {
                return Err(UpdateError::BlockCountMismatch {
                    index,
                    expected,
                    actual: num_blocks,
                });
            }
            Some(_) => {}
        }
        if block_no != index as u32 {
            return Err(UpdateError::BlockNumberOutOfRange {
                index,
                found: block_no,
            });
        }

        if flags & UF2_FLAG_FAMILY_ID != 0 {
            match family_id {
                None => {
                    family_id = Some(file_or_family);
                }
                Some(expected) if expected != file_or_family => {
                    return Err(UpdateError::FamilyMismatch {
                        index,
                        expected,
                        actual: file_or_family,
                    });
                }
                Some(_) => {}
            }
        }

        let end = target_addr
            .checked_add(payload_size)
            .ok_or(UpdateError::AddressOverflow { index })?;
        target_start = target_start.min(target_addr);
        target_end = target_end.max(end);
    }

    let blocks = (bytes.len() / UF2_BLOCK_SIZE) as u32;
    if expected_blocks != Some(blocks) {
        return Err(UpdateError::BlockCountMismatch {
            index: 0,
            expected: expected_blocks.unwrap_or(0),
            actual: blocks,
        });
    }

    let family = match family_id {
        Some(id) => {
            Some(Uf2Family::from_id(id).ok_or(UpdateError::UnsupportedFamily { index: 0, id })?)
        }
        None => None,
    };

    Ok(Uf2Info {
        sha256: sha256_hex(bytes),
        crc32: crc32(bytes),
        size,
        blocks,
        family,
        target_start,
        target_end,
    })
}

/// Reads and validates a `.uf2` file from disk.
pub fn inspect_uf2(path: &Path) -> Result<Uf2Info, UpdateError> {
    if !path_has_uf2_extension(path) {
        return Err(UpdateError::NotUf2Extension {
            path: path.to_path_buf(),
        });
    }
    let metadata = fs::metadata(path).map_err(|source| UpdateError::Read {
        path: path.to_path_buf(),
        source,
    })?;
    if !metadata.is_file() {
        return Err(UpdateError::Read {
            path: path.to_path_buf(),
            source: io::Error::new(io::ErrorKind::InvalidInput, "not a regular file"),
        });
    }
    if metadata.len() > MAX_UF2_BYTES {
        return Err(UpdateError::TooLarge {
            size: metadata.len(),
        });
    }
    let bytes = read_bounded(path, MAX_UF2_BYTES)?;
    validate_uf2_bytes(&bytes)
}

/// Reads a regular file while enforcing a hard byte limit, including when the
/// file grows after the initial metadata check.
fn read_bounded(path: &Path, max_bytes: u64) -> Result<Vec<u8>, UpdateError> {
    let file = fs::File::open(path).map_err(|source| UpdateError::Read {
        path: path.to_path_buf(),
        source,
    })?;
    let metadata = file.metadata().map_err(|source| UpdateError::Read {
        path: path.to_path_buf(),
        source,
    })?;
    if !metadata.is_file() {
        return Err(UpdateError::Read {
            path: path.to_path_buf(),
            source: io::Error::new(io::ErrorKind::InvalidInput, "not a regular file"),
        });
    }
    if metadata.len() > max_bytes {
        return Err(UpdateError::TooLarge {
            size: metadata.len(),
        });
    }
    let capacity = usize::try_from(metadata.len()).unwrap_or(usize::MAX);
    let mut bytes = Vec::with_capacity(capacity.min(1024 * 1024));
    file.take(max_bytes.saturating_add(1))
        .read_to_end(&mut bytes)
        .map_err(|source| UpdateError::Read {
            path: path.to_path_buf(),
            source,
        })?;
    if bytes.len() as u64 > max_bytes {
        return Err(UpdateError::TooLarge {
            size: bytes.len() as u64,
        });
    }
    Ok(bytes)
}

fn path_has_uf2_extension(path: &Path) -> bool {
    path.extension()
        .and_then(|extension| extension.to_str())
        .is_some_and(|extension| extension.eq_ignore_ascii_case("uf2"))
}

// ---------------------------------------------------------------------------
// Bootloader drive discovery
// ---------------------------------------------------------------------------

/// Chip family hinted by `INFO_UF2.TXT`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BootloaderChip {
    Rp2040,
    Rp2350,
}

impl BootloaderChip {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Rp2040 => "RP2040",
            Self::Rp2350 => "RP2350",
        }
    }

    /// Whether a UF2 family can run on this bootloader chip.
    pub const fn supports(self, family: Uf2Family) -> bool {
        matches!(
            (self, family),
            (Self::Rp2040, Uf2Family::Rp2040)
                | (
                    Self::Rp2350,
                    Uf2Family::Rp2350ArmSecure | Uf2Family::Rp2350RiscV
                )
        )
    }
}

impl std::fmt::Display for BootloaderChip {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(self.label())
    }
}

/// A mounted UF2 bootloader drive detected by its `INFO_UF2.TXT` file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BootloaderDrive {
    /// Mount root (for example `E:\` or `/media/user/RPI-RP2`).
    pub path: PathBuf,
    /// Contents of `INFO_UF2.TXT` (trimmed).
    pub info: String,
    /// Chip family hinted by the info text, when present.
    pub chip: Option<BootloaderChip>,
}

/// Parses a chip hint from `INFO_UF2.TXT` contents.
pub fn parse_chip_hint(info: &str) -> Option<BootloaderChip> {
    let upper = info.to_ascii_uppercase();
    if upper.contains("RP2350") {
        Some(BootloaderChip::Rp2350)
    } else if upper.contains("RP2040") {
        Some(BootloaderChip::Rp2040)
    } else {
        None
    }
}

/// Checks one directory and returns a [`BootloaderDrive`] when it contains
/// `INFO_UF2.TXT`.
pub fn inspect_bootloader_dir(path: &Path) -> Option<BootloaderDrive> {
    let info_path = path.join(INFO_UF2_FILE);
    let metadata = fs::metadata(&info_path).ok()?;
    if !metadata.is_file() {
        return None;
    }
    let info = fs::read_to_string(&info_path).ok()?;
    let info = info.trim().to_owned();
    let chip = parse_chip_hint(&info);
    Some(BootloaderDrive {
        path: path.to_path_buf(),
        info,
        chip,
    })
}

/// Filters candidate mount roots down to UF2 bootloader drives, sorted by path.
pub fn discover_drives_in<I>(candidates: I) -> Vec<BootloaderDrive>
where
    I: IntoIterator<Item = PathBuf>,
{
    let mut drives: Vec<BootloaderDrive> = candidates
        .into_iter()
        .filter_map(|path| inspect_bootloader_dir(&path))
        .collect();
    drives.sort_by(|left, right| left.path.cmp(&right.path));
    drives.dedup_by(|left, right| left.path == right.path);
    drives
}

/// Discovers mounted RP2040/RP2350 bootloader drives on this machine.
///
/// Windows enumerates existing drive letters and checks each root for
/// `INFO_UF2.TXT`; Unix-like systems scan the usual removable mount points.
/// `CAD_MOUSE_UF2_ROOTS` (a platform path list separated by `;` on Windows or
/// `:` elsewhere) adds/overrides candidate roots for custom mount locations.
pub fn discover_bootloader_drives() -> Vec<BootloaderDrive> {
    if let Some(roots) = std::env::var_os("CAD_MOUSE_UF2_ROOTS") {
        return discover_drives_in(std::env::split_paths(&roots));
    }
    discover_drives_in(platform_candidate_roots())
}

#[cfg(windows)]
fn platform_candidate_roots() -> Vec<PathBuf> {
    let mask = unsafe { GetLogicalDrives() };
    let mut roots = Vec::new();
    for index in 0..26u32 {
        if mask & (1 << index) != 0 {
            let letter = (b'A' + index as u8) as char;
            roots.push(PathBuf::from(format!("{letter}:\\")));
        }
    }
    roots
}

#[cfg(windows)]
#[link(name = "kernel32")]
unsafe extern "system" {
    fn GetLogicalDrives() -> u32;
}

#[cfg(not(windows))]
fn platform_candidate_roots() -> Vec<PathBuf> {
    let mut roots = Vec::new();
    for base in ["/media", "/run/media", "/Volumes"] {
        let Ok(entries) = fs::read_dir(base) else {
            continue;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            if !path.is_dir() {
                continue;
            }
            roots.push(path.clone());
            // /media/<user>/<label> and /run/media/<user>/<label>.
            if let Ok(children) = fs::read_dir(&path) {
                for child in children.flatten() {
                    let child_path = child.path();
                    if child_path.is_dir() {
                        roots.push(child_path);
                    }
                }
            }
        }
    }
    roots
}

// ---------------------------------------------------------------------------
// Backups, planning and confirmed copy
// ---------------------------------------------------------------------------

/// Result of a confirmed update copy.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UpdateOutcome {
    /// Bytes written to the bootloader drive.
    pub bytes_written: u64,
    /// Lowercase hexadecimal SHA-256 of the source UF2.
    pub sha256: String,
    /// Destination file on the bootloader drive.
    pub destination: PathBuf,
    /// Backup of the previous firmware, when one was requested.
    pub backup_path: Option<PathBuf>,
    /// `Some(true)` when the destination could be read back and matched;
    /// `Some(false)` when the bootloader drive disappeared right after the
    /// write (expected when the device reboots); `None` when verification was
    /// not possible.
    pub readback_verified: Option<bool>,
}

/// A validated update that still needs an explicit confirmation to run.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UpdatePlan {
    /// Validated metadata of the chosen UF2 file.
    pub uf2: Uf2Info,
    /// Path of the chosen UF2 file.
    pub uf2_path: PathBuf,
    /// Target bootloader drive.
    pub drive: BootloaderDrive,
    /// Destination path on the bootloader drive.
    pub destination: PathBuf,
    /// Optional previous firmware file to back up before writing.
    pub previous_firmware: Option<PathBuf>,
    /// Directory where the previous firmware backup is stored.
    pub backup_dir: PathBuf,
}

impl UpdatePlan {
    /// First free backup path the backup step would try, for display.
    pub fn backup_hint(&self) -> Option<PathBuf> {
        let previous = self.previous_firmware.as_ref()?;
        let file_name = previous.file_name()?.to_string_lossy().into_owned();
        Some(first_free_backup_path(&self.backup_dir, &file_name))
    }
}

fn first_free_backup_path(backup_dir: &Path, file_name: &str) -> PathBuf {
    let candidate = backup_dir.join(file_name);
    if !candidate.exists() {
        return candidate;
    }
    let path = Path::new(file_name);
    let stem = path
        .file_stem()
        .map(|stem| stem.to_string_lossy().into_owned())
        .unwrap_or_else(|| file_name.to_owned());
    let extension = path
        .extension()
        .map(|extension| extension.to_string_lossy().into_owned());
    for counter in 1..=u32::MAX {
        let next_name = match &extension {
            Some(extension) => format!("{stem} ({counter}).{extension}"),
            None => format!("{stem} ({counter})"),
        };
        let candidate = backup_dir.join(next_name);
        if !candidate.exists() {
            return candidate;
        }
    }
    backup_dir.join(file_name)
}

/// Validates the optional previous-firmware source and returns its size.
fn validate_previous_firmware(previous: &Path) -> Result<u64, UpdateError> {
    let metadata = fs::metadata(previous).map_err(|_| UpdateError::PreviousFirmwareMissing {
        path: previous.to_path_buf(),
    })?;
    if !metadata.is_file() {
        return Err(UpdateError::PreviousFirmwareMissing {
            path: previous.to_path_buf(),
        });
    }
    if metadata.len() == 0 {
        return Err(UpdateError::PreviousFirmwareEmpty {
            path: previous.to_path_buf(),
        });
    }
    if metadata.len() > MAX_PREVIOUS_FIRMWARE_BYTES {
        return Err(UpdateError::PreviousFirmwareTooLarge {
            path: previous.to_path_buf(),
            size: metadata.len(),
        });
    }
    Ok(metadata.len())
}

/// Copies `previous` into `backup_dir` without ever overwriting an existing
/// backup, returning the created backup path.
///
/// The source is streamed in bounded chunks, its size is capped at
/// [`MAX_PREVIOUS_FIRMWARE_BYTES`], and a partially written backup file is
/// removed if reading or writing fails.
pub fn backup_previous_firmware(
    previous: &Path,
    backup_dir: &Path,
) -> Result<PathBuf, UpdateError> {
    validate_previous_firmware(previous)?;
    fs::create_dir_all(backup_dir).map_err(|source| UpdateError::CreateDir {
        path: backup_dir.to_path_buf(),
        source,
    })?;
    let mut source_file = fs::File::open(previous).map_err(|source| UpdateError::Read {
        path: previous.to_path_buf(),
        source,
    })?;
    let opened_metadata = source_file.metadata().map_err(|source| UpdateError::Read {
        path: previous.to_path_buf(),
        source,
    })?;
    if !opened_metadata.is_file() {
        return Err(UpdateError::PreviousFirmwareMissing {
            path: previous.to_path_buf(),
        });
    }
    if opened_metadata.len() == 0 {
        return Err(UpdateError::PreviousFirmwareEmpty {
            path: previous.to_path_buf(),
        });
    }
    if opened_metadata.len() > MAX_PREVIOUS_FIRMWARE_BYTES {
        return Err(UpdateError::PreviousFirmwareTooLarge {
            path: previous.to_path_buf(),
            size: opened_metadata.len(),
        });
    }

    for attempt in 0..1024u32 {
        let path = first_free_backup_path(backup_dir, &backup_file_name(previous));
        let path = if attempt == 0 {
            path
        } else {
            unique_suffixed_path(&path, attempt)
        };
        match OpenOptions::new().write(true).create_new(true).open(&path) {
            Ok(mut file) => {
                let mut buffer = [0u8; COPY_CHUNK_BYTES];
                let mut copied = 0u64;
                loop {
                    let read = match source_file.read(&mut buffer) {
                        Ok(read) => read,
                        Err(source) => {
                            drop(file);
                            let _ = fs::remove_file(&path);
                            return Err(UpdateError::Read {
                                path: previous.to_path_buf(),
                                source,
                            });
                        }
                    };
                    if read == 0 {
                        break;
                    }
                    copied = copied.saturating_add(read as u64);
                    if copied > MAX_PREVIOUS_FIRMWARE_BYTES {
                        drop(file);
                        let _ = fs::remove_file(&path);
                        return Err(UpdateError::PreviousFirmwareTooLarge {
                            path: previous.to_path_buf(),
                            size: copied,
                        });
                    }
                    if let Err(source) = file.write_all(&buffer[..read]) {
                        drop(file);
                        let _ = fs::remove_file(&path);
                        return Err(UpdateError::Write {
                            path: path.clone(),
                            source,
                        });
                    }
                }
                if let Err(source) = file.flush() {
                    drop(file);
                    let _ = fs::remove_file(&path);
                    return Err(UpdateError::Write {
                        path: path.clone(),
                        source,
                    });
                }
                return Ok(path);
            }
            Err(source) if source.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(source) => {
                return Err(UpdateError::Write {
                    path: path.clone(),
                    source,
                });
            }
        }
    }
    Err(UpdateError::Write {
        path: backup_dir.join(backup_file_name(previous)),
        source: io::Error::new(
            io::ErrorKind::AlreadyExists,
            "could not find a free backup file name",
        ),
    })
}

fn backup_file_name(previous: &Path) -> String {
    previous
        .file_name()
        .map(|name| name.to_string_lossy().into_owned())
        .unwrap_or_else(|| "firmware.uf2".to_owned())
}

fn unique_suffixed_path(path: &Path, attempt: u32) -> PathBuf {
    let file_name = backup_file_name(path);
    let file_path = Path::new(&file_name);
    let stem = file_path
        .file_stem()
        .map(|stem| stem.to_string_lossy().into_owned())
        .unwrap_or_else(|| file_name.clone());
    let extension = file_path
        .extension()
        .map(|extension| extension.to_string_lossy().into_owned());
    let next_name = match extension {
        Some(extension) => format!("{stem} ({attempt}).{extension}"),
        None => format!("{stem} ({attempt})"),
    };
    path.with_file_name(next_name)
}

/// Resolves an absolute, canonical path for comparisons, even when the final
/// path component does not exist yet.
fn resolve_for_comparison(path: &Path) -> PathBuf {
    if let Ok(canonical) = fs::canonicalize(path) {
        return canonical;
    }
    let absolute = if path.is_absolute() {
        path.to_path_buf()
    } else {
        std::env::current_dir()
            .map(|cwd| cwd.join(path))
            .unwrap_or_else(|_| path.to_path_buf())
    };
    if let Some(parent) = absolute.parent()
        && let Some(name) = absolute.file_name()
    {
        let mut resolved = resolve_for_comparison(parent);
        resolved.push(name);
        return resolved;
    }
    absolute
}

fn path_is_within(child: &Path, root: &Path) -> bool {
    let child = resolve_for_comparison(child);
    let root = resolve_for_comparison(root);
    let child_components: Vec<String> = child
        .components()
        .map(|component| component.as_os_str().to_string_lossy().into_owned())
        .collect();
    let root_components: Vec<String> = root
        .components()
        .map(|component| component.as_os_str().to_string_lossy().into_owned())
        .collect();
    if child_components.len() < root_components.len() {
        return false;
    }
    child_components
        .iter()
        .zip(&root_components)
        .all(|(left, right)| {
            if cfg!(windows) {
                left.eq_ignore_ascii_case(right)
            } else {
                left == right
            }
        })
}

fn ensure_backup_dir_outside_drive(
    backup_dir: &Path,
    drive_path: &Path,
) -> Result<(), UpdateError> {
    if path_is_within(backup_dir, drive_path) {
        return Err(UpdateError::BackupDirOnBootloaderDrive {
            backup_dir: backup_dir.to_path_buf(),
            drive: drive_path.to_path_buf(),
        });
    }
    Ok(())
}

fn ensure_family_matches_chip(uf2: &Uf2Info, drive: &BootloaderDrive) -> Result<(), UpdateError> {
    if let (Some(family), Some(chip)) = (uf2.family, drive.chip)
        && !chip.supports(family)
    {
        return Err(UpdateError::FamilyChipMismatch {
            family,
            chip,
            path: drive.path.clone(),
        });
    }
    Ok(())
}

/// Validates the chosen UF2 and bootloader drive and builds an [`UpdatePlan`].
///
/// This performs only reads. No files are written until
/// [`execute_update`] is called with `confirmed = true`.
pub fn plan_update(
    uf2_path: &Path,
    drive: &BootloaderDrive,
    backup_dir: &Path,
    previous_firmware: Option<&Path>,
) -> Result<UpdatePlan, UpdateError> {
    let uf2 = inspect_uf2(uf2_path)?;
    let fresh_drive =
        inspect_bootloader_dir(&drive.path).ok_or_else(|| UpdateError::NotBootloaderDrive {
            path: drive.path.clone(),
        })?;
    if fresh_drive.info != drive.info || fresh_drive.chip != drive.chip {
        return Err(UpdateError::DriveChanged {
            path: drive.path.clone(),
        });
    }
    ensure_family_matches_chip(&uf2, &fresh_drive)?;
    ensure_backup_dir_outside_drive(backup_dir, &fresh_drive.path)?;
    let file_name = uf2_path
        .file_name()
        .ok_or_else(|| UpdateError::NotUf2Extension {
            path: uf2_path.to_path_buf(),
        })?
        .to_os_string();
    let destination = fresh_drive.path.join(file_name);
    if destination.exists() {
        return Err(UpdateError::DestinationExists { path: destination });
    }

    let previous_firmware = match previous_firmware {
        Some(previous) => {
            validate_previous_firmware(previous)?;
            Some(previous.to_path_buf())
        }
        None => None,
    };

    Ok(UpdatePlan {
        uf2,
        uf2_path: uf2_path.to_path_buf(),
        drive: fresh_drive,
        destination,
        previous_firmware,
        backup_dir: backup_dir.to_path_buf(),
    })
}

/// Executes a planned update.
///
/// `confirmed` must be `true`; otherwise nothing is touched and
/// [`UpdateError::ConfirmationRequired`] is returned. When a previous firmware
/// was supplied it is backed up first (and a backup failure aborts before any
/// write to the bootloader drive). The UF2 is re-validated before copying and
/// written in [`COPY_CHUNK_BYTES`] chunks while `progress(done, total)` is
/// called.
pub fn execute_update<F>(
    plan: &UpdatePlan,
    confirmed: bool,
    progress: &mut F,
) -> Result<UpdateOutcome, UpdateError>
where
    F: FnMut(u64, u64),
{
    if !confirmed {
        return Err(UpdateError::ConfirmationRequired);
    }
    let fresh_drive = inspect_bootloader_dir(&plan.drive.path).ok_or_else(|| {
        UpdateError::NotBootloaderDrive {
            path: plan.drive.path.clone(),
        }
    })?;
    if fresh_drive.info != plan.drive.info || fresh_drive.chip != plan.drive.chip {
        return Err(UpdateError::DriveChanged {
            path: plan.drive.path.clone(),
        });
    }
    ensure_family_matches_chip(&plan.uf2, &fresh_drive)?;
    ensure_backup_dir_outside_drive(&plan.backup_dir, &fresh_drive.path)?;
    if plan.destination.exists() {
        return Err(UpdateError::DestinationExists {
            path: plan.destination.clone(),
        });
    }

    let bytes = read_bounded(&plan.uf2_path, MAX_UF2_BYTES).map_err(|error| match error {
        UpdateError::Read { source, .. } => UpdateError::Read {
            path: plan.uf2_path.clone(),
            source,
        },
        other => other,
    })?;
    let fresh = validate_uf2_bytes(&bytes)?;
    if fresh.sha256 != plan.uf2.sha256 || fresh.size != plan.uf2.size {
        return Err(UpdateError::SourceChanged {
            path: plan.uf2_path.clone(),
        });
    }

    let backup_path = match &plan.previous_firmware {
        Some(previous) => Some(backup_previous_firmware(previous, &plan.backup_dir)?),
        None => None,
    };

    let total = bytes.len() as u64;
    let mut file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&plan.destination)
        .map_err(|source| UpdateError::Write {
            path: plan.destination.clone(),
            source,
        })?;

    let mut written = 0u64;
    progress(0, total);
    for chunk in bytes.chunks(COPY_CHUNK_BYTES) {
        if let Err(source) = file.write_all(chunk).and_then(|()| file.flush()) {
            drop(file);
            let _ = fs::remove_file(&plan.destination);
            return Err(UpdateError::Write {
                path: plan.destination.clone(),
                source,
            });
        }
        written += chunk.len() as u64;
        progress(written, total);
    }
    drop(file);

    let readback_verified = match read_bounded(&plan.destination, MAX_UF2_BYTES) {
        Ok(read_back) => {
            if read_back != bytes {
                let _ = fs::remove_file(&plan.destination);
                return Err(UpdateError::VerificationFailed {
                    path: plan.destination.clone(),
                });
            }
            Some(true)
        }
        Err(UpdateError::Read { source, .. }) if source.kind() == io::ErrorKind::NotFound => {
            Some(false)
        }
        Err(_) => None,
    };

    Ok(UpdateOutcome {
        bytes_written: written,
        sha256: plan.uf2.sha256.clone(),
        destination: plan.destination.clone(),
        backup_path,
        readback_verified,
    })
}

/// Default backup directory for previous firmware files.
pub fn default_backup_dir() -> PathBuf {
    PathBuf::from("firmware_backups")
}

/// Reads a small amount of a file for previews without loading huge files.
pub fn read_prefix(path: &Path, max_bytes: usize) -> io::Result<Vec<u8>> {
    let mut file = fs::File::open(path)?;
    let mut buffer = vec![0u8; max_bytes];
    let read = file.read(&mut buffer)?;
    buffer.truncate(read);
    Ok(buffer)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEMP_COUNTER: AtomicU64 = AtomicU64::new(0);

    fn temp_dir(label: &str) -> PathBuf {
        let counter = TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "cad-mouse-update-{label}-{}-{counter}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        dir
    }

    fn uf2_block(
        flags: u32,
        address: u32,
        payload: &[u8],
        block_no: u32,
        num_blocks: u32,
        family: u32,
    ) -> [u8; UF2_BLOCK_SIZE] {
        let mut block = [0u8; UF2_BLOCK_SIZE];
        block[0..4].copy_from_slice(&UF2_MAGIC_START0.to_le_bytes());
        block[4..8].copy_from_slice(&UF2_MAGIC_START1.to_le_bytes());
        block[8..12].copy_from_slice(&flags.to_le_bytes());
        block[12..16].copy_from_slice(&address.to_le_bytes());
        block[16..20].copy_from_slice(&(payload.len() as u32).to_le_bytes());
        block[20..24].copy_from_slice(&block_no.to_le_bytes());
        block[24..28].copy_from_slice(&num_blocks.to_le_bytes());
        block[28..32].copy_from_slice(&family.to_le_bytes());
        block[32..32 + payload.len()].copy_from_slice(payload);
        block[508..512].copy_from_slice(&UF2_MAGIC_END.to_le_bytes());
        block
    }

    fn make_uf2(family: u32, block_count: usize) -> Vec<u8> {
        let mut bytes = Vec::with_capacity(block_count * UF2_BLOCK_SIZE);
        for index in 0..block_count {
            let payload: Vec<u8> = (0..256)
                .map(|byte| ((index * 31 + byte) & 0xFF) as u8)
                .collect();
            let block = uf2_block(
                UF2_FLAG_FAMILY_ID,
                0x1000_0000 + (index as u32) * 256,
                &payload,
                index as u32,
                block_count as u32,
                family,
            );
            bytes.extend_from_slice(&block);
        }
        bytes
    }

    fn write_uf2(dir: &Path, name: &str, bytes: &[u8]) -> PathBuf {
        let path = dir.join(name);
        fs::write(&path, bytes).expect("write uf2");
        path
    }

    fn bootloader_dir(dir: &Path, label: &str) -> PathBuf {
        let root = dir.join(label);
        fs::create_dir_all(&root).expect("create bootloader dir");
        fs::write(
            root.join(INFO_UF2_FILE),
            "UF2 Bootloader v1.0\r\nModel: Raspberry Pi RP2040\r\nBoard-ID: RP2040\r\n",
        )
        .expect("write info");
        root
    }

    #[test]
    fn sha256_matches_standard_vectors() {
        assert_eq!(
            sha256_hex(b""),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
        );
        assert_eq!(
            sha256_hex(b"abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
        assert_eq!(
            sha256_hex(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"
        );
    }

    #[test]
    fn validates_rp2040_and_rp2350_uf2_files() {
        for (id, family) in [
            (FAMILY_RP2040, Uf2Family::Rp2040),
            (FAMILY_RP2350_ARM_S, Uf2Family::Rp2350ArmSecure),
            (FAMILY_RP2350_RISCV, Uf2Family::Rp2350RiscV),
        ] {
            let bytes = make_uf2(id, 3);
            let info = validate_uf2_bytes(&bytes).expect("valid uf2");
            assert_eq!(info.family, Some(family));
            assert_eq!(info.blocks, 3);
            assert_eq!(info.size, 3 * UF2_BLOCK_SIZE as u64);
            assert_eq!(info.target_start, 0x1000_0000);
            assert_eq!(info.target_end, 0x1000_0000 + 3 * 256);
            assert_eq!(info.sha256, sha256_hex(&bytes));
            assert_eq!(info.crc32, crc32(&bytes));
        }
    }

    #[test]
    fn uf2_without_family_flag_reports_unknown_family() {
        let mut bytes = make_uf2(FAMILY_RP2040, 2);
        for block in bytes.as_chunks_mut::<UF2_BLOCK_SIZE>().0 {
            block[8..12].copy_from_slice(&0u32.to_le_bytes());
        }
        let info = validate_uf2_bytes(&bytes).expect("valid legacy uf2");
        assert_eq!(info.family, None);
    }

    #[test]
    fn rejects_malformed_uf2_files() {
        assert!(matches!(
            validate_uf2_bytes(&[]),
            Err(UpdateError::EmptyUf2)
        ));
        let valid = make_uf2(FAMILY_RP2040, 2);
        assert!(matches!(
            validate_uf2_bytes(&valid[..100]),
            Err(UpdateError::SizeNotMultipleOfBlock { .. })
        ));

        let mut bad_start = valid.clone();
        bad_start[0] ^= 0xFF;
        assert!(matches!(
            validate_uf2_bytes(&bad_start),
            Err(UpdateError::BadMagicStart { index: 0, .. })
        ));

        let mut bad_end = valid.clone();
        bad_end[UF2_BLOCK_SIZE + 508] ^= 0xFF;
        assert!(matches!(
            validate_uf2_bytes(&bad_end),
            Err(UpdateError::BadMagicEnd { index: 1, .. })
        ));

        let mut bad_payload = valid.clone();
        bad_payload[16..20].copy_from_slice(&500u32.to_le_bytes());
        assert!(matches!(
            validate_uf2_bytes(&bad_payload),
            Err(UpdateError::InvalidPayloadSize { index: 0, .. })
        ));

        let mut bad_count = valid.clone();
        bad_count[UF2_BLOCK_SIZE + 24..UF2_BLOCK_SIZE + 28].copy_from_slice(&5u32.to_le_bytes());
        assert!(matches!(
            validate_uf2_bytes(&bad_count),
            Err(UpdateError::BlockCountMismatch { index: 1, .. })
        ));

        let mut bad_number = valid.clone();
        bad_number[20..24].copy_from_slice(&7u32.to_le_bytes());
        assert!(matches!(
            validate_uf2_bytes(&bad_number),
            Err(UpdateError::BlockNumberOutOfRange { index: 0, found: 7 })
        ));

        let mut mixed_family = valid.clone();
        mixed_family[UF2_BLOCK_SIZE + 28..UF2_BLOCK_SIZE + 32]
            .copy_from_slice(&FAMILY_RP2350_ARM_S.to_le_bytes());
        assert!(matches!(
            validate_uf2_bytes(&mixed_family),
            Err(UpdateError::FamilyMismatch { index: 1, .. })
        ));

        let unsupported = make_uf2(0x1234_5678, 1);
        assert!(matches!(
            validate_uf2_bytes(&unsupported),
            Err(UpdateError::UnsupportedFamily { index: 0, .. })
        ));
    }

    #[test]
    fn inspect_uf2_checks_extension_and_reports_bytes() {
        let dir = temp_dir("inspect");
        let path = write_uf2(&dir, "firmware.uf2", &make_uf2(FAMILY_RP2040, 2));
        let info = inspect_uf2(&path).expect("inspect");
        assert_eq!(info.blocks, 2);
        assert_eq!(info.family, Some(Uf2Family::Rp2040));

        let wrong = write_uf2(&dir, "firmware.bin", &make_uf2(FAMILY_RP2040, 1));
        assert!(matches!(
            inspect_uf2(&wrong),
            Err(UpdateError::NotUf2Extension { .. })
        ));
        assert!(matches!(
            inspect_uf2(&dir.join("missing.uf2")),
            Err(UpdateError::Read { .. })
        ));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn discovers_only_directories_with_info_uf2_txt() {
        let dir = temp_dir("drives");
        let rp2040 = bootloader_dir(&dir, "RPI-RP2");
        let rp2350 = dir.join("RP2350");
        fs::create_dir_all(&rp2350).expect("mkdir");
        fs::write(
            rp2350.join(INFO_UF2_FILE),
            "UF2 Bootloader v1.0\nModel: Raspberry Pi RP2350\n",
        )
        .expect("write info");
        let not_boot = dir.join("OTHER");
        fs::create_dir_all(&not_boot).expect("mkdir");
        fs::write(not_boot.join("README.TXT"), "not a bootloader").expect("write");

        let drives = discover_drives_in(vec![
            rp2040.clone(),
            not_boot,
            rp2350.clone(),
            dir.join("missing"),
        ]);
        assert_eq!(drives.len(), 2);
        let rp2040_drive = drives
            .iter()
            .find(|drive| drive.path == rp2040)
            .expect("rp2040 drive");
        assert_eq!(rp2040_drive.chip, Some(BootloaderChip::Rp2040));
        let rp2350_drive = drives
            .iter()
            .find(|drive| drive.path == rp2350)
            .expect("rp2350 drive");
        assert_eq!(rp2350_drive.chip, Some(BootloaderChip::Rp2350));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn plan_validates_drive_and_destination() {
        let dir = temp_dir("plan");
        let drive_path = bootloader_dir(&dir, "RPI-RP2");
        let source = write_uf2(&dir, "new.uf2", &make_uf2(FAMILY_RP2040, 2));
        let backup_dir = dir.join("backups");
        let drive = inspect_bootloader_dir(&drive_path).expect("drive");
        let plan = plan_update(&source, &drive, &backup_dir, None).expect("plan");
        assert_eq!(plan.destination, drive_path.join("new.uf2"));
        assert!(plan.backup_hint().is_none());

        fs::write(drive_path.join("new.uf2"), b"existing").expect("write existing");
        assert!(matches!(
            plan_update(&source, &drive, &backup_dir, None),
            Err(UpdateError::DestinationExists { .. })
        ));

        let fake = BootloaderDrive {
            path: dir.join("not-a-drive"),
            info: String::new(),
            chip: None,
        };
        assert!(matches!(
            plan_update(&source, &fake, &backup_dir, None),
            Err(UpdateError::NotBootloaderDrive { .. })
        ));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn backup_never_overwrites_existing_files() {
        let dir = temp_dir("backup");
        let previous = write_uf2(&dir, "old.uf2", b"previous firmware bytes");
        let backup_dir = dir.join("backups");

        let first = backup_previous_firmware(&previous, &backup_dir).expect("first backup");
        assert_eq!(
            fs::read(&first).expect("read backup"),
            b"previous firmware bytes"
        );
        let second = backup_previous_firmware(&previous, &backup_dir).expect("second backup");
        assert_ne!(first, second);
        assert_eq!(
            second.file_name().and_then(|name| name.to_str()),
            Some("old (1).uf2")
        );
        assert_eq!(
            fs::read(&second).expect("read backup"),
            b"previous firmware bytes"
        );

        let empty = dir.join("empty.uf2");
        fs::write(&empty, b"").expect("write empty");
        assert!(matches!(
            backup_previous_firmware(&empty, &backup_dir),
            Err(UpdateError::PreviousFirmwareEmpty { .. })
        ));
        assert!(matches!(
            backup_previous_firmware(&dir.join("missing.uf2"), &backup_dir),
            Err(UpdateError::PreviousFirmwareMissing { .. })
        ));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn execute_requires_confirmation_and_touches_nothing_without_it() {
        let dir = temp_dir("confirm");
        let drive_path = bootloader_dir(&dir, "RPI-RP2");
        let source = write_uf2(&dir, "new.uf2", &make_uf2(FAMILY_RP2040, 2));
        let previous = write_uf2(&dir, "old.uf2", b"old firmware");
        let backup_dir = dir.join("backups");
        let drive = inspect_bootloader_dir(&drive_path).expect("drive");
        let plan = plan_update(&source, &drive, &backup_dir, Some(&previous)).expect("plan");

        let mut progress_calls = 0usize;
        let result = execute_update(&plan, false, &mut |_, _| progress_calls += 1);
        assert!(matches!(result, Err(UpdateError::ConfirmationRequired)));
        assert_eq!(progress_calls, 0);
        assert!(!plan.destination.exists());
        assert!(!backup_dir.exists());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn confirmed_update_backs_up_previous_and_reports_progress() {
        let dir = temp_dir("execute");
        let drive_path = bootloader_dir(&dir, "RPI-RP2");
        let uf2_bytes = make_uf2(FAMILY_RP2040, 40); // > one copy chunk
        let source = write_uf2(&dir, "firmware.uf2", &uf2_bytes);
        let previous = write_uf2(&dir, "previous.uf2", b"previous firmware bytes");
        let backup_dir = dir.join("backups");
        let drive = inspect_bootloader_dir(&drive_path).expect("drive");
        let plan = plan_update(&source, &drive, &backup_dir, Some(&previous)).expect("plan");
        assert_eq!(plan.backup_hint(), Some(backup_dir.join("previous.uf2")));

        let mut samples = Vec::new();
        let outcome = execute_update(&plan, true, &mut |done, total| {
            samples.push((done, total));
        })
        .expect("update");

        assert_eq!(outcome.bytes_written, uf2_bytes.len() as u64);
        assert_eq!(outcome.sha256, plan.uf2.sha256);
        assert_eq!(outcome.readback_verified, Some(true));
        assert_eq!(fs::read(&plan.destination).expect("read dest"), uf2_bytes);
        let backup = outcome.backup_path.expect("backup path");
        assert_eq!(backup, backup_dir.join("previous.uf2"));
        assert_eq!(
            fs::read(&backup).expect("read backup"),
            b"previous firmware bytes"
        );
        assert_eq!(samples.first(), Some(&(0, uf2_bytes.len() as u64)));
        assert_eq!(
            samples.last(),
            Some(&(uf2_bytes.len() as u64, uf2_bytes.len() as u64))
        );
        assert!(samples.windows(2).all(|pair| pair[0].0 <= pair[1].0));
        assert!(
            samples.len() >= 3,
            "expected multiple progress chunks: {samples:?}"
        );
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn backup_failure_aborts_before_writing_to_the_drive() {
        let dir = temp_dir("backupfail");
        let drive_path = bootloader_dir(&dir, "RPI-RP2");
        let source = write_uf2(&dir, "new.uf2", &make_uf2(FAMILY_RP2040, 1));
        let previous = write_uf2(&dir, "old.uf2", b"old");
        let backup_dir = dir.join("backups");
        let drive = inspect_bootloader_dir(&drive_path).expect("drive");
        let plan = plan_update(&source, &drive, &backup_dir, Some(&previous)).expect("plan");
        // Remove the previous file after planning: backup must fail and abort.
        fs::remove_file(&previous).expect("remove previous");
        let result = execute_update(&plan, true, &mut |_, _| {});
        assert!(matches!(
            result,
            Err(UpdateError::PreviousFirmwareMissing { .. })
        ));
        assert!(!plan.destination.exists());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn plan_rejects_family_chip_mismatch_and_backup_dir_on_bootloader_drive() {
        let dir = temp_dir("plan_guards");
        let drive_path = bootloader_dir(&dir, "RPI-RP2");
        let rp2350_source = write_uf2(&dir, "rp2350.uf2", &make_uf2(FAMILY_RP2350_ARM_S, 2));
        let rp2040_source = write_uf2(&dir, "rp2040.uf2", &make_uf2(FAMILY_RP2040, 2));
        let backup_dir = dir.join("backups");
        let drive = inspect_bootloader_dir(&drive_path).expect("drive");

        assert!(matches!(
            plan_update(&rp2350_source, &drive, &backup_dir, None),
            Err(UpdateError::FamilyChipMismatch { .. })
        ));
        assert!(matches!(
            plan_update(&rp2040_source, &drive, &drive_path.join("backups"), None),
            Err(UpdateError::BackupDirOnBootloaderDrive { .. })
        ));
        assert!(matches!(
            plan_update(&rp2040_source, &drive, &drive_path, None),
            Err(UpdateError::BackupDirOnBootloaderDrive { .. })
        ));
        let plan = plan_update(&rp2040_source, &drive, &backup_dir, None).expect("valid plan");
        assert_eq!(plan.destination, drive_path.join("rp2040.uf2"));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn execute_refuses_when_bootloader_drive_changed_after_planning() {
        let dir = temp_dir("drive_changed");
        let drive_path = bootloader_dir(&dir, "RPI-RP2");
        let source = write_uf2(&dir, "new.uf2", &make_uf2(FAMILY_RP2040, 1));
        let backup_dir = dir.join("backups");
        let drive = inspect_bootloader_dir(&drive_path).expect("drive");
        let plan = plan_update(&source, &drive, &backup_dir, None).expect("plan");
        fs::write(
            drive_path.join(INFO_UF2_FILE),
            "UF2 Bootloader v2.0\nModel: Raspberry Pi RP2040\n",
        )
        .expect("replace info");
        let result = execute_update(&plan, true, &mut |_, _| {});
        assert!(matches!(result, Err(UpdateError::DriveChanged { .. })));
        assert!(!plan.destination.exists());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn oversized_previous_firmware_is_rejected_without_partial_backup() {
        let dir = temp_dir("oversized_previous");
        let drive_path = bootloader_dir(&dir, "RPI-RP2");
        let source = write_uf2(&dir, "new.uf2", &make_uf2(FAMILY_RP2040, 1));
        let previous = dir.join("huge.uf2");
        let file = fs::File::create(&previous).expect("create huge file");
        file.set_len(MAX_PREVIOUS_FIRMWARE_BYTES + 1)
            .expect("extend huge file");
        drop(file);
        let backup_dir = dir.join("backups");
        let drive = inspect_bootloader_dir(&drive_path).expect("drive");

        assert!(matches!(
            plan_update(&source, &drive, &backup_dir, Some(&previous)),
            Err(UpdateError::PreviousFirmwareTooLarge { .. })
        ));
        assert!(matches!(
            backup_previous_firmware(&previous, &backup_dir),
            Err(UpdateError::PreviousFirmwareTooLarge { .. })
        ));
        let leftovers: Vec<_> = fs::read_dir(&backup_dir)
            .map(|entries| entries.flatten().collect())
            .unwrap_or_default();
        assert!(
            leftovers.is_empty(),
            "unexpected backup files: {leftovers:?}"
        );
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn source_change_after_planning_is_refused() {
        let dir = temp_dir("changed");
        let drive_path = bootloader_dir(&dir, "RPI-RP2");
        let source = write_uf2(&dir, "new.uf2", &make_uf2(FAMILY_RP2040, 1));
        let backup_dir = dir.join("backups");
        let drive = inspect_bootloader_dir(&drive_path).expect("drive");
        let plan = plan_update(&source, &drive, &backup_dir, None).expect("plan");
        fs::write(&source, make_uf2(FAMILY_RP2040, 2)).expect("replace source");
        let result = execute_update(&plan, true, &mut |_, _| {});
        assert!(matches!(result, Err(UpdateError::SourceChanged { .. })));
        assert!(!plan.destination.exists());
        let _ = fs::remove_dir_all(&dir);
    }
}
