//! Calibration backup and restore helpers for the `CADM v1` protocol.
//!
//! These pure helpers complement [`crate::proto`] and
//! [`crate::proto_client`]: they compute the CRC-32 used by `CAL STATUS` /
//! `CAL READ` / `CAL STAGE BEGIN`, plan the sequential `CAL READ` and
//! `CAL STAGE ...` commands for a backup or restore, and verify that a set of
//! `CAL READ` replies reconstructs the exact image announced by the device.
//!
//! Nothing here performs I/O or sends commands. Mutating restore commands are
//! returned as [`Command`] values and still have to be sent through
//! [`crate::proto_client::ProtocolClient::begin_confirmed`] after explicit user
//! confirmation.

use thiserror::Error;

use crate::proto::{Command, MAX_CHUNK_BYTES, MAX_STAGED_CALIBRATION_BYTES};
use crate::proto_client::CalReadReply;

/// Standard CRC-32 (IEEE 802.3 / zlib): reflected polynomial `0xEDB88320`,
/// initial value `0xFFFFFFFF`, final XOR `0xFFFFFFFF`.
///
/// Matches the CRC used by `CADM v1` `crc32` fields and `CAL STAGE` validation.
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in data {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

/// Errors from planning calibration transfers or assembling a backup.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum CalibrationTransferError {
    /// Empty images and zero-byte backups are not valid calibration data.
    #[error("calibration image is empty")]
    EmptyImage,
    /// Image exceeds [`MAX_STAGED_CALIBRATION_BYTES`].
    #[error("calibration image is {size} bytes; maximum is {max} bytes")]
    TooLarge {
        /// Actual or requested image size in bytes.
        size: u64,
        /// Maximum allowed size.
        max: u32,
    },
    /// `assemble_backup` was called with no chunks.
    #[error("backup has no chunks")]
    EmptyBackup,
    /// A chunk offset did not equal the number of bytes assembled so far.
    #[error("backup chunk offset {offset} does not follow {expected}")]
    NonContiguousBackup {
        /// Expected offset (bytes assembled so far).
        expected: u32,
        /// Offset announced by the chunk reply.
        offset: u32,
    },
    /// A chunk's decoded data length is empty, too large, or differs from `len`.
    #[error("backup chunk length {len} is invalid (must be 1..={max} and match data)")]
    InvalidChunkLength {
        /// Decoded chunk length.
        len: usize,
        /// Maximum allowed chunk length.
        max: usize,
    },
    /// A chunk would extend past the announced total size.
    #[error("backup chunk at offset {offset} with length {len} exceeds total {total}")]
    ChunkExceedsTotal {
        /// Chunk offset.
        offset: u32,
        /// Chunk length.
        len: usize,
        /// Announced total file size.
        total: u32,
    },
    /// `total` or `crc32` differed between chunks of the same backup.
    #[error("backup total/crc32 metadata changed between chunks")]
    InconsistentBackup,
    /// Chunks ended before reaching the announced total size.
    #[error("backup is incomplete: expected {total} bytes, received {received}")]
    IncompleteBackup {
        /// Announced total file size.
        total: u32,
        /// Number of bytes actually received.
        received: usize,
    },
    /// Reassembled bytes do not match the CRC-32 announced by every chunk.
    #[error("backup CRC-32 mismatch: expected {expected:08X}, computed {actual:08X}")]
    BackupCrcMismatch {
        /// CRC-32 announced in the chunk replies.
        expected: u32,
        /// CRC-32 computed over the reassembled bytes.
        actual: u32,
    },
}

fn validate_image_size(len: usize) -> Result<u32, CalibrationTransferError> {
    if len == 0 {
        return Err(CalibrationTransferError::EmptyImage);
    }
    let max = MAX_STAGED_CALIBRATION_BYTES;
    if len > max as usize {
        return Err(CalibrationTransferError::TooLarge {
            size: len as u64,
            max,
        });
    }
    Ok(len as u32)
}

/// Builds the sequential `CAL READ` requests needed to download a calibration
/// file of `total_bytes` bytes in chunks of at most [`MAX_CHUNK_BYTES`].
///
/// Read-only: every returned command is a [`Command::CalRead`].
pub fn build_backup_requests(total_bytes: u32) -> Result<Vec<Command>, CalibrationTransferError> {
    if total_bytes == 0 {
        return Err(CalibrationTransferError::EmptyImage);
    }
    if total_bytes > MAX_STAGED_CALIBRATION_BYTES {
        return Err(CalibrationTransferError::TooLarge {
            size: u64::from(total_bytes),
            max: MAX_STAGED_CALIBRATION_BYTES,
        });
    }
    let mut requests = Vec::new();
    let mut offset = 0u32;
    while offset < total_bytes {
        let length = (total_bytes - offset).min(MAX_CHUNK_BYTES as u32) as u16;
        requests.push(Command::CalRead { offset, length });
        offset += u32::from(length);
    }
    Ok(requests)
}

/// Reassembles and verifies a calibration backup from `CAL READ` replies.
///
/// Chunks must be contiguous starting at offset `0`, agree on `total` and
/// `crc32`, cover exactly `total` bytes, and match the announced CRC-32.
pub fn assemble_backup(chunks: &[CalReadReply]) -> Result<Vec<u8>, CalibrationTransferError> {
    let first = chunks
        .first()
        .ok_or(CalibrationTransferError::EmptyBackup)?;
    if first.total == 0 {
        return Err(CalibrationTransferError::EmptyImage);
    }
    if first.total > MAX_STAGED_CALIBRATION_BYTES {
        return Err(CalibrationTransferError::TooLarge {
            size: u64::from(first.total),
            max: MAX_STAGED_CALIBRATION_BYTES,
        });
    }
    let total = first.total;
    let expected_crc = first.crc32;
    let mut data = Vec::with_capacity(total as usize);

    for chunk in chunks {
        if chunk.total != total || chunk.crc32 != expected_crc {
            return Err(CalibrationTransferError::InconsistentBackup);
        }
        let expected_offset = data.len() as u32;
        if chunk.offset != expected_offset {
            return Err(CalibrationTransferError::NonContiguousBackup {
                expected: expected_offset,
                offset: chunk.offset,
            });
        }
        let len = chunk.data.len();
        if len == 0
            || len > MAX_CHUNK_BYTES
            || chunk.len as usize != len
            || chunk.offset.checked_add(chunk.len).is_none()
        {
            return Err(CalibrationTransferError::InvalidChunkLength {
                len,
                max: MAX_CHUNK_BYTES,
            });
        }
        if chunk.offset + chunk.len > total {
            return Err(CalibrationTransferError::ChunkExceedsTotal {
                offset: chunk.offset,
                len,
                total,
            });
        }
        data.extend_from_slice(&chunk.data);
    }

    if data.len() != total as usize {
        return Err(CalibrationTransferError::IncompleteBackup {
            total,
            received: data.len(),
        });
    }
    let actual = crc32(&data);
    if actual != expected_crc {
        return Err(CalibrationTransferError::BackupCrcMismatch {
            expected: expected_crc,
            actual,
        });
    }
    Ok(data)
}

/// Planned restore sequence: `CAL STAGE BEGIN`, sequential `CAL STAGE WRITE`
/// chunks, then `CAL STAGE COMMIT`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RestorePlan {
    /// Total image size in bytes.
    pub total_bytes: u32,
    /// CRC-32 announced in `CAL STAGE BEGIN` and verified at commit.
    pub crc32: u32,
    /// Commands to send in order; every one is mutating and requires explicit
    /// user confirmation before being sent with `begin_confirmed`.
    pub commands: Vec<Command>,
}

/// Builds a validated restore command sequence for a calibration image.
///
/// The image must be `1..=MAX_STAGED_CALIBRATION_BYTES` bytes. Chunks are at
/// most [`MAX_CHUNK_BYTES`] bytes and written at strictly sequential offsets.
/// The returned plan ends with `CAL STAGE COMMIT`; it never includes
/// `CAL STAGE ABORT` (that is only used when cancelling or after an error).
pub fn build_restore_plan(image: &[u8]) -> Result<RestorePlan, CalibrationTransferError> {
    let total_bytes = validate_image_size(image.len())?;
    let crc = crc32(image);
    let mut commands = Vec::with_capacity(image.len().div_ceil(MAX_CHUNK_BYTES) + 2);
    commands.push(Command::CalStageBegin {
        total_bytes,
        crc32: crc,
    });
    for (index, chunk) in image.chunks(MAX_CHUNK_BYTES).enumerate() {
        commands.push(Command::CalStageWrite {
            offset: (index * MAX_CHUNK_BYTES) as u32,
            data: chunk.to_vec(),
        });
    }
    commands.push(Command::CalStageCommit);
    Ok(RestorePlan {
        total_bytes,
        crc32: crc,
        commands,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::proto::{MessageKind, decode_line, encode_error, encode_ok};
    use crate::proto_client::{
        LineOutcome, ProtocolClient, Reply, parse_cal_read, parse_cal_status,
    };

    fn hex(bytes: &[u8]) -> String {
        let mut out = String::with_capacity(bytes.len() * 2);
        for &byte in bytes {
            out.push_str(&format!("{byte:02X}"));
        }
        out
    }

    #[derive(Debug, Default)]
    struct Stage {
        total_bytes: u32,
        crc32: u32,
        data: Vec<u8>,
    }

    #[derive(Debug, Default)]
    struct MockDevice {
        calibration: Option<Vec<u8>>,
        stage: Option<Stage>,
        calibrating: bool,
    }

    impl MockDevice {
        fn handle(&mut self, request_line: &str) -> String {
            let decoded = decode_line(request_line.trim_end()).expect("valid request");
            assert_eq!(decoded.kind, MessageKind::Command);
            let seq = decoded.seq;
            let command = match Command::parse(&decoded.body) {
                Ok(command) => command,
                Err(_) => return encode_error(seq, "bad_args", "").expect("error"),
            };
            if command.validate().is_err() {
                return encode_error(seq, "bad_args", "").expect("error");
            }
            let ok = |body: String| encode_ok(seq, &body).expect("ok");
            let err = |code: &str, detail: &str| encode_error(seq, code, detail).expect("err");
            match command {
                Command::Ping => ok("PING".to_owned()),
                Command::Info => ok(
                    "INFO proto=1 fw=0.4.0-dev board=rp2040 caps=debug_stream,led,cal_status,cal_read,cal_start,cal_stage"
                        .to_owned(),
                ),
                Command::Status => ok(
                    "STATUS state=RUNNING cal_load=file sensor=ok debug_stream=1 led_watch=0"
                        .to_owned(),
                ),
                Command::CalStatus => match &self.calibration {
                    Some(data) => ok(format!(
                        "CAL STATUS present=1 bytes={} crc32={:08X}",
                        data.len(),
                        crc32(data)
                    )),
                    None => ok("CAL STATUS present=0 bytes=0 crc32=00000000".to_owned()),
                },
                Command::CalRead { offset, length } => {
                    let Some(data) = &self.calibration else {
                        return err("no_calibration", "");
                    };
                    let end = offset.saturating_add(u32::from(length));
                    if end > data.len() as u32 {
                        return err(
                            "out_of_range",
                            &format!(
                                "offset={offset} len={length} total={}",
                                data.len()
                            ),
                        );
                    }
                    let chunk = &data[offset as usize..end as usize];
                    ok(format!(
                        "CAL READ offset={offset} len={} total={} crc32={:08X} data={}",
                        chunk.len(),
                        data.len(),
                        crc32(data),
                        hex(chunk)
                    ))
                }
                Command::CalStart => {
                    if self.stage.is_some() || self.calibrating {
                        err("busy", "")
                    } else {
                        ok("CAL START".to_owned())
                    }
                }
                Command::CalStageBegin {
                    total_bytes,
                    crc32,
                } => {
                    if self.stage.is_some() {
                        return err("stage_active", "");
                    }
                    if self.calibrating {
                        return err("busy", "");
                    }
                    self.stage = Some(Stage {
                        total_bytes,
                        crc32,
                        data: Vec::new(),
                    });
                    ok("CAL STAGE BEGIN next=0".to_owned())
                }
                Command::CalStageWrite { offset, data } => {
                    let Some(stage) = &mut self.stage else {
                        return err("no_stage", "");
                    };
                    let end = offset.saturating_add(data.len() as u32);
                    if offset != stage.data.len() as u32 || end > stage.total_bytes {
                        return err("out_of_range", &format!("offset={offset}"));
                    }
                    stage.data.extend_from_slice(&data);
                    ok(format!("CAL STAGE WRITE next={}", stage.data.len()))
                }
                Command::CalStageCommit => {
                    let Some(stage) = self.stage.take() else {
                        return err("no_stage", "");
                    };
                    if stage.data.len() != stage.total_bytes as usize {
                        return err("stage_incomplete", "");
                    }
                    let actual = crc32(&stage.data);
                    if actual != stage.crc32 {
                        return err("stage_crc_mismatch", "");
                    }
                    let bytes = stage.data.len();
                    self.calibration = Some(stage.data);
                    ok(format!(
                        "CAL STAGE COMMIT bytes={bytes} crc32={actual:08X}"
                    ))
                }
                Command::CalStageAbort => {
                    self.stage = None;
                    ok("CAL STAGE ABORT".to_owned())
                }
                other => err("unknown_command", other.name()),
            }
        }
    }

    fn exchange(
        client: &mut ProtocolClient,
        device: &mut MockDevice,
        command: &Command,
        now_ms: u64,
        confirmed: bool,
    ) -> LineOutcome {
        let request = if confirmed {
            client.begin_confirmed(command, now_ms)
        } else {
            client.begin(command, now_ms)
        }
        .expect("start request");
        let reply = device.handle(&request.line);
        client.handle_line(&reply, now_ms + 1)
    }

    fn expect_ok(outcome: LineOutcome) -> Reply {
        match outcome {
            LineOutcome::Reply(reply) => reply,
            other => panic!("expected OK reply, got {other:?}"),
        }
    }

    fn expect_error(outcome: LineOutcome) -> crate::proto_client::DeviceError {
        match outcome {
            LineOutcome::DeviceError(error) => error,
            other => panic!("expected ERR reply, got {other:?}"),
        }
    }

    #[test]
    fn crc32_matches_standard_test_vectors() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32(b""), 0);
    }

    #[test]
    fn plans_round_trip_backup_and_restore_through_mock_device() {
        let mut device = MockDevice {
            calibration: Some((0..150u32).map(|value| (value % 251) as u8).collect()),
            ..MockDevice::default()
        };
        let original = device.calibration.clone().expect("calibration");
        let mut client = ProtocolClient::new();

        // Read-only status query gives size and CRC-32.
        let reply = expect_ok(exchange(
            &mut client,
            &mut device,
            &Command::CalStatus,
            0,
            false,
        ));
        let status = parse_cal_status(&reply).expect("cal status");
        assert!(status.present);
        assert_eq!(status.bytes, original.len() as u32);
        assert_eq!(status.crc32, crc32(&original));

        // Download in 64-byte chunks.
        let requests = build_backup_requests(status.bytes).expect("backup requests");
        assert_eq!(
            requests,
            [
                Command::CalRead {
                    offset: 0,
                    length: 64
                },
                Command::CalRead {
                    offset: 64,
                    length: 64
                },
                Command::CalRead {
                    offset: 128,
                    length: 22
                }
            ]
        );
        let mut chunks = Vec::new();
        for (index, request) in requests.iter().enumerate() {
            let reply = expect_ok(exchange(
                &mut client,
                &mut device,
                request,
                (index as u64 + 1) * 10,
                false,
            ));
            chunks.push(parse_cal_read(&reply).expect("cal read"));
        }
        let backup = assemble_backup(&chunks).expect("assemble backup");
        assert_eq!(backup, original);

        // A read past the end is reported as out_of_range without breaking the client.
        let reply = expect_error(exchange(
            &mut client,
            &mut device,
            &Command::CalRead {
                offset: 140,
                length: 16,
            },
            100,
            false,
        ));
        assert_eq!(reply.code, "out_of_range");

        // New image: restore plan has BEGIN + 2 WRITE chunks + COMMIT.
        let replacement: Vec<u8> = (0..100u32).map(|value| (value * 7) as u8).collect();
        let plan = build_restore_plan(&replacement).expect("restore plan");
        assert_eq!(plan.total_bytes, 100);
        assert_eq!(plan.crc32, crc32(&replacement));
        assert_eq!(plan.commands.len(), 4);
        assert!(matches!(
            plan.commands.first(),
            Some(Command::CalStageBegin { .. })
        ));
        assert!(matches!(
            plan.commands.last(),
            Some(Command::CalStageCommit)
        ));
        assert!(plan.commands.iter().all(Command::is_mutating));

        // Plain `begin` refuses the first mutating command; the device is untouched.
        assert_eq!(
            client.begin(&plan.commands[0], 200).expect_err("gate"),
            crate::proto_client::ClientError::ConfirmationRequired("CAL STAGE BEGIN")
        );
        assert_eq!(device.calibration.as_deref(), Some(original.as_slice()));

        for (index, command) in plan.commands.iter().enumerate() {
            expect_ok(exchange(
                &mut client,
                &mut device,
                command,
                200 + index as u64,
                true,
            ));
        }
        assert_eq!(device.calibration.as_deref(), Some(replacement.as_slice()));
        assert!(device.stage.is_none());

        // Status now reports the restored image.
        let reply = expect_ok(exchange(
            &mut client,
            &mut device,
            &Command::CalStatus,
            300,
            false,
        ));
        let status = parse_cal_status(&reply).expect("cal status");
        assert_eq!(status.bytes, replacement.len() as u32);
        assert_eq!(status.crc32, crc32(&replacement));
    }

    #[test]
    fn failed_commit_and_abort_leave_existing_calibration_intact() {
        let original: Vec<u8> = (0..36u8).collect();
        let mut device = MockDevice {
            calibration: Some(original.clone()),
            ..MockDevice::default()
        };
        let mut client = ProtocolClient::new();

        // Restore with a CRC mismatch at commit (tampered chunk); the candidate
        // is longer than one chunk so incomplete/abort cases below have two writes.
        let candidate: Vec<u8> = (0..70u8).map(|value| value.wrapping_mul(3)).collect();
        let mut plan = build_restore_plan(&candidate).expect("plan");
        if let Some(Command::CalStageWrite { data, .. }) = plan
            .commands
            .iter_mut()
            .find(|command| matches!(command, Command::CalStageWrite { .. }))
        {
            data[0] ^= 0xFF;
        }
        for (index, command) in plan.commands.iter().enumerate() {
            let outcome = exchange(&mut client, &mut device, command, index as u64, true);
            if index + 1 == plan.commands.len() {
                assert_eq!(expect_error(outcome).code, "stage_crc_mismatch");
            } else {
                expect_ok(outcome);
            }
        }
        assert_eq!(device.calibration.as_deref(), Some(original.as_slice()));
        assert!(device.stage.is_none(), "failed commit discards staging");

        // Incomplete commit (only BEGIN + first chunk, then COMMIT).
        let plan = build_restore_plan(&candidate).expect("plan");
        expect_ok(exchange(
            &mut client,
            &mut device,
            &plan.commands[0],
            100,
            true,
        ));
        expect_ok(exchange(
            &mut client,
            &mut device,
            &plan.commands[1],
            101,
            true,
        ));
        let error = expect_error(exchange(
            &mut client,
            &mut device,
            &Command::CalStageCommit,
            102,
            true,
        ));
        assert_eq!(error.code, "stage_incomplete");
        assert_eq!(device.calibration.as_deref(), Some(original.as_slice()));

        // Abort mid-upload also keeps the old calibration.
        expect_ok(exchange(
            &mut client,
            &mut device,
            &plan.commands[0],
            110,
            true,
        ));
        expect_ok(exchange(
            &mut client,
            &mut device,
            &plan.commands[1],
            111,
            true,
        ));
        expect_ok(exchange(
            &mut client,
            &mut device,
            &Command::CalStageAbort,
            112,
            true,
        ));
        assert!(device.stage.is_none());
        assert_eq!(device.calibration.as_deref(), Some(original.as_slice()));

        // A full, untampered restore succeeds afterwards.
        for (index, command) in plan.commands.iter().enumerate() {
            expect_ok(exchange(
                &mut client,
                &mut device,
                command,
                200 + index as u64,
                true,
            ));
        }
        assert_eq!(device.calibration.as_deref(), Some(candidate.as_slice()));
    }

    #[test]
    fn transfer_helpers_reject_invalid_images_and_backups() {
        use CalibrationTransferError as Error;

        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(build_restore_plan(&[]).unwrap_err(), Error::EmptyImage);
        assert_eq!(build_backup_requests(0).unwrap_err(), Error::EmptyImage);
        let huge = vec![0u8; MAX_STAGED_CALIBRATION_BYTES as usize + 1];
        assert!(matches!(
            build_restore_plan(&huge).unwrap_err(),
            Error::TooLarge { .. }
        ));
        assert!(matches!(
            build_backup_requests(MAX_STAGED_CALIBRATION_BYTES + 1).unwrap_err(),
            Error::TooLarge { .. }
        ));

        let image = vec![0xAB; 70];
        let plan = build_restore_plan(&image).expect("plan");
        assert_eq!(plan.commands.len(), 4);
        assert_eq!(
            plan.commands[1],
            Command::CalStageWrite {
                offset: 0,
                data: vec![0xAB; 64]
            }
        );
        assert_eq!(
            plan.commands[2],
            Command::CalStageWrite {
                offset: 64,
                data: vec![0xAB; 6]
            }
        );

        let chunk = |offset: u32, total: u32, crc: u32, bytes: &[u8]| CalReadReply {
            offset,
            len: bytes.len() as u32,
            total,
            crc32: crc,
            data: bytes.to_vec(),
        };
        let full_crc = crc32(&image);
        assert_eq!(assemble_backup(&[]).unwrap_err(), Error::EmptyBackup);
        assert_eq!(
            assemble_backup(&[chunk(0, 70, full_crc, &[])]).unwrap_err(),
            Error::InvalidChunkLength { len: 0, max: 64 }
        );
        assert_eq!(
            assemble_backup(&[
                chunk(0, 70, full_crc, &image[..64]),
                chunk(60, 70, full_crc, &image[60..])
            ])
            .unwrap_err(),
            Error::NonContiguousBackup {
                expected: 64,
                offset: 60
            }
        );
        assert_eq!(
            assemble_backup(&[chunk(0, 70, full_crc, &image[..64])]).unwrap_err(),
            Error::IncompleteBackup {
                total: 70,
                received: 64
            }
        );
        assert_eq!(
            assemble_backup(&[
                chunk(0, 70, full_crc, &image[..64]),
                chunk(64, 71, full_crc, &image[64..])
            ])
            .unwrap_err(),
            Error::InconsistentBackup
        );
        assert!(matches!(
            assemble_backup(&[
                chunk(0, 70, full_crc ^ 1, &image[..64]),
                chunk(64, 70, full_crc ^ 1, &image[64..])
            ])
            .unwrap_err(),
            Error::BackupCrcMismatch { .. }
        ));
        let ok = assemble_backup(&[
            chunk(0, 70, full_crc, &image[..64]),
            chunk(64, 70, full_crc, &image[64..]),
        ])
        .expect("valid backup");
        assert_eq!(ok, image);
    }
}
