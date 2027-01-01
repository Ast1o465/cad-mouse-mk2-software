//! Hardware-independent protocol and data-model helpers for CAD Mouse MK2.
//!
//! This crate intentionally contains no GUI code and no hardware I/O so that
//! HID report parsing, serial log parsing, filtering helpers and file formats
//! can be unit-tested without a connected mouse.

pub mod csv_log;
pub mod firmware_update;
pub mod hid;
pub mod led;
pub mod log;
pub mod profiles;
pub mod proto;
pub mod proto_calibration;
pub mod proto_cfg;
pub mod proto_client;
pub mod session;
pub mod stats;
