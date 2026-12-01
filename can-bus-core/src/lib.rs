//! The reusable part of the CAN bus test platform: every motor protocol in one place, the slot
//! table that mixes them on one bus, and the speed test loop the firmware runs. It builds on the
//! host, where `cargo test` checks the protocol frames and the configuration rules, and on the
//! MCU, where the firmware only wires USB, CAN and this crate together.
//!
//! - `catalog`: the motor models and the control modes each one offers.
//! - `protocol`: frame encoding and decoding, one module per vendor.
//! - `slots`: a motor's configuration, and the checks a bus of mixed motors must pass.
//! - `app`: the slot table, command grouping, PID, statistics and telemetry.
//!
//! The protocol modules own every byte on the wire. Firmware and GUI never build a motor frame
//! themselves.

#![no_std]
#![forbid(unsafe_code)]

pub mod app;
pub mod bus;
pub mod catalog;
pub mod pid;
pub mod protocol;
pub mod slots;
pub mod stats;
pub mod telemetry;

pub use app::{App, FrameQueue, MAX_MOTORS, StartError};
pub use bus::{Bus, BusKind, BusMask, to_classic, to_fd};
pub use catalog::Command;
pub use catalog::{ControlMode, Family, Model, ModelInfo, OutputKind};
pub use pid::{Gains, SpeedPid};
pub use protocol::{CommandFrame, Driver, Feedback};
pub use slots::{ConfigError, SlotConfig, SlotSettings};
