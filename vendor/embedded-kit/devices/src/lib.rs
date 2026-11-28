//! The device layer: each external device's protocol, one module each. A module knows its device's
//! IDs, builds its frames and decodes its replies. Device helpers enforce protocol lifecycle and
//! feedback freshness; the caller owns transport and application behavior. All of it builds on
//! the host, where `cargo test` here runs its tests.
//!
//! - `motor`: every motor model on the CAN buses, one struct each. See README.md.
//! - `bmi088`: the IMU, the one module that does I/O, over embedded-hal's SPI traits.
//! - `dr16`: the remote's DBUS frame and its per-key press tracking.
//! - `Expiring`: an input's latest value, readable only until its timeout passes.
//!
//! No trait spans them: each motor differs in how it is commanded, enabled and kept on the bus
//! (DJI's shared frames, the MG4010's one frame in flight, the DAMIAO's revive), which a common
//! shape would hide.

#![no_std]
#![forbid(unsafe_code)]

pub mod bmi088;
pub mod dr16;
mod expiring;
pub mod motor;

pub use expiring::Expiring;
