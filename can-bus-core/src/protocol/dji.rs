//! DJI's shared command frames. The C620, C610 and GM6020 each own a slot of an 8-byte frame;
//! the ESC keeps the last frame it saw, so every slot must be written every tick. All fields are
//! big-endian.

use super::{CommandFrame, Uses};
use crate::catalog::Command;
use can_frame::Use;

/// GM6020 current: IDs 1 to 4 go in 0x1FE and 5 to 7 in 0x2FE, ±16384 across ±3 A.
pub fn gm_current(id: u16, command: Command) -> CommandFrame {
    let Some(current_a) = command.actuator() else {
        return CommandFrame::None;
    };
    let (frame_id, slot) = if id <= 4 {
        (0x1FE, id - 1)
    } else {
        (0x2FE, id - 5)
    };
    CommandFrame::Shared {
        id: frame_id,
        slot: slot as u8,
        raw: raw_current(current_a, 3.0),
    }
}

/// GM6020 voltage: 0x1FF for IDs 1 to 4 and 0x2FF for 5 to 7, ±25000 across the supply's full
/// range. The manual gives the counts but not the volts; 24 V is the scale the existing test
/// firmwares use and the supply this board is specified for.
pub fn gm_voltage(id: u16, command: Command) -> CommandFrame {
    let Some(voltage_v) = command.actuator() else {
        return CommandFrame::None;
    };
    let (frame_id, slot) = if id <= 4 {
        (0x1FF, id - 1)
    } else {
        (0x2FF, id - 5)
    };
    CommandFrame::Shared {
        id: frame_id,
        slot: slot as u8,
        raw: raw_voltage(voltage_v, 24.0),
    }
}

/// A GM6020's uses: its slot of the current or voltage frame, and its reply on 0x204 + ID.
pub fn gm_uses(uses: &mut Uses, low: u16, high: u16, id: u16) {
    let (frame_id, slot) = if id <= 4 {
        (low, id - 1)
    } else {
        (high, id - 5)
    };
    uses.push(Use::Slot {
        id: frame_id,
        slot: slot as u8,
        fd_tolerant: false,
    });
    uses.push(Use::Frame {
        id: 0x204 + id,
        fd_tolerant: false,
    });
}

fn raw_current(current_a: f32, max_a: f32) -> i16 {
    if !current_a.is_finite() {
        return 0;
    }
    (current_a.clamp(-max_a, max_a) / max_a * 16384.0) as i16
}

fn raw_voltage(voltage_v: f32, max_v: f32) -> i16 {
    if !voltage_v.is_finite() {
        return 0;
    }
    (voltage_v.clamp(-max_v, max_v) / max_v * 25000.0) as i16
}
