//! Every motor protocol, in one place. A `Driver` owns its motor's frame layout and feedback
//! decoding; the test loop owns the bus. Nothing outside this module builds motor bytes.
//!
//! A motor that shares a command frame with up to three others returns `CommandFrame::Shared`,
//! which the loop collects into one frame. A motor with a frame of its own returns
//! `CommandFrame::Single`.

pub mod custom;
pub mod dji;
pub mod dm;
pub mod lk;

pub use custom::{CustomDriver, CustomSpec};

use crate::catalog::{Command, Model};
use can_frame::{Frame, Use};
use devices::motor::{DjiM2006, DjiM3508, Gm6020};
use embassy_time::Duration;

/// Feedback as the test loop sees it, in output-shaft units. Fields a protocol does not report
/// stay zero, and `state` is the vendor's own code, or 0 when it has none.
#[derive(Clone, Copy, Default, Debug)]
pub struct Feedback {
    pub position_rad: f32,
    pub velocity_rad_s: f32,
    pub current_a: f32,
    pub torque_nm: f32,
    pub temperature_c: i16,
    pub state: u8,
}

/// One motor's command bytes for one control tick.
#[derive(Clone, Copy, Debug)]
pub enum CommandFrame {
    /// A frame this motor owns.
    Single(Frame),
    /// One slot of a shared 8-byte frame; the loop sends the assembled frame.
    Shared { id: u16, slot: u8, raw: i16 },
    /// A mode whose frame was not built because its target is invalid.
    None,
}

/// The IDs and slots a configured motor uses. The slot table checks these across every motor
/// before the test starts, because a collision is a wiring fault that no runtime check can fix.
#[derive(Clone, Copy)]
pub struct Uses {
    items: [Use; 2],
    len: usize,
}

impl Uses {
    pub const EMPTY: Self = Self {
        items: [Use::Frame {
            id: 0,
            fd_tolerant: true,
        }; 2],
        len: 0,
    };

    pub fn push(&mut self, item: Use) {
        if self.len < self.items.len() {
            self.items[self.len] = item;
            self.len += 1;
        }
    }

    pub fn push_unique(&mut self, item: Use) {
        if self.items[..self.len]
            .iter()
            .any(|used| same_use(*used, item))
        {
            return;
        }
        self.push(item);
    }

    pub fn as_slice(&self) -> &[Use] {
        &self.items[..self.len]
    }
}

pub(crate) fn use_id(item: Use) -> u16 {
    match item {
        Use::Frame { id, .. } | Use::Slot { id, .. } | Use::FdFrame { id } => id,
    }
}

pub(crate) fn same_use(a: Use, b: Use) -> bool {
    if use_id(a) != use_id(b) {
        return false;
    }
    match (a, b) {
        (Use::Slot { slot: slot_a, .. }, Use::Slot { slot: slot_b, .. }) => slot_a == slot_b,
        // Every other pair on one ID is a conflict: a frame and a slot, a classic frame and an FD
        // frame, or two frames.
        _ => true,
    }
}

/// Whether this use's device survives an FD frame crossing its bus.
pub(crate) fn use_is_fd_tolerant(item: Use) -> bool {
    match item {
        Use::Frame { fd_tolerant, .. } | Use::Slot { fd_tolerant, .. } => fd_tolerant,
        Use::FdFrame { .. } => true,
    }
}

/// The per-model driver. A mode that changes the bytes is a variant or a field inside the vendor's
/// driver, never a runtime string.
pub enum Driver {
    Gm6020Current(Gm6020),
    Gm6020Voltage(Gm6020),
    M3508(DjiM3508),
    M2006(DjiM2006),
    Dm(dm::DmDriver),
    Lk(lk::LkDriver),
    Custom(CustomDriver),
}

impl Driver {
    /// `timeout` is how long a reply stays fresh. The caller has already validated the config.
    pub fn new(model: Model, timeout: Duration, config: &crate::slots::SlotConfig) -> Option<Self> {
        Some(match model {
            Model::Gm6020 => match config.mode {
                crate::catalog::ControlMode::Current => {
                    Self::Gm6020Current(Gm6020::new(config.can_id, timeout))
                }
                crate::catalog::ControlMode::Voltage => {
                    Self::Gm6020Voltage(Gm6020::new(config.can_id, timeout))
                }
                _ => return None,
            },
            Model::DjiM3508 => Self::M3508(DjiM3508::new(
                config.can_id,
                Model::DjiM3508.info().gear_ratio,
                timeout,
            )),
            Model::DjiM2006 => Self::M2006(DjiM2006::new(config.can_id, timeout)),
            _ if model.info().family == crate::catalog::Family::Dm => {
                Self::Dm(dm::DmDriver::new(model, config, timeout))
            }
            _ if model.info().family == crate::catalog::Family::Lk => {
                Self::Lk(lk::LkDriver::new(model, config, timeout))
            }
            Model::Custom => Self::Custom(CustomDriver::new(config.custom, timeout)),
            _ => return None,
        })
    }

    pub fn receive(&mut self, frame: &Frame, now_us: u64) -> bool {
        match self {
            Self::Gm6020Current(motor) | Self::Gm6020Voltage(motor) => {
                motor.receive(frame, instant(now_us))
            }
            Self::M3508(motor) => motor.receive(frame, instant(now_us)),
            Self::M2006(motor) => motor.receive(frame, instant(now_us)),
            Self::Dm(motor) => motor.receive(frame, now_us),
            Self::Lk(motor) => motor.receive(frame, now_us),
            Self::Custom(motor) => motor.receive(frame, now_us),
        }
    }

    pub fn feedback(&self, now_us: u64) -> Option<Feedback> {
        match self {
            Self::Gm6020Current(motor) | Self::Gm6020Voltage(motor) => {
                motor.feedback(instant(now_us)).map(|feedback| Feedback {
                    position_rad: feedback.angle_rad,
                    velocity_rad_s: feedback.velocity_rad_s,
                    current_a: feedback.current_a,
                    torque_nm: feedback.current_a * Gm6020::TORQUE_CONSTANT_NM_A,
                    temperature_c: i16::from(feedback.temperature_c),
                    state: 0,
                })
            }
            Self::M3508(motor) => motor.feedback(instant(now_us)).map(|feedback| Feedback {
                position_rad: feedback.angle_rad,
                velocity_rad_s: feedback.velocity_rad_s,
                current_a: feedback.current_a,
                torque_nm: 0.0,
                temperature_c: i16::from(feedback.temperature_c),
                state: 0,
            }),
            Self::M2006(motor) => motor.feedback(instant(now_us)).map(|feedback| Feedback {
                position_rad: feedback.angle_rad,
                velocity_rad_s: feedback.velocity_rad_s,
                current_a: feedback.current_a,
                torque_nm: 0.0,
                temperature_c: 0,
                state: 0,
            }),
            Self::Dm(motor) => motor.feedback(now_us),
            Self::Lk(motor) => motor.feedback(now_us),
            Self::Custom(motor) => motor.feedback(now_us),
        }
    }

    /// The command for one tick. `slot` is the motor's slot; a shared frame uses it to place its
    /// value. The mode is already fixed by the variant.
    pub fn command(&self, command: Command) -> CommandFrame {
        match self {
            Self::Gm6020Current(motor) => dji::gm_current(motor.id(), command),
            Self::Gm6020Voltage(motor) => dji::gm_voltage(motor.id(), command),
            Self::M3508(motor) => {
                let Some(value) = command.actuator() else {
                    return CommandFrame::None;
                };
                let id = if motor.id() <= 4 { 0x200 } else { 0x1FF };
                let slot = if motor.id() <= 4 {
                    motor.id() - 1
                } else {
                    motor.id() - 5
                };
                CommandFrame::Shared {
                    id,
                    slot: slot as u8,
                    raw: DjiM3508::raw_current(value),
                }
            }
            Self::M2006(motor) => {
                let Some(value) = command.actuator() else {
                    return CommandFrame::None;
                };
                let id = if motor.id() <= 4 { 0x200 } else { 0x1FF };
                let slot = if motor.id() <= 4 {
                    motor.id() - 1
                } else {
                    motor.id() - 5
                };
                CommandFrame::Shared {
                    id,
                    slot: slot as u8,
                    raw: DjiM2006::raw_current(value),
                }
            }
            Self::Dm(motor) => motor.command(command),
            Self::Lk(motor) => motor.command(command),
            Self::Custom(motor) => motor.command(command),
        }
    }

    /// Clears a latched fault before `enable`, where the protocol has such a frame.
    pub fn clear_error(&self) -> Option<Frame> {
        match self {
            Self::Dm(motor) => motor.clear_error(),
            Self::Lk(motor) => Some(motor.clear_error()),
            _ => None,
        }
    }

    pub fn enable(&self) -> Option<Frame> {
        match self {
            Self::Dm(motor) => motor.enable(),
            Self::Lk(motor) => Some(motor.enable()),
            Self::Custom(motor) => motor.enable(),
            _ => None,
        }
    }

    pub fn disable(&self) -> Option<Frame> {
        match self {
            Self::Dm(motor) => motor.disable(),
            Self::Lk(motor) => Some(motor.disable()),
            Self::Custom(motor) => motor.disable(),
            _ => None,
        }
    }

    /// The IDs this motor uses. A frame sent and a reply received on one ID is one use.
    pub fn uses(&self) -> Uses {
        let mut uses = Uses::EMPTY;
        match self {
            Self::Gm6020Current(motor) => dji::gm_uses(&mut uses, 0x1FE, 0x2FE, motor.id()),
            Self::Gm6020Voltage(motor) => {
                dji::gm_uses(&mut uses, 0x1FF, 0x2FF, motor.id());
            }
            Self::M3508(motor) => {
                if motor.id() <= 4 {
                    uses.push(Use::Slot {
                        id: 0x200,
                        slot: (motor.id() - 1) as u8,
                        fd_tolerant: false,
                    });
                } else {
                    uses.push(Use::Slot {
                        id: 0x1FF,
                        slot: (motor.id() - 5) as u8,
                        fd_tolerant: false,
                    });
                }
                uses.push(Use::Frame {
                    id: 0x200 + motor.id(),
                    fd_tolerant: false,
                });
            }
            Self::M2006(motor) => {
                if motor.id() <= 4 {
                    uses.push(Use::Slot {
                        id: 0x200,
                        slot: (motor.id() - 1) as u8,
                        fd_tolerant: false,
                    });
                } else {
                    uses.push(Use::Slot {
                        id: 0x1FF,
                        slot: (motor.id() - 5) as u8,
                        fd_tolerant: false,
                    });
                }
                uses.push(Use::Frame {
                    id: 0x200 + motor.id(),
                    fd_tolerant: false,
                });
            }
            Self::Dm(motor) => motor.uses(&mut uses),
            Self::Lk(motor) => motor.uses(&mut uses),
            Self::Custom(motor) => motor.uses(&mut uses),
        }
        uses
    }
}

pub fn instant(now_us: u64) -> embassy_time::Instant {
    embassy_time::Instant::from_micros(now_us)
}
