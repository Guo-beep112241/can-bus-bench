//! DAMIAO's four modes. MIT, position-velocity, velocity and force-position share one feedback
//! layout on `MST_ID`; one-to-four mode is a separate, undocumented layout kept for the fleet's
//! existing bench work and marked experimental.
//!
//! The motor's registers set PMAX, VMAX and TMAX, and every mode scales by them. A slot carries its
//! own copy, so a model whose registers were changed still reads correctly.

use super::{CommandFrame, Feedback, Uses};
use crate::catalog::{Command, ControlMode, Model};
use crate::slots::SlotConfig;
use can_frame::{Frame, Use};

const MIT_KP_MAX: f32 = 500.0;
const MIT_KD_MAX: f32 = 5.0;

pub struct DmDriver {
    mode: ControlMode,
    can_id: u16,
    master_id: u16,
    p_max_rad: f32,
    v_max_rad_s: f32,
    t_max_nm: f32,
    current_max_a: f32,
    timeout_us: u64,
    last: Option<(Feedback, u64)>,
}

impl DmDriver {
    pub fn new(model: Model, config: &SlotConfig, timeout: embassy_time::Duration) -> Self {
        Self {
            mode: config.mode,
            can_id: config.can_id,
            master_id: config.master_id,
            p_max_rad: config.p_max_rad,
            v_max_rad_s: config.v_max_rad_s,
            t_max_nm: config.t_max_nm,
            current_max_a: model.info().current_max_a,
            timeout_us: timeout.as_micros(),
            last: None,
        }
    }

    fn command_id(&self) -> u16 {
        match self.mode {
            ControlMode::Mit => self.can_id,
            ControlMode::PositionVelocity => 0x100 + self.can_id,
            ControlMode::Velocity => 0x200 + self.can_id,
            ControlMode::ForcePosition => 0x300 + self.can_id,
            ControlMode::DmMultiCurrent => self.can_id,
            _ => self.can_id,
        }
    }

    pub fn receive(&mut self, frame: &Frame, now_us: u64) -> bool {
        if self.mode == ControlMode::DmMultiCurrent {
            if frame.id() != 0x300 + self.can_id {
                return false;
            }
            let Some(feedback) = self.decode_multi(frame) else {
                return false;
            };
            self.last = Some((feedback, now_us));
            return true;
        }
        if frame.id() != self.master_id || frame.data().len() != 8 {
            return false;
        }
        let Some(feedback) = self.decode_mit(frame) else {
            return false;
        };
        self.last = Some((feedback, now_us));
        true
    }

    pub fn feedback(&self, now_us: u64) -> Option<Feedback> {
        self.last
            .filter(|(_, at)| now_us.saturating_sub(*at) <= self.timeout_us)
            .map(|(feedback, _)| feedback)
    }

    pub fn command(&self, command: Command) -> CommandFrame {
        match self.mode {
            ControlMode::Mit => {
                let Command::Mit {
                    position_rad,
                    velocity_rad_s,
                    kp,
                    kd,
                    torque_nm,
                } = command
                else {
                    return CommandFrame::None;
                };
                CommandFrame::Single(mit_command(
                    self.can_id,
                    [self.p_max_rad, self.v_max_rad_s, self.t_max_nm],
                    [position_rad, velocity_rad_s, kp, kd, torque_nm],
                ))
            }
            ControlMode::PositionVelocity => {
                let Command::Position {
                    position_rad,
                    velocity_rad_s,
                } = command
                else {
                    return CommandFrame::None;
                };
                let mut data = [0; 8];
                data[..4].copy_from_slice(&finite(position_rad).to_le_bytes());
                data[4..].copy_from_slice(&finite(velocity_rad_s).to_le_bytes());
                CommandFrame::Single(Frame::from_array(0x100 + self.can_id, data))
            }
            ControlMode::Velocity => {
                let Command::Speed(velocity_rad_s) = command else {
                    return CommandFrame::None;
                };
                let bytes = finite(velocity_rad_s).to_le_bytes();
                CommandFrame::Single(Frame::new(0x200 + self.can_id, &bytes).unwrap())
            }
            ControlMode::ForcePosition => {
                let Command::Hybrid {
                    position_rad,
                    velocity_rad_s,
                    current_a,
                } = command
                else {
                    return CommandFrame::None;
                };
                let mut data = [0; 8];
                data[..4].copy_from_slice(&finite(position_rad).to_le_bytes());
                let speed = (velocity_rad_s * 100.0).clamp(0.0, 10_000.0) as u16;
                data[4..6].copy_from_slice(&speed.to_le_bytes());
                let per_unit =
                    (current_a / self.current_max_a * 10_000.0).clamp(-10_000.0, 10_000.0);
                data[6..].copy_from_slice(&(per_unit as i16).to_le_bytes());
                CommandFrame::Single(Frame::from_array(0x300 + self.can_id, data))
            }
            ControlMode::DmMultiCurrent => {
                let Command::Current(current_a) = command else {
                    return CommandFrame::None;
                };
                let (id, slot) = if self.can_id <= 4 {
                    (0x3FE, self.can_id - 1)
                } else {
                    (0x4FE, self.can_id - 5)
                };
                CommandFrame::Shared {
                    id,
                    slot: slot as u8,
                    raw: (current_a.clamp(-self.current_max_a, self.current_max_a)
                        / self.current_max_a
                        * 16384.0) as i16,
                }
            }
            _ => CommandFrame::None,
        }
    }

    pub fn enable(&self) -> Option<Frame> {
        (self.mode != ControlMode::DmMultiCurrent).then(|| special(self.command_id(), 0xFC))
    }

    pub fn clear_error(&self) -> Option<Frame> {
        (self.mode != ControlMode::DmMultiCurrent).then(|| special(self.command_id(), 0xFB))
    }

    pub fn disable(&self) -> Option<Frame> {
        (self.mode != ControlMode::DmMultiCurrent).then(|| special(self.command_id(), 0xFD))
    }

    pub fn uses(&self, uses: &mut Uses) {
        if self.mode == ControlMode::DmMultiCurrent {
            let (id, slot) = if self.can_id <= 4 {
                (0x3FE, self.can_id - 1)
            } else {
                (0x4FE, self.can_id - 5)
            };
            uses.push(Use::Slot {
                id,
                slot: slot as u8,
                fd_tolerant: true,
            });
            uses.push(Use::Frame {
                id: 0x300 + self.can_id,
                fd_tolerant: true,
            });
            return;
        }
        uses.push(Use::Frame {
            id: self.command_id(),
            fd_tolerant: true,
        });
        uses.push_unique(Use::Frame {
            id: self.master_id,
            fd_tolerant: true,
        });
    }

    fn decode_mit(&self, frame: &Frame) -> Option<Feedback> {
        let b = frame.data();
        let p_max = self.p_max_rad;
        let v_max = self.v_max_rad_s;
        let t_max = self.t_max_nm;
        let p = u32::from(b[1]) << 8 | u32::from(b[2]);
        let v = u32::from(b[3]) << 4 | u32::from(b[4] >> 4);
        let t = u32::from(b[4] & 0xF) << 8 | u32::from(b[5]);
        Some(Feedback {
            position_rad: p as f32 * (2.0 * p_max) / 65535.0 - p_max,
            velocity_rad_s: v as f32 * (2.0 * v_max) / 4095.0 - v_max,
            torque_nm: t as f32 * (2.0 * t_max) / 4095.0 - t_max,
            current_a: 0.0,
            temperature_c: i16::from(b[6].max(b[7])),
            state: b[0] >> 4,
        })
    }

    fn decode_multi(&self, frame: &Frame) -> Option<Feedback> {
        let b = frame.data();
        let angle = u16::from_be_bytes([b[0], b[1]]);
        let centi_rpm = i16::from_be_bytes([b[2], b[3]]);
        let milliamps = i16::from_be_bytes([b[4], b[5]]);
        Some(Feedback {
            position_rad: wrap_turn(f32::from(angle) / 8192.0) * core::f32::consts::TAU,
            velocity_rad_s: f32::from(centi_rpm) / 100.0 * core::f32::consts::TAU / 60.0,
            current_a: f32::from(milliamps) / 1000.0,
            torque_nm: 0.0,
            temperature_c: i16::from(b[6]),
            state: 0,
        })
    }
}

fn wrap_turn(value: f32) -> f32 {
    let mut wrapped = value % 1.0;
    if wrapped < 0.0 {
        wrapped += 1.0;
    }
    wrapped
}

fn finite(value: f32) -> f32 {
    if value.is_finite() { value } else { 0.0 }
}

fn special(can_id: u16, tail: u8) -> Frame {
    Frame::from_array(can_id, [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, tail])
}

fn mit_command(can_id: u16, ranges: [f32; 3], targets: [f32; 5]) -> Frame {
    let [p_max, v_max, t_max] = ranges;
    let targets = if targets.iter().all(|target| target.is_finite()) {
        targets
    } else {
        [0.0; 5]
    };
    let [position_rad, velocity_rad_s, kp, kd, torque_nm] = targets;
    let p = ((position_rad.clamp(-p_max, p_max) + p_max) * 65535.0 / (2.0 * p_max) + 0.5) as u32;
    let v = ((velocity_rad_s.clamp(-v_max, v_max) + v_max) * 4095.0 / (2.0 * v_max) + 0.5) as u32;
    let kp = (kp.clamp(0.0, MIT_KP_MAX) * 4095.0 / MIT_KP_MAX + 0.5) as u32;
    let kd = (kd.clamp(0.0, MIT_KD_MAX) * 4095.0 / MIT_KD_MAX + 0.5) as u32;
    let t = ((torque_nm.clamp(-t_max, t_max) + t_max) * 4095.0 / (2.0 * t_max) + 0.5) as u32;
    let data = [
        (p >> 8) as u8,
        p as u8,
        (v >> 4) as u8,
        ((v & 0xF) << 4 | kp >> 8) as u8,
        kp as u8,
        (kd >> 4) as u8,
        ((kd & 0xF) << 4 | t >> 8) as u8,
        t as u8,
    ];
    Frame::from_array(can_id, data)
}
