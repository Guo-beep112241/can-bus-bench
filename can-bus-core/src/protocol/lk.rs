//! LingKong's single-motor frames on 0x140 + ID and its four-motor torque frame on 0x280. Every
//! field is little-endian. A command and its reply share one ID, so the loop keeps one command in
//! flight per motor; at 1 kHz the reply's documented 0.25 ms fits between ticks.
//!
//! Speed and position commands are rotor-side on a geared motor; `gear_ratio` converts the test's
//! output-shaft target. Replies are read as output-shaft values, which is the fleet's reading and
//! still needs a bench check on a geared model.

use super::{CommandFrame, Feedback, Uses};
use crate::catalog::{Command, ControlMode, Model};
use crate::slots::SlotConfig;
use can_frame::{Frame, Use};
use core::f32::consts::{PI, TAU};

#[derive(Clone, Copy)]
enum LkFamily {
    Mg,
    Mf,
    Ms,
}

pub struct LkDriver {
    family: LkFamily,
    mode: ControlMode,
    can_id: u16,
    gear_ratio: f32,
    current_max_a: f32,
    timeout_us: u64,
    last: Option<(Feedback, u64)>,
}

impl LkDriver {
    pub fn new(model: Model, config: &SlotConfig, timeout: embassy_time::Duration) -> Self {
        let family = match model {
            Model::LkMs9015 | Model::LkMs9025 => LkFamily::Ms,
            Model::LkMf9015 | Model::LkMf9025 => LkFamily::Mf,
            _ => LkFamily::Mg,
        };
        Self {
            family,
            mode: config.mode,
            can_id: config.can_id,
            gear_ratio: model.info().gear_ratio,
            current_max_a: model.info().current_max_a,
            timeout_us: timeout.as_micros(),
            last: None,
        }
    }

    pub fn receive(&mut self, frame: &Frame, now_us: u64) -> bool {
        if frame.id() != 0x140 + self.can_id || frame.data().len() != 8 {
            return false;
        }
        let Some(feedback) = self.decode(frame) else {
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
            ControlMode::Torque => {
                let Command::Current(current_a) = command else {
                    return CommandFrame::None;
                };
                CommandFrame::Single(frame(self.can_id, 0xA1, |data| {
                    data[4..6].copy_from_slice(&self.raw_current(current_a).to_le_bytes());
                }))
            }
            ControlMode::BroadcastTorque => {
                let Command::Current(current_a) = command else {
                    return CommandFrame::None;
                };
                let raw = (current_a / self.current_max_a * 2047.0).clamp(-2047.0, 2047.0);
                CommandFrame::Shared {
                    id: 0x280,
                    slot: (self.can_id - 1) as u8,
                    raw: raw as i16,
                }
            }
            ControlMode::Speed => {
                let Command::Speed(velocity_rad_s) = command else {
                    return CommandFrame::None;
                };
                let rotor_dps = velocity_rad_s * 180.0 / PI * self.gear_ratio;
                let speed = (rotor_dps * 100.0).clamp(i32::MIN as f32, i32::MAX as f32) as i32;
                let limit = self.raw_current(self.current_max_a);
                CommandFrame::Single(frame(self.can_id, 0xA2, |data| {
                    data[2..4].copy_from_slice(&limit.to_le_bytes());
                    data[4..8].copy_from_slice(&speed.to_le_bytes());
                }))
            }
            ControlMode::MultiTurn => {
                let Command::Position { position_rad, .. } = command else {
                    return CommandFrame::None;
                };
                let angle = self.rotor_centidegrees(position_rad);
                CommandFrame::Single(frame(self.can_id, 0xA3, |data| {
                    data[4..8].copy_from_slice(&angle.to_le_bytes());
                }))
            }
            ControlMode::MultiTurnLimited => {
                let Command::Position {
                    position_rad,
                    velocity_rad_s,
                } = command
                else {
                    return CommandFrame::None;
                };
                let angle = self.rotor_centidegrees(position_rad);
                let speed = (velocity_rad_s * 180.0 / PI * self.gear_ratio)
                    .clamp(0.0, u16::MAX as f32) as u16;
                CommandFrame::Single(frame(self.can_id, 0xA4, |data| {
                    data[2..4].copy_from_slice(&speed.to_le_bytes());
                    data[4..8].copy_from_slice(&angle.to_le_bytes());
                }))
            }
            ControlMode::SingleTurn => {
                let Command::Position { position_rad, .. } = command else {
                    return CommandFrame::None;
                };
                let angle = self.single_turn_centidegrees(position_rad);
                CommandFrame::Single(frame(self.can_id, 0xA5, |data| {
                    data[4..8].copy_from_slice(&angle.to_le_bytes());
                }))
            }
            ControlMode::SingleTurnLimited => {
                let Command::Position {
                    position_rad,
                    velocity_rad_s,
                } = command
                else {
                    return CommandFrame::None;
                };
                let angle = self.single_turn_centidegrees(position_rad);
                let speed = (velocity_rad_s * 180.0 / PI * self.gear_ratio)
                    .clamp(0.0, u16::MAX as f32) as u16;
                CommandFrame::Single(frame(self.can_id, 0xA6, |data| {
                    data[2..4].copy_from_slice(&speed.to_le_bytes());
                    data[4..8].copy_from_slice(&angle.to_le_bytes());
                }))
            }
            ControlMode::Incremental => {
                let Command::Position { position_rad, .. } = command else {
                    return CommandFrame::None;
                };
                let increment = self.rotor_centidegrees(position_rad);
                CommandFrame::Single(frame(self.can_id, 0xA7, |data| {
                    data[4..8].copy_from_slice(&increment.to_le_bytes());
                }))
            }
            ControlMode::IncrementalLimited => {
                let Command::Position {
                    position_rad,
                    velocity_rad_s,
                } = command
                else {
                    return CommandFrame::None;
                };
                let increment = self.rotor_centidegrees(position_rad);
                let speed = (velocity_rad_s * 180.0 / PI * self.gear_ratio)
                    .clamp(0.0, u16::MAX as f32) as u16;
                CommandFrame::Single(frame(self.can_id, 0xA8, |data| {
                    data[2..4].copy_from_slice(&speed.to_le_bytes());
                    data[4..8].copy_from_slice(&increment.to_le_bytes());
                }))
            }
            ControlMode::OpenLoop => {
                let Command::Power(power) = command else {
                    return CommandFrame::None;
                };
                let raw = (power.clamp(-1.0, 1.0) * 850.0) as i16;
                CommandFrame::Single(frame(self.can_id, 0xA0, |data| {
                    data[4..6].copy_from_slice(&raw.to_le_bytes());
                }))
            }
            _ => CommandFrame::None,
        }
    }

    pub fn enable(&self) -> Frame {
        command(self.can_id, 0x88)
    }

    pub fn disable(&self) -> Frame {
        command(self.can_id, 0x80)
    }

    pub fn clear_error(&self) -> Frame {
        command(self.can_id, 0x9B)
    }

    pub fn uses(&self, uses: &mut Uses) {
        if self.mode == ControlMode::BroadcastTorque {
            uses.push(Use::Slot {
                id: 0x280,
                slot: (self.can_id - 1) as u8,
                fd_tolerant: false,
            });
        } else {
            // Command and reply share one ID, so it is one use.
            uses.push(Use::Frame {
                id: 0x140 + self.can_id,
                fd_tolerant: false,
            });
            return;
        }
        uses.push(Use::Frame {
            id: 0x140 + self.can_id,
            fd_tolerant: false,
        });
    }

    fn raw_current(&self, current_a: f32) -> i16 {
        let max = self.current_max_a;
        (current_a.clamp(-max, max) / max * 2048.0) as i16
    }

    fn rotor_centidegrees(&self, position_rad: f32) -> i32 {
        let degrees = position_rad * 180.0 / PI * self.gear_ratio * 100.0;
        degrees.clamp(i32::MIN as f32, i32::MAX as f32) as i32
    }

    fn single_turn_centidegrees(&self, position_rad: f32) -> u32 {
        let turns = wrap_turn(position_rad / TAU);
        let counts = turns * 36_000.0 * self.gear_ratio;
        counts.clamp(0.0, u32::MAX as f32) as u32
    }

    fn decode(&self, frame: &Frame) -> Option<Feedback> {
        let b = frame.data();
        let command = b[0];
        let known = matches!(command, 0x9C | 0xA0..=0xA8);
        if !known {
            return None;
        }
        let temperature_c = i16::from(b[1] as i8);
        let current_raw = i16::from_le_bytes([b[2], b[3]]);
        // 0xA0 reports power, not current; leave current at zero so the plot does not invent amps.
        let current_a = if command == 0xA0 {
            0.0
        } else {
            match self.family {
                LkFamily::Mg => f32::from(current_raw) / 2048.0 * 33.0,
                LkFamily::Mf => f32::from(current_raw) / 2048.0 * 16.5,
                LkFamily::Ms => f32::from(current_raw) / 1000.0,
            }
        };
        let speed_dps = i16::from_le_bytes([b[4], b[5]]);
        let encoder = u16::from_le_bytes([b[6], b[7]]);
        Some(Feedback {
            position_rad: f32::from(encoder) / 65536.0 * TAU,
            velocity_rad_s: f32::from(speed_dps) * TAU / 360.0,
            current_a,
            torque_nm: 0.0,
            temperature_c,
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

fn frame(can_id: u16, command: u8, fill: impl FnOnce(&mut [u8; 8])) -> Frame {
    let mut data = [0; 8];
    data[0] = command;
    fill(&mut data);
    Frame::from_array(0x140 + can_id, data)
}

fn command(can_id: u16, command: u8) -> Frame {
    Frame::from_array(0x140 + can_id, [command, 0, 0, 0, 0, 0, 0, 0])
}
