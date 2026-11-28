//! A declarative protocol for a motor whose manual this project does not carry. One command value
//! and up to four feedback fields cover the common hobby protocols; a multi-field command frame
//! needs a driver in this module instead.
//!
//! The descriptor travels from the GUI as 86 bytes of hex, is validated on the board, and runs in
//! the same 1 kHz loop as the built-in motors.

use super::{CommandFrame, Feedback, Uses};
use crate::catalog::{Command, OutputKind};
use crate::slots::ConfigError;
use can_frame::{Frame, Use};

/// Bytes of the wire descriptor, which must stay stable between GUI and firmware.
pub const CUSTOM_SPEC_LEN: usize = 86;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FieldType {
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    F32,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Endian {
    Little,
    Big,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FieldKind {
    Speed,
    Current,
    Torque,
    Temperature,
    Position,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Quantity {
    Current,
    Voltage,
    Torque,
    Speed,
    Position,
    Power,
}

impl Quantity {
    pub const fn output_kind(self) -> OutputKind {
        match self {
            Self::Current => OutputKind::Current,
            Self::Voltage => OutputKind::Voltage,
            Self::Torque => OutputKind::Torque,
            Self::Speed => OutputKind::Speed,
            Self::Position => OutputKind::Position,
            Self::Power => OutputKind::Power,
        }
    }

    const fn code(self) -> u8 {
        match self {
            Self::Current => 0,
            Self::Voltage => 1,
            Self::Torque => 2,
            Self::Speed => 3,
            Self::Position => 4,
            Self::Power => 5,
        }
    }

    fn from_code(code: u8) -> Option<Self> {
        Some(match code {
            0 => Self::Current,
            1 => Self::Voltage,
            2 => Self::Torque,
            3 => Self::Speed,
            4 => Self::Position,
            5 => Self::Power,
            _ => return None,
        })
    }
}

#[derive(Clone, Copy)]
pub struct CustomField {
    pub kind: FieldKind,
    pub offset: u8,
    pub ty: FieldType,
    pub endian: Endian,
    /// Physical = raw * scale + bias.
    pub scale: f32,
    pub bias: f32,
}

impl CustomField {
    pub const EMPTY: Self = Self {
        kind: FieldKind::Speed,
        offset: 0,
        ty: FieldType::I16,
        endian: Endian::Little,
        scale: 1.0,
        bias: 0.0,
    };

    const fn size(self) -> u8 {
        match self.ty {
            FieldType::I8 | FieldType::U8 => 1,
            FieldType::I16 | FieldType::U16 => 2,
            FieldType::I32 | FieldType::U32 | FieldType::F32 => 4,
        }
    }

    fn validate(self, len: u8) -> Result<(), ConfigError> {
        if self.offset.saturating_add(self.size()) > len {
            return Err(ConfigError::InvalidCustom("a field runs past its frame"));
        }
        if !self.scale.is_finite() || self.scale == 0.0 || !self.bias.is_finite() {
            return Err(ConfigError::InvalidCustom(
                "a field's scale is zero or not finite",
            ));
        }
        Ok(())
    }

    fn decode(self, data: &[u8]) -> Option<f32> {
        let raw = read_raw(data, self.offset as usize, self.ty, self.endian)?;
        Some(raw * self.scale + self.bias)
    }

    fn encode(self, data: &mut [u8], value: f32) -> Option<()> {
        if !value.is_finite() {
            return Some(());
        }
        let raw = (value - self.bias) / self.scale;
        write_raw(data, self.offset as usize, self.ty, self.endian, raw)
    }
}

#[derive(Clone, Copy)]
pub struct FrameBytes {
    pub len: u8,
    pub bytes: [u8; 8],
}

impl FrameBytes {
    pub const EMPTY: Self = Self {
        len: 0,
        bytes: [0; 8],
    };

    fn to_frame(self, id: u16) -> Option<Frame> {
        if self.len == 0 {
            None
        } else {
            Frame::new(id, &self.bytes[..usize::from(self.len)])
        }
    }
}

/// The descriptor. Keep the byte layout stable: GUI and firmware exchange `to_bytes`.
#[derive(Clone, Copy)]
pub struct CustomSpec {
    pub command_id: u16,
    pub feedback_id: u16,
    pub command_len: u8,
    pub quantity: Quantity,
    pub value: CustomField,
    pub enable: FrameBytes,
    pub disable: FrameBytes,
    pub feedback: [CustomField; 4],
    pub feedback_count: u8,
}

impl Default for CustomSpec {
    fn default() -> Self {
        Self {
            command_id: 0x200,
            feedback_id: 0x201,
            command_len: 8,
            quantity: Quantity::Current,
            value: CustomField {
                kind: FieldKind::Current,
                offset: 0,
                ty: FieldType::I16,
                endian: Endian::Little,
                scale: 20.0 / 16384.0,
                bias: 0.0,
            },
            enable: FrameBytes::EMPTY,
            disable: FrameBytes::EMPTY,
            feedback: [CustomField::EMPTY; 4],
            feedback_count: 0,
        }
    }
}

impl CustomSpec {
    pub fn validate(&self) -> Result<(), ConfigError> {
        if self.command_id > 0x7FF || self.feedback_id > 0x7FF {
            return Err(ConfigError::CanIdOutOfRange);
        }
        if self.command_len == 0 || self.command_len > 8 {
            return Err(ConfigError::InvalidCustom("command length is not 1 to 8"));
        }
        self.value.validate(self.command_len)?;
        if self.feedback_count > 4 {
            return Err(ConfigError::InvalidCustom("more than four feedback fields"));
        }
        for field in &self.feedback[..usize::from(self.feedback_count)] {
            field.validate(8)?;
        }
        if self.enable.len > 8 || self.disable.len > 8 {
            return Err(ConfigError::InvalidCustom(
                "an enable frame is longer than 8 bytes",
            ));
        }
        Ok(())
    }

    /// The wire form exchanged with the GUI.
    pub fn to_bytes(&self) -> [u8; CUSTOM_SPEC_LEN] {
        let mut out = [0; CUSTOM_SPEC_LEN];
        out[0] = 1;
        out[1..3].copy_from_slice(&self.command_id.to_le_bytes());
        out[3..5].copy_from_slice(&self.feedback_id.to_le_bytes());
        out[5] = self.command_len;
        out[6] = self.quantity.code();
        write_field(&mut out[7..19], &self.value);
        out[19] = self.enable.len;
        out[20..28].copy_from_slice(&self.enable.bytes);
        out[28] = self.disable.len;
        out[29..37].copy_from_slice(&self.disable.bytes);
        out[37] = self.feedback_count;
        for (index, field) in self.feedback.iter().enumerate() {
            let start = 38 + index * 12;
            write_field(&mut out[start..start + 12], field);
        }
        out
    }

    pub fn from_bytes(bytes: &[u8]) -> Result<Self, ConfigError> {
        if bytes.len() != CUSTOM_SPEC_LEN || bytes[0] != 1 {
            return Err(ConfigError::InvalidCustom("descriptor version or length"));
        }
        let quantity =
            Quantity::from_code(bytes[6]).ok_or(ConfigError::InvalidCustom("quantity code"))?;
        let mut feedback = [CustomField::EMPTY; 4];
        for (index, field) in feedback.iter_mut().enumerate() {
            let start = 38 + index * 12;
            *field = read_field(&bytes[start..start + 12])?;
        }
        let mut enable = FrameBytes::EMPTY;
        enable.len = bytes[19];
        enable.bytes.copy_from_slice(&bytes[20..28]);
        let mut disable = FrameBytes::EMPTY;
        disable.len = bytes[28];
        disable.bytes.copy_from_slice(&bytes[29..37]);
        let spec = Self {
            command_id: u16::from_le_bytes([bytes[1], bytes[2]]),
            feedback_id: u16::from_le_bytes([bytes[3], bytes[4]]),
            command_len: bytes[5],
            quantity,
            value: read_field(&bytes[7..19])?,
            enable,
            disable,
            feedback,
            feedback_count: bytes[37],
        };
        spec.validate()?;
        Ok(spec)
    }
}

pub struct CustomDriver {
    spec: CustomSpec,
    timeout_us: u64,
    last: Option<(Feedback, u64)>,
}

impl CustomDriver {
    pub fn new(spec: CustomSpec, timeout: embassy_time::Duration) -> Self {
        Self {
            spec,
            timeout_us: timeout.as_micros(),
            last: None,
        }
    }

    pub fn receive(&mut self, frame: &Frame, now_us: u64) -> bool {
        if frame.id() != self.spec.feedback_id {
            return false;
        }
        let mut feedback = Feedback::default();
        let data = frame.data();
        for field in &self.spec.feedback[..usize::from(self.spec.feedback_count)] {
            let Some(value) = field.decode(data) else {
                continue;
            };
            match field.kind {
                FieldKind::Speed => feedback.velocity_rad_s = value,
                FieldKind::Current => feedback.current_a = value,
                FieldKind::Torque => feedback.torque_nm = value,
                FieldKind::Temperature => feedback.temperature_c = value as i16,
                FieldKind::Position => feedback.position_rad = value,
            }
        }
        self.last = Some((feedback, now_us));
        true
    }

    pub fn feedback(&self, now_us: u64) -> Option<Feedback> {
        self.last
            .filter(|(_, at)| now_us.saturating_sub(*at) <= self.timeout_us)
            .map(|(feedback, _)| feedback)
    }

    pub fn command(&self, command: Command) -> CommandFrame {
        let value = match command {
            Command::Current(value)
            | Command::Voltage(value)
            | Command::Torque(value)
            | Command::Power(value)
            | Command::Speed(value) => value,
            Command::Position { position_rad, .. } => position_rad,
            Command::Mit { torque_nm, .. }
            | Command::Hybrid {
                current_a: torque_nm,
                ..
            } => torque_nm,
        };
        let mut data = [0; 8];
        if self
            .spec
            .value
            .encode(&mut data[..usize::from(self.spec.command_len)], value)
            .is_none()
        {
            return CommandFrame::None;
        }
        let Some(frame) = Frame::new(
            self.spec.command_id,
            &data[..usize::from(self.spec.command_len)],
        ) else {
            return CommandFrame::None;
        };
        CommandFrame::Single(frame)
    }

    pub fn enable(&self) -> Option<Frame> {
        self.spec.enable.to_frame(self.spec.command_id)
    }

    pub fn disable(&self) -> Option<Frame> {
        self.spec.disable.to_frame(self.spec.command_id)
    }

    pub fn uses(&self, uses: &mut Uses) {
        uses.push(Use::Frame {
            id: self.spec.command_id,
            fd_tolerant: true,
        });
        uses.push_unique(Use::Frame {
            id: self.spec.feedback_id,
            fd_tolerant: true,
        });
    }
}

fn read_field(bytes: &[u8]) -> Result<CustomField, ConfigError> {
    Ok(CustomField {
        kind: match bytes[0] {
            0 => FieldKind::Speed,
            1 => FieldKind::Current,
            2 => FieldKind::Torque,
            3 => FieldKind::Temperature,
            4 => FieldKind::Position,
            _ => return Err(ConfigError::InvalidCustom("feedback field kind")),
        },
        offset: bytes[1],
        ty: type_from_code(bytes[2])?,
        endian: match bytes[3] {
            0 => Endian::Little,
            1 => Endian::Big,
            _ => return Err(ConfigError::InvalidCustom("byte order")),
        },
        scale: f32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]),
        bias: f32::from_le_bytes([bytes[8], bytes[9], bytes[10], bytes[11]]),
    })
}

fn write_field(out: &mut [u8], field: &CustomField) {
    out[0] = match field.kind {
        FieldKind::Speed => 0,
        FieldKind::Current => 1,
        FieldKind::Torque => 2,
        FieldKind::Temperature => 3,
        FieldKind::Position => 4,
    };
    out[1] = field.offset;
    out[2] = type_code(field.ty);
    out[3] = match field.endian {
        Endian::Little => 0,
        Endian::Big => 1,
    };
    out[4..8].copy_from_slice(&field.scale.to_le_bytes());
    out[8..12].copy_from_slice(&field.bias.to_le_bytes());
}

const fn type_code(ty: FieldType) -> u8 {
    match ty {
        FieldType::I8 => 0,
        FieldType::U8 => 1,
        FieldType::I16 => 2,
        FieldType::U16 => 3,
        FieldType::I32 => 4,
        FieldType::U32 => 5,
        FieldType::F32 => 6,
    }
}

fn type_from_code(code: u8) -> Result<FieldType, ConfigError> {
    Ok(match code {
        0 => FieldType::I8,
        1 => FieldType::U8,
        2 => FieldType::I16,
        3 => FieldType::U16,
        4 => FieldType::I32,
        5 => FieldType::U32,
        6 => FieldType::F32,
        _ => return Err(ConfigError::InvalidCustom("field type")),
    })
}

fn read_raw(data: &[u8], offset: usize, ty: FieldType, endian: Endian) -> Option<f32> {
    let width = field_width(ty);
    let bytes = data.get(offset..offset + width)?;
    Some(match ty {
        FieldType::I8 => f32::from(bytes[0] as i8),
        FieldType::U8 => f32::from(bytes[0]),
        FieldType::I16 => f32::from(read_i16(bytes, endian)),
        FieldType::U16 => f32::from(read_u16(bytes, endian)),
        FieldType::I32 => read_i32(bytes, endian) as f32,
        FieldType::U32 => read_u32(bytes, endian) as f32,
        FieldType::F32 => read_f32(bytes, endian),
    })
}

fn write_raw(
    data: &mut [u8],
    offset: usize,
    ty: FieldType,
    endian: Endian,
    raw: f32,
) -> Option<()> {
    let width = field_width(ty);
    let target = data.get_mut(offset..offset + width)?;
    let raw = if raw.is_finite() { raw } else { 0.0 };
    match ty {
        FieldType::I8 => target[0] = (raw.clamp(-128.0, 127.0) as i8) as u8,
        FieldType::U8 => target[0] = raw.clamp(0.0, 255.0) as u8,
        FieldType::I16 => {
            let value = raw.clamp(f32::from(i16::MIN), f32::from(i16::MAX)) as i16;
            write_i16(target, value, endian);
        }
        FieldType::U16 => {
            let value = raw.clamp(0.0, f32::from(u16::MAX)) as u16;
            write_u16(target, value, endian);
        }
        FieldType::I32 => {
            let value = raw.clamp(i32::MIN as f32, i32::MAX as f32) as i32;
            write_i32(target, value, endian);
        }
        FieldType::U32 => {
            let value = raw.clamp(0.0, u32::MAX as f32) as u32;
            write_u32(target, value, endian);
        }
        FieldType::F32 => write_f32(target, raw, endian),
    }
    Some(())
}

const fn field_width(ty: FieldType) -> usize {
    match ty {
        FieldType::I8 | FieldType::U8 => 1,
        FieldType::I16 | FieldType::U16 => 2,
        FieldType::I32 | FieldType::U32 | FieldType::F32 => 4,
    }
}

fn read_i16(bytes: &[u8], endian: Endian) -> i16 {
    let pair = [bytes[0], bytes[1]];
    match endian {
        Endian::Little => i16::from_le_bytes(pair),
        Endian::Big => i16::from_be_bytes(pair),
    }
}

fn read_u16(bytes: &[u8], endian: Endian) -> u16 {
    let pair = [bytes[0], bytes[1]];
    match endian {
        Endian::Little => u16::from_le_bytes(pair),
        Endian::Big => u16::from_be_bytes(pair),
    }
}

fn read_i32(bytes: &[u8], endian: Endian) -> i32 {
    let array = [bytes[0], bytes[1], bytes[2], bytes[3]];
    match endian {
        Endian::Little => i32::from_le_bytes(array),
        Endian::Big => i32::from_be_bytes(array),
    }
}

fn read_u32(bytes: &[u8], endian: Endian) -> u32 {
    let array = [bytes[0], bytes[1], bytes[2], bytes[3]];
    match endian {
        Endian::Little => u32::from_le_bytes(array),
        Endian::Big => u32::from_be_bytes(array),
    }
}

fn read_f32(bytes: &[u8], endian: Endian) -> f32 {
    let array = [bytes[0], bytes[1], bytes[2], bytes[3]];
    match endian {
        Endian::Little => f32::from_le_bytes(array),
        Endian::Big => f32::from_be_bytes(array),
    }
}

fn write_i16(target: &mut [u8], value: i16, endian: Endian) {
    target.copy_from_slice(&match endian {
        Endian::Little => value.to_le_bytes(),
        Endian::Big => value.to_be_bytes(),
    });
}

fn write_u16(target: &mut [u8], value: u16, endian: Endian) {
    target.copy_from_slice(&match endian {
        Endian::Little => value.to_le_bytes(),
        Endian::Big => value.to_be_bytes(),
    });
}

fn write_i32(target: &mut [u8], value: i32, endian: Endian) {
    target.copy_from_slice(&match endian {
        Endian::Little => value.to_le_bytes(),
        Endian::Big => value.to_be_bytes(),
    });
}

fn write_u32(target: &mut [u8], value: u32, endian: Endian) {
    target.copy_from_slice(&match endian {
        Endian::Little => value.to_le_bytes(),
        Endian::Big => value.to_be_bytes(),
    });
}

fn write_f32(target: &mut [u8], value: f32, endian: Endian) {
    target.copy_from_slice(&match endian {
        Endian::Little => value.to_le_bytes(),
        Endian::Big => value.to_be_bytes(),
    });
}
