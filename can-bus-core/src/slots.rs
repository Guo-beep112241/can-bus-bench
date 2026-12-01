//! A motor's configuration, and the checks a mixed bus must pass before it runs.

use crate::bus::BusKind;
use crate::catalog::{ControlMode, Model, OutputKind};
use crate::pid::Gains;
use crate::protocol::custom::CustomSpec;

/// One configured motor. The slot table appends these in the order the user listed them; the
/// order is also the telemetry order and is independent of the CAN ID.
#[derive(Clone, Copy)]
pub struct SlotConfig {
    pub model: Model,
    pub mode: ControlMode,
    pub can_id: u16,
    /// DAMIAO's feedback ID. Unused for DJI and LK, and ignored by their drivers.
    pub master_id: u16,
    /// The test loop's output limit, in the mode's unit: A, V, Nm or normalised power.
    pub limit: f32,
    pub gains: Gains,
    /// DAMIAO MIT and feedback ranges, which must match the motor's registers.
    pub p_max_rad: f32,
    pub v_max_rad_s: f32,
    pub t_max_nm: f32,
    /// MIT mode's position and damping gains. Zero means the torque command alone drives the
    /// motor, which is how the speed loop uses MIT.
    pub mit_kp: f32,
    pub mit_kd: f32,
    pub custom: CustomSpec,
}

/// The part of a configuration the running loop keeps for every slot.
///
/// `SlotConfig` carries the custom descriptor for `CFG ADD`; the driver already owns its copy of
/// that descriptor, so the slot table stores only the fields `step` and the admin commands read.
#[derive(Clone, Copy)]
pub struct SlotSettings {
    pub model: Model,
    pub mode: ControlMode,
    pub can_id: u16,
    pub output_kind: OutputKind,
    /// `SlotConfig::effective_limit`, resolved when the motor is added.
    pub output_max: f32,
    pub gains: Gains,
    pub mit_kp: f32,
    pub mit_kd: f32,
}

/// Why a configuration cannot be used. Each variant names the field to correct.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ConfigError {
    UnsupportedMode,
    CanIdOutOfRange,
    MasterIdOutOfRange,
    InvalidLimit,
    InvalidGains,
    InvalidRange,
    InvalidCustom(&'static str),
    /// Two motors use one ID, or one slot of one shared frame.
    Conflict {
        id: u16,
    },
    TooManyMotors,
    Empty,
    MissingFeedback,
    /// The model has no documented CAN FD layout.
    NotFdCapable,
    /// The model offers the mode, but not on a CAN FD bus.
    ModeNotFdCapable,
}

impl SlotConfig {
    pub fn new(model: Model, mode: ControlMode, can_id: u16) -> Self {
        let info = model.info();
        let output = model.output_kind(mode).unwrap_or(OutputKind::Current);
        Self {
            model,
            mode,
            can_id,
            master_id: 0,
            limit: model.default_limit(mode),
            gains: Gains::default_for(output),
            p_max_rad: info.default_p_max_rad,
            v_max_rad_s: info.default_v_max_rad_s,
            t_max_nm: info.default_t_max_nm,
            mit_kp: 0.0,
            mit_kd: 0.0,
            custom: CustomSpec::default(),
        }
    }

    pub fn validate(&self) -> Result<(), ConfigError> {
        let info = self.model.info();
        if !info.modes.contains(&self.mode) {
            return Err(ConfigError::UnsupportedMode);
        }
        if self.can_id == 0 || self.can_id > 0x7FF {
            return Err(ConfigError::CanIdOutOfRange);
        }
        match self.model {
            Model::Gm6020 if !(1..=7).contains(&self.can_id) => {
                return Err(ConfigError::CanIdOutOfRange);
            }
            Model::DjiM3508 | Model::DjiM2006 if !(1..=8).contains(&self.can_id) => {
                return Err(ConfigError::CanIdOutOfRange);
            }
            Model::Custom => {
                if self.custom.feedback_id > 0x7FF {
                    return Err(ConfigError::MasterIdOutOfRange);
                }
                self.custom.validate()?;
            }
            _ if info.family == crate::catalog::Family::Dm => {
                if self.master_id > 0x7FF {
                    return Err(ConfigError::MasterIdOutOfRange);
                }
                let command_id = match self.mode {
                    ControlMode::Mit => self.can_id,
                    ControlMode::PositionVelocity => 0x100 + self.can_id,
                    ControlMode::Velocity => 0x200 + self.can_id,
                    ControlMode::ForcePosition => 0x300 + self.can_id,
                    ControlMode::DmMultiCurrent => self.can_id,
                    _ => return Err(ConfigError::UnsupportedMode),
                };
                if command_id > 0x7FF {
                    return Err(ConfigError::CanIdOutOfRange);
                }
                if self.mode == ControlMode::DmMultiCurrent && !(1..=8).contains(&self.can_id) {
                    return Err(ConfigError::CanIdOutOfRange);
                }
            }
            _ if info.family == crate::catalog::Family::Lk => {
                if !(1..=32).contains(&self.can_id) {
                    return Err(ConfigError::CanIdOutOfRange);
                }
                if self.mode == ControlMode::BroadcastTorque && self.can_id > 4 {
                    return Err(ConfigError::CanIdOutOfRange);
                }
            }
            _ => {}
        }
        if !self.limit.is_finite() || self.limit < 0.0 {
            return Err(ConfigError::InvalidLimit);
        }
        if !self.gains.valid() {
            return Err(ConfigError::InvalidGains);
        }
        if !self.mit_kp.is_finite()
            || !self.mit_kd.is_finite()
            || self.mit_kp < 0.0
            || self.mit_kd < 0.0
        {
            return Err(ConfigError::InvalidGains);
        }
        if !self.p_max_rad.is_finite()
            || !self.v_max_rad_s.is_finite()
            || !self.t_max_nm.is_finite()
            || self.p_max_rad <= 0.0
            || self.v_max_rad_s <= 0.0
            || self.t_max_nm <= 0.0
        {
            return Err(ConfigError::InvalidRange);
        }
        Ok(())
    }

    /// `validate`, plus the restrictions of running this motor on a classic or FD bus.
    pub fn validate_for_bus(&self, kind: BusKind) -> Result<(), ConfigError> {
        self.validate()?;
        if kind.is_fd() {
            if !self.model.supports_fd() {
                return Err(ConfigError::NotFdCapable);
            }
            if !self.model.fd_modes().contains(&self.mode) {
                return Err(ConfigError::ModeNotFdCapable);
            }
        }
        Ok(())
    }

    /// The fields the slot table keeps after the driver is built.
    pub fn settings(&self) -> SlotSettings {
        SlotSettings {
            model: self.model,
            mode: self.mode,
            can_id: self.can_id,
            output_kind: self.output_kind(),
            output_max: self.effective_limit(),
            gains: self.gains,
            mit_kp: self.mit_kp,
            mit_kd: self.mit_kd,
        }
    }

    /// What the speed loop drives for this slot.
    pub fn output_kind(&self) -> OutputKind {
        if self.model == Model::Custom {
            self.custom.quantity.output_kind()
        } else {
            self.model
                .output_kind(self.mode)
                .unwrap_or(OutputKind::Current)
        }
    }

    /// The output limit that makes the speed loop safe when the user did not set one.
    pub fn effective_limit(&self) -> f32 {
        if self.limit > 0.0 {
            self.limit
        } else {
            self.model.default_limit(self.mode)
        }
    }
}

impl Default for SlotConfig {
    fn default() -> Self {
        Self::new(Model::Gm6020, ControlMode::Current, 1)
    }
}
