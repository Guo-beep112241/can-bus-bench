//! Motor models and the control modes each one offers. Ranges here are the protocol's, not the
//! driver's thermal limit: the test's per-motor output limit starts below them.

use crate::bus::BusKind;

/// The vendor family, which decides how a mode becomes a frame.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Family {
    Dji,
    Dm,
    Lk,
    Custom,
}

/// A motor model whose protocol this crate knows.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Model {
    Gm6020,
    DjiM3508,
    DjiM2006,
    Dm4310,
    Dm4310P,
    Dm4340,
    Dm4340P,
    Dm6248P,
    Dm8009,
    Dm8009P,
    LkMg4005,
    LkMg4010,
    LkMg5010,
    LkMg6010,
    LkMg8016,
    LkMg10015,
    LkMf9015,
    LkMf9025,
    LkMs9015,
    LkMs9025,
    Custom,
}

/// A control mode, named as the motor's manual names it. The same wire name can mean different
/// bytes for different families; the slot's model chooses the driver.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ControlMode {
    Current,
    Voltage,
    Mit,
    PositionVelocity,
    Velocity,
    ForcePosition,
    DmMultiCurrent,
    Torque,
    Speed,
    MultiTurn,
    MultiTurnLimited,
    SingleTurn,
    SingleTurnLimited,
    Incremental,
    IncrementalLimited,
    OpenLoop,
    BroadcastTorque,
    Custom,
}

/// What the speed loop drives, which fixes the unit of a motor's target and open-loop value.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum OutputKind {
    /// Amps.
    Current,
    /// Volts.
    Voltage,
    /// Newton metres.
    Torque,
    /// MS drivers' open-loop power, -1.0 to 1.0.
    Power,
    /// Radians per second, sent straight to a motor with its own speed loop.
    Speed,
    /// Radians at the output shaft, from a speed ramp.
    Position,
    /// A DAMIAO MIT frame: position, velocity, gains and torque.
    Mit,
    /// A DAMIAO force-position frame: position, velocity limit and current.
    Hybrid,
}

/// A model's protocol facts. `gear_ratio` is rotor turns per output turn; it is 1 for direct
/// drives and for DAMIAO, whose protocol is already at the output shaft.
#[derive(Clone, Copy)]
pub struct ModelInfo {
    pub model: Model,
    pub key: &'static str,
    pub label: &'static str,
    pub family: Family,
    pub modes: &'static [ControlMode],
    pub max_rpm: f32,
    pub gear_ratio: f32,
    pub current_max_a: f32,
    pub voltage_max_v: f32,
    pub torque_max_nm: f32,
    pub default_p_max_rad: f32,
    pub default_v_max_rad_s: f32,
    pub default_t_max_nm: f32,
}

const GM_MODES: &[ControlMode] = &[ControlMode::Current, ControlMode::Voltage];
const ESC_MODES: &[ControlMode] = &[ControlMode::Current];
const DM_MODES: &[ControlMode] = &[
    ControlMode::Mit,
    ControlMode::PositionVelocity,
    ControlMode::Velocity,
    ControlMode::ForcePosition,
    ControlMode::DmMultiCurrent,
];
/// The DAMIAO modes with a documented CAN FD layout. One-to-four current uses a shared classic
/// frame and is experimental, so it stays off the FD buses.
const FD_DM_MODES: &[ControlMode] = &[
    ControlMode::Mit,
    ControlMode::PositionVelocity,
    ControlMode::Velocity,
    ControlMode::ForcePosition,
];
const LK_MODES: &[ControlMode] = &[
    ControlMode::Torque,
    ControlMode::Speed,
    ControlMode::MultiTurn,
    ControlMode::MultiTurnLimited,
    ControlMode::SingleTurn,
    ControlMode::SingleTurnLimited,
    ControlMode::Incremental,
    ControlMode::IncrementalLimited,
    ControlMode::BroadcastTorque,
];
const LK_MS_MODES: &[ControlMode] = &[
    ControlMode::OpenLoop,
    ControlMode::Speed,
    ControlMode::MultiTurn,
    ControlMode::MultiTurnLimited,
    ControlMode::SingleTurn,
    ControlMode::SingleTurnLimited,
    ControlMode::Incremental,
    ControlMode::IncrementalLimited,
];
const CUSTOM_MODES: &[ControlMode] = &[ControlMode::Custom];

impl Model {
    pub const ALL: &'static [Model] = &[
        Model::Gm6020,
        Model::DjiM3508,
        Model::DjiM2006,
        Model::Dm4310,
        Model::Dm4310P,
        Model::Dm4340,
        Model::Dm4340P,
        Model::Dm6248P,
        Model::Dm8009,
        Model::Dm8009P,
        Model::LkMg4005,
        Model::LkMg4010,
        Model::LkMg5010,
        Model::LkMg6010,
        Model::LkMg8016,
        Model::LkMg10015,
        Model::LkMf9015,
        Model::LkMf9025,
        Model::LkMs9015,
        Model::LkMs9025,
        Model::Custom,
    ];

    pub const fn info(self) -> ModelInfo {
        match self {
            Model::Gm6020 => ModelInfo {
                model: self,
                key: "GM6020",
                label: "DJI GM6020",
                family: Family::Dji,
                modes: GM_MODES,
                max_rpm: 320.0,
                gear_ratio: 1.0,
                current_max_a: 3.0,
                voltage_max_v: 24.0,
                torque_max_nm: 3.0 * 0.741,
                default_p_max_rad: core::f32::consts::PI,
                default_v_max_rad_s: 30.0,
                default_t_max_nm: 3.0 * 0.741,
            },
            Model::DjiM3508 => ModelInfo {
                model: self,
                key: "M3508",
                label: "DJI M3508 + C620",
                family: Family::Dji,
                modes: ESC_MODES,
                max_rpm: 482.0,
                gear_ratio: 3591.0 / 187.0,
                current_max_a: 20.0,
                voltage_max_v: 24.0,
                torque_max_nm: 4.5,
                default_p_max_rad: core::f32::consts::PI,
                default_v_max_rad_s: 60.0,
                default_t_max_nm: 4.5,
            },
            Model::DjiM2006 => ModelInfo {
                model: self,
                key: "M2006",
                label: "DJI M2006 + C610",
                family: Family::Dji,
                modes: ESC_MODES,
                max_rpm: 500.0,
                gear_ratio: 36.0,
                current_max_a: 10.0,
                voltage_max_v: 24.0,
                torque_max_nm: 1.0,
                default_p_max_rad: core::f32::consts::PI,
                default_v_max_rad_s: 60.0,
                default_t_max_nm: 1.0,
            },
            Model::Dm4310 => dm_info(self, "DM4310", 200.0, 10.0, 10.261, 10.0, 30.0),
            Model::Dm4310P => dm_info(self, "DM4310P", 200.0, 10.0, 20.522, 12.5, 30.0),
            Model::Dm4340 => dm_info(self, "DM4340", 52.5, 40.0, 10.261, 28.0, 10.0),
            Model::Dm4340P => dm_info(self, "DM4340P", 52.5, 40.0, 10.261, 28.0, 10.0),
            Model::Dm6248P => dm_info(self, "DM6248P", 60.0, 48.0, 41.045, 30.0, 7.0),
            Model::Dm8009 => dm_info(self, "DM8009", 160.0, 9.0, 41.045, 20.0, 46.0),
            Model::Dm8009P => dm_info(self, "DM8009P", 168.0, 9.0, 41.045, 20.0, 46.0),
            Model::LkMg4005 => lk_info(self, "LKMG4005", 320.0, 10.0, 2.5, LK_MODES),
            Model::LkMg4010 => lk_info(self, "LKMG4010", 320.0, 10.0, 4.5, LK_MODES),
            Model::LkMg5010 => lk_info(self, "LKMG5010", 320.0, 10.0, 7.0, LK_MODES),
            Model::LkMg6010 => lk_info(self, "LKMG6010", 251.0, 6.0, 10.0, LK_MODES),
            Model::LkMg8016 => lk_info(self, "LKMG8016", 300.0, 6.0, 37.0, LK_MODES),
            Model::LkMg10015 => lk_info(self, "LKMG10015", 185.0, 10.0, 45.0, LK_MODES),
            Model::LkMf9015 => lk_info(self, "LKMF9015", 1085.0, 1.0, 3.4, LK_MODES),
            Model::LkMf9025 => lk_info(self, "LKMF9025", 710.0, 1.0, 4.5, LK_MODES),
            Model::LkMs9015 => lk_ms_info(self, "LKMS9015", 260.0, 2.7),
            Model::LkMs9025 => lk_ms_info(self, "LKMS9025", 150.0, 3.4),
            Model::Custom => ModelInfo {
                model: self,
                key: "CUSTOM",
                label: "Custom protocol",
                family: Family::Custom,
                modes: CUSTOM_MODES,
                max_rpm: 1000.0,
                gear_ratio: 1.0,
                current_max_a: 10.0,
                voltage_max_v: 24.0,
                torque_max_nm: 10.0,
                default_p_max_rad: core::f32::consts::PI,
                default_v_max_rad_s: 100.0,
                default_t_max_nm: 10.0,
            },
        }
    }

    pub fn from_key(key: &str) -> Option<Self> {
        Self::ALL
            .iter()
            .copied()
            .find(|model| model.info().key.eq_ignore_ascii_case(key))
    }

    /// The mode's output unit for this model, or `None` if the model does not offer the mode.
    pub fn output_kind(self, mode: ControlMode) -> Option<OutputKind> {
        if !self.info().modes.contains(&mode) {
            return None;
        }
        Some(match mode {
            ControlMode::Current | ControlMode::DmMultiCurrent | ControlMode::Torque => {
                OutputKind::Current
            }
            ControlMode::Voltage => OutputKind::Voltage,
            ControlMode::Mit => OutputKind::Mit,
            ControlMode::ForcePosition => OutputKind::Hybrid,
            ControlMode::PositionVelocity
            | ControlMode::MultiTurn
            | ControlMode::MultiTurnLimited
            | ControlMode::SingleTurn
            | ControlMode::SingleTurnLimited
            | ControlMode::Incremental
            | ControlMode::IncrementalLimited => OutputKind::Position,
            ControlMode::Velocity | ControlMode::Speed => OutputKind::Speed,
            ControlMode::OpenLoop => OutputKind::Power,
            ControlMode::BroadcastTorque => OutputKind::Current,
            ControlMode::Custom => OutputKind::Current,
        })
    }

    /// The default per-motor output limit, in the mode's unit. It is deliberately below the
    /// protocol's maximum: the test may run unattended while its user watches the bus.
    pub fn default_limit(self, mode: ControlMode) -> f32 {
        let info = self.info();
        match self.output_kind(mode) {
            Some(OutputKind::Voltage) => info.voltage_max_v,
            Some(OutputKind::Current) => match self {
                Model::Gm6020 => 1.62,
                Model::DjiM3508 => 2.0,
                Model::DjiM2006 => 1.0,
                _ if info.family == Family::Lk => (info.current_max_a * 0.2).min(4.0),
                _ => info.current_max_a * 0.2,
            },
            Some(OutputKind::Torque) => info.torque_max_nm * 0.2,
            Some(OutputKind::Mit) | Some(OutputKind::Hybrid) => info.torque_max_nm * 0.2,
            Some(OutputKind::Power) => 0.2,
            _ => 0.0,
        }
    }

    /// Whether the vendor documents this model as CAN FD capable. The seven DAMIAO J models are
    /// confirmed by their official selection material; DJI, LingKong and custom motors are not.
    pub const fn supports_fd(self) -> bool {
        matches!(
            self,
            Self::Dm4310
                | Self::Dm4310P
                | Self::Dm4340
                | Self::Dm4340P
                | Self::Dm6248P
                | Self::Dm8009
                | Self::Dm8009P
        )
    }

    /// The modes with a documented CAN FD layout; empty when the model is classic only.
    pub const fn fd_modes(self) -> &'static [ControlMode] {
        if self.supports_fd() { FD_DM_MODES } else { &[] }
    }

    /// The modes available on a bus of this kind.
    pub const fn modes_for(self, kind: BusKind) -> &'static [ControlMode] {
        match kind {
            BusKind::Classic => self.info().modes,
            BusKind::Fd => self.fd_modes(),
        }
    }
}

const fn dm_info(
    model: Model,
    key: &'static str,
    max_rpm: f32,
    gear_ratio: f32,
    current_max_a: f32,
    torque_max_nm: f32,
    v_max: f32,
) -> ModelInfo {
    ModelInfo {
        model,
        key,
        label: key,
        family: Family::Dm,
        modes: DM_MODES,
        max_rpm,
        gear_ratio,
        current_max_a,
        voltage_max_v: 48.0,
        torque_max_nm,
        default_p_max_rad: core::f32::consts::PI,
        default_v_max_rad_s: v_max,
        default_t_max_nm: torque_max_nm,
    }
}

const fn lk_info(
    model: Model,
    key: &'static str,
    max_rpm: f32,
    gear_ratio: f32,
    torque_max_nm: f32,
    modes: &'static [ControlMode],
) -> ModelInfo {
    ModelInfo {
        model,
        key,
        label: key,
        family: Family::Lk,
        modes,
        max_rpm,
        gear_ratio,
        current_max_a: 33.0,
        voltage_max_v: 48.0,
        torque_max_nm,
        default_p_max_rad: core::f32::consts::PI,
        default_v_max_rad_s: 100.0,
        default_t_max_nm: torque_max_nm,
    }
}

const fn lk_ms_info(
    model: Model,
    key: &'static str,
    max_rpm: f32,
    torque_max_nm: f32,
) -> ModelInfo {
    ModelInfo {
        model,
        key,
        label: key,
        family: Family::Lk,
        modes: LK_MS_MODES,
        max_rpm,
        gear_ratio: 1.0,
        current_max_a: 1.8,
        voltage_max_v: 24.0,
        torque_max_nm,
        default_p_max_rad: core::f32::consts::PI,
        default_v_max_rad_s: 100.0,
        default_t_max_nm: torque_max_nm,
    }
}

impl ControlMode {
    pub const ALL: &'static [ControlMode] = &[
        ControlMode::Current,
        ControlMode::Voltage,
        ControlMode::Mit,
        ControlMode::PositionVelocity,
        ControlMode::Velocity,
        ControlMode::ForcePosition,
        ControlMode::DmMultiCurrent,
        ControlMode::Torque,
        ControlMode::Speed,
        ControlMode::MultiTurn,
        ControlMode::MultiTurnLimited,
        ControlMode::SingleTurn,
        ControlMode::SingleTurnLimited,
        ControlMode::Incremental,
        ControlMode::IncrementalLimited,
        ControlMode::OpenLoop,
        ControlMode::BroadcastTorque,
        ControlMode::Custom,
    ];

    pub const fn key(self) -> &'static str {
        match self {
            Self::Current => "CURRENT",
            Self::Voltage => "VOLTAGE",
            Self::Mit => "MIT",
            Self::PositionVelocity => "POS_VEL",
            Self::Velocity => "VELOCITY",
            Self::ForcePosition => "FORCE_POS",
            Self::DmMultiCurrent => "DM_MULTI",
            Self::Torque => "TORQUE",
            Self::Speed => "SPEED",
            Self::MultiTurn => "MULTI_TURN",
            Self::MultiTurnLimited => "MULTI_TURN_LIMITED",
            Self::SingleTurn => "SINGLE_TURN",
            Self::SingleTurnLimited => "SINGLE_TURN_LIMITED",
            Self::Incremental => "INCREMENTAL",
            Self::IncrementalLimited => "INCREMENTAL_LIMITED",
            Self::OpenLoop => "OPEN_LOOP",
            Self::BroadcastTorque => "BROADCAST_TORQUE",
            Self::Custom => "CUSTOM",
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Current => "Current",
            Self::Voltage => "Voltage",
            Self::Mit => "MIT",
            Self::PositionVelocity => "Position + velocity",
            Self::Velocity => "Velocity",
            Self::ForcePosition => "Force + position",
            Self::DmMultiCurrent => "One-to-four current",
            Self::Torque => "Torque current",
            Self::Speed => "Speed",
            Self::MultiTurn => "Multi-turn position",
            Self::MultiTurnLimited => "Multi-turn, speed limited",
            Self::SingleTurn => "Single-turn position",
            Self::SingleTurnLimited => "Single-turn, speed limited",
            Self::Incremental => "Incremental position",
            Self::IncrementalLimited => "Incremental, speed limited",
            Self::OpenLoop => "Open-loop power",
            Self::BroadcastTorque => "Broadcast torque",
            Self::Custom => "Custom",
        }
    }

    pub fn from_key(key: &str) -> Option<Self> {
        Self::ALL
            .iter()
            .copied()
            .find(|mode| mode.key().eq_ignore_ascii_case(key))
    }

    /// The physical quantity a target and an open-loop value mean in this mode.
    pub const fn quantity_label(self) -> &'static str {
        match self {
            Self::Current | Self::DmMultiCurrent | Self::Torque | Self::BroadcastTorque => "A",
            Self::Voltage => "V",
            Self::OpenLoop => "x",
            _ => "rpm",
        }
    }
}

/// The command the test loop hands a driver for one motor this tick.
#[derive(Clone, Copy, Debug)]
pub enum Command {
    Current(f32),
    Voltage(f32),
    Torque(f32),
    Power(f32),
    Speed(f32),
    Position {
        position_rad: f32,
        velocity_rad_s: f32,
    },
    Mit {
        position_rad: f32,
        velocity_rad_s: f32,
        kp: f32,
        kd: f32,
        torque_nm: f32,
    },
    Hybrid {
        position_rad: f32,
        velocity_rad_s: f32,
        current_a: f32,
    },
}

impl Command {
    /// The one command value a shared frame carries, for the modes that use one.
    pub fn actuator(self) -> Option<f32> {
        match self {
            Self::Current(value)
            | Self::Voltage(value)
            | Self::Torque(value)
            | Self::Power(value) => Some(value),
            Self::Speed(value) => Some(value),
            Self::Position { .. } | Self::Mit { .. } | Self::Hybrid { .. } => None,
        }
    }
}
