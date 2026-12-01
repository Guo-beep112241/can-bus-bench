//! The GUI's own copies of a motor configuration and a telemetry sample. The wire formats stay in
//! `can-bus-core`; this module only turns them into something the UI and a JSON profile can hold.

use can_bus_core::catalog::{ControlMode, Model};
use can_bus_core::pid::Gains;
use can_bus_core::protocol::custom::{
    CUSTOM_SPEC_LEN, CustomSpec, Endian, FieldKind, FieldType, Quantity,
};
use can_bus_core::slots::{ConfigError, SlotConfig};
use can_bus_core::{App, Bus, BusKind, MAX_MOTORS};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

pub const MOTOR_FIELDS: [&str; 10] = [
    "target_rpm",
    "actual_rpm",
    "current_a",
    "torque_nm",
    "temp_c",
    "age_ms",
    "loss_permille",
    "accuracy_permille",
    "mae_rpm",
    "state",
];

pub const GLOBAL_FIELDS: [&str; 25] = [
    "seq",
    "t_ms",
    "config",
    "count",
    "running",
    "load_permille",
    "attempt_permille",
    "tx_ok",
    "tx_fail",
    "rx",
    "budget",
    "dt_max_us",
    "work_max_us",
    "overruns",
    "total_loss_permille",
    "telemetry_drop",
    "total_lost",
    "total_expected",
    "tec",
    "rec",
    "lec",
    "bus_off",
    "error_passive",
    "error_warning",
    "bus",
];

#[derive(Clone)]
pub struct MotorEntry {
    pub model: Model,
    pub mode: ControlMode,
    pub can_id: u16,
    pub master_id: u16,
    pub limit: f32,
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub p_max: f32,
    pub v_max: f32,
    pub t_max: f32,
    pub mit_kp: f32,
    pub mit_kd: f32,
    pub target: f32,
    pub open: f32,
    pub custom: CustomSpec,
}

impl MotorEntry {
    pub fn new(model: Model, can_id: u16) -> Self {
        let mode = model.info().modes[0];
        let mut entry = Self {
            model,
            mode,
            can_id,
            master_id: 0,
            limit: model.default_limit(mode),
            kp: 0.0,
            ki: 0.0,
            kd: 0.0,
            p_max: model.info().default_p_max_rad,
            v_max: model.info().default_v_max_rad_s,
            t_max: model.info().default_t_max_nm,
            mit_kp: 0.0,
            mit_kd: 0.0,
            target: 0.0,
            open: 0.0,
            custom: CustomSpec::default(),
        };
        entry.reset_gains();
        entry
    }

    pub fn set_model(&mut self, model: Model) {
        self.model = model;
        self.mode = model.info().modes[0];
        self.limit = model.default_limit(self.mode);
        self.p_max = model.info().default_p_max_rad;
        self.v_max = model.info().default_v_max_rad_s;
        self.t_max = model.info().default_t_max_nm;
        if model == Model::Custom {
            self.custom = CustomSpec::default();
        }
        self.reset_gains();
    }

    pub fn set_mode(&mut self, mode: ControlMode) {
        self.mode = mode;
        self.limit = self.model.default_limit(mode);
        self.reset_gains();
    }

    fn reset_gains(&mut self) {
        let output = self
            .model
            .output_kind(self.mode)
            .unwrap_or(can_bus_core::catalog::OutputKind::Current);
        let gains = Gains::default_for(output);
        self.kp = gains.kp;
        self.ki = gains.ki;
        self.kd = gains.kd;
    }

    pub fn config(&self) -> SlotConfig {
        let mut config = SlotConfig::new(self.model, self.mode, self.can_id);
        config.master_id = self.master_id;
        config.limit = self.limit;
        config.gains = Gains {
            kp: self.kp,
            ki: self.ki,
            kd: self.kd,
        };
        config.p_max_rad = self.p_max;
        config.v_max_rad_s = self.v_max;
        config.t_max_nm = self.t_max;
        config.mit_kp = self.mit_kp;
        config.mit_kd = self.mit_kd;
        config.custom = self.custom;
        config
    }

    pub fn wire_line(&self, bus: Bus) -> String {
        let mut line = format!(
            "{}CFG ADD {} {} {} {} {:.3} {:.5} {:.5} {:.5} {:.4} {:.4} {:.4}",
            bus_prefix(bus),
            self.model.info().key,
            self.mode.key(),
            self.can_id,
            self.master_id,
            self.limit,
            self.kp,
            self.ki,
            self.kd,
            self.p_max,
            self.v_max,
            self.t_max,
        );
        if self.model == Model::Custom {
            line.push(' ');
            line.push_str(&hex_encode(&self.custom.to_bytes()));
        }
        line
    }

    pub fn unit(&self) -> &'static str {
        self.mode.quantity_label()
    }
}

pub fn bus_prefix(bus: Bus) -> &'static str {
    match bus {
        Bus::Can1 => "",
        Bus::Can2 => "CAN2 ",
        Bus::Can3 => "CAN3 ",
    }
}

pub fn allowed_models(bus: Bus) -> impl Iterator<Item = Model> {
    Model::ALL
        .iter()
        .copied()
        .filter(move |model| bus.kind() == BusKind::Classic || model.supports_fd())
}

pub fn allowed_modes(model: Model, bus: Bus) -> &'static [ControlMode] {
    model.modes_for(bus.kind())
}

pub fn validate_entries(bus: Bus, entries: &[MotorEntry]) -> Result<(), String> {
    if entries.len() > bus.slots() {
        return Err(format!(
            "{} holds at most {} motors",
            bus.key(),
            bus.slots()
        ));
    }
    match bus {
        Bus::Can1 => validate_for::<64>(bus, entries),
        Bus::Can2 | Bus::Can3 => validate_for::<32>(bus, entries),
    }
}

fn validate_for<const SLOTS: usize>(bus: Bus, entries: &[MotorEntry]) -> Result<(), String> {
    let mut app = App::<SLOTS>::new(0, bus);
    for (index, entry) in entries.iter().enumerate() {
        app.add_motor(entry.config(), 0).map_err(|error| {
            format!(
                "motor {} ({}): {}",
                index + 1,
                entry.model.info().key,
                config_error(error)
            )
        })?;
    }
    Ok(())
}

pub fn config_error(error: ConfigError) -> String {
    match error {
        ConfigError::UnsupportedMode => "this model does not offer that mode".into(),
        ConfigError::CanIdOutOfRange => "CAN ID is outside this model's range".into(),
        ConfigError::MasterIdOutOfRange => "master ID is outside 0..0x7FF".into(),
        ConfigError::InvalidLimit => "limit must be finite and nonnegative".into(),
        ConfigError::InvalidGains => "gains must be finite and nonnegative".into(),
        ConfigError::InvalidRange => "p_max, v_max and t_max must be positive".into(),
        ConfigError::InvalidCustom(reason) => format!("custom descriptor: {reason}"),
        ConfigError::Conflict { id } => format!("CAN ID 0x{id:03X} is already used on this bus"),
        ConfigError::TooManyMotors => "no free motor slot".into(),
        ConfigError::Empty => "no motors configured".into(),
        ConfigError::MissingFeedback => "missing feedback".into(),
        ConfigError::NotFdCapable => "this model is not confirmed for CAN FD".into(),
        ConfigError::ModeNotFdCapable => "this mode is not available on CAN FD buses".into(),
    }
}

#[derive(Clone, Copy, Default)]
pub struct MotorSample {
    pub target: f32,
    pub actual: f32,
    pub current: f32,
    pub torque: f32,
    pub temp: i16,
    pub age: u16,
    pub loss: u16,
    pub accuracy: u16,
    pub mae: f32,
    pub state: u8,
}

#[derive(Clone, Default)]
pub struct Sample {
    pub bus: Bus,
    pub seq: u64,
    pub t_ms: u64,
    pub config_version: u32,
    pub count: usize,
    pub running: bool,
    pub load: u16,
    pub attempt: u16,
    pub tx_ok: u32,
    pub tx_fail: u32,
    pub rx: u32,
    pub budget: u32,
    pub dt_max_us: u32,
    pub work_max_us: u32,
    pub overruns: u32,
    pub total_loss: u16,
    pub telemetry_drop: u32,
    pub total_lost: u64,
    pub total_expected: u64,
    pub tec: u8,
    pub rec: u8,
    pub lec: u8,
    pub bus_off: bool,
    pub error_passive: bool,
    pub error_warning: bool,
    pub motors: Vec<MotorSample>,
}

impl Sample {
    pub fn parse(line: &str) -> Result<Self, String> {
        let fields: Vec<&str> = line.split(',').collect();
        if fields.len() < 25 || fields[0] != "$S" {
            return Err("not a $S sample".into());
        }
        let count = parse_usize(fields[4])?;
        let legacy_len = 25 + count * 10;
        let tagged_len = 26 + count * 10;
        let (bus, motor_base) = if fields.len() == tagged_len {
            let token = fields[25];
            let bus = Bus::from_token(token)
                .ok_or_else(|| format!("sample has unknown bus {token:?}"))?;
            (bus, 26)
        } else if fields.len() == legacy_len {
            // A v1 firmware line: one CAN1 bus and no bus field.
            (Bus::Can1, 25)
        } else {
            return Err(format!(
                "sample has {} fields, expected {legacy_len} or {tagged_len}",
                fields.len()
            ));
        };
        let mut sample = Self {
            bus,
            seq: parse_u64(fields[1])?,
            t_ms: parse_u64(fields[2])?,
            config_version: parse_u32(fields[3])?,
            count,
            running: parse_u32(fields[5])? != 0,
            load: parse_u16(fields[6])?,
            attempt: parse_u16(fields[7])?,
            tx_ok: parse_u32(fields[8])?,
            tx_fail: parse_u32(fields[9])?,
            rx: parse_u32(fields[10])?,
            budget: parse_u32(fields[11])?,
            dt_max_us: parse_u32(fields[12])?,
            work_max_us: parse_u32(fields[13])?,
            overruns: parse_u32(fields[14])?,
            total_loss: parse_u16(fields[15])?,
            telemetry_drop: parse_u32(fields[16])?,
            total_lost: parse_u64(fields[17])?,
            total_expected: parse_u64(fields[18])?,
            tec: parse_u8(fields[19])?,
            rec: parse_u8(fields[20])?,
            lec: parse_u8(fields[21])?,
            bus_off: parse_u32(fields[22])? != 0,
            error_passive: parse_u32(fields[23])? != 0,
            error_warning: parse_u32(fields[24])? != 0,
            motors: Vec::with_capacity(count),
        };
        for index in 0..count {
            let base = motor_base + index * 10;
            sample.motors.push(MotorSample {
                target: parse_f32(fields[base])?,
                actual: parse_f32(fields[base + 1])?,
                current: parse_f32(fields[base + 2])?,
                torque: parse_f32(fields[base + 3])?,
                temp: parse_i16(fields[base + 4])?,
                age: parse_u16(fields[base + 5])?,
                loss: parse_u16(fields[base + 6])?,
                accuracy: parse_u16(fields[base + 7])?,
                mae: parse_f32(fields[base + 8])?,
                state: parse_u8(fields[base + 9])?,
            });
        }
        Ok(sample)
    }
}

#[derive(Default)]
pub struct History {
    pub motors: Vec<VecDeque<[f64; 2]>>,
    pub target: VecDeque<[f64; 2]>,
}

impl History {
    pub fn resize(&mut self, count: usize) {
        self.motors.resize_with(count, VecDeque::new);
        if self.motors.len() > count {
            self.motors.truncate(count);
        }
    }

    pub fn push(&mut self, sample: &Sample) {
        let t = sample.t_ms as f64 / 1000.0;
        self.resize(sample.count);
        for (index, motor) in sample.motors.iter().enumerate() {
            if let Some(series) = self.motors.get_mut(index) {
                series.push_back([t, motor.actual as f64]);
                while series.front().is_some_and(|point| point[0] < t - 30.0) {
                    series.pop_front();
                }
            }
        }
        let target = sample
            .motors
            .first()
            .map_or(0.0, |motor| motor.target as f64);
        self.target.push_back([t, target]);
        while self.target.front().is_some_and(|point| point[0] < t - 30.0) {
            self.target.pop_front();
        }
    }

    pub fn clear(&mut self) {
        self.motors.clear();
        self.target.clear();
    }
}

#[derive(Serialize, Deserialize)]
pub struct Profile {
    pub version: u32,
    #[serde(default)]
    pub closed_loop: bool,
    #[serde(default)]
    pub target_all: f32,
    #[serde(default)]
    pub open_all: f32,
    #[serde(default)]
    pub motors: Vec<MotorProfile>,
    #[serde(default)]
    pub buses: Vec<BusProfile>,
}

#[derive(Serialize, Deserialize)]
pub struct BusProfile {
    pub bus: String,
    pub enabled: bool,
    pub closed_loop: bool,
    pub target_all: f32,
    pub open_all: f32,
}

#[derive(Serialize, Deserialize)]
pub struct MotorProfile {
    #[serde(default = "default_bus")]
    pub bus: String,
    pub model: String,
    pub mode: String,
    pub can_id: u16,
    pub master_id: u16,
    pub limit: f32,
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub p_max: f32,
    pub v_max: f32,
    pub t_max: f32,
    pub mit_kp: f32,
    pub mit_kd: f32,
    pub target: f32,
    pub open: f32,
    #[serde(default)]
    pub custom: String,
}

fn default_bus() -> String {
    Bus::Can1.key().into()
}

/// What one bus contributes to a saved profile.
pub struct BusSnapshot<'a> {
    pub bus: Bus,
    pub enabled: bool,
    pub closed_loop: bool,
    pub target_all: f32,
    pub open_all: f32,
    pub motors: &'a [MotorEntry],
}

/// One bus after a profile has been parsed.
pub struct LoadedBus {
    pub bus: Bus,
    pub enabled: bool,
    pub closed_loop: bool,
    pub target_all: f32,
    pub open_all: f32,
    pub motors: Vec<MotorEntry>,
}

impl Profile {
    pub fn capture(snapshots: &[BusSnapshot<'_>]) -> Self {
        let first = snapshots
            .iter()
            .find(|snapshot| snapshot.bus == Bus::Can1)
            .or_else(|| snapshots.first());
        Self {
            version: 2,
            closed_loop: first.is_none_or(|snapshot| snapshot.closed_loop),
            target_all: first.map_or(100.0, |snapshot| snapshot.target_all),
            open_all: first.map_or(0.0, |snapshot| snapshot.open_all),
            motors: snapshots
                .iter()
                .flat_map(|snapshot| {
                    snapshot.motors.iter().map(move |entry| MotorProfile {
                        bus: snapshot.bus.key().into(),
                        model: entry.model.info().key.into(),
                        mode: entry.mode.key().into(),
                        can_id: entry.can_id,
                        master_id: entry.master_id,
                        limit: entry.limit,
                        kp: entry.kp,
                        ki: entry.ki,
                        kd: entry.kd,
                        p_max: entry.p_max,
                        v_max: entry.v_max,
                        t_max: entry.t_max,
                        mit_kp: entry.mit_kp,
                        mit_kd: entry.mit_kd,
                        target: entry.target,
                        open: entry.open,
                        custom: hex_encode(&entry.custom.to_bytes()),
                    })
                })
                .collect(),
            buses: snapshots
                .iter()
                .map(|snapshot| BusProfile {
                    bus: snapshot.bus.key().into(),
                    enabled: snapshot.enabled,
                    closed_loop: snapshot.closed_loop,
                    target_all: snapshot.target_all,
                    open_all: snapshot.open_all,
                })
                .collect(),
        }
    }

    pub fn to_buses(&self) -> Result<Vec<LoadedBus>, String> {
        if self.version == 1 {
            let entries = self.motors.iter().enumerate().try_fold(
                Vec::with_capacity(self.motors.len()),
                |mut entries, (index, motor)| {
                    entries.push(self.entry_from(motor, Bus::Can1, index)?);
                    Ok::<_, String>(entries)
                },
            )?;
            validate_entries(Bus::Can1, &entries)?;
            return Ok(vec![LoadedBus {
                bus: Bus::Can1,
                enabled: true,
                closed_loop: self.closed_loop,
                target_all: self.target_all,
                open_all: self.open_all,
                motors: entries,
            }]);
        }
        if self.version != 2 {
            return Err(format!("profile version {} is not supported", self.version));
        }
        let mut loaded = Vec::with_capacity(Bus::ALL.len());
        for bus in Bus::ALL {
            let meta = self
                .buses
                .iter()
                .find(|profile| Bus::from_token(&profile.bus) == Some(bus));
            let mut entries = Vec::new();
            for (index, motor) in self.motors.iter().enumerate() {
                let motor_bus = Bus::from_token(&motor.bus)
                    .ok_or_else(|| format!("motor {}: unknown bus {}", index + 1, motor.bus))?;
                if motor_bus == bus {
                    entries.push(self.entry_from(motor, bus, index)?);
                }
            }
            validate_entries(bus, &entries)?;
            loaded.push(LoadedBus {
                bus,
                enabled: meta.map_or(bus == Bus::Can1, |meta| meta.enabled),
                closed_loop: meta.is_none_or(|meta| meta.closed_loop),
                target_all: meta.map_or(100.0, |meta| meta.target_all),
                open_all: meta.map_or(0.0, |meta| meta.open_all),
                motors: entries,
            });
        }
        Ok(loaded)
    }

    fn entry_from(
        &self,
        motor: &MotorProfile,
        bus: Bus,
        index: usize,
    ) -> Result<MotorEntry, String> {
        let model = Model::from_key(&motor.model)
            .ok_or_else(|| format!("motor {}: unknown model {}", index + 1, motor.model))?;
        let mode = ControlMode::from_key(&motor.mode)
            .ok_or_else(|| format!("motor {}: unknown mode {}", index + 1, motor.mode))?;
        if !allowed_modes(model, bus).contains(&mode) {
            return Err(format!(
                "motor {}: {} / {} is not available on {}",
                index + 1,
                model.info().key,
                mode.key(),
                bus.key()
            ));
        }
        let mut entry = MotorEntry::new(model, motor.can_id);
        entry.mode = mode;
        entry.master_id = motor.master_id;
        entry.limit = motor.limit;
        entry.kp = motor.kp;
        entry.ki = motor.ki;
        entry.kd = motor.kd;
        entry.p_max = motor.p_max;
        entry.v_max = motor.v_max;
        entry.t_max = motor.t_max;
        entry.mit_kp = motor.mit_kp;
        entry.mit_kd = motor.mit_kd;
        entry.target = motor.target;
        entry.open = motor.open;
        if model == Model::Custom {
            let bytes = hex_decode(&motor.custom)
                .ok_or_else(|| format!("motor {}: custom descriptor is not hex", index + 1))?;
            if bytes.len() != CUSTOM_SPEC_LEN {
                return Err(format!(
                    "motor {}: custom descriptor is not 86 bytes",
                    index + 1
                ));
            }
            entry.custom = CustomSpec::from_bytes(&bytes)
                .map_err(|error| format!("motor {}: {}", index + 1, config_error(error)))?;
        }
        Ok(entry)
    }
}

pub fn hex_encode(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len() * 2);
    for byte in bytes {
        out.push_str(&format!("{byte:02x}"));
    }
    out
}

pub fn hex_decode(text: &str) -> Option<Vec<u8>> {
    let clean: String = text.chars().filter(|c| !c.is_whitespace()).collect();
    if !clean.len().is_multiple_of(2) {
        return None;
    }
    let mut out = Vec::with_capacity(clean.len() / 2);
    let bytes = clean.as_bytes();
    for index in 0..bytes.len() / 2 {
        let high = nibble(bytes[index * 2])?;
        let low = nibble(bytes[index * 2 + 1])?;
        out.push(high << 4 | low);
    }
    Some(out)
}

fn nibble(byte: u8) -> Option<u8> {
    match byte {
        b'0'..=b'9' => Some(byte - b'0'),
        b'a'..=b'f' => Some(byte - b'a' + 10),
        b'A'..=b'F' => Some(byte - b'A' + 10),
        _ => None,
    }
}

pub fn bytes_hex(bytes: &[u8]) -> String {
    hex_encode(bytes)
}

pub fn field_kind_label(kind: FieldKind) -> &'static str {
    match kind {
        FieldKind::Speed => "speed",
        FieldKind::Current => "current",
        FieldKind::Torque => "torque",
        FieldKind::Temperature => "temperature",
        FieldKind::Position => "position",
    }
}

pub fn field_type_label(ty: FieldType) -> &'static str {
    match ty {
        FieldType::I8 => "i8",
        FieldType::U8 => "u8",
        FieldType::I16 => "i16",
        FieldType::U16 => "u16",
        FieldType::I32 => "i32",
        FieldType::U32 => "u32",
        FieldType::F32 => "f32",
    }
}

pub fn endian_label(endian: Endian) -> &'static str {
    match endian {
        Endian::Little => "little",
        Endian::Big => "big",
    }
}

pub fn quantity_label(quantity: Quantity) -> &'static str {
    match quantity {
        Quantity::Current => "current A",
        Quantity::Voltage => "voltage V",
        Quantity::Torque => "torque Nm",
        Quantity::Speed => "speed rad/s",
        Quantity::Position => "position rad",
        Quantity::Power => "power -1..1",
    }
}

fn parse_f32(text: &str) -> Result<f32, String> {
    text.parse::<f32>()
        .map_err(|_| format!("bad number {text}"))
}

fn parse_u8(text: &str) -> Result<u8, String> {
    text.parse::<u8>().map_err(|_| format!("bad number {text}"))
}

fn parse_u16(text: &str) -> Result<u16, String> {
    text.parse::<u16>()
        .map_err(|_| format!("bad number {text}"))
}

fn parse_i16(text: &str) -> Result<i16, String> {
    text.parse::<i16>()
        .map_err(|_| format!("bad number {text}"))
}

fn parse_u32(text: &str) -> Result<u32, String> {
    text.parse::<u32>()
        .map_err(|_| format!("bad number {text}"))
}

fn parse_u64(text: &str) -> Result<u64, String> {
    text.parse::<u64>()
        .map_err(|_| format!("bad number {text}"))
}

fn parse_usize(text: &str) -> Result<usize, String> {
    text.parse::<usize>()
        .map_err(|_| format!("bad number {text}"))
}

/// The CSV log next to the GUI, one row per `$S` sample. The header keeps the firmware's field
/// order so an offline reader needs no other schema.
pub struct CsvLog {
    file: std::io::BufWriter<std::fs::File>,
    rows: u32,
}

impl CsvLog {
    pub fn new() -> Result<(Self, std::path::PathBuf), String> {
        std::fs::create_dir_all("logs").map_err(|error| error.to_string())?;
        let secs = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default()
            .as_secs();
        let path = std::path::PathBuf::from("logs").join(format!("can-bus_{secs}.csv"));
        let file = std::fs::File::create(&path).map_err(|error| error.to_string())?;
        let mut csv = Self {
            file: std::io::BufWriter::new(file),
            rows: 0,
        };
        let mut header = GLOBAL_FIELDS.join(",");
        for motor in 0..MAX_MOTORS {
            for field in MOTOR_FIELDS {
                header.push_str(&format!(",m{}_{field}", motor + 1));
            }
        }
        use std::io::Write;
        writeln!(csv.file, "{header}").map_err(|error| error.to_string())?;
        csv.file.flush().map_err(|error| error.to_string())?;
        Ok((csv, path))
    }

    pub fn write(&mut self, sample: &Sample) -> Result<(), String> {
        use std::io::Write;
        write!(
            self.file,
            "{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
            sample.seq,
            sample.t_ms,
            sample.config_version,
            sample.count,
            u8::from(sample.running),
            sample.load,
            sample.attempt,
            sample.tx_ok,
            sample.tx_fail,
            sample.rx,
            sample.budget,
            sample.dt_max_us,
            sample.work_max_us,
            sample.overruns,
            sample.total_loss,
            sample.telemetry_drop,
            sample.total_lost,
            sample.total_expected,
            sample.tec,
            sample.rec,
            sample.lec,
            u8::from(sample.bus_off),
            u8::from(sample.error_passive),
            u8::from(sample.error_warning),
            sample.bus.number(),
        )
        .map_err(|error| error.to_string())?;
        for index in 0..MAX_MOTORS {
            if let Some(motor) = sample.motors.get(index) {
                write!(
                    self.file,
                    ",{:.1},{:.1},{:.2},{:.2},{},{},{},{},{:.1},{}",
                    motor.target,
                    motor.actual,
                    motor.current,
                    motor.torque,
                    motor.temp,
                    motor.age,
                    motor.loss,
                    motor.accuracy,
                    motor.mae,
                    motor.state,
                )
                .map_err(|error| error.to_string())?;
            } else {
                write!(self.file, ",,,,,,,,,,").map_err(|error| error.to_string())?;
            }
        }
        writeln!(self.file).map_err(|error| error.to_string())?;
        self.rows = self.rows.saturating_add(1);
        if self.rows.is_multiple_of(100) {
            self.file.flush().map_err(|error| error.to_string())?;
        }
        Ok(())
    }
}

impl Drop for CsvLog {
    fn drop(&mut self) {
        use std::io::Write;
        let _ = self.file.flush();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_telemetry_line_parses_into_global_and_per_motor_fields() {
        let mut line =
            String::from("$S,1,1000,1,2,1,640,655,2,0,20,0,1040,210,0,3,0,2,6000,0,0,0,0,0,0");
        for _ in 0..2 {
            line.push_str(",100.0,99.0,0.5,0.2,35,2,1,990,1.0,1");
        }
        let sample = Sample::parse(&line).expect("the line matches the firmware format");
        assert_eq!(sample.bus, Bus::Can1);
        assert_eq!(sample.count, 2);
        assert!(sample.running);
        assert_eq!(sample.motors.len(), 2);
        assert!((sample.motors[0].actual - 99.0).abs() < 0.001);
        assert_eq!(sample.motors[1].loss, 1);
    }

    #[test]
    fn a_tagged_telemetry_line_reports_its_bus() {
        let mut line =
            String::from("$S,1,1000,1,2,1,640,655,2,0,20,0,1040,210,0,3,0,2,6000,0,0,0,0,0,0,2");
        for _ in 0..2 {
            line.push_str(",100.0,99.0,0.5,0.2,35,2,1,990,1.0,1");
        }
        let sample = Sample::parse(&line).expect("the tagged line matches the format");
        assert_eq!(sample.bus, Bus::Can2);
        assert_eq!(sample.motors.len(), 2);
    }

    #[test]
    fn a_profile_round_trips_the_motor_list_including_a_custom_descriptor() {
        let mut gm = MotorEntry::new(Model::Gm6020, 1);
        gm.target = 120.0;
        let mut custom = MotorEntry::new(Model::Custom, 9);
        custom.custom.command_id = 0x210;
        custom.custom.feedback_id = 0x211;
        let entries = vec![gm, custom];
        let profile = Profile::capture(&[BusSnapshot {
            bus: Bus::Can1,
            enabled: true,
            closed_loop: false,
            target_all: 80.0,
            open_all: 0.5,
            motors: &entries,
        }]);
        let loaded = profile.to_buses().expect("the profile is valid");
        let can1 = loaded.iter().find(|bus| bus.bus == Bus::Can1).unwrap();
        assert_eq!(can1.motors.len(), 2);
        assert_eq!(can1.motors[0].can_id, 1);
        assert!((can1.motors[0].target - 120.0).abs() < 0.001);
        assert_eq!(can1.motors[1].custom.command_id, 0x210);
        assert!(!can1.closed_loop);
        assert_eq!(profile.version, 2);
    }

    #[test]
    fn a_v1_profile_loads_on_can1_and_fd_buses_filter_models() {
        let v1 = Profile {
            version: 1,
            closed_loop: true,
            target_all: 100.0,
            open_all: 0.0,
            motors: vec![MotorProfile {
                bus: default_bus(),
                model: "GM6020".into(),
                mode: "CURRENT".into(),
                can_id: 1,
                master_id: 0,
                limit: 1.62,
                kp: 0.0,
                ki: 0.0,
                kd: 0.0,
                p_max: std::f32::consts::PI,
                v_max: 30.0,
                t_max: 2.0,
                mit_kp: 0.0,
                mit_kd: 0.0,
                target: 100.0,
                open: 0.0,
                custom: String::new(),
            }],
            buses: Vec::new(),
        };
        let loaded = v1.to_buses().expect("a v1 profile migrates to CAN1");
        let can1 = loaded.iter().find(|bus| bus.bus == Bus::Can1).unwrap();
        assert_eq!(can1.motors.len(), 1);

        assert!(allowed_models(Bus::Can2).all(|model| model.supports_fd()));
        assert!(!allowed_modes(Model::Dm4340, Bus::Can2).contains(&ControlMode::DmMultiCurrent));
        assert!(validate_entries(Bus::Can2, &[MotorEntry::new(Model::Gm6020, 1)]).is_err());
    }
}
