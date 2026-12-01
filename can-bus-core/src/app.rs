//! The test loop shared by the firmware and its host tests: a slot table, the frame grouping that
//! lets mixed motors share one bus, a speed loop per motor, and the counters the GUI displays.

use crate::bus::Bus;
use crate::catalog::{Command, ControlMode, OutputKind};
use crate::pid::SpeedPid;
use crate::protocol::{Driver, Feedback};
use crate::slots::{ConfigError, SlotConfig, SlotSettings};
use crate::stats::{BusStats, MotorStats};
use can_frame::Frame;
use core::f32::consts::TAU;
use core::fmt::Write;
use embassy_time::Duration;

pub const MAX_MOTORS: usize = 64;
const MAX_GROUPS: usize = 8;
pub const MAX_FRAMES: usize = MAX_MOTORS + MAX_GROUPS;
pub const FEEDBACK_TIMEOUT_MS: u64 = 20;
pub const COMMAND_TIMEOUT_MS: u64 = 3_000;
pub const START_FRESH_MS: u64 = 200;
pub const TARGET_SLEW_RPM_S: f32 = 2_000.0;
pub const ACCURACY_SETTLE_MS: u64 = 300;
pub const IDLE_ZERO_PERIOD_US: u64 = 20_000;
pub const BOOT_ZERO_MS: u64 = 500;
pub const STOP_ZERO_MS: u64 = 200;

/// Frames the loop wants sent this tick. The firmware turns each into a `CanTx::try_write`.
pub struct FrameQueue {
    frames: [Frame; MAX_FRAMES],
    len: usize,
}

impl FrameQueue {
    pub const fn new() -> Self {
        Self {
            frames: [Frame::from_array(0, [0; 8]); MAX_FRAMES],
            len: 0,
        }
    }

    pub fn clear(&mut self) {
        self.len = 0;
    }

    pub fn push(&mut self, frame: Frame) -> bool {
        if self.len == self.frames.len() {
            return false;
        }
        self.frames[self.len] = frame;
        self.len += 1;
        true
    }

    pub fn as_slice(&self) -> &[Frame] {
        &self.frames[..self.len]
    }
}

impl Default for FrameQueue {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum StartError {
    AlreadyRunning,
    NoMotors,
    MissingFeedback,
}

pub struct Slot {
    pub config: SlotSettings,
    driver: Driver,
    pub pid: SpeedPid,
    pub target_rpm: f32,
    pub open_output: f32,
    /// The speed ramp's position, in output radians, for position, MIT and hybrid modes.
    pub ramp_rad: f32,
    pub commanded_rpm: f32,
    pub last_rx_us: Option<u64>,
    pub target_changed_us: u64,
    pub stats: MotorStats,
}

impl Slot {
    pub fn feedback(&self, now_us: u64) -> Option<Feedback> {
        self.driver.feedback(now_us)
    }

    pub fn age_ms(&self, now_us: u64) -> u16 {
        self.last_rx_us.map_or(u16::MAX, |last| {
            now_us
                .saturating_sub(last)
                .saturating_div(1000)
                .min(u64::from(u16::MAX)) as u16
        })
    }

    pub fn fresh(&self, now_us: u64) -> bool {
        self.last_rx_us
            .is_some_and(|last| now_us.saturating_sub(last) <= START_FRESH_MS * 1000)
    }
}

pub struct App<const SLOTS: usize = MAX_MOTORS> {
    slots: [Option<Slot>; SLOTS],
    count: usize,
    pub bus: Bus,
    pub running: bool,
    pub closed_loop: bool,
    pub open_output: f32,
    pub config_version: u32,
    pub stats: BusStats,
    pub seq: u32,
    last_command_us: u64,
    last_any_fresh_us: u64,
    last_idle_zero_us: u64,
    zero_until_us: u64,
    enable_deadline_us: u64,
    last_enable_us: u64,
    disable_deadline_us: u64,
    last_disable_us: u64,
    telemetry_drop: u32,
    total_expected: u64,
    total_received: u64,
}

impl<const SLOTS: usize> App<SLOTS> {
    pub fn new(now_us: u64, bus: Bus) -> Self {
        Self {
            slots: core::array::from_fn(|_| None),
            count: 0,
            bus,
            running: false,
            closed_loop: true,
            open_output: 0.0,
            config_version: 0,
            stats: BusStats::new(now_us, bus.kind()),
            seq: 0,
            last_command_us: now_us,
            last_any_fresh_us: 0,
            last_idle_zero_us: 0,
            zero_until_us: now_us + Duration::from_millis(BOOT_ZERO_MS).as_micros(),
            enable_deadline_us: 0,
            last_enable_us: 0,
            disable_deadline_us: 0,
            last_disable_us: 0,
            telemetry_drop: 0,
            total_expected: 0,
            total_received: 0,
        }
    }

    pub fn count(&self) -> usize {
        self.count
    }

    pub const fn capacity(&self) -> usize {
        SLOTS
    }

    pub fn slot(&self, index: usize) -> Option<&Slot> {
        self.slots.get(index)?.as_ref()
    }

    pub fn slot_mut(&mut self, index: usize) -> Option<&mut Slot> {
        self.slots.get_mut(index)?.as_mut()
    }

    pub fn config(&self, index: usize) -> Option<&SlotSettings> {
        self.slot(index).map(|slot| &slot.config)
    }

    pub fn add_motor(&mut self, config: SlotConfig, now_us: u64) -> Result<usize, ConfigError> {
        if self.count == SLOTS {
            return Err(ConfigError::TooManyMotors);
        }
        config.validate_for_bus(self.bus.kind())?;
        let Some(driver) = Driver::new(
            config.model,
            Duration::from_millis(FEEDBACK_TIMEOUT_MS),
            &config,
        ) else {
            return Err(ConfigError::UnsupportedMode);
        };
        let uses = driver.uses();
        if self.bus.kind().is_fd()
            && uses
                .as_slice()
                .iter()
                .any(|used| !crate::protocol::use_is_fd_tolerant(*used))
        {
            return Err(ConfigError::NotFdCapable);
        }
        for (index, used) in uses.as_slice().iter().enumerate() {
            if uses.as_slice()[index + 1..]
                .iter()
                .any(|other| crate::protocol::same_use(*used, *other))
            {
                return Err(ConfigError::Conflict {
                    id: crate::protocol::use_id(*used),
                });
            }
        }
        for slot in self.slots[..self.count].iter().flatten() {
            for existing in slot.driver.uses().as_slice() {
                for used in uses.as_slice() {
                    if crate::protocol::same_use(*existing, *used) {
                        return Err(ConfigError::Conflict {
                            id: crate::protocol::use_id(*used),
                        });
                    }
                }
            }
        }
        let index = self.count;
        let settings = config.settings();
        let mut pid = SpeedPid::new(settings.gains, settings.output_max);
        pid.reset();
        self.slots[index] = Some(Slot {
            config: settings,
            driver,
            pid,
            target_rpm: 0.0,
            open_output: 0.0,
            ramp_rad: 0.0,
            commanded_rpm: 0.0,
            last_rx_us: None,
            target_changed_us: now_us,
            stats: MotorStats::default(),
        });
        self.count += 1;
        self.config_version = self.config_version.wrapping_add(1);
        Ok(index)
    }

    pub fn remove_motor(&mut self, index: usize) -> bool {
        if index >= self.count || self.running {
            return false;
        }
        for slot in index..self.count - 1 {
            self.slots[slot] = self.slots[slot + 1].take();
        }
        self.slots[self.count - 1] = None;
        self.count -= 1;
        self.config_version = self.config_version.wrapping_add(1);
        true
    }

    pub fn clear_motors(&mut self) {
        for slot in &mut self.slots {
            *slot = None;
        }
        self.count = 0;
        self.running = false;
        self.enable_deadline_us = 0;
        self.disable_deadline_us = 0;
        self.config_version = self.config_version.wrapping_add(1);
    }

    pub fn set_target(&mut self, index: usize, rpm: f32, now_us: u64) {
        if let Some(slot) = self.slot_mut(index) {
            let max = slot.config.model.info().max_rpm;
            slot.target_rpm = if rpm.is_finite() {
                rpm.clamp(-max, max)
            } else {
                0.0
            };
            slot.target_changed_us = now_us;
        }
    }

    pub fn set_target_all(&mut self, rpm: f32, now_us: u64) {
        for index in 0..self.count {
            self.set_target(index, rpm, now_us);
        }
    }

    pub fn set_open(&mut self, index: usize, value: f32) {
        if let Some(slot) = self.slot_mut(index) {
            let limit = slot.config.output_max;
            slot.open_output = if value.is_finite() {
                value.clamp(-limit, limit)
            } else {
                0.0
            };
        }
    }

    pub fn set_open_all(&mut self, value: f32) {
        for index in 0..self.count {
            self.set_open(index, value);
        }
        self.open_output = value;
    }

    pub fn set_loop(&mut self, closed: bool, open_value: f32) {
        self.closed_loop = closed;
        if !closed {
            self.set_open_all(open_value);
        }
    }

    pub fn set_pid(&mut self, index: usize, gains: crate::pid::Gains) -> bool {
        let Some(slot) = self.slot_mut(index) else {
            return false;
        };
        if !gains.valid() {
            return false;
        }
        slot.config.gains = gains;
        slot.pid.set_gains(gains);
        true
    }

    pub fn set_mit_gains(&mut self, index: usize, kp: f32, kd: f32) -> bool {
        let Some(slot) = self.slot_mut(index) else {
            return false;
        };
        if !kp.is_finite() || !kd.is_finite() || kp < 0.0 || kd < 0.0 {
            return false;
        }
        slot.config.mit_kp = kp;
        slot.config.mit_kd = kd;
        true
    }

    pub fn touch_command(&mut self, now_us: u64) {
        self.last_command_us = now_us;
    }

    pub fn missing_count(&self, now_us: u64) -> usize {
        self.slots[..self.count]
            .iter()
            .flatten()
            .filter(|slot| !slot.fresh(now_us))
            .count()
    }

    pub fn missing_ids(&self, now_us: u64, out: &mut [u16]) -> usize {
        let mut len = 0;
        for slot in self.slots[..self.count].iter().flatten() {
            if !slot.fresh(now_us) {
                if let Some(place) = out.get_mut(len) {
                    *place = slot.config.can_id;
                }
                len += 1;
            }
        }
        len
    }

    /// The checks `start` makes, without changing state. The firmware uses it to start every
    /// enabled bus atomically.
    pub fn start_check(&self, now_us: u64) -> Result<(), StartError> {
        if self.running {
            return Err(StartError::AlreadyRunning);
        }
        if self.count == 0 {
            return Err(StartError::NoMotors);
        }
        if self.slots[..self.count]
            .iter()
            .flatten()
            .any(|slot| !slot.fresh(now_us))
        {
            return Err(StartError::MissingFeedback);
        }
        Ok(())
    }

    pub fn start(&mut self, now_us: u64) -> Result<(), StartError> {
        self.start_check(now_us)?;
        self.running = true;
        self.enable_deadline_us = now_us + 1_000_000;
        self.last_enable_us = 0;
        self.disable_deadline_us = 0;
        self.zero_until_us = now_us;
        self.last_command_us = now_us;
        self.last_any_fresh_us = now_us;
        self.total_expected = 0;
        self.total_received = 0;
        self.stats = BusStats::new(now_us, self.bus.kind());
        for index in 0..self.count {
            let measured = self.slots[index]
                .as_ref()
                .and_then(|slot| slot.driver.feedback(now_us))
                .map_or(0.0, |feedback| rad_s_to_rpm(feedback.velocity_rad_s));
            if let Some(slot) = self.slots[index].as_mut() {
                slot.pid.set_gains(slot.config.gains);
                slot.pid.set_limit(slot.config.output_max);
                slot.pid.reset();
                slot.commanded_rpm = measured;
                slot.ramp_rad = slot
                    .driver
                    .feedback(now_us)
                    .map_or(0.0, |feedback| feedback.position_rad);
                slot.stats = MotorStats::default();
            }
        }
        Ok(())
    }

    pub fn stop(&mut self, now_us: u64) {
        self.running = false;
        self.enable_deadline_us = 0;
        self.disable_deadline_us = now_us + 500_000;
        self.last_disable_us = 0;
        self.zero_until_us = now_us + Duration::from_millis(STOP_ZERO_MS).as_micros();
        self.last_idle_zero_us = 0;
        self.last_command_us = now_us;
        for slot in self.slots[..self.count].iter_mut().flatten() {
            slot.target_rpm = 0.0;
            slot.pid.reset();
            slot.commanded_rpm = 0.0;
            slot.ramp_rad = 0.0;
        }
    }

    pub fn clear_stats(&mut self, now_us: u64) {
        if self.running {
            return;
        }
        self.total_expected = 0;
        self.total_received = 0;
        self.stats = BusStats::new(now_us, self.bus.kind());
        self.telemetry_drop = 0;
        for slot in self.slots[..self.count].iter_mut().flatten() {
            slot.stats = MotorStats::default();
        }
    }

    /// Called once per received frame, before `step`. Returns whether any slot claimed it.
    pub fn receive(&mut self, frame: &Frame, now_us: u64) -> bool {
        let mut claimed = false;
        for slot in &mut self.slots[..self.count] {
            let Some(slot) = slot else {
                continue;
            };
            if slot.driver.receive(frame, now_us) {
                slot.last_rx_us = Some(now_us);
                slot.stats.receive();
                claimed = true;
            }
        }
        if claimed {
            self.last_any_fresh_us = now_us;
            self.stats.note_rx();
        }
        claimed
    }

    pub fn note_tx(&mut self, accepted: bool) {
        self.stats.note_tx(accepted);
    }

    pub fn note_work(&mut self, dt_us: u32, work_us: u32) {
        self.stats.note_timing(dt_us, work_us);
    }

    pub fn step(&mut self, now_us: u64, dt_us: u32, queue: &mut FrameQueue) {
        queue.clear();
        let dt_s = (dt_us as f32 / 1_000_000.0).clamp(0.0001, 0.01);

        // A start or stop frame can be dropped by the CAN queue, which holds only eight frames.
        // Repeat the enable for a second and the disable for half a second, spaced so the queue
        // drains between attempts.
        if now_us < self.enable_deadline_us && now_us.saturating_sub(self.last_enable_us) >= 50_000
        {
            self.last_enable_us = now_us;
            for slot in self.slots[..self.count].iter_mut().flatten() {
                if let Some(frame) = slot.driver.clear_error() {
                    queue.push(frame);
                }
                if let Some(frame) = slot.driver.enable() {
                    queue.push(frame);
                }
            }
        }
        if !self.running
            && now_us < self.disable_deadline_us
            && now_us.saturating_sub(self.last_disable_us) >= 50_000
        {
            self.last_disable_us = now_us;
            for slot in self.slots[..self.count].iter_mut().flatten() {
                if let Some(frame) = slot.driver.disable() {
                    queue.push(frame);
                }
            }
        }

        if self.running
            && (now_us.saturating_sub(self.last_command_us) > COMMAND_TIMEOUT_MS * 1000
                || now_us.saturating_sub(self.last_any_fresh_us) > 100_000)
        {
            self.stop(now_us);
        }

        if !self.running {
            if now_us >= self.zero_until_us {
                self.zero_until_us = u64::MAX;
            }
            if now_us.saturating_sub(self.last_idle_zero_us) >= IDLE_ZERO_PERIOD_US {
                self.last_idle_zero_us = now_us;
                self.send_zeros(queue);
            }
            return;
        }

        let mut groups = [SharedGroup::new(); MAX_GROUPS];
        for slot in self.slots[..self.count].iter_mut().flatten() {
            slot.stats.expected_window = slot.stats.expected_window.saturating_add(1);
            let feedback = slot.driver.feedback(now_us);
            let measured_rpm =
                feedback.map_or(0.0, |feedback| rad_s_to_rpm(feedback.velocity_rad_s));
            let target_rpm = slot.target_rpm;
            let target_rad_s = rpm_to_rad_s(target_rpm);
            let kind = slot.config.output_kind;
            let Some(command) = command_for(
                slot,
                kind,
                feedback,
                measured_rpm,
                target_rad_s,
                dt_s,
                self.closed_loop,
            ) else {
                continue;
            };
            if feedback.is_some() {
                if self.closed_loop
                    && now_us.saturating_sub(slot.target_changed_us) >= ACCURACY_SETTLE_MS * 1000
                    && matches!(
                        kind,
                        OutputKind::Current
                            | OutputKind::Voltage
                            | OutputKind::Torque
                            | OutputKind::Power
                            | OutputKind::Speed
                    )
                {
                    slot.stats.record_sample(target_rpm, measured_rpm);
                }
            } else {
                slot.pid.reset();
                slot.commanded_rpm = 0.0;
            }
            push_command(queue, &mut groups, slot.driver.command(command));
        }
        for group in &groups {
            if group.used {
                queue.push(group.frame());
            }
        }
    }

    fn send_zeros(&self, queue: &mut FrameQueue) {
        let mut groups = [SharedGroup::new(); MAX_GROUPS];
        for slot in self.slots[..self.count].iter().flatten() {
            let command = match slot.config.output_kind {
                OutputKind::Current => Command::Current(0.0),
                OutputKind::Voltage => Command::Voltage(0.0),
                OutputKind::Torque => Command::Torque(0.0),
                OutputKind::Power => Command::Power(0.0),
                OutputKind::Speed => Command::Speed(0.0),
                // A position command would drive to a setpoint. A stopped position-mode motor
                // relies on its disable frame instead.
                OutputKind::Position | OutputKind::Hybrid => continue,
                OutputKind::Mit => Command::Mit {
                    position_rad: slot
                        .driver
                        .feedback(u64::MAX)
                        .map_or(slot.ramp_rad, |feedback| feedback.position_rad),
                    velocity_rad_s: 0.0,
                    kp: 0.0,
                    kd: 0.0,
                    torque_nm: 0.0,
                },
            };
            push_command(queue, &mut groups, slot.driver.command(command));
        }
        for group in &groups {
            if group.used {
                queue.push(group.frame());
            }
        }
    }

    pub fn note_telemetry_drop(&mut self) {
        self.telemetry_drop = self.telemetry_drop.saturating_add(1);
    }

    /// Writes one `$S` line without its line ending, closes the window and starts a new one.
    #[allow(clippy::too_many_arguments)]
    pub fn write_telemetry(
        &mut self,
        now_us: u64,
        budget: u32,
        tec: u8,
        rec: u8,
        lec: u8,
        bus_off: bool,
        error_passive: bool,
        error_warning: bool,
        out: &mut impl Write,
    ) -> core::fmt::Result {
        let (load, attempt) = self.stats.load_permille(now_us);
        let mut lost_now = 0u64;
        let mut expected_now = 0u64;
        for slot in self.slots[..self.count].iter_mut().flatten() {
            slot.stats.close_window();
            expected_now += u64::from(slot.stats.expected_window);
            lost_now += u64::from(
                slot.stats
                    .expected_window
                    .saturating_sub(slot.stats.rx_window),
            );
        }
        if self.running {
            self.total_expected = self.total_expected.saturating_add(expected_now);
            self.total_received = self
                .total_received
                .saturating_add(expected_now.saturating_sub(lost_now));
        }
        let total_lost = self.total_expected.saturating_sub(self.total_received);
        let total_loss = total_lost
            .checked_mul(1000)
            .and_then(|value| value.checked_div(self.total_expected))
            .map_or(0, |value| value.min(1000));

        write!(
            out,
            "$S,{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
            self.seq,
            now_us / 1000,
            self.config_version,
            self.count,
            u8::from(self.running),
            load,
            attempt,
            self.stats.tx_ok_window,
            self.stats.tx_fail_window,
            self.stats.rx_window,
            budget,
            self.stats.dt_max_us,
            self.stats.work_max_us,
            self.stats.loop_overruns,
            total_loss,
            self.telemetry_drop,
            total_lost,
            self.total_expected,
            tec,
            rec,
            lec,
            u8::from(bus_off),
            u8::from(error_passive),
            u8::from(error_warning),
            self.bus.number(),
        )?;
        for slot in self.slots[..self.count].iter().flatten() {
            let feedback = slot.driver.feedback(now_us);
            let actual_rpm = feedback.map_or(0.0, |feedback| rad_s_to_rpm(feedback.velocity_rad_s));
            let current_a = feedback.map_or(0.0, |feedback| feedback.current_a);
            let torque_nm = feedback.map_or(0.0, |feedback| feedback.torque_nm);
            let temperature_c = feedback.map_or(0, |feedback| feedback.temperature_c);
            let age_ms = if self.running { slot.age_ms(now_us) } else { 0 };
            let state = feedback.map_or(0, |feedback| feedback.state);
            write!(
                out,
                ",{:.1},{:.1},{:.2},{:.2},{},{},{},{},{:.1},{}",
                slot.target_rpm,
                actual_rpm,
                current_a,
                torque_nm,
                temperature_c,
                age_ms,
                slot.stats.loss_permille,
                slot.stats.accuracy_permille,
                slot.stats.mae_rpm,
                state,
            )?;
        }
        self.seq = self.seq.wrapping_add(1);
        self.stats.reset_window(now_us);
        for slot in self.slots[..self.count].iter_mut().flatten() {
            slot.stats.reset_window();
        }
        Ok(())
    }
}

#[allow(clippy::too_many_arguments)]
fn command_for(
    slot: &mut Slot,
    kind: OutputKind,
    feedback: Option<Feedback>,
    measured_rpm: f32,
    target_rad_s: f32,
    dt_s: f32,
    closed_loop: bool,
) -> Option<Command> {
    let target_rpm = slot.target_rpm;
    let limit = slot.config.output_max;
    if feedback.is_none() {
        match kind {
            OutputKind::Position | OutputKind::Hybrid => return None,
            OutputKind::Speed => return Some(Command::Speed(0.0)),
            OutputKind::Mit => {
                return Some(Command::Mit {
                    position_rad: slot.ramp_rad,
                    velocity_rad_s: 0.0,
                    kp: 0.0,
                    kd: 0.0,
                    torque_nm: 0.0,
                });
            }
            _ => {}
        }
    }
    let actuator = if matches!(
        kind,
        OutputKind::Current
            | OutputKind::Voltage
            | OutputKind::Torque
            | OutputKind::Power
            | OutputKind::Mit
            | OutputKind::Hybrid
    ) {
        if feedback.is_some() {
            slot.commanded_rpm = slew(slot.commanded_rpm, target_rpm, TARGET_SLEW_RPM_S * dt_s);
            let value = if closed_loop {
                slot.pid.update(slot.commanded_rpm, measured_rpm, dt_s)
            } else {
                slot.open_output
            };
            value.clamp(-limit, limit)
        } else {
            0.0
        }
    } else {
        0.0
    };
    Some(match kind {
        OutputKind::Current => Command::Current(actuator),
        OutputKind::Voltage => Command::Voltage(actuator),
        OutputKind::Torque => Command::Torque(actuator),
        OutputKind::Power => Command::Power(actuator),
        OutputKind::Speed => Command::Speed(target_rad_s),
        OutputKind::Position => {
            if matches!(
                slot.config.mode,
                ControlMode::Incremental | ControlMode::IncrementalLimited
            ) {
                Command::Position {
                    position_rad: target_rad_s * dt_s,
                    velocity_rad_s: target_rad_s,
                }
            } else {
                slot.ramp_rad += target_rad_s * dt_s;
                Command::Position {
                    position_rad: slot.ramp_rad,
                    velocity_rad_s: target_rad_s,
                }
            }
        }
        OutputKind::Mit => {
            slot.ramp_rad += target_rad_s * dt_s;
            Command::Mit {
                position_rad: slot.ramp_rad,
                velocity_rad_s: target_rad_s,
                kp: slot.config.mit_kp,
                kd: slot.config.mit_kd,
                torque_nm: actuator,
            }
        }
        OutputKind::Hybrid => {
            slot.ramp_rad += target_rad_s * dt_s;
            Command::Hybrid {
                position_rad: slot.ramp_rad,
                velocity_rad_s: target_rad_s,
                current_a: actuator,
            }
        }
    })
}

fn slew(current: f32, target: f32, max_delta: f32) -> f32 {
    let delta = (target - current).clamp(-max_delta, max_delta);
    current + delta
}

fn push_command(
    queue: &mut FrameQueue,
    groups: &mut [SharedGroup; MAX_GROUPS],
    command: crate::protocol::CommandFrame,
) {
    match command {
        crate::protocol::CommandFrame::Single(frame) => {
            let _ = queue.push(frame);
        }
        crate::protocol::CommandFrame::Shared { id, slot, raw } => {
            if let Some(group) = groups.iter_mut().find(|group| group.used && group.id == id) {
                group.set(slot, raw);
                return;
            }
            if let Some(group) = groups.iter_mut().find(|group| !group.used) {
                group.used = true;
                group.id = id;
                group.set(slot, raw);
            }
        }
        crate::protocol::CommandFrame::None => {}
    }
}

#[derive(Clone, Copy)]
struct SharedGroup {
    used: bool,
    id: u16,
    raw: [i16; 4],
}

impl SharedGroup {
    const fn new() -> Self {
        Self {
            used: false,
            id: 0,
            raw: [0; 4],
        }
    }

    fn set(&mut self, slot: u8, raw: i16) {
        if let Some(value) = self.raw.get_mut(usize::from(slot)) {
            *value = raw;
        }
    }

    fn frame(&self) -> Frame {
        let mut data = [0; 8];
        let little_endian = matches!(self.id, 0x3FE | 0x4FE | 0x280);
        for (index, raw) in self.raw.iter().enumerate() {
            let bytes = if little_endian {
                raw.to_le_bytes()
            } else {
                raw.to_be_bytes()
            };
            data[index * 2..index * 2 + 2].copy_from_slice(&bytes);
        }
        Frame::from_array(self.id, data)
    }
}

pub fn rad_s_to_rpm(rad_s: f32) -> f32 {
    rad_s * 60.0 / TAU
}

pub fn rpm_to_rad_s(rpm: f32) -> f32 {
    rpm * TAU / 60.0
}
