//! The three per-bus applications. CAN1 keeps 64 slots; the FD buses use 32 each.

use can_bus_core::{
    App, Bus, BusMask, ConfigError, FrameQueue, SlotConfig, SlotSettings, StartError,
};
use core::fmt::{self, Write};

pub struct Sessions {
    can1: AppRef,
    can2: AppRef,
    can3: AppRef,
    enabled: BusMask,
    drain_until_us: [u64; 3],
    last_telemetry_us: [u64; 3],
}

pub enum AppRef {
    Can1(&'static mut App<64>),
    Fd(&'static mut App<32>),
}

impl Sessions {
    pub fn new(
        can1: &'static mut App<64>,
        can2: &'static mut App<32>,
        can3: &'static mut App<32>,
        enabled: BusMask,
    ) -> Self {
        Self {
            can1: AppRef::Can1(can1),
            can2: AppRef::Fd(can2),
            can3: AppRef::Fd(can3),
            enabled,
            drain_until_us: [0; 3],
            last_telemetry_us: [0; 3],
        }
    }

    pub fn enabled(&self) -> BusMask {
        self.enabled
    }

    pub fn is_enabled(&self, bus: Bus) -> bool {
        self.enabled.contains(bus)
    }

    /// Enabled, or still sending the disable frames after `BUS ... OFF`.
    pub fn active(&self, bus: Bus, now_us: u64) -> bool {
        self.enabled.contains(bus) || now_us < self.drain_until_us[bus.index()]
    }

    pub fn app(&mut self, bus: Bus) -> &mut AppRef {
        match bus {
            Bus::Can1 => &mut self.can1,
            Bus::Can2 => &mut self.can2,
            Bus::Can3 => &mut self.can3,
        }
    }

    pub fn set_enabled(&mut self, bus: Bus, enabled: bool, now_us: u64) {
        let was_running = if enabled {
            false
        } else {
            let app = self.app(bus);
            if app.running() {
                app.stop(now_us);
                true
            } else {
                false
            }
        };
        if was_running {
            self.drain_until_us[bus.index()] = now_us + 500_000;
        } else if enabled {
            self.drain_until_us[bus.index()] = 0;
        }
        self.enabled.set(bus, enabled);
    }

    pub fn receive(&mut self, bus: Bus, frame: &can_frame::Frame, now_us: u64) -> bool {
        self.app(bus).receive(frame, now_us)
    }

    pub fn step(&mut self, bus: Bus, now_us: u64, dt_us: u32, queue: &mut FrameQueue) {
        self.app(bus).step(now_us, dt_us, queue);
    }

    pub fn note_tx(&mut self, bus: Bus, accepted: bool) {
        self.app(bus).note_tx(accepted);
    }

    pub fn note_work(&mut self, bus: Bus, dt_us: u32, work_us: u32) {
        self.app(bus).note_work(dt_us, work_us);
    }

    pub fn stop_all(&mut self, now_us: u64) {
        let enabled = self.enabled;
        for bus in enabled.iter() {
            self.app(bus).stop(now_us);
        }
    }

    pub fn clear_all(&mut self, now_us: u64) -> bool {
        let enabled = self.enabled;
        if enabled.iter().any(|bus| self.app(bus).running()) {
            return false;
        }
        for bus in enabled.iter() {
            self.app(bus).clear_stats(now_us);
        }
        true
    }

    /// Telemetry needs one line per enabled bus; call this once per bus per tick.
    pub fn telemetry_due(&mut self, bus: Bus, now_us: u64, period_ms: u64) -> bool {
        let period_us = period_ms * 1000;
        if now_us.saturating_sub(self.last_telemetry_us[bus.index()]) < period_us {
            return false;
        }
        self.last_telemetry_us[bus.index()] = now_us;
        true
    }

    #[allow(clippy::too_many_arguments)]
    pub fn write_telemetry(
        &mut self,
        bus: Bus,
        now_us: u64,
        budget: u32,
        tec: u8,
        rec: u8,
        lec: u8,
        bus_off: bool,
        error_passive: bool,
        error_warning: bool,
        out: &mut impl Write,
    ) -> fmt::Result {
        self.app(bus).write_telemetry(
            now_us,
            budget,
            tec,
            rec,
            lec,
            bus_off,
            error_passive,
            error_warning,
            out,
        )
    }
}

macro_rules! with_app {
    ($this:expr, |$app:ident| $body:block) => {
        match $this {
            AppRef::Can1($app) => $body,
            AppRef::Fd($app) => $body,
        }
    };
}

impl AppRef {
    pub fn count(&self) -> usize {
        with_app!(self, |app| { app.count() })
    }

    pub fn config_version(&self) -> u32 {
        with_app!(self, |app| { app.config_version })
    }

    pub fn running(&self) -> bool {
        with_app!(self, |app| { app.running })
    }

    pub fn closed_loop(&self) -> bool {
        with_app!(self, |app| { app.closed_loop })
    }

    pub fn config(&self, index: usize) -> Option<&SlotSettings> {
        with_app!(self, |app| { app.config(index) })
    }

    pub fn add_motor(&mut self, config: SlotConfig, now_us: u64) -> Result<usize, ConfigError> {
        with_app!(self, |app| { app.add_motor(config, now_us) })
    }

    pub fn clear_motors(&mut self) {
        with_app!(self, |app| { app.clear_motors() });
    }

    pub fn touch_command(&mut self, now_us: u64) {
        with_app!(self, |app| { app.touch_command(now_us) });
    }

    pub fn set_target_all(&mut self, rpm: f32, now_us: u64) {
        with_app!(self, |app| { app.set_target_all(rpm, now_us) });
    }

    pub fn set_target(&mut self, index: usize, rpm: f32, now_us: u64) {
        with_app!(self, |app| { app.set_target(index, rpm, now_us) });
    }

    pub fn set_open_all(&mut self, value: f32) {
        with_app!(self, |app| { app.set_open_all(value) });
    }

    pub fn set_open(&mut self, index: usize, value: f32) {
        with_app!(self, |app| { app.set_open(index, value) });
    }

    pub fn set_loop(&mut self, closed: bool, value: f32) {
        with_app!(self, |app| { app.set_loop(closed, value) });
    }

    pub fn set_pid(&mut self, index: usize, gains: can_bus_core::Gains) -> bool {
        with_app!(self, |app| { app.set_pid(index, gains) })
    }

    pub fn set_mit_gains(&mut self, index: usize, kp: f32, kd: f32) -> bool {
        with_app!(self, |app| { app.set_mit_gains(index, kp, kd) })
    }

    pub fn start_check(&self, now_us: u64) -> Result<(), StartError> {
        with_app!(self, |app| { app.start_check(now_us) })
    }

    pub fn start(&mut self, now_us: u64) -> Result<(), StartError> {
        with_app!(self, |app| { app.start(now_us) })
    }

    pub fn stop(&mut self, now_us: u64) {
        with_app!(self, |app| { app.stop(now_us) });
    }

    pub fn clear_stats(&mut self, now_us: u64) {
        with_app!(self, |app| { app.clear_stats(now_us) });
    }

    pub fn missing_ids(&self, now_us: u64, out: &mut [u16]) -> usize {
        with_app!(self, |app| { app.missing_ids(now_us, out) })
    }

    pub fn receive(&mut self, frame: &can_frame::Frame, now_us: u64) -> bool {
        with_app!(self, |app| { app.receive(frame, now_us) })
    }

    pub fn step(&mut self, now_us: u64, dt_us: u32, queue: &mut FrameQueue) {
        with_app!(self, |app| { app.step(now_us, dt_us, queue) });
    }

    pub fn note_tx(&mut self, accepted: bool) {
        with_app!(self, |app| { app.note_tx(accepted) });
    }

    pub fn note_work(&mut self, dt_us: u32, work_us: u32) {
        with_app!(self, |app| { app.note_work(dt_us, work_us) });
    }

    pub fn note_telemetry_drop(&mut self) {
        with_app!(self, |app| { app.note_telemetry_drop() });
    }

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
    ) -> fmt::Result {
        with_app!(self, |app| {
            app.write_telemetry(
                now_us,
                budget,
                tec,
                rec,
                lec,
                bus_off,
                error_passive,
                error_warning,
                out,
            )
        })
    }
}
