//! What the test measures. The firmware owns the counters; the GUI only displays them.

use crate::bus::BusKind;

/// One bus's counters for the current telemetry window and for the whole run.
#[derive(Clone, Copy)]
pub struct BusStats {
    pub kind: BusKind,
    pub window_start_us: u64,
    pub tx_ok_window: u32,
    pub tx_fail_window: u32,
    pub rx_window: u32,
    pub dt_max_us: u32,
    pub work_max_us: u32,
    pub total_tx_ok: u64,
    pub total_tx_fail: u64,
    pub total_rx: u64,
    pub loop_overruns: u32,
}

impl BusStats {
    pub fn new(now_us: u64, kind: BusKind) -> Self {
        Self {
            kind,
            window_start_us: now_us,
            tx_ok_window: 0,
            tx_fail_window: 0,
            rx_window: 0,
            dt_max_us: 0,
            work_max_us: 0,
            total_tx_ok: 0,
            total_tx_fail: 0,
            total_rx: 0,
            loop_overruns: 0,
        }
    }

    pub fn reset_window(&mut self, now_us: u64) {
        self.window_start_us = now_us;
        self.tx_ok_window = 0;
        self.tx_fail_window = 0;
        self.rx_window = 0;
        self.dt_max_us = 0;
        self.work_max_us = 0;
    }

    pub fn reset_totals(&mut self) {
        self.total_tx_ok = 0;
        self.total_tx_fail = 0;
        self.total_rx = 0;
        self.loop_overruns = 0;
    }

    pub fn note_tx(&mut self, accepted: bool) {
        if accepted {
            self.tx_ok_window = self.tx_ok_window.saturating_add(1);
            self.total_tx_ok = self.total_tx_ok.saturating_add(1);
        } else {
            self.tx_fail_window = self.tx_fail_window.saturating_add(1);
            self.total_tx_fail = self.total_tx_fail.saturating_add(1);
        }
    }

    pub fn note_rx(&mut self) {
        self.rx_window = self.rx_window.saturating_add(1);
        self.total_rx = self.total_rx.saturating_add(1);
    }

    pub fn note_timing(&mut self, dt_us: u32, work_us: u32) {
        self.dt_max_us = self.dt_max_us.max(dt_us);
        self.work_max_us = self.work_max_us.max(work_us);
        if dt_us > 1500 {
            self.loop_overruns = self.loop_overruns.saturating_add(1);
        }
    }

    /// Load in per mille, counting frames actually on the bus. The frame cost is the bus kind's
    /// nominal-bit equivalent: 120 bits for a classic 8-byte frame, 60 for an 8-byte FD frame with
    /// bit-rate switching.
    pub fn load_permille(&self, now_us: u64) -> (u16, u16) {
        let elapsed_us = now_us.saturating_sub(self.window_start_us).max(1);
        let bits = u64::from(self.kind.frame_bits());
        let frames = u64::from(self.tx_ok_window) + u64::from(self.rx_window);
        let attempted = frames + u64::from(self.tx_fail_window);
        let load = (frames * bits * 1000 / elapsed_us).min(2000) as u16;
        let attempt = (attempted * bits * 1000 / elapsed_us).min(2000) as u16;
        (load, attempt)
    }
}

/// One motor's counters. `expected` is one reply per control tick; every built-in protocol
/// answers each command, and DJI answers unasked at the same rate.
#[derive(Clone, Copy, Default)]
pub struct MotorStats {
    pub rx_window: u32,
    pub rx_total: u64,
    pub expected_window: u32,
    pub samples_window: u32,
    pub in_band_window: u32,
    pub abs_error_window: f32,
    pub max_error_window: f32,
    pub loss_permille: u16,
    pub accuracy_permille: u16,
    pub mae_rpm: f32,
}

impl MotorStats {
    pub fn receive(&mut self) {
        self.rx_window = self.rx_window.saturating_add(1);
        self.rx_total = self.rx_total.saturating_add(1);
    }

    pub fn record_sample(&mut self, target_rpm: f32, measured_rpm: f32) {
        let error = target_rpm - measured_rpm;
        let tolerance = 5.0_f32.max(target_rpm.abs() * 0.02);
        self.samples_window = self.samples_window.saturating_add(1);
        if error.abs() <= tolerance {
            self.in_band_window = self.in_band_window.saturating_add(1);
        }
        self.abs_error_window += error.abs();
        self.max_error_window = self.max_error_window.max(error.abs());
    }

    pub fn close_window(&mut self) {
        let lost = self.expected_window.saturating_sub(self.rx_window);
        self.loss_permille = if self.expected_window == 0 {
            0
        } else {
            (u64::from(lost) * 1000 / u64::from(self.expected_window)).min(1000) as u16
        };
        self.accuracy_permille = if self.samples_window == 0 {
            0
        } else {
            (u64::from(self.in_band_window) * 1000 / u64::from(self.samples_window)).min(1000)
                as u16
        };
        self.mae_rpm = if self.samples_window == 0 {
            0.0
        } else {
            self.abs_error_window / self.samples_window as f32
        };
    }

    pub fn reset_window(&mut self) {
        self.rx_window = 0;
        self.expected_window = 0;
        self.samples_window = 0;
        self.in_band_window = 0;
        self.abs_error_window = 0.0;
        self.max_error_window = 0.0;
        self.loss_permille = 0;
        self.accuracy_permille = 0;
        self.mae_rpm = 0.0;
    }
}
