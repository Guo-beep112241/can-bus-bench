//! The speed loop, in output units. The derivative is on the measurement, so a target step does
//! not kick the actuator.

use crate::catalog::OutputKind;

#[derive(Clone, Copy, Debug)]
pub struct Gains {
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
}

impl Gains {
    pub const ZERO: Self = Self {
        kp: 0.0,
        ki: 0.0,
        kd: 0.0,
    };

    pub fn valid(self) -> bool {
        [self.kp, self.ki, self.kd]
            .iter()
            .all(|gain| gain.is_finite() && *gain >= 0.0)
    }

    /// Conservative starting values for a test, not a tuned result. Voltage is softer than
    /// current because the plant gain moves with speed and bus voltage.
    pub fn default_for(output: OutputKind) -> Self {
        match output {
            OutputKind::Current => Self {
                kp: 0.0030,
                ki: 0.0050,
                kd: 0.0,
            },
            OutputKind::Voltage => Self {
                kp: 0.0200,
                ki: 0.0500,
                kd: 0.0,
            },
            OutputKind::Torque => Self {
                kp: 0.0100,
                ki: 0.0200,
                kd: 0.0,
            },
            OutputKind::Power => Self {
                kp: 0.5,
                ki: 1.0,
                kd: 0.0,
            },
            OutputKind::Speed | OutputKind::Position | OutputKind::Mit | OutputKind::Hybrid => {
                Self::ZERO
            }
        }
    }
}

impl Default for Gains {
    fn default() -> Self {
        Self::ZERO
    }
}

#[derive(Clone, Copy)]
pub struct SpeedPid {
    gains: Gains,
    integral: f32,
    last_measured: Option<f32>,
    output_max: f32,
}

impl SpeedPid {
    pub const fn new(gains: Gains, output_max: f32) -> Self {
        Self {
            gains,
            integral: 0.0,
            last_measured: None,
            output_max,
        }
    }

    pub fn set_gains(&mut self, gains: Gains) {
        self.gains = gains;
        self.reset();
    }

    pub fn set_limit(&mut self, output_max: f32) {
        self.output_max = if output_max.is_finite() && output_max >= 0.0 {
            output_max
        } else {
            0.0
        };
        self.reset();
    }

    pub fn reset(&mut self) {
        self.integral = 0.0;
        self.last_measured = None;
    }

    /// `dt_s` is the nominal control period. A nonpositive or nonfinite value resets the loop and
    /// returns zero, so a bad time base cannot drive a motor.
    pub fn update(&mut self, target_rpm: f32, measured_rpm: f32, dt_s: f32) -> f32 {
        if !dt_s.is_finite() || dt_s <= 0.0 || self.output_max <= 0.0 {
            self.reset();
            return 0.0;
        }

        let error = target_rpm - measured_rpm;
        let next_integral =
            (self.integral + self.gains.ki * error * dt_s).clamp(-self.output_max, self.output_max);
        let derivative = self
            .last_measured
            .map_or(0.0, |last| -(measured_rpm - last) / dt_s);
        let output = self.gains.kp * error + next_integral + self.gains.kd * derivative;

        if !output.is_finite() {
            self.reset();
            return 0.0;
        }

        // Do not wind the integral further while the output already sits at its limit.
        let saturated =
            output >= self.output_max && error > 0.0 || output <= -self.output_max && error < 0.0;
        if !saturated {
            self.integral = next_integral;
        }
        self.last_measured = Some(measured_rpm);
        output.clamp(-self.output_max, self.output_max)
    }
}

impl Default for SpeedPid {
    fn default() -> Self {
        Self::new(Gains::ZERO, 0.0)
    }
}
