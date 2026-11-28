//! The onboard WS2812B, one RGB pixel. Each bit is one 800 kHz PWM period of TIM3 channel 2, its
//! high time a '0' or a '1'; DMA feeds the compare values while the timer makes the waveform.

use embassy_stm32::Peri;
use embassy_stm32::peripherals::{DMA1_CH4, TIM3};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::simple_pwm::SimplePwm;
use embassy_stm32::timer::{Ch2, Channel};

use crate::Irqs;

/// The bit rate the WS2812B takes: 1250 ns a bit.
pub const BIT_HZ: Hertz = Hertz(800_000);

/// 224 low periods after the 24 bits, 280 µs: the reset later WS2812B revisions need (the first
/// needed 50 µs), so the next write starts a new pixel rather than continuing this one, whichever
/// revision the board carries.
const RESET_SLOTS: usize = 224;
/// PWM periods in one write: 24 bits and the reset.
pub(crate) const FRAME_LEN: usize = 24 + RESET_SLOTS;

/// The bit timing the timer resolved to, from `Led::timing_ns`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timing {
    /// One bit. The WS2812B wants 1250 ns.
    pub period_ns: u32,
    /// High time of a '0'. The WS2812B wants 400 ns, ±150.
    pub t0h_ns: u32,
    /// High time of a '1'. The WS2812B wants 800 ns, ±150.
    pub t1h_ns: u32,
}

pub struct Led {
    pwm: SimplePwm<'static, TIM3>,
    dma: Peri<'static, DMA1_CH4>,
    buf: &'static mut [u16; FRAME_LEN],
    high_0: u16,
    high_1: u16,
}

impl Led {
    /// Takes TIM3 already running at `BIT_HZ` with channel 2 on the pixel's data pin.
    pub(crate) fn new(
        pwm: SimplePwm<'static, TIM3>,
        dma: Peri<'static, DMA1_CH4>,
        buf: &'static mut [u16; FRAME_LEN],
    ) -> Self {
        // TIM3 counts at 260 MHz, so the period is 325 counts and fits a u16. 32% and 64% of it
        // are 400 and 800 ns.
        let max = pwm.max_duty_cycle();
        let duty = |permille: u32| u16::try_from(max * permille / 1000).unwrap_or(u16::MAX);
        Self {
            pwm,
            dma,
            buf,
            high_0: duty(320),
            high_1: duty(640),
        }
    }

    /// The timing the timer resolved to, read back from its own clock rather than assumed: a bench
    /// check that the waveform is in the WS2812B's tolerance.
    pub fn timing_ns(&self) -> Timing {
        let max = self.pwm.max_duty_cycle();
        let counts_hz = u64::from(self.pwm.get_frequency().0) * u64::from(max);
        let ns = |counts: u32| (u64::from(counts) * 1_000_000_000 / counts_hz) as u32;
        Timing {
            period_ns: ns(max),
            t0h_ns: ns(self.high_0.into()),
            t1h_ns: ns(self.high_1.into()),
        }
    }

    /// Shows `r`, `g`, `b`, and returns after the reset, about 310 µs later.
    pub async fn write(&mut self, r: u8, g: u8, b: u8) {
        let (bits, reset) = self.buf.split_at_mut(24);
        // The pixel takes green, red, blue, each most significant bit first.
        let grb = u32::from_be_bytes([0, g, r, b]);
        for (i, slot) in bits.iter_mut().enumerate() {
            *slot = if grb & (1 << (23 - i)) != 0 {
                self.high_1
            } else {
                self.high_0
            };
        }
        reset.fill(0);
        self.pwm
            .waveform::<Ch2, _, _>(self.dma.reborrow(), Irqs, Channel::Ch2, &self.buf[..])
            .await;
    }
}
