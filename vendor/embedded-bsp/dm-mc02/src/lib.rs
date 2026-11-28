//! The DM-MC02 board: its clocks, and the on-board peripherals every firmware here uses, each on
//! its fixed pins with the setup the firmwares share. `init` sets the clocks and returns a `Board`
//! with one field per peripheral, unopened; a firmware opens the ones it uses and ignores the rest.

#![no_std]
#![deny(unsafe_code)]
#![deny(unsafe_op_in_unsafe_fn)]
#![deny(clippy::undocumented_unsafe_blocks)]
#![deny(clippy::missing_safety_doc)]

mod can_rx;
mod fault;
mod memory;
#[cfg(target_os = "none")]
mod panic;
pub mod w25q64;
pub mod ws2812;

#[cfg(target_os = "none")]
pub use fault::log_last_fault;
pub use fault::{FaultRecord, last_fault_record, take_fault_record};

use can_frame::{FdFrame, Frame};
use core::num::{NonZeroU8, NonZeroU16};
use embassy_stm32::adc::{Adc, SampleTime};
use embassy_stm32::can::config::{
    DataBitTiming, FrameTransmissionConfig, NominalBitTiming, TxBufferMode,
};
use embassy_stm32::can::frame::Header;
use embassy_stm32::can::{
    self, BufferedCanReceiver, BufferedCanSender, BufferedFdCanReceiver, BufferedFdCanSender,
    CanConfigurator, RxBuf, RxFdBuf, TxBuf, TxFdBuf,
};
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Flex, Input, Level, Output, OutputType, Pull, Speed};
use embassy_stm32::i2c::{self, I2c};
use embassy_stm32::mode::{Async, Blocking};
use embassy_stm32::ospi::{self, Ospi};
use embassy_stm32::peripherals::{
    ADC1, DCMI, DMA1_CH0, DMA1_CH1, DMA1_CH2, DMA1_CH3, DMA1_CH4, DMA1_CH5, DMA1_CH6, DMA1_CH7,
    DMA2_CH0, DMA2_CH1, DMA2_CH2, DMA2_CH3, DMA2_CH4, DMA2_CH5, DMA2_CH6, DMA2_CH7, EXTI10, EXTI12,
    FDCAN1, FDCAN2, FDCAN3, I2C1, IWDG1, OCTOSPI1, PA0, PA1, PA2, PA3, PA4, PA5, PA6, PA7, PA8,
    PA9, PA10, PA11, PA12, PA15, PB0, PB1, PB2, PB3, PB5, PB6, PB7, PB8, PB9, PB10, PB11, PB12,
    PB13, PB14, PB15, PC0, PC1, PC2, PC3, PC4, PC5, PC6, PC7, PC8, PC9, PC10, PC11, PC12, PD0, PD1,
    PD2, PD3, PD4, PD5, PD6, PD7, PD8, PD9, PD10, PD11, PD12, PD13, PD14, PD15, PE0, PE1, PE2, PE3,
    PE4, PE5, PE6, PE7, PE8, PE9, PE10, PE11, PE12, PE13, PE14, PE15, SPI1, SPI2, SPI3, TIM1, TIM3,
    TIM5, TIM12, UART5, UART7, UART8, UART9, USART1, USART2, USART3, USART10, USB_OTG_HS,
};
use embassy_stm32::rcc::mux::{Fdcansel, Usbsel};
use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Hsi48Config, Pll, PllDiv, PllMul, PllPreDiv,
    PllSource, Sysclk, VoltageScale,
};
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use embassy_stm32::usart::{self, Parity, RingBufferedUartRx, StopBits, Uart, UartRx, UartTx};
use embassy_stm32::usb::{self, Driver};
use embassy_stm32::wdg::IndependentWatchdog;
use embassy_stm32::{Peri, bind_interrupts, dma, interrupt, pac, peripherals};
use embassy_time::{Delay, Instant};
use embedded_can::{Id, StandardId};
#[cfg(target_os = "none")]
use rtt_target as _;
use static_cell::{ConstStaticCell, StaticCell};
use w25q64::W25q64;
use ws2812::Led;

// SAFETY: Only zero-filled integer buffers belong in these NOLOAD sections. memory::init
// clears them before any port opens; the MPU keeps their storage non-cacheable. Only the two
// sections memory.x reserves match: any other would be neither cleared nor non-cacheable.
macro_rules! dma_static_cell {
    ($name:ident: [$element:ty; $len:expr] => ".dma_d1") => {
        #[allow(
            unsafe_code,
            reason = "Places BSP-owned DMA storage in its linker window"
        )]
        #[cfg_attr(target_os = "none", unsafe(link_section = ".dma_d1"))]
        static $name: ConstStaticCell<[$element; $len]> = ConstStaticCell::new([0; $len]);
    };
    ($name:ident: [$element:ty; $len:expr] => ".dma_d2") => {
        #[allow(
            unsafe_code,
            reason = "Places BSP-owned DMA storage in its linker window"
        )]
        #[cfg_attr(target_os = "none", unsafe(link_section = ".dma_d2"))]
        static $name: ConstStaticCell<[$element; $len]> = ConstStaticCell::new([0; $len]);
    };
}

bind_interrupts!(struct Irqs {
    FDCAN1_IT0 => can::IT0InterruptHandler<peripherals::FDCAN1>;
    FDCAN1_IT1 => can::IT1InterruptHandler<peripherals::FDCAN1>;
    FDCAN2_IT0 => can::IT0InterruptHandler<peripherals::FDCAN2>;
    FDCAN2_IT1 => can::IT1InterruptHandler<peripherals::FDCAN2>;
    FDCAN3_IT0 => can::IT0InterruptHandler<peripherals::FDCAN3>;
    FDCAN3_IT1 => can::IT1InterruptHandler<peripherals::FDCAN3>;
    UART5 => usart::InterruptHandler<peripherals::UART5>;
    UART7 => usart::InterruptHandler<peripherals::UART7>;
    UART8 => usart::InterruptHandler<peripherals::UART8>;
    UART9 => usart::InterruptHandler<peripherals::UART9>;
    USART2 => usart::InterruptHandler<peripherals::USART2>;
    USART3 => usart::InterruptHandler<peripherals::USART3>;
    USART10 => usart::InterruptHandler<peripherals::USART10>;
    USART1 => usart::InterruptHandler<peripherals::USART1>;
    DMA1_STREAM0 => dma::InterruptHandler<peripherals::DMA1_CH0>;
    DMA1_STREAM1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
    DMA1_STREAM2 => dma::InterruptHandler<peripherals::DMA1_CH2>;
    DMA1_STREAM3 => dma::InterruptHandler<peripherals::DMA1_CH3>;
    DMA1_STREAM4 => dma::InterruptHandler<peripherals::DMA1_CH4>;
    DMA1_STREAM5 => dma::InterruptHandler<peripherals::DMA1_CH5>;
    DMA1_STREAM6 => dma::InterruptHandler<peripherals::DMA1_CH6>;
    DMA1_STREAM7 => dma::InterruptHandler<peripherals::DMA1_CH7>;
    DMA2_STREAM0 => dma::InterruptHandler<peripherals::DMA2_CH0>;
    DMA2_STREAM1 => dma::InterruptHandler<peripherals::DMA2_CH1>;
    DMA2_STREAM2 => dma::InterruptHandler<peripherals::DMA2_CH2>;
    DMA2_STREAM3 => dma::InterruptHandler<peripherals::DMA2_CH3>;
    DMA2_STREAM4 => dma::InterruptHandler<peripherals::DMA2_CH4>;
    DMA2_STREAM5 => dma::InterruptHandler<peripherals::DMA2_CH5>;
    DMA2_STREAM6 => dma::InterruptHandler<peripherals::DMA2_CH6>;
    DMA2_STREAM7 => dma::InterruptHandler<peripherals::DMA2_CH7>;
    EXTI15_10 => exti::InterruptHandler<interrupt::typelevel::EXTI15_10>;
    OTG_HS => usb::InterruptHandler<peripherals::USB_OTG_HS>;
});

/// The onboard BMI088, on SPI2 with its two chip selects.
pub type Bmi088 =
    devices::bmi088::Bmi088<Spi<'static, Blocking, spi::mode::Master>, Output<'static>>;

/// The USB driver on the board's USB-C port, full speed.
pub type Usb = Driver<'static, USB_OTG_HS>;

pub struct Board {
    /// Why the board last reset, read before `init` clears it.
    pub reset_cause: ResetCause,
    pub can1: Can1,
    pub can2: Can2,
    pub can3: Can3,
    pub imu: Imu,
    pub uart5: Uart5,
    pub usart1: Usart1,
    pub uart7: Uart7,
    pub usart10: Usart10,
    pub uart8: Uart8,
    pub uart9: Uart9,
    pub usart2: Usart2,
    pub usart3: Usart3,
    pub tim5: Tim5,
    pub tim1: Tim1,
    pub spi1: Spi1,
    pub spi3: Spi3,
    pub i2c1: I2c1,
    pub adc1: Adc1,
    pub power: Power,
    pub key: Key,
    pub user_io: UserIo,
    pub heater: Heater,
    pub camera: Camera,
    pub watchdog: Watchdog,
    pub usb: UsbPort,
    pub led: LedPin,
    pub buzzer: BuzzerPin,
    pub flash: Flash,
}

/// Sets the clocks and hands out the board. Call once, first.
pub fn init() -> Board {
    // HSE 24 MHz. SYSCLK 520 MHz, the most this H723 allows without setting the CPU_FREQ_BOOST
    // option byte, which disables TCM ECC. PLL2Q 80 MHz clocks FDCAN.
    let mut config = embassy_stm32::Config::default();
    config.rcc.hse = Some(Hse {
        freq: Hertz(24_000_000),
        mode: HseMode::Oscillator,
    });
    config.rcc.pll1 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV12,
        mul: PllMul::MUL260,
        divp: Some(PllDiv::DIV1),
        divq: Some(PllDiv::DIV2),
        divr: Some(PllDiv::DIV2),
    });
    config.rcc.pll2 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV12,
        mul: PllMul::MUL240,
        divp: Some(PllDiv::DIV2),
        divq: Some(PllDiv::DIV6),
        divr: Some(PllDiv::DIV2),
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV2;
    config.rcc.apb1_pre = APBPrescaler::DIV2;
    config.rcc.apb2_pre = APBPrescaler::DIV2;
    config.rcc.apb3_pre = APBPrescaler::DIV2;
    config.rcc.apb4_pre = APBPrescaler::DIV2;
    config.rcc.voltage_scale = VoltageScale::Scale0;
    // The mux defaults to HSE, which still works but gives coarser CAN bit timing.
    config.rcc.mux.fdcansel = Fdcansel::PLL2_Q;
    // USB takes the 48 MHz internal oscillator, trimmed against the host's start-of-frame packets
    // (CRS): free-running, it is not accurate enough for full speed.
    config.rcc.hsi48 = Some(Hsi48Config {
        sync_from_usb: true,
    });
    config.rcc.mux.usbsel = Usbsel::HSI48;
    // The I/O compensation cell, which ST advises for fast edges: embassy drives the FDCAN pins
    // at its highest speed, and OCTOSPI runs at 65 MHz. embassy turns the cell on only with CSI,
    // its clock.
    config.rcc.csi = true;
    let reset_cause = reset_cause();
    let p = embassy_stm32::init(config);
    enable_rtc_apb_clock();
    #[cfg(target_os = "none")]
    memory::init();
    // Keep PC15 high permanently: dropping an `Output` disconnects the pin, including its pull-up.
    core::mem::forget(Output::new(p.PC15, Level::High, Speed::Low));
    Board {
        reset_cause,
        can1: Can1 {
            fdcan: p.FDCAN1,
            rx: p.PD0,
            tx: p.PD1,
        },
        can2: Can2 {
            fdcan: p.FDCAN2,
            rx: p.PB5,
            tx: p.PB6,
        },
        can3: Can3 {
            fdcan: p.FDCAN3,
            rx: p.PD12,
            tx: p.PD13,
        },
        imu: Imu {
            spi: p.SPI2,
            sck: p.PB13,
            mosi: p.PC1,
            miso: p.PC2,
            accel_cs: p.PC0,
            gyro_cs: p.PC3,
            accel_int: p.PE10,
            accel_exti: p.EXTI10,
            gyro_int: p.PE12,
            gyro_exti: p.EXTI12,
        },
        uart5: Uart5 {
            uart: p.UART5,
            rx: p.PD2,
            rx_dma: p.DMA1_CH5,
        },
        usart1: Usart1 {
            uart: p.USART1,
            rx: p.PA10,
            tx: p.PA9,
            tx_dma: p.DMA1_CH1,
            rx_dma: p.DMA1_CH0,
        },
        uart7: Uart7 {
            uart: p.UART7,
            rx: p.PE7,
            tx: p.PE8,
            tx_dma: p.DMA1_CH2,
            rx_dma: p.DMA1_CH3,
        },
        usart10: Usart10 {
            uart: p.USART10,
            rx: p.PE2,
            tx: p.PE3,
            tx_dma: p.DMA1_CH6,
            rx_dma: p.DMA1_CH7,
        },
        uart8: Uart8 {
            uart: p.UART8,
            rx: p.PE0,
            tx: p.PE1,
            tx_dma: p.DMA2_CH0,
            rx_dma: p.DMA2_CH1,
        },
        uart9: Uart9 {
            uart: p.UART9,
            rx: p.PD14,
            tx: p.PD15,
            tx_dma: p.DMA2_CH2,
            rx_dma: p.DMA2_CH3,
        },
        usart2: Usart2 {
            uart: p.USART2,
            rx: p.PD6,
            tx: p.PD5,
            de: p.PD4,
            tx_dma: p.DMA2_CH4,
            rx_dma: p.DMA2_CH5,
        },
        usart3: Usart3 {
            uart: p.USART3,
            rx: p.PD9,
            tx: p.PD8,
            de: p.PB14,
            tx_dma: p.DMA2_CH6,
            rx_dma: p.DMA2_CH7,
        },
        tim5: Tim5 {
            tim: p.TIM5,
            pwm1: p.PA0,
            pwm2: p.PA2,
        },
        tim1: Tim1 {
            tim: p.TIM1,
            pwm3: p.PE9,
            pwm4: p.PE13,
        },
        spi1: Spi1 {
            spi: p.SPI1,
            sck: p.PB3,
            mosi: p.PD7,
            cs: p.PE15,
            dc: p.PD10,
            backlight: p.PB10,
            reset: p.PB11,
        },
        spi3: Spi3 {
            spi: p.SPI3,
            sck: p.PC10,
            miso: p.PC11,
            mosi: p.PC12,
        },
        i2c1: I2c1 {
            i2c: p.I2C1,
            scl: p.PB8,
            sda: p.PB9,
        },
        adc1: Adc1 {
            adc: p.ADC1,
            battery: p.PC4,
            lcd_key: p.PA5,
        },
        // Start both switched 24 V outputs low rather than leaving them floating until opened.
        power: Power(Rails {
            power_1: Output::new(p.PC14, Level::Low, Speed::Low),
            power_2: Output::new(p.PC13, Level::Low, Speed::Low),
        }),
        key: Key { pin: p.PA15 },
        user_io: UserIo { pin: p.PE14 },
        heater: Heater { pin: p.PB1 },
        camera: Camera {
            dcmi: p.DCMI,
            d0: p.PC6,
            d1: p.PC7,
            d2: p.PC8,
            d3: p.PC9,
            d4: p.PE4,
            d5: p.PD3,
            d6: p.PE5,
            d7: p.PE6,
            hsync: p.PA4,
            vsync: p.PB7,
            pixclk: p.PA6,
            clock_out: p.PA8,
            reset: p.PB12,
            power_down: p.PC5,
        },
        watchdog: Watchdog { iwdg: p.IWDG1 },
        usb: UsbPort {
            usb: p.USB_OTG_HS,
            dp: p.PA12,
            dm: p.PA11,
        },
        led: LedPin {
            tim: p.TIM3,
            din: p.PA7,
            dma: p.DMA1_CH4,
        },
        buzzer: BuzzerPin {
            tim: p.TIM12,
            pin: p.PB15,
        },
        flash: Flash {
            ospi: p.OCTOSPI1,
            clk: p.PB2,
            ncs: p.PE11,
            io0: p.PD11,
            io1: p.PB0,
            io2: p.PA3,
            io3: p.PA1,
        },
    }
}

/// Why the board last reset, from RCC_RSR, whose flags gather until cleared: the first that
/// applies, in this order, since a power-on also sets the brown-out and pin flags, and every
/// reset the pin flag.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResetCause {
    /// The independent watchdog: a hung loop or a fault.
    Watchdog,
    /// A reset requested through SYSRESETREQ by firmware or a debug probe.
    Software,
    PowerOn,
    /// The supply dipped below the brown-out threshold without powering off.
    BrownOut,
    /// The reset pin, or a debug probe driving it.
    Pin,
    /// The window watchdog, low-power management or a domain reset, none of which this repo
    /// uses.
    Other,
}

/// Reads RCC_RSR's flags, then clears them, so the next boot sees only its own reset.
fn reset_cause() -> ResetCause {
    let rsr = pac::RCC.rsr().read();
    pac::RCC.rsr().modify(|w| w.set_rmvf(true));
    if rsr.iwdg1rstf() {
        ResetCause::Watchdog
    } else if rsr.sftrstf() {
        ResetCause::Software
    } else if rsr.porrstf() {
        ResetCause::PowerOn
    } else if rsr.borrstf() {
        ResetCause::BrownOut
    } else if rsr.pinrstf() {
        ResetCause::Pin
    } else {
        ResetCause::Other
    }
}

// RTC backup registers 18..31 retain a panic location across SYSRESETREQ. Write the marker last
// so a watchdog reset during recording cannot publish a partial location. No RTC clock is needed.
const PANIC_MARKER: u32 = 0x5041_4e49;

/// The last panic's line and final 48 bytes of its source path, zero-padded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PanicLocation {
    pub line: u32,
    pub file: [u8; 48],
}

impl PanicLocation {
    fn new(file: &str, line: u32) -> Self {
        let source = file.as_bytes();
        let source = &source[source.len().saturating_sub(48)..];
        let mut file = [0; 48];
        file[..source.len()].copy_from_slice(source);
        Self { line, file }
    }
}

fn enable_rtc_apb_clock() {
    pac::RCC.apb4enr().modify(|w| w.set_rtcapben(true));
    let _ = pac::RCC.apb4enr().read();
}

fn enable_backup_writes() -> bool {
    enable_rtc_apb_clock();
    pac::PWR.cr1().modify(|w| w.set_dbp(true));
    // A failed backup-domain unlock must not prevent the panic handler from resetting.
    (0..1024).any(|_| pac::PWR.cr1().read().dbp())
}

/// Retains a panic location in RTC backup registers 18..31 before resetting. Call after `init`.
/// The record survives a CPU reset, but not a backup-domain reset or loss of backup power.
/// If backup write access does not latch within 1024 polls, recording is skipped.
pub fn record_panic_location(file: &str, line: u32) {
    if !enable_backup_writes() {
        return;
    }
    pac::RTC.bkpr(18).write(|w| w.0 = 0);
    let location = PanicLocation::new(file, line);
    for (index, word) in location.file.as_chunks::<4>().0.iter().enumerate() {
        pac::RTC.bkpr(20 + index).write(|w| {
            w.0 = u32::from_le_bytes(*word);
        });
    }
    pac::RTC.bkpr(19).write(|w| w.0 = line);
    pac::RTC.bkpr(18).write(|w| w.0 = PANIC_MARKER);
}

/// Reads and clears a retained panic location. Call after `init`, before opening peripherals.
/// Returns `None` if no valid record exists or backup write access does not latch within 1024 polls.
pub fn take_panic_location() -> Option<PanicLocation> {
    if !enable_backup_writes() {
        return None;
    }
    if pac::RTC.bkpr(18).read().0 != PANIC_MARKER {
        return None;
    }
    let line = pac::RTC.bkpr(19).read().0;
    let mut file = [0; 48];
    for (index, bytes) in file.as_chunks_mut::<4>().0.iter_mut().enumerate() {
        bytes.copy_from_slice(&pac::RTC.bkpr(20 + index).read().0.to_le_bytes());
    }
    pac::RTC.bkpr(18).write(|w| w.0 = 0);
    Some(PanicLocation { line, file })
}

/// A CAN bus's two ends, from `open`.
pub type CanBus = (CanTx, CanRx);

/// A bus's sending end. It takes `can_frame::Frame`, not the HAL's, so nothing that builds frames
/// depends on the HAL.
pub struct CanTx(BufferedCanSender);

impl CanTx {
    /// Queues a frame and samples its acceptance time after the transport call.
    /// Returns `None` on rejection. This timestamp is not on-wire TX completion.
    pub fn try_write_timestamped(&mut self, frame: Frame) -> Option<Instant> {
        self.try_write(frame).then(Instant::now)
    }

    // TODO: count dropped frames for telemetry.
    /// Queues `frame` without waiting: `false` when the 8-frame queue is full and it is dropped.
    pub fn try_write(&mut self, frame: Frame) -> bool {
        // Cannot fail: a `can_frame::Frame` has a standard ID and at most 8 bytes.
        let frame = can::Frame::new_standard(frame.id(), frame.data()).unwrap();
        self.0.try_write(frame).is_ok()
    }
}

/// A bus's receiving end, over a 16-frame queue.
pub struct CanRx(BufferedCanReceiver, can_rx::Diagnostics);

/// Receive queue depth, independent of the processing budget.
pub const CAN_RX_CAPACITY: usize = 16;

/// Maximum raw queue entries inspected per receive batch, including errors and rejected frames.
pub const CAN_RX_BUDGET: usize = 16;

impl CanRx {
    // TODO: count bus errors and bus-off recoveries, for telemetry.
    /// The next frame with its local reception time, or `None` after an empty or rejected batch.
    /// Skips queued bus errors so later frames are still read, and skips extended IDs and
    /// remote frames: nothing on these buses sends either.
    pub fn try_receive(&self) -> Option<(Frame, embassy_time::Instant)> {
        self.receive_batch().next()
    }

    /// Inspects at most `CAN_RX_BUDGET` raw entries, counting errors and rejected frames too.
    /// Call once per bus per control tick. Reception timestamps survive queueing unchanged.
    /// Reaching the budget increments a counter and rate-limits a warning to once per second.
    /// It does not prove that queued traffic remains or that frames were lost.
    pub fn receive_batch(&self) -> impl Iterator<Item = (Frame, embassy_time::Instant)> + '_ {
        can_rx::batch(
            || self.0.try_receive().ok(),
            |item| {
                let envelope = item.ok()?;
                let (Id::Standard(id), false) =
                    (envelope.frame.id(), envelope.frame.header().rtr())
                else {
                    return None;
                };
                Frame::new(id.as_raw(), envelope.frame.data()).map(|frame| (frame, envelope.ts))
            },
            || self.1.budget_reached(),
        )
    }

    /// Batches that inspected the whole budget since this bus opened, saturating at `u32::MAX`.
    /// A full batch counts even if the queue was empty afterward; no extra entry is consumed.
    pub fn budget_exhaustions(&self) -> u32 {
        self.1.total()
    }
}

/// A bus opened for CAN FD, from `open_fd`: its two ends.
pub type FdCanBus = (FdCanTx, FdCanRx);

/// FD data bitrate; all FD devices on the bus must match it. Arbitration and classic frames use 1
/// Mbit/s. At 5 Mbit/s, a bit is 200 ns, near the transceiver loop delay, so `open_fd` enables
/// transmitter delay compensation, which embassy-stm32 0.6 omits.
pub const FD_DATA_BITRATE_BPS: u32 = 5_000_000;

/// An FD bus's sending end: classic frames for the motors, FD frames where chosen.
pub struct FdCanTx(BufferedFdCanSender);

impl FdCanTx {
    /// Queues `frame` as a classic frame without waiting: `false` when the 8-frame queue is full
    /// and it is dropped.
    pub fn try_write(&mut self, frame: Frame) -> bool {
        // Cannot fail: a `can_frame::Frame` has a standard ID and at most 8 bytes.
        let frame = can::frame::FdFrame::new_standard(frame.id(), frame.data()).unwrap();
        self.0.try_write(frame).is_ok()
    }

    /// Queues `frame` as an FD frame with bit-rate switching, the same way.
    pub fn try_write_fd(&mut self, frame: FdFrame) -> bool {
        // Cannot fail: a `can_frame::FdFrame` has a standard ID and an FD length.
        let id = StandardId::new(frame.id()).unwrap();
        let header = Header::new_fd(id.into(), frame.data().len() as u8, false, true);
        let frame = can::frame::FdFrame::new(header, frame.data()).unwrap();
        self.0.try_write(frame).is_ok()
    }
}

/// A frame from an FD bus, which carries both kinds.
pub enum Received {
    Classic(Frame),
    Fd(FdFrame),
}

/// An FD bus's receiving end, over a 16-frame queue.
pub struct FdCanRx(BufferedFdCanReceiver, can_rx::Diagnostics);

impl FdCanRx {
    /// The next frame with its local reception time, or `None` after an empty or rejected batch.
    /// Skips what `CanRx::try_receive` skips.
    pub fn try_receive(&self) -> Option<(Received, embassy_time::Instant)> {
        self.receive_batch().next()
    }

    /// Inspects at most `CAN_RX_BUDGET` raw entries, counting errors and rejected frames too.
    /// Call once per bus per control tick. Reception timestamps survive queueing unchanged.
    /// Reaching the budget increments a counter and rate-limits a warning to once per second.
    /// It does not prove that queued traffic remains or that frames were lost.
    pub fn receive_batch(&self) -> impl Iterator<Item = (Received, embassy_time::Instant)> + '_ {
        can_rx::batch(
            || self.0.try_receive().ok(),
            |item| {
                let envelope = item.ok()?;
                let (Id::Standard(id), false) =
                    (envelope.frame.id(), envelope.frame.header().rtr())
                else {
                    return None;
                };
                let (id, data) = (id.as_raw(), envelope.frame.data());
                let frame = if envelope.frame.header().fdcan() {
                    FdFrame::new(id, data).map(Received::Fd)
                } else {
                    Frame::new(id, data).map(Received::Classic)
                };
                frame.map(|frame| (frame, envelope.ts))
            },
            || self.1.budget_reached(),
        )
    }

    /// Batches that inspected the whole budget since this bus opened, saturating at `u32::MAX`.
    /// A full batch counts even if the queue was empty afterward; no extra entry is consumed.
    pub fn budget_exhaustions(&self) -> u32 {
        self.1.total()
    }
}

/// CAN1 on PD0/PD1.
pub struct Can1 {
    fdcan: Peri<'static, FDCAN1>,
    rx: Peri<'static, PD0>,
    tx: Peri<'static, PD1>,
}

/// CAN2 on PB5/PB6.
pub struct Can2 {
    fdcan: Peri<'static, FDCAN2>,
    rx: Peri<'static, PB5>,
    tx: Peri<'static, PB6>,
}

/// CAN3 on PD12/PD13.
pub struct Can3 {
    fdcan: Peri<'static, FDCAN3>,
    rx: Peri<'static, PD12>,
    tx: Peri<'static, PD13>,
}

// Each CAN bus's transceiver is powered from USB or the 24V input, so a board powered only by the
// debug probe cannot talk on any of them.
impl Can1 {
    /// Classic CAN at 1 Mbit/s, in `nominal_bit_timing`.
    pub fn open(self) -> CanBus {
        static TX: StaticCell<TxBuf<8>> = StaticCell::new();
        static RX: StaticCell<RxBuf<CAN_RX_CAPACITY>> = StaticCell::new();
        let can = CanConfigurator::new(self.fdcan, self.rx, self.tx, Irqs);
        buffered(can, TX.init(TxBuf::new()), RX.init(RxBuf::new()), 1)
    }
    /// CAN FD: see `FD_DATA_BITRATE_BPS`. Only for a bus whose every device tolerates FD.
    pub fn open_fd(self) -> FdCanBus {
        static TX: StaticCell<TxFdBuf<8>> = StaticCell::new();
        static RX: StaticCell<RxFdBuf<CAN_RX_CAPACITY>> = StaticCell::new();
        let can = CanConfigurator::new(self.fdcan, self.rx, self.tx, Irqs);
        buffered_fd(
            can,
            pac::FDCAN1,
            TX.init(TxFdBuf::new()),
            RX.init(RxFdBuf::new()),
            1,
        )
    }
}

impl Can2 {
    /// Classic CAN at 1 Mbit/s, in `nominal_bit_timing`.
    pub fn open(self) -> CanBus {
        static TX: StaticCell<TxBuf<8>> = StaticCell::new();
        static RX: StaticCell<RxBuf<CAN_RX_CAPACITY>> = StaticCell::new();
        let can = CanConfigurator::new(self.fdcan, self.rx, self.tx, Irqs);
        buffered(can, TX.init(TxBuf::new()), RX.init(RxBuf::new()), 2)
    }
    /// CAN FD: see `FD_DATA_BITRATE_BPS`. Only for a bus whose every device tolerates FD.
    pub fn open_fd(self) -> FdCanBus {
        static TX: StaticCell<TxFdBuf<8>> = StaticCell::new();
        static RX: StaticCell<RxFdBuf<CAN_RX_CAPACITY>> = StaticCell::new();
        let can = CanConfigurator::new(self.fdcan, self.rx, self.tx, Irqs);
        buffered_fd(
            can,
            pac::FDCAN2,
            TX.init(TxFdBuf::new()),
            RX.init(RxFdBuf::new()),
            2,
        )
    }
}

impl Can3 {
    /// Classic CAN at 1 Mbit/s, in `nominal_bit_timing`.
    pub fn open(self) -> CanBus {
        static TX: StaticCell<TxBuf<8>> = StaticCell::new();
        static RX: StaticCell<RxBuf<CAN_RX_CAPACITY>> = StaticCell::new();
        let can = CanConfigurator::new(self.fdcan, self.rx, self.tx, Irqs);
        buffered(can, TX.init(TxBuf::new()), RX.init(RxBuf::new()), 3)
    }
    /// CAN FD: see `FD_DATA_BITRATE_BPS`. Only for a bus whose every device tolerates FD.
    pub fn open_fd(self) -> FdCanBus {
        static TX: StaticCell<TxFdBuf<8>> = StaticCell::new();
        static RX: StaticCell<RxFdBuf<CAN_RX_CAPACITY>> = StaticCell::new();
        let can = CanConfigurator::new(self.fdcan, self.rx, self.tx, Irqs);
        buffered_fd(
            can,
            pac::FDCAN3,
            TX.init(TxFdBuf::new()),
            RX.init(RxFdBuf::new()),
            3,
        )
    }
}

/// 1 Mbit/s from the 80 MHz kernel: 1 + 59 + 20 quanta, 75% sample point, resync jump 20. This
/// tolerates more clock mismatch than embassy `set_bitrate` (10 quanta, 90%, jump 1), with which
/// the board failed to receive FD frames on the bench.
fn nominal_bit_timing() -> NominalBitTiming {
    let n = |v| NonZeroU8::new(v).unwrap();
    NominalBitTiming {
        prescaler: NonZeroU16::new(1).unwrap(),
        seg1: n(59),
        seg2: n(20),
        sync_jump_width: n(20),
    }
}

/// Frames leave in the order they are written. embassy's default priority queue sends the lowest ID
/// first and, among frames with one ID, the lowest buffer index, so a motor's clear-error and enable
/// could swap.
const TX_BUFFER_MODE: TxBufferMode = TxBufferMode::Fifo;

/// The sender and receiver keep the bus running after the `BufferedCan` they came from is dropped.
fn buffered(
    mut can: CanConfigurator<'static>,
    tx: &'static mut TxBuf<8>,
    rx: &'static mut RxBuf<CAN_RX_CAPACITY>,
    bus: u8,
) -> CanBus {
    let config = can
        .config()
        .set_nominal_bit_timing(nominal_bit_timing())
        .set_tx_buffer_mode(TX_BUFFER_MODE);
    can.set_config(config);
    let can = can.into_normal_mode().buffered(tx, rx);
    (
        CanTx(can.writer()),
        CanRx(can.reader(), can_rx::Diagnostics::new(bus)),
    )
}

/// The same, with FD frames' data at `FD_DATA_BITRATE_BPS`, with bit-rate switching allowed, and
/// transmitter delay compensation on `regs`, the same controller's registers.
fn buffered_fd(
    mut can: CanConfigurator<'static>,
    regs: pac::can::Fdcan,
    tx: &'static mut TxFdBuf<8>,
    rx: &'static mut RxFdBuf<CAN_RX_CAPACITY>,
    bus: u8,
) -> FdCanBus {
    // Data phase: 1 + 13 + 2 quanta, sample point 87.5%, resync jump 2.
    let n = |v| NonZeroU8::new(v).unwrap();
    let one = NonZeroU16::new(1).unwrap();
    let config = can
        .config()
        .set_nominal_bit_timing(nominal_bit_timing())
        .set_tx_buffer_mode(TX_BUFFER_MODE)
        .set_data_bit_timing(DataBitTiming {
            // Ignored by embassy-stm32 0.6: see `delay_compensation`.
            transceiver_delay_compensation: true,
            prescaler: one,
            seg1: n(13),
            seg2: n(2),
            sync_jump_width: n(2),
        })
        .set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
    can.set_config(config);
    let can = can.into_normal_mode();
    delay_compensation(regs);
    let can = can.buffered_fd(tx, rx);
    (
        FdCanTx(can.writer()),
        FdCanRx(can.reader(), can_rx::Diagnostics::new(bus)),
    )
}

/// Set delay compensation after `start`, which rewrites DBTP. embassy-stm32 0.6 writes neither TDCR
/// nor DBTP.TDC. Enter INIT with configuration changes allowed, set TDCO in minimum time quanta and
/// DBTP.TDC, then exit. Each wait is bounded; the bus comes up either way.
fn delay_compensation(regs: pac::can::Fdcan) {
    let wait = |done: &dyn Fn() -> bool| (0..100_000).any(|_| done());
    regs.cccr().modify(|w| w.set_init(true));
    if wait(&|| regs.cccr().read().init()) {
        regs.cccr().modify(|w| w.set_cce(true));
        let dbtp = regs.dbtp().read();
        // Registers store each value minus one. TDCO is data-phase seg1 in minimum time quanta, one
        // quantum before the sample point, as ST HAL recommends.
        let offset_mtq = (u16::from(dbtp.dbrp()) + 1) * (u16::from(dbtp.dtseg1()) + 1);
        regs.tdcr().write(|w| {
            w.set_tdco(offset_mtq.min(127) as u8);
            w.set_tdcf(0);
        });
        regs.dbtp().modify(|w| w.set_tdc(true));
    }
    regs.cccr().modify(|w| w.set_cce(false));
    regs.cccr().modify(|w| w.set_init(false));
    wait(&|| !regs.cccr().read().init());
}

/// The onboard BMI088 on SPI2: PB13 SCK, PC1 MOSI, PC2 MISO, with active-low chip selects PC0 for
/// the accelerometer and PC3 for the gyroscope.
pub struct Imu {
    spi: Peri<'static, SPI2>,
    sck: Peri<'static, PB13>,
    mosi: Peri<'static, PC1>,
    miso: Peri<'static, PC2>,
    accel_cs: Peri<'static, PC0>,
    gyro_cs: Peri<'static, PC3>,
    accel_int: Peri<'static, PE10>,
    accel_exti: Peri<'static, EXTI10>,
    gyro_int: Peri<'static, PE12>,
    gyro_exti: Peri<'static, EXTI12>,
}

impl Imu {
    /// Blocks for about 99 ms; see `devices::bmi088::Bmi088::new`.
    pub fn open(self) -> Result<Bmi088, devices::bmi088::Error> {
        let Imu {
            spi,
            sck,
            mosi,
            miso,
            accel_cs,
            gyro_cs,
            ..
        } = self;
        bmi088(spi, sck, mosi, miso, accel_cs, gyro_cs)
    }

    /// `open`, with each chip's data-ready interrupt on: the accelerometer's on INT1 (PE10), the
    /// gyroscope's on INT3 (PE12). Both are driven low when a sample is ready, so await a falling
    /// edge.
    pub fn open_with_ready(self) -> Result<(Bmi088, ImuReady), devices::bmi088::Error> {
        let Imu {
            spi,
            sck,
            mosi,
            miso,
            accel_cs,
            gyro_cs,
            accel_int,
            accel_exti,
            gyro_int,
            gyro_exti,
        } = self;
        let mut imu = bmi088(spi, sck, mosi, miso, accel_cs, gyro_cs)?;
        imu.enable_data_ready()?;
        let ready = ImuReady {
            accel: ExtiInput::new(accel_int, accel_exti, Pull::None, Irqs),
            gyro: ExtiInput::new(gyro_int, gyro_exti, Pull::None, Irqs),
        };
        Ok((imu, ready))
    }
}

/// Mode 3. The BMI088 allows 10 MHz; SPI2's 260 MHz kernel clock (PLL1Q) divides to 8.125 MHz.
fn bmi088(
    spi: Peri<'static, SPI2>,
    sck: Peri<'static, PB13>,
    mosi: Peri<'static, PC1>,
    miso: Peri<'static, PC2>,
    accel_cs: Peri<'static, PC0>,
    gyro_cs: Peri<'static, PC3>,
) -> Result<Bmi088, devices::bmi088::Error> {
    let mut config = spi::Config::default();
    config.mode = spi::MODE_3;
    config.frequency = Hertz(10_000_000);
    let spi = Spi::new_blocking(spi, sck, mosi, miso, config);
    let accel_cs = Output::new(accel_cs, Level::High, Speed::VeryHigh);
    let gyro_cs = Output::new(gyro_cs, Level::High, Speed::VeryHigh);
    Bmi088::new(spi, accel_cs, gyro_cs, &mut Delay)
}

/// The BMI088's data-ready lines, from `Imu::open_with_ready`.
pub struct ImuReady {
    pub accel: ExtiInput<'static, Async>,
    pub gyro: ExtiInput<'static, Async>,
}

// The serial ports are named by their UART, not by what a firmware uses them for, which changes:
// each `open` takes the line settings. `dr16_config` and `referee_config` are the two in use.

/// The DR16's line, as the board's inverter on UART5 leaves it: 100000 baud 8E2.
///
/// ```
/// use embassy_stm32::usart::{DataBits, Parity, StopBits};
///
/// let config = dm_mc02::dr16_config();
/// assert_eq!(config.baudrate, 100_000);
/// assert_eq!(config.data_bits, DataBits::DataBits8);
/// assert_eq!(config.parity, Parity::ParityEven);
/// assert_eq!(config.stop_bits, StopBits::STOP2);
/// ```
pub fn dr16_config() -> usart::Config {
    let mut config = usart::Config::default();
    config.baudrate = 100_000;
    config.parity = Parity::ParityEven;
    config.stop_bits = StopBits::STOP2;
    config
}

/// The referee system's line: 115200 8N1.
///
/// ```
/// use embassy_stm32::usart::{DataBits, Parity, StopBits};
///
/// let config = dm_mc02::referee_config();
/// assert_eq!(config.baudrate, 115_200);
/// assert_eq!(config.data_bits, DataBits::DataBits8);
/// assert_eq!(config.parity, Parity::ParityNone);
/// assert_eq!(config.stop_bits, StopBits::STOP1);
/// ```
pub fn referee_config() -> usart::Config {
    let mut config = usart::Config::default();
    config.baudrate = 115_200;
    config
}

// Separate budgets: one idle-delimited read, one TX DMA transfer, and unread serial RX data.
const REMOTE_RX_CAPACITY: usize = 256;
const SERIAL_TX_CAPACITY: usize = 256;
const SERIAL_RX_CAPACITY: usize = 256;

/// UART5, the DBUS port: RX only, on PD2 through an inverter on the board, for an SBUS or DBUS
/// receiver. Its TX pin, PC12, is SPI3's MOSI on the expansion header, and is left unclaimed.
pub struct Uart5 {
    uart: Peri<'static, UART5>,
    rx: Peri<'static, PD2>,
    rx_dma: Peri<'static, DMA1_CH5>,
}

impl Uart5 {
    pub fn open(self, config: usart::Config) -> RemoteRx {
        dma_static_cell!(BUF: [u8; REMOTE_RX_CAPACITY] => ".dma_d2");
        RemoteRx {
            uart: UartRx::new(self.uart, self.rx, self.rx_dma, Irqs, config).unwrap(),
            buf: BUF.take(),
        }
    }
}

/// DBUS RX uses an owned non-cacheable DMA buffer, then copies into the caller's slice.
pub struct RemoteRx {
    uart: UartRx<'static, Async>,
    buf: &'static mut [u8; REMOTE_RX_CAPACITY],
}

impl RemoteRx {
    /// Receives up to `buffer.len()` bytes, at most 256, ending at idle or when full.
    pub async fn read_until_idle(&mut self, buffer: &mut [u8]) -> Result<usize, usart::Error> {
        if buffer.len() > self.buf.len() {
            return Err(usart::Error::BufferTooLong);
        }
        if buffer.is_empty() {
            return Ok(0);
        }
        let len = self
            .uart
            .read_until_idle(&mut self.buf[..buffer.len()])
            .await?;
        buffer[..len].copy_from_slice(&self.buf[..len]);
        Ok(len)
    }
}

/// USART1, serial P10 (5 V): RX on PA10, TX on PA9.
pub struct Usart1 {
    uart: Peri<'static, USART1>,
    rx: Peri<'static, PA10>,
    tx: Peri<'static, PA9>,
    tx_dma: Peri<'static, DMA1_CH1>,
    rx_dma: Peri<'static, DMA1_CH0>,
}

impl Usart1 {
    /// RX goes into a 256-byte DMA ring, which at 115200 baud fills in 22 ms, so no byte is lost
    /// while the reader decodes. RX is pulled up whatever `config` says, since with nothing
    /// attached a floating line reads as noise.
    pub fn open(self, config: usart::Config) -> SerialPort {
        dma_static_cell!(RING: [u8; SERIAL_RX_CAPACITY] => ".dma_d2");
        dma_static_cell!(TX: [u8; SERIAL_TX_CAPACITY] => ".dma_d2");
        let uart = Uart::new(
            self.uart,
            self.rx,
            self.tx,
            self.tx_dma,
            self.rx_dma,
            Irqs,
            pulled_up(config),
        );
        ring(uart, RING.take(), TX.take())
    }
}

/// A serial port's two ends, from `open`.
pub type SerialPort = (StagedUartTx, RingBufferedUartRx<'static>);

/// Serial TX stages arbitrary caller memory into an owned non-cacheable DMA buffer.
pub struct StagedUartTx {
    uart: UartTx<'static, Async>,
    buf: &'static mut [u8; SERIAL_TX_CAPACITY],
}

impl StagedUartTx {
    /// Sends all bytes, staging at most 256 bytes per DMA transfer.
    pub async fn write(&mut self, buffer: &[u8]) -> Result<(), usart::Error> {
        for chunk in buffer.chunks(self.buf.len()) {
            self.buf[..chunk.len()].copy_from_slice(chunk);
            self.uart.write(&self.buf[..chunk.len()]).await?;
        }
        Ok(())
    }
}

/// RX pulled up, since with nothing attached a floating line reads as noise.
fn pulled_up(mut config: usart::Config) -> usart::Config {
    config.rx_pull = Pull::Up;
    config
}

/// Splits `uart`, its RX into `ring`.
fn ring(
    uart: Result<Uart<'static, Async>, usart::ConfigError>,
    ring: &'static mut [u8],
    tx_buf: &'static mut [u8; SERIAL_TX_CAPACITY],
) -> SerialPort {
    let (tx, rx) = uart.unwrap().split();
    (
        StagedUartTx {
            uart: tx,
            buf: tx_buf,
        },
        rx.into_ring_buffered(ring),
    )
}

macro_rules! serial_port {
    ($(#[$doc:meta])* $name:ident, $uart:ty, $rx:ty, $tx:ty, $tx_dma:ty, $rx_dma:ty) => {
        $(#[$doc])*
        pub struct $name {
            uart: Peri<'static, $uart>,
            rx: Peri<'static, $rx>,
            tx: Peri<'static, $tx>,
            tx_dma: Peri<'static, $tx_dma>,
            rx_dma: Peri<'static, $rx_dma>,
        }

        impl $name {
            /// As `Usart1::open`: a 256-byte RX ring, and RX pulled up.
            pub fn open(self, config: usart::Config) -> SerialPort {
                dma_static_cell!(RING: [u8; SERIAL_RX_CAPACITY] => ".dma_d2");
                dma_static_cell!(TX: [u8; SERIAL_TX_CAPACITY] => ".dma_d2");
                let uart = Uart::new(
                    self.uart,
                    self.rx,
                    self.tx,
                    self.tx_dma,
                    self.rx_dma,
                    Irqs,
                    pulled_up(config),
                );
                ring(uart, RING.take(), TX.take())
            }
        }
    };
}

macro_rules! rs485_port {
    ($(#[$doc:meta])* $name:ident, $uart:ty, $rx:ty, $tx:ty, $de:ty, $tx_dma:ty, $rx_dma:ty) => {
        $(#[$doc])*
        pub struct $name {
            uart: Peri<'static, $uart>,
            rx: Peri<'static, $rx>,
            tx: Peri<'static, $tx>,
            de: Peri<'static, $de>,
            tx_dma: Peri<'static, $tx_dma>,
            rx_dma: Peri<'static, $rx_dma>,
        }

        impl $name {
            /// As `Usart1::open`, with the transceiver's driver enable driven by the UART while it
            /// sends. Its polarity and guard times are `config`'s; none has been checked with a
            /// scope on this board.
            pub fn open(self, config: usart::Config) -> SerialPort {
                dma_static_cell!(RING: [u8; SERIAL_RX_CAPACITY] => ".dma_d2");
                dma_static_cell!(TX: [u8; SERIAL_TX_CAPACITY] => ".dma_d2");
                let uart = Uart::new_with_de(
                    self.uart,
                    self.rx,
                    self.tx,
                    self.de,
                    self.tx_dma,
                    self.rx_dma,
                    Irqs,
                    pulled_up(config),
                );
                ring(uart, RING.take(), TX.take())
            }
        }
    };
}

serial_port!(
    /// UART7, serial P13: RX on PE7, TX on PE8.
    Uart7,
    UART7,
    PE7,
    PE8,
    DMA1_CH2,
    DMA1_CH3
);
serial_port!(
    /// USART10, serial P15: RX on PE2, TX on PE3.
    Usart10,
    USART10,
    PE2,
    PE3,
    DMA1_CH6,
    DMA1_CH7
);
serial_port!(
    /// UART8, on the expansion header: RX on PE0, TX on PE1.
    Uart8,
    UART8,
    PE0,
    PE1,
    DMA2_CH0,
    DMA2_CH1
);
serial_port!(
    /// UART9, on the expansion header: RX on PD14, TX on PD15.
    Uart9,
    UART9,
    PD14,
    PD15,
    DMA2_CH2,
    DMA2_CH3
);
rs485_port!(
    /// USART2, RS485 port 2: RX on PD6, TX on PD5, driver enable on PD4.
    Usart2,
    USART2,
    PD6,
    PD5,
    PD4,
    DMA2_CH4,
    DMA2_CH5
);
rs485_port!(
    /// USART3, RS485 port 1: RX on PD9, TX on PD8, driver enable on PB14.
    Usart3,
    USART3,
    PD9,
    PD8,
    PB14,
    DMA2_CH6,
    DMA2_CH7
);

/// TIM5 on the servo header's PWM1 (PA0, channel 1) and PWM2 (PA2, channel 3). The header is
/// also TIM2's, but TIM2 is embassy's clock.
pub struct Tim5 {
    tim: Peri<'static, TIM5>,
    pwm1: Peri<'static, PA0>,
    pwm2: Peri<'static, PA2>,
}

impl Tim5 {
    /// Both channels at `frequency`, off; set each with `ch1()` and `ch3()`.
    pub fn open(self, frequency: Hertz) -> SimplePwm<'static, TIM5> {
        let mut pwm = SimplePwm::new(
            self.tim,
            Some(PwmPin::new(self.pwm1, OutputType::PushPull)),
            None,
            Some(PwmPin::new(self.pwm2, OutputType::PushPull)),
            None,
            frequency,
            Default::default(),
        );
        pwm.ch1().enable();
        pwm.ch3().enable();
        pwm
    }
}

/// TIM1 on the servo header's PWM3 (PE9, channel 1) and PWM4 (PE13, channel 3).
pub struct Tim1 {
    tim: Peri<'static, TIM1>,
    pwm3: Peri<'static, PE9>,
    pwm4: Peri<'static, PE13>,
}

impl Tim1 {
    /// Both channels at `frequency`, off; set each with `ch1()` and `ch3()`.
    pub fn open(self, frequency: Hertz) -> SimplePwm<'static, TIM1> {
        let mut pwm = SimplePwm::new(
            self.tim,
            Some(PwmPin::new(self.pwm3, OutputType::PushPull)),
            None,
            Some(PwmPin::new(self.pwm4, OutputType::PushPull)),
            None,
            frequency,
            Default::default(),
        );
        pwm.ch1().enable();
        pwm.ch3().enable();
        pwm
    }
}

/// SPI1, the LCD connector: SCK on PB3, MOSI on PD7, and no MISO; chip select PE15, data/command
/// PD10, backlight PB10 and reset PB11, each a GPIO. PB3 is also the SWO trace pin, lost once
/// opened. The connector's key is on `adc1`.
pub struct Spi1 {
    spi: Peri<'static, SPI1>,
    sck: Peri<'static, PB3>,
    mosi: Peri<'static, PD7>,
    cs: Peri<'static, PE15>,
    dc: Peri<'static, PD10>,
    backlight: Peri<'static, PB10>,
    reset: Peri<'static, PB11>,
}

/// The LCD connector, opened.
pub struct Lcd {
    pub spi: Spi<'static, Blocking, spi::mode::Master>,
    /// Idle high.
    pub cs: Output<'static>,
    pub dc: Output<'static>,
    /// Starts off.
    pub backlight: Output<'static>,
    /// Active low; starts released.
    pub reset: Output<'static>,
}

impl Spi1 {
    /// Transmit only. Blocking: every DMA stream is a serial port's or the LED's.
    pub fn open(self, config: spi::Config) -> Lcd {
        Lcd {
            spi: Spi::new_blocking_txonly(self.spi, self.sck, self.mosi, config),
            cs: Output::new(self.cs, Level::High, Speed::VeryHigh),
            dc: Output::new(self.dc, Level::Low, Speed::VeryHigh),
            backlight: Output::new(self.backlight, Level::Low, Speed::Low),
            reset: Output::new(self.reset, Level::High, Speed::Low),
        }
    }
}

/// SPI3, on the expansion header: SCK on PC10, MISO on PC11, MOSI on PC12. PC12 is also UART5's
/// TX, which `uart5` leaves unclaimed. The routing has not been checked on hardware.
pub struct Spi3 {
    spi: Peri<'static, SPI3>,
    sck: Peri<'static, PC10>,
    miso: Peri<'static, PC11>,
    mosi: Peri<'static, PC12>,
}

impl Spi3 {
    /// Blocking, as `Spi1::open`; chip selects are the firmware's, on free GPIO.
    pub fn open(self, config: spi::Config) -> Spi<'static, Blocking, spi::mode::Master> {
        Spi::new_blocking(self.spi, self.sck, self.mosi, self.miso, config)
    }
}

/// I2C1, shared by the camera connector and the expansion header: SCL on PB8, SDA on PB9. The
/// routing has not been checked on hardware.
pub struct I2c1 {
    i2c: Peri<'static, I2C1>,
    scl: Peri<'static, PB8>,
    sda: Peri<'static, PB9>,
}

impl I2c1 {
    /// Blocking, as `Spi1::open`.
    pub fn open(self, config: i2c::Config) -> I2c<'static, Blocking, i2c::Master> {
        I2c::new_blocking(self.i2c, self.scl, self.sda, config)
    }
}

/// ADC1 on the battery's divider (PC4) and the LCD connector's key (PA5).
pub struct Adc1 {
    adc: Peri<'static, ADC1>,
    battery: Peri<'static, PC4>,
    lcd_key: Peri<'static, PA5>,
}

impl Adc1 {
    pub fn open(self) -> Analog {
        Analog {
            adc: Adc::new(self.adc),
            battery: self.battery,
            lcd_key: self.lcd_key,
        }
    }
}

/// ADC1's two inputs, read raw, blocking.
pub struct Analog {
    adc: Adc<'static, ADC1>,
    battery: Peri<'static, PC4>,
    lcd_key: Peri<'static, PA5>,
}

impl Analog {
    // FIXME: divider ratio is unmeasured, so this is raw ADC counts, not volts. A bench supply read
    // 7270–7520 counts.
    pub fn battery_raw(&mut self) -> u16 {
        self.adc
            .blocking_read(&mut self.battery, SampleTime::CYCLES810_5)
    }

    /// The LCD connector's key, raw: its level is analog.
    pub fn lcd_key_raw(&mut self) -> u16 {
        self.adc
            .blocking_read(&mut self.lcd_key, SampleTime::CYCLES810_5)
    }
}

/// The board's two switched 24 V outputs, 1 on PC14 and 2 on PC13, each active high, driven off
/// from `init`. The 5 V output is not here: `init` turns it on for good.
pub struct Power(Rails);

/// Dropping one disconnects its pin, leaving it floating.
pub struct Rails {
    pub power_1: Output<'static>,
    pub power_2: Output<'static>,
}

impl Power {
    /// Both still off.
    pub fn open(self) -> Rails {
        self.0
    }
}

/// The on-board button SW1 on PA15.
pub struct Key {
    pin: Peri<'static, PA15>,
}

impl Key {
    /// Pulled up: low while pressed.
    pub fn open(self) -> Input<'static> {
        Input::new(self.pin, Pull::Up)
    }
}

/// The expansion header's user IO on PE14.
pub struct UserIo {
    pin: Peri<'static, PE14>,
}

impl UserIo {
    /// Unconfigured: set it as an input or an output.
    pub fn open(self) -> Flex<'static> {
        Flex::new(self.pin)
    }
}

/// The IMU's heater, through a FET on PB1.
pub struct Heater {
    pin: Peri<'static, PB1>,
}

impl Heater {
    /// A GPIO, off. PB1 is TIM3's channel 4, but TIM3 runs the LED at 800 kHz, so PWM would
    /// share that; a heater switched at a few hertz needs no timer.
    pub fn open(self) -> Output<'static> {
        Output::new(self.pin, Level::Low, Speed::Low)
    }
}

/// The camera connector, as parts: DCMI's eight data lines and syncs, MCO1's clock out on PA8,
/// and the reset (PB12) and power-down (PC5) GPIOs. Its SCCB is `i2c1`. No stream is left for
/// DCMI's DMA, so a firmware that opens it gives up a serial port's.
pub struct Camera {
    pub dcmi: Peri<'static, DCMI>,
    pub d0: Peri<'static, PC6>,
    pub d1: Peri<'static, PC7>,
    pub d2: Peri<'static, PC8>,
    pub d3: Peri<'static, PC9>,
    pub d4: Peri<'static, PE4>,
    pub d5: Peri<'static, PD3>,
    pub d6: Peri<'static, PE5>,
    pub d7: Peri<'static, PE6>,
    pub hsync: Peri<'static, PA4>,
    pub vsync: Peri<'static, PB7>,
    pub pixclk: Peri<'static, PA6>,
    pub clock_out: Peri<'static, PA8>,
    pub reset: Peri<'static, PB12>,
    pub power_down: Peri<'static, PC5>,
}

/// The independent watchdog, IWDG1.
pub struct Watchdog {
    iwdg: Peri<'static, IWDG1>,
}

impl Watchdog {
    /// Not yet running: `unleash` starts it, after which only a reset stops it, and `pet` must
    /// come within `timeout_us`. It pauses while a debug probe halts the core, so stepping through
    /// code does not reset the board.
    pub fn open(self, timeout_us: u32) -> IndependentWatchdog<'static, IWDG1> {
        // RM0468, DBGMCU_CR and DBGMCU_APB4FZ1: the freeze needs the domain debug clocks.
        // Keep this independent of Embassy's debug-during-sleep configuration.
        pac::DBGMCU.cr().modify(|w| {
            w.set_d1dbgcken(true);
            w.set_d3dbgcken(true);
        });
        pac::DBGMCU.apb4fzr1().modify(|w| w.set_iwdg1(true));
        assert!(
            pac::DBGMCU.apb4fzr1().read().iwdg1(),
            "IWDG1 debug freeze did not latch"
        );
        IndependentWatchdog::new(self.iwdg, timeout_us)
    }
}

/// The USB-C port: USB_OTG_HS on its internal full-speed PHY, PA12 D+ and PA11 D-.
pub struct UsbPort {
    usb: Peri<'static, USB_OTG_HS>,
    dp: Peri<'static, PA12>,
    dm: Peri<'static, PA11>,
}

impl UsbPort {
    /// VBUS is not sensed, so the device is always attached.
    pub fn open(self) -> Usb {
        static EP_OUT: StaticCell<[u8; 256]> = StaticCell::new();
        let mut config = usb::Config::default();
        config.vbus_detection = false;
        Driver::new_fs(
            self.usb,
            Irqs,
            self.dp,
            self.dm,
            EP_OUT.init([0; 256]),
            config,
        )
    }
}

/// The WS2812B on PA7, TIM3 channel 2, fed by DMA1 stream 4.
///
/// TIM3 channel 4 also drives the IMU's heater on PB1, which nothing here drives; heating the IMU
/// shares this timer, at this bit rate.
pub struct LedPin {
    tim: Peri<'static, TIM3>,
    din: Peri<'static, PA7>,
    dma: Peri<'static, DMA1_CH4>,
}

impl LedPin {
    /// TIM3 at `ws2812::BIT_HZ`; the pixel is left as it was until the first `write`.
    pub fn open(self) -> Led {
        dma_static_cell!(BUF: [u16; ws2812::FRAME_LEN] => ".dma_d1");
        let pwm = SimplePwm::new(
            self.tim,
            None,
            Some(PwmPin::new(self.din, OutputType::PushPull)),
            None,
            None,
            ws2812::BIT_HZ,
            Default::default(),
        );
        Led::new(pwm, self.dma, BUF.take())
    }
}

/// The passive buzzer, an MLT-5020, through the low-side switch Q2 on PB15, TIM12 channel 2.
pub struct BuzzerPin {
    tim: Peri<'static, TIM12>,
    pin: Peri<'static, PB15>,
}

impl BuzzerPin {
    /// Silent, at `Buzzer::TONE_HZ`.
    pub fn open(self) -> Buzzer {
        let mut pwm = SimplePwm::new(
            self.tim,
            None,
            Some(PwmPin::new(self.pin, OutputType::PushPull)),
            None,
            None,
            Buzzer::TONE_HZ,
            Default::default(),
        );
        pwm.ch2().set_duty_cycle_fully_off();
        pwm.ch2().enable();
        Buzzer(pwm)
    }
}

pub struct Buzzer(SimplePwm<'static, TIM12>);

impl Buzzer {
    /// Audible on the bench; sound level was not measured.
    pub const TONE_HZ: Hertz = Hertz(2_700);

    /// Sounds `frequency` at 50% duty, the loudest: more duty is closer to DC, not louder.
    pub fn play(&mut self, frequency: Hertz) {
        self.0.set_frequency(frequency);
        self.0.ch2().set_duty_cycle_fraction(1, 2);
    }

    /// Q2 off.
    pub fn stop(&mut self) {
        self.0.ch2().set_duty_cycle_fully_off();
    }
}

/// The W25Q64 on OCTOSPI1, through OCTOSPIM port 1: PB2 CLK, PE11 NCS, PD11 IO0, PB0 IO1, PA3 IO2,
/// PA1 IO3.
pub struct Flash {
    ospi: Peri<'static, OCTOSPI1>,
    clk: Peri<'static, PB2>,
    ncs: Peri<'static, PE11>,
    io0: Peri<'static, PD11>,
    io1: Peri<'static, PB0>,
    io2: Peri<'static, PA3>,
    io3: Peri<'static, PA1>,
}

impl Flash {
    /// Quad mode at 65 MHz: OCTOSPI1's 260 MHz (HCLK) divided by 4, under the chip's 133 MHz with
    /// margin for the traces. Checks the chip's JEDEC ID.
    pub fn open(self) -> Result<W25q64, w25q64::Error> {
        let config = ospi::Config {
            device_size: ospi::MemorySize::_8MiB,
            chip_select_high_time: ospi::ChipSelectHighTime::_2Cycle,
            // The register divides by this plus 1.
            clock_prescaler: 3,
            fifo_threshold: ospi::FIFOThresholdLevel::_4Bytes,
            ..Default::default()
        };
        let ospi = Ospi::new_blocking_quadspi(
            self.ospi, self.clk, self.io0, self.io1, self.io2, self.io3, self.ncs, config,
        );
        W25q64::new(ospi)
    }
}

#[cfg(test)]
mod panic_location_tests {
    use super::PanicLocation;

    #[test]
    fn a_short_source_path_is_zero_padded_and_keeps_its_line() {
        let location = PanicLocation::new("src/main.rs", 1234);
        assert_eq!(location.line, 1234);
        assert_eq!(&location.file[..11], b"src/main.rs");
        assert!(location.file[11..].iter().all(|byte| *byte == 0));
    }

    #[test]
    fn a_long_source_path_keeps_the_final_48_bytes() {
        let source = "robots/infantry-2/chassis-board/src/long_module_name.rs";
        let location = PanicLocation::new(source, 42);
        assert_eq!(location.line, 42);
        assert_eq!(&location.file, &source.as_bytes()[source.len() - 48..]);
    }
}
