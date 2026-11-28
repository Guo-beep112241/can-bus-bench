//! The BMI088 IMU: an accelerometer and a gyroscope in one package, each its own SPI device with
//! its own chip select, on one bus. `Bmi088::new` checks both chips, resets and configures them,
//! and reads the configuration back; `read` returns one sample in SI units, on the chip's axes as
//! marked on the package, with the chip's temperature.
//!
//! Generic over embedded-hal's `SpiBus` and `OutputPin`, so every board with the chip uses this one
//! driver: the board crate names the types and opens the bus in mode 3 at up to 10 MHz.

use core::mem::DropGuard;
use embedded_hal::delay::DelayNs;
use embedded_hal::digital::OutputPin;
use embedded_hal::spi::SpiBus;
use validate::check;

/// Set on a register address to read it.
const READ: u8 = 0x80;

const ACC_CHIP_ID: u8 = 0x00;
const ACC_X_LSB: u8 = 0x12;
const TEMP_MSB: u8 = 0x22;
const ACC_CONF: u8 = 0x40;
const ACC_RANGE: u8 = 0x41;
const ACC_PWR_CONF: u8 = 0x7C;
const ACC_PWR_CTRL: u8 = 0x7D;
const ACC_SOFTRESET: u8 = 0x7E;
const GYRO_CHIP_ID: u8 = 0x00;
const RATE_X_LSB: u8 = 0x02;
const GYRO_RANGE: u8 = 0x0F;
const GYRO_BANDWIDTH: u8 = 0x10;
const GYRO_SOFTRESET: u8 = 0x14;
/// Written to either chip's soft-reset register, resets it.
const SOFTRESET: u8 = 0xB6;

/// The accelerometer's configuration, in the order written, each with the wait after it, ms:
/// active, then on, after which its data is valid in 50 ms (datasheet 3); then 1600 Hz with the
/// normal filter, at ±6 g.
const ACCEL_CONFIG: [(u8, u8, u32); 4] = [
    (ACC_PWR_CONF, 0x00, 5),
    (ACC_PWR_CTRL, 0x04, 50),
    (ACC_CONF, 0xAC, 5),
    (ACC_RANGE, 0x01, 5),
];
/// The gyroscope's: ±2000 °/s; 2000 Hz with a 230 Hz filter.
const GYRO_CONFIG: [(u8, u8); 2] = [(GYRO_RANGE, 0x00), (GYRO_BANDWIDTH, 0x01)];
/// GYRO_BANDWIDTH's bit 7 reads as 1 whatever was written.
const GYRO_BANDWIDTH_READS_SET: u8 = 0x80;

/// The chip's rated operating range, °C: a reading outside it is not a temperature.
const TEMPERATURE_C: core::ops::RangeInclusive<f32> = -40.0..=85.0;
const INT1_IO_CTRL: u8 = 0x53;
const INT1_INT2_MAP_DATA: u8 = 0x58;
const GYRO_INT_CTRL: u8 = 0x15;
const INT3_INT4_IO_CONF: u8 = 0x16;
const INT3_INT4_IO_MAP: u8 = 0x18;

/// ±6 g full scale (ACC_RANGE 0x01), set by `new`.
const ACCEL_M_S2_PER_LSB: f32 = 6.0 * 9.80665 / 32768.0;
/// ±2000 °/s full scale (GYRO_RANGE 0x00), set by `new`.
const GYRO_RAD_S_PER_LSB: f32 = 2000.0_f32.to_radians() / 32768.0;

/// Which chip did not answer with its ID, could not be written, or did not read back what was.
#[derive(Debug, PartialEq)]
pub enum Error {
    Accelerometer,
    Gyroscope,
}

pub struct Sample {
    pub accel_m_s2: [f32; 3],
    pub gyro_rad_s: [f32; 3],
    /// The chip's own sensor, in 0.125 °C steps, updated every 1.28 s.
    pub temperature_c: f32,
}

/// The chip selects are GPIOs that cannot fail, as a microcontroller's are.
pub struct Bmi088<S, P> {
    spi: S,
    accel_cs: P,
    gyro_cs: P,
}

impl<S: SpiBus, P: OutputPin<Error = !>> Bmi088<S, P> {
    /// SPI mode 3, up to 10 MHz, chip selects idle high. Initialization blocks for about 99 ms and
    /// soft-resets both chips before configuring and reading back each register.
    ///
    /// A board reset alone does not reset the sensor: on the bench, a leftover ±24 g range made
    /// readings one quarter of the true acceleration.
    ///
    /// Accelerometer: 1600 Hz, normal filter about 235 Hz, ±6 g. Gyroscope: 2000 Hz, 230 Hz filter,
    /// ±2000 °/s.
    pub fn new(spi: S, accel_cs: P, gyro_cs: P, delay: &mut impl DelayNs) -> Result<Self, Error> {
        let mut imu = Self {
            spi,
            accel_cs,
            gyro_cs,
        };
        imu.accel_to_spi(delay);
        let mut id = [READ | ACC_CHIP_ID, 0, 0];
        imu.accel(&mut id).map_err(|_| Error::Accelerometer)?;
        if !check!(
            id[2] == 0x1E,
            "BMI088 accelerometer chip ID {=u8:#x}, expected 0x1e",
            id[2]
        ) {
            return Err(Error::Accelerometer);
        }
        let mut id = [READ | GYRO_CHIP_ID, 0];
        imu.gyro(&mut id).map_err(|_| Error::Gyroscope)?;
        if !check!(
            id[1] == 0x0F,
            "BMI088 gyroscope chip ID {=u8:#x}, expected 0x0f",
            id[1]
        ) {
            return Err(Error::Gyroscope);
        }
        imu.accel(&mut [ACC_SOFTRESET, SOFTRESET])
            .map_err(|_| Error::Accelerometer)?;
        // A soft reset is "largely equivalent to a power cycle" (datasheet 4.8), so the
        // accelerometer is switched to SPI again, as after power-on; it restarts suspended.
        imu.accel_to_spi(delay);
        imu.gyro(&mut [GYRO_SOFTRESET, SOFTRESET])
            .map_err(|_| Error::Gyroscope)?;
        // The gyroscope's start-up time after a reset.
        delay.delay_ms(30);
        for (reg, value, wait_ms) in ACCEL_CONFIG {
            imu.accel(&mut [reg, value])
                .map_err(|_| Error::Accelerometer)?;
            delay.delay_ms(wait_ms);
        }
        for (reg, value) in GYRO_CONFIG {
            imu.gyro(&mut [reg, value]).map_err(|_| Error::Gyroscope)?;
        }
        for (reg, value, _) in ACCEL_CONFIG {
            let mut read = [READ | reg, 0, 0];
            imu.accel(&mut read).map_err(|_| Error::Accelerometer)?;
            if !check!(
                read[2] == value,
                "BMI088 accelerometer register {=u8:#x}: read {=u8:#x}, expected {=u8:#x}",
                reg,
                read[2],
                value
            ) {
                return Err(Error::Accelerometer);
            }
        }
        for (reg, value) in GYRO_CONFIG {
            let mut read = [READ | reg, 0];
            let set = if reg == GYRO_BANDWIDTH {
                GYRO_BANDWIDTH_READS_SET
            } else {
                0
            };
            imu.gyro(&mut read).map_err(|_| Error::Gyroscope)?;
            if !check!(
                read[1] == value | set,
                "BMI088 gyroscope register {=u8:#x}: read {=u8:#x}, expected {=u8:#x}",
                reg,
                read[1],
                value | set
            ) {
                return Err(Error::Gyroscope);
            }
        }
        Ok(imu)
    }

    /// The accelerometer starts in I2C mode until a rising edge on its chip select: this read's,
    /// which is thrown away. Wait before that edge: ACC_SOFTRESET takes 1 ms to complete
    /// (Bosch SensorAPI `bmi08a_soft_reset`).
    fn accel_to_spi(&mut self, delay: &mut impl DelayNs) {
        delay.delay_ms(1);
        let _ = self.accel(&mut [READ | ACC_CHIP_ID, 0, 0]);
        delay.delay_ms(1);
    }

    /// Active-low data-ready interrupts: accelerometer INT1 at 1600 Hz, gyro INT3 at 2000 Hz.
    pub fn enable_data_ready(&mut self) -> Result<(), Error> {
        // INT1 an output, push-pull, active low; data ready on INT1.
        for (reg, value) in [(INT1_IO_CTRL, 0x08), (INT1_INT2_MAP_DATA, 0x04)] {
            self.accel(&mut [reg, value])
                .map_err(|_| Error::Accelerometer)?;
        }
        // New-data interrupt on; INT3 push-pull, active low; data ready on INT3.
        for (reg, value) in [
            (GYRO_INT_CTRL, 0x80),
            (INT3_INT4_IO_CONF, 0x0C),
            (INT3_INT4_IO_MAP, 0x01),
        ] {
            self.gyro(&mut [reg, value]).map_err(|_| Error::Gyroscope)?;
        }
        Ok(())
    }

    /// Both chips' latest data and the temperature. Each chip's six bytes are read in one burst,
    /// which the chip keeps from mixing two samples; the two chips sample on their own clocks. A
    /// temperature outside the chip's operating range fails a `check!`.
    pub fn read(&mut self) -> Result<Sample, S::Error> {
        // The accelerometer returns a dummy byte before the data; the gyroscope does not.
        let mut accel = [READ | ACC_X_LSB, 0, 0, 0, 0, 0, 0, 0];
        self.accel(&mut accel)?;
        let mut gyro = [READ | RATE_X_LSB, 0, 0, 0, 0, 0, 0];
        self.gyro(&mut gyro)?;
        let mut temperature = [READ | TEMP_MSB, 0, 0, 0];
        self.accel(&mut temperature)?;
        let temperature_c = temperature_c(temperature[2], temperature[3]);
        check!(
            TEMPERATURE_C.contains(&temperature_c),
            "BMI088: temperature {=f32} deg C is outside its operating range",
            temperature_c
        );
        Ok(Sample {
            accel_m_s2: axes(&accel[2..]).map(|raw| raw * ACCEL_M_S2_PER_LSB),
            gyro_rad_s: axes(&gyro[1..]).map(|raw| raw * GYRO_RAD_S_PER_LSB),
            temperature_c,
        })
    }

    fn accel(&mut self, buf: &mut [u8]) -> Result<(), S::Error> {
        transfer(&mut self.spi, &mut self.accel_cs, buf)
    }

    fn gyro(&mut self, buf: &mut [u8]) -> Result<(), S::Error> {
        transfer(&mut self.spi, &mut self.gyro_cs, buf)
    }
}

/// One transaction with `cs` held low: `buf` goes out and is replaced by what comes back. The bus
/// is flushed before `cs` goes high, since a `SpiBus` may return before its last byte is out.
fn transfer<S: SpiBus>(
    spi: &mut S,
    cs: &mut impl OutputPin<Error = !>,
    buf: &mut [u8],
) -> Result<(), S::Error> {
    let Ok(()) = cs.set_low();
    let _cs = DropGuard::new(cs, |cs| {
        let Ok(()) = cs.set_high();
    });
    spi.transfer_in_place(buf)?;
    spi.flush()
}

/// TEMP_MSB and TEMP_LSB: an 11-bit two's-complement count, the MSB's 8 bits over the LSB's top 3,
/// of 0.125 °C from 23 °C.
fn temperature_c(msb: u8, lsb: u8) -> f32 {
    let count = i16::from_be_bytes([msb, lsb]) >> 5;
    f32::from(count) * 0.125 + 23.0
}

/// Three little-endian i16s, X, Y and Z.
fn axes(bytes: &[u8]) -> [f32; 3] {
    core::array::from_fn(|i| f32::from(i16::from_le_bytes([bytes[2 * i], bytes[2 * i + 1]])))
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::cell::RefCell;
    use std::collections::HashMap;
    use std::rc::Rc;
    use std::vec::Vec;

    #[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
    enum Chip {
        Accel,
        Gyro,
    }

    /// Both chips on one bus: which is selected, their registers, and every register write, in
    /// order.
    #[derive(Default)]
    struct Chips {
        selected: Option<Chip>,
        panic_on_transfer: bool,
        fail_transfer: bool,
        fail_flush: bool,
        accel_id: u8,
        gyro_id: u8,
        accel_raw: [i16; 3],
        gyro_raw: [i16; 3],
        temperature: [u8; 2],
        /// Each register reads back as last written, or 0.
        registers: HashMap<(Chip, u8), u8>,
        /// A register whose writes are lost.
        stuck: Option<(Chip, u8)>,
        writes: Vec<(Chip, u8, u8)>,
        /// Whether the accelerometer ignores the bus, as in I2C mode, until its chip select next
        /// rises. It starts so, after power-on.
        accel_in_i2c: bool,
        /// A soft reset written, which returns the accelerometer to I2C mode once its
        /// transaction ends.
        accel_resetting: bool,
        accel_reset_remaining_ns: u32,
    }

    struct Bus(Rc<RefCell<Chips>>);

    impl embedded_hal::spi::ErrorType for Bus {
        type Error = embedded_hal::spi::ErrorKind;
    }

    impl SpiBus for Bus {
        fn read(&mut self, _: &mut [u8]) -> Result<(), Self::Error> {
            unimplemented!()
        }
        fn write(&mut self, _: &[u8]) -> Result<(), Self::Error> {
            unimplemented!()
        }
        fn transfer(&mut self, _: &mut [u8], _: &[u8]) -> Result<(), Self::Error> {
            unimplemented!()
        }
        fn transfer_in_place(&mut self, buf: &mut [u8]) -> Result<(), Self::Error> {
            let mut chips = self.0.borrow_mut();
            assert!(!chips.panic_on_transfer, "injected SPI panic");
            if chips.fail_transfer {
                return Err(embedded_hal::spi::ErrorKind::Other);
            }
            let chip = chips.selected.expect("a transfer with no chip selected");
            if chip == Chip::Accel && (chips.accel_in_i2c || chips.accel_reset_remaining_ns != 0) {
                return Ok(());
            }
            let le = |raw: [i16; 3]| raw.map(i16::to_le_bytes).concat();
            // The accelerometer returns a dummy byte before the data.
            let data = match chip {
                Chip::Accel => 2,
                Chip::Gyro => 1,
            };
            match (chip, buf[0]) {
                (Chip::Accel, 0x80) => buf[2] = chips.accel_id,
                (Chip::Gyro, 0x80) => buf[1] = chips.gyro_id,
                (Chip::Accel, 0x92) => buf[2..].copy_from_slice(&le(chips.accel_raw)),
                (Chip::Gyro, 0x82) => buf[1..].copy_from_slice(&le(chips.gyro_raw)),
                (Chip::Accel, 0xA2) => buf[2..].copy_from_slice(&chips.temperature),
                (chip, read) if read & READ != 0 => {
                    let reg = read & !READ;
                    let value = chips.registers.get(&(chip, reg)).copied().unwrap_or(0);
                    buf[data] = if (chip, reg) == (Chip::Gyro, GYRO_BANDWIDTH) {
                        value | GYRO_BANDWIDTH_READS_SET
                    } else {
                        value
                    };
                }
                (chip, reg) => {
                    chips.writes.push((chip, reg, buf[1]));
                    if (chip, reg) == (Chip::Accel, ACC_SOFTRESET) {
                        chips.accel_resetting = true;
                        chips.accel_reset_remaining_ns = 1_000_000;
                    }
                    if chips.stuck != Some((chip, reg)) {
                        chips.registers.insert((chip, reg), buf[1]);
                    }
                }
            }
            Ok(())
        }
        fn flush(&mut self) -> Result<(), Self::Error> {
            let chips = self.0.borrow();
            assert!(
                chips.selected.is_some(),
                "chip select must stay low until flush"
            );
            if chips.fail_flush {
                return Err(embedded_hal::spi::ErrorKind::Other);
            }
            Ok(())
        }
    }

    /// A chip select: low selects its chip.
    struct Cs(Rc<RefCell<Chips>>, Chip);

    impl embedded_hal::digital::ErrorType for Cs {
        type Error = !;
    }

    impl OutputPin for Cs {
        fn set_low(&mut self) -> Result<(), !> {
            self.0.borrow_mut().selected = Some(self.1);
            Ok(())
        }
        fn set_high(&mut self) -> Result<(), !> {
            let mut chips = self.0.borrow_mut();
            chips.selected = None;
            if self.1 == Chip::Accel {
                if chips.accel_reset_remaining_ns == 0 {
                    chips.accel_in_i2c = false;
                }
                if chips.accel_resetting {
                    chips.accel_in_i2c = true;
                    chips.accel_resetting = false;
                }
            }
            Ok(())
        }
    }

    struct Delay(Rc<RefCell<Chips>>);

    impl DelayNs for Delay {
        fn delay_ns(&mut self, ns: u32) {
            let mut chips = self.0.borrow_mut();
            if chips.accel_reset_remaining_ns != 0 {
                chips.accel_reset_remaining_ns = chips.accel_reset_remaining_ns.saturating_sub(ns);
                if chips.accel_reset_remaining_ns == 0 {
                    chips.accel_in_i2c = true;
                    chips.registers.insert((Chip::Accel, ACC_PWR_CONF), 0x03);
                }
            }
        }
    }

    /// What `open` gives: the driver or its error, and the chips it talks to.
    type Opened = (Result<Bmi088<Bus, Cs>, Error>, Rc<RefCell<Chips>>);

    fn open(chips: Chips) -> Opened {
        let chips = Rc::new(RefCell::new(chips));
        let imu = Bmi088::new(
            Bus(chips.clone()),
            Cs(chips.clone(), Chip::Accel),
            Cs(chips.clone(), Chip::Gyro),
            &mut Delay(chips.clone()),
        );
        (imu, chips)
    }

    fn genuine() -> Chips {
        Chips {
            accel_id: 0x1E,
            gyro_id: 0x0F,
            accel_in_i2c: true,
            ..Chips::default()
        }
    }

    #[test]
    fn a_wrong_chip_id_identifies_the_chip_and_records_a_failed_check() {
        let before = validate::failures_on_this_thread();
        let (imu, _) = open(Chips {
            accel_id: 0,
            ..genuine()
        });
        assert_eq!(imu.err(), Some(Error::Accelerometer));
        assert_eq!(validate::failures_on_this_thread(), before + 1);
        let (imu, _) = open(Chips {
            gyro_id: 0,
            ..genuine()
        });
        assert_eq!(imu.err(), Some(Error::Gyroscope));
        assert_eq!(validate::failures_on_this_thread(), before + 2);
    }

    #[test]
    fn initialization_waits_for_accelerometer_reset_before_selecting_spi() {
        let (imu, chips) = open(genuine());
        assert!(imu.is_ok(), "initialization failed: {:?}", imu.err());
        assert_eq!(chips.borrow().registers[&(Chip::Accel, ACC_PWR_CONF)], 0);
    }

    #[test]
    fn new_resets_both_chips_then_powers_the_accelerometer_on_and_sets_rates_and_ranges() {
        let (imu, chips) = open(genuine());
        assert!(imu.is_ok());
        assert_eq!(
            chips.borrow().writes,
            [
                (Chip::Accel, ACC_SOFTRESET, SOFTRESET),
                (Chip::Gyro, GYRO_SOFTRESET, SOFTRESET),
                (Chip::Accel, ACC_PWR_CONF, 0x00),
                (Chip::Accel, ACC_PWR_CTRL, 0x04),
                (Chip::Accel, ACC_CONF, 0xAC),
                (Chip::Accel, ACC_RANGE, 0x01),
                (Chip::Gyro, GYRO_RANGE, 0x00),
                (Chip::Gyro, GYRO_BANDWIDTH, 0x01),
            ]
        );
    }

    #[test]
    fn a_configuration_mismatch_identifies_the_chip_and_records_a_failed_check() {
        let before = validate::failures_on_this_thread();
        let (imu, _) = open(Chips {
            stuck: Some((Chip::Accel, ACC_RANGE)),
            ..genuine()
        });
        assert_eq!(imu.err(), Some(Error::Accelerometer));
        assert_eq!(validate::failures_on_this_thread(), before + 1);
        let (imu, _) = open(Chips {
            stuck: Some((Chip::Gyro, GYRO_BANDWIDTH)),
            ..genuine()
        });
        assert_eq!(imu.err(), Some(Error::Gyroscope));
        assert_eq!(validate::failures_on_this_thread(), before + 2);
    }

    #[test]
    fn chip_select_is_released_after_transfer_and_flush_errors() {
        for fail_transfer in [true, false] {
            let (imu, chips) = open(genuine());
            let mut imu = imu.unwrap();
            chips.borrow_mut().fail_transfer = fail_transfer;
            chips.borrow_mut().fail_flush = !fail_transfer;
            assert!(imu.read().is_err());
            assert_eq!(chips.borrow().selected, None);
        }
    }

    #[test]
    fn chip_select_is_released_when_a_transfer_unwinds() {
        let (imu, chips) = open(genuine());
        let mut imu = imu.unwrap();
        chips.borrow_mut().panic_on_transfer = true;
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| imu.read()));
        assert!(result.is_err());
        assert_eq!(chips.borrow().selected, None);
    }

    #[test]
    fn read_scales_each_chip_s_axes_and_the_temperature_to_si() {
        let (imu, chips) = open(Chips {
            accel_raw: [16384, -16384, 0],
            gyro_raw: [0, 16384, -32768],
            // 16 steps of 0.125 °C over 23 °C.
            temperature: [0x02, 0x00],
            ..genuine()
        });
        let sample = imu.unwrap().read().unwrap();
        // Half of ±6 g, and half of and all of ±2000 °/s.
        assert_eq!(sample.accel_m_s2, [3.0 * 9.80665, -3.0 * 9.80665, 0.0]);
        let [x, y, z] = sample.gyro_rad_s;
        assert_eq!(x, 0.0);
        assert!((y - 1000.0_f32.to_radians()).abs() < 1e-5);
        assert!((z + 2000.0_f32.to_radians()).abs() < 1e-5);
        assert_eq!(sample.temperature_c, 25.0);
        assert_eq!(chips.borrow().selected, None);
    }

    #[test]
    fn the_temperature_is_an_11_bit_signed_count_of_eighth_degrees_from_23_c() {
        assert_eq!(temperature_c(0x00, 0x00), 23.0);
        assert_eq!(temperature_c(0x00, 0x20), 23.125);
        assert_eq!(temperature_c(0xFF, 0xE0), 22.875);
        assert_eq!(temperature_c(0x7F, 0xE0), 1023.0 * 0.125 + 23.0);
        assert_eq!(temperature_c(0x80, 0x00), -1024.0 * 0.125 + 23.0);
        // The LSB's low five bits are not part of it.
        assert_eq!(temperature_c(0x00, 0x1F), 23.0);
    }

    #[test]
    fn a_temperature_outside_the_operating_range_fails_a_check_and_is_still_read() {
        let failed = |temperature| {
            let (imu, _) = open(Chips {
                temperature,
                ..genuine()
            });
            let mut imu = imu.unwrap();
            let before = validate::failures_on_this_thread();
            let sample = imu.read().unwrap();
            (
                validate::failures_on_this_thread() - before,
                sample.temperature_c,
            )
        };
        assert_eq!(failed([0x02, 0x00]), (0, 25.0));
        // -105 °C and 150.875 °C.
        assert_eq!(failed([0x80, 0x00]), (1, -105.0));
        assert_eq!(failed([0x7F, 0xE0]), (1, 150.875));
    }
}
