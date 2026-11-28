//! The onboard W25Q64JV, 8 MB of serial NOR flash on OCTOSPI1 in quad mode. Reads and writes are
//! blocking transfers, microseconds for the few-kilobyte records this is meant for; the chip's own
//! busy time after an erase or a program, milliseconds, is awaited on a timer.
//!
//! Embassy's blocking OCTOSPI calls wait on status flags with no timeout, so a chip that stops
//! answering hangs the caller.

use embassy_stm32::mode::Blocking;
use embassy_stm32::ospi::{AddressSize, DummyCycles, Ospi, OspiError, OspiWidth, TransferConfig};
use embassy_stm32::peripherals::OCTOSPI1;
use embassy_time::{Duration, Instant, Timer};

/// The W25Q64JV's JEDEC ID: Winbond, SPI NOR, 64 Mbit.
pub const JEDEC_ID: u32 = 0x00EF_4017;
pub const CAPACITY_BYTES: u32 = 8 * 1024 * 1024;
/// The smallest erasable unit.
pub const SECTOR_BYTES: u32 = 4096;
/// The most one program writes; a program never crosses a page boundary.
pub const PAGE_BYTES: u32 = 256;

const WRITE_ENABLE: u8 = 0x06;
const READ_STATUS_1: u8 = 0x05;
const SECTOR_ERASE: u8 = 0x20;
const QUAD_PAGE_PROGRAM: u8 = 0x32;
const FAST_READ_QUAD_IO: u8 = 0xEB;
const READ_JEDEC_ID: u8 = 0x9F;
const STATUS_BUSY: u8 = 0x01;
/// Sent after a 0xEB read's address. 0xFF keeps the chip out of continuous-read mode, which would
/// hold it until a power cycle.
const READ_MODE_BYTE: u32 = 0xFF;

/// The datasheet's maxima, 3 ms and 400 ms, with margin.
const PROGRAM_TIMEOUT: Duration = Duration::from_millis(10);
const ERASE_TIMEOUT: Duration = Duration::from_millis(500);
const BUSY_POLL: Duration = Duration::from_millis(1);

#[derive(Debug)]
pub enum Error {
    /// The OCTOSPI refused the transfer.
    Bus(OspiError),
    /// The chip stayed busy past its datasheet maximum.
    Timeout,
    /// The range runs past the chip's end.
    OutOfBounds,
    /// At `open`: the chip answered with another JEDEC ID.
    WrongId(u32),
}

impl From<OspiError> for Error {
    fn from(error: OspiError) -> Self {
        Self::Bus(error)
    }
}

pub struct W25q64 {
    ospi: Ospi<'static, OCTOSPI1, Blocking>,
}

impl W25q64 {
    /// Checks the chip's JEDEC ID.
    pub(crate) fn new(ospi: Ospi<'static, OCTOSPI1, Blocking>) -> Result<Self, Error> {
        let mut flash = Self { ospi };
        let mut id = [0u8; 3];
        flash
            .ospi
            .blocking_read(&mut id, instruction(READ_JEDEC_ID, OspiWidth::SING))?;
        match u32::from_be_bytes([0, id[0], id[1], id[2]]) {
            JEDEC_ID => Ok(flash),
            other => Err(Error::WrongId(other)),
        }
    }

    /// Reads `buf.len()` bytes from `address`.
    pub fn read(&mut self, address: u32, buf: &mut [u8]) -> Result<(), Error> {
        if buf.is_empty() {
            return Ok(());
        }
        check(address, buf.len())?;
        let transfer = TransferConfig {
            adwidth: OspiWidth::QUAD,
            address: Some(address),
            adsize: AddressSize::_24bit,
            abwidth: OspiWidth::QUAD,
            alternate_bytes: Some(READ_MODE_BYTE),
            absize: AddressSize::_8Bit,
            dwidth: OspiWidth::QUAD,
            dummy: DummyCycles::_4,
            ..instruction(FAST_READ_QUAD_IO, OspiWidth::NONE)
        };
        self.ospi.blocking_read(buf, transfer)?;
        Ok(())
    }

    /// Erases the 4 KiB sector holding `address` to all ones.
    pub async fn erase_sector(&mut self, address: u32) -> Result<(), Error> {
        check(address, 1)?;
        self.write_enable()?;
        let transfer = TransferConfig {
            adwidth: OspiWidth::SING,
            address: Some(address - address % SECTOR_BYTES),
            adsize: AddressSize::_24bit,
            ..instruction(SECTOR_ERASE, OspiWidth::NONE)
        };
        self.ospi.blocking_command(&transfer)?;
        self.wait_ready(ERASE_TIMEOUT).await
    }

    /// Writes `data` from `address`, a page at a time. A program only clears bits, so the range
    /// must have been erased.
    pub async fn program(&mut self, address: u32, data: &[u8]) -> Result<(), Error> {
        check(address, data.len())?;
        let mut at = address;
        let mut rest = data;
        while !rest.is_empty() {
            let room = (PAGE_BYTES - at % PAGE_BYTES) as usize;
            let (page, tail) = rest.split_at(room.min(rest.len()));
            self.write_enable()?;
            let transfer = TransferConfig {
                adwidth: OspiWidth::SING,
                address: Some(at),
                adsize: AddressSize::_24bit,
                dwidth: OspiWidth::QUAD,
                ..instruction(QUAD_PAGE_PROGRAM, OspiWidth::NONE)
            };
            self.ospi.blocking_write(page, transfer)?;
            self.wait_ready(PROGRAM_TIMEOUT).await?;
            at += page.len() as u32;
            rest = tail;
        }
        Ok(())
    }

    fn write_enable(&mut self) -> Result<(), Error> {
        self.ospi
            .blocking_command(&instruction(WRITE_ENABLE, OspiWidth::NONE))?;
        Ok(())
    }

    async fn wait_ready(&mut self, timeout: Duration) -> Result<(), Error> {
        let deadline = Instant::now() + timeout;
        loop {
            let mut status = [0u8; 1];
            self.ospi
                .blocking_read(&mut status, instruction(READ_STATUS_1, OspiWidth::SING))?;
            if status[0] & STATUS_BUSY == 0 {
                return Ok(());
            }
            if Instant::now() > deadline {
                return Err(Error::Timeout);
            }
            Timer::after(BUSY_POLL).await;
        }
    }
}

fn check(address: u32, len: usize) -> Result<(), Error> {
    match u32::try_from(len)
        .ok()
        .and_then(|len| address.checked_add(len))
    {
        Some(end) if end <= CAPACITY_BYTES => Ok(()),
        _ => Err(Error::OutOfBounds),
    }
}

/// An instruction on one line; `dwidth` is its data phase's width, if it has one.
fn instruction(code: u8, dwidth: OspiWidth) -> TransferConfig {
    TransferConfig {
        iwidth: OspiWidth::SING,
        instruction: Some(u32::from(code)),
        isize: AddressSize::_8Bit,
        dwidth,
        sioo: false,
        ..TransferConfig::default()
    }
}
