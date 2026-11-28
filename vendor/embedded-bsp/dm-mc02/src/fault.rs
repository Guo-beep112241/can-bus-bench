//! Retain CPU fault status across reset, even before board initialization.

#[cfg(target_os = "none")]
use cortex_m::peripheral::SCB;
#[cfg(target_os = "none")]
use cortex_m_rt::exception;
use embassy_stm32::pac;

// RTC backup registers 0..=6. The panic location has its own slots at 18..=31.
const FAULT_MARKER: u32 = 0x464c_5401;
const MMARVALID: u32 = 1 << 7;
const BFARVALID: u32 = 1 << 15;

/// Status retained by HardFault or the default exception handler.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FaultRecord {
    /// Vector table index: 3 for HardFault, 4 for MemManage, 5 for BusFault, 6 for UsageFault,
    /// or 16 plus the IRQ number for peripheral interrupts.
    pub vector: u32,
    /// Cortex-M7 HardFault Status Register.
    pub hfsr: u32,
    /// Cortex-M7 Configurable Fault Status Register.
    pub cfsr: u32,
    /// Cortex-M7 Auxiliary Bus Fault Status Register.
    pub abfsr: u32,
    /// Data address captured by a BusFault, if BFARVALID was set.
    pub bus_fault_address: Option<u32>,
    /// Data address captured by a MemManage fault, if MMARVALID was set.
    pub memory_fault_address: Option<u32>,
}

/// Reads the last complete fault record and leaves it available for later inspection.
/// Call after `init`.
pub fn last_fault_record() -> Option<FaultRecord> {
    if pac::RTC.bkpr(0).read().0 != FAULT_MARKER {
        return None;
    }
    let cfsr = pac::RTC.bkpr(3).read().0;
    Some(FaultRecord {
        vector: pac::RTC.bkpr(1).read().0,
        hfsr: pac::RTC.bkpr(2).read().0,
        cfsr,
        abfsr: pac::RTC.bkpr(4).read().0,
        bus_fault_address: (cfsr & BFARVALID != 0).then(|| pac::RTC.bkpr(5).read().0),
        memory_fault_address: (cfsr & MMARVALID != 0).then(|| pac::RTC.bkpr(6).read().0),
    })
}

/// Reads and clears the last complete fault record. Call after `init`.
/// Returns `None` if the record is absent or backup write access cannot be enabled.
pub fn take_fault_record() -> Option<FaultRecord> {
    let record = last_fault_record()?;
    if !crate::enable_backup_writes() {
        return None;
    }
    pac::RTC.bkpr(0).write(|w| w.0 = 0);
    Some(record)
}

/// Logs the retained record over defmt and leaves it available for later inspection.
/// Call after board and logger initialization.
#[cfg(target_os = "none")]
pub fn log_last_fault() {
    if let Some(fault) = last_fault_record() {
        defmt::error!(
            "last CPU fault: vector={} HFSR={:#010x} CFSR={:#010x} ABFSR={:#010x} \
             BFAR={:#x} MMFAR={:#x}",
            fault.vector,
            fault.hfsr,
            fault.cfsr,
            fault.abfsr,
            fault.bus_fault_address,
            fault.memory_fault_address,
        );
    }
}

#[cfg(target_os = "none")]
#[allow(unsafe_code, reason = "cortex-m-rt requires an unsafe HardFault entry")]
#[exception(trampoline = false)]
unsafe fn HardFault() -> ! {
    record_and_reset(3)
}

#[cfg(target_os = "none")]
#[allow(
    unsafe_code,
    reason = "cortex-m-rt requires an unsafe default exception entry"
)]
#[exception]
unsafe fn DefaultHandler(irqn: i16) -> ! {
    // The runtime supplies ICSR.VECTACTIVE minus 16, even for core exceptions.
    record_and_reset((i32::from(irqn) + 16).cast_unsigned())
}

#[cfg(target_os = "none")]
#[allow(
    unsafe_code,
    reason = "read the fault registers without taking SCB ownership"
)]
fn record_and_reset(vector: u32) -> ! {
    cortex_m::interrupt::disable();
    if crate::enable_backup_writes() {
        // SAFETY: SCB::PTR is the fixed Cortex-M System Control Block. Only volatile register
        // reads use this shared reference. No mutable reference or interrupted HAL state is used.
        let scb = unsafe { &*SCB::PTR };
        // SAFETY: PM0253 defines ABFSR at this aligned Cortex-M7 address. Exception handlers
        // run privileged, and the volatile read has no side effects.
        let abfsr = unsafe { core::ptr::read_volatile(0xE000_EFA8 as *const u32) };
        let cfsr = scb.cfsr.read();

        pac::RTC.bkpr(0).write(|w| w.0 = 0);
        pac::RTC.bkpr(1).write(|w| w.0 = vector);
        pac::RTC.bkpr(2).write(|w| w.0 = scb.hfsr.read());
        pac::RTC.bkpr(3).write(|w| w.0 = cfsr);
        pac::RTC.bkpr(4).write(|w| w.0 = abfsr);
        if cfsr & BFARVALID != 0 {
            pac::RTC.bkpr(5).write(|w| w.0 = scb.bfar.read());
        }
        if cfsr & MMARVALID != 0 {
            pac::RTC.bkpr(6).write(|w| w.0 = scb.mmfar.read());
        }
        pac::RTC.bkpr(0).write(|w| w.0 = FAULT_MARKER);
    }
    SCB::sys_reset()
}
