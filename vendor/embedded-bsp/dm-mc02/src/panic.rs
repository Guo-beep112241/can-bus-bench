//! Retain the source, repeat debug panic output until reset, and reset release firmware.

use core::sync::atomic::{AtomicBool, Ordering};
use rtt_target as _;

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    static PANICKED: AtomicBool = AtomicBool::new(false);

    cortex_m::interrupt::disable();
    if !PANICKED.swap(true, Ordering::Relaxed) {
        #[cfg(debug_assertions)]
        pet_watchdog();
        if let Some(location) = info.location() {
            crate::record_panic_location(location.file(), location.line());
        }
        #[cfg(debug_assertions)]
        loop {
            pet_watchdog();
            defmt::error!("panic: {}", defmt::Display2Format(info));
            // About one second at 520 MHz. Feed between short delays because the control
            // task's watchdog keeps running with interrupts disabled. No timer IRQ is needed.
            for _ in 0..1000 {
                pet_watchdog();
                cortex_m::asm::delay(520_000);
            }
        }
        #[cfg(not(debug_assertions))]
        defmt::error!("panic: {}", defmt::Display2Format(info));
    }
    cortex_m::peripheral::SCB::sys_reset()
}

#[cfg(debug_assertions)]
fn pet_watchdog() {
    // The control task owns the HAL watchdog. With interrupts disabled it cannot access
    // IWDG1 concurrently. RM0468: writing RESET reloads the counter without starting it.
    embassy_stm32::pac::IWDG1
        .kr()
        .write(|w| w.set_key(embassy_stm32::pac::iwdg::vals::Key::RESET));
}
