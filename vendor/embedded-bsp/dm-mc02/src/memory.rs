//! DMA memory attributes, per RM0468 and PM0253. Only Normal memory permits the unaligned
//! accesses and atomics used by Rust and ConstStaticCell; Device memory is unsuitable for buffers.

#[cfg(target_os = "none")]
#[allow(
    unsafe_code,
    reason = "The HAL has no safe MPU programming API or linker-symbol access"
)]
pub(crate) fn init() {
    use core::ptr::{addr_of_mut, write_bytes};
    use cortex_m::peripheral::{Peripherals, scb::Exception};
    use cortex_m::{asm, interrupt};

    unsafe extern "C" {
        static mut __dma_d1_start: u8;
        static mut __dma_d1_end: u8;
        static mut __dma_d2_start: u8;
        static mut __dma_d2_end: u8;
    }

    let mut core = Peripherals::take().expect("DM-MC02 owns the core peripherals");
    interrupt::free(|_| {
        core.SCB.disable_dcache(&mut core.CPUID);
        // D2 SRAM clocks must be on before clearing its DMA cells.
        embassy_stm32::pac::RCC.ahb2enr().modify(|w| {
            w.set_sram1en(true);
            w.set_sram2en(true);
        });
        let _ = embassy_stm32::pac::RCC.ahb2enr().read();
        asm::dsb();

        let windows = [
            (addr_of_mut!(__dma_d1_start), addr_of_mut!(__dma_d1_end)),
            (addr_of_mut!(__dma_d2_start), addr_of_mut!(__dma_d2_end)),
        ];

        // SAFETY: memory.x reserves both windows for dma_static_cell!'s NOLOAD ConstStaticCells.
        // Board initialization runs once, before opening any DMA peripheral or accessing these cells.
        // Both the cells' taken flags and their integer buffers must start at zero.
        unsafe {
            for (start, end) in windows {
                write_bytes(start, 0, end as usize - start as usize);
            }
        }

        // SAFETY: Exclusive MPU ownership, interrupts masked, D-cache disabled, and no DMA
        // running. Both windows are aligned, disjoint from the statics and the stack, and mapped
        // as Normal, non-shareable, non-cacheable, read/write, execute-never memory.
        unsafe {
            core.MPU.ctrl.write(0);
            let regions = (core.MPU._type.read() >> 8) & 0xff;
            assert!(regions >= 2);
            for region in 0..regions {
                core.MPU.rnr.write(region);
                core.MPU.rasr.write(0);
            }
            for (region, (start, end)) in (0..).zip(windows) {
                let base = start as usize;
                let size = end as usize - base;
                core.MPU.rnr.write(region);
                core.MPU.rbar.write(base as u32);
                core.MPU.rasr.write(non_cacheable_attributes(base, size));
            }
            // PRIVDEFENA keeps the default map elsewhere, so flash reads stay cacheable.
            core.MPU.ctrl.write((1 << 2) | 1);
        }
        asm::dsb();
        asm::isb();
        core.SCB.enable_icache();
        core.SCB.enable_dcache(&mut core.CPUID);
    });

    // PM0253 SHCSR enables these vectors individually. cortex-m-rt routes them to DefaultHandler.
    core.SCB.enable(Exception::MemoryManagement);
    core.SCB.enable(Exception::BusFault);
    core.SCB.enable(Exception::UsageFault);
}

#[cfg(any(target_os = "none", test))]
fn non_cacheable_attributes(base: usize, size: usize) -> u32 {
    assert!(size.is_power_of_two() && size >= 32);
    assert_eq!(base & (size - 1), 0);
    // S=0 keeps ConstStaticCell atomics on the CPU-local exclusive monitor (Arm DDI 0489B, 5.3).
    // DMA coherency comes from C=B=0 and Embassy's transfer fences, not shareability.
    // XN=1, AP=011, TEX=001, S=C=B=0, SIZE=log2(bytes)-1, ENABLE=1.
    (1 << 28) | (0b011 << 24) | (1 << 19) | ((size.ilog2() - 1) << 1) | 1
}

#[cfg(test)]
mod tests {
    use super::non_cacheable_attributes;

    #[test]
    fn dma_windows_are_normal_non_shared_non_cacheable_and_never_executable() {
        assert_eq!(non_cacheable_attributes(0x2400_0000, 4 * 1024), 0x1308_0017);
        assert_eq!(non_cacheable_attributes(0x3000_0000, 4 * 1024), 0x1308_0017);
    }

    #[test]
    #[should_panic]
    fn an_mpu_window_cannot_start_inside_its_alignment() {
        non_cacheable_attributes(0x2400_0800, 4 * 1024);
    }
}
