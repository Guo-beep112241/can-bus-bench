/* STM32H723VG, RM0468. Statics and the stack live in DTCM, which the core reaches with no wait
   states and never caches. DMA1 and DMA2 cannot reach DTCM, so their buffers live in two fixed
   windows that memory::init maps non-cacheable: one in AXI SRAM, one in D2 SRAM1. The rest of AXI
   and D2 SRAM is unused. */
/* Cap the application at 384 KiB to leave room for a future bootloader and update storage.
   Keep the standalone origin until the bootloader's partition layout and handoff are ready. */
MEMORY
{
    FLASH  : ORIGIN = 0x08000000, LENGTH = 384K
    STACK  : ORIGIN = 0x20000000, LENGTH = 64K
    RAM    : ORIGIN = 0x20010000, LENGTH = 64K
    DMA_D1 : ORIGIN = 0x24000000, LENGTH = 4K
    DMA_D2 : ORIGIN = 0x30000000, LENGTH = 4K
}

/* RTT's control block and channel buffers are ordinary statics in RAM. A debug probe reads memory
   behind the D-cache, so it sees what the core wrote only because DTCM is never cached. If statics
   move to cacheable memory, RTT needs its own non-cacheable section, or a probe that marks its
   accesses cacheable (AHB-AP CSW bit 27, HPROT[3]), so the Cortex-M7 looks them up in the
   D-cache. */

/* The stack has DTCM's lower half to itself. It grows down; overflowing it runs below
   0x2000_0000, where nothing is mapped, and faults, rather than into the statics above it. */
_stack_start = ORIGIN(STACK) + LENGTH(STACK);
_stack_end = ORIGIN(STACK);

/* memory::init zeroes each window whole before any port opens: only dma_static_cell!'s
   zero-filled ConstStaticCells belong here. Overflowing a window fails the link. */
SECTIONS
{
    .dma_d1 (NOLOAD) : { *(.dma_d1 .dma_d1.*); } > DMA_D1
    .dma_d2 (NOLOAD) : { *(.dma_d2 .dma_d2.*); } > DMA_D2
} INSERT AFTER .uninit;

__dma_d1_start = ORIGIN(DMA_D1);
__dma_d1_end = ORIGIN(DMA_D1) + LENGTH(DMA_D1);
__dma_d2_start = ORIGIN(DMA_D2);
__dma_d2_end = ORIGIN(DMA_D2) + LENGTH(DMA_D2);
/* An MPU region's size is a power of two, at least 32 bytes, and its base a multiple of it. */
ASSERT(LENGTH(DMA_D1) >= 32 && (LENGTH(DMA_D1) & (LENGTH(DMA_D1) - 1)) == 0
    && ORIGIN(DMA_D1) % LENGTH(DMA_D1) == 0, "DMA_D1 is not a valid MPU region");
ASSERT(LENGTH(DMA_D2) >= 32 && (LENGTH(DMA_D2) & (LENGTH(DMA_D2) - 1)) == 0
    && ORIGIN(DMA_D2) % LENGTH(DMA_D2) == 0, "DMA_D2 is not a valid MPU region");
/* cortex-m-rt's location counter ends in the last inserted section; start the heap after the
   statics instead. */
__sheap = __euninit;

/* Newer linkers warn unless .text after the vector table is 8-byte aligned. */
_stext = ALIGN(ADDR(.vector_table) + SIZEOF(.vector_table), 8);
