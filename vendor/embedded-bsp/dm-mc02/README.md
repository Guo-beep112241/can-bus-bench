# dm-mc02

This crate is also the [dm-mc02 workspace root](Cargo.toml), owning its dependency versions,
lockfile and bring-up build profiles. Consumer firmware owns its own workspace and profiles. Build
through `just` from the BSP project root or Cargo
from this workspace. The workspace's `.cargo/config.toml` supplies `-Tlink.x` and `-Tdefmt.x`
for the MCU target; individual firmware packages need no linker build script. Host targets receive
neither flag. `DEFMT_LOG` defaults to `info` and can be overridden.

Embassy's `rt` and TIM2 time driver are enabled only for MCU targets. Host checks and tests omit
the interrupt vector table, whose ELF section name is invalid on macOS. From this workspace, run
`cargo test --locked --lib --target host-tuple --package dm-mc02` for the BSP's host tests.

Host builds keep HAL timestamp support and select Embassy's `std` time driver, a generic timer
queue and `critical-section/std` through normal conditional dependencies. These backends do not
emulate peripherals; host tests construct configuration values without accessing board registers.

The DM-MC02 board, shared by every firmware here as a path dependency. `dm_mc02::init()` sets the
clocks and returns a `Board`, one field for each connector and on-board part, each unopened: every
one the board has, so a firmware needs no change here to use one. It opens the ones it uses, each
once, and leaves the rest. [dm-mc02-bringup](bringup/README.md) opens the CAN buses and
the USB port as a console for driving motors:

| Field | Pins | `open` gives |
|---|---|---|
| `can1`, `can2`, `can3` | PD0/PD1, PB5/PB6, PD12/PD13 | `open`: `CanTx` and `CanRx`, classic CAN at 1 Mbit/s, taking and giving `can_frame::Frame`. `open_fd`: `FdCanTx` and `FdCanRx`, CAN FD with its data at `FD_DATA_BITRATE_BPS` (5 Mbit/s), taking a `Frame` as classic or a `can_frame::FdFrame` as FD, and giving `Received::Classic` or `Received::Fd` |
| `imu` | SPI2 on PB13, PC1, PC2; CS PC0, PC3; INT1 PE10, INT3 PE12 | `open`: `Bmi088`, checked, reset, configured and read back, or which chip failed. `open_with_ready`: also each chip's data-ready interrupt, as `ImuReady`'s two `ExtiInput`s, low when a sample is ready |
| `uart5` | UART5 RX on PD2, through an inverter (the DBUS port) | RX only, with the line settings given; `dr16_config()` is 100000 baud 8E2 |
| `usart1` | USART1, PA10 RX, PA9 TX (serial P10, 5 V) | TX, and RX into a 256-byte DMA ring, pulled up, with the line settings given; `referee_config()` is 115200 8N1 |
| `uart7` | UART7, PE7 RX, PE8 TX (serial P13) | The same as `usart1` |
| `usart10` | USART10, PE2 RX, PE3 TX (serial P15) | The same as `usart1` |
| `uart8`, `uart9` | PE0/PE1 and PD14/PD15, RX/TX, on the expansion header | The same as `usart1` |
| `usart3`, `usart2` | RS485 ports 1 and 2: PD9/PD8/PB14 and PD6/PD5/PD4, RX/TX/driver enable | The same as `usart1`, the UART driving the transceiver's enable while it sends, with the polarity and guard times given |
| `tim5` | Servo header PWM1 (PA0) and PWM2 (PA2), channels 1 and 3 | `SimplePwm` at the frequency given, both channels on at 0 duty. TIM5, since TIM2, the header's other timer, is embassy's clock |
| `tim1` | Servo header PWM3 (PE9) and PWM4 (PE13), channels 1 and 3 | The same as `tim5` |
| `spi1` | The LCD connector: SPI1 SCK PB3, MOSI PD7; CS PE15, D/C PD10, backlight PB10, reset PB11 | `Lcd`: a blocking, transmit-only `Spi` with the settings given, and the four GPIOs, deselected, backlight off, reset released. PB3 is the SWO trace pin |
| `spi3` | SPI3 SCK PC10, MISO PC11, MOSI PC12, on the expansion header | A blocking `Spi` with the settings given |
| `i2c1` | I2C1 SCL PB8, SDA PB9, shared by the camera and the expansion header | A blocking `I2c` with the settings given |
| `adc1` | ADC1 on PC4 (the battery's divider) and PA5 (the LCD connector's key) | `Analog`: `battery_raw` and `lcd_key_raw`, raw counts |
| `power` | PC14 and PC13, the switched 24 V outputs 1 and 2 | `Rails`, two GPIOs, both off from `init`. The 5 V output (PC15) is not a field: `init` turns it on and it stays on |
| `key` | SW1 on PA15 | An `Input`, pulled up: low while pressed |
| `user_io` | PE14 on the expansion header | A `Flex`, for either direction |
| `heater` | The IMU heater's FET on PB1 | An `Output`, off |
| `camera` | DCMI D0-D7, syncs and pixel clock; MCO1 on PA8; reset PB12, power-down PC5 | No `open`: its fields are the parts, for a firmware to build the camera from |
| `watchdog` | IWDG1 | An `IndependentWatchdog` with the timeout given, not yet started (`unleash`), paused while a debug probe halts the core |
| `usb` | USB_OTG_HS, PA12 D+, PA11 D- | The full-speed USB driver; the firmware builds its classes |
| `led` | TIM3 channel 2 on PA7, DMA1 stream 4 | `Led`, the WS2812B: `write(r, g, b)` shows a colour and returns after the pixel's reset, about 310 µs; `timing_ns` reads back the bit timing the timer resolved to |
| `buzzer` | TIM12 channel 2 on PB15, through the switch Q2 | `Buzzer`, silent: `play(frequency)` at 50% duty, `stop`. `Buzzer::TONE_HZ` is 2.7 kHz |
| `flash` | OCTOSPI1: PB2 CLK, PE11 NCS, PD11, PB0, PA3, PA1 IO0-3 | `W25q64`, 8 MB in quad mode at 65 MHz, with its JEDEC ID checked: `read`, and awaited `erase_sector` (4 KiB) and `program` |

`Board::reset_cause` says why the board last reset (watchdog, software, power-on, brown-out, pin
or other), read from RCC_RSR before `init` clears it. A software reset is a panic handler's, or
a debug probe's.

Ports whose use changes from robot to robot (CAN, serial, SPI, I2C, PWM) are named by their
peripheral, not by what is plugged in, and each `open` takes its settings. Parts with one purpose
(`imu`, `led`, `buzzer`, `flash`, `power`, `key`, `heater`, the camera and LCD connectors' GPIOs)
are named by what they are.

DMA: every serial port has two streams of its own and `uart5` and `led` one each, which is all
sixteen of DMA1's and DMA2's. SPI and I2C are therefore blocking, and the camera, which needs one
for DCMI, would take a serial port's.

Clocks: HSE 24 MHz, SYSCLK 520 MHz, FDCAN from PLL2Q at 80 MHz, USB from HSI48 trimmed by CRS,
and CSI on for the I/O compensation cell.
The interrupts every field needs are bound here, so a firmware binds none of its own.

The CAN ends convert between [can-frame](../../embedded-kit/can-frame/src/lib.rs)'s `Frame` and the
HAL's,
so only this crate sees the HAL's frame, and everything that builds or reads frames builds on the
host. `CanRx::try_receive` skips extended-ID and remote frames, which nothing here sends, and the
bus errors queued among the frames, so one does not hold back the frames behind it. `CanTx` sends
frames in the order they are written, so a motor's clear-error goes out before its enable; embassy's
default priority queue can swap two frames with one ID. Not yet confirmed with a bus capture.

An FD bus uses the following timing from FDCAN's 80 MHz:
1 Mbit/s nominal in 80 quanta, sampling at 75% with a resync jump of 20, and 5 Mbit/s data in 16,
at 87.5% with a jump of 2. embassy's own choice (90%, a jump of 1) left a board unable to receive
the other nodes' FD frames on the sentry. At 5 Mbit/s a bit is 200 ns and the transceiver's loop
delay measured 275 ns, so a sender checks its own bits at a second sample point: `open_fd` turns on
that transmitter delay compensation (offset 13 minimum quanta), through the PAC, since
embassy-stm32 0.6 never writes TDCR and its `start` clears DBTP.TDC. It needs embassy's
`unstable-pac` feature. The classic buses run the same 1 Mbit/s timing as the FD buses' nominal
phase, rather than embassy's.

The LED and buzzer were bench-tested on this board with these clocks in prior revisions; the
flash was tested only under the C++ firmware. None of the three has run on
hardware from this crate. TIM3 channel 4 is the IMU's heater (PB1), so `heater` is a GPIO: PWM
would share `led`'s timer and its 800 kHz.

The ports no firmware opens yet have not run on hardware from this crate. Prior revisions
bench-tested the buzzer, the ADC (7270 to 7520 raw; the divider is unmeasured) and IWDG1 in Rust,
and gyro data-ready over EXTI under C++ firmware; the RS485 enables, SPI3 and I2C1 never were. The
BMI088's driver is [bmi088](../../embedded-kit/devices/src/bmi088.rs), over embedded-hal's traits;
`Bmi088` here names it on SPI2.

`init` drives the 5 V output (PC15) high, and forgets the pin so nothing turns it
off: dropping an embassy `Output`, or an `Input` with a pull-up, disconnects the pin.

`init` also drives both 24 V outputs off, whether or not a firmware opens `power`.

`init` takes all of embassy's peripherals. The board's `memory.x` is here too: `build.rs` puts it
on the link search path, which reaches every firmware built on this crate.

`FLASH` is capped at 384 KiB (393,216 bytes), including initialized data's flash load image,
so oversized applications fail to link in any build profile. This budget leaves room for a future
bootloader and update storage in the chip's 1 MiB flash. Applications still start at `0x08000000`;
the bootloader partition layout and application handoff remain future work.

## Bounded CAN reception

`CanRx::receive_batch` and `FdCanRx::receive_batch` inspect at most `CAN_RX_BUDGET` raw queue
entries. Bus errors, extended IDs, remote frames and invalid lengths use the same budget as valid
frames. Robot and bringup loops call each receiver once per control tick. A batch ends at the first
empty read or its budget, without consuming an extra entry to check for backlog. Reception
timestamps remain unchanged. `try_receive` keeps a bounded scan for polling callers; repeatedly
calling it can still exceed the per-tick batch budget.

Queue depth (`CAN_RX_CAPACITY`) and processing budget are separate constants, both currently 16.
`budget_exhaustions()` counts full batches since that receiver opened, saturating at `u32::MAX`.
A batch that consumes exactly 16 entries counts even when it empties the queue. The count does not
measure dropped frames, bus-off or control-loop deadline misses.

The receiver warns with `defmt::warn!` on the first full batch, then at most once per second for
that bus. Every full batch still increments the counter. The warning includes the bus number and
total full batches. It does not return an error or reset the firmware; traffic left queued waits
for the next tick and remains subject to freshness checks. Warnings use the existing RTT setup.
Uninitialized RTT drops messages while counters remain available for debugger inspection. This
change does not add RTT initialization to firmware that currently has none.

Host regressions cover continuously replenished valid, rejected and mixed traffic, an exactly full
queue, empty/short batches, early exit, reception values, warning rate limits and counter
saturation.
The receive limit and warning behavior have not run on hardware or been timed under bus flooding.

## Memory and DMA

`init` configures the MPU, then enables the Cortex-M7 instruction and data caches. Statics,
Embassy's task futures and the stack live in DTCM, which has no wait states and is never cached,
so the D-cache holds only flash reads. DMA1 and DMA2 cannot reach DTCM, so every DMA buffer is a
`dma_static_cell!` in one of two fixed 4 KiB windows, which the MPU maps non-cacheable.

| Region | Memory | Use |
|---|---|---|
| `STACK` | DTCM `0x2000_0000`, 64 KiB, growing down | The stack |
| `RAM` | DTCM `0x2001_0000`, 64 KiB | Statics, task futures and RTT |
| `.dma_d1` | AXI SRAM `0x2400_0000`, 4 KiB | WS2812 PWM waveform |
| `.dma_d2` | D2 SRAM1 `0x3000_0000`, 4 KiB | Serial RX rings, serial TX staging and DBUS RX |

A stack overflow runs below `0x2000_0000`, where nothing is mapped, and faults, rather than into
the statics. A window that overflows fails the link, as does one that is not a valid MPU region: a
power of two of at least 32 bytes, based at a multiple of its size. The rest of AXI SRAM and D2
SRAM is unused.

RTT needs no section: its control block and channel buffers are statics in DTCM, which a debug
probe reads directly. A probe reads behind the D-cache, so statics moved to cacheable memory would
need RTT in a non-cacheable section, or a probe that marks its accesses cacheable (AHB-AP CSW bit
27, HPROT[3]) so the Cortex-M7 looks them up in the D-cache.

DMA windows are Normal, non-shareable, non-cacheable, read/write and execute-never. Device memory
would disallow unaligned accesses and is unsuitable for these buffers. Non-shareable attributes
keep ConstStaticCell's atomics on the CPU-local exclusive monitor, without depending on an external
monitor. DMA coherency comes from non-cacheable storage and Embassy's transfer fences. See
[Arm DDI 0489B](https://documentation-service.arm.com/static/5e906b038259fe2368e2a7bb), section 5.3.
Elsewhere the default memory map applies, so flash stays cacheable.

The BSP clears both windows once, before any driver opens. Memory initialization, custom section
attributes and MPU writes are the exceptions to this crate's `deny(unsafe_code)`. The windows must
contain only the zero-filled integer-array ConstStaticCells declared by `dma_static_cell!`, which
accepts declarations such as `dma_static_cell!(BUF: [u8; 256] => ".dma_d2")` and no other
section. Drivers take these buffers once without constructing an initializer on the stack. Nonzero
initializers are not supported. See ST's RM0468 (embedded SRAM), PM0253 (MPU registers and memory
attributes) and AN4839 (DMA coherency and cache maintenance).

`SerialPort` returns `StagedUartTx` and Embassy's ring-buffered RX. `StagedUartTx::write` stages at
most 256 bytes per DMA transfer; its caller's slice can be anywhere the CPU can read. `Uart5::open`
returns `RemoteRx`, which receives up to 256 bytes until idle and copies them into the caller's
slice. Larger reads return `BufferTooLong`. These wrappers keep DMA away from futures and locals,
which DMA cannot reach in DTCM. USB uses the OTG driver's FIFO access, without DMA, so its buffers
stay in DTCM. CAN's software queues also stay in DTCM; they are not DMA buffers.

This MPU/cache layout, the serial staging paths and statics in DTCM have not run on hardware.
Existing timing measurements do not establish the performance of this layout.

## CAN event times

`CanTx::try_write_timestamped` returns the time sampled after a successful queue write and
`None` if the queue rejects the frame. Use that time to start reply and retry intervals.
Queue acceptance can precede transmission and does not confirm delivery.

`try_receive` returns `(frame, received_at)`, preserving Embassy's local reception timestamp
through the software queue. Consumers must use that time for freshness rather than the time
they drain the queue. It does not measure time queued by the sender.
With FD bit-rate switching, Embassy 0.6 timestamps reception in its interrupt handler; this
accounts for the software queue, not any delay before that interrupt runs.

The timestamp plumbing has not been run on hardware.

## Watchdog and retained diagnostics

`Watchdog::open` enables the domain debug clocks before setting IWDG1 halt-freeze, then checks that
the freeze bit latched. The watchdog timeout is unchanged.

The BSP owns one panic handler for all its MCU firmware, including bringup. Host builds omit it.
The handler disables interrupts and records the source location. With debug assertions enabled,
it stops control tasks and repeats `defmt::error!` with the panic message and source location about
once per second until manual reset. It feeds IWDG1 between short CPU delays so the watchdog does
not restart control; this also works before the watchdog starts and without timer interrupts.
All firmware initializes its existing defmt channel in both profiles, in nonblocking mode. An
absent reader or uninitialized channel drops output. An atomic reentry guard resets immediately
if logging panics. Release builds attempt one panic log, retain the location and reset. Delivery
before reset is best effort. The repeating debug panic loop has not run on hardware.

`record_panic_location` stores the source line and last 48 source-path bytes in RTC backup registers
18 through 31, writing the validity marker last. Those registers are reserved for this record.
Backup write access is polled at most 1024 times; recording is skipped if it does not latch.
Backup power must remain for the record to survive a CPU reset. A backup-domain reset clears it.
`take_panic_location` reads and clears a valid record. Robots with routine RTT logs call it at boot;
the other robots retain the source for debugger inspection. Bringup uses the same
profile-dependent panic behavior.

Halt-freeze, watchdog reset and synthetic panic-record retention ran on the Infantry 2 chassis
with an earlier image. These checks have not run with the current memory/cache layout or on the
other robots. The record
provides diagnostics, not a policy that inhibits motors after an unexpected reset.

HardFault and unhandled exceptions or interrupts stop execution and request a software reset
in both build profiles. The handlers save the vector table index, Cortex-M7 fault status and
any valid fault addresses in RTC backup registers 0 through 6. They use the bounded backup
unlock and write the validity marker last. They do not read the exception stack. IWDG1, if
already running, remains the fallback if the handler cannot reset the core.

Board initialization enables MemManage, BusFault and UsageFault through SCB.SHCSR (PM0253).
`cortex-m-rt` routes all three to the default handler, which records vectors 4, 5 and 6.
A fault that cannot enter its configured handler can still escalate to HardFault.

`last_fault_record` reads the last complete record after `init`. Bring-up, both Sentry
boards and the HKU target vehicle log it over RTT at startup and leave it in the backup
registers. The record can be older than the latest reset. `take_fault_record` explicitly
reads and clears it. Bring-up captured these records after software reset on a DM-MC02:

| Trigger | Exception | Vector | CFSR |
| --- | --- | ---: | --- |
| Undefined instruction with UsageFault disabled | HardFault | 3 | `0x00010000` |
| Instruction fetch from the execute-never DMA window | MemManage | 4 | `0x00000001` |
| CPU read from reserved address `0x2fff_fffc` | BusFault | 5 | `0x00008200` |
| Undefined instruction with UsageFault enabled | UsageFault | 6 | `0x00010000` |
| Software-pended WWDG (IRQ 0) | Unhandled IRQ | 16 | `0x00000000` |

For the BusFault, BFAR contained the address of the read.

### Read the fault record after a match

Keep the board powered and connect a SWD probe. After board initialization, read the seven
RTC backup registers starting at RTC_BKP0R (RM0468). This works with any DM-MC02 firmware
built with this BSP, even without its ELF or an RTT log.

```sh
probe-rs read --chip STM32H723VGTx --protocol swd b32 0x58004050 7
```

The words are marker, vector, HFSR, CFSR, ABFSR, BFAR and MMFAR. A marker of `464c5401`
means the record is complete. BFAR is valid when CFSR bit 15 is set. MMFAR is valid when
CFSR bit 7 is set. A later CPU fault overwrites the record. Loss of backup power or a
backup-domain reset clears it.

For a decoded startup log, use `polyfw attach <firmware> --release` with the ELF that matches
the running image. The direct register read also works when the RTT buffer has lost the log.
On a DM-MC02, repeated SWD reads and a late RTT attach recovered the same UsageFault record
after an unattended reboot and a reflash of normal bring-up.
