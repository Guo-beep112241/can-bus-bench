//! The DM-MC-02 firmware: USB CDC commands and telemetry, CAN1 at 1 Mbit/s, and a 1 kHz loop
//! that runs `can_bus_core::App`. The firmware knows no motor protocol; it only moves frames.

#![no_std]
#![no_main]
#![forbid(unsafe_code)]

mod console;

use can_bus_core::telemetry::TextBuf;
use can_bus_core::{App, Bus, FrameQueue, MAX_MOTORS};
use dm_mc02::Usb;
use embassy_executor::Spawner;
use embassy_stm32::pac;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::pipe::Pipe;
use embassy_time::{Duration, Instant, Ticker};
use embassy_usb::class::cdc_acm::{CdcAcmClass, ControlChanged, Receiver, Sender, State};
use embassy_usb::{Builder, UsbDevice};
use static_cell::StaticCell;

const USB_PACKET: usize = 64;
const LINE_BYTES: usize = 512;
const TELEMETRY_BITS: usize = 8192;
const CONSOLE_BITS: usize = 3072;
const CONTROL_HZ: u64 = 1000;
const RUNNING_TELEMETRY_MS: u64 = 10;
const BUSY_TELEMETRY_MS: u64 = 20;

static USB_CONFIG_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
static USB_BOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
static USB_CONTROL: StaticCell<[u8; 64]> = StaticCell::new();
static USB_CDC_STATE: StaticCell<State> = StaticCell::new();
static APP: StaticCell<App<64>> = StaticCell::new();
static CONSOLE: StaticCell<TextBuf<CONSOLE_BITS>> = StaticCell::new();
static TELEMETRY: StaticCell<TextBuf<TELEMETRY_BITS>> = StaticCell::new();

/// Text for the host. While no host reads it, it fills and further lines are dropped.
static TO_USB: Pipe<CriticalSectionRawMutex, 8192> = Pipe::new();
static FROM_USB: Channel<CriticalSectionRawMutex, Event, 4> = Channel::new();

#[derive(Clone, Copy)]
#[allow(
    clippy::large_enum_variant,
    reason = "The line buffer is fixed-size and the channel is small; a box would need a heap"
)]
enum Event {
    Line(Line),
    Closed,
}

#[derive(Clone, Copy)]
struct Line {
    bytes: [u8; LINE_BYTES],
    len: u16,
    overflow: bool,
}

impl Line {
    fn as_str(&self) -> Option<&str> {
        if self.overflow {
            return None;
        }
        core::str::from_utf8(&self.bytes[..usize::from(self.len)]).ok()
    }
}

struct LineReader {
    bytes: [u8; LINE_BYTES],
    len: usize,
    overflow: bool,
}

impl LineReader {
    const NEW: Self = Self {
        bytes: [0; LINE_BYTES],
        len: 0,
        overflow: false,
    };

    fn feed(&mut self, byte: u8) -> Option<Line> {
        match byte {
            b'\r' | b'\n' => {
                if self.len == 0 && !self.overflow {
                    return None;
                }
                let mut bytes = [0; LINE_BYTES];
                bytes[..self.len].copy_from_slice(&self.bytes[..self.len]);
                let line = Line {
                    bytes,
                    len: self.len as u16,
                    overflow: self.overflow,
                };
                self.len = 0;
                self.overflow = false;
                Some(line)
            }
            0x08 | 0x7f => {
                self.len = self.len.saturating_sub(1);
                None
            }
            _ => {
                if self.len < self.bytes.len() {
                    self.bytes[self.len] = byte;
                    self.len += 1;
                } else {
                    self.overflow = true;
                }
                None
            }
        }
    }
}

fn try_send_bytes(bytes: &[u8]) -> bool {
    if TO_USB.free_capacity() < bytes.len() {
        return false;
    }
    TO_USB.try_write(bytes).is_ok()
}

fn send_notice(args: core::fmt::Arguments<'_>) {
    let mut buf = TextBuf::<1024>::new();
    let _ = core::fmt::Write::write_fmt(&mut buf, args);
    let mut line = TextBuf::<1024>::new();
    let _ = write_notice(&mut line, buf.as_str().unwrap_or(""));
    let _ = try_send_bytes(line.as_bytes());
}

fn write_notice(out: &mut TextBuf<1024>, text: &str) -> core::fmt::Result {
    use core::fmt::Write;
    writeln!(out, "# {text}\r")
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let channels = rtt_target::rtt_init! {
        up: {
            0: { size: 1024, name: "defmt" }
        }
    };
    rtt_target::set_defmt_channel(channels.up.0);
    defmt::info!("can-bus-test starting");
    let board = dm_mc02::init();
    defmt::info!("last reset: {}", defmt::Debug2Format(&board.reset_cause));
    dm_mc02::log_last_fault();

    let (mut can_tx, can_rx) = board.can1.open();
    let mut watchdog = board.watchdog.open(500_000);
    watchdog.unleash();

    let usb_driver = board.usb.open();
    let mut device_config = embassy_usb::Config::new(0xC0DE, 0xCAFE);
    device_config.manufacturer = Some("DM-MC-02 test");
    device_config.product = Some("CAN bus test platform");
    device_config.max_packet_size_0 = USB_PACKET as u8;
    let mut builder = Builder::new(
        usb_driver,
        device_config,
        USB_CONFIG_DESCRIPTOR.init([0; 256]),
        USB_BOS_DESCRIPTOR.init([0; 256]),
        &mut [],
        USB_CONTROL.init([0; 64]),
    );
    let serial = CdcAcmClass::new(
        &mut builder,
        USB_CDC_STATE.init(State::new()),
        USB_PACKET as u16,
    );
    let (usb_tx, usb_rx, usb_control) = serial.split_with_control();
    spawner.spawn(usb_device(builder.build()).unwrap());
    spawner.spawn(usb_in(usb_rx).unwrap());
    spawner.spawn(usb_out(usb_tx).unwrap());
    spawner.spawn(usb_closed(usb_control).unwrap());

    let app = APP.init(App::<64>::new(Instant::now().as_micros(), Bus::Can1));
    let console = CONSOLE.init(TextBuf::new());
    let telemetry = TELEMETRY.init(TextBuf::new());
    let mut queue = FrameQueue::new();
    send_notice(format_args!(
        "ready: CAN1 1 Mbit/s, up to {} motors. Send CAPS or HELP.",
        MAX_MOTORS
    ));

    let mut ticker = Ticker::every(Duration::from_hz(CONTROL_HZ));
    let mut last_tick = Instant::now();
    let mut last_telemetry = Instant::now();

    loop {
        ticker.next().await;
        let tick_start = Instant::now();
        let now_us = tick_start.as_micros();
        let dt_us = tick_start
            .saturating_duration_since(last_tick)
            .as_micros()
            .min(u64::from(u32::MAX)) as u32;
        last_tick = tick_start;

        for (frame, at) in can_rx.receive_batch() {
            app.receive(&frame, at.as_micros());
        }

        while let Ok(event) = FROM_USB.try_receive() {
            match event {
                Event::Line(line) => {
                    app.touch_command(now_us);
                    let Some(text) = line.as_str() else {
                        send_notice(format_args!("command longer than {LINE_BYTES} bytes"));
                        continue;
                    };
                    console::handle_line(app, text, now_us, &mut *console);
                    if !console.as_bytes().is_empty() && !try_send_bytes(console.as_bytes()) {
                        send_notice(format_args!("command reply dropped: host not reading"));
                    }
                }
                Event::Closed => {
                    if app.running {
                        app.stop(now_us);
                        send_notice(format_args!("stopped: USB host disconnected"));
                    }
                }
            }
        }

        app.step(now_us, dt_us, &mut queue);
        for frame in queue.as_slice() {
            let accepted = can_tx.try_write(*frame);
            app.note_tx(accepted);
        }

        let work_us = Instant::now()
            .saturating_duration_since(tick_start)
            .as_micros()
            .min(u64::from(u32::MAX)) as u32;
        app.note_work(dt_us, work_us);

        let period = if app.count() > 16 {
            BUSY_TELEMETRY_MS
        } else {
            RUNNING_TELEMETRY_MS
        };
        if tick_start
            .saturating_duration_since(last_telemetry)
            .as_millis()
            >= period
        {
            last_telemetry = tick_start;
            let budget = can_rx.budget_exhaustions();
            let ecr = pac::FDCAN1.ecr().read();
            let psr = pac::FDCAN1.psr().read();
            telemetry.clear();
            let written = app.write_telemetry(
                now_us,
                budget,
                ecr.tec(),
                ecr.rec(),
                psr.lec(),
                psr.bo(),
                psr.ep(),
                psr.ew(),
                &mut *telemetry,
            );
            if written.is_ok() {
                use core::fmt::Write;
                let _ = write!(telemetry, "\r\n");
                if !try_send_bytes(telemetry.as_bytes()) {
                    app.note_telemetry_drop();
                }
            } else {
                app.note_telemetry_drop();
            }
        }
        watchdog.pet();
    }
}

#[embassy_executor::task]
async fn usb_device(mut device: UsbDevice<'static, Usb>) {
    device.run().await
}

#[embassy_executor::task]
async fn usb_in(mut rx: Receiver<'static, Usb>) {
    let mut lines = LineReader::NEW;
    let mut packet = [0; USB_PACKET];
    loop {
        rx.wait_connection().await;
        while let Ok(n) = rx.read_packet(&mut packet).await {
            for &byte in &packet[..n] {
                if let Some(line) = lines.feed(byte) {
                    FROM_USB.send(Event::Line(line)).await;
                }
            }
        }
        FROM_USB.send(Event::Closed).await;
    }
}

#[embassy_executor::task]
async fn usb_out(mut tx: Sender<'static, Usb>) {
    let mut packet = [0; USB_PACKET - 1];
    loop {
        tx.wait_connection().await;
        loop {
            let n = TO_USB.read(&mut packet).await;
            if tx.write_packet(&packet[..n]).await.is_err() {
                break;
            }
        }
    }
}

#[embassy_executor::task]
async fn usb_closed(control: ControlChanged<'static>) {
    let mut open = false;
    loop {
        control.control_changed().await;
        let now = control.dtr();
        if open && !now {
            FROM_USB.send(Event::Closed).await;
        }
        open = now;
    }
}
