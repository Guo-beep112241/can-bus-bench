//! The DM-MC-02 firmware: USB CDC commands and telemetry, CAN1 classic and CAN2/CAN3 CAN FD, and
//! a 1 kHz loop that runs one `can_bus_core::App` per bus. The firmware knows no motor protocol;
//! it only moves frames.

#![no_std]
#![no_main]
#![forbid(unsafe_code)]

mod console;
mod fleet;

use can_bus_core::telemetry::TextBuf;
use can_bus_core::{App, Bus, BusMask, FrameQueue, to_classic, to_fd};
use dm_mc02::{CanRx, CanTx, FdCanRx, FdCanTx, Received, Usb};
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
const LINE_BYTES: usize = 384;
const TELEMETRY_BITS: usize = 4608;
const CONSOLE_BITS: usize = 2048;
const CONTROL_HZ: u64 = 1000;
const RUNNING_TELEMETRY_MS: u64 = 10;
const BUSY_TELEMETRY_MS: u64 = 20;

const _: () = assert!(core::mem::size_of::<App<64>>() <= 20_000);
const _: () = assert!(core::mem::size_of::<App<32>>() <= 10_000);

static USB_CONFIG_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
static USB_BOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
static USB_CONTROL: StaticCell<[u8; 64]> = StaticCell::new();
static USB_CDC_STATE: StaticCell<State> = StaticCell::new();
static APP_CAN1: StaticCell<App<64>> = StaticCell::new();
static APP_CAN2: StaticCell<App<32>> = StaticCell::new();
static APP_CAN3: StaticCell<App<32>> = StaticCell::new();
static CONSOLE: StaticCell<TextBuf<CONSOLE_BITS>> = StaticCell::new();
static TELEMETRY: StaticCell<TextBuf<TELEMETRY_BITS>> = StaticCell::new();

/// Text for the host. While no host reads it, it fills and further lines are dropped.
static TO_USB: Pipe<CriticalSectionRawMutex, 4608> = Pipe::new();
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

    let (mut can1_tx, can1_rx) = board.can1.open();
    let (mut can2_tx, can2_rx) = board.can2.open_fd();
    let (mut can3_tx, can3_rx) = board.can3.open_fd();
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

    let now_us = Instant::now().as_micros();
    let can1 = APP_CAN1.init(App::<64>::new(now_us, Bus::Can1));
    let can2 = APP_CAN2.init(App::<32>::new(now_us, Bus::Can2));
    let can3 = APP_CAN3.init(App::<32>::new(now_us, Bus::Can3));
    let mut sessions = fleet::Sessions::new(can1, can2, can3, BusMask::only(Bus::Can1));
    let console = CONSOLE.init(TextBuf::new());
    let telemetry = TELEMETRY.init(TextBuf::new());
    let mut queue = FrameQueue::new();
    send_notice(format_args!(
        "ready: CAN1 classic 1 Mbit/s, {} slots; CAN2/CAN3 FD 1/5 Mbit/s, {} slots each. Send CAPS or HELP.",
        Bus::Can1.slots(),
        Bus::Can2.slots()
    ));

    let mut ticker = Ticker::every(Duration::from_hz(CONTROL_HZ));
    let mut last_tick = Instant::now();

    loop {
        ticker.next().await;
        let tick_start = Instant::now();
        let now_us = tick_start.as_micros();
        let dt_us = tick_start
            .saturating_duration_since(last_tick)
            .as_micros()
            .min(u64::from(u32::MAX)) as u32;
        last_tick = tick_start;

        while let Ok(event) = FROM_USB.try_receive() {
            match event {
                Event::Line(line) => {
                    let Some(text) = line.as_str() else {
                        send_notice(format_args!("command longer than {LINE_BYTES} bytes"));
                        continue;
                    };
                    console::handle_line(&mut sessions, text, now_us, &mut *console);
                    if !console.as_bytes().is_empty() && !try_send_bytes(console.as_bytes()) {
                        send_notice(format_args!("command reply dropped: host not reading"));
                    }
                }
                Event::Closed => {
                    sessions.stop_all(now_us);
                    send_notice(format_args!("stopped: USB host disconnected"));
                }
            }
        }

        service_classic(
            Bus::Can1,
            &mut sessions,
            &mut can1_tx,
            &can1_rx,
            now_us,
            dt_us,
            &mut queue,
        );
        service_fd(
            Bus::Can2,
            &mut sessions,
            &mut can2_tx,
            &can2_rx,
            now_us,
            dt_us,
            &mut queue,
        );
        service_fd(
            Bus::Can3,
            &mut sessions,
            &mut can3_tx,
            &can3_rx,
            now_us,
            dt_us,
            &mut queue,
        );

        for bus in Bus::ALL {
            if !sessions.is_enabled(bus) {
                continue;
            }
            let period = if sessions.app(bus).count() > 16 {
                BUSY_TELEMETRY_MS
            } else {
                RUNNING_TELEMETRY_MS
            };
            if !sessions.telemetry_due(bus, now_us, period) {
                continue;
            }
            let (budget, tec, rec, lec, bus_off, error_passive, error_warning) = match bus {
                Bus::Can1 => {
                    let ecr = pac::FDCAN1.ecr().read();
                    let psr = pac::FDCAN1.psr().read();
                    (
                        can1_rx.budget_exhaustions(),
                        ecr.tec(),
                        ecr.rec(),
                        psr.lec(),
                        psr.bo(),
                        psr.ep(),
                        psr.ew(),
                    )
                }
                Bus::Can2 => {
                    let ecr = pac::FDCAN2.ecr().read();
                    let psr = pac::FDCAN2.psr().read();
                    (
                        can2_rx.budget_exhaustions(),
                        ecr.tec(),
                        ecr.rec(),
                        psr.lec(),
                        psr.bo(),
                        psr.ep(),
                        psr.ew(),
                    )
                }
                Bus::Can3 => {
                    let ecr = pac::FDCAN3.ecr().read();
                    let psr = pac::FDCAN3.psr().read();
                    (
                        can3_rx.budget_exhaustions(),
                        ecr.tec(),
                        ecr.rec(),
                        psr.lec(),
                        psr.bo(),
                        psr.ep(),
                        psr.ew(),
                    )
                }
            };
            telemetry.clear();
            let written = sessions.write_telemetry(
                bus,
                now_us,
                budget,
                tec,
                rec,
                lec,
                bus_off,
                error_passive,
                error_warning,
                &mut *telemetry,
            );
            if written.is_ok() {
                use core::fmt::Write;
                let _ = write!(telemetry, "\r\n");
                if !try_send_bytes(telemetry.as_bytes()) {
                    sessions.app(bus).note_telemetry_drop();
                }
            } else {
                sessions.app(bus).note_telemetry_drop();
            }
        }
        watchdog.pet();
    }
}

fn service_classic(
    bus: Bus,
    sessions: &mut fleet::Sessions,
    tx: &mut CanTx,
    rx: &CanRx,
    now_us: u64,
    dt_us: u32,
    queue: &mut FrameQueue,
) {
    if !sessions.active(bus, now_us) {
        return;
    }
    for (frame, at) in rx.receive_batch() {
        sessions.receive(bus, &frame, at.as_micros());
    }
    let work_start = Instant::now();
    sessions.step(bus, now_us, dt_us, queue);
    for frame in queue.as_slice() {
        let accepted = tx.try_write(*frame);
        sessions.note_tx(bus, accepted);
    }
    let work_us = work_start.elapsed().as_micros().min(u64::from(u32::MAX)) as u32;
    sessions.note_work(bus, dt_us, work_us);
}

fn service_fd(
    bus: Bus,
    sessions: &mut fleet::Sessions,
    tx: &mut FdCanTx,
    rx: &FdCanRx,
    now_us: u64,
    dt_us: u32,
    queue: &mut FrameQueue,
) {
    if !sessions.active(bus, now_us) {
        return;
    }
    for (received, at) in rx.receive_batch() {
        let at = at.as_micros();
        match received {
            Received::Classic(frame) => {
                sessions.receive(bus, &frame, at);
            }
            Received::Fd(frame) => {
                if let Some(frame) = to_classic(&frame) {
                    sessions.receive(bus, &frame, at);
                }
            }
        }
    }
    let work_start = Instant::now();
    sessions.step(bus, now_us, dt_us, queue);
    for frame in queue.as_slice() {
        let accepted = match to_fd(frame) {
            Some(frame) => tx.try_write_fd(frame),
            None => false,
        };
        sessions.note_tx(bus, accepted);
    }
    let work_us = work_start.elapsed().as_micros().min(u64::from(u32::MAX)) as u32;
    sessions.note_work(bus, dt_us, work_us);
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
