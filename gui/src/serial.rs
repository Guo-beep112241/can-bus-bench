//! A serial port on a background thread. The UI thread only polls lines and writes commands, so a
//! board that stops answering cannot freeze the window.

use serialport::{SerialPort, SerialPortType};
use std::io::{ErrorKind, Read, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

pub enum LinkEvent {
    Line(String),
    Closed,
    Error(String),
}

pub struct SerialLink {
    writer: Arc<Mutex<Box<dyn SerialPort>>>,
    events: Receiver<LinkEvent>,
    stop: Arc<AtomicBool>,
    reader: Option<JoinHandle<()>>,
}

impl SerialLink {
    pub fn open(port: &str) -> Result<Self, String> {
        let port = serialport::new(port, 115_200)
            .timeout(Duration::from_millis(50))
            .open()
            .map_err(|error| error.to_string())?;
        let mut reader = port.try_clone().map_err(|error| error.to_string())?;
        let writer = Arc::new(Mutex::new(port));
        let stop = Arc::new(AtomicBool::new(false));
        let (tx, rx) = mpsc::channel();
        let reader_stop = Arc::clone(&stop);
        let handle = thread::Builder::new()
            .name("can-bus-serial".into())
            .spawn(move || {
                let mut pending: Vec<u8> = Vec::new();
                let mut buffer = [0u8; 4096];
                loop {
                    if reader_stop.load(Ordering::Relaxed) {
                        break;
                    }
                    match reader.read(&mut buffer) {
                        Ok(0) => break,
                        Ok(count) => {
                            pending.extend_from_slice(&buffer[..count]);
                            while let Some(position) =
                                pending.iter().position(|byte| *byte == b'\n')
                            {
                                let line: Vec<u8> = pending.drain(..=position).collect();
                                let text = String::from_utf8_lossy(&line);
                                let text = text.trim_end_matches(['\r', '\n']).to_string();
                                if !text.is_empty() && tx.send(LinkEvent::Line(text)).is_err() {
                                    return;
                                }
                            }
                            if pending.len() > 16_384 {
                                pending.clear();
                            }
                        }
                        Err(error) if error.kind() == ErrorKind::TimedOut => continue,
                        Err(error) if error.kind() == ErrorKind::WouldBlock => continue,
                        Err(error) => {
                            let _ = tx.send(LinkEvent::Error(error.to_string()));
                            break;
                        }
                    }
                }
                let _ = tx.send(LinkEvent::Closed);
            })
            .map_err(|error| error.to_string())?;
        Ok(Self {
            writer,
            events: rx,
            stop,
            reader: Some(handle),
        })
    }

    pub fn send(&self, line: &str) -> Result<(), String> {
        let mut writer = self.writer.lock().map_err(|error| error.to_string())?;
        writer
            .write_all(line.as_bytes())
            .and_then(|()| writer.write_all(b"\n"))
            .and_then(|()| writer.flush())
            .map_err(|error| error.to_string())
    }

    pub fn try_recv(&self) -> Option<LinkEvent> {
        match self.events.try_recv() {
            Ok(event) => Some(event),
            Err(TryRecvError::Empty) | Err(TryRecvError::Disconnected) => None,
        }
    }
}

impl Drop for SerialLink {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(handle) = self.reader.take() {
            let _ = handle.join();
        }
    }
}

/// The USB identity the DM-MC-02 firmware presents. Keep this in step with `device_config` in
/// `firmware/src/main.rs`.
pub const BOARD_VID: u16 = 0xC0DE;
pub const BOARD_PID: u16 = 0xCAFE;

pub fn list_ports() -> Vec<String> {
    let mut ports: Vec<String> = serialport::available_ports()
        .unwrap_or_default()
        .into_iter()
        .map(|port| port.port_name)
        .collect();
    ports.sort();
    ports
}

/// The first USB CDC port whose VID/PID is the test board's, if one is present.
pub fn board_port() -> Option<String> {
    serialport::available_ports()
        .ok()?
        .into_iter()
        .find_map(|port| match port.port_type {
            SerialPortType::UsbPort(info) if info.vid == BOARD_VID && info.pid == BOARD_PID => {
                Some(port.port_name)
            }
            _ => None,
        })
}
