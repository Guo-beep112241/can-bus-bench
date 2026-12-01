//! The serial test console: a motor list, the live bus counters, a speed plot and a CSV log. It
//! speaks the firmware's text protocol and knows the motor catalogue through `can-bus-core`.

mod model;
mod serial;
mod theme;

use can_bus_core::Bus;
use can_bus_core::catalog::{ControlMode, Family, Model};
use can_bus_core::protocol::custom::{CustomSpec, Endian, FieldKind, FieldType, Quantity};
use eframe::egui::{self, RichText};
use egui_plot::{Legend, Line, LineStyle, Plot};
use model::{
    CsvLog, History, MotorEntry, MotorSample, Profile, Sample, bytes_hex, endian_label,
    field_kind_label, field_type_label, quantity_label,
};
use serial::{LinkEvent, SerialLink, list_ports};
use std::collections::VecDeque;
use std::path::PathBuf;
use std::time::{Duration, Instant};

#[derive(Clone)]
struct CustomEditor {
    index: usize,
    spec: CustomSpec,
    enable_hex: String,
    disable_hex: String,
    error: Option<String>,
}

struct GuiApp {
    ports: Vec<String>,
    port: String,
    link: Option<SerialLink>,
    status: String,
    theme: egui::ThemePreference,
    log_open: bool,
    logs: VecDeque<String>,
    motors: Vec<MotorEntry>,
    selected: Option<usize>,
    closed_loop: bool,
    target_all: f32,
    open_all: f32,
    running: bool,
    latest: Option<Sample>,
    history: History,
    csv: Option<CsvLog>,
    csv_path: Option<PathBuf>,
    show_motors: bool,
    custom: Option<CustomEditor>,
    profile_name: String,
    config_dirty: bool,
    mismatch_warned: bool,
    demo: bool,
    demo_start: Instant,
    demo_last: Instant,
    started_at: Instant,
}

impl GuiApp {
    fn new(cc: &eframe::CreationContext<'_>, demo: bool, setup: bool) -> Self {
        theme::install(&cc.egui_ctx);

        let ports = list_ports();
        let port = preferred_port(&ports);
        let mut app = Self {
            ports,
            port,
            link: None,
            status: if demo {
                "demo".into()
            } else {
                "disconnected".into()
            },
            theme: egui::ThemePreference::System,
            log_open: true,
            logs: VecDeque::new(),
            motors: Vec::new(),
            selected: None,
            closed_loop: true,
            target_all: 100.0,
            open_all: 0.0,
            running: false,
            latest: None,
            history: History::default(),
            csv: None,
            csv_path: None,
            show_motors: setup,
            custom: None,
            profile_name: "default".into(),
            config_dirty: !demo,
            mismatch_warned: false,
            demo,
            demo_start: Instant::now(),
            demo_last: Instant::now(),
            started_at: Instant::now(),
        };
        if demo {
            app.load_demo_motors();
            app.log("demo mode: no serial port is opened");
        } else {
            app.log("Connect the board's USB-C port, pick its usbmodem/COM port, then Connect.");
            app.log("Add motors under Motors, apply once, then START.");
        }
        app
    }

    fn load_demo_motors(&mut self) {
        let mut gm = MotorEntry::new(Model::Gm6020, 1);
        gm.target = 100.0;
        let mut m3508 = MotorEntry::new(Model::DjiM3508, 2);
        m3508.target = 150.0;
        let mut dm = MotorEntry::new(Model::Dm4310, 3);
        dm.mode = ControlMode::Mit;
        dm.master_id = 4;
        dm.target = 120.0;
        let mut lk = MotorEntry::new(Model::LkMg4010, 5);
        lk.mode = ControlMode::Speed;
        lk.target = 200.0;
        self.motors = vec![gm, m3508, dm, lk];
        self.selected = Some(0);
        self.config_dirty = false;
        self.history.resize(self.motors.len());
    }

    fn log(&mut self, text: impl Into<String>) {
        let elapsed = self.started_at.elapsed().as_secs_f32();
        self.logs
            .push_back(format!("[{elapsed:7.1}] {}", text.into()));
        while self.logs.len() > 600 {
            self.logs.pop_front();
        }
    }

    fn refresh_ports(&mut self) {
        self.ports = list_ports();
        if !self.ports.contains(&self.port) {
            self.port = preferred_port(&self.ports);
        }
    }

    fn connect(&mut self) {
        if self.demo {
            self.status = "demo".into();
            return;
        }
        if self.port.is_empty() {
            self.log("no serial port: plug in the board's USB-C data port");
            return;
        }
        match SerialLink::open(&self.port) {
            Ok(link) => {
                self.link = Some(link);
                self.status = "connected".into();
                self.csv = None;
                self.csv_path = None;
                self.mismatch_warned = false;
                self.log(format!("opened {}", self.port));
                self.send("CAPS");
                self.send("STATUS");
                // A previous session may have left the board running; STOP first, then replace
                // the motor list.
                self.send("STOP");
                self.apply_config(true);
            }
            Err(error) => {
                self.status = "open failed".into();
                self.log(format!("open failed: {error}"));
            }
        }
    }

    fn disconnect(&mut self) {
        if self.link.is_some() && self.running {
            self.send("STOP");
        }
        self.link = None;
        self.running = false;
        self.status = "disconnected".into();
        self.csv = None;
        self.csv_path = None;
        self.log("serial port closed");
    }

    fn toggle_connection(&mut self) {
        if self.link.is_some() {
            self.disconnect();
        } else {
            self.connect();
        }
    }

    fn send(&mut self, line: &str) {
        if self.demo {
            self.log(format!("demo> {line}"));
            return;
        }
        let result = self.link.as_ref().map(|link| link.send(line));
        match result {
            Some(Ok(())) => {}
            Some(Err(error)) => self.log(format!("write failed: {error}")),
            None => self.log(format!("not connected: {line}")),
        }
    }

    fn send_runtime(&mut self) {
        let mut lines = Vec::with_capacity(self.motors.len() * 4 + 1);
        for (index, entry) in self.motors.iter().enumerate() {
            lines.push(format!("TARGET {index} {:.1}", entry.target));
            lines.push(format!("OPEN {index} {:.3}", entry.open));
            lines.push(format!(
                "PID {index} {:.5} {:.5} {:.5}",
                entry.kp, entry.ki, entry.kd
            ));
            lines.push(format!(
                "MIT {index} {:.3} {:.3}",
                entry.mit_kp, entry.mit_kd
            ));
        }
        if self.closed_loop {
            lines.push("LOOP CLOSED".into());
        } else {
            lines.push(format!("LOOP OPEN {:.3}", self.open_all));
        }
        for line in lines {
            self.send(&line);
        }
    }

    fn apply_config(&mut self, quiet: bool) {
        if self.running {
            self.log("stop before applying a new motor list");
            return;
        }
        if let Err(error) = model::validate_entries(&self.motors) {
            self.log(format!("configuration rejected: {error}"));
            return;
        }
        if self.link.is_none() {
            self.config_dirty = true;
            if !quiet {
                self.log("not connected; the motor list is kept for the next Connect");
            }
            return;
        }
        self.send("CFG CLEAR");
        let lines: Vec<String> = self.motors.iter().map(MotorEntry::wire_line).collect();
        for line in lines {
            self.send(&line);
        }
        self.send("CFG END");
        self.config_dirty = false;
        self.mismatch_warned = false;
        self.send_runtime();
        if !quiet {
            self.log(format!("sent {} motor(s)", self.motors.len()));
        }
    }

    fn start(&mut self) {
        if self.motors.is_empty() {
            self.log("add at least one motor");
            return;
        }
        if let Err(error) = model::validate_entries(&self.motors) {
            self.log(format!("configuration rejected: {error}"));
            return;
        }
        if self.config_dirty {
            self.apply_config(true);
            if self.config_dirty {
                return;
            }
        }
        self.send_runtime();
        self.send("START");
    }

    fn stop(&mut self) {
        self.send("STOP");
    }

    fn zero(&mut self) {
        self.send("ZERO");
    }

    fn clear_stats(&mut self) {
        self.send("CLEAR");
    }

    fn open_csv(&mut self, count: usize) {
        match CsvLog::new(count) {
            Ok((csv, path)) => {
                self.csv = Some(csv);
                self.log(format!("logging to {}", path.display()));
                self.csv_path = Some(path);
            }
            Err(error) => self.log(format!("CSV open failed: {error}")),
        }
    }

    fn poll_serial(&mut self) {
        let mut events = Vec::new();
        if let Some(link) = &self.link {
            while let Some(event) = link.try_recv() {
                events.push(event);
            }
        }
        if events.is_empty() {
            return;
        }
        let mut closed = false;
        for event in events {
            match event {
                LinkEvent::Line(line) => self.handle_line(&line),
                LinkEvent::Closed => {
                    closed = true;
                    self.log("the board closed the serial port");
                }
                LinkEvent::Error(error) => {
                    closed = true;
                    self.log(format!("serial error: {error}"));
                }
            }
        }
        if closed {
            self.link = None;
            self.running = false;
            self.status = "disconnected".into();
            self.csv = None;
        }
    }

    fn handle_line(&mut self, line: &str) {
        if line.starts_with("$S,") {
            match Sample::parse(line) {
                Ok(sample) => self.on_sample(sample),
                Err(error) => self.log(format!("bad telemetry: {error}")),
            }
            return;
        }
        self.log(line);
        if line.starts_with("$R,cfg,") {
            self.config_dirty = false;
        }
    }

    fn on_sample(&mut self, sample: Sample) {
        self.running = sample.running;
        if sample.motors.len() != self.motors.len() && !self.mismatch_warned {
            self.mismatch_warned = true;
            self.log(format!(
                "firmware reports {} motor(s), the list has {}; apply the motor list again",
                sample.motors.len(),
                self.motors.len()
            ));
        }
        if self.csv.is_none() {
            self.open_csv(sample.count);
        }
        let csv_error = self.csv.as_mut().and_then(|csv| csv.write(&sample).err());
        if let Some(error) = csv_error {
            self.log(format!("CSV write failed: {error}"));
            self.csv = None;
        }
        self.history.push(&sample);
        self.latest = Some(sample);
    }

    fn tick_demo(&mut self) {
        if self.demo_last.elapsed() < Duration::from_millis(20) {
            return;
        }
        self.demo_last = Instant::now();
        let t_ms = self.demo_start.elapsed().as_millis() as u64;
        let count = self.motors.len();
        if count == 0 {
            return;
        }
        let t = t_ms as f32 / 1000.0;
        let mut sample = Sample {
            bus: Bus::Can1,
            seq: t_ms / 20,
            t_ms,
            config_version: 1,
            count,
            running: true,
            load: 640,
            attempt: 655,
            tx_ok: count as u32,
            tx_fail: 0,
            rx: count as u32 * 10,
            budget: 0,
            dt_max_us: 1040,
            work_max_us: 210,
            overruns: 0,
            total_loss: 3,
            telemetry_drop: 0,
            total_lost: 2,
            total_expected: 6000,
            tec: 0,
            rec: 0,
            lec: 0,
            bus_off: false,
            error_passive: false,
            error_warning: false,
            motors: Vec::with_capacity(count),
        };
        for (index, entry) in self.motors.iter().enumerate() {
            let phase = index as f32 * 0.7;
            let actual = entry.target + (t * 2.0 + phase).sin() * 8.0;
            sample.motors.push(MotorSample {
                target: entry.target,
                actual,
                current: 0.8 + (t + phase).cos() * 0.2,
                torque: 0.4 + (t * 0.5 + phase).sin() * 0.1,
                temp: 35 + index as i16,
                age: 2,
                loss: (index as u16 * 2) % 7,
                accuracy: 980,
                mae: 2.2,
                state: 1,
            });
        }
        self.running = true;
        self.history.push(&sample);
        self.latest = Some(sample);
    }

    fn save_profile(&mut self) {
        let name = safe_name(&self.profile_name);
        if name.is_empty() {
            self.log("profile name is empty");
            return;
        }
        let profile = Profile::capture(
            &self.motors,
            self.closed_loop,
            self.target_all,
            self.open_all,
        );
        let path = PathBuf::from("profiles").join(format!("{name}.json"));
        if let Err(error) = std::fs::create_dir_all("profiles") {
            self.log(format!("profile directory failed: {error}"));
            return;
        }
        match serde_json::to_string_pretty(&profile)
            .map_err(|error| error.to_string())
            .and_then(|text| std::fs::write(&path, text).map_err(|error| error.to_string()))
        {
            Ok(()) => self.log(format!("saved {}", path.display())),
            Err(error) => self.log(format!("save failed: {error}")),
        }
    }

    fn load_profile(&mut self) {
        let name = safe_name(&self.profile_name);
        let path = PathBuf::from("profiles").join(format!("{name}.json"));
        let result = std::fs::read_to_string(&path)
            .map_err(|error| error.to_string())
            .and_then(|text| {
                serde_json::from_str::<Profile>(&text).map_err(|error| error.to_string())
            });
        match result {
            Ok(profile) => {
                if profile.version != 1 {
                    self.log(format!(
                        "profile version {} is not supported",
                        profile.version
                    ));
                    return;
                }
                match profile.to_entries() {
                    Ok(entries) => {
                        self.motors = entries;
                        self.selected = if self.motors.is_empty() {
                            None
                        } else {
                            Some(0)
                        };
                        self.closed_loop = profile.closed_loop;
                        self.target_all = profile.target_all;
                        self.open_all = profile.open_all;
                        self.history.clear();
                        self.history.resize(self.motors.len());
                        self.config_dirty = true;
                        self.log(format!(
                            "loaded {} ({} motor(s))",
                            path.display(),
                            self.motors.len()
                        ));
                    }
                    Err(error) => self.log(format!("load failed: {error}")),
                }
            }
            Err(error) => self.log(format!("load failed: {error}")),
        }
    }

    fn connection_ui(&mut self, ui: &mut egui::Ui) {
        theme::card(ui, |ui| {
            ui.horizontal(|ui| {
                theme::title_label(ui, "USB CDC connection");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    theme::theme_selector(ui, &mut self.theme);
                });
            });
            ui.add_space(6.0);
            let palette = theme::Palette::of(ui.visuals());
            ui.horizontal_wrapped(|ui| {
                ui.label("Port");
                let previous = self.port.clone();
                egui::ComboBox::from_id_salt("port")
                    .selected_text(if self.port.is_empty() {
                        "no port"
                    } else {
                        &self.port
                    })
                    .width(260.0)
                    .show_ui(ui, |ui| {
                        for port in &self.ports {
                            ui.selectable_value(&mut self.port, port.clone(), port);
                        }
                    });
                if previous != self.port {
                    self.log(format!("port {}", self.port));
                }
                if ui.button("Refresh").clicked() {
                    self.refresh_ports();
                }
                let label = if self.link.is_some() {
                    "Disconnect"
                } else {
                    "Connect"
                };
                if ui.button(label).clicked() {
                    self.toggle_connection();
                }
                let color = if self.link.is_some() {
                    palette.success
                } else {
                    palette.muted_text
                };
                ui.colored_label(color, &self.status);
                if self.demo {
                    ui.colored_label(palette.warning, "DEMO");
                }
                ui.label(
                    RichText::new("The board's USB-C port is the link.").color(palette.muted_text),
                );
            });
        });
    }

    fn controls_ui(&mut self, ui: &mut egui::Ui) {
        theme::section(ui, "Test control", |ui| {
            let palette = theme::Palette::of(ui.visuals());
            ui.horizontal_wrapped(|ui| {
                let mut closed = self.closed_loop;
                if ui.checkbox(&mut closed, "Closed loop").changed() {
                    self.closed_loop = closed;
                    if self.closed_loop {
                        self.send("LOOP CLOSED");
                    } else {
                        self.send(&format!("LOOP OPEN {:.3}", self.open_all));
                    }
                }
                ui.label("Target all");
                ui.add(
                    egui::DragValue::new(&mut self.target_all)
                        .speed(1.0)
                        .range(-2000.0..=2000.0),
                );
                ui.label("rpm");
                ui.label("Open all");
                ui.add(
                    egui::DragValue::new(&mut self.open_all)
                        .speed(0.01)
                        .range(-30.0..=30.0),
                );
                if ui.button("Apply to all").clicked() {
                    for entry in &mut self.motors {
                        entry.target = self.target_all;
                        entry.open = self.open_all;
                    }
                    let lines: Vec<String> = self
                        .motors
                        .iter()
                        .enumerate()
                        .flat_map(|(index, entry)| {
                            [
                                format!("TARGET {index} {:.1}", entry.target),
                                format!("OPEN {index} {:.3}", entry.open),
                            ]
                        })
                        .collect();
                    for line in lines {
                        self.send(&line);
                    }
                }
                ui.separator();
                if ui.button("START").clicked() {
                    self.start();
                }
                if ui.button("STOP").clicked() {
                    self.stop();
                }
                if ui.button("ZERO").clicked() {
                    self.zero();
                }
                if ui.button("Clear stats").clicked() {
                    self.clear_stats();
                }
                if ui.button("Motors...").clicked() {
                    self.show_motors = true;
                }
                if self.config_dirty {
                    ui.colored_label(palette.warning, "motor list changed; open Motors and Apply");
                }
            });
        });
    }

    fn metrics_ui(&mut self, ui: &mut egui::Ui) {
        theme::section(ui, "Live metrics", |ui| {
            let sample = self.latest.clone().unwrap_or_default();
            let heard = if sample.running {
                let period = if sample.count > 16 { 20 } else { 10 };
                sample.rx / period
            } else {
                0
            };
            let values = [
                ("Bus load", format!("{:.1} %", sample.load as f32 / 10.0)),
                (
                    "Attempted",
                    format!("{:.1} %", sample.attempt as f32 / 10.0),
                ),
                ("TX reject", sample.tx_fail.to_string()),
                (
                    "Session loss",
                    format!("{:.3} %", sample.total_loss as f32 / 10.0),
                ),
                ("RX budget", sample.budget.to_string()),
                ("Max period", format!("{} us", sample.dt_max_us)),
                ("Max work", format!("{} us", sample.work_max_us)),
                ("Overruns", sample.overruns.to_string()),
                ("Telemetry drops", sample.telemetry_drop.to_string()),
                ("Lost frames", sample.total_lost.to_string()),
                ("Expected", sample.total_expected.to_string()),
                ("TEC", sample.tec.to_string()),
                ("REC", sample.rec.to_string()),
                ("LEC", sample.lec.to_string()),
                (
                    "Bus off",
                    if sample.bus_off { "YES" } else { "no" }.to_string(),
                ),
                (
                    "Error passive",
                    if sample.error_passive { "YES" } else { "no" }.to_string(),
                ),
                (
                    "Error warning",
                    if sample.error_warning { "YES" } else { "no" }.to_string(),
                ),
                ("RX frames/window", sample.rx.to_string()),
                ("Motors heard", heard.to_string()),
                ("Configured", sample.count.to_string()),
                (
                    "Running",
                    if sample.running { "yes" } else { "no" }.to_string(),
                ),
                (
                    "Loop",
                    if self.closed_loop { "CLOSED" } else { "OPEN" }.to_string(),
                ),
                ("Config", format!("v{}", sample.config_version)),
                (
                    "Open all",
                    format!(
                        "{:.2} {}",
                        self.open_all,
                        if self.closed_loop { "" } else { "output" }
                    ),
                ),
            ];
            let palette = theme::Palette::of(ui.visuals());
            let columns = if ui.available_width() >= 1100.0 { 6 } else { 4 };
            egui::Grid::new(("metrics", columns))
                .num_columns(columns * 2)
                .spacing([18.0, 4.0])
                .show(ui, |ui| {
                    for (index, (label, value)) in values.iter().enumerate() {
                        ui.label(RichText::new(*label).size(11.0).color(palette.muted_text));
                        let color = if (*label == "Bus off" || *label == "Error passive")
                            && value.starts_with("YES")
                        {
                            palette.error
                        } else {
                            palette.primary_text
                        };
                        ui.label(RichText::new(value).monospace().size(11.0).color(color));
                        if (index + 1).is_multiple_of(columns) {
                            ui.end_row();
                        }
                    }
                    if !values.len().is_multiple_of(columns) {
                        ui.end_row();
                    }
                });
        });
    }

    fn plot_ui(&mut self, ui: &mut egui::Ui) {
        theme::section(ui, "Speed (last 30 s)", |ui| {
            let palette = theme::Palette::of(ui.visuals());
            ui.label(
                RichText::new("one line per motor; dashed line is the first motor's target")
                    .color(palette.muted_text),
            );
            let height = ui.available_height().max(180.0);
            Plot::new("speed")
                .legend(Legend::default())
                .height(height)
                .show(ui, |plot_ui| {
                    for (index, series) in self.history.motors.iter().enumerate() {
                        if series.len() < 2 {
                            continue;
                        }
                        let name = self
                            .motors
                            .get(index)
                            .map(|entry| format!("m{} {}", index + 1, entry.model.info().key))
                            .unwrap_or_else(|| format!("m{}", index + 1));
                        let stride = (series.len() / 1_000).max(1);
                        let points: Vec<[f64; 2]> =
                            series.iter().step_by(stride).copied().collect();
                        plot_ui.line(
                            Line::new(name, points)
                                .color(palette.series[index % palette.series.len()])
                                .width(1.5),
                        );
                    }
                    if self.history.target.len() > 1 {
                        let stride = (self.history.target.len() / 1_000).max(1);
                        let points: Vec<[f64; 2]> = self
                            .history
                            .target
                            .iter()
                            .step_by(stride)
                            .copied()
                            .collect();
                        plot_ui.line(
                            Line::new("target", points)
                                .color(palette.target_line)
                                .style(LineStyle::dashed_dense())
                                .width(1.0),
                        );
                    }
                });
        });
    }

    fn table_ui(&mut self, ui: &mut egui::Ui) {
        theme::section(ui, "Motors", |ui| {
            let palette = theme::Palette::of(ui.visuals());
            ui.set_min_height(ui.available_height());
            let sample = self.latest.clone().unwrap_or_default();
            egui::ScrollArea::both()
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    egui::Grid::new("motor_table")
                        .num_columns(10)
                        .striped(true)
                        .spacing([5.0, 2.0])
                        .show(ui, |ui| {
                            for heading in [
                                "#", "Model", "Target", "Actual", "Error", "I", "C", "Age", "Loss",
                                "Acc",
                            ] {
                                ui.label(
                                    RichText::new(heading)
                                        .strong()
                                        .size(10.0)
                                        .color(palette.primary_text),
                                );
                            }
                            ui.end_row();
                            for (index, entry) in self.motors.iter().enumerate() {
                                let motor = sample.motors.get(index).copied().unwrap_or_default();
                                let text = |value: String| {
                                    RichText::new(value)
                                        .monospace()
                                        .size(10.0)
                                        .color(palette.secondary_text)
                                };
                                ui.label(text(format!("{}", index + 1)));
                                ui.label(text(entry.model.info().key.to_string()));
                                ui.label(text(format!("{:.1}", motor.target)));
                                ui.label(text(format!("{:.1}", motor.actual)));
                                let error = motor.target - motor.actual;
                                ui.label(text(format!("{error:+.1}")));
                                ui.label(text(format!("{:.2}", motor.current)));
                                ui.label(text(format!("{}", motor.temp)));
                                let age = if sample.running && motor.age != u16::MAX {
                                    format!("{}", motor.age)
                                } else {
                                    "--".into()
                                };
                                let age_color = if motor.age > 50 {
                                    palette.warning
                                } else {
                                    palette.secondary_text
                                };
                                ui.label(text(age).color(age_color));
                                let loss = motor.loss as f32 / 10.0;
                                ui.label(text(format!("{loss:.1} %")).color(if loss > 0.0 {
                                    palette.warning
                                } else {
                                    palette.secondary_text
                                }));
                                ui.label(text(format!("{:.0} %", motor.accuracy as f32 / 10.0)));
                                ui.end_row();
                            }
                        });
                });
        });
    }

    fn log_ui(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical()
            .stick_to_bottom(true)
            .show(ui, |ui| {
                for line in &self.logs {
                    ui.monospace(line);
                }
            });
    }

    fn log_panel_ui(&mut self, ui: &mut egui::Ui, expanded: bool) -> bool {
        let palette = theme::Palette::of(ui.visuals());
        let mut toggled = false;
        ui.horizontal(|ui| {
            if ui
                .button(if expanded { "Collapse" } else { "Expand" })
                .clicked()
            {
                toggled = true;
            }
            ui.label(
                RichText::new("Board messages")
                    .strong()
                    .color(palette.primary_text),
            );
            if let Some(path) = &self.csv_path {
                let text = format!("CSV: {}", path.display());
                ui.add(
                    egui::Label::new(
                        RichText::new(text.clone())
                            .size(11.0)
                            .color(palette.muted_text),
                    )
                    .truncate(),
                )
                .on_hover_text(text);
            }
        });
        if expanded {
            ui.separator();
            self.log_ui(ui);
        }
        toggled
    }

    fn motors_window(&mut self, ctx: &egui::Context) {
        if !self.show_motors {
            return;
        }
        let mut open = true;
        egui::Window::new("Motor setup")
            .open(&mut open)
            .default_width(980.0)
            .resizable(true)
            .show(ctx, |ui| self.motors_ui(ui));
        self.show_motors = open;
    }

    fn motors_ui(&mut self, ui: &mut egui::Ui) {
        let palette = theme::Palette::of(ui.visuals());
        ui.horizontal_wrapped(|ui| {
            if ui.button("Add").clicked() {
                let id = next_id(&self.motors);
                self.motors.push(MotorEntry::new(Model::Gm6020, id));
                self.selected = Some(self.motors.len() - 1);
                self.config_dirty = true;
            }
            if ui.button("Duplicate").clicked()
                && let Some(index) = self.selected
                && let Some(entry) = self.motors.get(index).cloned()
            {
                let mut copy = entry;
                copy.can_id = next_id(&self.motors);
                self.motors.push(copy);
                self.selected = Some(self.motors.len() - 1);
                self.config_dirty = true;
            }
            if ui.button("Remove").clicked()
                && let Some(index) = self.selected
            {
                self.motors.remove(index);
                self.selected = if self.motors.is_empty() {
                    None
                } else {
                    Some(index.min(self.motors.len() - 1))
                };
                self.config_dirty = true;
            }
            ui.separator();
            if ui.button("Apply config").clicked() {
                self.apply_config(false);
            }
            if self.running && !self.demo {
                ui.colored_label(palette.warning, "Stop before applying.");
            }
            ui.separator();
            ui.label("Profile");
            ui.add(egui::TextEdit::singleline(&mut self.profile_name).desired_width(120.0));
            if ui.button("Save").clicked() {
                self.save_profile();
            }
            if ui.button("Load").clicked() {
                self.load_profile();
            }
        });
        ui.separator();

        let mut remove = None;
        let mut select = None;
        let mut open_custom = None;
        let mut changed = false;
        egui::ScrollArea::vertical()
            .max_height(360.0)
            .show(ui, |ui| {
                egui::Grid::new("motor_setup")
                    .num_columns(8)
                    .striped(true)
                    .spacing([8.0, 4.0])
                    .show(ui, |ui| {
                        for heading in ["#", "CAN ID", "Model", "Mode", "Target", "Open", "", ""] {
                            ui.strong(heading);
                        }
                        ui.end_row();
                        for (index, entry) in self.motors.iter_mut().enumerate() {
                            if ui
                                .selectable_label(
                                    self.selected == Some(index),
                                    format!("{}", index + 1),
                                )
                                .clicked()
                            {
                                select = Some(index);
                            }
                            ui.add(
                                egui::DragValue::new(&mut entry.can_id)
                                    .speed(1.0)
                                    .range(1..=2047),
                            );
                            let mut model = entry.model;
                            egui::ComboBox::from_id_salt(("model", index))
                                .selected_text(model.info().label)
                                .width(150.0)
                                .show_ui(ui, |ui| {
                                    for candidate in Model::ALL {
                                        ui.selectable_value(
                                            &mut model,
                                            *candidate,
                                            candidate.info().label,
                                        );
                                    }
                                });
                            if model != entry.model {
                                entry.set_model(model);
                                changed = true;
                            }
                            let mut mode = entry.mode;
                            egui::ComboBox::from_id_salt(("mode", index))
                                .selected_text(mode.label())
                                .width(170.0)
                                .show_ui(ui, |ui| {
                                    for candidate in entry.model.info().modes {
                                        ui.selectable_value(
                                            &mut mode,
                                            *candidate,
                                            candidate.label(),
                                        );
                                    }
                                });
                            if mode != entry.mode {
                                entry.set_mode(mode);
                                changed = true;
                            }
                            ui.add(
                                egui::DragValue::new(&mut entry.target)
                                    .speed(1.0)
                                    .range(-2000.0..=2000.0),
                            );
                            ui.add(
                                egui::DragValue::new(&mut entry.open)
                                    .speed(0.01)
                                    .range(-30.0..=30.0),
                            );
                            if entry.model == Model::Custom {
                                if ui.button("Protocol").clicked() {
                                    open_custom = Some(index);
                                }
                            } else {
                                ui.label("");
                            }
                            if ui.button("Remove").clicked() {
                                remove = Some(index);
                            }
                            ui.end_row();
                        }
                    });
            });
        if let Some(index) = remove {
            self.motors.remove(index);
            self.selected = if self.motors.is_empty() {
                None
            } else {
                Some(index.min(self.motors.len() - 1))
            };
            self.config_dirty = true;
        }
        if let Some(index) = select {
            self.selected = Some(index);
        }
        if let Some(index) = open_custom {
            self.open_custom_editor(index);
        }
        if changed {
            self.config_dirty = true;
        }

        ui.separator();
        if let Some(index) = self.selected {
            if let Some(entry) = self.motors.get_mut(index) {
                ui.strong(format!(
                    "Motor {}: {} / {} ({})",
                    index + 1,
                    entry.model.info().label,
                    entry.mode.label(),
                    entry.unit()
                ));
                egui::Grid::new("advanced")
                    .num_columns(4)
                    .spacing([12.0, 4.0])
                    .show(ui, |ui| {
                        ui.label("Output limit");
                        ui.add(
                            egui::DragValue::new(&mut entry.limit)
                                .speed(0.01)
                                .range(0.0..=1000.0),
                        );
                        ui.label("PID kp ki kd");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut entry.kp).speed(0.0001));
                            ui.add(egui::DragValue::new(&mut entry.ki).speed(0.0001));
                            ui.add(egui::DragValue::new(&mut entry.kd).speed(0.0001));
                        });
                        ui.end_row();
                        if entry.mode == ControlMode::Mit {
                            ui.label("MIT kp kd");
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut entry.mit_kp).speed(0.1));
                                ui.add(egui::DragValue::new(&mut entry.mit_kd).speed(0.01));
                            });
                        } else {
                            ui.label("PID kd");
                            ui.add(egui::DragValue::new(&mut entry.kd).speed(0.0001));
                        }
                        if entry.model.info().family == Family::Dm {
                            ui.label("DM p/v/t max");
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut entry.p_max).speed(0.01));
                                ui.add(egui::DragValue::new(&mut entry.v_max).speed(0.1));
                                ui.add(egui::DragValue::new(&mut entry.t_max).speed(0.1));
                            });
                        } else {
                            ui.label("Open output");
                            ui.add(egui::DragValue::new(&mut entry.open).speed(0.01));
                        }
                        ui.end_row();
                        if entry.model.info().family == Family::Dm {
                            ui.label("Master ID");
                            ui.add(
                                egui::DragValue::new(&mut entry.master_id)
                                    .speed(1.0)
                                    .range(0..=0x7FF),
                            );
                            ui.label("Open output");
                            ui.add(egui::DragValue::new(&mut entry.open).speed(0.01));
                            ui.end_row();
                        }
                    });
            }
        } else {
            ui.label("Select a motor to edit its limits and gains.");
        }
    }

    fn open_custom_editor(&mut self, index: usize) {
        let Some(entry) = self.motors.get(index) else {
            return;
        };
        let spec = entry.custom;
        let enable_hex = if spec.enable.len == 0 {
            String::new()
        } else {
            bytes_hex(&spec.enable.bytes[..usize::from(spec.enable.len)])
        };
        let disable_hex = if spec.disable.len == 0 {
            String::new()
        } else {
            bytes_hex(&spec.disable.bytes[..usize::from(spec.disable.len)])
        };
        self.custom = Some(CustomEditor {
            index,
            spec,
            enable_hex,
            disable_hex,
            error: None,
        });
    }

    fn custom_window(&mut self, ctx: &egui::Context) {
        let Some(mut editor) = self.custom.take() else {
            return;
        };
        let mut open = true;
        let mut apply = false;
        egui::Window::new("Custom CAN protocol")
            .open(&mut open)
            .default_width(620.0)
            .resizable(true)
            .show(ctx, |ui| {
                let palette = theme::Palette::of(ui.visuals());
                ui.label(
                    "One command value and up to four feedback fields. Offsets are bytes in the \
                     8-byte frame; physical = raw * scale + bias.",
                );
                egui::Grid::new("custom_head")
                    .num_columns(4)
                    .spacing([10.0, 4.0])
                    .show(ui, |ui| {
                        ui.label("Command ID");
                        ui.add(egui::DragValue::new(&mut editor.spec.command_id).range(0..=0x7FF));
                        ui.label("Feedback ID");
                        ui.add(egui::DragValue::new(&mut editor.spec.feedback_id).range(0..=0x7FF));
                        ui.end_row();
                        ui.label("Command bytes");
                        ui.add(egui::DragValue::new(&mut editor.spec.command_len).range(1..=8));
                        ui.label("Command quantity");
                        quantity_combo(ui, "quantity", &mut editor.spec.quantity);
                        ui.end_row();
                    });
                ui.separator();
                ui.strong("Command value");
                field_editor(ui, "value", &mut editor.spec.value);
                ui.separator();
                ui.horizontal(|ui| {
                    ui.strong("Feedback fields");
                    ui.add(egui::DragValue::new(&mut editor.spec.feedback_count).range(0..=4));
                });
                for index in 0..usize::from(editor.spec.feedback_count) {
                    ui.horizontal(|ui| {
                        ui.label(format!("{}", index + 1));
                        let mut field = editor.spec.feedback[index];
                        field_editor(ui, &format!("feedback{index}"), &mut field);
                        editor.spec.feedback[index] = field;
                    });
                }
                ui.separator();
                ui.horizontal(|ui| {
                    ui.label("Enable hex");
                    ui.add(
                        egui::TextEdit::singleline(&mut editor.enable_hex)
                            .desired_width(260.0)
                            .hint_text("optional 8-byte frame"),
                    );
                });
                ui.horizontal(|ui| {
                    ui.label("Disable hex");
                    ui.add(
                        egui::TextEdit::singleline(&mut editor.disable_hex)
                            .desired_width(260.0)
                            .hint_text("optional 8-byte frame"),
                    );
                });
                if let Some(error) = &editor.error {
                    ui.colored_label(palette.error, error);
                }
                if ui.button("Apply protocol").clicked() {
                    apply = true;
                }
            });
        if apply {
            match apply_custom_frames(&mut editor) {
                Ok(()) => {
                    if let Some(entry) = self.motors.get_mut(editor.index) {
                        entry.custom = editor.spec;
                        self.config_dirty = true;
                        self.log(format!(
                            "custom protocol set for motor {}",
                            editor.index + 1
                        ));
                    }
                }
                Err(error) => {
                    editor.error = Some(error);
                    self.custom = Some(editor);
                }
            }
        } else if open {
            self.custom = Some(editor);
        }
    }
}

impl eframe::App for GuiApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.poll_serial();
        if self.demo {
            self.tick_demo();
        }
        self.motors_window(&ctx);
        self.custom_window(&ctx);

        let palette = theme::Palette::of(ui.visuals());
        egui::Panel::top("connection")
            .show_separator_line(false)
            .frame(theme::panel_frame(&palette, 6))
            .show(ui, |ui| self.connection_ui(ui));
        egui::Panel::top("controls")
            .show_separator_line(false)
            .frame(theme::panel_frame(&palette, 4))
            .show(ui, |ui| self.controls_ui(ui));
        egui::Panel::top("live_metrics")
            .show_separator_line(false)
            .frame(theme::panel_frame(&palette, 4))
            .show(ui, |ui| self.metrics_ui(ui));

        let mut log_open = self.log_open;
        let toggled = egui::Panel::show_switched(
            ui,
            &mut log_open,
            egui::Panel::bottom("log_collapsed")
                .exact_size(32.0)
                .frame(theme::panel_frame(&palette, 4)),
            egui::Panel::bottom("log_expanded")
                .resizable(true)
                .default_size(110.0)
                .min_size(64.0)
                .frame(theme::panel_frame(&palette, 4)),
            |ui, expanded| self.log_panel_ui(ui, expanded),
        )
        .inner;
        if toggled {
            log_open = !log_open;
        }
        self.log_open = log_open;

        let max_width = (ui.available_width() - 360.0).max(340.0);
        egui::Panel::right("live_motors")
            .resizable(true)
            .default_size(480.0)
            .min_size(340.0)
            .max_size(max_width)
            .show(ui, |ui| self.table_ui(ui));

        egui::CentralPanel::default().show(ui, |ui| self.plot_ui(ui));
        ctx.request_repaint_after(Duration::from_millis(30));
    }

    fn clear_color(&self, visuals: &egui::Visuals) -> [f32; 4] {
        visuals.panel_fill.to_normalized_gamma_f32()
    }
}

impl Drop for GuiApp {
    fn drop(&mut self) {
        if self.link.is_some() {
            self.send("STOP");
            self.link = None;
        }
    }
}

fn preferred_port(ports: &[String]) -> String {
    let preferred = ports.iter().find(|port| {
        let lower = port.to_ascii_lowercase();
        lower.contains("usbmodem")
            || lower.contains("usbserial")
            || lower.contains("ttyacm")
            || lower.starts_with("com")
    });
    preferred
        .or_else(|| ports.first())
        .cloned()
        .unwrap_or_default()
}

fn next_id(entries: &[MotorEntry]) -> u16 {
    for candidate in 1..=32 {
        if entries.iter().all(|entry| entry.can_id != candidate) {
            return candidate;
        }
    }
    1
}

fn safe_name(name: &str) -> String {
    name.chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect()
}

fn field_editor(
    ui: &mut egui::Ui,
    id: &str,
    field: &mut can_bus_core::protocol::custom::CustomField,
) {
    egui::Grid::new(format!("field_{id}"))
        .num_columns(2)
        .spacing([8.0, 2.0])
        .show(ui, |ui| {
            ui.label("kind");
            field_kind_combo(ui, &format!("{id}_kind"), &mut field.kind);
            ui.end_row();
            ui.label("offset");
            ui.add(egui::DragValue::new(&mut field.offset).range(0..=7));
            ui.end_row();
            ui.label("type");
            field_type_combo(ui, &format!("{id}_type"), &mut field.ty);
            ui.end_row();
            ui.label("endian");
            endian_combo(ui, &format!("{id}_endian"), &mut field.endian);
            ui.end_row();
            ui.label("scale");
            ui.add(egui::DragValue::new(&mut field.scale).speed(0.0001));
            ui.end_row();
            ui.label("bias");
            ui.add(egui::DragValue::new(&mut field.bias).speed(0.01));
            ui.end_row();
        });
}

fn apply_custom_frames(editor: &mut CustomEditor) -> Result<(), String> {
    editor.spec.enable = frame_bytes(&editor.enable_hex)?;
    editor.spec.disable = frame_bytes(&editor.disable_hex)?;
    editor.spec.validate().map_err(model::config_error)?;
    Ok(())
}

fn frame_bytes(text: &str) -> Result<can_bus_core::protocol::custom::FrameBytes, String> {
    let mut frame = can_bus_core::protocol::custom::FrameBytes::EMPTY;
    if text.trim().is_empty() {
        return Ok(frame);
    }
    let bytes = model::hex_decode(text).ok_or("frame is not hex")?;
    if bytes.len() > 8 {
        return Err("frame is longer than 8 bytes".into());
    }
    frame.len = bytes.len() as u8;
    frame.bytes[..bytes.len()].copy_from_slice(&bytes);
    Ok(frame)
}

fn field_kind_combo(ui: &mut egui::Ui, id: &str, value: &mut FieldKind) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(field_kind_label(*value))
        .show_ui(ui, |ui| {
            for candidate in [
                FieldKind::Speed,
                FieldKind::Current,
                FieldKind::Torque,
                FieldKind::Temperature,
                FieldKind::Position,
            ] {
                ui.selectable_value(value, candidate, field_kind_label(candidate));
            }
        });
}

fn field_type_combo(ui: &mut egui::Ui, id: &str, value: &mut FieldType) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(field_type_label(*value))
        .show_ui(ui, |ui| {
            for candidate in [
                FieldType::I8,
                FieldType::U8,
                FieldType::I16,
                FieldType::U16,
                FieldType::I32,
                FieldType::U32,
                FieldType::F32,
            ] {
                ui.selectable_value(value, candidate, field_type_label(candidate));
            }
        });
}

fn endian_combo(ui: &mut egui::Ui, id: &str, value: &mut Endian) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(endian_label(*value))
        .show_ui(ui, |ui| {
            for candidate in [Endian::Little, Endian::Big] {
                ui.selectable_value(value, candidate, endian_label(candidate));
            }
        });
}

fn quantity_combo(ui: &mut egui::Ui, id: &str, value: &mut Quantity) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(quantity_label(*value))
        .show_ui(ui, |ui| {
            for candidate in [
                Quantity::Current,
                Quantity::Voltage,
                Quantity::Torque,
                Quantity::Speed,
                Quantity::Position,
                Quantity::Power,
            ] {
                ui.selectable_value(value, candidate, quantity_label(candidate));
            }
        });
}

fn main() -> eframe::Result<()> {
    let demo = std::env::args().any(|arg| arg == "--demo");
    let setup = std::env::args().any(|arg| arg == "--setup");
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1280.0, 820.0])
            .with_min_inner_size([980.0, 680.0])
            .with_title("CAN bus test platform"),
        ..Default::default()
    };
    eframe::run_native(
        "CAN bus test platform",
        options,
        Box::new(move |cc| Ok(Box::new(GuiApp::new(cc, demo, setup)))),
    )
}
