//! The ASCII command line on the board's USB CDC port. It owns parsing and user-facing errors;
//! the test state itself lives in `can_bus_core::App`, one application per bus.

use crate::fleet::Sessions;
use can_bus_core::catalog::{ControlMode, Model};
use can_bus_core::protocol::CustomSpec;
use can_bus_core::slots::{ConfigError, SlotConfig};
use can_bus_core::telemetry::TextBuf;
use can_bus_core::{Bus, Gains, MAX_MOTORS, StartError};
use core::fmt::Write;

const BUFFER: usize = 2048;

pub fn handle_line(sessions: &mut Sessions, line: &str, now_us: u64, out: &mut TextBuf<BUFFER>) {
    out.clear();
    let mut words = line.split_whitespace();
    let Some(first) = words.next() else {
        return;
    };
    let scoped = Bus::from_token(first);
    let (bus, command) = match scoped {
        Some(bus) => match words.next() {
            Some(command) => (bus, command),
            None => {
                notice(out, "missing command after the bus name");
                return;
            }
        },
        None => (Bus::Can1, first),
    };
    if command.eq_ignore_ascii_case("HELP") {
        help(out);
    } else if command.eq_ignore_ascii_case("PING") {
        let _ = writeln!(out, "$R,pong,{}", now_us / 1000);
    } else if command.eq_ignore_ascii_case("CAPS") {
        caps(out);
    } else if command.eq_ignore_ascii_case("STATUS") {
        status(
            sessions,
            if scoped.is_some() { Some(bus) } else { None },
            out,
        );
    } else if command.eq_ignore_ascii_case("BUS") {
        bus_control(sessions, &mut words, now_us, out);
    } else if command.eq_ignore_ascii_case("CFG") {
        config(sessions, bus, &mut words, now_us, out);
    } else if command.eq_ignore_ascii_case("TARGET") {
        target(sessions, bus, &mut words, now_us, out);
    } else if command.eq_ignore_ascii_case("OPEN") {
        open(sessions, bus, &mut words, out);
    } else if command.eq_ignore_ascii_case("LOOP") {
        loop_state(sessions, bus, &mut words, out);
    } else if command.eq_ignore_ascii_case("PID") {
        pid(sessions, bus, &mut words, out);
    } else if command.eq_ignore_ascii_case("MIT") {
        mit(sessions, bus, &mut words, out);
    } else if command.eq_ignore_ascii_case("START") {
        if scoped.is_some() {
            notice(out, "START applies to every enabled bus");
        } else {
            start(sessions, now_us, out);
        }
    } else if command.eq_ignore_ascii_case("STOP") {
        if scoped.is_some() {
            notice(out, "STOP applies to every enabled bus");
        } else {
            sessions.stop_all(now_us);
            notice(out, "stopped");
        }
    } else if command.eq_ignore_ascii_case("ZERO") {
        if scoped.is_some() {
            notice(out, "ZERO applies to every enabled bus");
        } else {
            sessions.stop_all(now_us);
            notice(out, "stopped; zero commands follow");
        }
    } else if command.eq_ignore_ascii_case("CLEAR") {
        if scoped.is_some() {
            notice(out, "CLEAR applies to every enabled bus");
        } else if sessions.clear_all(now_us) {
            notice(out, "statistics cleared");
        } else {
            notice(out, "stop before clearing statistics");
        }
    } else {
        notice(out, "unknown command; send HELP");
    }
}

fn help(out: &mut TextBuf<BUFFER>) {
    notice(
        out,
        "commands: CAPS STATUS BUS n ON|OFF | [CANn] CFG CLEAR | [CANn] CFG ADD model mode id \
         master limit kp ki kd p_max v_max t_max [custom-hex] | [CANn] CFG END | [CANn] TARGET \
         [slot] rpm | [CANn] OPEN ALL|slot value | [CANn] LOOP CLOSED|OPEN value | [CANn] PID \
         slot kp ki kd | [CANn] MIT slot kp kd | START STOP ZERO CLEAR PING",
    );
}

fn caps(out: &mut TextBuf<BUFFER>) {
    let _ = write!(out, "$R,caps,2,{}", Bus::ALL.len());
    for bus in Bus::ALL {
        let _ = write!(
            out,
            ",{},{},{}",
            bus.number(),
            bus.kind().key(),
            bus.slots()
        );
    }
    let _ = writeln!(out);
}

fn status(sessions: &mut Sessions, only: Option<Bus>, out: &mut TextBuf<BUFFER>) {
    for bus in Bus::ALL {
        if only.is_some_and(|only| only != bus) {
            continue;
        }
        let enabled = sessions.is_enabled(bus);
        let app = sessions.app(bus);
        let _ = writeln!(
            out,
            "$R,status,{},{},{},{},{}",
            bus.number(),
            app.count(),
            u8::from(app.running()),
            app.config_version(),
            u8::from(enabled),
        );
    }
}

fn bus_control(
    sessions: &mut Sessions,
    words: &mut core::str::SplitWhitespace<'_>,
    now_us: u64,
    out: &mut TextBuf<BUFFER>,
) {
    let Some(target) = words.next() else {
        for bus in Bus::ALL {
            let _ = writeln!(
                out,
                "$R,bus,{},{}",
                bus.number(),
                u8::from(sessions.is_enabled(bus))
            );
        }
        return;
    };
    let all = target.eq_ignore_ascii_case("ALL");
    let bus = if all {
        Bus::Can1
    } else if let Some(bus) = Bus::from_token(target) {
        bus
    } else {
        notice(out, "BUS needs a bus number, CANn or ALL");
        return;
    };
    let Some(state) = words.next() else {
        notice(out, "BUS needs ON or OFF");
        return;
    };
    let enabled = if state.eq_ignore_ascii_case("ON") {
        true
    } else if state.eq_ignore_ascii_case("OFF") {
        false
    } else {
        notice(out, "BUS needs ON or OFF");
        return;
    };
    if all {
        for bus in Bus::ALL {
            sessions.set_enabled(bus, enabled, now_us);
            let _ = writeln!(out, "$R,bus,{},{}", bus.number(), u8::from(enabled));
        }
    } else {
        sessions.set_enabled(bus, enabled, now_us);
        let _ = writeln!(out, "$R,bus,{},{}", bus.number(), u8::from(enabled));
    }
}

fn config(
    sessions: &mut Sessions,
    bus: Bus,
    words: &mut core::str::SplitWhitespace<'_>,
    now_us: u64,
    out: &mut TextBuf<BUFFER>,
) {
    let Some(action) = words.next() else {
        notice(out, "CFG needs CLEAR, ADD or END");
        return;
    };
    let app = sessions.app(bus);
    if action.eq_ignore_ascii_case("CLEAR") {
        if app.running() {
            notice(out, "stop before changing the motor list");
            return;
        }
        app.clear_motors();
        let _ = writeln!(out, "$R,cfg,{},{}", bus.number(), app.config_version());
        return;
    }
    if action.eq_ignore_ascii_case("END") {
        let _ = writeln!(
            out,
            "$R,cfg,{},{},{}",
            bus.number(),
            app.config_version(),
            app.count()
        );
        return;
    }
    if !action.eq_ignore_ascii_case("ADD") {
        notice(out, "CFG needs CLEAR, ADD or END");
        return;
    }
    if app.running() {
        notice(out, "stop before adding a motor");
        return;
    }
    let Some(model_key) = words.next() else {
        notice(out, "CFG ADD needs a model");
        return;
    };
    let Some(model) = Model::from_key(model_key) else {
        notice(out, "unknown model");
        return;
    };
    let Some(mode_key) = words.next() else {
        notice(out, "CFG ADD needs a mode");
        return;
    };
    let Some(mode) = ControlMode::from_key(mode_key) else {
        notice(out, "unknown mode");
        return;
    };
    let Some(can_id) = words.next().and_then(parse_u16) else {
        notice(out, "CFG ADD needs a CAN ID");
        return;
    };
    let Some(master_id) = words.next().and_then(parse_u16) else {
        notice(out, "CFG ADD needs a master ID (0 for DJI/LK)");
        return;
    };
    let Some(limit) = words.next().and_then(parse_f32) else {
        notice(out, "CFG ADD needs an output limit (0 for the default)");
        return;
    };
    let Some(kp) = words.next().and_then(parse_f32) else {
        notice(out, "CFG ADD needs kp ki kd");
        return;
    };
    let Some(ki) = words.next().and_then(parse_f32) else {
        notice(out, "CFG ADD needs kp ki kd");
        return;
    };
    let Some(kd) = words.next().and_then(parse_f32) else {
        notice(out, "CFG ADD needs kp ki kd");
        return;
    };
    let Some(p_max) = words.next().and_then(parse_f32) else {
        notice(out, "CFG ADD needs p_max v_max t_max");
        return;
    };
    let Some(v_max) = words.next().and_then(parse_f32) else {
        notice(out, "CFG ADD needs p_max v_max t_max");
        return;
    };
    let Some(t_max) = words.next().and_then(parse_f32) else {
        notice(out, "CFG ADD needs p_max v_max t_max");
        return;
    };

    let mut config = SlotConfig::new(model, mode, can_id);
    config.master_id = master_id;
    if limit > 0.0 {
        config.limit = limit;
    }
    config.gains = Gains { kp, ki, kd };
    if p_max > 0.0 {
        config.p_max_rad = p_max;
    }
    if v_max > 0.0 {
        config.v_max_rad_s = v_max;
    }
    if t_max > 0.0 {
        config.t_max_nm = t_max;
    }
    if model == Model::Custom {
        let Some(hex) = words.next() else {
            notice(out, "custom model needs its 86-byte descriptor as hex");
            return;
        };
        let mut bytes = [0u8; can_bus_core::protocol::custom::CUSTOM_SPEC_LEN];
        let Some(len) = decode_hex(hex, &mut bytes) else {
            notice(out, "custom descriptor is not hex");
            return;
        };
        if len != bytes.len() {
            notice(out, "custom descriptor must be 86 bytes");
            return;
        }
        match CustomSpec::from_bytes(&bytes) {
            Ok(spec) => config.custom = spec,
            Err(error) => {
                config_error(out, error);
                return;
            }
        }
    }

    match app.add_motor(config, now_us) {
        Ok(slot) => {
            let _ = writeln!(out, "$R,add,{},{},{}", bus.number(), slot, model.info().key);
        }
        Err(error) => config_error(out, error),
    }
}

fn target(
    sessions: &mut Sessions,
    bus: Bus,
    words: &mut core::str::SplitWhitespace<'_>,
    now_us: u64,
    out: &mut TextBuf<BUFFER>,
) {
    if !require_enabled(sessions, bus, out) {
        return;
    }
    let app = sessions.app(bus);
    app.touch_command(now_us);
    let first = words.next().and_then(parse_f32);
    let second = words.next().and_then(parse_f32);
    match (first, second) {
        (Some(rpm), None) => {
            app.set_target_all(rpm, now_us);
            let _ = writeln!(out, "$R,target,{},all,{}", bus.number(), rpm);
        }
        (Some(slot), Some(rpm)) => {
            let index = slot as usize;
            if app.config(index).is_none() {
                notice(out, "no motor in that slot");
                return;
            }
            app.set_target(index, rpm, now_us);
            let _ = writeln!(out, "$R,target,{},{},{}", bus.number(), slot, rpm);
        }
        _ => notice(out, "TARGET needs [slot] rpm"),
    }
}

fn open(
    sessions: &mut Sessions,
    bus: Bus,
    words: &mut core::str::SplitWhitespace<'_>,
    out: &mut TextBuf<BUFFER>,
) {
    if !require_enabled(sessions, bus, out) {
        return;
    }
    let Some(first) = words.next() else {
        notice(out, "OPEN needs ALL|slot value");
        return;
    };
    let app = sessions.app(bus);
    if first.eq_ignore_ascii_case("ALL") {
        let Some(value) = words.next().and_then(parse_f32) else {
            notice(out, "OPEN ALL needs a value");
            return;
        };
        app.set_open_all(value);
        let _ = writeln!(out, "$R,open,{},ALL,{}", bus.number(), value);
        return;
    }
    let Some(slot) = parse_u16(first).map(usize::from) else {
        notice(out, "OPEN needs ALL|slot value");
        return;
    };
    let Some(value) = words.next().and_then(parse_f32) else {
        notice(out, "OPEN needs a value");
        return;
    };
    if app.config(slot).is_none() {
        notice(out, "no motor in that slot");
        return;
    }
    app.set_open(slot, value);
    let _ = writeln!(out, "$R,open,{},{},{}", bus.number(), slot, value);
}

fn loop_state(
    sessions: &mut Sessions,
    bus: Bus,
    words: &mut core::str::SplitWhitespace<'_>,
    out: &mut TextBuf<BUFFER>,
) {
    if !require_enabled(sessions, bus, out) {
        return;
    }
    let Some(state) = words.next() else {
        notice(out, "LOOP needs CLOSED or OPEN value");
        return;
    };
    let app = sessions.app(bus);
    if state.eq_ignore_ascii_case("CLOSED") {
        app.set_loop(true, 0.0);
        let _ = writeln!(out, "$R,loop,{},CLOSED", bus.number());
        return;
    }
    if state.eq_ignore_ascii_case("OPEN") {
        let Some(value) = words.next().and_then(parse_f32) else {
            notice(out, "LOOP OPEN needs a value");
            return;
        };
        app.set_loop(false, value);
        let _ = writeln!(out, "$R,loop,{},OPEN,{}", bus.number(), value);
        return;
    }
    notice(out, "LOOP needs CLOSED or OPEN value");
}

fn pid(
    sessions: &mut Sessions,
    bus: Bus,
    words: &mut core::str::SplitWhitespace<'_>,
    out: &mut TextBuf<BUFFER>,
) {
    if !require_enabled(sessions, bus, out) {
        return;
    }
    let Some(slot) = words.next().and_then(parse_u16).map(usize::from) else {
        notice(out, "PID needs slot kp ki kd");
        return;
    };
    let Some(kp) = words.next().and_then(parse_f32) else {
        notice(out, "PID needs slot kp ki kd");
        return;
    };
    let Some(ki) = words.next().and_then(parse_f32) else {
        notice(out, "PID needs slot kp ki kd");
        return;
    };
    let Some(kd) = words.next().and_then(parse_f32) else {
        notice(out, "PID needs slot kp ki kd");
        return;
    };
    if sessions.app(bus).set_pid(slot, Gains { kp, ki, kd }) {
        let _ = writeln!(out, "$R,pid,{},{},{},{},{}", bus.number(), slot, kp, ki, kd);
    } else {
        notice(
            out,
            "no motor in that slot, or a gain is not finite and nonnegative",
        );
    }
}

fn mit(
    sessions: &mut Sessions,
    bus: Bus,
    words: &mut core::str::SplitWhitespace<'_>,
    out: &mut TextBuf<BUFFER>,
) {
    if !require_enabled(sessions, bus, out) {
        return;
    }
    let Some(slot) = words.next().and_then(parse_u16).map(usize::from) else {
        notice(out, "MIT needs slot kp kd");
        return;
    };
    let Some(kp) = words.next().and_then(parse_f32) else {
        notice(out, "MIT needs slot kp kd");
        return;
    };
    let Some(kd) = words.next().and_then(parse_f32) else {
        notice(out, "MIT needs slot kp kd");
        return;
    };
    if sessions.app(bus).set_mit_gains(slot, kp, kd) {
        let _ = writeln!(out, "$R,mit,{},{},{},{}", bus.number(), slot, kp, kd);
    } else {
        notice(
            out,
            "no motor in that slot, or a gain is not finite and nonnegative",
        );
    }
}

fn start(sessions: &mut Sessions, now_us: u64, out: &mut TextBuf<BUFFER>) {
    let enabled = sessions.enabled();
    let mut any = false;
    for bus in enabled.iter() {
        let app = sessions.app(bus);
        if app.count() == 0 {
            continue;
        }
        any = true;
        if let Err(error) = app.start_check(now_us) {
            report_start_error(out, bus, app, error, now_us);
            return;
        }
    }
    if !any {
        notice(out, "refusing to start: no motors on an enabled bus");
        return;
    }
    for bus in enabled.iter() {
        let app = sessions.app(bus);
        if app.count() == 0 {
            continue;
        }
        match app.start(now_us) {
            Ok(()) => {
                let _ = writeln!(
                    out,
                    "$R,start,{},{},{},{}",
                    bus.number(),
                    app.count(),
                    u8::from(app.closed_loop()),
                    app.config_version()
                );
            }
            Err(error) => report_start_error(out, bus, app, error, now_us),
        }
    }
}

fn report_start_error(
    out: &mut TextBuf<BUFFER>,
    bus: Bus,
    app: &crate::fleet::AppRef,
    error: StartError,
    now_us: u64,
) {
    match error {
        StartError::MissingFeedback => {
            let _ = writeln!(
                out,
                "# {}: refusing to start: every active motor needs feedback within 200 ms",
                bus.key()
            );
            let mut ids = [0u16; MAX_MOTORS];
            let len = app.missing_ids(now_us, &mut ids);
            for id in &ids[..len] {
                let _ = writeln!(out, "# {} missing ID {id}", bus.key());
            }
        }
        StartError::NoMotors => {
            let _ = writeln!(out, "# {}: no motors configured", bus.key());
        }
        StartError::AlreadyRunning => {
            let _ = writeln!(out, "# {}: already running", bus.key());
        }
    }
}

fn require_enabled(sessions: &Sessions, bus: Bus, out: &mut TextBuf<BUFFER>) -> bool {
    if sessions.is_enabled(bus) {
        true
    } else {
        let _ = writeln!(
            out,
            "# {} is disabled; send BUS {} ON",
            bus.key(),
            bus.key()
        );
        false
    }
}

fn config_error(out: &mut TextBuf<BUFFER>, error: ConfigError) {
    match error {
        ConfigError::UnsupportedMode => notice(out, "this model does not offer that mode"),
        ConfigError::CanIdOutOfRange => notice(out, "CAN ID is outside this model's range"),
        ConfigError::MasterIdOutOfRange => notice(out, "master ID is outside 0..0x7FF"),
        ConfigError::InvalidLimit => notice(out, "limit must be finite and nonnegative"),
        ConfigError::InvalidGains => notice(out, "gains must be finite and nonnegative"),
        ConfigError::InvalidRange => notice(out, "p_max, v_max and t_max must be positive"),
        ConfigError::InvalidCustom(reason) => {
            let _ = writeln!(out, "# custom descriptor: {reason}");
        }
        ConfigError::Conflict { id } => {
            let _ = writeln!(out, "# CAN ID 0x{id:03X} is already in use on this bus");
        }
        ConfigError::TooManyMotors => notice(out, "no free motor slot"),
        ConfigError::Empty => notice(out, "no motors configured"),
        ConfigError::MissingFeedback => notice(out, "missing feedback"),
        ConfigError::NotFdCapable => notice(out, "this model is not confirmed for CAN FD"),
        ConfigError::ModeNotFdCapable => {
            notice(out, "this mode is not available on CAN FD buses");
        }
    }
}

fn notice(out: &mut TextBuf<BUFFER>, text: &str) {
    let _ = writeln!(out, "# {text}");
}

fn parse_f32(text: &str) -> Option<f32> {
    text.parse::<f32>().ok().filter(|value| value.is_finite())
}

fn parse_u16(text: &str) -> Option<u16> {
    text.parse::<u16>().ok()
}

fn decode_hex(text: &str, out: &mut [u8]) -> Option<usize> {
    let mut len = 0;
    let bytes = text.as_bytes();
    if !bytes.len().is_multiple_of(2) {
        return None;
    }
    let (pairs, _) = bytes.as_chunks::<2>();
    for pair in pairs {
        let high = nibble(pair[0])?;
        let low = nibble(pair[1])?;
        *out.get_mut(len)? = high << 4 | low;
        len += 1;
    }
    Some(len)
}

fn nibble(byte: u8) -> Option<u8> {
    match byte {
        b'0'..=b'9' => Some(byte - b'0'),
        b'a'..=b'f' => Some(byte - b'a' + 10),
        b'A'..=b'F' => Some(byte - b'A' + 10),
        _ => None,
    }
}
