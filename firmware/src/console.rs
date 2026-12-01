//! The ASCII command line on the board's USB CDC port. It owns parsing and user-facing errors;
//! the test state itself lives in `can_bus_core::App`.

use can_bus_core::catalog::{ControlMode, Model};
use can_bus_core::protocol::CustomSpec;
use can_bus_core::slots::{ConfigError, SlotConfig};
use can_bus_core::telemetry::TextBuf;
use can_bus_core::{App, MAX_MOTORS, StartError};
use core::fmt::Write;

const BUFFER: usize = 3072;

pub fn handle_line(app: &mut App, line: &str, now_us: u64, out: &mut TextBuf<BUFFER>) {
    out.clear();
    let mut words = line.split_whitespace();
    let Some(command) = words.next() else {
        return;
    };
    if command.eq_ignore_ascii_case("HELP") {
        help(out);
    } else if command.eq_ignore_ascii_case("PING") {
        let _ = writeln!(out, "$R,pong,{}", now_us / 1000);
    } else if command.eq_ignore_ascii_case("CAPS") {
        let _ = writeln!(out, "$R,caps,1,{MAX_MOTORS}");
    } else if command.eq_ignore_ascii_case("STATUS") {
        let _ = writeln!(
            out,
            "$R,status,{},{},{}",
            app.count(),
            u8::from(app.running),
            app.config_version
        );
    } else if command.eq_ignore_ascii_case("CFG") {
        config(app, &mut words, now_us, out);
    } else if command.eq_ignore_ascii_case("TARGET") {
        target(app, &mut words, now_us, out);
    } else if command.eq_ignore_ascii_case("OPEN") {
        open(app, &mut words, out);
    } else if command.eq_ignore_ascii_case("LOOP") {
        loop_state(app, &mut words, out);
    } else if command.eq_ignore_ascii_case("PID") {
        pid(app, &mut words, out);
    } else if command.eq_ignore_ascii_case("MIT") {
        mit(app, &mut words, out);
    } else if command.eq_ignore_ascii_case("START") {
        start(app, now_us, out);
    } else if command.eq_ignore_ascii_case("STOP") {
        app.stop(now_us);
        notice(out, "stopped");
    } else if command.eq_ignore_ascii_case("ZERO") {
        app.stop(now_us);
        notice(out, "stopped; zero commands follow");
    } else if command.eq_ignore_ascii_case("CLEAR") {
        if app.running {
            notice(out, "stop before clearing statistics");
        } else {
            app.clear_stats(now_us);
            notice(out, "statistics cleared");
        }
    } else {
        notice(out, "unknown command; send HELP");
    }
}

fn help(out: &mut TextBuf<BUFFER>) {
    notice(
        out,
        "commands: CAPS STATUS CFG CLEAR | CFG ADD model mode id master limit kp ki kd \
         p_max v_max t_max [custom-hex] | CFG END | TARGET [slot] rpm | OPEN slot value | \
         LOOP CLOSED|OPEN value | PID slot kp ki kd | MIT slot kp kd | START STOP ZERO CLEAR \
         PING",
    );
}

fn config(
    app: &mut App,
    words: &mut core::str::SplitWhitespace<'_>,
    now_us: u64,
    out: &mut TextBuf<BUFFER>,
) {
    let Some(action) = words.next() else {
        notice(out, "CFG needs CLEAR, ADD or END");
        return;
    };
    if action.eq_ignore_ascii_case("CLEAR") {
        if app.running {
            notice(out, "stop before changing the motor list");
            return;
        }
        app.clear_motors();
        let _ = writeln!(out, "$R,cfg,{},0", app.config_version);
        return;
    }
    if action.eq_ignore_ascii_case("END") {
        let _ = writeln!(out, "$R,cfg,{},{}", app.config_version, app.count());
        return;
    }
    if !action.eq_ignore_ascii_case("ADD") {
        notice(out, "CFG needs CLEAR, ADD or END");
        return;
    }
    if app.running {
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
    config.gains = can_bus_core::Gains { kp, ki, kd };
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
            let _ = writeln!(out, "$R,add,{},{}", slot, model.info().key);
        }
        Err(error) => config_error(out, error),
    }
}

fn target(
    app: &mut App,
    words: &mut core::str::SplitWhitespace<'_>,
    now_us: u64,
    out: &mut TextBuf<BUFFER>,
) {
    let first = words.next().and_then(parse_f32);
    let second = words.next().and_then(parse_f32);
    match (first, second) {
        (Some(rpm), None) => {
            app.set_target_all(rpm, now_us);
            notice(out, "target applied to every motor");
        }
        (Some(slot), Some(rpm)) => {
            let index = slot as usize;
            if app.config(index).is_none() {
                notice(out, "no motor in that slot");
                return;
            }
            app.set_target(index, rpm, now_us);
            let _ = writeln!(out, "$R,target,{slot},{rpm}");
        }
        _ => notice(out, "TARGET needs [slot] rpm"),
    }
}

fn open(app: &mut App, words: &mut core::str::SplitWhitespace<'_>, out: &mut TextBuf<BUFFER>) {
    let Some(first) = words.next() else {
        notice(out, "OPEN needs ALL|slot value");
        return;
    };
    if first.eq_ignore_ascii_case("ALL") {
        let Some(value) = words.next().and_then(parse_f32) else {
            notice(out, "OPEN ALL needs a value");
            return;
        };
        app.set_open_all(value);
        notice(out, "open-loop value applied to every motor");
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
    let _ = writeln!(out, "$R,open,{slot},{value}");
}

fn loop_state(
    app: &mut App,
    words: &mut core::str::SplitWhitespace<'_>,
    out: &mut TextBuf<BUFFER>,
) {
    let Some(state) = words.next() else {
        notice(out, "LOOP needs CLOSED or OPEN value");
        return;
    };
    if state.eq_ignore_ascii_case("CLOSED") {
        app.set_loop(true, 0.0);
        notice(out, "loop=CLOSED");
        return;
    }
    if state.eq_ignore_ascii_case("OPEN") {
        let Some(value) = words.next().and_then(parse_f32) else {
            notice(out, "LOOP OPEN needs a value");
            return;
        };
        app.set_loop(false, value);
        let _ = writeln!(out, "$R,loop,OPEN,{value}");
        return;
    }
    notice(out, "LOOP needs CLOSED or OPEN value");
}

fn pid(app: &mut App, words: &mut core::str::SplitWhitespace<'_>, out: &mut TextBuf<BUFFER>) {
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
    if app.set_pid(slot, can_bus_core::Gains { kp, ki, kd }) {
        let _ = writeln!(out, "$R,pid,{slot},{kp},{ki},{kd}");
    } else {
        notice(
            out,
            "no motor in that slot, or a gain is not finite and nonnegative",
        );
    }
}

fn mit(app: &mut App, words: &mut core::str::SplitWhitespace<'_>, out: &mut TextBuf<BUFFER>) {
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
    if app.set_mit_gains(slot, kp, kd) {
        let _ = writeln!(out, "$R,mit,{slot},{kp},{kd}");
    } else {
        notice(
            out,
            "no motor in that slot, or a gain is not finite and nonnegative",
        );
    }
}

fn start(app: &mut App, now_us: u64, out: &mut TextBuf<BUFFER>) {
    match app.start(now_us) {
        Ok(()) => {
            let _ = writeln!(
                out,
                "$R,start,{},{},{}",
                app.count(),
                u8::from(app.closed_loop),
                app.config_version
            );
        }
        Err(StartError::MissingFeedback) => {
            notice(
                out,
                "refusing to start: every active motor needs feedback within 200 ms",
            );
            let mut ids = [0u16; MAX_MOTORS];
            let len = app.missing_ids(now_us, &mut ids);
            for id in &ids[..len] {
                let _ = writeln!(out, "# missing ID {id}");
            }
        }
        Err(StartError::NoMotors) => notice(out, "refusing to start: no motors configured"),
        Err(StartError::AlreadyRunning) => notice(out, "already running"),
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
    let bytes = text.as_bytes();
    if !bytes.len().is_multiple_of(2) {
        return None;
    }
    let len = bytes.len() / 2;
    if len > out.len() {
        return None;
    }
    for index in 0..len {
        let high = nibble(bytes[index * 2])?;
        let low = nibble(bytes[index * 2 + 1])?;
        out[index] = high << 4 | low;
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
