//! Motor feedback uses output-shaft radians and rad/s, counterclockwise from the motor face.
//! Absolute angles wrap within ±π; motors without absolute output feedback count from the first
//! reply. Commands and enabling remain model-specific.
//!
//! Each motor takes a `timeout` at construction and keeps its feedback in an `Expiring`, so
//! `feedback(now)` is `None` once the latest reply is that old. Invalid frames fail `check!` and are
//! counted rather than panicking; commands are still clamped.

use can_frame::Use;
use core::f32::consts::TAU;
use embassy_time::{Duration, Instant};
use validate::check;

mod dji;
mod dm;
mod lk;

pub use dji::*;
pub use dm::*;
pub use lk::*;

/// Revolutions per minute as radians per second.
pub const fn rpm_to_rad_s(rpm: f32) -> f32 {
    rpm * TAU / 60.0
}

/// Radians per second as revolutions per minute.
pub const fn rad_s_to_rpm(rad_s: f32) -> f32 {
    rad_s * 60.0 / TAU
}

/// Recover each enabled motor independently: after `SILENT` of silence or a not-running status,
/// request clear-error then enable at most once per `EVERY`. Called once per board tick, including
/// at boot.
#[derive(Clone, Copy)]
pub struct Revive {
    last: Option<Instant>,
}

impl Revive {
    pub const SILENT: Duration = Duration::from_millis(100);
    pub const EVERY: Duration = Duration::from_secs(1);

    pub const NEW: Self = Self { last: None };

    /// `heard_at` is when the last reply arrived, or `None` before the first. `running` is the
    /// state fresh feedback reports, or `None` without fresh feedback, which leaves recovery to the
    /// silence rule. Recovery is due on the first call.
    pub fn due(&mut self, now: Instant, heard_at: Option<Instant>, running: Option<bool>) -> bool {
        let silent =
            heard_at.is_none_or(|heard| now.saturating_duration_since(heard) >= Self::SILENT);
        let rested = self
            .last
            .is_none_or(|last| now.saturating_duration_since(last) > Self::EVERY);
        let due = (silent || running == Some(false)) && rested;
        if due {
            self.last = Some(now);
        }
        due
    }
}

/// A DJI motor's uses: slot `id - 1` of the shared frame `command_id`, and its feedback frame.
/// DJI's ESCs and the GM6020 are classic CAN only, so none tolerates an FD frame on its bus.
const fn dji_uses(command_id: u16, id: u16, feedback_id: u16) -> [Use; 2] {
    [
        Use::Slot {
            id: command_id,
            slot: (id - 1) as u8,
            fd_tolerant: false,
        },
        Use::Frame {
            id: feedback_id,
            fd_tolerant: false,
        },
    ]
}

/// Counts a rotor encoder's turns, for a motor that reports its rotor angle within one turn.
/// Every frame must be counted: each adds the change since the last, taken the short way round,
/// so the rotor must turn less than half a turn between counted frames.
struct RotorCounter {
    /// Encoder counts per rotor turn: 8192 for DJI's, 65536 for LK's.
    per_turn: i32,
    last: Option<u16>,
    /// Encoder counts since the first frame. An integer, so the count does not drift, and 64 bits,
    /// so it does not wrap: an i32 wraps after 44 minutes at 6000 rpm and 8192 counts a turn.
    counts: i64,
}

impl RotorCounter {
    const fn new(per_turn: i32) -> Self {
        Self {
            per_turn,
            last: None,
            counts: 0,
        }
    }

    /// Counts one reading and returns the rotor turns since the first.
    fn count(&mut self, angle: u16) -> f32 {
        let per_turn = self.per_turn;
        if let Some(last) = self.last {
            let mut delta = i32::from(angle) - i32::from(last);
            if delta > per_turn / 2 {
                delta -= per_turn;
            } else if delta < -per_turn / 2 {
                delta += per_turn;
            }
            check!(
                delta.abs() <= per_turn * 2 / 5,
                "rotor moved {=i32} of {=i32} counts in a frame: one more missed would miscount",
                delta,
                per_turn,
            );
            self.counts += i64::from(delta);
        }
        self.last = Some(angle);
        self.counts as f32 / per_turn as f32
    }
}

/// An encoder reading as a fraction of a turn in [0, 1), as an angle within ±π.
fn signed_turn_rad(turns: f32) -> f32 {
    if turns >= 0.5 {
        (turns - 1.0) * TAU
    } else {
        turns * TAU
    }
}

/// How many `check!`s `f` fails, on this thread, so other tests' do not count.
#[cfg(test)]
fn failed_checks<T>(f: impl FnOnce() -> T) -> u32 {
    let before = validate::failures_on_this_thread();
    f();
    validate::failures_on_this_thread() - before
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_rotor_count_runs_on_past_the_i32_range() {
        let mut counter = RotorCounter::new(8192);
        counter.counts = (i32::MAX - 1000).into();
        counter.count(0);
        let turns = counter.count(3000);
        assert_eq!(turns, (i64::from(i32::MAX) + 2000) as f32 / 8192.0);
    }

    #[test]
    fn revive_is_due_at_once_then_while_silent_or_stopped_at_most_once_a_second() {
        let ms = Instant::from_millis;
        let mut revive = Revive::NEW;
        // Nothing heard: due at once, then not for a second, then again.
        assert!(revive.due(ms(0), None, None));
        assert!(!revive.due(ms(1000), None, None));
        assert!(revive.due(ms(1001), None, None));
        // Heard lately and running: never due.
        assert!(!revive.due(ms(3000), Some(ms(2901)), Some(true)));
        // Silent 100 ms: due.
        assert!(revive.due(ms(3001), Some(ms(2901)), Some(true)));
        // Heard lately without fresh feedback: not due until silent.
        assert!(!revive.due(ms(3500), Some(ms(3450)), None));
        // Replying but not running: due, once the second has passed.
        assert!(!revive.due(ms(4001), Some(ms(4000)), Some(false)));
        assert!(revive.due(ms(4002), Some(ms(4000)), Some(false)));
    }
}
