//! Key and mouse press states count control ticks at 1 kHz.

use super::{Dr16, Key};

const KEYS: usize = 18;
/// 100 ms at 1 kHz.
const LONG_TICKS: u16 = 100;
/// 200 ms at 1 kHz.
const DOUBLE_TICKS: u16 = 200;
/// A release remains visible for 200 ms at 1 kHz.
const RELEASE_TICKS: u16 = 200;

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Press {
    Idle,
    /// Held `LONG_TICKS` or more, with no short press just before.
    Long,
    /// Released within `RELEASE_TICKS` of a press shorter than a long one. `KeyTracker::take`
    /// reports it once.
    Short,
    /// Held `DOUBLE_TICKS` or more straight after a short press.
    Double,
    /// Released within `RELEASE_TICKS` of a long or double press.
    Released,
    /// Held, but not yet for `LONG_TICKS`.
    Pressing,
}

/// Every key's state, updated once a tick from the latest frame.
pub struct KeyTracker {
    held_ticks: [u16; KEYS],
    released_ticks: [u16; KEYS],
    states: [Press; KEYS],
    short_taken: [bool; KEYS],
    /// A short press was seen, and the key has not been idle since.
    after_short: [bool; KEYS],
    held: [bool; KEYS],
}

impl KeyTracker {
    pub const fn new() -> Self {
        Self {
            held_ticks: [0; KEYS],
            released_ticks: [0; KEYS],
            states: [Press::Idle; KEYS],
            short_taken: [false; KEYS],
            after_short: [false; KEYS],
            held: [false; KEYS],
        }
    }

    /// A missing or invalid remote clears every key state.
    pub fn update(&mut self, remote: Option<&Dr16>) {
        let Some(remote) = remote else {
            *self = Self::new();
            return;
        };
        for (i, key) in KEY_ORDER.iter().copied().enumerate() {
            let held = remote.held(key);
            let was_held = self.held[i];
            if held {
                self.held_ticks[i] = self.held_ticks[i].saturating_add(1);
                self.released_ticks[i] = 0;
            } else {
                self.held_ticks[i] = 0;
            }
            if was_held && !held {
                self.released_ticks[i] = RELEASE_TICKS;
            } else if !was_held {
                self.released_ticks[i] = self.released_ticks[i].saturating_sub(1);
            }

            let (held_ticks, released) = (self.held_ticks[i], self.released_ticks[i] != 0);
            let state = self.states[i];
            self.states[i] = if released
                && held_ticks == 0
                && matches!(state, Press::Idle | Press::Short | Press::Pressing)
            {
                Press::Short
            } else if released && held_ticks == 0 {
                Press::Released
            } else if held_ticks >= LONG_TICKS && !self.after_short[i] {
                Press::Long
            } else if held_ticks >= DOUBLE_TICKS && self.after_short[i] {
                Press::Double
            } else if held_ticks > 0 && held_ticks < LONG_TICKS {
                Press::Pressing
            } else {
                // The interval between long-press and double-press thresholds after a short press
                // is idle.
                Press::Idle
            };

            if self.states[i] == Press::Short {
                self.after_short[i] = true;
            }
            if !released && held_ticks == 0 {
                self.after_short[i] = false;
            }
            if self.states[i] != Press::Short {
                self.short_taken[i] = false;
            }
            self.held[i] = held;
        }
    }

    pub fn state(&self, key: Key) -> Press {
        self.states[key as usize]
    }

    /// The first inspection consumes a short press, regardless of the requested state mask. Later
    /// calls see nothing until the state changes.
    pub fn take(&mut self, key: Key, states: &[Press]) -> bool {
        let i = key as usize;
        let state = self.states[i];
        if state == Press::Short {
            if self.short_taken[i] {
                return false;
            }
            self.short_taken[i] = true;
        }
        states.contains(&state)
    }
}

impl Default for KeyTracker {
    fn default() -> Self {
        Self::new()
    }
}

const KEY_ORDER: [Key; KEYS] = [
    Key::W,
    Key::S,
    Key::A,
    Key::D,
    Key::Shift,
    Key::Ctrl,
    Key::Q,
    Key::E,
    Key::R,
    Key::F,
    Key::G,
    Key::Z,
    Key::X,
    Key::C,
    Key::V,
    Key::B,
    Key::MouseLeft,
    Key::MouseRight,
];

#[cfg(test)]
mod tests {
    use super::super::Switch;
    use super::*;

    fn frame(keys: u16) -> Dr16 {
        Dr16 {
            right_y: -(0.0),
            right_x: 0.0,
            left_y: -(0.0),
            left_x: 0.0,
            wheel: 0.0,
            left_switch: Switch::Middle,
            right_switch: Switch::Middle,
            mouse_x: 0,
            mouse_y: 0,
            mouse_left: false,
            mouse_right: false,
            keys,
        }
    }

    const R: u16 = 1 << Key::R as u16;

    /// `ticks` ticks with R held or not, returning the last state.
    fn run(tracker: &mut KeyTracker, held: bool, ticks: u32) -> Press {
        let frame = frame(if held { R } else { 0 });
        for _ in 0..ticks {
            tracker.update(Some(&frame));
        }
        tracker.state(Key::R)
    }

    #[test]
    fn the_key_order_is_the_enum_s() {
        for (i, key) in KEY_ORDER.iter().enumerate() {
            assert_eq!(*key as usize, i);
        }
    }

    #[test]
    fn a_tap_is_one_short_press_taken_once() {
        let mut t = KeyTracker::new();
        assert_eq!(run(&mut t, true, 50), Press::Pressing);
        assert_eq!(run(&mut t, false, 1), Press::Short);
        assert!(t.take(Key::R, &[Press::Short]));
        assert!(!t.take(Key::R, &[Press::Short]));
        // It stays short, untaken, for the release window, then goes idle.
        assert_eq!(
            run(&mut t, false, u32::from(RELEASE_TICKS) - 1),
            Press::Short
        );
        assert_eq!(run(&mut t, false, 1), Press::Idle);
    }

    #[test]
    fn taking_with_another_state_still_takes_a_short_press() {
        let mut t = KeyTracker::new();
        run(&mut t, true, 5);
        run(&mut t, false, 1);
        assert!(!t.take(Key::R, &[Press::Long]));
        assert!(!t.take(Key::R, &[Press::Short]));
    }

    #[test]
    fn held_long_is_a_long_press_then_released() {
        let mut t = KeyTracker::new();
        assert_eq!(
            run(&mut t, true, u32::from(LONG_TICKS) - 1),
            Press::Pressing
        );
        assert_eq!(run(&mut t, true, 1), Press::Long);
        assert!(t.take(Key::R, &[Press::Long]));
        assert!(t.take(Key::R, &[Press::Long]));
        assert_eq!(run(&mut t, false, 1), Press::Released);
        assert_eq!(run(&mut t, false, u32::from(RELEASE_TICKS)), Press::Idle);
    }

    #[test]
    fn a_tap_then_a_hold_is_idle_then_a_double_press() {
        let mut t = KeyTracker::new();
        run(&mut t, true, 5);
        run(&mut t, false, 10);
        assert_eq!(run(&mut t, true, 50), Press::Pressing);
        assert_eq!(run(&mut t, true, 100), Press::Idle);
        assert_eq!(run(&mut t, true, 50), Press::Double);
    }

    #[test]
    fn no_frame_clears_every_key() {
        let mut t = KeyTracker::new();
        run(&mut t, true, u32::from(LONG_TICKS));
        t.update(None);
        assert_eq!(t.state(Key::R), Press::Idle);
        // And no release follows.
        assert_eq!(run(&mut t, false, 1), Press::Idle);
    }

    #[test]
    fn mouse_buttons_are_keys_too() {
        let mut t = KeyTracker::new();
        let click = Dr16 {
            mouse_left: true,
            ..frame(0)
        };
        for _ in 0..LONG_TICKS {
            t.update(Some(&click));
        }
        assert_eq!(t.state(Key::MouseLeft), Press::Long);
        assert_eq!(t.state(Key::MouseRight), Press::Idle);
    }
}
