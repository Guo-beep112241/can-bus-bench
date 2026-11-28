mod keys;

pub use keys::{KeyTracker, Press};

/// Stick deflections below this count as centred. A released DR16 stick does not always read
/// exactly centre, and a rate command would turn that offset into a slow creep.
const STICK_DEADZONE: f32 = 0.01;

/// A channel reads within ±`CHANNEL_SPAN` of centre; beyond is a corrupt frame, and the robot is
/// off for that frame.
const CHANNEL_SPAN: i16 = 660;

/// One DBUS frame's fields as sent, unchecked. Channels have the centre, 1024, taken off, so each
/// is within ±660 in a good frame: right stick x and y, left stick x and y, then the wheel.
/// Switches are the wire values: 1 up, 2 down, 3 middle.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Raw {
    pub channels: [i16; 5],
    pub right_switch: u8,
    pub left_switch: u8,
    /// x, y and z (the scroll wheel), as the receiver sends them.
    pub mouse: [i16; 3],
    pub mouse_left: bool,
    pub mouse_right: bool,
    /// One bit per key: W, S, A, D, Shift, Ctrl, Q, E, R, F, G, Z, X, C, V, B from bit 0.
    pub keys: u16,
}

/// One DBUS frame. Sticks and wheel are in [-1, 1], 0 at rest. X is forward (stick up), Y is left.
/// Mouse movement retains receiver counts (right/down positive); keys are one bit per `Key`.
pub struct Dr16 {
    pub right_x: f32,
    pub right_y: f32,
    pub left_x: f32,
    pub left_y: f32,
    pub wheel: f32,
    pub left_switch: Switch,
    pub right_switch: Switch,
    pub mouse_x: i16,
    pub mouse_y: i16,
    pub mouse_left: bool,
    pub mouse_right: bool,
    pub keys: u16,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Key {
    W,
    S,
    A,
    D,
    Shift,
    Ctrl,
    Q,
    E,
    R,
    F,
    G,
    Z,
    X,
    C,
    V,
    B,
    MouseLeft,
    MouseRight,
}

/// The values are the wire encoding. 0 is not a position: a frame carrying it is corrupt.
pub enum Switch {
    Up = 1,
    Down = 2,
    Middle = 3,
}

impl Raw {
    /// `None` unless `bytes` is exactly 18 bytes. Nothing is checked: `Dr16::from_raw` does.
    pub fn parse(bytes: &[u8]) -> Option<Self> {
        let b: &[u8; 18] = bytes.try_into().ok()?;
        let u = |i: usize| u16::from(b[i]);
        let i = |i: usize| i16::from_le_bytes([b[i], b[i + 1]]);
        // Five 11-bit channels, little-endian bit order. The first four are packed back to back
        // from byte 0, so they straddle byte boundaries; the wheel is alone in bytes 16 and 17.
        let raw = [
            u(0) | u(1) << 8,
            u(1) >> 3 | u(2) << 5,
            u(2) >> 6 | u(3) << 2 | u(4) << 10,
            u(4) >> 1 | u(5) << 7,
            u(16) | u(17) << 8,
        ];
        Some(Self {
            channels: raw.map(|raw| (raw & 0x7FF) as i16 - 1024),
            right_switch: b[5] >> 4 & 0x3,
            left_switch: b[5] >> 6 & 0x3,
            mouse: [i(6), i(8), i(10)],
            mouse_left: b[12] != 0,
            mouse_right: b[13] != 0,
            keys: u16::from_le_bytes([b[14], b[15]]),
        })
    }

    /// Whether `Dr16::from_raw` accepts this frame. A board relays only these: the receiver
    /// treats a corrupt frame as a lost remote until the next relay.
    pub fn is_valid(&self) -> bool {
        Dr16::from_raw(self).is_some()
    }
}

impl Dr16 {
    /// `None` unless `bytes` is exactly one valid 18-byte frame: see `from_raw`.
    pub fn parse(bytes: &[u8]) -> Option<Self> {
        Self::from_raw(&Raw::parse(bytes)?)
    }

    /// `None` for a channel beyond ±660 or a switch of 0 or out of range: that is a corrupt frame,
    /// not an extreme position, so the whole frame is rejected.
    pub fn from_raw(raw: &Raw) -> Option<Self> {
        let mut ch = [0.0; 5];
        for (value, &raw) in ch.iter_mut().zip(&raw.channels) {
            if !(-CHANNEL_SPAN..=CHANNEL_SPAN).contains(&raw) {
                return None;
            }
            *value = f32::from(raw) / f32::from(CHANNEL_SPAN);
        }
        Some(Self {
            right_x: ch[1],
            right_y: -ch[0],
            left_x: ch[3],
            left_y: -ch[2],
            wheel: ch[4],
            right_switch: Switch::from_wire(raw.right_switch)?,
            left_switch: Switch::from_wire(raw.left_switch)?,
            mouse_x: raw.mouse[0],
            mouse_y: raw.mouse[1],
            mouse_left: raw.mouse_left,
            mouse_right: raw.mouse_right,
            keys: raw.keys,
        })
    }

    /// Whether `key` is down in this frame.
    pub fn held(&self, key: Key) -> bool {
        match key {
            Key::MouseLeft => self.mouse_left,
            Key::MouseRight => self.mouse_right,
            key => self.keys & 1 << key as u16 != 0,
        }
    }
}

impl Switch {
    fn from_wire(value: u8) -> Option<Self> {
        match value {
            1 => Some(Self::Up),
            2 => Some(Self::Down),
            3 => Some(Self::Middle),
            _ => None,
        }
    }
}

/// 0 for a stick deflection within `STICK_DEADZONE` of centre, otherwise the deflection.
pub fn deadzone(stick: f32) -> f32 {
    if stick.abs() < STICK_DEADZONE {
        0.0
    } else {
        stick
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A frame with the right stick full right, the wheel full down, the right switch up and the
    /// left switch middle, the mouse at (-2, 3, 0) with its right button down, and W and B held.
    fn frame() -> [u8; 18] {
        // Channel values: 1684, 1024, 1024, 1024, and 364 for the wheel.
        let ch: [u64; 4] = [1684, 1024, 1024, 1024];
        let packed = ch[0] | ch[1] << 11 | ch[2] << 22 | ch[3] << 33 | (1 << 4 | 3 << 6) << 40;
        let mut b = [0; 18];
        b[..6].copy_from_slice(&packed.to_le_bytes()[..6]);
        b[6..8].copy_from_slice(&(-2i16).to_le_bytes());
        b[8..10].copy_from_slice(&3i16.to_le_bytes());
        b[13] = 1;
        b[14..16].copy_from_slice(&(1u16 | 1 << 15).to_le_bytes());
        b[16..18].copy_from_slice(&364u16.to_le_bytes());
        b
    }

    #[test]
    fn a_frame_reads_as_its_fields() {
        let raw = Raw::parse(&frame()).unwrap();
        let expected = Raw {
            channels: [660, 0, 0, 0, -660],
            right_switch: 1,
            left_switch: 3,
            mouse: [-2, 3, 0],
            mouse_left: false,
            mouse_right: true,
            keys: 1 | 1 << 15,
        };
        assert_eq!(raw, expected);
        let dr16 = Dr16::parse(&frame()).unwrap();
        assert_eq!((dr16.right_x, dr16.right_y, dr16.wheel), (0.0, -1.0, -1.0));
        assert!(matches!(dr16.right_switch, Switch::Up));
        assert!(matches!(dr16.left_switch, Switch::Middle));
        assert_eq!((dr16.mouse_x, dr16.mouse_y), (-2, 3));
        assert!(dr16.held(Key::W) && dr16.held(Key::B) && dr16.held(Key::MouseRight));
        assert!(!dr16.held(Key::S) && !dr16.held(Key::MouseLeft));
    }

    #[test]
    fn both_sticks_use_forward_x_and_left_y_without_changing_the_wire_channels() {
        let mut raw = Raw::parse(&frame()).unwrap();
        for (channels, expected) in [
            ([0, 660, 0, 660, 0], [1.0, 0.0, 1.0, 0.0]),
            ([-660, 0, -660, 0, 0], [0.0, 1.0, 0.0, 1.0]),
            ([660, -660, 660, -660, 0], [-1.0, -1.0, -1.0, -1.0]),
        ] {
            raw.channels = channels;
            let remote = Dr16::from_raw(&raw).unwrap();
            assert_eq!(
                [remote.right_x, remote.right_y, remote.left_x, remote.left_y],
                expected
            );
            assert_eq!(raw.channels, channels);
        }
    }

    #[test]
    fn a_channel_out_of_range_or_a_bad_switch_is_rejected() {
        let good = Raw::parse(&frame()).unwrap();
        assert!(Dr16::from_raw(&good).is_some());
        let wide = Raw {
            channels: [661, 0, 0, 0, 0],
            ..good
        };
        let no_switch = Raw {
            left_switch: 0,
            ..good
        };
        assert!(Dr16::from_raw(&wide).is_none());
        assert!(Dr16::from_raw(&no_switch).is_none());
        assert!(Raw::parse(&frame()[..17]).is_none());
    }

    #[test]
    fn a_corrupt_frame_parses_but_is_not_valid() {
        assert!(Raw::parse(&frame()).unwrap().is_valid());
        let mut wide = frame();
        wide[16..18].copy_from_slice(&1685u16.to_le_bytes());
        assert!(!Raw::parse(&wide).unwrap().is_valid());
        let mut no_switch = frame();
        no_switch[5] &= 0x0F;
        assert!(!Raw::parse(&no_switch).unwrap().is_valid());
    }
}
