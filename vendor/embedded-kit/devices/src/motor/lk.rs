//! LingKong frames use 0x140 + motor ID for both commands and replies. Broadcast commands share
//! 0x280 for IDs 1 to 4.

use super::{RotorCounter, dji_uses, signed_turn_rad};
use crate::Expiring;
use can_frame::{Frame, Use};
use core::f32::consts::TAU;
use embassy_time::{Duration, Instant};
use validate::check;

/// An LK motor's reply to a torque command, in its model's range.
#[derive(Clone, Copy)]
pub struct LkMultiFeedback {
    /// Output shaft, absolute, within ±π.
    pub angle_rad: f32,
    /// Output shaft.
    pub velocity_rad_s: f32,
    pub torque_nm: f32,
    pub temperature_c: i8,
}

/// Broadcast torque uses ±2047 across ±`TORQUE_MAX_NM`; feedback current uses the same scale. No
/// enable is sent. Reply decoding follows LK protocol V2.36: 0x140 + ID, speed in output-shaft
/// degrees per second. This broadcast path has not run on hardware; its torque and speed scales
/// require bench checks.
macro_rules! lk_multi {
    ($(#[$doc:meta])* $name:ident, torque_max_nm: $t:expr $(,)?) => {
        $(#[$doc])*
        pub struct $name {
            id: u16,
            feedback: Expiring<LkMultiFeedback>,
        }

        impl $name {
            pub const TORQUE_MAX_NM: f32 = $t;

            /// `id` is set with LK's configuration tool. Only 1 to 4, the multi-motor frame's.
            pub const fn new(id: u16, timeout: Duration) -> Self {
                assert!(id >= 1 && id <= 4);
                Self { id, feedback: Expiring::new(timeout) }
            }

            /// The ID set with LK's tool: its slot in `lk_multi_command` is `id - 1`.
            pub const fn id(&self) -> u16 {
                self.id
            }

            /// The IDs it uses: its slot of 0x280, and its replies, 0x140 + ID.
            pub const fn uses(&self) -> [Use; 2] {
                dji_uses(0x280, self.id, 0x140 + self.id)
            }

            /// Its slot's raw value in `lk_multi_command`: ±2047 across ±`TORQUE_MAX_NM`,
            /// clamped.
            pub fn raw_torque(torque_nm: f32) -> i16 {
                check!(
                    torque_nm.abs() <= Self::TORQUE_MAX_NM,
                    "LK command {} Nm: NaN or past +-{} Nm",
                    torque_nm,
                    Self::TORQUE_MAX_NM
                );
                let torque_nm = torque_nm.clamp(-Self::TORQUE_MAX_NM, Self::TORQUE_MAX_NM);
                (torque_nm / Self::TORQUE_MAX_NM * 2047.0) as i16
            }

            /// The shortcut for four of this model: `torques_nm[i]` goes to ID i + 1, through
            /// `lk_multi_command`.
            pub fn command(torques_nm: [f32; 4]) -> Frame {
                lk_multi_command(torques_nm.map(Self::raw_torque))
            }

            /// The latest feedback `receive` kept, `None` before the first and once it is `timeout` old.
            pub fn feedback(&self, now: Instant) -> Option<&LkMultiFeedback> {
                self.feedback.get(now)
            }

            /// Keeps the frame's feedback if it is this motor's reply to a torque command (0xA1)
            /// or a state read (0x9C), and says whether it was; ignores any other frame.
            pub fn receive(&mut self, frame: &Frame, at: Instant) -> bool {
                if frame.id() != 0x140 + self.id || !lk_reply_is_known(frame) {
                    return false;
                }
                let Some(feedback) = lk_multi_decode(frame, Self::TORQUE_MAX_NM) else {
                    return false;
                };
                self.feedback.update(feedback, at);
                true
            }
        }
    };
}

lk_multi!(
    Lk4010,
    torque_max_nm: 3.0,
);

lk_multi!(
    Lk8016,
    torque_max_nm: 6.0,
);

lk_multi!(
    Lk9015,
    torque_max_nm: 12.0,
);

/// The multi-motor torque frame, 0x280, for the LK motors with IDs 1 to 4 on a bus: `raw[i]` goes
/// to ID i + 1, each from its model's `raw_torque` or `raw_current`, so models mix in one frame.
/// Each frame sets all four; pass 0 for an unused slot. Little-endian. From LK's protocol sheet;
/// unverified here.
pub fn lk_multi_command(raw: [i16; 4]) -> Frame {
    let mut data = [0; 8];
    for (slot, raw) in data.as_chunks_mut::<2>().0.iter_mut().zip(raw) {
        *slot = raw.to_le_bytes();
    }
    Frame::from_array(0x280, data)
}

/// A reply to a torque command or a state read, of any ID: the caller checks it is the motor's.
fn lk_multi_decode(frame: &Frame, torque_max_nm: f32) -> Option<LkMultiFeedback> {
    let b = frame.data();
    if b.len() != 8 || !matches!(b[0], 0xA1 | 0x9C) {
        return None;
    }
    // Little-endian: temperature i8, current i16 on the command's scale, speed i16 in degrees per
    // second, encoder u16.
    let current = i16::from_le_bytes([b[2], b[3]]);
    check_lk_current(frame.id(), current);
    let speed_deg_s = i16::from_le_bytes([b[4], b[5]]);
    let encoder = u16::from_le_bytes([b[6], b[7]]);
    Some(LkMultiFeedback {
        angle_rad: signed_turn_rad(f32::from(encoder) / 65536.0),
        velocity_rad_s: f32::from(speed_deg_s).to_radians(),
        torque_nm: f32::from(current) / 2047.0 * torque_max_nm,
        temperature_c: b[1] as i8,
    })
}

/// Whether a frame on an LK motor's ID is one of the 8-byte replies LK's protocol V2.36 lists for
/// the commands sent here, or their echoes.
fn lk_reply_is_known(frame: &Frame) -> bool {
    let b = frame.data();
    check!(
        b.len() == 8 && matches!(b[0], 0x80 | 0x81 | 0x88 | 0x9A | 0x9B | 0x9C | 0xA1),
        "LK at {=u16}: a {=usize}-byte frame, first byte {=u8:#x}, not a reply LK lists",
        frame.id(),
        b.len(),
        b.first().copied().unwrap_or(0)
    )
}

/// Checks a reply's current is within ±2048, the torque command's range on every LK model.
fn check_lk_current(id: u16, current: i16) {
    check!(
        current.unsigned_abs() <= 2048,
        "LK at {=u16}: current {=i16}, past +-2048",
        id,
        current
    );
}

/// A LingKong (LK) MF9025, commanded in torque-current mode. Direct drive with an absolute
/// single-turn encoder. It must be switched on once with `enable`, and it replies to each command
/// with its state. There are two ways to command it: `command`, a frame for this motor alone, or
/// `command_multi`, one frame for the LK motors with IDs 1 to 4 on a bus. Either way it replies
/// on its own ID in the same format.
///
/// Unverified on this motor: the encoder's resolution (16-bit assumed; some MF versions are
/// 14-bit) and the torque constant, so it is commanded in amps.
pub struct Lk9025 {
    id: u16,
    feedback: Expiring<Lk9025Feedback>,
}

#[derive(Clone, Copy)]
pub struct Lk9025Feedback {
    /// Absolute, within ±π. The zero is set with LK's configuration tool.
    pub angle_rad: f32,
    pub velocity_rad_s: f32,
    pub current_a: f32,
    pub temperature_c: i8,
}

impl Lk9025 {
    pub const CURRENT_MAX_A: f32 = 16.5;

    /// `id` is set with LK's configuration tool, 1 to 32. Commands and replies both use 0x140 +
    /// `id`; the reply's first byte repeats the command's.
    pub const fn new(id: u16, timeout: Duration) -> Self {
        assert!(id >= 1 && id <= 32);
        Self {
            id,
            feedback: Expiring::new(timeout),
        }
    }

    /// Switches the motor on. Until then it ignores torque commands.
    pub fn enable(&self) -> Frame {
        Frame::from_array(0x140 + self.id, [0x88, 0, 0, 0, 0, 0, 0, 0])
    }

    /// Torque-current command for this motor alone, 0xA1 on its own ID, clamped to
    /// ±`CURRENT_MAX_A`.
    pub fn command(&self, current_a: f32) -> Frame {
        let [lo, hi] = Self::raw_current(current_a).to_le_bytes();
        Frame::from_array(0x140 + self.id, [0xA1, 0, 0, 0, lo, hi, 0, 0])
    }

    /// Its slot's raw value in `lk_multi_command`, at ID 1 to 4: ±2048 across ±`CURRENT_MAX_A`,
    /// clamped, as `command`'s.
    pub fn raw_current(current_a: f32) -> i16 {
        check!(
            current_a.abs() <= Self::CURRENT_MAX_A,
            "MF9025 command {} A: NaN or past 16.5 A",
            current_a
        );
        let current_a = current_a.clamp(-Self::CURRENT_MAX_A, Self::CURRENT_MAX_A);
        (current_a / Self::CURRENT_MAX_A * 2048.0) as i16
    }

    /// The shortcut for four of this model: `currents_a[i]` goes to ID i + 1, through
    /// `lk_multi_command`.
    pub fn command_multi(currents_a: [f32; 4]) -> Frame {
        lk_multi_command(currents_a.map(Self::raw_current))
    }

    /// The latest feedback `receive` kept, `None` before the first and once it is `timeout` old.
    pub fn feedback(&self, now: Instant) -> Option<&Lk9025Feedback> {
        self.feedback.get(now)
    }

    /// When its latest feedback arrived, fresh or not, for `Revive`.
    pub fn received_at(&self) -> Option<Instant> {
        self.feedback.received_at()
    }

    /// Keeps the frame's feedback if it is this motor's, and says whether it was; ignores any
    /// other frame.
    pub fn receive(&mut self, frame: &Frame, at: Instant) -> bool {
        let Some(feedback) = self.decode(frame) else {
            return false;
        };
        self.feedback.update(feedback, at);
        true
    }

    fn decode(&self, frame: &Frame) -> Option<Lk9025Feedback> {
        let b = frame.data();
        if frame.id() != 0x140 + self.id || !lk_reply_is_known(frame) || b[0] != 0xA1 {
            return None;
        }
        // Little-endian: temperature i8, current i16 with ±2048 across ±`CURRENT_MAX_A`, speed
        // i16 in degrees per second, encoder u16.
        let current = i16::from_le_bytes([b[2], b[3]]);
        check_lk_current(frame.id(), current);
        let speed_deg_s = i16::from_le_bytes([b[4], b[5]]);
        let encoder = u16::from_le_bytes([b[6], b[7]]);
        Some(Lk9025Feedback {
            angle_rad: signed_turn_rad(f32::from(encoder) / 65536.0),
            velocity_rad_s: f32::from(speed_deg_s).to_radians(),
            current_a: f32::from(current) / 2048.0 * Self::CURRENT_MAX_A,
            temperature_c: b[1] as i8,
        })
    }
}

/// MG4010 commands use torque current and require enable/recovery. Replies share the command ID.
///
/// Encoder angle is read at the output shaft with the 10:1 gear configured in the LK tool. Dividing
/// by the gear made the sentry loader move ten times the requested step on the bench. Speed is also
/// read at the output, but still needs measurement. Turn counting spans encoder wraps. The torque
/// constant is unverified, so commands use amps.
pub struct Mg4010 {
    id: u16,
    rotor: RotorCounter,
    feedback: Expiring<Mg4010Feedback>,
    /// The last status read's motor and error states, `None` before the first.
    status: Option<(u8, u8)>,
}

#[derive(Clone, Copy)]
pub struct Mg4010Feedback {
    /// Output shaft, counted across encoder turns since the first frame received, which is 0.
    pub angle_rad: f32,
    /// Output shaft.
    pub velocity_rad_s: f32,
    pub current_a: f32,
    pub temperature_c: i8,
}

impl Mg4010 {
    /// Command and reply full scale: ±2048 spans ±33 A.
    pub const CURRENT_MAX_A: f32 = 33.0;
    /// The MG4010E-i10's no-load 320 rpm at the output, 1920 degrees a second, and a quarter
    /// more. A rotor-side speed would pass it at an eighth of the output's top speed.
    const SPEED_MAX_DEG_S: u16 = 2400;

    /// LK tool IDs 1 to 32; both command and reply use 0x140 + `id`.
    pub const fn new(id: u16, timeout: Duration) -> Self {
        assert!(id >= 1 && id <= 32);
        Self {
            id,
            rotor: RotorCounter::new(65536),
            feedback: Expiring::new(timeout),
            status: None,
        }
    }

    /// The ID it is sent on and replies on, 0x140 + `id`.
    pub const fn can_id(&self) -> u16 {
        0x140 + self.id
    }

    /// The one ID it uses, both ways.
    pub const fn uses(&self) -> [Use; 1] {
        [Use::Frame {
            id: 0x140 + self.id,
            fd_tolerant: false,
        }]
    }

    /// Status-query cadence in 1 ms ticks.
    pub const STATUS_EVERY_TICKS: u32 = 100;

    /// Switches the motor on. Until then it ignores torque commands.
    pub fn enable(&self) -> Frame {
        Frame::from_array(0x140 + self.id, [0x88, 0, 0, 0, 0, 0, 0, 0])
    }

    /// Send clear-error before enable.
    pub fn clear_error(&self) -> Frame {
        Frame::from_array(0x140 + self.id, [0x9B, 0, 0, 0, 0, 0, 0, 0])
    }

    /// Asks its status, 0x9A, which `receive` keeps for `running`.
    pub fn status_query(&self) -> Frame {
        Frame::from_array(0x140 + self.id, [0x9A, 0, 0, 0, 0, 0, 0, 0])
    }

    /// LK protocol V2.36: state 0x00 is on, 0x10 off; error state zero means healthy. Assumed
    /// running before the first status reply.
    pub fn running(&self) -> bool {
        self.status
            .is_none_or(|(motor_state, error_state)| motor_state == 0x00 && error_state == 0)
    }

    /// Torque-current command, 0xA1, clamped to ±`CURRENT_MAX_A`.
    pub fn command(&self, current_a: f32) -> Frame {
        check!(
            current_a.abs() <= Self::CURRENT_MAX_A,
            "MG4010 command {} A: NaN or past 33 A",
            current_a
        );
        let current_a = current_a.clamp(-Self::CURRENT_MAX_A, Self::CURRENT_MAX_A);
        let raw = (current_a / Self::CURRENT_MAX_A * 2048.0) as i16;
        let [lo, hi] = raw.to_le_bytes();
        Frame::from_array(0x140 + self.id, [0xA1, 0, 0, 0, lo, hi, 0, 0])
    }

    /// The latest feedback `receive` kept, `None` before the first and once it is `timeout` old.
    pub fn feedback(&self, now: Instant) -> Option<&Mg4010Feedback> {
        self.feedback.get(now)
    }

    /// When its latest feedback arrived, fresh or not, for `Revive`.
    pub fn received_at(&self) -> Option<Instant> {
        self.feedback.received_at()
    }

    /// Keeps the frame's feedback if it is this motor's reply to a command (0xA1) or a state read
    /// (0x9C), and says whether it was. A status reply (0x9A) is kept for `running` but is no
    /// feedback, so it says false; any other frame, the enable's echo among them, is ignored.
    pub fn receive(&mut self, frame: &Frame, at: Instant) -> bool {
        let b = frame.data();
        if frame.id() != 0x140 + self.id || !lk_reply_is_known(frame) {
            return false;
        }
        if b[0] == 0x9A {
            // Temperature, voltage and current, then the motor's and the error's states.
            check!(
                matches!(b[6], 0x00 | 0x10),
                "MG4010 {=u16}: motor state {=u8:#x}, neither on (0) nor off (0x10)",
                self.id,
                b[6]
            );
            check!(
                b[7] == 0,
                "MG4010 {=u16}: error flags {=u8:#b}",
                self.id,
                b[7]
            );
            self.status = Some((b[6], b[7]));
            return false;
        }
        let Some(feedback) = self.decode(frame) else {
            return false;
        };
        self.feedback.update(feedback, at);
        true
    }

    fn decode(&mut self, frame: &Frame) -> Option<Mg4010Feedback> {
        let b = frame.data();
        if frame.id() != 0x140 + self.id || b.len() != 8 || !matches!(b[0], 0xA1 | 0x9C) {
            return None;
        }
        // Little-endian: temperature i8, current i16 with ±2048 across ±`CURRENT_MAX_A`, the
        // rotor's speed i16 in degrees per second, encoder u16.
        let current = i16::from_le_bytes([b[2], b[3]]);
        let speed_deg_s = i16::from_le_bytes([b[4], b[5]]);
        let encoder = u16::from_le_bytes([b[6], b[7]]);
        check_lk_current(frame.id(), current);
        check!(
            speed_deg_s.unsigned_abs() <= Self::SPEED_MAX_DEG_S,
            "MG4010 {=u16}: {=i16} deg/s, past its output's: is the speed the rotor's?",
            self.id,
            speed_deg_s
        );
        let rotor_turns = self.rotor.count(encoder);
        Some(Mg4010Feedback {
            angle_rad: rotor_turns * TAU,
            velocity_rad_s: f32::from(speed_deg_s).to_radians(),
            current_a: f32::from(current) / 2048.0 * Self::CURRENT_MAX_A,
            temperature_c: b[1] as i8,
        })
    }
}

/// One transaction in flight because replies share the command ID. Lifecycle requests survive a
/// full transmit queue; torque uses the latest request. Call `enqueued` only after the transport
/// accepts the frame.
pub struct Mg4010Session {
    revive: super::Revive,
    enable_next: bool,
    pending: Option<Frame>,
    awaiting_since: Option<Instant>,
}

impl Mg4010Session {
    /// An LK reply shares the command's ID. Overlapping commands and replies caused bus-off on
    /// the sentry's MG4010 (commit 4e94401). Wait for a reply, or 10 ms.
    pub const REPLY_TIMEOUT: Duration = Duration::from_millis(10);

    pub const NEW: Self = Self {
        revive: super::Revive::NEW,
        enable_next: false,
        pending: None,
        awaiting_since: None,
    };

    /// Selects a lifecycle command without consuming it or starting its retry interval. `tick`
    /// paces the status query; `now` times recovery.
    pub fn prepare(&mut self, motor: &Mg4010, tick: u32, now: Instant) {
        if self.pending.is_some() {
            return;
        }
        let mut revive = self.revive;
        self.pending = if tick.is_multiple_of(Mg4010::STATUS_EVERY_TICKS) {
            Some(motor.status_query())
        } else if self.enable_next {
            Some(motor.enable())
        } else if revive.due(now, motor.received_at(), Some(motor.running())) {
            Some(motor.clear_error())
        } else {
            None
        };
    }

    /// The frame to try, or none while waiting for a reply. Queue rejection changes no state.
    pub fn command(&self, motor: &Mg4010, now: Instant, current_a: f32) -> Option<Frame> {
        let awaiting = self
            .awaiting_since
            .is_some_and(|sent| now.saturating_duration_since(sent) < Self::REPLY_TIMEOUT);
        (!awaiting).then(|| self.pending.unwrap_or_else(|| motor.command(current_a)))
    }

    /// The transport accepted the offered frame. This is queue acceptance, not a bus completion;
    /// the reply timeout also bounds a missing reply when transmission fails later.
    /// `accepted_at` must be sampled at acceptance, not reused from the control tick.
    pub fn enqueued(&mut self, accepted_at: Instant) {
        if let Some(frame) = self.pending.take() {
            match frame.data()[0] {
                0x9B => {
                    self.revive.last = Some(accepted_at);
                    self.enable_next = true;
                }
                0x88 => self.enable_next = false,
                _ => {}
            }
        }
        self.awaiting_since = Some(accepted_at);
    }

    /// Only a known reply received at or after the outstanding command can release it.
    pub fn receive(&mut self, motor: &Mg4010, frame: &Frame, at: Instant) {
        if frame.id() == motor.can_id()
            && frame.data().len() == 8
            && matches!(
                frame.data()[0],
                0x80 | 0x81 | 0x88 | 0x9A | 0x9B | 0x9C | 0xA1
            )
            && self.awaiting_since.is_some_and(|sent| at >= sent)
        {
            self.awaiting_since = None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TIMEOUT: Duration = Duration::from_millis(100);
    const T0: Instant = Instant::from_millis(0);

    #[test]
    fn the_reply_window_starts_at_acceptance_after_a_delayed_control_tick() {
        let motor = Mg4010::new(1, TIMEOUT);
        let mut session = Mg4010Session::NEW;
        let sampled = Instant::from_millis(100);
        let accepted = Instant::from_millis(120);
        assert!(session.command(&motor, sampled, 0.0).is_some());
        session.enqueued(accepted);
        assert!(
            session
                .command(&motor, Instant::from_millis(121), 0.0)
                .is_none()
        );
        assert!(
            session
                .command(&motor, Instant::from_millis(129), 0.0)
                .is_none()
        );
        assert!(
            session
                .command(&motor, Instant::from_millis(130), 0.0)
                .is_some()
        );
    }

    #[test]
    fn rejected_lifecycle_frames_retry_without_starting_a_reply_wait() {
        let ms = |tick: u32| Instant::from_millis(u64::from(tick));
        let motor = Mg4010::new(1, TIMEOUT);
        let mut session = Mg4010Session::NEW;
        // A full queue for longer than the revive interval must keep clear-error ahead of enable.
        for tick in 1..=1200 {
            session.prepare(&motor, tick, ms(tick));
            assert_eq!(
                session.command(&motor, ms(tick), 0.0),
                Some(motor.clear_error())
            );
        }
        session.enqueued(ms(1200));
        assert!(session.command(&motor, ms(1201), 0.0).is_none());
        session.receive(&motor, &motor.clear_error(), ms(1200));
        for tick in 1201..=1301 {
            session.prepare(&motor, tick, ms(tick));
            assert_eq!(session.command(&motor, ms(tick), 0.0), Some(motor.enable()));
        }
        session.enqueued(ms(1301));
        session.receive(&motor, &motor.enable(), ms(1301));
        session.prepare(&motor, 1302, ms(1302));
        assert_eq!(
            session.command(&motor, ms(1302), 1.0),
            Some(motor.command(1.0))
        );
        // Recovery is rate limited from acceptance, not its first rejected attempt.
        session.prepare(&motor, 2201, ms(2201));
        assert_eq!(
            session.command(&motor, ms(2201), 0.0),
            Some(motor.clear_error())
        );
    }

    #[test]
    fn a_rejected_torque_is_replaced_by_the_latest_current() {
        let motor = Mg4010::new(1, TIMEOUT);
        let session = Mg4010Session::NEW;
        assert_eq!(session.command(&motor, T0, 2.0), Some(motor.command(2.0)));
        assert_eq!(session.command(&motor, T0, 0.0), Some(motor.command(0.0)));
    }

    #[test]
    fn only_a_valid_reply_from_after_the_command_releases_it() {
        let ms = Instant::from_millis;
        let motor = Mg4010::new(1, TIMEOUT);
        let mut session = Mg4010Session::NEW;
        session.enqueued(ms(100));
        for reply in [
            Frame::new(0x142, motor.enable().data()).unwrap(),
            Frame::new(0x141, &[0x88]).unwrap(),
            Frame::new(0x141, &[0x55; 8]).unwrap(),
        ] {
            session.receive(&motor, &reply, ms(101));
            assert!(session.command(&motor, ms(101), 0.0).is_none());
        }
        session.receive(&motor, &motor.enable(), ms(99));
        assert!(session.command(&motor, ms(101), 0.0).is_none());
        session.receive(&motor, &motor.enable(), ms(100));
        assert!(session.command(&motor, ms(101), 0.0).is_some());
        // Without a reply, the wait ends after `REPLY_TIMEOUT`.
        session.enqueued(ms(200));
        assert!(session.command(&motor, ms(209), 0.0).is_none());
        assert!(session.command(&motor, ms(210), 0.0).is_some());
    }

    #[test]
    fn lk_models_mix_in_0x280_each_scaled_to_its_torque_and_read_back_in_nm() {
        let frame = lk_multi_command([
            Lk4010::raw_torque(1.5),
            Lk8016::raw_torque(-100.0),
            Lk9015::raw_torque(3.0),
            Lk9025::raw_current(16.5 / 2.0),
        ]);
        assert_eq!(frame.id(), 0x280);
        let raw: [i16; 4] = core::array::from_fn(|i| {
            i16::from_le_bytes([frame.data()[2 * i], frame.data()[2 * i + 1]])
        });
        assert_eq!(raw, [1023, -2047, 511, 1024]);
        assert!(matches!(
            Lk9015::new(3, TIMEOUT).uses()[1],
            Use::Frame { id: 0x143, .. }
        ));
        // A reply to ID 2: all its torque, 360 deg/s, a quarter turn.
        let mut motor = Lk8016::new(2, TIMEOUT);
        let [c0, c1] = 2047i16.to_le_bytes();
        let [s0, s1] = 360i16.to_le_bytes();
        let [e0, e1] = 16384u16.to_le_bytes();
        let reply = |cmd: u8| Frame::new(0x142, &[cmd, 30, c0, c1, s0, s1, e0, e1]).unwrap();
        assert!(!motor.receive(&reply(0x9A), T0));
        assert!(!Lk8016::new(1, TIMEOUT).receive(&reply(0xA1), T0));
        assert!(motor.receive(&reply(0xA1), T0));
        let feedback = motor.feedback(T0).unwrap();
        assert_eq!(feedback.torque_nm, 6.0);
        assert!((feedback.velocity_rad_s - TAU).abs() < 1e-5);
        assert!((feedback.angle_rad - core::f32::consts::FRAC_PI_2).abs() < 1e-6);
        assert_eq!(feedback.temperature_c, 30);
    }

    /// An MG4010 reply to a torque command: this current, output speed and encoder.
    fn mg4010_reply(id: u16, current: i16, speed_deg_s: i16, encoder: u16) -> Frame {
        let [c0, c1] = current.to_le_bytes();
        let [s0, s1] = speed_deg_s.to_le_bytes();
        let [e0, e1] = encoder.to_le_bytes();
        Frame::new(0x140 + id, &[0xA1, 30, c0, c1, s0, s1, e0, e1]).unwrap()
    }

    #[test]
    fn the_mg4010_reads_its_output_shaft_and_counts_encoder_turns() {
        let mut motor = Mg4010::new(1, TIMEOUT);
        assert!(motor.feedback(T0).is_none());
        // Another motor's reply and the enable's echo are not this one's.
        assert!(!motor.receive(&mg4010_reply(2, 0, 0, 0), T0));
        let echo = Frame::new(0x141, &[0x88, 0, 0, 0, 0, 0, 0, 0]).unwrap();
        assert!(!motor.receive(&echo, T0));
        assert!(motor.receive(&mg4010_reply(1, 1024, 3600, 65000), T0));
        let first = *motor.feedback(T0).unwrap();
        assert_eq!(first.angle_rad, 0.0);
        // Its speed and encoder are the output's already: no gear.
        assert!((first.velocity_rad_s - 3600.0f32.to_radians()).abs() < 1e-3);
        assert_eq!(first.current_a, 16.5);
        assert_eq!(first.temperature_c, 30);
        // Across the encoder's wrap, 1036 counts forward: a sixty-fourth of an output turn.
        motor.receive(&mg4010_reply(1, 0, 0, 500), T0);
        let turned = motor.feedback(T0).unwrap().angle_rad;
        assert!((turned - 1036.0 / 65536.0 * TAU).abs() < 1e-6, "{turned}");
        // And back across it.
        motor.receive(&mg4010_reply(1, 0, 0, 65000), T0);
        assert!(motor.feedback(T0).unwrap().angle_rad.abs() < 1e-6);
    }

    #[test]
    fn the_mg4010_command_is_0xa1_with_its_current_clamped() {
        let motor = Mg4010::new(1, TIMEOUT);
        let frame = motor.command(16.5);
        assert_eq!(frame.id(), 0x141);
        assert_eq!(frame.data(), &[0xA1, 0, 0, 0, 0x00, 0x04, 0, 0]);
        let clamped = motor.command(100.0);
        assert_eq!(&clamped.data()[4..6], &2048i16.to_le_bytes());
    }

    #[test]
    fn an_mg4010_status_read_is_kept_for_running_and_is_no_feedback() {
        let mut motor = Mg4010::new(1, TIMEOUT);
        assert!(motor.running());
        assert_eq!(motor.status_query().data()[0], 0x9A);
        assert_eq!(motor.clear_error().data()[0], 0x9B);
        let status = |motor_state, error_state| {
            Frame::new(0x141, &[0x9A, 30, 0, 0, 0, 0, motor_state, error_state]).unwrap()
        };
        // LK's protocol: 0x00 is on, 0x10 off.
        assert!(!motor.receive(&status(0x00, 0), T0));
        assert!(motor.running() && motor.feedback(T0).is_none());
        motor.receive(&status(0x10, 0), T0);
        assert!(!motor.running());
        motor.receive(&status(0x00, 0x08), T0);
        assert!(!motor.running());
    }

    #[test]
    fn lk_replies_outside_the_protocol_fail_a_check_each() {
        use crate::motor::failed_checks;
        let mg4010 = |motor: &mut Mg4010, data: [u8; 8]| {
            failed_checks(|| motor.receive(&Frame::new(0x141, &data).unwrap(), T0))
        };
        let mut motor = Mg4010::new(1, TIMEOUT);
        assert_eq!(
            failed_checks(|| assert!(motor.receive(&mg4010_reply(1, -2048, 2400, 0), T0))),
            0
        );
        assert_eq!(
            failed_checks(|| assert!(motor.receive(&mg4010_reply(1, 2049, 0, 0), T0))),
            1
        );
        assert_eq!(
            failed_checks(|| assert!(motor.receive(&mg4010_reply(1, 0, -2401, 0), T0))),
            1
        );
        assert_eq!(mg4010(&mut motor, [0x88, 0, 0, 0, 0, 0, 0, 0]), 0);
        assert_eq!(mg4010(&mut motor, [0x9A, 30, 0, 0, 0, 0, 0x10, 0]), 0);
        assert_eq!(mg4010(&mut motor, [0x9A, 30, 0, 0, 0, 0, 0x01, 0]), 1);
        assert_eq!(mg4010(&mut motor, [0x9A, 30, 0, 0, 0, 0, 0x00, 0x04]), 1);
        assert_eq!(mg4010(&mut motor, [0x55, 0, 0, 0, 0, 0, 0, 0]), 1);
        let short = Frame::new(0x141, &[0xA1; 7]).unwrap();
        assert_eq!(failed_checks(|| assert!(!motor.receive(&short, T0))), 1);

        let reply = |current: i16| {
            let [c0, c1] = current.to_le_bytes();
            Frame::new(0x141, &[0xA1, 30, c0, c1, 0, 0, 0, 0]).unwrap()
        };
        assert_eq!(
            failed_checks(|| assert!(Lk8016::new(1, TIMEOUT).receive(&reply(2048), T0))),
            0
        );
        assert_eq!(
            failed_checks(|| assert!(Lk8016::new(1, TIMEOUT).receive(&reply(-2049), T0))),
            1
        );
        assert_eq!(
            failed_checks(|| assert!(Lk9025::new(1, TIMEOUT).receive(&reply(-2049), T0))),
            1
        );
        let unknown = Frame::new(0x141, &[0x55; 8]).unwrap();
        assert_eq!(
            failed_checks(|| assert!(!Lk9025::new(1, TIMEOUT).receive(&unknown, T0))),
            1
        );
        assert_eq!(
            failed_checks(|| assert!(!Lk8016::new(1, TIMEOUT).receive(&unknown, T0))),
            1
        );
    }

    #[test]
    fn an_lk_command_nan_or_past_its_range_fails_a_check_each() {
        use crate::motor::failed_checks;
        let mg4010 = Mg4010::new(1, TIMEOUT);
        assert_eq!(failed_checks(|| mg4010.command(-33.0)), 0);
        assert_eq!(failed_checks(|| mg4010.command(f32::NAN)), 1);
        assert_eq!(failed_checks(|| Lk9025::new(1, TIMEOUT).command(16.6)), 1);
        assert_eq!(failed_checks(|| Lk9025::raw_current(-16.5)), 0);
        assert_eq!(failed_checks(|| Lk4010::raw_torque(3.1)), 1);
        assert_eq!(failed_checks(|| Lk4010::raw_torque(f32::INFINITY)), 1);
    }
}
