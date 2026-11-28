use super::{RotorCounter, dji_uses, rpm_to_rad_s, signed_turn_rad};
use crate::Expiring;
use can_frame::{Frame, Use};
use core::f32::consts::TAU;
use embassy_time::{Duration, Instant};
use validate::check;

/// The one command frame, 0x200, for the DJI ESCs (C620 or C610) with IDs 1 to 4 on a bus:
/// `raw[i]` goes to ESC ID i + 1. Each frame sets all four, so every such ESC on the bus must be in
/// the same frame; pass 0 for an unused slot. Each model scales its own slot: see `raw_current`.
pub fn dji_command(raw: [i16; 4]) -> Frame {
    let mut data = [0; 8];
    for (slot, raw) in data.as_chunks_mut::<2>().0.iter_mut().zip(raw) {
        *slot = raw.to_be_bytes();
    }
    Frame::from_array(0x200, data)
}

/// `dji_command`'s twin, 0x1FF, for the ESCs with IDs 5 to 8: `raw[i]` goes to ESC ID i + 5. A
/// GM6020's voltage frame shares the ID, so no GM6020 at IDs 1 to 4 may be on the bus with it.
pub fn dji_command_high(raw: [i16; 4]) -> Frame {
    let mut data = [0; 8];
    for (slot, raw) in data.as_chunks_mut::<2>().0.iter_mut().zip(raw) {
        *slot = raw.to_be_bytes();
    }
    Frame::from_array(0x1FF, data)
}

/// Whether a DJI reply on a motor's ID is the manuals' 8 bytes.
fn dji_reply_is_8_bytes(model: &str, frame: &Frame) -> bool {
    check!(
        frame.data().len() == 8,
        "{=str} at {=u16}: a {=usize}-byte reply",
        model,
        frame.id(),
        frame.data().len()
    )
}

/// Checks a DJI reply's fields against DJI's manuals: an angle within 8192 counts, a speed within
/// `rpm_max`, a current within its command's raw range, `current_max`.
fn check_dji_reply(
    model: &str,
    id: u16,
    angle: u16,
    rpm: i16,
    rpm_max: u16,
    current: i16,
    current_max: u16,
) {
    check!(
        angle < 8192,
        "{=str} at {=u16}: angle {=u16} of 8192",
        model,
        id,
        angle
    );
    check!(
        rpm.unsigned_abs() <= rpm_max,
        "{=str} at {=u16}: {=i16} rpm, past its no-load speed",
        model,
        id,
        rpm
    );
    check!(
        current.unsigned_abs() <= current_max,
        "{=str} at {=u16}: current {=i16}, past +-{=u16}",
        model,
        id,
        current,
        current_max
    );
}

/// Checks a C620's or a GM6020's temperature is below 125 °C, where both cut their output.
fn check_dji_temperature(model: &str, id: u16, temperature_c: u8) {
    check!(
        temperature_c < 125,
        "{=str} at {=u16}: {=u8} C, where it cuts its output",
        model,
        id,
        temperature_c
    );
}

/// A DJI M3508 through a C620 ESC. The ESC has no enable: it drives the current in the last
/// command it received.
///
/// The M3508 has no output-shaft encoder: it reports the rotor angle within one rotor turn. The
/// output angle is counted from rotor turns, so every one of this ESC's frames must go through
/// `receive`.
pub struct DjiM3508 {
    esc_id: u16,
    gear_ratio: f32,
    rotor: RotorCounter,
    feedback: Expiring<DjiM3508Feedback>,
}

#[derive(Clone, Copy)]
pub struct DjiM3508Feedback {
    /// Output shaft, counted across encoder turns since the first frame received, which is 0.
    pub angle_rad: f32,
    /// Within one rotor turn. The output shaft turns once per `gear_ratio` rotor turns.
    pub rotor_angle_rad: f32,
    /// Output shaft.
    pub velocity_rad_s: f32,
    pub current_a: f32,
    pub temperature_c: u8,
}

impl DjiM3508 {
    pub const CURRENT_MAX_A: f32 = 20.0;
    /// Rotor turns per output-shaft turn of the stock gearbox, about 19.2. Pass 1 for an M3508
    /// with the gearbox removed, as friction wheels use.
    pub const GEAR_RATIO: f32 = 3591.0 / 187.0;
    /// DJI's no-load 482 rpm at the output, as the rotor's, and a quarter more: a faster reply
    /// is a bad frame, or the wheel driven by something else.
    const ROTOR_RPM_MAX: u16 = 11_600;

    /// `esc_id` is set with the C620's button, 1 to 8: 1 to 4 are commanded in 0x200 and 5 to 8
    /// in 0x1FF.
    pub const fn new(esc_id: u16, gear_ratio: f32, timeout: Duration) -> Self {
        assert!(esc_id >= 1 && esc_id <= 8);
        Self {
            esc_id,
            gear_ratio,
            rotor: RotorCounter::new(8192),
            feedback: Expiring::new(timeout),
        }
    }

    /// The ID set with the C620's button: its slot in `dji_command` is `id - 1`, or in
    /// `dji_command_high` `id - 5`.
    pub const fn id(&self) -> u16 {
        self.esc_id
    }

    /// The IDs it uses: its slot of 0x200 or 0x1FF, and its feedback.
    pub const fn uses(&self) -> [Use; 2] {
        if self.esc_id <= 4 {
            dji_uses(0x200, self.esc_id, 0x200 + self.esc_id)
        } else {
            dji_uses(0x1FF, self.esc_id - 4, 0x200 + self.esc_id)
        }
    }

    /// This model's slot value for `dji_command`, clamped to ±`CURRENT_MAX_A`.
    pub fn raw_current(current_a: f32) -> i16 {
        check!(
            current_a.abs() <= Self::CURRENT_MAX_A,
            "M3508 command {} A: NaN or past 20 A",
            current_a
        );
        let current_a = current_a.clamp(-Self::CURRENT_MAX_A, Self::CURRENT_MAX_A);
        (current_a / Self::CURRENT_MAX_A * 16384.0) as i16
    }

    /// `dji_command` for four M3508s: `currents_a[i]` goes to ESC ID i + 1.
    pub fn command(currents_a: [f32; 4]) -> Frame {
        dji_command(currents_a.map(Self::raw_current))
    }

    /// The latest feedback `receive` kept, `None` before the first and once it is `timeout` old.
    pub fn feedback(&self, now: Instant) -> Option<&DjiM3508Feedback> {
        self.feedback.get(now)
    }

    /// Keeps the frame's feedback if it is this ESC's, and says whether it was; ignores any
    /// other frame.
    pub fn receive(&mut self, frame: &Frame, at: Instant) -> bool {
        let Some(feedback) = self.decode(frame) else {
            return false;
        };
        self.feedback.update(feedback, at);
        true
    }

    fn decode(&mut self, frame: &Frame) -> Option<DjiM3508Feedback> {
        if frame.id() != 0x200 + self.esc_id || !dji_reply_is_8_bytes("M3508", frame) {
            return None;
        }
        // Big-endian: angle u16 in 8192 counts per rotor turn, rotor rpm i16, current i16 with
        // ±16384 across ±20 A, temperature u8. At top speed the rotor turns about 0.15 of a turn
        // per millisecond, so a few missed frames still count correctly.
        let b = frame.data();
        let angle = u16::from_be_bytes([b[0], b[1]]);
        let rpm = i16::from_be_bytes([b[2], b[3]]);
        let current = i16::from_be_bytes([b[4], b[5]]);
        check_dji_reply(
            "M3508",
            frame.id(),
            angle,
            rpm,
            Self::ROTOR_RPM_MAX,
            current,
            16384,
        );
        check_dji_temperature("M3508", frame.id(), b[6]);
        let rotor_turns = self.rotor.count(angle);
        Some(DjiM3508Feedback {
            angle_rad: rotor_turns * TAU / self.gear_ratio,
            rotor_angle_rad: f32::from(angle) / 8192.0 * TAU,
            velocity_rad_s: rpm_to_rad_s(f32::from(rpm)) / self.gear_ratio,
            current_a: f32::from(current) / 16384.0 * Self::CURRENT_MAX_A,
            temperature_c: b[6],
        })
    }
}

/// A DJI M2006 through a C610 ESC. Like the C620, the ESC has no enable, shares its ID space and
/// command frame 0x200, and reports only the rotor angle, so every one of its frames must go
/// through `receive`.
pub struct DjiM2006 {
    esc_id: u16,
    rotor: RotorCounter,
    feedback: Expiring<DjiM2006Feedback>,
}

#[derive(Clone, Copy)]
pub struct DjiM2006Feedback {
    /// Output shaft, counted across encoder turns since the first frame received, which is 0.
    pub angle_rad: f32,
    /// Output shaft.
    pub velocity_rad_s: f32,
    pub current_a: f32,
}

impl DjiM2006 {
    /// The C610's limit.
    pub const CURRENT_MAX_A: f32 = 10.0;
    /// Rotor turns per output-shaft turn.
    pub const GEAR_RATIO: f32 = 36.0;
    /// DJI's no-load 500 rpm at the output, as the rotor's, and a quarter more.
    const ROTOR_RPM_MAX: u16 = 22_500;

    /// `esc_id` is set with the C610's button, 1 to 8: 1 to 4 are commanded in 0x200 and 5 to 8
    /// in 0x1FF, as the M3508.
    pub const fn new(esc_id: u16, timeout: Duration) -> Self {
        assert!(esc_id >= 1 && esc_id <= 8);
        Self {
            esc_id,
            rotor: RotorCounter::new(8192),
            feedback: Expiring::new(timeout),
        }
    }

    /// The ID set with the C610's button: its slot in `dji_command` is `id - 1`, or in
    /// `dji_command_high` `id - 5`.
    pub const fn id(&self) -> u16 {
        self.esc_id
    }

    /// The IDs it uses: its slot of 0x200 or 0x1FF, and its feedback.
    pub const fn uses(&self) -> [Use; 2] {
        if self.esc_id <= 4 {
            dji_uses(0x200, self.esc_id, 0x200 + self.esc_id)
        } else {
            dji_uses(0x1FF, self.esc_id - 4, 0x200 + self.esc_id)
        }
    }

    /// This model's slot value for `dji_command`, clamped to ±`CURRENT_MAX_A`. The C610 takes
    /// ±10000 across its range, not the C620's ±16384.
    pub fn raw_current(current_a: f32) -> i16 {
        check!(
            current_a.abs() <= Self::CURRENT_MAX_A,
            "M2006 command {} A: NaN or past 10 A",
            current_a
        );
        let current_a = current_a.clamp(-Self::CURRENT_MAX_A, Self::CURRENT_MAX_A);
        (current_a / Self::CURRENT_MAX_A * 10000.0) as i16
    }

    /// The latest feedback `receive` kept, `None` before the first and once it is `timeout` old.
    pub fn feedback(&self, now: Instant) -> Option<&DjiM2006Feedback> {
        self.feedback.get(now)
    }

    /// Keeps the frame's feedback if it is this ESC's, and says whether it was; ignores any
    /// other frame.
    pub fn receive(&mut self, frame: &Frame, at: Instant) -> bool {
        let Some(feedback) = self.decode(frame) else {
            return false;
        };
        self.feedback.update(feedback, at);
        true
    }

    fn decode(&mut self, frame: &Frame) -> Option<DjiM2006Feedback> {
        if frame.id() != 0x200 + self.esc_id || !dji_reply_is_8_bytes("M2006", frame) {
            return None;
        }
        // The C620's big-endian layout without the temperature: angle u16 in 8192 counts per
        // rotor turn, rotor rpm i16, current i16 with ±10000 across ±10 A. At top speed the
        // rotor turns about 0.3 of a turn per millisecond, so one missed frame is the most the
        // count survives.
        let b = frame.data();
        let angle = u16::from_be_bytes([b[0], b[1]]);
        let rpm = i16::from_be_bytes([b[2], b[3]]);
        let current = i16::from_be_bytes([b[4], b[5]]);
        check_dji_reply(
            "M2006",
            frame.id(),
            angle,
            rpm,
            Self::ROTOR_RPM_MAX,
            current,
            10000,
        );
        check!(
            b[6] == 0,
            "M2006 at {=u16}: byte 6 is {=u8}, which the C610's manual leaves empty",
            frame.id(),
            b[6]
        );
        let rotor_turns = self.rotor.count(angle);
        Some(DjiM2006Feedback {
            angle_rad: rotor_turns * TAU / Self::GEAR_RATIO,
            velocity_rad_s: rpm_to_rad_s(f32::from(rpm)) / Self::GEAR_RATIO,
            current_a: f32::from(current) / 10000.0 * Self::CURRENT_MAX_A,
        })
    }
}

/// A DJI GM6020 in current mode. Direct drive with an absolute single-turn encoder. Like the C620,
/// it drives the current in the last command it received and has no enable. Current mode needs
/// GM6020 firmware that supports it; older firmware takes only voltage commands, on 0x1FF.
pub struct Gm6020 {
    id: u16,
    feedback: Expiring<Gm6020Feedback>,
}

#[derive(Clone, Copy)]
pub struct Gm6020Feedback {
    /// Absolute, within ±π. The zero is fixed by the motor.
    pub angle_rad: f32,
    pub velocity_rad_s: f32,
    pub current_a: f32,
    pub temperature_c: u8,
}

impl Gm6020 {
    pub const CURRENT_MAX_A: f32 = 3.0;
    /// From DJI's specification; unmeasured here.
    pub const TORQUE_CONSTANT_NM_A: f32 = 0.741;
    /// The torque at `CURRENT_MAX_A`, by that constant.
    pub const TORQUE_MAX_NM: f32 = Self::CURRENT_MAX_A * Self::TORQUE_CONSTANT_NM_A;
    /// DJI's no-load 320 rpm, and a quarter more.
    const RPM_MAX: u16 = 400;

    /// `id` is set with the GM6020's switches, 1 to 7: 1 to 4 are commanded in 0x1FE and 5 to 7
    /// in 0x2FE. Its feedback, 0x204 + `id`, is the same ID as an M3508's at ESC ID 4 + `id`, so
    /// the two cannot share a bus at those IDs.
    pub const fn new(id: u16, timeout: Duration) -> Self {
        assert!(id >= 1 && id <= 7);
        Self {
            id,
            feedback: Expiring::new(timeout),
        }
    }

    /// The latest feedback `receive` kept, `None` before the first and once it is `timeout` old.
    pub fn feedback(&self, now: Instant) -> Option<&Gm6020Feedback> {
        self.feedback.get(now)
    }

    /// The ID set with its switches: its slot in `command` is `id - 1`, or in `command_high`
    /// `id - 5`.
    pub const fn id(&self) -> u16 {
        self.id
    }

    /// The IDs it uses: its slot of 0x1FE or 0x2FE, and its feedback.
    pub const fn uses(&self) -> [Use; 2] {
        if self.id <= 4 {
            dji_uses(0x1FE, self.id, 0x204 + self.id)
        } else {
            dji_uses(0x2FE, self.id - 4, 0x204 + self.id)
        }
    }

    /// The one current-mode command frame, 0x1FE, for the GM6020s with IDs 1 to 4 on a bus:
    /// `currents_a[i]` goes to ID i + 1. Each frame sets all four; pass 0 for an unused slot.
    /// Values beyond ±`CURRENT_MAX_A` are clamped.
    pub fn command(currents_a: [f32; 4]) -> Frame {
        Self::frame(0x1FE, currents_a)
    }

    /// 0x2FE commands GM6020 IDs 5 to 7; the fourth slot must be zero.
    pub fn command_high(currents_a: [f32; 3]) -> Frame {
        let [a, b, c] = currents_a;
        Self::frame(0x2FE, [a, b, c, 0.0])
    }

    fn frame(id: u16, currents_a: [f32; 4]) -> Frame {
        let mut data = [0; 8];
        for (slot, current_a) in data.as_chunks_mut::<2>().0.iter_mut().zip(currents_a) {
            check!(
                current_a.abs() <= Self::CURRENT_MAX_A,
                "GM6020 command {} A: NaN or past 3 A",
                current_a
            );
            let current_a = current_a.clamp(-Self::CURRENT_MAX_A, Self::CURRENT_MAX_A);
            let raw = (current_a / Self::CURRENT_MAX_A * 16384.0) as i16;
            *slot = raw.to_be_bytes();
        }
        Frame::from_array(id, data)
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

    fn decode(&self, frame: &Frame) -> Option<Gm6020Feedback> {
        if frame.id() != 0x204 + self.id || !dji_reply_is_8_bytes("GM6020", frame) {
            return None;
        }
        // Big-endian, as the C620's: angle u16 in 8192 counts per turn, rpm i16, current i16
        // with ±16384 across ±`CURRENT_MAX_A`, temperature u8.
        let b = frame.data();
        let angle = u16::from_be_bytes([b[0], b[1]]);
        let rpm = i16::from_be_bytes([b[2], b[3]]);
        let current = i16::from_be_bytes([b[4], b[5]]);
        check_dji_reply(
            "GM6020",
            frame.id(),
            angle,
            rpm,
            Self::RPM_MAX,
            current,
            16384,
        );
        check_dji_temperature("GM6020", frame.id(), b[6]);
        Some(Gm6020Feedback {
            angle_rad: signed_turn_rad(f32::from(angle) / 8192.0),
            velocity_rad_s: rpm_to_rad_s(f32::from(rpm)),
            current_a: f32::from(current) / 16384.0 * Self::CURRENT_MAX_A,
            temperature_c: b[6],
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TIMEOUT: Duration = Duration::from_millis(100);
    const T0: Instant = Instant::from_millis(0);
    use crate::motor::rad_s_to_rpm;

    /// A GM6020's feedback frame, as the motor sends it.
    fn gm6020_feedback(id: u16, angle_rad: f32, velocity_rad_s: f32) -> Frame {
        let counts = ((angle_rad / TAU).rem_euclid(1.0) * 8192.0) as u16;
        let rpm = rad_s_to_rpm(velocity_rad_s) as i16;
        let [a0, a1] = counts.to_be_bytes();
        let [r0, r1] = rpm.to_be_bytes();
        Frame::new(0x204 + id, &[a0, a1, r0, r1, 0, 0, 25, 0]).unwrap()
    }

    fn close(a: f32, b: f32, tolerance: f32) -> bool {
        (a - b).abs() < tolerance
    }

    #[test]
    fn feedback_is_gone_once_the_latest_reply_is_timeout_old() {
        let mut motor = Gm6020::new(1, TIMEOUT);
        motor.receive(&gm6020_feedback(1, 1.0, 0.0), T0);
        assert!(
            motor
                .feedback(T0 + TIMEOUT - Duration::from_micros(1))
                .is_some()
        );
        assert!(motor.feedback(T0 + TIMEOUT).is_none());
    }

    #[test]
    fn gm6020_keeps_only_its_own_latest_feedback() {
        let mut motor = Gm6020::new(1, TIMEOUT);
        assert!(motor.feedback(T0).is_none());
        motor.receive(&gm6020_feedback(1, 1.0, 2.0), T0);
        motor.receive(&gm6020_feedback(1, -1.0, 3.0), T0);
        // Another GM6020's and a DM4310's frames leave it as it was.
        motor.receive(&gm6020_feedback(2, 0.5, 0.0), T0);
        motor.receive(
            &Frame::new(0x11, &[0x11, 0x80, 0x00, 0x80, 0x08, 0x00, 30, 30]).unwrap(),
            T0,
        );
        let feedback = motor.feedback(T0).unwrap();
        assert!(
            close(feedback.angle_rad, -1.0, 1e-3),
            "{}",
            feedback.angle_rad
        );
        assert!(close(feedback.velocity_rad_s, 3.0, 0.11));
    }

    #[test]
    fn gm6020_command_fills_each_slot_and_saturates() {
        let frame = Gm6020::command([0.0, 1.5, 100.0, -100.0]);
        assert_eq!(frame.id(), 0x1FE);
        let raw = |i: usize| i16::from_be_bytes([frame.data()[2 * i], frame.data()[2 * i + 1]]);
        assert_eq!((raw(0), raw(1), raw(2), raw(3)), (0, 8192, 16384, -16384));
    }

    #[test]
    fn an_m2006_at_esc_5_to_8_is_commanded_in_0x1ff_and_heard_on_its_own_id() {
        let mut motor = DjiM2006::new(7, TIMEOUT);
        assert!(matches!(
            motor.uses(),
            [
                Use::Slot {
                    id: 0x1FF,
                    slot: 2,
                    ..
                },
                Use::Frame { id: 0x207, .. }
            ]
        ));
        assert!(!motor.receive(&Frame::new(0x203, &[0; 8]).unwrap(), T0));
        assert!(motor.receive(&Frame::new(0x207, &[0; 8]).unwrap(), T0));
    }

    #[test]
    fn a_gm6020_at_5_to_7_is_commanded_in_0x2fe_and_heard_on_0x204_plus_its_id() {
        let mut motor = Gm6020::new(5, TIMEOUT);
        assert!(matches!(
            motor.uses(),
            [
                Use::Slot {
                    id: 0x2FE,
                    slot: 0,
                    ..
                },
                Use::Frame { id: 0x209, .. }
            ]
        ));
        assert!(matches!(
            Gm6020::new(4, TIMEOUT).uses()[0],
            Use::Slot {
                id: 0x1FE,
                slot: 3,
                ..
            }
        ));
        let frame = Gm6020::command_high([1.5, 0.0, -100.0]);
        assert_eq!(frame.id(), 0x2FE);
        let raw = |i: usize| i16::from_be_bytes([frame.data()[2 * i], frame.data()[2 * i + 1]]);
        assert_eq!((raw(0), raw(1), raw(2), raw(3)), (8192, 0, -16384, 0));
        assert!(motor.receive(&gm6020_feedback(5, 1.0, 0.0), T0));
        assert!(!motor.receive(&gm6020_feedback(1, 1.0, 0.0), T0));
    }

    #[test]
    fn m3508_counts_rotor_turns_and_keeps_only_its_own_feedback() {
        let dji = |id: u16, angle: u16, rpm: i16| {
            let [a0, a1] = angle.to_be_bytes();
            let [r0, r1] = rpm.to_be_bytes();
            Frame::new(0x200 + id, &[a0, a1, r0, r1, 0, 0, 30, 0]).unwrap()
        };
        let mut motor = DjiM3508::new(1, DjiM3508::GEAR_RATIO, TIMEOUT);
        assert!(motor.feedback(T0).is_none());
        motor.receive(&dji(1, 8000, 0), T0);
        // 8000 to 100 is 292 counts forward across the rotor's wrap, not 7900 back.
        motor.receive(&dji(1, 100, 1000), T0);
        motor.receive(&dji(2, 4000, 0), T0);
        let feedback = motor.feedback(T0).unwrap();
        let expected_rad = 292.0 / 8192.0 * TAU / DjiM3508::GEAR_RATIO;
        assert!(
            close(feedback.angle_rad, expected_rad, 1e-6),
            "{}",
            feedback.angle_rad
        );
        assert!(close(
            feedback.velocity_rad_s,
            rpm_to_rad_s(1000.0) / DjiM3508::GEAR_RATIO,
            1e-4
        ));
    }

    #[test]
    fn an_m3508_at_esc_5_to_8_is_commanded_in_0x1ff_and_heard_on_its_own_id() {
        let motor = DjiM3508::new(5, DjiM3508::GEAR_RATIO, TIMEOUT);
        let [slot, feedback] = motor.uses();
        assert!(matches!(
            slot,
            Use::Slot {
                id: 0x1FF,
                slot: 0,
                ..
            }
        ));
        assert!(matches!(feedback, Use::Frame { id: 0x205, .. }));
        assert!(matches!(
            DjiM3508::new(4, 1.0, TIMEOUT).uses()[0],
            Use::Slot {
                id: 0x200,
                slot: 3,
                ..
            }
        ));
        let frame = dji_command_high([0, 0, 0, DjiM3508::raw_current(10.0)]);
        assert_eq!(frame.id(), 0x1FF);
        assert_eq!(frame.data()[6..8], 8192i16.to_be_bytes());
        let mut motor = motor;
        assert!(!motor.receive(&Frame::new(0x201, &[0; 8]).unwrap(), T0));
        assert!(motor.receive(&Frame::new(0x205, &[0; 8]).unwrap(), T0));
    }

    /// A C620's, C610's or GM6020's feedback frame, big-endian.
    fn dji_reply(id: u16, angle: u16, rpm: i16, current: i16, byte_6: u8) -> Frame {
        let [a0, a1] = angle.to_be_bytes();
        let [r0, r1] = rpm.to_be_bytes();
        let [c0, c1] = current.to_be_bytes();
        Frame::new(id, &[a0, a1, r0, r1, c0, c1, byte_6, 0]).unwrap()
    }

    #[test]
    fn dji_replies_outside_the_manuals_fail_a_check_each_and_are_still_read() {
        use crate::motor::failed_checks;
        let m3508 = |frame: Frame| {
            failed_checks(|| {
                assert!(DjiM3508::new(1, DjiM3508::GEAR_RATIO, TIMEOUT).receive(&frame, T0));
            })
        };
        assert_eq!(m3508(dji_reply(0x201, 8191, -11_600, -16384, 124)), 0);
        assert_eq!(m3508(dji_reply(0x201, 8192, 0, 0, 30)), 1);
        assert_eq!(m3508(dji_reply(0x201, 0, 11_601, 0, 30)), 1);
        assert_eq!(m3508(dji_reply(0x201, 0, 0, 16385, 30)), 1);
        assert_eq!(m3508(dji_reply(0x201, 0, 0, 0, 125)), 1);
        let short = Frame::new(0x201, &[0; 7]).unwrap();
        assert_eq!(
            failed_checks(|| assert!(!DjiM3508::new(1, 1.0, TIMEOUT).receive(&short, T0))),
            1
        );

        let m2006 =
            |frame: Frame| failed_checks(|| assert!(DjiM2006::new(1, TIMEOUT).receive(&frame, T0)));
        assert_eq!(m2006(dji_reply(0x201, 0, 22_500, 10000, 0)), 0);
        assert_eq!(m2006(dji_reply(0x201, 0, 22_501, 0, 0)), 1);
        assert_eq!(m2006(dji_reply(0x201, 0, 0, -10001, 0)), 1);
        assert_eq!(m2006(dji_reply(0x201, 0, 0, 0, 30)), 1);

        let gm6020 =
            |frame: Frame| failed_checks(|| assert!(Gm6020::new(1, TIMEOUT).receive(&frame, T0)));
        assert_eq!(gm6020(dji_reply(0x205, 0, -400, 16384, 30)), 0);
        assert_eq!(gm6020(dji_reply(0x205, 0, 401, 0, 30)), 1);
    }

    #[test]
    fn a_rotor_that_moves_near_half_a_turn_in_a_frame_fails_a_check() {
        use crate::motor::failed_checks;
        let mut motor = DjiM3508::new(1, DjiM3508::GEAR_RATIO, TIMEOUT);
        let turn = |motor: &mut DjiM3508, angle| {
            failed_checks(|| assert!(motor.receive(&dji_reply(0x201, angle, 0, 0, 30), T0)))
        };
        assert_eq!(turn(&mut motor, 0), 0);
        assert_eq!(turn(&mut motor, 3276), 0);
        assert_eq!(turn(&mut motor, 0), 0);
        assert_eq!(turn(&mut motor, 8192 - 3277), 1);
    }

    #[test]
    fn a_dji_command_nan_or_past_its_range_fails_a_check_and_is_still_sent() {
        use crate::motor::failed_checks;
        assert_eq!(
            failed_checks(|| assert_eq!(DjiM3508::raw_current(20.0), 16384)),
            0
        );
        assert_eq!(
            failed_checks(|| assert_eq!(DjiM3508::raw_current(-20.5), -16384)),
            1
        );
        assert_eq!(
            failed_checks(|| assert_eq!(DjiM3508::raw_current(f32::NAN), 0)),
            1
        );
        assert_eq!(
            failed_checks(|| assert_eq!(DjiM2006::raw_current(10.5), 10000)),
            1
        );
        assert_eq!(failed_checks(|| Gm6020::command([3.0, 0.0, 0.0, 0.0])), 0);
        assert_eq!(
            failed_checks(|| Gm6020::command([f32::NAN, 0.0, 9.0, 0.0])),
            2
        );
    }
}
