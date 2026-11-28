//! The DAMIAO motors. Each model's mode is set on the motor with the DAMIAO debug tool, and each
//! mode is one macro: `dm_mit!` for MIT mode, `dm_multi!` for one-to-four mode. A model is one
//! invocation, with its ranges; the frames are built and read by the functions below, shared by
//! every model in the mode.

use super::{dji_uses, rpm_to_rad_s, signed_turn_rad};
use crate::Expiring;
use can_frame::{Frame, Use};
use core::f32::consts::PI;
use embassy_time::{Duration, Instant};
use validate::check;

/// A DAMIAO motor's MIT feedback, in its model's ranges.
#[derive(Clone, Copy)]
pub struct DmMitFeedback {
    /// 0 disabled, 1 enabled, 8 over-voltage, 9 under-voltage, 0xA over-current, 0xB MOSFET
    /// over-temperature, 0xC rotor over-temperature, 0xD communication lost, 0xE overload.
    pub state: u8,
    /// Within ±PMAX (π).
    pub angle_rad: f32,
    pub velocity_rad_s: f32,
    pub torque_nm: f32,
    pub mos_temp_c: u8,
    pub rotor_temp_c: u8,
}

impl DmMitFeedback {
    /// Enabled and not faulted: `state` 1.
    pub const fn running(&self) -> bool {
        self.state == 1
    }
}

/// A DAMIAO motor's one-to-four feedback.
#[derive(Clone, Copy)]
pub struct DmMultiFeedback {
    /// Output shaft, absolute, within ±π.
    pub angle_rad: f32,
    pub velocity_rad_s: f32,
    pub current_a: f32,
    pub temperature_c: u8,
}

/// A DAMIAO model in MIT mode: its struct, with `new(can_id, master_id)`, `enable`,
/// `clear_error`, `uses`, `command(p, v, kp, kd, torque_nm)`, `receive` and `feedback`. Its ranges
/// must match the PMAX, VMAX and TMAX set on the motor with the DAMIAO debug tool, or every command
/// and reading is scaled wrong; PMAX is π for every model.
macro_rules! dm_mit {
    ($(#[$doc:meta])* $name:ident, velocity_max_rad_s: $v:expr, torque_max_nm: $t:expr $(,)?) => {
        $(#[$doc])*
        pub struct $name {
            can_id: u16,
            master_id: u16,
            feedback: Expiring<DmMitFeedback>,
        }

        impl $name {
            pub const POSITION_MAX_RAD: f32 = PI;
            pub const VELOCITY_MAX_RAD_S: f32 = $v;
            pub const TORQUE_MAX_NM: f32 = $t;
            /// Fixed by the protocol.
            pub const KP_MAX: f32 = MIT_KP_MAX;
            pub const KD_MAX: f32 = MIT_KD_MAX;
            const RANGES: MitRanges = MitRanges {
                position_max_rad: Self::POSITION_MAX_RAD,
                velocity_max_rad_s: Self::VELOCITY_MAX_RAD_S,
                torque_max_nm: Self::TORQUE_MAX_NM,
            };

            /// `can_id` receives commands; feedback arrives from `master_id`. Both are set on the
            /// motor with the DAMIAO debug tool.
            ///
            /// # Panics
            ///
            /// Panics if either ID does not fit the standard CAN frame's 11 bits.
            pub const fn new(can_id: u16, master_id: u16, timeout: Duration) -> Self {
                assert!(can_id <= 0x7FF, "motor command ID must fit 11 bits");
                assert!(master_id <= 0x7FF, "motor feedback ID must fit 11 bits");
                Self {
                    can_id,
                    master_id,
                    feedback: Expiring::new(timeout),
                }
            }

            /// The latest feedback `receive` kept, `None` before the first and once it is `timeout` old.
            pub fn feedback(&self, now: Instant) -> Option<&DmMitFeedback> {
                self.feedback.get(now)
            }

            /// When its latest feedback arrived, fresh or not, for `Revive`.
            pub fn received_at(&self) -> Option<Instant> {
                self.feedback.received_at()
            }

            pub fn enable(&self) -> Frame {
                mit_special(self.can_id, 0xFC)
            }

            /// Clears faults while leaving the motor disabled; send before enable.
            pub fn clear_error(&self) -> Frame {
                mit_special(self.can_id, 0xFB)
            }

            /// The IDs it uses: its commands', and its replies'.
            pub const fn uses(&self) -> [Use; 2] {
                mit_uses(self.can_id, self.master_id)
            }

            /// The motor applies `kp * (position - p) + kd * (velocity - v) + torque`. Values
            /// outside the ranges above are clamped.
            pub fn command(
                &self,
                position_rad: f32,
                velocity_rad_s: f32,
                kp: f32,
                kd: f32,
                torque_nm: f32,
            ) -> Frame {
                let targets = [position_rad, velocity_rad_s, kp, kd, torque_nm];
                mit_command(self.can_id, &Self::RANGES, targets)
            }

            /// Keeps the frame's feedback if it is this motor's, and says whether it was;
            /// ignores any other frame.
            pub fn receive(&mut self, frame: &Frame, at: Instant) -> bool {
                if frame.id() != self.master_id {
                    return false;
                }
                let Some(feedback) = mit_decode(frame, self.can_id, &Self::RANGES) else {
                    return false;
                };
                self.feedback.update(feedback, at);
                true
            }
        }
    };
}

/// One-to-four current commands group four motors per frame; unsolicited feedback uses 0x300 + ID.
/// No enable is sent. This mode is not documented in the vendor manuals.
macro_rules! dm_multi {
    (
        $(#[$doc:meta])* $name:ident,
        current_max_a: $i:expr,
        torque_constant_nm_a: $kt:expr $(,)?
    ) => {
        $(#[$doc])*
        pub struct $name {
            id: u16,
            feedback: Expiring<DmMultiFeedback>,
        }

        impl $name {
            /// ±16384 of the command spans ±`CURRENT_MAX_A`.
            pub const CURRENT_MAX_A: f32 = $i;
            pub const TORQUE_CONSTANT_NM_A: f32 = $kt;

            /// `id` is set with the DAMIAO debug tool, 1 to 8: 1 to 4 are commanded in 0x3FE and
            /// 5 to 8 in 0x4FE.
            pub const fn new(id: u16, timeout: Duration) -> Self {
                assert!(id >= 1 && id <= 8);
                Self { id, feedback: Expiring::new(timeout) }
            }

            /// The ID set with the DAMIAO debug tool: its slot in `dm_multi_command` is `id - 1`,
            /// or in `dm_multi_command_high` `id - 5`.
            pub const fn id(&self) -> u16 {
                self.id
            }

            /// The IDs it uses: its slot of 0x3FE or 0x4FE, and its feedback, 0x300 + ID.
            pub const fn uses(&self) -> [Use; 2] {
                if self.id <= 4 {
                    dji_uses(0x3FE, self.id, 0x300 + self.id)
                } else {
                    dji_uses(0x4FE, self.id - 4, 0x300 + self.id)
                }
            }

            /// Its slot's raw value in `dm_multi_command`: ±16384 across ±`CURRENT_MAX_A`,
            /// clamped.
            pub fn raw_current(current_a: f32) -> i16 {
                check!(
                    current_a.abs() <= Self::CURRENT_MAX_A,
                    "DM one-to-four command {} A: NaN or past +-{} A",
                    current_a,
                    Self::CURRENT_MAX_A
                );
                let current_a = current_a.clamp(-Self::CURRENT_MAX_A, Self::CURRENT_MAX_A);
                (current_a / Self::CURRENT_MAX_A * 16384.0) as i16
            }

            /// The shortcut for four of this model at IDs 1 to 4: `currents_a[i]` goes to ID
            /// i + 1, through `dm_multi_command`.
            pub fn command(currents_a: [f32; 4]) -> Frame {
                dm_multi_command(currents_a.map(Self::raw_current))
            }

            /// The latest feedback `receive` kept, `None` before the first and once it is `timeout` old.
            pub fn feedback(&self, now: Instant) -> Option<&DmMultiFeedback> {
                self.feedback.get(now)
            }

            /// Keeps the frame's feedback if it is this motor's, and says whether it was;
            /// ignores any other frame.
            pub fn receive(&mut self, frame: &Frame, at: Instant) -> bool {
                if frame.id() != 0x300 + self.id {
                    return false;
                }
                let Some(feedback) = multi_decode(frame, Self::CURRENT_MAX_A) else {
                    return false;
                };
                self.feedback.update(feedback, at);
                true
            }
        }
    };
}

dm_mit!(
    /// A DAMIAO DM4310 in MIT mode.
    Dm4310Mit,
    velocity_max_rad_s: 30.0,
    torque_max_nm: 10.0,
);

dm_mit!(
    Dm4310PMit,
    velocity_max_rad_s: 30.0,
    torque_max_nm: 12.5,
);

dm_mit!(
    Dm4340Mit,
    velocity_max_rad_s: 10.0,
    torque_max_nm: 28.0,
);

dm_mit!(
    Dm6248Mit,
    velocity_max_rad_s: 7.0,
    torque_max_nm: 30.0,
);

dm_mit!(
    Dm8009Mit,
    velocity_max_rad_s: 46.0,
    torque_max_nm: 20.0,
);

dm_multi!(
    /// Current range and torque constant use the DAMIAO selection manual; unmeasured here.
    Dm4310Multi,
    current_max_a: 10.261_194,
    torque_constant_nm_a: 0.945,
);

dm_multi!(
    /// Current range and torque constant are unmeasured and require a bench check.
    Dm8009Multi,
    current_max_a: 41.044_776,
    torque_constant_nm_a: 1.261_575,
);

dm_multi!(
    /// Current range and torque constant are unmeasured and require a bench check.
    Dm4340Multi,
    current_max_a: 10.261_194,
    torque_constant_nm_a: 4.074,
);

dm_multi!(
    /// Current range and torque constant are unmeasured and require a bench check.
    Dm6248PMulti,
    current_max_a: 41.044_776,
    torque_constant_nm_a: 3.3284,
);

dm_multi!(
    /// Current range and torque constant are unmeasured and require a bench check.
    Dm4310PMulti,
    current_max_a: 20.522_388,
    torque_constant_nm_a: 0.882,
);

dm_multi!(
    /// Current range and torque constant are unmeasured and require a bench check.
    Dm4340PMulti,
    current_max_a: 10.261_194,
    torque_constant_nm_a: 4.074,
);

dm_multi!(
    /// Current range and torque constant are unmeasured and require a bench check.
    Dm8009PMulti,
    current_max_a: 41.044_776,
    torque_constant_nm_a: 1.261_575,
);

/// Fixed by the MIT protocol, for every model.
const MIT_KP_MAX: f32 = 500.0;
const MIT_KD_MAX: f32 = 5.0;

/// A model's MIT ranges: its PMAX, VMAX and TMAX.
struct MitRanges {
    position_max_rad: f32,
    velocity_max_rad_s: f32,
    torque_max_nm: f32,
}

/// An MIT command frame's data, to `can_id`: `[position_rad, velocity_rad_s, kp, kd, torque_nm]`,
/// each clamped to its range and mapped onto an unsigned integer of 16 or 12 bits. A NaN or
/// infinite target makes the whole command limp, all gains and torque 0: cast as it is, a NaN is
/// 0, the bottom of its range, which for the torque is its full negative torque.
fn mit_command(can_id: u16, ranges: &MitRanges, targets: [f32; 5]) -> Frame {
    let [position_rad, velocity_rad_s, kp, kd, torque_nm] = targets;
    let p_max = ranges.position_max_rad;
    let v_max = ranges.velocity_max_rad_s;
    let t_max = ranges.torque_max_nm;
    check!(
        position_rad.abs() <= p_max
            && velocity_rad_s.abs() <= v_max
            && (0.0..=MIT_KP_MAX).contains(&kp)
            && (0.0..=MIT_KD_MAX).contains(&kd)
            && torque_nm.abs() <= t_max,
        "DM MIT command to {=u16}: p {}, v {}, kp {}, kd {}, t {}: NaN or past its ranges",
        can_id,
        position_rad,
        velocity_rad_s,
        kp,
        kd,
        torque_nm
    );
    let [position_rad, velocity_rad_s, kp, kd, torque_nm] =
        if targets.iter().all(|target| target.is_finite()) {
            targets
        } else {
            [0.0; 5]
        };
    let p = ((position_rad.clamp(-p_max, p_max) + p_max) * 65535.0 / (2.0 * p_max) + 0.5) as u32;
    let v = ((velocity_rad_s.clamp(-v_max, v_max) + v_max) * 4095.0 / (2.0 * v_max) + 0.5) as u32;
    let kp = (kp.clamp(0.0, MIT_KP_MAX) * 4095.0 / MIT_KP_MAX + 0.5) as u32;
    let kd = (kd.clamp(0.0, MIT_KD_MAX) * 4095.0 / MIT_KD_MAX + 0.5) as u32;
    let t = ((torque_nm.clamp(-t_max, t_max) + t_max) * 4095.0 / (2.0 * t_max) + 0.5) as u32;
    let data = [
        (p >> 8) as u8,
        p as u8,
        (v >> 4) as u8,
        ((v & 0xF) << 4 | kp >> 8) as u8,
        kp as u8,
        (kd >> 4) as u8,
        ((kd & 0xF) << 4 | t >> 8) as u8,
        t as u8,
    ];
    Frame::from_array(can_id, data)
}

/// A special frame, to `can_id`: seven 0xFF bytes, then `tail`.
fn mit_special(can_id: u16, tail: u8) -> Frame {
    let data = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, tail];
    Frame::from_array(can_id, data)
}

/// An MIT motor's uses. It tolerates FD frames on its bus once the DAMIAO tool sets it to CAN FD
/// at the bus's data rate (`dm-mc02`'s `FD_DATA_BITRATE_BPS`); left classic, it destroys them like
/// any classic device.
const fn mit_uses(can_id: u16, master_id: u16) -> [Use; 2] {
    [
        Use::Frame {
            id: can_id,
            fd_tolerant: true,
        },
        Use::Frame {
            id: master_id,
            fd_tolerant: true,
        },
    ]
}

/// An MIT reply, of any ID: the caller checks it is the motor's master ID. `can_id` is the
/// motor's, which the reply repeats.
fn mit_decode(frame: &Frame, can_id: u16, ranges: &MitRanges) -> Option<DmMitFeedback> {
    let len = frame.data().len();
    if !check!(
        len == 8,
        "DM MIT at {=u16}: a {=usize}-byte reply",
        frame.id(),
        len
    ) {
        return None;
    }
    let p_max = ranges.position_max_rad;
    let v_max = ranges.velocity_max_rad_s;
    let t_max = ranges.torque_max_nm;
    // Byte 0 is the state in the high nibble and the motor's CAN ID in the low nibble.
    let b = frame.data();
    let p = u32::from(b[1]) << 8 | u32::from(b[2]);
    let v = u32::from(b[3]) << 4 | u32::from(b[4] >> 4);
    let t = u32::from(b[4] & 0xF) << 8 | u32::from(b[5]);
    check!(
        u16::from(b[0] & 0xF) == can_id & 0xF,
        "DM MIT at {=u16}: the reply names CAN ID {=u8}, not {=u16}'s",
        frame.id(),
        b[0] & 0xF,
        can_id
    );
    check!(
        b[0] >> 4 <= 1,
        "DM MIT {=u16}: fault state {=u8}",
        can_id,
        b[0] >> 4
    );
    Some(DmMitFeedback {
        state: b[0] >> 4,
        angle_rad: p as f32 * (2.0 * p_max) / 65535.0 - p_max,
        velocity_rad_s: v as f32 * (2.0 * v_max) / 4095.0 - v_max,
        torque_nm: t as f32 * (2.0 * t_max) / 4095.0 - t_max,
        mos_temp_c: b[6],
        rotor_temp_c: b[7],
    })
}

/// A one-to-four reply, of any ID: the caller checks it is the motor's. `current_max_a` is its
/// model's.
fn multi_decode(frame: &Frame, current_max_a: f32) -> Option<DmMultiFeedback> {
    let len = frame.data().len();
    if !check!(
        len == 8,
        "DM one-to-four at {=u16}: a {=usize}-byte reply",
        frame.id(),
        len
    ) {
        return None;
    }
    // Big-endian feedback: angle u16, 8192 counts/output turn; speed i16, 0.01 rpm; current i16,
    // mA; temperature u8. Current feedback scale is unverified against the command scale.
    let b = frame.data();
    let angle = u16::from_be_bytes([b[0], b[1]]);
    let centi_rpm = i16::from_be_bytes([b[2], b[3]]);
    let milliamps = i16::from_be_bytes([b[4], b[5]]);
    check!(
        angle < 8192,
        "DM one-to-four at {=u16}: angle {=u16}, past the 8192 counts per turn assumed",
        frame.id(),
        angle
    );
    check!(
        f32::from(milliamps).abs() <= current_max_a * 1000.0,
        "DM one-to-four at {=u16}: {=i16} mA, past its {} A",
        frame.id(),
        milliamps,
        current_max_a
    );
    Some(DmMultiFeedback {
        angle_rad: signed_turn_rad(f32::from(angle) / 8192.0),
        velocity_rad_s: rpm_to_rad_s(f32::from(centi_rpm) / 100.0),
        current_a: f32::from(milliamps) / 1000.0,
        temperature_c: b[6],
    })
}

/// 0x3FE slots map to IDs 1 to 4; models may share a frame using their own current scales. All four
/// slots are set, so unused slots must be zero. Little-endian, unlike DJI frames.
pub fn dm_multi_command(raw: [i16; 4]) -> Frame {
    let mut data = [0; 8];
    for (slot, raw) in data.as_chunks_mut::<2>().0.iter_mut().zip(raw) {
        *slot = raw.to_le_bytes();
    }
    Frame::from_array(0x3FE, data)
}

/// 0x4FE slots map to IDs 5 to 8. This command ID is undocumented and has not run on hardware.
pub fn dm_multi_command_high(raw: [i16; 4]) -> Frame {
    let mut data = [0; 8];
    for (slot, raw) in data.as_chunks_mut::<2>().0.iter_mut().zip(raw) {
        *slot = raw.to_le_bytes();
    }
    Frame::from_array(0x4FE, data)
}

#[cfg(test)]
mod tests {
    use super::*;

    const TIMEOUT: Duration = Duration::from_millis(100);
    const T0: Instant = Instant::from_millis(0);
    use core::f32::consts::TAU;

    #[test]
    #[should_panic(expected = "motor command ID must fit 11 bits")]
    fn an_extended_command_id_is_rejected_before_any_command() {
        let _ = Dm4310Mit::new(0x800, 0x11, TIMEOUT);
    }

    #[test]
    #[should_panic(expected = "motor feedback ID must fit 11 bits")]
    fn an_extended_feedback_id_is_rejected_at_construction() {
        let _ = Dm4310Mit::new(1, 0x800, TIMEOUT);
    }

    #[test]
    fn standard_id_boundaries_are_accepted_in_constant_motor_definitions() {
        const LOW: Dm4310Mit = Dm4310Mit::new(0, 0, TIMEOUT);
        const HIGH: Dm4310Mit = Dm4310Mit::new(0x7FF, 0x7FF, TIMEOUT);
        assert_eq!(LOW.enable().id(), 0);
        assert_eq!(HIGH.enable().id(), 0x7FF);
    }

    /// A DM4310's MIT feedback frame, enabled, at zero torque.
    fn dm4310_feedback(master_id: u16, angle_rad: f32, velocity_rad_s: f32) -> Frame {
        const P: f32 = Dm4310Mit::POSITION_MAX_RAD;
        const V: f32 = Dm4310Mit::VELOCITY_MAX_RAD_S;
        let p = ((angle_rad + P) * 65535.0 / (2.0 * P) + 0.5) as u32;
        let v = ((velocity_rad_s + V) * 4095.0 / (2.0 * V) + 0.5) as u32;
        let t = 2048u32;
        let data = [
            1 << 4 | 0x01,
            (p >> 8) as u8,
            p as u8,
            (v >> 4) as u8,
            ((v & 0xF) << 4 | t >> 8) as u8,
            t as u8,
            30,
            30,
        ];
        Frame::new(master_id, &data).unwrap()
    }

    fn close(a: f32, b: f32, tolerance: f32) -> bool {
        (a - b).abs() < tolerance
    }

    #[test]
    fn dm4340_mit_scales_torque_to_28_nm_and_velocity_to_10_rad_s() {
        let motor = Dm4340Mit::new(0x01, 0x11, TIMEOUT);
        let t = |frame: Frame| {
            let b = frame.data();
            u32::from(b[6] & 0xF) << 8 | u32::from(b[7])
        };
        assert_eq!(t(motor.command(0.0, 0.0, 0.0, 0.0, 28.0)), 4095);
        assert_eq!(t(motor.command(0.0, 0.0, 0.0, 0.0, 14.0)), 3071);
        // A reply at the top of the velocity and torque fields is 10 rad/s and 28 Nm.
        let mut motor = Dm4340Mit::new(0x01, 0x11, TIMEOUT);
        let reply = Frame::new(0x11, &[0x11, 0x80, 0x00, 0xFF, 0xFF, 0xFF, 25, 25]).unwrap();
        assert!(motor.receive(&reply, T0));
        let feedback = motor.feedback(T0).unwrap();
        assert_eq!((feedback.velocity_rad_s, feedback.torque_nm), (10.0, 28.0));
    }

    #[test]
    fn the_dm6248_and_dm8009_in_mit_mode_scale_feedback_and_commands_to_their_ranges() {
        // A reply at the top of the velocity and torque fields is the top of each range.
        let reply = Frame::new(0x11, &[0x11, 0x80, 0x00, 0xFF, 0xFF, 0xFF, 25, 25]).unwrap();
        let mut dm6248 = Dm6248Mit::new(0x01, 0x11, TIMEOUT);
        assert!(dm6248.receive(&reply, T0));
        let feedback = dm6248.feedback(T0).unwrap();
        assert_eq!((feedback.velocity_rad_s, feedback.torque_nm), (7.0, 30.0));
        let mut dm8009 = Dm8009Mit::new(0x01, 0x11, TIMEOUT);
        assert!(dm8009.receive(&reply, T0));
        let feedback = dm8009.feedback(T0).unwrap();
        assert_eq!((feedback.velocity_rad_s, feedback.torque_nm), (46.0, 20.0));
        // Half the torque range is three quarters of the field.
        let t = |frame: Frame| u32::from(frame.data()[6] & 0xF) << 8 | u32::from(frame.data()[7]);
        assert_eq!(t(dm6248.command(0.0, 0.0, 0.0, 0.0, 15.0)), 3071);
        assert_eq!(t(dm8009.command(0.0, 0.0, 0.0, 0.0, 10.0)), 3071);
    }

    #[test]
    fn the_p_models_in_one_to_four_mode_scale_current_to_their_ranges() {
        let frame = dm_multi_command([
            Dm4310PMulti::raw_current(20.522_388 / 2.0),
            Dm4340PMulti::raw_current(10.261_194 / 4.0),
            Dm8009PMulti::raw_current(-41.044_776 / 2.0),
            0,
        ]);
        let raw: [i16; 4] = core::array::from_fn(|i| {
            i16::from_le_bytes([frame.data()[2 * i], frame.data()[2 * i + 1]])
        });
        assert_eq!(raw, [8192, 4096, -8192, 0]);
        assert_eq!(Dm4310PMulti::TORQUE_CONSTANT_NM_A, 0.882);
    }

    #[test]
    fn a_one_to_four_motor_at_id_5_to_8_is_commanded_in_0x4fe_and_heard_on_its_own_id() {
        let mut motor = Dm8009Multi::new(6, TIMEOUT);
        assert!(matches!(
            motor.uses(),
            [
                Use::Slot {
                    id: 0x4FE,
                    slot: 1,
                    ..
                },
                Use::Frame { id: 0x306, .. }
            ]
        ));
        assert!(matches!(
            Dm8009Multi::new(4, TIMEOUT).uses()[0],
            Use::Slot {
                id: 0x3FE,
                slot: 3,
                ..
            }
        ));
        let frame = dm_multi_command_high([0, Dm8009Multi::raw_current(-41.044_776 / 2.0), 0, 0]);
        assert_eq!(frame.id(), 0x4FE);
        assert_eq!(frame.data()[2..4], (-8192i16).to_le_bytes());
        assert!(!motor.receive(&Frame::new(0x302, &[0; 8]).unwrap(), T0));
        assert!(motor.receive(&Frame::new(0x306, &[0; 8]).unwrap(), T0));
    }

    #[test]
    fn one_to_four_models_mix_in_one_frame_each_scaled_its_own_way() {
        let frame = dm_multi_command([
            Dm4340Multi::raw_current(10.261_194 / 2.0),
            Dm8009Multi::raw_current(-41.044_776),
            Dm6248PMulti::raw_current(41.044_776 / 4.0),
            Dm6248PMulti::raw_current(100.0),
        ]);
        assert_eq!(frame.id(), 0x3FE);
        let raw: [i16; 4] = core::array::from_fn(|i| {
            i16::from_le_bytes([frame.data()[2 * i], frame.data()[2 * i + 1]])
        });
        assert_eq!(raw, [8192, -16384, 4096, 16384]);
        let mut motor = Dm6248PMulti::new(3, TIMEOUT);
        let reply = Frame::new(0x303, &[0x10, 0x00, 0x03, 0xE8, 0x03, 0xE8, 30, 0]).unwrap();
        assert!(motor.receive(&reply, T0));
        assert_eq!(motor.feedback(T0).unwrap().current_a, 1.0);
        assert!(!Dm4340Multi::new(4, TIMEOUT).receive(&reply, T0));
        let mut motor = Dm4310Multi::new(3, TIMEOUT);
        assert!(motor.receive(&reply, T0));
        assert_eq!(motor.feedback(T0).unwrap().current_a, 1.0);
    }

    #[test]
    fn dm4310p_scales_torque_to_12_5_nm_both_ways() {
        let motor = Dm4310PMit::new(0x01, 0x11, TIMEOUT);
        // Full torque is the top of the 12-bit field, half of it the middle's three quarters.
        let t = |frame: Frame| {
            let b = frame.data();
            u32::from(b[6] & 0xF) << 8 | u32::from(b[7])
        };
        assert_eq!(t(motor.command(0.0, 0.0, 0.0, 0.0, 12.5)), 4095);
        assert_eq!(t(motor.command(0.0, 0.0, 0.0, 0.0, 6.25)), 3071);
        assert_eq!(t(motor.command(0.0, 0.0, 0.0, 0.0, 20.0)), 4095);
        // A reply at the top of the field is 12.5 Nm.
        let mut motor = Dm4310PMit::new(0x01, 0x11, TIMEOUT);
        let reply = Frame::new(0x11, &[0x11, 0x80, 0x00, 0x80, 0x0F, 0xFF, 25, 25]).unwrap();
        assert!(motor.receive(&reply, T0));
        assert_eq!(motor.feedback(T0).unwrap().torque_nm, 12.5);
        assert!(!Dm4310PMit::new(0x02, 0x12, TIMEOUT).receive(&reply, T0));
    }

    #[test]
    fn dm4310_keeps_only_its_own_latest_feedback() {
        let mut motor = Dm4310Mit::new(0x01, 0x11, TIMEOUT);
        assert!(motor.feedback(T0).is_none());
        motor.receive(&dm4310_feedback(0x11, 0.3, -2.0), T0);
        motor.receive(&dm4310_feedback(0x12, 1.0, 0.0), T0);
        let feedback = motor.feedback(T0).unwrap();
        assert!(close(feedback.angle_rad, 0.3, 1e-3));
        assert!(close(feedback.velocity_rad_s, -2.0, 0.02));
        assert_eq!(feedback.state, 1);
    }

    #[test]
    fn the_dm8009_scales_feedback_and_clamps_commands_to_its_current_range() {
        let mut motor = Dm8009Multi::new(3, TIMEOUT);
        // A quarter turn, 60 rpm (6000 hundredths), 1500 mA.
        let [a0, a1] = 2048u16.to_be_bytes();
        let [r0, r1] = 6000i16.to_be_bytes();
        let [c0, c1] = 1500i16.to_be_bytes();
        assert!(!motor.receive(
            &Frame::new(0x302, &[a0, a1, r0, r1, c0, c1, 40, 0]).unwrap(),
            T0
        ));
        assert!(motor.receive(
            &Frame::new(0x303, &[a0, a1, r0, r1, c0, c1, 40, 0]).unwrap(),
            T0
        ));
        let feedback = motor.feedback(T0).unwrap();
        assert!((feedback.angle_rad - core::f32::consts::FRAC_PI_2).abs() < 1e-6);
        assert!((feedback.velocity_rad_s - TAU).abs() < 1e-5);
        assert_eq!(feedback.current_a, 1.5);
        // Half the range to ID 1, clamped to all of it for ID 2, little-endian.
        let frame = Dm8009Multi::command([Dm8009Multi::CURRENT_MAX_A / 2.0, 100.0, 0.0, 0.0]);
        assert_eq!(frame.id(), 0x3FE);
        assert_eq!(&frame.data()[..4], &[0x00, 0x20, 0x00, 0x40]);
    }

    #[test]
    fn a_dm_clears_its_error_on_its_command_id_and_runs_in_state_1() {
        let tail = |frame: Frame| (frame.id(), frame.data()[7]);
        assert_eq!(
            tail(Dm4310Mit::new(0x01, 0x11, TIMEOUT).clear_error()),
            (0x01, 0xFB)
        );
        assert_eq!(
            tail(Dm4310PMit::new(0x02, 0x12, TIMEOUT).clear_error()),
            (0x02, 0xFB)
        );
        assert_eq!(
            tail(Dm4340Mit::new(0x03, 0x13, TIMEOUT).clear_error()),
            (0x03, 0xFB)
        );
        let mut motor = Dm4310Mit::new(0x01, 0x11, TIMEOUT);
        motor.receive(&dm4310_feedback(0x11, 0.0, 0.0), T0);
        assert!(motor.feedback(T0).unwrap().running());
        // The same reply with the state nibble 8, over-voltage.
        let mut data = [0; 8];
        data.copy_from_slice(dm4310_feedback(0x11, 0.0, 0.0).data());
        data[0] = 0x8 << 4 | 0x01;
        motor.receive(&Frame::new(0x11, &data).unwrap(), T0);
        assert!(!motor.feedback(T0).unwrap().running());
    }

    #[test]
    fn dm_mit_replies_and_commands_outside_the_manual_fail_a_check_each() {
        use crate::motor::failed_checks;
        let read = |motor: &mut Dm4310Mit, data: [u8; 8]| {
            failed_checks(|| motor.receive(&Frame::new(0x11, &data).unwrap(), T0))
        };
        let mut motor = Dm4310Mit::new(1, 0x11, TIMEOUT);
        assert_eq!(
            failed_checks(|| assert!(motor.receive(&dm4310_feedback(0x11, 0.0, 0.0), T0))),
            0
        );
        // Disabled, state 0, is no fault.
        assert_eq!(read(&mut motor, [0x01, 0x80, 0, 0x80, 0x08, 0, 30, 30]), 0);
        assert_eq!(read(&mut motor, [0xA1, 0x80, 0, 0x80, 0x08, 0, 30, 30]), 1);
        assert_eq!(read(&mut motor, [0x12, 0x80, 0, 0x80, 0x08, 0, 30, 30]), 1);
        let short = Frame::new(0x11, &[0x11; 7]).unwrap();
        assert_eq!(failed_checks(|| assert!(!motor.receive(&short, T0))), 1);

        assert_eq!(
            failed_checks(|| motor.command(PI, -30.0, 500.0, 5.0, 10.0)),
            0
        );
        assert_eq!(
            failed_checks(|| motor.command(0.0, 0.0, 0.0, 0.0, f32::NAN)),
            1
        );
        assert_eq!(failed_checks(|| motor.command(4.0, 0.0, 0.0, 0.0, 0.0)), 1);
        assert_eq!(failed_checks(|| motor.command(0.0, 31.0, 0.0, 0.0, 0.0)), 1);
        assert_eq!(failed_checks(|| motor.command(0.0, 0.0, -1.0, 0.0, 0.0)), 1);
        assert_eq!(failed_checks(|| motor.command(0.0, 0.0, 0.0, 5.5, 0.0)), 1);
        assert_eq!(
            failed_checks(|| motor.command(0.0, 0.0, 0.0, 0.0, -10.5)),
            1
        );
    }

    #[test]
    fn a_nan_or_infinite_mit_target_sends_a_limp_command_not_full_negative_torque() {
        let motor = Dm4310Mit::new(1, 0x11, TIMEOUT);
        let limp = motor.command(0.0, 0.0, 0.0, 0.0, 0.0);
        assert_eq!(motor.command(0.0, 0.0, 0.0, 0.0, f32::NAN), limp);
        assert_eq!(motor.command(f32::NAN, 0.0, 50.0, 1.0, 0.0), limp);
        assert_eq!(motor.command(0.0, f32::INFINITY, 50.0, 1.0, 2.0), limp);
        // The torque's raw 12 bits, in the frame's low 12: 2048 is 0 Nm.
        let data = limp.data();
        assert_eq!(u16::from(data[6] & 0xF) << 8 | u16::from(data[7]), 2048);
    }

    #[test]
    fn dm_one_to_four_replies_and_commands_past_their_ranges_fail_a_check_each() {
        use crate::motor::failed_checks;
        let read = |angle: u16, milliamps: i16| {
            let [a0, a1] = angle.to_be_bytes();
            let [c0, c1] = milliamps.to_be_bytes();
            let frame = Frame::new(0x301, &[a0, a1, 0, 0, c0, c1, 30, 0]).unwrap();
            failed_checks(|| assert!(Dm4310Multi::new(1, TIMEOUT).receive(&frame, T0)))
        };
        assert_eq!(read(8191, -10_261), 0);
        assert_eq!(read(8192, 0), 1);
        assert_eq!(read(0, 10_262), 1);
        let short = Frame::new(0x301, &[0; 7]).unwrap();
        assert_eq!(
            failed_checks(|| assert!(!Dm4310Multi::new(1, TIMEOUT).receive(&short, T0))),
            1
        );
        assert_eq!(failed_checks(|| Dm8009Multi::raw_current(41.0)), 0);
        assert_eq!(failed_checks(|| Dm8009Multi::raw_current(f32::NAN)), 1);
        assert_eq!(failed_checks(|| Dm4310Multi::raw_current(10.3)), 1);
    }
}
