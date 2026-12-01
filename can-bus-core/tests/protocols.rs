//! Frame vectors from the manuals, and the bus rules a mixed slot table must enforce.

use can_bus_core::bus::{BusKind, to_classic, to_fd};
use can_bus_core::catalog::{Command, ControlMode, Model};
use can_bus_core::protocol::{CommandFrame, CustomSpec, Driver};
use can_bus_core::slots::{ConfigError, SlotConfig};
use can_bus_core::stats::BusStats;
use can_bus_core::{App, Bus, FrameQueue};
use can_frame::{FdFrame, Frame};
use embassy_time::Duration;

fn driver(config: &SlotConfig) -> Driver {
    Driver::new(config.model, Duration::from_millis(20), config)
        .expect("a validated config has a driver")
}

#[test]
fn a_gm6020_current_command_fills_its_slot_and_scales_to_three_amps() {
    let config = SlotConfig::new(Model::Gm6020, ControlMode::Current, 1);
    let driver = driver(&config);
    match driver.command(Command::Current(1.5)) {
        CommandFrame::Shared { id, slot, raw } => {
            assert_eq!(id, 0x1FE);
            assert_eq!(slot, 0);
            assert_eq!(raw, (1.5 / 3.0 * 16384.0) as i16);
        }
        other => panic!("unexpected {other:?}"),
    }
}

#[test]
fn gm6020_ids_five_and_later_use_the_second_current_frame() {
    let config = SlotConfig::new(Model::Gm6020, ControlMode::Current, 5);
    let driver = driver(&config);
    match driver.command(Command::Current(0.0)) {
        CommandFrame::Shared { id, slot, .. } => {
            assert_eq!(id, 0x2FE);
            assert_eq!(slot, 0);
        }
        other => panic!("unexpected {other:?}"),
    }
}

#[test]
fn a_gm6020_voltage_command_uses_the_voltage_frame() {
    let config = SlotConfig::new(Model::Gm6020, ControlMode::Voltage, 5);
    let driver = driver(&config);
    match driver.command(Command::Voltage(24.0)) {
        CommandFrame::Shared { id, slot, raw } => {
            assert_eq!(id, 0x2FF);
            assert_eq!(slot, 0);
            assert_eq!(raw, 25000);
        }
        other => panic!("unexpected {other:?}"),
    }
}

#[test]
fn an_m3508_command_uses_0x200_with_its_esc_scale() {
    let config = SlotConfig::new(Model::DjiM3508, ControlMode::Current, 1);
    let driver = driver(&config);
    match driver.command(Command::Current(2.0)) {
        CommandFrame::Shared { id, slot, raw } => {
            assert_eq!(id, 0x200);
            assert_eq!(slot, 0);
            assert_eq!(raw, 1638);
        }
        other => panic!("unexpected {other:?}"),
    }
}

#[test]
fn a_dm_velocity_command_is_a_four_byte_little_endian_float() {
    let mut config = SlotConfig::new(Model::Dm4310, ControlMode::Velocity, 1);
    config.master_id = 2;
    let driver = driver(&config);
    match driver.command(Command::Speed(3.0)) {
        CommandFrame::Single(frame) => {
            assert_eq!(frame.id(), 0x201);
            assert_eq!(frame.data(), &3.0_f32.to_le_bytes());
        }
        other => panic!("unexpected {other:?}"),
    }
}

#[test]
fn a_dm_mit_command_carries_position_velocity_gains_and_torque() {
    let mut config = SlotConfig::new(Model::Dm4310, ControlMode::Mit, 1);
    config.master_id = 2;
    let driver = driver(&config);
    let frame = match driver.command(Command::Mit {
        position_rad: 0.0,
        velocity_rad_s: 0.0,
        kp: 0.0,
        kd: 0.0,
        torque_nm: 1.0,
    }) {
        CommandFrame::Single(frame) => frame,
        other => panic!("unexpected {other:?}"),
    };
    assert_eq!(frame.id(), 1);
    // TMAX is 10 Nm, so 1 Nm is (1 + 10) / 20 of 4095.
    let torque = 2252;
    assert_eq!(frame.data()[6] & 0x0F, (torque >> 8) as u8);
    assert_eq!(frame.data()[7], torque as u8);
}

#[test]
fn a_dm_mit_reply_decodes_position_velocity_and_torque_in_output_units() {
    let mut config = SlotConfig::new(Model::Dm4310, ControlMode::Mit, 1);
    config.master_id = 2;
    let mut driver = driver(&config);
    // State 1, CAN ID 1; p = 32767 maps to 0 rad, v = 2048 maps to ~0.0073 rad/s, t = 2048 to
    // ~0.0073 Nm.
    let frame = Frame::from_array(2, [0x11, 0x7F, 0xFF, 0x80, 0x08, 0x00, 0, 0]);
    assert!(driver.receive(&frame, 1_000));
    let feedback = driver.feedback(1_000).expect("fresh feedback");
    assert!(feedback.position_rad.abs() < 0.0001);
    assert!(feedback.velocity_rad_s.abs() < 0.02);
    assert!(feedback.torque_nm.abs() < 0.02);
    assert_eq!(feedback.state, 1);
}

#[test]
fn an_lk_speed_command_scales_output_rpm_to_rotor_centidegrees_per_second() {
    let config = SlotConfig::new(Model::LkMg4010, ControlMode::Speed, 1);
    let driver = driver(&config);
    let frame = match driver.command(Command::Speed(10.0)) {
        CommandFrame::Single(frame) => frame,
        other => panic!("unexpected {other:?}"),
    };
    assert_eq!(frame.id(), 0x141);
    assert_eq!(frame.data()[0], 0xA2);
    let rotor_dps = 10.0 * 180.0 / core::f32::consts::PI * 10.0;
    let expected = (rotor_dps * 100.0) as i32;
    assert_eq!(
        i32::from_le_bytes([
            frame.data()[4],
            frame.data()[5],
            frame.data()[6],
            frame.data()[7],
        ]),
        expected
    );
}

#[test]
fn an_lk_torque_command_uses_the_2048_count_current_scale() {
    let config = SlotConfig::new(Model::LkMg4010, ControlMode::Torque, 1);
    let driver = driver(&config);
    let frame = match driver.command(Command::Current(1.0)) {
        CommandFrame::Single(frame) => frame,
        other => panic!("unexpected {other:?}"),
    };
    assert_eq!(frame.data()[0], 0xA1);
    let raw = i16::from_le_bytes([frame.data()[4], frame.data()[5]]);
    assert_eq!(raw, (1.0 / 33.0 * 2048.0) as i16);
}

#[test]
fn a_custom_descriptor_round_trips_and_commands_its_scaled_value() {
    let mut spec = CustomSpec {
        command_id: 0x123,
        feedback_id: 0x124,
        feedback_count: 1,
        ..CustomSpec::default()
    };
    spec.feedback[0].kind = can_bus_core::protocol::custom::FieldKind::Speed;
    spec.feedback[0].offset = 2;
    spec.feedback[0].scale = 0.01;
    let bytes = spec.to_bytes();
    let decoded = CustomSpec::from_bytes(&bytes).expect("the descriptor is valid");
    assert_eq!(decoded.command_id, 0x123);
    assert_eq!(decoded.feedback[0].offset, 2);
    assert_eq!(decoded.to_bytes(), bytes);

    let config = SlotConfig::new(Model::Custom, ControlMode::Custom, 1);
    let mut driver = Driver::new(
        Model::Custom,
        Duration::from_millis(20),
        &SlotConfig {
            custom: decoded,
            ..config
        },
    )
    .expect("a custom driver");
    match driver.command(Command::Current(2.0)) {
        CommandFrame::Single(frame) => {
            assert_eq!(frame.id(), 0x123);
            let raw = i16::from_le_bytes([frame.data()[0], frame.data()[1]]);
            assert_eq!(raw, (2.0 / (20.0 / 16384.0)) as i16);
        }
        other => panic!("unexpected {other:?}"),
    }
    let reply = Frame::from_array(0x124, [0, 0, 100, 0, 0, 0, 0, 0]);
    assert!(driver.receive(&reply, 1_000));
    let feedback = driver.feedback(1_000).expect("fresh feedback");
    assert!((feedback.velocity_rad_s - 1.0).abs() < 0.001);
}

#[test]
fn a_gm6020_and_an_m3508_cannot_share_the_feedback_id_they_would_use() {
    let mut app = App::<64>::new(0, Bus::Can1);
    app.add_motor(SlotConfig::new(Model::Gm6020, ControlMode::Current, 1), 0)
        .expect("the first motor");
    let error = app
        .add_motor(SlotConfig::new(Model::DjiM3508, ControlMode::Current, 5), 0)
        .expect_err("0x205 is already the GM6020's reply");
    assert_eq!(error, ConfigError::Conflict { id: 0x205 });
}

#[test]
fn two_gm6020s_cannot_fill_one_slot_of_the_same_command_frame() {
    let mut app = App::<64>::new(0, Bus::Can1);
    app.add_motor(SlotConfig::new(Model::Gm6020, ControlMode::Current, 1), 0)
        .expect("the first motor");
    let error = app
        .add_motor(SlotConfig::new(Model::Gm6020, ControlMode::Current, 1), 0)
        .expect_err("the same ID is already in use");
    assert!(matches!(error, ConfigError::Conflict { .. }));
}

#[test]
fn a_mixed_slot_table_sends_each_shared_frame_once_per_tick() {
    let mut app = App::<64>::new(0, Bus::Can1);
    app.add_motor(SlotConfig::new(Model::Gm6020, ControlMode::Current, 1), 0)
        .expect("a GM6020");
    app.add_motor(SlotConfig::new(Model::DjiM3508, ControlMode::Current, 2), 0)
        .expect("an M3508");
    app.receive(&gm_reply(1), 1_000);
    app.receive(&m3508_reply(2), 1_000);
    app.start(2_000).expect("both motors have replied");
    let mut queue = FrameQueue::new();
    app.step(2_000, 1_000, &mut queue);
    let ids: Vec<u16> = queue.as_slice().iter().map(Frame::id).collect();
    assert!(ids.contains(&0x1FE));
    assert!(ids.contains(&0x200));
}

#[test]
fn telemetry_has_one_field_set_per_configured_motor() {
    let mut app = App::<64>::new(0, Bus::Can1);
    app.add_motor(SlotConfig::new(Model::Gm6020, ControlMode::Current, 1), 0)
        .expect("a GM6020");
    app.receive(&gm_reply(1), 1_000);
    let mut out = can_bus_core::telemetry::TextBuf::<2048>::new();
    app.write_telemetry(1_000, 0, 0, 0, 0, false, false, false, &mut out)
        .expect("the sample fits");
    let fields: Vec<&str> = out.as_str().expect("ASCII").split(',').collect();
    assert_eq!(fields.len(), 1 + 25 + 10);
    assert_eq!(fields[25], "1");
}

#[test]
fn a_full_64_slot_telemetry_line_fits_the_firmware_buffer() {
    let mut app = App::<64>::new(0, Bus::Can1);
    for index in 1..=64_u16 {
        let mut config = SlotConfig::new(Model::Dm4340, ControlMode::Mit, index);
        config.master_id = 0x200 + index;
        app.add_motor(config, 0).expect("within 64 slots");
    }
    let mut out = can_bus_core::telemetry::TextBuf::<4608>::new();
    app.write_telemetry(1_000, 0, 0, 0, 0, false, false, false, &mut out)
        .expect("a full CAN1 line fits the firmware buffer");
}

fn gm_reply(id: u16) -> Frame {
    let rpm = 100_i16;
    let current = 5_461_i16;
    let mut data = [0; 8];
    data[2..4].copy_from_slice(&rpm.to_be_bytes());
    data[4..6].copy_from_slice(&current.to_be_bytes());
    data[6] = 30;
    Frame::from_array(0x204 + id, data)
}

fn m3508_reply(id: u16) -> Frame {
    let rpm = 4_000_i16;
    let current = 1_638_i16;
    let mut data = [0; 8];
    data[2..4].copy_from_slice(&rpm.to_be_bytes());
    data[4..6].copy_from_slice(&current.to_be_bytes());
    data[6] = 40;
    Frame::from_array(0x200 + id, data)
}

#[test]
fn a_speed_mode_motor_gets_zero_not_its_target_when_feedback_goes_missing() {
    let mut app = App::<64>::new(0, Bus::Can1);
    app.add_motor(SlotConfig::new(Model::LkMg4010, ControlMode::Speed, 1), 0)
        .expect("an LK motor");
    app.receive(&lk_reply(1, 0x9C, 100), 1_000);
    app.start(2_000).expect("feedback arrived");
    let mut queue = FrameQueue::new();
    app.step(2_000, 1_000, &mut queue);
    let mut queue = FrameQueue::new();
    app.set_target(0, 300.0, 2_000);
    app.step(30_000, 1_000, &mut queue);
    let frame = queue
        .as_slice()
        .iter()
        .find(|frame| frame.id() == 0x141)
        .expect("the speed frame is still sent");
    assert_eq!(frame.data()[0], 0xA2);
    assert_eq!(&frame.data()[4..8], &0_i32.to_le_bytes());
}

#[test]
fn a_position_mode_motor_gets_no_setpoint_when_feedback_goes_missing() {
    let mut config = SlotConfig::new(Model::Dm4310, ControlMode::PositionVelocity, 1);
    config.master_id = 2;
    let mut app = App::<64>::new(0, Bus::Can1);
    app.add_motor(config, 0).expect("a DAMIAO motor");
    app.receive(&dm_reply(2), 1_000);
    app.start(2_000).expect("feedback arrived");
    let mut queue = FrameQueue::new();
    app.step(2_000, 1_000, &mut queue);
    let mut queue = FrameQueue::new();
    app.set_target(0, 100.0, 2_000);
    app.step(30_000, 1_000, &mut queue);
    assert!(queue.as_slice().iter().all(|frame| frame.id() != 0x101));
}

fn lk_reply(id: u16, command: u8, speed_dps: i16) -> Frame {
    let mut data = [0; 8];
    data[0] = command;
    data[1] = 30;
    data[4..6].copy_from_slice(&speed_dps.to_le_bytes());
    Frame::from_array(0x140 + id, data)
}

fn dm_reply(master_id: u16) -> Frame {
    Frame::from_array(master_id, [0x11, 0x7F, 0xFF, 0x80, 0x08, 0x00, 30, 30])
}

const FD_MODELS: [Model; 7] = [
    Model::Dm4310,
    Model::Dm4310P,
    Model::Dm4340,
    Model::Dm4340P,
    Model::Dm6248P,
    Model::Dm8009,
    Model::Dm8009P,
];

#[test]
fn only_the_confirmed_damiao_models_are_fd_capable() {
    for model in Model::ALL {
        assert_eq!(
            model.supports_fd(),
            FD_MODELS.contains(model),
            "{} FD capability",
            model.info().key
        );
    }
}

#[test]
fn fd_modes_exclude_the_shared_one_to_four_current_mode() {
    assert_eq!(
        Model::Dm4340.fd_modes(),
        &[
            ControlMode::Mit,
            ControlMode::PositionVelocity,
            ControlMode::Velocity,
            ControlMode::ForcePosition,
        ]
    );
    assert!(
        !Model::Dm4340
            .fd_modes()
            .contains(&ControlMode::DmMultiCurrent)
    );
    assert!(Model::Gm6020.fd_modes().is_empty());
}

#[test]
fn an_fd_app_rejects_classic_motors_and_shared_current() {
    let mut app = App::<32>::new(0, Bus::Can2);
    let error = app
        .add_motor(SlotConfig::new(Model::Gm6020, ControlMode::Current, 1), 0)
        .expect_err("DJI is not FD capable");
    assert_eq!(error, ConfigError::NotFdCapable);

    let mut config = SlotConfig::new(Model::Dm4340, ControlMode::DmMultiCurrent, 1);
    config.master_id = 2;
    let error = app
        .add_motor(config, 0)
        .expect_err("one-to-four current has no FD layout");
    assert_eq!(error, ConfigError::ModeNotFdCapable);
}

#[test]
fn an_fd_app_accepts_a_whitelisted_damiao_motor() {
    let mut app = App::<32>::new(0, Bus::Can2);
    let mut config = SlotConfig::new(Model::Dm4340, ControlMode::Mit, 1);
    config.master_id = 2;
    app.add_motor(config, 0).expect("DM4340 MIT is FD capable");
}

#[test]
fn the_same_id_may_be_reused_on_a_different_bus() {
    let mut can1 = App::<64>::new(0, Bus::Can1);
    let mut can2 = App::<32>::new(0, Bus::Can2);
    let mut first = SlotConfig::new(Model::Dm4340, ControlMode::Mit, 1);
    first.master_id = 2;
    let second = first;
    can1.add_motor(first, 0).expect("CAN1");
    can2.add_motor(second, 0)
        .expect("CAN2 has its own slot table");
}

#[test]
fn each_app_holds_only_its_own_slot_count() {
    let mut small = App::<32>::new(0, Bus::Can2);
    for index in 1..=32_u16 {
        let mut config = SlotConfig::new(Model::Dm4340, ControlMode::Mit, index);
        config.master_id = 0x100 + index;
        small.add_motor(config, 0).expect("within 32 slots");
    }
    let mut extra = SlotConfig::new(Model::Dm4340, ControlMode::Mit, 33);
    extra.master_id = 0x121;
    assert_eq!(
        small.add_motor(extra, 0).expect_err("the 33rd slot"),
        ConfigError::TooManyMotors
    );

    let mut large = App::<64>::new(0, Bus::Can1);
    for index in 1..=64_u16 {
        let mut config = SlotConfig::new(Model::Dm4340, ControlMode::Mit, index);
        config.master_id = 0x200 + index;
        large.add_motor(config, 0).expect("within 64 slots");
    }
}

#[test]
fn fd_load_uses_the_faster_data_phase() {
    let mut classic = BusStats::new(0, BusKind::Classic);
    let mut fd = BusStats::new(0, BusKind::Fd);
    classic.note_tx(true);
    fd.note_tx(true);
    assert_eq!(classic.load_permille(1_000), (120, 120));
    assert_eq!(fd.load_permille(1_000), (60, 60));
}

#[test]
fn fd_conversion_keeps_eight_byte_payloads_and_rejects_long_ones() {
    let frame = Frame::from_array(0x201, [1, 2, 3, 4, 5, 6, 7, 8]);
    let fd = to_fd(&frame).expect("eight bytes are a valid FD length");
    let back = to_classic(&fd).expect("eight bytes fit the classic protocol");
    assert_eq!(back.id(), frame.id());
    assert_eq!(back.data(), frame.data());

    let long = FdFrame::new(0x201, &[0; 12]).expect("12 bytes is a valid FD length");
    assert!(to_classic(&long).is_none());
}
