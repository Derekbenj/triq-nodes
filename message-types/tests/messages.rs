//! What the messages can tell about themselves. No runtime involved.
use std::f32::consts::FRAC_PI_2;
use std::mem::size_of;
use triq_message_types::{
    Acceleration, AttitudeCommand, AttitudeReference, Barometer, Body, ControlCommand, Depth, Drive, EstimatorStatus,
    Frame, Gnss, Imu, MOUNTS, Magnetometer, Mission, Motion, Mounts, Navigation, Pose, Rotors, Surfaces, Trajectory,
    Velocity, Waypoint, World, Wrench, XboxState, buttons, fixes, modes, phases, shapes,
};

fn close(a: [f32; 3], b: [f32; 3]) -> bool {
    a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-4)
}

#[test]
fn a_controller_state_says_which_buttons_are_down() {
    let held = XboxState { connected: true, buttons: buttons::A | buttons::LEFT_BUMPER, ..Default::default() };
    assert!(held.pressed(buttons::A) && !held.pressed(buttons::B));
    assert!(held.pressed(buttons::A | buttons::LEFT_BUMPER) && !held.pressed(buttons::A | buttons::B));
    assert_eq!(held.pressed_names(), ["A", "LB"]);
    // A controller that is gone is all zeros.
    assert_eq!(XboxState::default().pressed_names(), [""; 0]);
    assert!(!XboxState::default().connected);
}

#[test]
fn a_pose_is_moved_along_its_own_axes() {
    let at = Pose { translation: [1.0, 2.0, 3.0], ..Pose::IDENTITY };
    assert!(close(at.offset([1.0, 0.0, 0.0]).translation, [2.0, 2.0, 3.0]));
    // Turned a quarter to the left, its own x axis points along the world's -z.
    let (sin, cos) = (FRAC_PI_2 / 2.0).sin_cos();
    let turned = Pose { rotation: [0.0, sin, 0.0, cos], ..at };
    assert!(close(turned.offset([1.0, 0.0, 0.0]).translation, [1.0, 2.0, 2.0]));
    assert_eq!(turned.offset([1.0, 0.0, 0.0]).rotation, turned.rotation);
    assert_eq!(Pose::default(), Pose::IDENTITY);
}

#[test]
fn a_body_says_how_each_of_its_mounts_moves() {
    let at = |north: f64| Motion { time: 2.5, position: [north, 0.0, -1.0], ..Motion::ORIGIN };
    let mounts = Mounts::new(&[at(0.25), at(-0.25)]);
    assert_eq!(mounts.count, 2);
    assert_eq!((mounts.get(0), mounts.get(1)), (Some(&at(0.25)), Some(&at(-0.25))));
    assert_eq!(mounts.get(2), None, "there is no third mount");
    // A body has room for eight, and says so with a count of eight when given more.
    let many: Vec<Motion> = (0..12).map(|index| at(f64::from(index))).collect();
    let full = Mounts::new(&many);
    assert_eq!((full.count as usize, MOUNTS), (8, 8));
    assert_eq!((full.get(7), full.get(8)), (Some(&at(7.0)), None));
    // A count from elsewhere that is too large is not believed past the room there is.
    assert_eq!(Mounts { count: 99, ..full }.get(8), None);
    // With no mounts there is none to ask for, and the room is filled with motions at the origin.
    assert_eq!((Mounts::default().count, Mounts::default().get(0)), (0, None));
    assert_eq!(Mounts::default().mount, [Motion::ORIGIN; MOUNTS]);
}

#[test]
fn a_motion_starts_at_the_origin_level_facing_north_and_still() {
    let motion = Motion::default();
    assert_eq!(motion, Motion::ORIGIN);
    // The quaternion that turns nothing: x, y and z are zero, and w is one.
    assert_eq!(motion.attitude, [0.0, 0.0, 0.0, 1.0]);
    assert_eq!((motion.time, motion.position, motion.velocity), (0.0, [0.0; 3], [0.0; 3]));
    assert_eq!((motion.rates, motion.specific_force), ([0.0; 3], [0.0; 3]));
}

#[test]
fn a_body_is_listed_by_the_name_of_its_node() {
    let body = Body::new("q1.body", shapes::MULTIROTOR, 0.5, [1.0, 2.0, -3.0], Motion::ORIGIN.attitude);
    assert_eq!(body.name(), "q1.body");
    assert_eq!((body.shape, body.size, body.position), (shapes::MULTIROTOR, 0.5, [1.0, 2.0, -3.0]));
    // A node's name is at most 32 characters, and all 32 fit.
    let longest = "a".repeat(32);
    assert_eq!(Body::new(&longest, shapes::BALL, 1.0, [0.0; 3], Motion::ORIGIN.attitude).name(), longest);
    // A body that is nothing yet has no name, and faces north as a motion does.
    assert_eq!(Body::default().name(), "");
    assert_eq!(Body::default().attitude, Motion::ORIGIN.attitude);
    // No two shapes are the same number.
    let all = [shapes::BALL, shapes::BOX, shapes::UNICYCLE, shapes::MULTIROTOR, shapes::FIXED_WING];
    assert!(all.iter().enumerate().all(|(index, shape)| !all[..index].contains(shape)));
}

#[test]
fn a_controller_is_commanded_in_the_modes_roscopter_numbers() {
    // The numbers are those of ROScopter's `ControllerCommand`, so that a log of one reads as the other.
    let numbered = [
        modes::POSITION_YAW,
        modes::VELOCITY_ALTITUDE_YAW_RATE,
        modes::ACCELERATION_YAW_RATE,
        modes::VELOCITY_YAW_RATE,
        modes::POSITION_VERTICAL_VELOCITY_YAW,
        modes::ATTITUDE_YAW_THROTTLE,
        modes::ATTITUDE_YAW_RATE_THROTTLE,
        modes::BODY_RATES_THROTTLE,
        modes::WRENCH,
        modes::ATTITUDE_YAW_THRUST,
        modes::ATTITUDE_YAW_RATE_THRUST,
        modes::BODY_RATES_THRUST,
    ];
    assert_eq!(numbered, [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]);
    let named = [
        "position, yaw",
        "velocity, altitude, yaw rate",
        "acceleration, yaw rate",
        "velocity, yaw rate",
        "position, vertical velocity, yaw",
        "attitude, yaw, throttle",
        "attitude, yaw rate, throttle",
        "body rates, throttle",
        "wrench",
        "attitude, yaw, thrust",
        "attitude, yaw rate, thrust",
        "body rates, thrust",
    ];
    assert_eq!(numbered.map(modes::name), named.map(Some));
    assert_eq!(modes::name(12), None);
    // A command that says nothing is not one to follow.
    assert!(!ControlCommand::default().valid && !AttitudeCommand::default().valid);
    assert_eq!(AttitudeCommand::default().attitude, Motion::ORIGIN.attitude);
    assert_eq!(AttitudeCommand::default().reference.attitude, Motion::ORIGIN.attitude);
}

#[test]
fn a_path_manager_says_which_phase_it_is_in() {
    let all = [
        phases::IDLE,
        phases::FLYING,
        phases::HOLDING,
        phases::RETURNING,
        phases::LANDING,
        phases::LANDED,
        phases::WAITING,
        phases::TAKING_OFF,
        phases::TAKEOFF_HOLDING,
    ];
    assert_eq!(all, [0, 1, 2, 3, 4, 5, 6, 7, 8]);
    let named =
        ["idle", "flying", "holding", "returning", "landing", "landed", "waiting", "taking off", "takeoff holding"];
    assert_eq!(all.map(phases::name), named.map(Some));
    assert_eq!(phases::name(9), None);
    // With no mission it is idle, and on its way to no waypoint.
    assert_eq!((Navigation::default().phase, Navigation::default().waypoint), (phases::IDLE, -1));
}

#[test]
fn what_a_body_is_told_says_when_it_was_worked_out() {
    // Whatever drives a body from how something moves gives what it sends that motion's time.
    // What is driven by hand, as by a controller's sticks, has no such time and leaves it zero.
    let wrench = Wrench { time: 2.5, force: [0.0, 0.0, -34.3], torque: [0.0; 3] };
    assert_eq!((wrench.time, Wrench::default().time), (2.5, 0.0));
    let times = [
        Velocity::default().time,
        Acceleration::default().time,
        Drive::default().time,
        Surfaces::default().time,
        Rotors::default().time,
    ];
    assert_eq!(times, [0.0; 5]);
    assert_eq!(World::default().time, 0.0);
}

#[test]
fn a_satellite_fix_is_none_flat_or_full() {
    assert_eq!([fixes::NONE, fixes::FLAT, fixes::FULL], [0, 2, 3]);
    assert_eq!(Gnss::default().fix, fixes::NONE);
}

#[test]
fn no_message_changes_size() {
    // Two programs agree on a message by its name and its size. A field added to one changes its
    // size, and programs built before and after no longer hear each other: so that is a new
    // message with a new name, and never a change to one that is in use. Mounts is the one that
    // was changed: it was a rig's pose and a row of points, until bodies came with mounts of
    // their own, and a program built before that does not hear one built after.
    let sizes = [
        ("XboxState", size_of::<XboxState>(), 20),
        ("Pose", size_of::<Pose>(), 28),
        ("Frame", size_of::<Frame>(), 16),
        ("Depth", size_of::<Depth>(), 56),
        ("Motion", size_of::<Motion>(), 136),
        ("Mounts", size_of::<Mounts>(), 8 + 8 * 136),
        ("Body", size_of::<Body>(), 96),
        ("World", size_of::<World>(), 8),
        ("Velocity", size_of::<Velocity>(), 56),
        ("Acceleration", size_of::<Acceleration>(), 56),
        ("Drive", size_of::<Drive>(), 24),
        ("Surfaces", size_of::<Surfaces>(), 40),
        ("Wrench", size_of::<Wrench>(), 56),
        ("Rotors", size_of::<Rotors>(), 80),
        ("ControlCommand", size_of::<ControlCommand>(), 56),
        ("AttitudeReference", size_of::<AttitudeReference>(), 88),
        ("AttitudeCommand", size_of::<AttitudeCommand>(), 144),
        ("Imu", size_of::<Imu>(), 56),
        ("Gnss", size_of::<Gnss>(), 64),
        ("Barometer", size_of::<Barometer>(), 24),
        ("Magnetometer", size_of::<Magnetometer>(), 32),
        ("EstimatorStatus", size_of::<EstimatorStatus>(), 184),
        ("Waypoint", size_of::<Waypoint>(), 56),
        ("Mission", size_of::<Mission>(), 16),
        ("Trajectory", size_of::<Trajectory>(), 152),
        ("Navigation", size_of::<Navigation>(), 16),
    ];
    for (name, is, was) in sizes {
        assert_eq!(is, was, "{name}");
    }
}

#[test]
fn an_estimator_counts_what_it_refused_of_each_sensor() {
    let status =
        EstimatorStatus { rejected_gnss: 1, rejected_barometer: 2, rejected_magnetometer: 3, ..Default::default() };
    assert_eq!((status.rejected_gnss, status.rejected_barometer, status.rejected_magnetometer), (1, 2, 3));
    assert!(!EstimatorStatus::default().located);
}

#[test]
fn the_messages_of_bodies_and_flight_stacks_are_called_by_their_own_names() {
    use triq::Payload;
    fn name<T: Payload>() -> String {
        T::message_type::<()>().to_string()
    }
    let names = [
        name::<Motion>(),
        name::<Velocity>(),
        name::<Acceleration>(),
        name::<Drive>(),
        name::<Surfaces>(),
        name::<Wrench>(),
        name::<Rotors>(),
        name::<ControlCommand>(),
        name::<AttitudeReference>(),
        name::<AttitudeCommand>(),
        name::<Imu>(),
        name::<Gnss>(),
        name::<Barometer>(),
        name::<Magnetometer>(),
        name::<EstimatorStatus>(),
        name::<Trajectory>(),
        name::<Navigation>(),
    ];
    let expected = [
        "Motion",
        "Velocity",
        "Acceleration",
        "Drive",
        "Surfaces",
        "Wrench",
        "Rotors",
        "ControlCommand",
        "AttitudeReference",
        "AttitudeCommand",
        "Imu",
        "Gnss",
        "Barometer",
        "Magnetometer",
        "EstimatorStatus",
        "Trajectory",
        "Navigation",
    ];
    assert_eq!(names, expected);
    // A world's bodies are a list with when it was beside it, and a mission is its waypoints with what it is.
    assert_eq!(<[Body] as Payload>::message_type::<World>().to_string(), "Body[] + World");
    assert_eq!(<[Waypoint] as Payload>::message_type::<Mission>().to_string(), "Waypoint[] + Mission");
}

#[test]
fn every_message_is_called_what_it_was_before_it_was_kept_here() {
    // Programs agree on a message by what it is called. These are the names the messages had
    // in the crates they came from, so that a program built before hears one built after.
    use triq::Payload;
    let small = [
        <XboxState as Payload>::message_type::<()>(),
        <Pose as Payload>::message_type::<()>(),
        <Mounts as Payload>::message_type::<()>(),
    ];
    assert_eq!(small.map(|message| message.to_string()), ["XboxState", "Pose", "Mounts"]);
    // A picture is its pixels, and a depth map its metres, each with what it is beside them.
    assert_eq!(<[u8] as Payload>::message_type::<Frame>().to_string(), "u8[] + Frame");
    assert_eq!(<[f32] as Payload>::message_type::<Depth>().to_string(), "f32[] + Depth");
}
