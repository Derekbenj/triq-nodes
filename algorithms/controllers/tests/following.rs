//! What each follower and each controller does with what it is told, a step at a time: an end is
//! said, and a failure is a silence. A goodbye (a trajectory that has landed, a command that is not
//! valid) lets it go at once; what stops coming without one is held, and that is said once; what
//! comes again is followed again; before the first, and after time goes back, nothing is sent.
//!
//! Each flies a vehicle whose numbers are easy: 2 kg under 10 m/s² of gravity, so 20 N of weight.
//! Every loop is inert until a test gives it a gain, and nothing here integrates, so every number
//! is a gain times an error. Estimates are a sixteenth of a second apart, from 1 s, and what is
//! told is followed for half a second from the first estimate after it: the estimates at 1 s and
//! after start the loops and are not answered, those to 1.5 s follow it, and from 1.5625 s it is
//! held.
use glam::{DQuat, DVec3};
use triq_algorithm_controllers::{
    Cascade, CascadeSettings, FlatnessFollower, FlatnessSettings, Follower, FollowerSettings, Following, PidGains,
    QuaternionController, QuaternionSettings,
};
use triq_message_types::{AttitudeCommand, AttitudeReference, ControlCommand, Motion, Trajectory, Wrench, modes};

const OFF: PidGains = PidGains { kp: 0.0, ki: 0.0, kd: 0.0, tau: 0.05, min: None, max: None };

/// The time of the `n`-th estimate.
fn at(n: u32) -> f64 {
    1.0 + f64::from(n) / 16.0
}

fn near(actual: &[f64], expected: &[f64]) {
    let off = actual.iter().zip(expected).map(|(a, e)| (a - e).abs()).fold(0.0, f64::max);
    assert!(off < 1e-12, "{actual:?}, not {expected:?}");
}

/// Half a metre south of where it is told to be, still, level and facing north.
fn south(time: f64) -> Motion {
    Motion { time, position: [1.5, 0.0, -3.0], ..Motion::ORIGIN }
}

/// Going north at 1 m/s past 2 m north, 3 m up, facing 0.3 rad and turning right at 0.2 rad/s.
fn going() -> Trajectory {
    Trajectory {
        position: [2.0, 0.0, -3.0],
        velocity: [1.0, 0.0, 0.0],
        yaw: 0.3,
        yaw_rate: 0.2,
        ..Trajectory::default()
    }
}

/// The north loop 1 m/s² per m, damped 1 m/s² per m/s of the velocity error; the heading loop
/// 1 rad/s per rad.
fn follower() -> Follower {
    let north = PidGains { kp: 1.0, kd: 1.0, ..OFF };
    let settings = FollowerSettings {
        mass: 2.0,
        gravity: 10.0,
        position: [north, OFF, OFF],
        yaw: PidGains { kp: 1.0, ..OFF },
        descent_window: 3.0,
        min_lift: 0.4,
        induced_drag: 0.0,
        timeout: 0.5,
    };
    Follower::new(settings).unwrap()
}

/// Roll, pitch, yaw rate and thrust, asked for `north` m/s² and a heading that turns at `turning`
/// rad/s: a force per unit of mass of (north, 0, -10), pitched forward by atan(north/10), and the
/// turn about the pitched body's own down, `turning`·cos θ; the weight, level.
fn asked(north: f64, turning: f64) -> [f64; 4] {
    let pitch = (-north).atan2(10.0);
    [0.0, pitch, turning * pitch.cos(), 20.0]
}

/// Following `going()` from `south`: 0.5 m short and 1 m/s slow, 1.5 m/s² north; and the heading
/// 0.3 rad off, 1·0.3 rad/s, with the trajectory's 0.2 rad/s.
fn following_going() -> [f64; 4] {
    asked(1.5, 0.5)
}

/// Holding `going()` at rest, from `south`: 0.5 m short and nothing more, 0.5 m/s² north; and the
/// heading 0.3 rad off, with nothing of the trajectory's turn.
fn holding_going() -> [f64; 4] {
    asked(0.5, 0.3)
}

#[test]
fn a_follower_follows_its_trajectory_until_it_is_stale_then_holds_its_place_and_yaw_at_rest() {
    let mut following = Following::new(follower(), 0.5);
    following.hear(going());
    assert_eq!(following.answer(&south(at(0))), Ok(None));
    for n in 1..=8 {
        let command = following.answer(&south(at(n))).unwrap().expect("it answers");
        assert_eq!((command.time, command.mode, command.valid), (at(n), modes::ATTITUDE_YAW_RATE_THRUST, true));
        near(&command.values, &following_going());
        assert_eq!(following.take_news(), None, "at {}", at(n));
    }
    // Past half a second it holds, for as long as estimates come, and says so once.
    for n in 9..=200 {
        let command = following.answer(&south(at(n))).unwrap().expect("it holds");
        assert_eq!((command.time, command.valid), (at(n), true));
        near(&command.values, &holding_going());
        let news = following.take_news();
        if n == 9 {
            let news = news.expect("it says it holds");
            assert!(news.contains("trajectory stopped coming") && news.contains("holds"), "{news}");
        } else {
            assert_eq!(news, None, "at {}", at(n));
        }
    }
    // A trajectory that comes again is followed again, for its half second, and nothing more is said.
    following.hear(going());
    for n in 201..=208 {
        near(&following.answer(&south(at(n))).unwrap().expect("it answers").values, &following_going());
        assert_eq!(following.take_news(), None);
    }
}

#[test]
fn told_it_has_landed_a_follower_sends_one_command_that_is_not_valid_and_is_silent_until_a_new_trajectory() {
    let mut following = Following::new(follower(), 0.5);
    following.hear(going());
    for n in 0..=3 {
        following.answer(&south(at(n))).unwrap();
    }
    following.hear(Trajectory { landed: true, ..going() });
    let goodbye = following.answer(&south(at(4))).unwrap().expect("it says goodbye");
    assert_eq!((goodbye.time, goodbye.valid), (at(4), false));
    // Silent, and not holding: a goodbye is not news.
    for n in 5..=40 {
        assert_eq!(following.answer(&south(at(n))), Ok(None), "at {}", at(n));
        assert_eq!(following.take_news(), None);
    }
    following.hear(going());
    near(&following.answer(&south(at(41))).unwrap().expect("it answers").values, &following_going());
}

#[test]
fn a_follower_sends_nothing_before_its_first_trajectory_nor_after_time_goes_back() {
    let mut following = Following::new(follower(), 0.5);
    for n in 0..=10 {
        assert_eq!(following.answer(&south(at(n))), Ok(None));
    }
    following.hear(going());
    near(&following.answer(&south(at(11))).unwrap().expect("it answers").values, &following_going());
    // The world starts again at 0: what it was told came before, and is neither followed nor held,
    // though the new clock runs on past when it came.
    for n in 0..=60 {
        assert_eq!(following.answer(&south(f64::from(n) / 16.0)), Ok(None), "at {} s", f64::from(n) / 16.0);
    }
    assert_eq!(following.take_news(), None);
}

#[test]
fn with_a_timeout_of_0_a_follower_follows_its_trajectory_until_a_newer_one_comes() {
    let mut following = Following::new(follower(), 0.0);
    following.hear(going());
    following.answer(&south(at(0))).unwrap();
    for n in 1..=400 {
        near(&following.answer(&south(at(n))).unwrap().expect("it answers").values, &following_going());
    }
    assert_eq!(following.take_news(), None);
    // And through the world starting again, as before.
    assert_eq!(following.answer(&south(0.0)), Ok(None));
    near(&following.answer(&south(0.0625)).unwrap().expect("it answers").values, &following_going());
}

/// The flatness follower of the same vehicle, flown as told, with the same north loop.
fn flatness() -> FlatnessFollower {
    let north = PidGains { kp: 1.0, kd: 1.0, ..OFF };
    let settings = FlatnessSettings {
        mass: 2.0,
        gravity: 10.0,
        position: [north, OFF, OFF],
        descent_window: 3.0,
        min_lift: 0.4,
        max_tilt: None,
        induced_drag: 0.0,
        timeout: 0.5,
    };
    FlatnessFollower::new(settings).unwrap()
}

/// Its reference's rates, its thrust, and the down axis it aims for.
fn flown(command: &AttitudeCommand) -> ([f64; 3], f64, DVec3) {
    (command.reference.rates, command.thrust, DQuat::from_array(command.attitude) * DVec3::Z)
}

#[test]
fn a_flatness_follower_follows_its_trajectory_until_it_is_stale_then_holds_its_place_and_yaw_at_rest() {
    // Following, the reference is level, facing 0.3 rad and turning at the trajectory's 0.2 rad/s
    // about down; what it aims at makes the force (1.5, 0, -10) per kilogram, 2·√102.25 N along its
    // own down axis. Held, the reference turns at nothing, and the force is (0.5, 0, -10).
    let mut following = Following::new(flatness(), 0.5);
    following.hear(going());
    assert_eq!(following.answer(&south(at(0))), Ok(None));
    let along = |north: f64| DVec3::new(-north, 0.0, 10.0).normalize();
    for n in 1..=8 {
        let command = following.answer(&south(at(n))).unwrap().expect("it answers");
        let (rates, thrust, down) = flown(&command);
        near(&rates, &[0.0, 0.0, 0.2]);
        near(&[thrust, command.reference.thrust], &[2.0 * 102.25f64.sqrt(), 20.0]);
        assert!((down - along(1.5)).length() < 1e-12, "{down}");
        assert_eq!((command.time, command.valid), (at(n), true));
    }
    for n in 9..=200 {
        let command = following.answer(&south(at(n))).unwrap().expect("it holds");
        let (rates, thrust, down) = flown(&command);
        near(&rates, &[0.0; 3]);
        near(&[thrust, command.reference.thrust], &[2.0 * 100.25f64.sqrt(), 20.0]);
        assert!((down - along(0.5)).length() < 1e-12, "{down}");
        let news = following.take_news();
        assert_eq!(news.is_some(), n == 9, "at {}: {news:?}", at(n));
    }
    following.hear(going());
    assert_eq!(flown(&following.answer(&south(at(201))).unwrap().expect("it answers")).0, [0.0, 0.0, 0.2]);
    assert_eq!(following.take_news(), None);
}

#[test]
fn told_it_has_landed_a_flatness_follower_sends_one_command_that_is_not_valid_and_is_silent() {
    let mut following = Following::new(flatness(), 0.5);
    following.hear(going());
    for n in 0..=3 {
        following.answer(&south(at(n))).unwrap();
    }
    following.hear(Trajectory { landed: true, ..going() });
    let goodbye = following.answer(&south(at(4))).unwrap().expect("it says goodbye");
    assert_eq!((goodbye.time, goodbye.valid), (at(4), false));
    for n in 5..=40 {
        assert_eq!(following.answer(&south(at(n))), Ok(None), "at {}", at(n));
    }
    assert_eq!(following.take_news(), None);
    following.hear(going());
    assert!(following.answer(&south(at(41))).unwrap().is_some_and(|command| command.valid));
}

#[test]
fn a_flatness_follower_sends_nothing_before_its_first_trajectory_nor_after_time_goes_back() {
    let mut following = Following::new(flatness(), 0.5);
    for n in 0..=10 {
        assert_eq!(following.answer(&south(at(n))), Ok(None));
    }
    following.hear(going());
    assert!(following.answer(&south(at(11))).unwrap().is_some());
    for n in 0..=60 {
        assert_eq!(following.answer(&south(f64::from(n) / 16.0)), Ok(None));
    }
    assert_eq!(following.take_news(), None);
}

/// The cascade of the same vehicle, which hovers at half throttle, with every loop inert.
fn cascade_settings() -> CascadeSettings {
    CascadeSettings {
        mass: 2.0,
        gravity: 10.0,
        position: [OFF; 3],
        velocity: [OFF; 3],
        attitude: [OFF; 3],
        rates: [OFF; 3],
        yaw: OFF,
        max_angle: [1.2; 2],
        max_rate: [5.0; 3],
        max_torque: [100.0; 3],
        min_throttle: 0.0,
        max_throttle: 1.0,
        equilibrium_throttle: 0.5,
        timeout: 0.5,
    }
}

/// Roll and pitch held at 1 N m per radian, and the yaw rate at 1 N m per rad/s.
fn cascade() -> Cascade {
    let one = PidGains { kp: 1.0, ..OFF };
    Cascade::new(CascadeSettings { attitude: [one, one, OFF], rates: [OFF, OFF, one], ..cascade_settings() }).unwrap()
}

/// Rolled 0.1 rad and pitched 0.05, facing north, and turning right about its own down at 0.3 rad/s.
fn tilted(time: f64) -> Motion {
    let attitude = DQuat::from_rotation_y(0.05) * DQuat::from_rotation_x(0.1);
    Motion { time, attitude: attitude.to_array(), rates: [0.0, 0.0, 0.3], ..Motion::ORIGIN }
}

fn wrench_of(command: [f64; 4]) -> ControlCommand {
    ControlCommand { time: 0.0, mode: modes::WRENCH, values: command, valid: true }
}

#[test]
fn a_cascade_follows_its_command_until_it_is_stale_then_holds_the_vehicle_level_with_its_weight() {
    // Asked for a wrench, it sends it. Held, it is asked for no roll, no pitch and no yaw rate, with
    // the weight: 1 N m per radian back from the roll and the pitch, 1 N m per rad/s against the
    // turn, and 20 N.
    let mut following = Following::new(cascade(), 0.5);
    following.hear(wrench_of([0.1, 0.2, 0.3, 25.0]));
    assert_eq!(following.answer(&tilted(at(0))), Ok(None));
    for n in 1..=8 {
        let wrench = following.answer(&tilted(at(n))).unwrap().expect("it answers");
        assert_eq!(wrench, Wrench { time: at(n), force: [0.0, 0.0, -25.0], torque: [0.1, 0.2, 0.3] });
    }
    assert_eq!(following.take_news(), None);
    for n in 9..=200 {
        let wrench = following.answer(&tilted(at(n))).unwrap().expect("it holds");
        assert_eq!((wrench.time, wrench.force), (at(n), [0.0, 0.0, -20.0]));
        near(&wrench.torque, &[-0.1, -0.05, -0.3]);
        let news = following.take_news();
        if n == 9 {
            let news = news.expect("it says it holds");
            assert!(news.contains("command stopped coming") && news.contains("level"), "{news}");
        } else {
            assert_eq!(news, None, "at {}", at(n));
        }
    }
    following.hear(wrench_of([0.1, 0.2, 0.3, 25.0]));
    assert_eq!(following.answer(&tilted(at(201))).unwrap().expect("it answers").torque, [0.1, 0.2, 0.3]);
    assert_eq!(following.take_news(), None);
}

#[test]
fn a_command_that_is_not_valid_lets_a_cascade_go_at_once_and_it_sends_nothing() {
    // Its roll rate loop only integrates, 1 N m per rad/s each second, so that the torque says what
    // the loop learned: a command after the goodbye starts it from nothing.
    let learning = PidGains { ki: 1.0, ..OFF };
    let settings = CascadeSettings { rates: [learning, OFF, OFF], ..cascade_settings() };
    let mut following = Following::new(Cascade::new(settings).unwrap(), 0.5);
    let roll = ControlCommand { time: 0.0, mode: modes::BODY_RATES_THRUST, values: [1.0, 0.0, 0.0, 20.0], valid: true };
    following.hear(roll);
    following.answer(&Motion { time: at(0), ..Motion::ORIGIN }).unwrap();
    for n in 1..=4 {
        let wrench = following.answer(&Motion { time: at(n), ..Motion::ORIGIN }).unwrap().expect("it answers");
        assert_eq!(wrench.torque[0], f64::from(n - 1) / 16.0);
    }
    following.hear(ControlCommand { valid: false, ..roll });
    for n in 5..=40 {
        assert_eq!(following.answer(&Motion { time: at(n), ..Motion::ORIGIN }), Ok(None), "at {}", at(n));
    }
    assert_eq!(following.take_news(), None);
    following.hear(roll);
    let again = following.answer(&Motion { time: at(41), ..Motion::ORIGIN }).unwrap().expect("it answers");
    assert_eq!(again.torque, [0.0; 3]);
}

#[test]
fn a_cascade_sends_nothing_before_its_first_command_nor_after_time_goes_back() {
    let mut following = Following::new(cascade(), 0.5);
    for n in 0..=10 {
        assert_eq!(following.answer(&tilted(at(n))), Ok(None));
    }
    following.hear(wrench_of([0.1, 0.2, 0.3, 25.0]));
    assert!(following.answer(&tilted(at(11))).unwrap().is_some());
    for n in 0..=60 {
        assert_eq!(following.answer(&tilted(f64::from(n) / 16.0)), Ok(None));
    }
    assert_eq!(following.take_news(), None);
}

/// The quaternion controller of the same vehicle: 1 N m per unit of error about each axis, and
/// about down damped by 1 N m per rad/s.
fn quaternion() -> QuaternionController {
    let one = PidGains { kp: 1.0, ..OFF };
    let settings = QuaternionSettings {
        mass: 2.0,
        gravity: 10.0,
        inertia: [[0.1, 0.0, 0.0], [0.0, 0.2, 0.0], [0.0, 0.0, 0.3]],
        attitude: [one, one, PidGains { kd: 1.0, ..one }],
        max_torque: [100.0; 3],
        min_thrust: 0.0,
        max_thrust: 100.0,
        max_tilt: None,
        timeout: 0.5,
    };
    QuaternionController::new(settings).unwrap()
}

/// Facing 1 rad, rolled 0.2 rad, and turning about its own down at 0.3 rad/s.
fn banked(time: f64) -> Motion {
    let attitude = DQuat::from_rotation_z(1.0) * DQuat::from_rotation_x(0.2);
    Motion { time, attitude: attitude.to_array(), rates: [0.0, 0.0, 0.3], ..Motion::ORIGIN }
}

/// To be as `banked` is, turning as it turns, with 25 N.
fn as_it_is() -> AttitudeCommand {
    let attitude = (DQuat::from_rotation_z(1.0) * DQuat::from_rotation_x(0.2)).to_array();
    let reference =
        AttitudeReference { attitude, rates: [0.0, 0.0, 0.3], angular_acceleration: [0.0; 3], thrust: 25.0 };
    AttitudeCommand { time: 0.0, reference, attitude, thrust: 25.0, valid: true }
}

#[test]
fn a_quaternion_controller_follows_its_command_until_it_is_stale_then_holds_the_vehicle_level_facing_as_it_does() {
    // Asked to be as it is, it needs no torque: nothing is off, and ω × Jω is none for a turn about
    // a principal axis. Held, it aims level, facing 1 rad as it does, with the weight: the tilt to
    // take off is 0.2 rad about its front, an error of 2 sin 0.1, turned back at 1 N m per unit;
    // about down nothing is off, and the turn is damped, -0.3 N m. The 20 N asked along the world's
    // up is made along the body's, 20 cos 0.2.
    let mut following = Following::new(quaternion(), 0.5);
    following.hear(as_it_is());
    assert_eq!(following.answer(&banked(at(0))), Ok(None));
    for n in 1..=8 {
        let wrench = following.answer(&banked(at(n))).unwrap().expect("it answers");
        assert_eq!(wrench.time, at(n));
        near(&wrench.force, &[0.0, 0.0, -25.0]);
        near(&wrench.torque, &[0.0; 3]);
    }
    assert_eq!(following.take_news(), None);
    for n in 9..=200 {
        let wrench = following.answer(&banked(at(n))).unwrap().expect("it holds");
        assert_eq!(wrench.time, at(n));
        near(&wrench.force, &[0.0, 0.0, -20.0 * 0.2f64.cos()]);
        near(&wrench.torque, &[-2.0 * 0.1f64.sin(), 0.0, -0.3]);
        let news = following.take_news();
        if n == 9 {
            let news = news.expect("it says it holds");
            assert!(news.contains("attitude stopped coming") && news.contains("level"), "{news}");
        } else {
            assert_eq!(news, None, "at {}", at(n));
        }
    }
    following.hear(as_it_is());
    near(&following.answer(&banked(at(201))).unwrap().expect("it answers").force, &[0.0, 0.0, -25.0]);
    assert_eq!(following.take_news(), None);
}

#[test]
fn a_command_that_is_not_valid_lets_a_quaternion_controller_go_at_once_and_it_sends_nothing() {
    let mut following = Following::new(quaternion(), 0.5);
    following.hear(as_it_is());
    for n in 0..=3 {
        following.answer(&banked(at(n))).unwrap();
    }
    following.hear(AttitudeCommand { valid: false, ..as_it_is() });
    for n in 4..=40 {
        assert_eq!(following.answer(&banked(at(n))), Ok(None), "at {}", at(n));
    }
    assert_eq!(following.take_news(), None);
    following.hear(as_it_is());
    assert!(following.answer(&banked(at(41))).unwrap().is_some());
}

#[test]
fn a_quaternion_controller_sends_nothing_before_its_first_command_nor_after_time_goes_back() {
    let mut following = Following::new(quaternion(), 0.5);
    for n in 0..=10 {
        assert_eq!(following.answer(&banked(at(n))), Ok(None));
    }
    following.hear(as_it_is());
    assert!(following.answer(&banked(at(11))).unwrap().is_some());
    for n in 0..=60 {
        assert_eq!(following.answer(&banked(f64::from(n) / 16.0)), Ok(None));
    }
    assert_eq!(following.take_news(), None);
}

#[test]
fn new_settings_keep_what_is_followed_and_whether_it_is_held() {
    // Held, and given new settings: it goes on holding, and says nothing more.
    let mut following = Following::new(follower(), 0.5);
    following.hear(going());
    for n in 0..=9 {
        following.answer(&south(at(n))).unwrap();
    }
    assert!(following.take_news().is_some());
    following.set(follower(), 0.5);
    near(&following.answer(&south(at(10))).unwrap().expect("it holds").values, &holding_going());
    assert_eq!(following.take_news(), None);
}
