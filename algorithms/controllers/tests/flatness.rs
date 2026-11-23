//! The flatness follower: the attitude, rates, angular acceleration and thrust a trajectory asks
//! for, built with no Euler angles, where that cannot be done, and what the follower sends.
//!
//! Most tests fly a vehicle whose numbers are easy: 2 kg under 10 m/s² of gravity, so 20 N of
//! weight.
use glam::{DMat3, DQuat, DVec3};
use serde_json::json;
use std::f64::consts::{FRAC_PI_2, PI};
use triq_algorithm_controllers::{FlatnessFollower, FlatnessSettings, PidGains, attitude_reference};
use triq_message_types::{AttitudeCommand, AttitudeReference, Motion, Trajectory};

const DT: f64 = 0.01;
const OFF: PidGains = PidGains { kp: 0.0, ki: 0.0, kd: 0.0, tau: 0.05, min: None, max: None };

fn settings() -> FlatnessSettings {
    FlatnessSettings { mass: 2.0, gravity: 10.0, position: [OFF; 3], descent_window: 3.0, timeout: 0.5 }
}

fn flat(trajectory: &Trajectory) -> AttitudeReference {
    attitude_reference(trajectory, 2.0, 10.0).unwrap()
}

/// The angle between two attitudes, in radians: twice the length of the vector part of the turn
/// from one to the other, which is good near none.
fn apart(one: [f64; 4], other: DQuat) -> f64 {
    2.0 * (DQuat::from_array(one).inverse() * other).xyz().length()
}

fn assert_still(reference: &AttitudeReference) {
    assert_eq!((reference.rates, reference.angular_acceleration), ([0.0; 3], [0.0; 3]), "{reference:?}");
}

#[test]
fn holding_still_it_is_level_facing_the_heading_with_the_weight_and_nothing_turning() {
    let reference = flat(&Trajectory { yaw: 1.0, ..Trajectory::default() });
    assert!(apart(reference.attitude, DQuat::from_rotation_z(1.0)) < 1e-15, "{reference:?}");
    assert_still(&reference);
    assert_eq!(reference.thrust, 20.0);
}

#[test]
fn a_steady_acceleration_north_tilts_the_nose_down_by_atan_a_over_g() {
    // 5 m/s² north under 10: the thrust leans forward by atan(1/2), with √125 m/s² of it.
    let north = Trajectory { acceleration: [5.0, 0.0, 0.0], ..Trajectory::default() };
    let reference = flat(&north);
    assert!(apart(reference.attitude, DQuat::from_rotation_y(-0.5f64.atan())) < 1e-15, "{reference:?}");
    assert_still(&reference);
    assert!((reference.thrust - 2.0 * 125f64.sqrt()).abs() < 1e-12);
    // Facing east, north is to the left: it rolls left by as much.
    let reference = flat(&Trajectory { yaw: FRAC_PI_2, ..north });
    let rolled = DQuat::from_rotation_z(FRAC_PI_2) * DQuat::from_rotation_x(-0.5f64.atan());
    assert!(apart(reference.attitude, rolled) < 1e-15, "{reference:?}");
}

#[test]
fn going_up_and_down_alone_asks_for_no_tilt_and_no_turn() {
    // However the climb changes, the thrust stays along up: only its size changes.
    for down in [-2.0, 0.0, 2.0] {
        let vertical = Trajectory {
            acceleration: [0.0, 0.0, down],
            jerk: [0.0, 0.0, 0.3],
            snap: [0.0, 0.0, -0.2],
            yaw: -2.0,
            ..Trajectory::default()
        };
        let reference = flat(&vertical);
        assert!(apart(reference.attitude, DQuat::from_rotation_z(-2.0)) < 1e-15, "{reference:?}");
        assert_still(&reference);
        assert!((reference.thrust - 2.0 * (10.0 - down)).abs() < 1e-12);
    }
}

#[test]
fn asked_to_fall_faster_than_gravity_it_turns_upside_down_still_facing_the_heading() {
    // 2 g down: the thrust must push down by one g. Its front is the heading, its right to the
    // left of it, its down up: rolled a half turn.
    let reference = flat(&Trajectory { acceleration: [0.0, 0.0, 20.0], yaw: 0.4, ..Trajectory::default() });
    let upside_down = DQuat::from_rotation_z(0.4) * DQuat::from_rotation_x(PI);
    assert!(apart(reference.attitude, upside_down) < 1e-15, "{reference:?}");
    assert_eq!(reference.thrust, 20.0);
}

/// A trajectory that accelerates every way in waves, with its jerk and snap, and a heading that
/// turns faster and slower, through ±π.
fn waving(t: f64) -> Trajectory {
    let (a, b, c) = (1.1 * t, 0.8 * t, 1.3 * t);
    Trajectory {
        acceleration: [3.0 * a.sin(), -2.0 * b.cos(), 1.5 * c.sin() + 0.5],
        jerk: [3.3 * a.cos(), 1.6 * b.sin(), 1.95 * c.cos()],
        snap: [-3.63 * a.sin(), 1.28 * b.cos(), -2.535 * c.sin()],
        yaw: 0.7 * t + 0.3 * (0.9 * t).sin(),
        yaw_rate: 0.7 + 0.27 * (0.9 * t).cos(),
        yaw_acceleration: -0.243 * (0.9 * t).sin(),
        ..Trajectory::default()
    }
}

fn matrix(reference: &AttitudeReference) -> DMat3 {
    DMat3::from_quat(DQuat::from_array(reference.attitude))
}

#[test]
fn the_attitude_has_its_down_along_the_force_and_its_front_as_near_the_heading_as_can_be() {
    // Built here another way: the down axis is g·down − a over its length, and the front the
    // heading less its part along down, over its length. The thrust and gravity make a.
    for n in 0..40 {
        let trajectory = waving(0.2 * f64::from(n));
        let reference = flat(&trajectory);
        let force = 10.0 * DVec3::Z - DVec3::from_array(trajectory.acceleration);
        let down = force.normalize();
        let heading = DVec3::new(trajectory.yaw.cos(), trajectory.yaw.sin(), 0.0);
        let front = (heading - heading.dot(down) * down).normalize();
        let expected = DMat3::from_cols(front, down.cross(front), down);
        let built = matrix(&reference);
        assert!((built - expected).abs().to_cols_array().iter().all(|off| *off < 1e-14), "{built} against {expected}");
        let made = -reference.thrust / 2.0 * built.z_axis + 10.0 * DVec3::Z;
        assert!((made - DVec3::from_array(trajectory.acceleration)).length() < 1e-12, "{made}");
    }
}

#[test]
fn the_rates_and_angular_acceleration_are_how_the_attitude_built_turns() {
    // Central differences, h = 1e-4 s either way: the rates from the attitudes, R⁻¹Ṙ, and the
    // angular acceleration from the rates. Each is good to about h² times the third derivative
    // of what it differences, a few 1e-8 here, and rounding of 1e-16/h: within 1e-7 and 1e-6.
    let h = 1e-4;
    let turning = |t: f64| {
        let skew =
            matrix(&flat(&waving(t))).transpose() * (matrix(&flat(&waving(t + h))) - matrix(&flat(&waving(t - h))));
        DVec3::new(skew.y_axis.z, skew.z_axis.x, skew.x_axis.y) / (2.0 * h)
    };
    let rates = |t: f64| DVec3::from_array(flat(&waving(t)).rates);
    let (mut most_rate, mut most_acceleration) = (DVec3::ZERO, DVec3::ZERO);
    for n in 0..40 {
        let t = 0.2 * f64::from(n);
        let reference = flat(&waving(t));
        let (built, measured) = (DVec3::from_array(reference.rates), turning(t));
        assert!((built - measured).length() < 1e-7, "at {t} s: {built}, not {measured}");
        let changing = (rates(t + h) - rates(t - h)) / (2.0 * h);
        let built = DVec3::from_array(reference.angular_acceleration);
        assert!((built - changing).length() < 1e-6, "at {t} s: {built}, not {changing}");
        most_rate = most_rate.max(DVec3::from_array(reference.rates).abs());
        most_acceleration = most_acceleration.max(built.abs());
    }
    // Each part counts: the trajectory turns about every axis, and faster and slower.
    assert!(most_rate.min_element() > 0.1 && most_acceleration.min_element() > 0.1, "{most_rate} {most_acceleration}");
}

#[test]
fn in_free_fall_or_with_the_thrust_along_the_heading_there_is_no_attitude() {
    // Falling freely the thrust is nothing and points nowhere.
    assert!(
        attitude_reference(&Trajectory { acceleration: [0.0, 0.0, 10.0], ..Trajectory::default() }, 2.0, 10.0).is_err()
    );
    // 10 m/s² north and as much down: the thrust is all to the north, along a heading of 0. No
    // front square to it is nearer north than any other.
    let along = Trajectory { acceleration: [-10.0, 0.0, 10.0], ..Trajectory::default() };
    assert!(attitude_reference(&along, 2.0, 10.0).is_err());
    // Facing east instead, south is to its right: it is a body rolled right onto its side, and
    // fine.
    let reference = attitude_reference(&Trajectory { yaw: FRAC_PI_2, ..along }, 2.0, 10.0).unwrap();
    let on_its_side = DQuat::from_rotation_z(FRAC_PI_2) * DQuat::from_rotation_x(FRAC_PI_2);
    assert!(apart(reference.attitude, on_its_side) < 1e-15, "{reference:?}");
    // And what is not a number is refused.
    for broken in [
        Trajectory { yaw: f64::NAN, ..Trajectory::default() },
        Trajectory { jerk: [0.0, f64::INFINITY, 0.0], ..Trajectory::default() },
        Trajectory { snap: [f64::NAN, 0.0, 0.0], ..Trajectory::default() },
        Trajectory { yaw_acceleration: f64::INFINITY, ..Trajectory::default() },
    ] {
        assert!(attitude_reference(&broken, 2.0, 10.0).is_err(), "{broken:?}");
    }
}

#[test]
fn on_its_trajectory_the_follower_aims_at_the_reference() {
    let trajectory = Trajectory { position: [1.0, 2.0, -3.0], velocity: [0.5, -0.2, 0.1], ..waving(1.3) };
    let motion = Motion { time: 4.5, position: trajectory.position, velocity: trajectory.velocity, ..Motion::ORIGIN };
    let gains = FlatnessSettings { position: [PidGains { kp: 1.0, kd: 1.0, ..OFF }; 3], ..settings() };
    let command = FlatnessFollower::new(gains).unwrap().step(&motion, &trajectory, DT).unwrap();
    let reference = flat(&trajectory);
    assert_eq!(
        command,
        AttitudeCommand { time: 4.5, reference, attitude: reference.attitude, thrust: reference.thrust, valid: true }
    );
}

#[test]
fn off_its_trajectory_it_aims_at_the_correction_and_feeds_forward_the_reference() {
    // 1 m south of a trajectory that holds still facing north, at 1 m/s² per m: aim nose down by
    // atan(1/10), with 2·√101 N. The reference is still level.
    let gains = FlatnessSettings { position: [PidGains { kp: 1.0, ..OFF }; 3], ..settings() };
    let trajectory = Trajectory { position: [0.0, 0.0, -5.0], ..Trajectory::default() };
    let motion = Motion { position: [-1.0, 0.0, -5.0], ..Motion::ORIGIN };
    let command = FlatnessFollower::new(gains).unwrap().step(&motion, &trajectory, DT).unwrap();
    assert!(apart(command.attitude, DQuat::from_rotation_y(-0.1f64.atan())) < 1e-15, "{command:?}");
    assert!((command.thrust - 2.0 * 101f64.sqrt()).abs() < 1e-12);
    assert_eq!(command.reference, flat(&trajectory));
}

#[test]
fn what_cannot_be_followed_is_refused_and_changes_nothing() {
    let mut follower = FlatnessFollower::new(FlatnessSettings::default()).unwrap();
    let trajectory = Trajectory { position: [1.0, 2.0, -3.0], ..waving(0.5) };
    let motion = Motion { time: 1.0, position: [0.5, 1.5, -2.5], velocity: [0.1, 0.2, 0.3], ..Motion::ORIGIN };
    for _ in 0..10 {
        follower.step(&motion, &trajectory, DT).unwrap();
    }
    let before = follower.clone();
    let falling = Trajectory { acceleration: [0.0, 0.0, 9.81], jerk: [0.0; 3], snap: [0.0; 3], ..trajectory };
    for (motion, trajectory) in [
        (Motion { velocity: [f64::NAN, 0.0, 0.0], ..motion }, trajectory),
        (Motion { attitude: [0.0; 4], ..motion }, trajectory),
        (Motion { time: f64::INFINITY, ..motion }, trajectory),
        (motion, Trajectory { position: [f64::NAN, 0.0, 0.0], ..trajectory }),
        (motion, Trajectory { yaw_rate: f64::NAN, ..trajectory }),
        (motion, falling),
    ] {
        assert!(follower.step(&motion, &trajectory, DT).is_err(), "{motion:?} {trajectory:?}");
        assert_eq!(follower, before);
    }
    for dt in [0.0, -DT, f64::NAN] {
        assert!(follower.step(&motion, &trajectory, dt).is_err());
        assert_eq!(follower, before);
    }
    assert_eq!(follower.step(&motion, &trajectory, DT), before.clone().step(&motion, &trajectory, DT));
}

#[test]
fn a_reset_follower_steps_as_a_new_one_does() {
    let mut follower = FlatnessFollower::new(FlatnessSettings::default()).unwrap();
    let trajectory = Trajectory { position: [1.0, 2.0, -3.0], ..waving(0.5) };
    let motion = Motion { velocity: [0.5, 0.0, 0.0], ..Motion::ORIGIN };
    for _ in 0..50 {
        follower.step(&motion, &trajectory, DT).unwrap();
    }
    follower.reset();
    let fresh = FlatnessFollower::new(FlatnessSettings::default()).unwrap().step(&motion, &trajectory, DT);
    assert_eq!(follower.step(&motion, &trajectory, DT), fresh);
}

#[test]
fn the_defaults_are_the_trajectory_followers_for_the_reference_vehicle() {
    let defaults = FlatnessSettings::default();
    let follower = triq_algorithm_controllers::FollowerSettings::default();
    assert_eq!(
        (defaults.mass, defaults.gravity, defaults.position),
        (follower.mass, follower.gravity, follower.position)
    );
    assert_eq!((defaults.descent_window, defaults.timeout), (follower.descent_window, follower.timeout));
    assert_eq!(defaults.check(), Ok(()));
}

#[test]
fn settings_arrive_as_json_and_are_refused_by_name() {
    let settings: FlatnessSettings = serde_json::from_value(json!({ "mass": 2.0 })).unwrap();
    assert_eq!((settings.mass, settings.position), (2.0, FlatnessSettings::default().position));
    assert!(serde_json::from_value::<FlatnessSettings>(json!({ "yaw": 1.0 })).is_err());
    let fine = FlatnessSettings::default;
    let mut loops = fine();
    loops.position[0].tau = -1.0;
    for (settings, name) in [
        (FlatnessSettings { mass: -1.0, ..fine() }, "mass"),
        (FlatnessSettings { gravity: 0.0, ..fine() }, "gravity"),
        (FlatnessSettings { descent_window: f64::NAN, ..fine() }, "descent_window"),
        (FlatnessSettings { timeout: -0.5, ..fine() }, "timeout"),
        (loops, "position[0]"),
    ] {
        let reason = settings.check().expect_err(&format!("{settings:?} should be refused"));
        assert!(reason.contains(name), "{reason}");
        assert_eq!(FlatnessFollower::new(settings).err(), Some(reason));
    }
}
