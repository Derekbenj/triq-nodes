//! The flatness follower: the attitude, rates, angular acceleration and thrust a trajectory asks
//! for, built with no Euler angles, where that cannot be done, and what the follower sends.
//!
//! Most tests fly a vehicle whose numbers are easy: 2 kg under 10 m/s² of gravity, so 20 N of
//! weight, whose least lift is 0.4 g. With no tilt limit it is flown as told; `upright()` is the
//! same vehicle with one, kept upright.
use glam::{DMat3, DQuat, DVec3};
use serde_json::json;
use std::f64::consts::{FRAC_PI_2, PI};
use triq_algorithm_controllers::{FlatnessFollower, FlatnessSettings, PidGains, attitude_reference};
use triq_message_types::{AttitudeCommand, AttitudeReference, Motion, Trajectory};

const DT: f64 = 0.01;
const OFF: PidGains = PidGains { kp: 0.0, ki: 0.0, kd: 0.0, tau: 0.05, min: None, max: None };

fn settings() -> FlatnessSettings {
    FlatnessSettings {
        mass: 2.0,
        gravity: 10.0,
        position: [OFF; 3],
        descent_window: 3.0,
        min_lift: 0.4,
        max_tilt: None,
        induced_drag: 0.0,
        timeout: 0.5,
        grounded_lift: 0.9,
        settle_speed: 0.1,
        settle_seconds: 1.0,
    }
}

/// The same vehicle with a tilt limit of half a radian: kept upright.
fn upright() -> FlatnessSettings {
    FlatnessSettings { max_tilt: Some(0.5), ..settings() }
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
    // Within 10⁻⁶ g of free fall it is refused; at twice that it is not.
    let nearly = |off: f64| Trajectory { acceleration: [0.0, 0.0, 10.0 - off], ..Trajectory::default() };
    assert!(attitude_reference(&nearly(0.5e-5), 2.0, 10.0).is_err());
    assert!(attitude_reference(&nearly(2e-5), 2.0, 10.0).is_ok());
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
fn the_defaults_are_the_trajectory_followers_and_the_controllers_for_the_reference_vehicle() {
    // Its least lift is the controller's least thrust over the weight: 0.4 of the throttle, where
    // 0.65 hovers.
    let defaults = FlatnessSettings::default();
    let follower = triq_algorithm_controllers::FollowerSettings::default();
    assert_eq!(
        (defaults.mass, defaults.gravity, defaults.position),
        (follower.mass, follower.gravity, follower.position)
    );
    assert_eq!((defaults.descent_window, defaults.timeout), (follower.descent_window, 0.5));
    assert_eq!(
        (defaults.grounded_lift, defaults.settle_speed, defaults.settle_seconds),
        (follower.grounded_lift, follower.settle_speed, follower.settle_seconds)
    );
    let controller = triq_algorithm_controllers::QuaternionSettings::default();
    assert_eq!((defaults.max_tilt, defaults.min_lift), (controller.max_tilt, 0.4 / 0.65));
    assert!((defaults.min_lift * 3.5 * 9.81 - controller.min_thrust).abs() < 1e-12);
    assert_eq!(defaults.check(), Ok(()));
}

#[test]
fn settings_arrive_as_json_and_are_refused_by_name() {
    let settings: FlatnessSettings = serde_json::from_value(json!({ "mass": 2.0 })).unwrap();
    assert_eq!((settings.mass, settings.position), (2.0, FlatnessSettings::default().position));
    assert!(serde_json::from_value::<FlatnessSettings>(json!({ "yaw": 1.0 })).is_err());
    assert!(serde_json::from_value::<FlatnessSettings>(json!({ "min_thrust": 21.0 })).is_err());
    let fine = FlatnessSettings::default;
    let mut loops = fine();
    loops.position[0].tau = -1.0;
    for (settings, name) in [
        (FlatnessSettings { mass: -1.0, ..fine() }, "mass"),
        (FlatnessSettings { gravity: 0.0, ..fine() }, "gravity"),
        (FlatnessSettings { descent_window: f64::NAN, ..fine() }, "descent_window"),
        (FlatnessSettings { timeout: -0.5, ..fine() }, "timeout"),
        (FlatnessSettings { min_lift: 0.0, ..fine() }, "min_lift"),
        (FlatnessSettings { min_lift: 1.5, ..fine() }, "min_lift"),
        (FlatnessSettings { max_tilt: Some(FRAC_PI_2), ..fine() }, "max_tilt"),
        (FlatnessSettings { max_tilt: Some(-0.1), ..fine() }, "max_tilt"),
        // Less than its least lift, 0.615 g.
        (FlatnessSettings { grounded_lift: 0.6, ..fine() }, "grounded_lift"),
        (FlatnessSettings { settle_speed: -0.1, ..fine() }, "settle_speed"),
        (FlatnessSettings { settle_seconds: 0.05, ..fine() }, "settle_seconds"),
        (loops, "position[0]"),
    ] {
        let reason = settings.check().expect_err(&format!("{settings:?} should be refused"));
        assert!(reason.contains(name), "{reason}");
        assert_eq!(FlatnessFollower::new(settings).err(), Some(reason));
    }
}

/// A trajectory that holds still at the origin, facing `yaw`, asked to accelerate `acceleration`.
fn asking(acceleration: [f64; 3], yaw: f64) -> Trajectory {
    Trajectory { acceleration, yaw, ..Trajectory::default() }
}

#[test]
fn where_the_trajectorys_thrust_points_up_the_correction_keeps_the_least_lift_upward() {
    // Asked to sink at 5 m/s², while 5 m above where it should be, at 4 m/s² per m of the 3 m the
    // window allows and no limit: 17 m/s² down in all, which would point the thrust down by 7. The
    // correction keeps 0.4 g upward, 4 m/s²: level, and 8 N.
    let gains = FlatnessSettings { position: [OFF, OFF, PidGains { kp: 4.0, ..OFF }], ..settings() };
    let above = Motion { position: [0.0, 0.0, -5.0], ..Motion::ORIGIN };
    let command =
        FlatnessFollower::new(gains.clone()).unwrap().step(&above, &asking([0.0, 0.0, 5.0], 0.5), DT).unwrap();
    assert!(apart(command.attitude, DQuat::from_rotation_z(0.5)) < 1e-15, "{command:?}");
    assert!((command.thrust - 8.0).abs() < 1e-12, "{}", command.thrust);
    // With 3 m/s² north asked too, it leans for 3 against the 4 it keeps upward.
    let command = FlatnessFollower::new(gains).unwrap().step(&above, &asking([3.0, 0.0, 5.0], 0.0), DT).unwrap();
    assert!(apart(command.attitude, DQuat::from_rotation_y(-0.75f64.atan())) < 1e-15, "{command:?}");
    assert!((command.thrust - 10.0).abs() < 1e-12, "{}", command.thrust);
}

#[test]
fn a_trajectorys_own_thrust_pointing_down_turns_the_vehicle_over_where_no_tilt_limit_forbids_it() {
    // 2 g down: the trajectory's own thrust points down, and the correction, none here, is not
    // held upright: upside down, facing the heading.
    let flipping = FlatnessFollower::new(settings()).unwrap().step(&Motion::ORIGIN, &asking([0.0, 0.0, 20.0], 0.4), DT);
    let upside_down = DQuat::from_rotation_z(0.4) * DQuat::from_rotation_x(PI);
    assert!(apart(flipping.unwrap().attitude, upside_down) < 1e-15);
    // With a tilt limit, it is refused by name: it needs none.
    let limited = FlatnessSettings { max_tilt: Some(0.5), ..settings() };
    let refused = FlatnessFollower::new(limited).unwrap().step(&Motion::ORIGIN, &asking([0.0, 0.0, 20.0], 0.4), DT);
    assert!(refused.as_ref().is_err_and(|reason| reason.contains("max_tilt")), "{refused:?}");
}

#[test]
fn a_correction_past_the_tilt_limit_keeps_its_upward_part_and_its_heading() {
    // 1 m south and west of where it should be, at 10 m/s² per m: 10 north and 10 east, against
    // 10 upward, 54.7° from upright. Within 25° it keeps the 10 upward and is shortened across to
    // 10·tan 25° along the same way. Its attitude is the flatness frame of that force facing
    // 0.3 rad, built here another way, and its thrust 2 kg times its length.
    let gains = FlatnessSettings {
        position: [PidGains { kp: 10.0, ..OFF }, PidGains { kp: 10.0, ..OFF }, OFF],
        max_tilt: Some(25f64.to_radians()),
        ..settings()
    };
    let away = Motion { position: [-1.0, -1.0, 0.0], ..Motion::ORIGIN };
    let command = FlatnessFollower::new(gains).unwrap().step(&away, &asking([0.0; 3], 0.3), DT).unwrap();
    let across = 10.0 * 25f64.to_radians().tan() / 2f64.sqrt();
    let force = DVec3::new(-across, -across, 10.0);
    let (down, heading) = (force.normalize(), DVec3::new(0.3f64.cos(), 0.3f64.sin(), 0.0));
    let front = (heading - heading.dot(down) * down).normalize();
    let expected = DQuat::from_mat3(&DMat3::from_cols(front, down.cross(front), down));
    assert!(apart(command.attitude, expected) < 1e-14, "{command:?}");
    assert!((command.thrust - 2.0 * force.length()).abs() < 1e-12, "{}", command.thrust);
    // A correction within the limit is not changed: 1 m south at 1 m/s² per m leans 5.7°.
    let gentle =
        FlatnessSettings { position: [PidGains { kp: 1.0, ..OFF }, OFF, OFF], max_tilt: Some(0.5), ..settings() };
    let south = Motion { position: [-1.0, 0.0, 0.0], ..Motion::ORIGIN };
    let command = FlatnessFollower::new(gentle).unwrap().step(&south, &asking([0.0; 3], 0.0), DT).unwrap();
    assert!(apart(command.attitude, DQuat::from_rotation_y(-0.1f64.atan())) < 1e-15, "{command:?}");
}

#[test]
fn kept_upright_a_trajectory_asking_for_less_than_the_least_lift_is_flown_with_the_least() {
    // Sinking at 7 m/s², the trajectory's thrust would be 3 m/s² upward; the vehicle keeps 4.
    // Its force is floored at (0, 0, 4), and while the floor holds, its upward jerk and snap
    // change nothing: the force changes at (−2, 0, 0) and that at (−1, 0, 0). Level and facing
    // north, the down axis turns toward the front at ḋ·x = −2/4, and that changes at f̈·x/4 =
    // −1/4: a pitch rate of −0.5 rad/s, nose down, and an angular acceleration of −0.25 rad/s².
    // Had the upward jerk of 3 come through, the thrust's growth would turn it at −1 rad/s².
    let sinking = Trajectory { jerk: [2.0, 0.0, 3.0], snap: [1.0, 0.0, -4.0], ..asking([0.0, 0.0, 7.0], 0.0) };
    let command = FlatnessFollower::new(upright()).unwrap().step(&Motion::ORIGIN, &sinking, DT).unwrap();
    let reference = command.reference;
    assert!(apart(reference.attitude, DQuat::IDENTITY) < 1e-15, "{reference:?}");
    assert!((reference.thrust - 8.0).abs() < 1e-12, "{}", reference.thrust);
    let (rates, turning) = (DVec3::from_array(reference.rates), DVec3::from_array(reference.angular_acceleration));
    assert!((rates - DVec3::new(0.0, -0.5, 0.0)).length() < 1e-15, "{rates}");
    assert!((turning - DVec3::new(0.0, -0.25, 0.0)).length() < 1e-15, "{turning}");
    // What it aims at is held the same way: level, with 8 N.
    assert!(apart(command.attitude, DQuat::IDENTITY) < 1e-15 && (command.thrust - 8.0).abs() < 1e-12, "{command:?}");
    // Sinking at 3 m/s², above the floor, the reference is the trajectory's own.
    let gently = Trajectory { jerk: [2.0, 0.0, 3.0], snap: [1.0, 0.0, -4.0], ..asking([0.0, 0.0, 3.0], 0.0) };
    let command = FlatnessFollower::new(upright()).unwrap().step(&Motion::ORIGIN, &gently, DT).unwrap();
    assert_eq!(command.reference, flat(&gently));
    // Nearly falling freely, it is flown with the least lift too, never refused.
    let falling = Trajectory { jerk: [0.5, 0.0, 0.0], ..asking([0.0, 0.0, 9.999], 0.0) };
    assert!(FlatnessFollower::new(upright()).unwrap().step(&Motion::ORIGIN, &falling, DT).is_ok());
}

#[test]
fn flown_as_told_a_trajectory_asking_for_less_than_the_least_lift_is_refused_by_name() {
    // With no tilt limit the reference is the trajectory's own, which a vehicle meant to turn
    // over must be able to fly: 3 m/s² of thrust, less than its 4, is refused; 5 is not.
    let mut follower = FlatnessFollower::new(settings()).unwrap();
    let refused = follower.step(&Motion::ORIGIN, &asking([0.0, 0.0, 7.0], 0.0), DT);
    assert!(refused.as_ref().is_err_and(|reason| reason.contains("min_lift")), "{refused:?}");
    let command = follower.step(&Motion::ORIGIN, &asking([0.0, 0.0, 5.0], 0.0), DT).unwrap();
    assert_eq!(command.reference, flat(&asking([0.0, 0.0, 5.0], 0.0)));
}

/// A trajectory whose acceleration down rises above the floor, 10 − 4 = 6 m/s², from 0.81 s to
/// 2.68 s, where 2 + 6 sin 0.9t passes 6, while it leans and turns every way.
fn dipping(t: f64) -> Trajectory {
    let (a, b, c) = (1.1 * t, 0.8 * t, 0.9 * t);
    Trajectory {
        acceleration: [1.5 * a.sin(), -b.cos(), 2.0 + 6.0 * c.sin()],
        jerk: [1.65 * a.cos(), 0.8 * b.sin(), 5.4 * c.cos()],
        snap: [-1.815 * a.sin(), 0.64 * b.cos(), -4.86 * c.sin()],
        yaw: 0.5 * t + 0.2 * t.sin(),
        yaw_rate: 0.5 + 0.2 * t.cos(),
        yaw_acceleration: -0.2 * t.sin(),
        ..Trajectory::default()
    }
}

#[test]
fn kept_upright_the_rates_are_how_the_attitude_built_turns_through_the_floor_and_out() {
    // The reference the follower sends, along a trajectory that crosses into the floor and out.
    // Away from the crossings its rates and angular acceleration are, by central differences as
    // above, how the attitude it builds turns. At the crossings the upward jerk and snap come and
    // go at once, and the rates and the angular acceleration step there.
    let reference = |t: f64| {
        let command = FlatnessFollower::new(upright()).unwrap().step(&Motion::ORIGIN, &dipping(t), DT).unwrap();
        command.reference
    };
    let h = 1e-4;
    let turning = |t: f64| {
        let skew = matrix(&reference(t)).transpose() * (matrix(&reference(t + h)) - matrix(&reference(t - h)));
        DVec3::new(skew.y_axis.z, skew.z_axis.x, skew.x_axis.y) / (2.0 * h)
    };
    let rates = |t: f64| DVec3::from_array(reference(t).rates);
    for t in [0.3, 0.6, 1.2, 1.8, 2.3, 3.0, 3.5] {
        let (built, measured) = (rates(t), turning(t));
        assert!((built - measured).length() < 1e-7, "at {t} s: {built}, not {measured}");
        let changing = (rates(t + h) - rates(t - h)) / (2.0 * h);
        let built = DVec3::from_array(reference(t).angular_acceleration);
        assert!((built - changing).length() < 1e-6, "at {t} s: {built}, not {changing}");
    }
    // Floored, its thrust is 2 kg times the floor's 4 m/s² upward and what it leans across.
    let floored = reference(1.8);
    let across = DVec3::new(-1.5 * 1.98f64.sin(), 1.44f64.cos(), 0.0);
    assert!((floored.thrust - 2.0 * (across + 4.0 * DVec3::Z).length()).abs() < 1e-12, "{}", floored.thrust);
    // At the crossing into the floor, where sin 0.9t = 2/3, the rates step.
    let crossing = (2.0f64 / 3.0).asin() / 0.9;
    let step = (rates(crossing + 1e-7) - rates(crossing - 1e-7)).length();
    assert!(step > 1e-3, "the rates step by {step}");
}

/// The same vehicle, flown as told, whose rotors drag 0.05 s/m: c = 0.05·10 = 0.5 m/s² per m/s
/// near hover.
fn dragged() -> FlatnessSettings {
    FlatnessSettings { induced_drag: 0.05, ..settings() }
}

#[test]
fn at_a_steady_velocity_the_thrust_leans_into_the_wind_by_the_drag_over_the_mass() {
    // Going steadily at 2 m/s north, 1 west and 0.5 down, on its trajectory. The rotors drag
    // 20 N·0.05·(2, −1) = (2, −1) N across their discs, over 2 kg 1 and 0.5 m/s² back, and the
    // thrust makes as much forward: the force per unit of mass is (1, −0.5, −10) less nothing, its
    // down axis along (−1, 0.5, 10), and its thrust 2 kg times √101.25. Nothing changes, so
    // nothing turns. Going down drags nothing across the discs. Both the reference and what it
    // aims at lean so.
    let going = Trajectory { velocity: [2.0, -1.0, 0.5], yaw: 0.3, ..Trajectory::default() };
    let motion = Motion { velocity: going.velocity, ..Motion::ORIGIN };
    let command = FlatnessFollower::new(dragged()).unwrap().step(&motion, &going, DT).unwrap();
    let down = DVec3::new(-1.0, 0.5, 10.0).normalize();
    for (attitude, thrust) in
        [(command.reference.attitude, command.reference.thrust), (command.attitude, command.thrust)]
    {
        let built = DMat3::from_quat(DQuat::from_array(attitude));
        assert!((built.z_axis - down).length() < 1e-15, "{command:?}");
        assert!((thrust - 2.0 * 101.25f64.sqrt()).abs() < 1e-12, "{command:?}");
    }
    assert_still(&command.reference);
    // With none it is level, as before.
    let command = FlatnessFollower::new(settings()).unwrap().step(&motion, &going, DT).unwrap();
    assert!(apart(command.reference.attitude, DQuat::from_rotation_z(0.3)) < 1e-15, "{command:?}");
}

/// `waving`, with the velocity its acceleration is the derivative of.
fn waving_with_velocity(t: f64) -> Trajectory {
    let (a, b, c) = (1.1 * t, 0.8 * t, 1.3 * t);
    Trajectory { velocity: [-3.0 / 1.1 * a.cos(), -2.0 / 0.8 * b.sin(), -1.5 / 1.3 * c.cos() + 0.5 * t], ..waving(t) }
}

#[test]
fn with_drag_the_rates_and_angular_acceleration_are_still_how_the_attitude_built_turns() {
    // The drag fed forward, c times the level velocity, changes as c times the level acceleration
    // and that as c times the level jerk: fed forward into the jerk and the snap, the reference's
    // rates and angular acceleration are still, by central differences as above, how the attitude
    // it builds turns. Without c times the level acceleration in the jerk, the rates are off by
    // some 0.1 rad/s.
    let reference = |t: f64| {
        let command =
            FlatnessFollower::new(dragged()).unwrap().step(&Motion::ORIGIN, &waving_with_velocity(t), DT).unwrap();
        command.reference
    };
    let h = 1e-4;
    let turning = |t: f64| {
        let skew = matrix(&reference(t)).transpose() * (matrix(&reference(t + h)) - matrix(&reference(t - h)));
        DVec3::new(skew.y_axis.z, skew.z_axis.x, skew.x_axis.y) / (2.0 * h)
    };
    let rates = |t: f64| DVec3::from_array(reference(t).rates);
    for n in 0..40 {
        let t = 0.2 * f64::from(n);
        let (built, measured) = (rates(t), turning(t));
        assert!((built - measured).length() < 1e-7, "at {t} s: {built}, not {measured}");
        let changing = (rates(t + h) - rates(t - h)) / (2.0 * h);
        let built = DVec3::from_array(reference(t).angular_acceleration);
        assert!((built - changing).length() < 1e-6, "at {t} s: {built}, not {changing}");
    }
    // And the drag is in it: the reference is not the one of the trajectory alone.
    let alone = flat(&waving_with_velocity(1.3));
    assert!(apart(reference(1.3).attitude, DQuat::from_array(alone.attitude)) > 0.05, "{alone:?}");
}

#[test]
fn the_rotors_drag_is_a_setting_of_none_by_default_and_refused_if_less() {
    assert_eq!(FlatnessSettings::default().induced_drag, 0.0);
    let settings: FlatnessSettings = serde_json::from_value(json!({ "induced_drag": 0.05 })).unwrap();
    assert_eq!(settings, FlatnessSettings { induced_drag: 0.05, ..FlatnessSettings::default() });
    for drag in [-0.01, f64::NAN, f64::INFINITY] {
        let settings = FlatnessSettings { induced_drag: drag, ..FlatnessSettings::default() };
        let reason = settings.check().expect_err(&format!("{drag} should be refused"));
        assert!(reason.contains("induced_drag"), "{reason}");
    }
}

#[test]
fn with_no_drag_the_reference_is_the_trajectorys_own_to_the_last_bit() {
    // Flown as told, a follower with no drag sends as its reference the trajectory's own,
    // attitude_reference's, to the last bit: a sign of nothing as well. Trajectories of
    // nothing of either sign and of numbers either way, on every derivative, 4,000 of them.
    let numbers = [0.0, -0.0, 1.3, -0.7, 2.5];
    let pick = |n: usize, k: usize| numbers[(n / 5usize.pow(k as u32 % 6) + k * 7) % 5];
    let bits = |reference: &AttitudeReference| {
        let AttitudeReference { attitude, rates, angular_acceleration, thrust } = *reference;
        attitude
            .into_iter()
            .chain(rates)
            .chain(angular_acceleration)
            .chain([thrust])
            .map(f64::to_bits)
            .collect::<Vec<_>>()
    };
    let mut compared = 0;
    for n in 0..4000 {
        let three = |first: usize| [pick(n, first), pick(n, first + 1), pick(n, first + 2)];
        let trajectory = Trajectory {
            velocity: three(0),
            acceleration: [pick(n, 3), pick(n, 4), pick(n, 5) - 1.0],
            jerk: three(6),
            snap: three(9),
            yaw: pick(n, 12),
            yaw_rate: pick(n, 13),
            yaw_acceleration: pick(n, 14),
            ..Trajectory::default()
        };
        let Ok(alone) = attitude_reference(&trajectory, 2.0, 10.0) else { continue };
        let command = FlatnessFollower::new(settings()).unwrap().step(&Motion::ORIGIN, &trajectory, DT).unwrap();
        assert_eq!(bits(&command.reference), bits(&alone), "{trajectory:?}");
        compared += 1;
    }
    assert!(compared > 3000, "only {compared} compared");
}
