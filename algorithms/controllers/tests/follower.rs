//! The trajectory follower a step at a time: what it asks of the cascade for where the trajectory
//! is, how it turns, its window and its floor, its limits, and what it refuses.
//!
//! Most tests fly a vehicle whose numbers are easy: 2 kg under 10 m/s² of gravity, so 20 N of
//! weight. Every loop is inert until a test gives it a gain, and the first step of a loop is not
//! integrated, so most numbers are a gain times an error.
use glam::{DMat3, DQuat, DVec3};
use serde_json::json;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use triq_algorithm_controllers::{Cascade, CascadeSettings, Follower, FollowerSettings, PidGains};
use triq_message_types::{ControlCommand, Motion, Trajectory, modes};

const DT: f64 = 0.01;
const OFF: PidGains = PidGains { kp: 0.0, ki: 0.0, kd: 0.0, tau: 0.05, min: None, max: None };

fn settings() -> FollowerSettings {
    FollowerSettings {
        mass: 2.0,
        gravity: 10.0,
        position: [OFF; 3],
        yaw: OFF,
        descent_window: 3.0,
        min_lift: 0.4,
        induced_drag: 0.0,
        timeout: 0.5,
        grounded_lift: 0.9,
        settle_speed: 0.1,
        settle_seconds: 1.0,
    }
}

/// Facing `yaw`, then pitched by `pitch`, then rolled by `roll`: the order the modes say.
fn attitude(roll: f64, pitch: f64, yaw: f64) -> DQuat {
    DQuat::from_rotation_z(yaw) * DQuat::from_rotation_y(pitch) * DQuat::from_rotation_x(roll)
}

/// Still, level and facing `yaw`, at `position`.
fn hovering(position: [f64; 3], yaw: f64) -> Motion {
    Motion { position, attitude: DQuat::from_rotation_z(yaw).to_array(), ..Motion::ORIGIN }
}

/// To be still at `position`, facing `yaw`.
fn hold(position: [f64; 3], yaw: f64) -> Trajectory {
    Trajectory { position, yaw, ..Trajectory::default() }
}

/// The first step of a new follower: roll, pitch, yaw rate and thrust.
fn step(settings: FollowerSettings, motion: &Motion, trajectory: &Trajectory) -> [f64; 4] {
    let command = Follower::new(settings).unwrap().step(motion, trajectory, DT).unwrap();
    assert_eq!((command.mode, command.valid), (modes::ATTITUDE_YAW_RATE_THRUST, true));
    command.values
}

fn assert_near(actual: [f64; 4], expected: [f64; 4], within: f64) {
    let off = actual.iter().zip(expected).map(|(a, e)| (a - e).abs()).fold(0.0, f64::max);
    assert!(off <= within, "{actual:?}, not {expected:?}");
}

#[test]
fn on_a_trajectory_that_holds_still_it_asks_for_the_weight_level_and_no_turn() {
    // The reference vehicle on its defaults: 3.5 kg under 9.81 m/s².
    for yaw in [0.0, 1.0, -3.0] {
        let values = step(FollowerSettings::default(), &hovering([1.0, 2.0, -3.0], yaw), &hold([1.0, 2.0, -3.0], yaw));
        assert_eq!(values, [0.0, 0.0, 0.0, 3.5 * 9.81], "facing {yaw}");
    }
}

#[test]
fn what_it_sends_is_a_command_for_the_cascade_with_the_time_of_the_motion() {
    let motion = Motion { time: 7.5, ..hovering([0.0; 3], 0.0) };
    let command = Follower::new(settings()).unwrap().step(&motion, &hold([0.0; 3], 0.0), DT).unwrap();
    assert_eq!(
        command,
        ControlCommand { time: 7.5, mode: modes::ATTITUDE_YAW_RATE_THRUST, values: [0.0, 0.0, 0.0, 20.0], valid: true }
    );
}

#[test]
fn the_damping_is_of_the_velocity_error_so_a_moving_trajectory_is_not_held_back() {
    // On a trajectory going north at 2 m/s, going with it: nothing to correct. Damping the
    // velocity itself, as ROScopter's C++ does, would brake at 1 m/s² per m/s, 2 m/s², pitched
    // back by atan(2/10).
    let gains = FollowerSettings { position: [PidGains { kp: 1.0, kd: 1.0, ..OFF }; 3], ..settings() };
    let moving = Trajectory { velocity: [2.0, 0.0, 0.0], ..hold([5.0, 0.0, -2.0], 0.0) };
    let motion = Motion { velocity: [2.0, 0.0, 0.0], ..hovering([5.0, 0.0, -2.0], 0.0) };
    assert_eq!(step(gains.clone(), &motion, &moving), [0.0, 0.0, 0.0, 20.0]);
    // Half a metre a second short of it: 0.5 m/s² north, nose down by atan(0.5/10).
    let slow = Motion { velocity: [1.5, 0.0, 0.0], ..motion };
    assert_near(step(gains, &slow, &moving), [0.0, -0.05f64.atan(), 0.0, 20.0], 1e-15);
}

#[test]
fn a_position_error_asks_for_an_acceleration_toward_the_trajectory() {
    // 1 m south, 2 m west and 0.5 m above where it should be, at 1, 0.5 and 2 m/s² per m: 1 m/s²
    // north, 1 east and 1 down. Facing north, that is a thrust tilted forward and to the right
    // with 9 m/s² of it upward.
    let gains = FollowerSettings {
        position: [PidGains { kp: 1.0, ..OFF }, PidGains { kp: 0.5, ..OFF }, PidGains { kp: 2.0, ..OFF }],
        ..settings()
    };
    let values = step(gains, &hovering([-1.0, -2.0, -2.5], 0.0), &hold([0.0, 0.0, -2.0], 0.0));
    let along = DVec3::new(-1.0, -1.0, 9.0);
    let (roll, pitch) = ((1.0 / along.length()).asin(), (-1.0f64 / 9.0).atan());
    assert_near(values, [roll, pitch, 0.0, 18.0], 1e-14);
}

#[test]
fn an_acceleration_becomes_a_roll_and_a_pitch_that_make_it_however_large_both_are() {
    // 12 m/s² north and 9 east and holding height, facing −0.5 rad: the thrust per unit mass must
    // be (12, 9, −10), 56° from upright, across the heading as much as along it. Yawed to the
    // heading, pitched and then rolled, the body's down axis is along −(12, 9, −10) exactly.
    let level = hovering([0.0; 3], -0.5);
    let trajectory = Trajectory { acceleration: [12.0, 9.0, 0.0], ..hold([0.0; 3], -0.5) };
    let [roll, pitch, _, thrust] = step(settings(), &level, &trajectory);
    let down = attitude(roll, pitch, -0.5) * DVec3::Z;
    let asked = -DVec3::new(12.0, 9.0, -10.0).normalize();
    assert!((down - asked).length() < 1e-15, "{down}, not {asked}");
    assert!(roll.abs() > 0.4 && pitch.abs() > 0.4, "roll {roll}, pitch {pitch}");
    // Level, the thrust that holds height is the weight. Once tilted as asked, it is the whole
    // of 2 kg times |(12, 9, −10)|.
    assert!((thrust - 20.0).abs() < 1e-12, "{thrust}");
    let tilted = Motion { attitude: attitude(roll, pitch, -0.5).to_array(), ..level };
    let [.., thrust] = step(settings(), &tilted, &trajectory);
    assert!((thrust - 2.0 * DVec3::new(12.0, 9.0, -10.0).length()).abs() < 1e-12, "{thrust}");
}

#[test]
fn its_roll_and_pitch_are_those_the_cascade_makes_of_the_same_acceleration() {
    // The cascade's ACCELERATION_YAW_RATE takes an acceleration in g along the level front and
    // right and down. With 1 N m per rad of roll and pitch error, its torque from a level body is
    // the roll and the pitch it turns the acceleration into.
    let heading = 2.0f64;
    let asked = DVec3::new(-4.0, 7.0, -3.0);
    let trajectory = Trajectory { acceleration: asked.to_array(), ..hold([0.0; 3], heading) };
    let [roll, pitch, ..] = step(settings(), &hovering([0.0; 3], heading), &trajectory);
    let one = PidGains { kp: 1.0, ..OFF };
    let cascade = CascadeSettings {
        mass: 2.0,
        gravity: 10.0,
        position: [OFF; 3],
        velocity: [OFF; 3],
        attitude: [one, one, OFF],
        rates: [OFF; 3],
        yaw: OFF,
        max_angle: [1.5; 2],
        max_rate: [5.0; 3],
        max_torque: [100.0; 3],
        min_throttle: 0.0,
        max_throttle: 1.0,
        equilibrium_throttle: 0.5,
        timeout: 0.5,
    };
    let level = DQuat::from_rotation_z(-heading) * asked / 10.0;
    let command = ControlCommand {
        time: 0.0,
        mode: modes::ACCELERATION_YAW_RATE,
        values: [level.x, level.y, level.z, 0.0],
        valid: true,
    };
    let wrench = Cascade::new(cascade).unwrap().step(&hovering([0.0; 3], heading), &command, DT).unwrap();
    assert!((wrench.torque[0] - roll).abs() < 1e-15 && (wrench.torque[1] - pitch).abs() < 1e-15, "{wrench:?}");
}

#[test]
fn the_heading_is_held_the_short_way_from_a_trajectory_yaw_that_is_not_wrapped() {
    // Facing −3 rad, and asked for 3 rad two turns on: the short way is 2π − 6 = 0.28 rad to the
    // left, through π. Level, the yaw rate asked of the body is the heading's.
    let gains = FollowerSettings { yaw: PidGains { kp: 1.0, ..OFF }, ..settings() };
    let values = step(gains, &hovering([0.0; 3], -3.0), &hold([0.0; 3], 3.0 + 2.0 * TAU));
    assert_near(values, [0.0, 0.0, -(TAU - 6.0), 20.0], 1e-12);
}

#[test]
fn turning_through_a_half_turn_does_not_kick() {
    // Turning right at 1 rad/s through π, a tenth of a radian behind a trajectory whose yaw goes
    // on past π at the same rate. The yaw loop asks for 1 rad/s per rad of the tenth, damped by
    // the difference of the rates, which is none, and the trajectory's rate is added: 1.1 rad/s,
    // at every step, though the body's heading jumps from π to −π.
    let gains = FollowerSettings { yaw: PidGains { kp: 1.0, kd: 1.0, ..OFF }, ..settings() };
    let mut follower = Follower::new(gains).unwrap();
    for n in 0..20 {
        let heading = PI - 0.1 + 0.01 * f64::from(n);
        let motion = Motion { rates: [0.0, 0.0, 1.0], ..hovering([0.0; 3], heading) };
        let trajectory = Trajectory { yaw_rate: 1.0, ..hold([0.0; 3], heading + 0.1) };
        let [.., turn, _] = follower.step(&motion, &trajectory, 0.01).unwrap().values;
        assert!((turn - 1.1).abs() < 1e-9, "at {heading}: {turn}");
    }
}

#[test]
fn the_yaw_rate_asked_is_how_fast_the_attitude_it_asks_for_turns_about_its_own_down() {
    // On a trajectory whose heading turns right at 0.8 rad/s, and which accelerates to the right
    // of it, forward and up in waves, flying it exactly. Along the heading the acceleration is b;
    // turned to the world's axes, its jerk is the turned ḃ + 0.8·(−b_y, b_x, 0). The attitude
    // asked for is yaw, then pitch, then roll; its turn about its own down is found here by
    // central differences of those attitudes either side, h = 1e-5 s: good to about 1e-9.
    let heading = |t: f64| 0.3 + 0.8 * t;
    let along = |t: f64| DVec3::new(2.0 * (1.3 * t).sin(), 6.0 + (0.9 * t).cos(), -2.0 * (1.1 * t).sin());
    let along_rate = |t: f64| DVec3::new(2.6 * (1.3 * t).cos(), -0.9 * (0.9 * t).sin(), -2.2 * (1.1 * t).cos());
    let trajectory = |t: f64| {
        let (b, turned) = (along(t), DQuat::from_rotation_z(heading(t)));
        Trajectory {
            acceleration: (turned * b).to_array(),
            jerk: (turned * (along_rate(t) + 0.8 * DVec3::new(-b.y, b.x, 0.0))).to_array(),
            yaw: heading(t),
            yaw_rate: 0.8,
            ..Trajectory::default()
        }
    };
    let asked = |t: f64| {
        let motion = Motion { rates: [0.0, 0.0, 0.8], ..hovering([0.0; 3], heading(t)) };
        Follower::new(settings()).unwrap().step(&motion, &trajectory(t), DT).unwrap().values
    };
    let attitude_at = |t: f64| {
        let [roll, pitch, ..] = asked(t);
        DMat3::from_quat(attitude(roll, pitch, heading(t)))
    };
    for t in [0.0, 0.7, 1.9, 3.1] {
        let h = 1e-5;
        let turning = attitude_at(t).transpose() * ((attitude_at(t + h) - attitude_at(t - h)) * (0.5 / h));
        let [roll, _, yaw_rate, _] = asked(t);
        assert!(roll.abs() > 0.1, "at {t} s the roll is {roll}: the test needs one");
        assert!((yaw_rate - turning.x_axis.y).abs() < 1e-8, "at {t} s: {yaw_rate}, not {}", turning.x_axis.y);
    }
}

#[test]
fn a_trajectory_far_below_is_followed_no_more_than_the_window_below() {
    // 10 m below, at 1 m/s² per m: the 3 m of the window, so 3 m/s² down and 7 of 10 upward.
    let gains = FollowerSettings { position: [OFF, OFF, PidGains { kp: 1.0, ..OFF }], ..settings() };
    let values = step(gains.clone(), &hovering([0.0, 0.0, -20.0], 0.0), &hold([0.0, 0.0, -10.0], 0.0));
    assert_near(values, [0.0, 0.0, 0.0, 14.0], 1e-12);
    // 10 m above, all of it: 10 m/s² up, so 20 of it upward.
    let values = step(gains, &hovering([0.0, 0.0, -20.0], 0.0), &hold([0.0, 0.0, -30.0], 0.0));
    assert_near(values, [0.0, 0.0, 0.0, 40.0], 1e-12);
}

#[test]
fn it_asks_for_at_least_the_least_lift() {
    // Asked to sink at 9 m/s², the thrust would be a tenth of the weight; it is 0.4 of it.
    let sink = Trajectory { acceleration: [0.0, 0.0, 9.0], ..hold([0.0; 3], 0.0) };
    assert_near(step(settings(), &hovering([0.0; 3], 0.0), &sink), [0.0, 0.0, 0.0, 8.0], 1e-12);
    // And with 3 m/s² north as well, it tilts for 3 against the 4 upward it keeps.
    let sink = Trajectory { acceleration: [3.0, 0.0, 9.0], ..sink };
    assert_near(step(settings(), &hovering([0.0; 3], 0.0), &sink), [0.0, -0.75f64.atan(), 0.0, 8.0], 1e-12);
    // Asked to fall faster than gravity, it does not turn over: upright, with the least lift.
    let fall = Trajectory { acceleration: [0.0, 0.0, 15.0], ..hold([0.0; 3], 0.0) };
    assert_near(step(settings(), &hovering([0.0; 3], 0.0), &fall), [0.0, 0.0, 0.0, 8.0], 1e-12);
}

#[test]
fn the_default_loops_are_held_to_what_the_cascades_default_limits_make_level() {
    // The cascade tilts at most 25° and makes from 0.4 to 0.85 of the throttle, 0.65 of which
    // hovers. Level under 9.81 m/s², that is 9.81·tan 25° = 4.57 m/s² either way across, and from
    // 9.81·(1 − 0.85/0.65) = −3.02 to 9.81·(1 − 0.4/0.65) = 3.77 m/s² down. They are plain numbers:
    // a follower told another gravity keeps them, and a vehicle with other limits gives its loops
    // its own.
    let defaults = FollowerSettings::default();
    for axis in [0, 1] {
        assert_eq!((defaults.position[axis].min, defaults.position[axis].max), (Some(-4.57), Some(4.57)));
    }
    assert_eq!((defaults.position[2].min, defaults.position[2].max), (Some(-3.02), Some(3.77)));
    let g = 9.81;
    assert!((g * 25f64.to_radians().tan() - 4.57).abs() < 0.005);
    assert!((g * (1.0 - 0.85 / 0.65) + 3.02).abs() < 0.005 && (g * (1.0 - 0.4 / 0.65) - 3.77).abs() < 0.005);
    let elsewhere: FollowerSettings = serde_json::from_value(json!({ "gravity": 3.71 })).unwrap();
    assert_eq!(elsewhere.position, defaults.position);
    // The yaw loop asks for no more than the cascade's 60°/s.
    assert_eq!((defaults.yaw.min, defaults.yaw.max), (Some(-60f64.to_radians()), Some(60f64.to_radians())));
}

#[test]
fn a_position_loop_does_not_learn_past_what_the_vehicle_can_make() {
    // Held 50 m south of the trajectory for twenty seconds, the north loop asks for all it may,
    // 4.57 m/s², the whole time. Back on the trajectory, what its integral, 0.01 per m s,
    // learned is the half trapezoid down from the last 50 m, 0.01 · 0.005 · 50. Had it learned
    // all along, it would ask for 10 m/s².
    let mut follower = Follower::new(FollowerSettings::default()).unwrap();
    let trajectory = hold([0.0, 0.0, -5.0], 0.0);
    let away = hovering([-50.0, 0.0, -5.0], 0.0);
    let most = -(4.57f64 / 9.81).atan();
    for _ in 0..2000 {
        let [_, pitch, ..] = follower.step(&away, &trajectory, DT).unwrap().values;
        assert!((pitch - most).abs() < 1e-12, "{pitch}");
    }
    let [_, pitch, ..] = follower.step(&hovering([0.0, 0.0, -5.0], 0.0), &trajectory, DT).unwrap().values;
    assert!((pitch + (0.01f64 * 0.005 * 50.0 / 9.81).atan()).abs() < 1e-12, "{pitch}");
}

#[test]
fn a_body_with_no_heading_or_on_its_side_is_refused() {
    let mut follower = Follower::new(FollowerSettings::default()).unwrap();
    let before = follower.clone();
    // Pitched straight up or down, its front has no heading.
    for pitch in [FRAC_PI_2, -FRAC_PI_2] {
        let motion = Motion { attitude: attitude(0.0, pitch, 0.0).to_array(), ..Motion::ORIGIN };
        assert!(follower.step(&motion, &hold([0.0; 3], 0.0), DT).is_err());
        assert_eq!(follower, before);
    }
    // On its side, no thrust lifts it.
    let motion = Motion { attitude: attitude(FRAC_PI_2, 0.0, 0.0).to_array(), ..Motion::ORIGIN };
    assert!(follower.step(&motion, &hold([0.0; 3], 0.0), DT).is_err());
    assert_eq!(follower, before);
    // Upside down it is asked for no thrust, as the cascade then gives it the least.
    let motion = Motion { attitude: attitude(PI, 0.0, 0.0).to_array(), ..Motion::ORIGIN };
    let [.., thrust] = follower.step(&motion, &hold([0.0; 3], 0.0), DT).unwrap().values;
    assert_eq!(thrust, 0.0);
}

#[test]
fn what_is_not_a_number_is_refused_and_changes_nothing() {
    let mut follower = Follower::new(FollowerSettings::default()).unwrap();
    let trajectory = Trajectory { velocity: [0.5, 0.0, 0.0], jerk: [0.1, 0.0, 0.0], ..hold([1.0, 2.0, -3.0], 0.5) };
    let motion = Motion {
        time: 1.0,
        position: [0.5, 1.5, -2.5],
        velocity: [0.1, 0.2, 0.3],
        rates: [0.01, 0.02, 0.03],
        attitude: attitude(0.1, 0.05, 0.2).to_array(),
        ..Motion::ORIGIN
    };
    for _ in 0..10 {
        follower.step(&motion, &trajectory, DT).unwrap();
    }
    let before = follower.clone();
    let mut motions = vec![Motion { time: f64::NAN, ..motion }, Motion { attitude: [0.0; 4], ..motion }];
    for axis in 0..3 {
        let mut each = [motion; 4];
        each[0].position[axis] = f64::NAN;
        each[1].velocity[axis] = f64::INFINITY;
        each[2].rates[axis] = f64::NAN;
        each[3].attitude[axis] = f64::NAN;
        motions.extend(each);
    }
    for motion in motions {
        assert!(follower.step(&motion, &trajectory, DT).is_err(), "{motion:?}");
        assert_eq!(follower, before);
    }
    let mut trajectories = vec![
        Trajectory { yaw: f64::NAN, ..trajectory },
        Trajectory { yaw_rate: f64::INFINITY, ..trajectory },
        Trajectory { yaw_acceleration: f64::NAN, ..trajectory },
    ];
    for axis in 0..3 {
        let mut each = [trajectory; 5];
        each[0].position[axis] = f64::NAN;
        each[1].velocity[axis] = f64::NAN;
        each[2].acceleration[axis] = f64::INFINITY;
        each[3].jerk[axis] = f64::NAN;
        each[4].snap[axis] = f64::NAN;
        trajectories.extend(each);
    }
    for trajectory in trajectories {
        assert!(follower.step(&motion, &trajectory, DT).is_err(), "{trajectory:?}");
        assert_eq!(follower, before);
    }
    for dt in [0.0, -DT, f64::NAN, f64::INFINITY] {
        assert!(follower.step(&motion, &trajectory, dt).is_err(), "{dt}");
        assert_eq!(follower, before);
    }
    assert_eq!(follower.step(&motion, &trajectory, DT), before.clone().step(&motion, &trajectory, DT));
}

#[test]
fn a_reset_follower_steps_as_a_new_one_does() {
    let mut follower = Follower::new(FollowerSettings::default()).unwrap();
    let trajectory = hold([1.0, 2.0, -3.0], 0.5);
    let motion = Motion { velocity: [0.5, 0.0, 0.0], ..hovering([0.0; 3], 0.1) };
    for _ in 0..50 {
        follower.step(&motion, &trajectory, DT).unwrap();
    }
    follower.reset();
    let fresh = Follower::new(FollowerSettings::default()).unwrap().step(&motion, &trajectory, DT);
    assert_eq!(follower.step(&motion, &trajectory, DT), fresh);
}

#[test]
fn the_defaults_are_flightstacks_for_the_reference_vehicle() {
    let defaults = FollowerSettings::default();
    assert_eq!((defaults.mass, defaults.gravity), (3.5, 9.81));
    let gains = |gains: PidGains| (gains.kp, gains.ki, gains.kd, gains.tau);
    assert_eq!(defaults.position.map(gains), [(1.5, 0.01, 1.0, 0.05), (1.5, 0.01, 1.0, 0.05), (4.0, 0.05, 3.5, 0.05)]);
    assert_eq!(gains(defaults.yaw), (2.0, 0.0, 1.0, 0.05));
    // A target far below is come down to no faster than kp·0.5/kd = 0.57 m/s more than it moves:
    // the ground may be anywhere under a vehicle whose trajectory has run on without it.
    assert_eq!((defaults.descent_window, defaults.min_lift, defaults.timeout), (0.5, 0.4, 0.5));
    // It sees the ground carry the vehicle as a path manager does by default, slower than 0.1 m/s
    // for a second, and asking no more than 0.95 g.
    assert_eq!((defaults.grounded_lift, defaults.settle_speed, defaults.settle_seconds), (0.95, 0.1, 1.0));
    assert_eq!(defaults.check(), Ok(()));
}

#[test]
fn settings_arrive_as_json_and_what_is_left_out_keeps_its_default() {
    let defaults = FollowerSettings::default();
    let settings: FollowerSettings = serde_json::from_value(json!({ "mass": 2.0, "descent_window": 5.0 })).unwrap();
    assert_eq!((settings.mass, settings.descent_window), (2.0, 5.0));
    assert_eq!((settings.position, settings.yaw), (defaults.position, defaults.yaw));
    assert!(serde_json::from_value::<FollowerSettings>(json!({ "descent_widow": 5.0 })).is_err());
}

#[test]
fn settings_that_make_no_follower_are_refused_by_name() {
    let fine = FollowerSettings::default;
    let mut bad = vec![
        (FollowerSettings { mass: 0.0, ..fine() }, "mass"),
        (FollowerSettings { gravity: f64::NAN, ..fine() }, "gravity"),
        (FollowerSettings { descent_window: -1.0, ..fine() }, "descent_window"),
        (FollowerSettings { min_lift: 0.0, ..fine() }, "min_lift"),
        (FollowerSettings { min_lift: 1.5, ..fine() }, "min_lift"),
        (FollowerSettings { timeout: f64::INFINITY, ..fine() }, "timeout"),
        // Less than the least lift, which it never asks less than.
        (FollowerSettings { grounded_lift: 0.3, ..fine() }, "grounded_lift"),
        (FollowerSettings { settle_speed: 0.0, ..fine() }, "settle_speed"),
        (FollowerSettings { settle_seconds: f64::NAN, ..fine() }, "settle_seconds"),
        // In the air, 0.95 g for a second is a fall of 0.49 m/s, no faster than 0.5 m/s; and the
        // weight, or 0.95 g for no time, is no fall at all: each could be taken for the ground.
        (FollowerSettings { settle_speed: 0.5, ..fine() }, "settle_speed"),
        (FollowerSettings { grounded_lift: 1.0, ..fine() }, "grounded_lift"),
        (FollowerSettings { settle_seconds: 0.0, ..fine() }, "settle_seconds"),
    ];
    let mut loops = [fine(), fine()];
    loops[0].position[2].kp = -1.0;
    loops[1].yaw.min = Some(2.0);
    bad.extend([(loops[0].clone(), "position[2]"), (loops[1].clone(), "yaw")]);
    for (settings, name) in bad {
        let reason = settings.check().expect_err(&format!("{settings:?} should be refused"));
        assert!(reason.contains(name), "{reason}");
        assert_eq!(Follower::new(settings).err(), Some(reason));
    }
}

#[test]
fn the_heading_rate_damped_is_the_headings_own_on_a_tilted_body() {
    // Rolled 0.5 rad and pitched 0.3, facing 1 rad, turning at (0.2, 0.3, 0.4) rad/s about its
    // front, right and down. Its heading changes at (q sin φ + r cos φ)/cos θ, the Euler map's ψ̇,
    // not at r. Damping alone, 1 rad/s per rad/s, on a trajectory that holds still: the heading
    // rate asked is −ψ̇, and the attitude asked is level, so the body yaw rate is that too.
    let gains = FollowerSettings { yaw: PidGains { kd: 1.0, ..OFF }, ..settings() };
    let (roll, pitch) = (0.5f64, 0.3f64);
    let motion = Motion { rates: [0.2, 0.3, 0.4], attitude: attitude(roll, pitch, 1.0).to_array(), ..Motion::ORIGIN };
    let [.., yaw_rate, _] = step(gains, &motion, &hold([0.0; 3], 1.0));
    let heading_rate = (0.3 * roll.sin() + 0.4 * roll.cos()) / pitch.cos();
    assert!((yaw_rate + heading_rate).abs() < 1e-14, "{yaw_rate}, not {}", -heading_rate);
}

#[test]
fn while_the_least_lift_holds_the_force_does_not_change_upward() {
    // Asked to sink faster than the least lift allows, while the trajectory's acceleration grows
    // every way: the force upward is held at 0.4 g, so of the jerk only the level part changes
    // it. The yaw rate asked, −θ̇ sin φ with the heading still, is checked against the turn about
    // its own down of the attitudes asked either side, as above.
    let trajectory = |t: f64| Trajectory {
        acceleration: [3.0 + 0.5 * t, 2.0 - 0.3 * t, 9.0 + 0.4 * t],
        jerk: [0.5, -0.3, 0.4],
        yaw: 0.2,
        ..Trajectory::default()
    };
    let asked =
        |t: f64| Follower::new(settings()).unwrap().step(&hovering([0.0; 3], 0.2), &trajectory(t), DT).unwrap().values;
    let attitude_at = |t: f64| {
        let [roll, pitch, ..] = asked(t);
        DMat3::from_quat(attitude(roll, pitch, 0.2))
    };
    let (t, h) = (0.5, 1e-5);
    let turning = attitude_at(t).transpose() * ((attitude_at(t + h) - attitude_at(t - h)) * (0.5 / h));
    let [roll, _, yaw_rate, thrust] = asked(t);
    assert!(roll.abs() > 0.1 && (thrust - 8.0).abs() < 1e-12, "roll {roll}, thrust {thrust}");
    assert!((yaw_rate - turning.x_axis.y).abs() < 1e-8, "{yaw_rate}, not {}", turning.x_axis.y);
}

/// The same vehicle, whose rotors drag 0.05 s/m: c = 0.05·10 = 0.5 m/s² per m/s near hover.
fn dragged() -> FollowerSettings {
    FollowerSettings { induced_drag: 0.05, ..settings() }
}

#[test]
fn at_a_steady_velocity_the_acceleration_to_make_leans_into_the_wind_by_the_drag_over_the_mass() {
    // On a trajectory going steadily at 2 m/s north, 1 west and 0.5 down, on it and level. The
    // rotors' drag across their discs is the thrust, about the weight, times 0.05 s/m times the
    // level speed: 20 N·0.05·(2, −1) = (2, −1) N, over 2 kg 1 and 0.5 m/s² back. To hold the
    // speed the thrust makes as much forward: the force per unit of mass is (1, −0.5, −10), so it
    // pitches forward by atan(1/10) and rolls left by the atan of 0.5 over the rest, √101. Going
    // down drags nothing across the discs, and asks nothing; the thrust holds the weight up.
    let going = Trajectory { velocity: [2.0, -1.0, 0.5], ..hold([1.0, 2.0, -3.0], 0.0) };
    let motion = Motion { velocity: going.velocity, ..hovering(going.position, 0.0) };
    let values = step(dragged(), &motion, &going);
    assert_near(values, [(-0.5f64).atan2(101f64.sqrt()), (-1.0f64).atan2(10.0), 0.0, 20.0], 1e-12);
    // With none, it asks for nothing, as before.
    assert_eq!(step(settings(), &motion, &going), [0.0, 0.0, 0.0, 20.0]);
    // Facing east, north is to its left and west behind it: for the same force it rolls left by
    // the atan of 1 over √100.25 and pitches back by atan(0.5/10).
    let east = Motion { attitude: DQuat::from_rotation_z(FRAC_PI_2).to_array(), ..motion };
    let values = step(dragged(), &east, &Trajectory { yaw: FRAC_PI_2, ..going });
    assert_near(values, [(-1f64).atan2(0.5f64.hypot(10.0)), 0.5f64.atan2(10.0), 0.0, 20.0], 1e-12);
}

#[test]
fn with_drag_the_yaw_rate_asked_is_still_how_fast_the_attitude_asked_turns() {
    // The drag fed forward changes as the velocity does, by c times the acceleration, and that is
    // fed forward too: so the pitch asked turns as the trajectory's jerk and c times its level
    // acceleration say. Along a trajectory whose velocity, acceleration and jerk are each the
    // derivative of the one before, rolling, with its heading turning right at 0.8 rad/s, the
    // yaw rate asked is checked against the turn about its own down of the attitudes asked either
    // side, as above. Without c times the acceleration, it is off by some 0.03 rad/s.
    let heading = |t: f64| 0.3 + 0.8 * t;
    let trajectory = |t: f64| Trajectory {
        velocity: [-3.0 * (0.7 * t).cos() / 0.7, 4.0 * (0.5 * t).sin() / 0.5, t],
        acceleration: [3.0 * (0.7 * t).sin(), 4.0 * (0.5 * t).cos(), 1.0],
        jerk: [2.1 * (0.7 * t).cos(), -2.0 * (0.5 * t).sin(), 0.0],
        yaw: heading(t),
        yaw_rate: 0.8,
        ..Trajectory::default()
    };
    let asked = |t: f64| {
        let motion = Motion { rates: [0.0, 0.0, 0.8], ..hovering([0.0; 3], heading(t)) };
        Follower::new(dragged()).unwrap().step(&motion, &trajectory(t), DT).unwrap().values
    };
    let attitude_at = |t: f64| {
        let [roll, pitch, ..] = asked(t);
        DMat3::from_quat(attitude(roll, pitch, heading(t)))
    };
    for t in [0.0, 0.7, 1.9, 3.1] {
        let h = 1e-5;
        let turning = attitude_at(t).transpose() * ((attitude_at(t + h) - attitude_at(t - h)) * (0.5 / h));
        let [roll, _, yaw_rate, _] = asked(t);
        assert!(roll.abs() > 0.1, "at {t} s the roll is {roll}: the test needs one");
        assert!((yaw_rate - turning.x_axis.y).abs() < 1e-8, "at {t} s: {yaw_rate}, not {}", turning.x_axis.y);
    }
}

#[test]
fn the_rotors_drag_is_a_setting_of_none_by_default_and_refused_if_less() {
    assert_eq!(FollowerSettings::default().induced_drag, 0.0);
    let settings: FollowerSettings = serde_json::from_value(json!({ "induced_drag": 0.05 })).unwrap();
    assert_eq!(settings, FollowerSettings { induced_drag: 0.05, ..FollowerSettings::default() });
    for drag in [-0.01, f64::NAN, f64::INFINITY] {
        let settings = FollowerSettings { induced_drag: drag, ..FollowerSettings::default() };
        let reason = settings.check().expect_err(&format!("{drag} should be refused"));
        assert!(reason.contains("induced_drag"), "{reason}");
    }
}
