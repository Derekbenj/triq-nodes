//! The cascade a step at a time: what each mode asks of each loop, its limits, and what it refuses.
//!
//! Most tests fly a vehicle whose numbers are easy: 2 kg under 10 m/s² of gravity, so 20 N of
//! weight, which hovers at half throttle and has from no throttle to all of it, so from 0 to
//! 40 N of thrust. Every loop is inert until a test gives it a gain, and the first step of a loop
//! is neither differentiated nor integrated, so most numbers are a gain times an error.
use glam::{DQuat, DVec3, EulerRot};
use serde_json::json;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, PI};
use triq_algorithm_controllers::{Cascade, CascadeSettings, PidGains};
use triq_message_types::{ControlCommand, Motion, Wrench, modes};

const DT: f64 = 0.01;
const OFF: PidGains = PidGains { kp: 0.0, ki: 0.0, kd: 0.0, tau: 0.05, min: None, max: None };
const DAMPING: PidGains = PidGains { kd: 1.0, ..OFF };

fn kp(kp: f64) -> PidGains {
    PidGains { kp, ..OFF }
}

fn settings() -> CascadeSettings {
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

/// Facing `yaw`, then pitched by `pitch`, then rolled by `roll`: the order the modes say.
fn attitude(roll: f64, pitch: f64, yaw: f64) -> DQuat {
    DQuat::from_rotation_z(yaw) * DQuat::from_rotation_y(pitch) * DQuat::from_rotation_x(roll)
}

/// Still, at the origin, at this attitude.
fn still(roll: f64, pitch: f64, yaw: f64) -> Motion {
    Motion { attitude: attitude(roll, pitch, yaw).to_array(), ..Motion::ORIGIN }
}

fn command(mode: u32, values: [f64; 4]) -> ControlCommand {
    ControlCommand { time: 0.0, mode, values, valid: true }
}

/// The first step of a new cascade.
fn step(settings: CascadeSettings, motion: &Motion, command: ControlCommand) -> Wrench {
    Cascade::new(settings).unwrap().step(motion, &command, DT).unwrap()
}

fn assert_near(actual: [f64; 3], expected: [f64; 3]) {
    let off = (DVec3::from_array(actual) - DVec3::from_array(expected)).abs().max_element();
    assert!(off < 1e-12, "{actual:?}, not {expected:?}");
}

#[test]
fn a_wrench_is_passed_through_with_the_time_of_the_motion_it_answers() {
    let motion = Motion { time: 7.5, ..Motion::ORIGIN };
    let wrench = step(settings(), &motion, command(modes::WRENCH, [1.0, -2.0, 3.0, 30.0]));
    assert_eq!(wrench, Wrench { time: 7.5, force: [0.0, 0.0, -30.0], torque: [1.0, -2.0, 3.0] });
}

#[test]
fn body_rates_are_held_by_the_rate_loops_with_a_thrust_or_a_throttle() {
    let settings = || CascadeSettings { rates: [kp(1.0), kp(2.0), kp(3.0)], ..settings() };
    let motion = Motion { rates: [0.25, 0.5, -0.25], ..Motion::ORIGIN };
    let wrench = step(settings(), &motion, command(modes::BODY_RATES_THRUST, [0.75, -0.5, 1.0, 25.0]));
    assert_eq!(wrench.torque, [0.5, -2.0, 3.75]);
    assert_eq!(wrench.force, [0.0, 0.0, -25.0]);
    // A throttle of 0.625 is 1.25 times the half that hovers, so 25 N.
    let throttled = step(settings(), &motion, command(modes::BODY_RATES_THROTTLE, [0.75, -0.5, 1.0, 0.625]));
    assert_eq!(throttled, wrench);
}

#[test]
fn roll_and_pitch_are_held_by_the_attitude_loops_and_a_yaw_rate_by_the_rate_loop() {
    // The yaw attitude loop and the roll and pitch rate loops have gains, and are not used.
    let settings =
        || CascadeSettings { attitude: [kp(1.0), kp(2.0), kp(7.0)], rates: [kp(5.0), kp(5.0), kp(3.0)], ..settings() };
    let motion = still(0.0, 0.0, 0.0);
    let wrench = step(settings(), &motion, command(modes::ATTITUDE_YAW_RATE_THRUST, [0.25, -0.125, 0.5, 20.0]));
    assert_eq!(wrench.torque, [0.25, -0.25, 1.5]);
    assert_eq!(wrench.force, [0.0, 0.0, -20.0]);
    let throttled = step(settings(), &motion, command(modes::ATTITUDE_YAW_RATE_THROTTLE, [0.25, -0.125, 0.5, 0.5]));
    assert_eq!(throttled, wrench);
}

#[test]
fn a_yaw_with_a_thrust_is_held_by_the_yaw_attitude_loop() {
    let settings = CascadeSettings { attitude: [kp(1.0), kp(2.0), kp(3.0)], yaw: kp(11.0), ..settings() };
    // Facing 0.5 rad and asked for 1: 3 N m per rad of the 0.5 between.
    let wrench = step(settings, &still(0.0, 0.0, 0.5), command(modes::ATTITUDE_YAW_THRUST, [0.25, -0.125, 1.0, 20.0]));
    assert_near(wrench.torque, [0.25, -0.25, 1.5]);
    assert_eq!(wrench.force, [0.0, 0.0, -20.0]);
}

#[test]
fn a_yaw_with_a_throttle_is_held_through_the_yaw_rate_it_asks_for() {
    let settings = CascadeSettings {
        attitude: [kp(1.0), kp(2.0), kp(7.0)],
        yaw: kp(2.0),
        rates: [kp(5.0), kp(5.0), kp(3.0)],
        ..settings()
    };
    // 0.5 rad short: 2 rad/s per rad makes 1 rad/s, and 3 N m per rad/s makes 3 N m. Three
    // quarters throttle is 1.5 times the half that hovers, so 30 N.
    let wrench =
        step(settings, &still(0.0, 0.0, 0.5), command(modes::ATTITUDE_YAW_THROTTLE, [0.25, -0.125, 1.0, 0.75]));
    assert_near(wrench.torque, [0.25, -0.25, 3.0]);
    assert_eq!(wrench.force, [0.0, 0.0, -30.0]);
}

#[test]
fn an_acceleration_becomes_the_tilt_and_the_thrust_that_make_it() {
    // Level and facing 1 rad, asked for 0.3 g to the front, 0.4 g to the right and 0.2 g up.
    // The thrust must make 0.3 forward, 0.4 right, and 1.2 up against gravity's 1 down: so many
    // weights along the body's up axis, √(0.3² + 0.4² + 1.2²) = 1.3 of them.
    let settings = CascadeSettings { attitude: [kp(1.0), kp(1.0), OFF], rates: [OFF, OFF, kp(1.0)], ..settings() };
    let wrench = step(settings, &still(0.0, 0.0, 1.0), command(modes::ACCELERATION_YAW_RATE, [0.3, 0.4, -0.2, 0.5]));
    let [roll, pitch, yaw_torque] = wrench.torque;
    // Pitched forward first, tan pitch = −0.3/1.2, and then rolled right, sin roll = 0.4/1.3.
    assert!((pitch - (-0.3f64 / 1.2).atan()).abs() < 1e-12, "{pitch}");
    assert!((roll - (0.4f64 / 1.3).asin()).abs() < 1e-12, "{roll}");
    // At that tilt, gravity less 1.3 weights along the body's down axis is what was asked for.
    let made = DVec3::Z - 1.3 * (attitude(roll, pitch, 0.0) * DVec3::Z);
    assert!((made - DVec3::new(0.3, 0.4, -0.2)).length() < 1e-12, "{made}");
    // The body is level now: the thrust that makes 0.2 g up now is 1.2 weights.
    assert!((wrench.force[2] + 24.0).abs() < 1e-12, "{:?}", wrench.force);
    assert!((yaw_torque - 0.5).abs() < 1e-12);
}

#[test]
fn the_thrust_for_an_acceleration_is_what_makes_it_upward_at_the_tilt_the_body_has_now() {
    // Rolled 0.5 rad and asked to hold height: cos 0.5 of the thrust is upward.
    let wrench = step(settings(), &still(0.5, 0.0, 0.0), command(modes::ACCELERATION_YAW_RATE, [0.0; 4]));
    assert!((wrench.force[2] + 20.0 / 0.5f64.cos()).abs() < 1e-12, "{:?}", wrench.force);
    // Rolled, pitched and facing elsewhere, and asked to sink at half a g: cos(roll)·cos(pitch).
    let wrench = step(settings(), &still(0.5, -0.4, 2.0), command(modes::ACCELERATION_YAW_RATE, [0.0, 0.0, 0.5, 0.0]));
    assert!((wrench.force[2] + 10.0 / (0.5f64.cos() * 0.4f64.cos())).abs() < 1e-12, "{:?}", wrench.force);
}

#[test]
fn a_velocity_becomes_an_acceleration_along_the_heading() {
    // Facing east, moving east at 0.2 m/s as asked, and asked to go north at 0.4 and up at 0.8:
    // with 0.5 g per m/s across and 0.25 g down, that is 0.2 g north, to the body's left, and
    // 0.2 g up. To the left is a roll to the left.
    let settings = CascadeSettings {
        velocity: [kp(0.5), kp(0.5), kp(0.25)],
        attitude: [kp(1.0), kp(1.0), OFF],
        rates: [OFF, OFF, kp(1.0)],
        ..settings()
    };
    let motion = Motion { velocity: [0.0, 0.2, 0.0], ..still(0.0, 0.0, FRAC_PI_2) };
    let wrench = step(settings, &motion, command(modes::VELOCITY_YAW_RATE, [0.4, 0.2, -0.8, 0.25]));
    let roll = (-0.2 / DVec3::new(0.0, -0.2, 1.2).length()).asin();
    assert_near(wrench.torque, [roll, 0.0, 0.25]);
    assert!((wrench.force[2] + 24.0).abs() < 1e-12, "{:?}", wrench.force);
}

#[test]
fn a_height_with_a_velocity_is_held_through_the_down_velocity_it_asks_for() {
    // 10 m up and asked for 12: 1 m/s per m makes 2 m/s up, 2.2 more than the body sinks at, and
    // 0.125 g per m/s makes 0.275 g up, a thrust of 1.275 weights. North and east are velocities,
    // 0.3 and 0.4 m/s from the body's, at 0.5 and 0.25 g per m/s: 0.15 g forward and 0.1 g left,
    // facing north. The body's place north and east is no business of this mode.
    let settings = CascadeSettings {
        position: [kp(3.0), kp(2.0), kp(1.0)],
        velocity: [kp(0.5), kp(0.25), kp(0.125)],
        attitude: [kp(1.0), kp(2.0), OFF],
        rates: [OFF, OFF, kp(3.0)],
        ..settings()
    };
    let motion = Motion { position: [5.0, 3.0, -10.0], velocity: [0.1, -0.2, 0.2], ..Motion::ORIGIN };
    let wrench = step(settings, &motion, command(modes::VELOCITY_ALTITUDE_YAW_RATE, [0.4, -0.6, -12.0, 0.25]));
    let along = DVec3::new(-0.15, 0.1, 1.275);
    let (roll, pitch) = ((-0.1 / along.length()).asin(), (-0.15f64 / 1.275).atan());
    assert_near(wrench.torque, [roll, 2.0 * pitch, 0.75]);
    assert!((wrench.force[2] + 20.0 * 1.275).abs() < 1e-12, "{:?}", wrench.force);
}

/// Gains for the two position modes: (0.5, 0.25, 1) m/s per m, 0.25 g per m/s, 1 N m per rad,
/// 2 rad/s per rad of yaw and 3 N m per rad/s of yaw rate.
fn position_settings() -> CascadeSettings {
    CascadeSettings {
        position: [kp(0.5), kp(0.25), kp(1.0)],
        velocity: [kp(0.25); 3],
        attitude: [kp(1.0), kp(1.0), OFF],
        yaw: kp(2.0),
        rates: [OFF, OFF, kp(3.0)],
        ..settings()
    }
}

/// What the position modes ask for, 2 m north, 4 m west and 1 m up of where the body is, and
/// half a radian to the right: velocities of 1 north, 1 west and 1 up, so accelerations of
/// 0.25 g each way. Facing north, that is a thrust of 1.25 weights tilted forward and left, and
/// a yaw rate of 1 rad/s.
fn asked_of_the_position_modes(wrench: &Wrench) {
    let along = DVec3::new(-0.25, 0.25, 1.25);
    let roll = (-0.25 / along.length()).asin();
    let pitch = (-0.25f64 / 1.25).atan();
    assert_near(wrench.torque, [roll, pitch, 3.0]);
    assert_eq!(wrench.force, [0.0, 0.0, -25.0]);
}

#[test]
fn a_position_and_a_yaw_are_held_through_the_velocity_and_the_yaw_rate_they_ask_for() {
    let wrench = step(position_settings(), &Motion::ORIGIN, command(modes::POSITION_YAW, [2.0, -4.0, -1.0, 0.5]));
    asked_of_the_position_modes(&wrench);
}

#[test]
fn a_position_with_a_down_velocity_asks_for_that_velocity_and_does_not_hold_height() {
    // 10 m up: had the height loop a say, it would ask to go down at 9 m/s.
    let motion = Motion { position: [0.0, 0.0, -10.0], ..Motion::ORIGIN };
    let asked = command(modes::POSITION_VERTICAL_VELOCITY_YAW, [2.0, -4.0, -1.0, 0.5]);
    let wrench = step(position_settings(), &motion, asked);
    asked_of_the_position_modes(&wrench);
}

#[test]
fn a_level_hover_asks_for_exactly_the_weight_and_no_torque_in_every_mode() {
    // The reference vehicle as the defaults have it, and one of 1.2 kg, for which 0.65 times
    // the weight over 0.65 is not the weight in floating point: still, level, asked to stay so.
    for mass in [3.5, 1.2] {
        let weight = mass * 9.81;
        let motion = Motion { position: [1.0, 2.0, -3.0], ..Motion::ORIGIN };
        let hover = [
            (modes::POSITION_YAW, [1.0, 2.0, -3.0, 0.0]),
            (modes::VELOCITY_ALTITUDE_YAW_RATE, [0.0, 0.0, -3.0, 0.0]),
            (modes::ACCELERATION_YAW_RATE, [0.0; 4]),
            (modes::VELOCITY_YAW_RATE, [0.0; 4]),
            (modes::POSITION_VERTICAL_VELOCITY_YAW, [1.0, 2.0, 0.0, 0.0]),
            (modes::ATTITUDE_YAW_THROTTLE, [0.0, 0.0, 0.0, 0.65]),
            (modes::ATTITUDE_YAW_RATE_THROTTLE, [0.0, 0.0, 0.0, 0.65]),
            (modes::BODY_RATES_THROTTLE, [0.0, 0.0, 0.0, 0.65]),
            (modes::WRENCH, [0.0, 0.0, 0.0, weight]),
            (modes::ATTITUDE_YAW_THRUST, [0.0, 0.0, 0.0, weight]),
            (modes::ATTITUDE_YAW_RATE_THRUST, [0.0, 0.0, 0.0, weight]),
            (modes::BODY_RATES_THRUST, [0.0, 0.0, 0.0, weight]),
        ];
        for (mode, values) in hover {
            let name = modes::name(mode).unwrap();
            let mut cascade = Cascade::new(CascadeSettings { mass, ..CascadeSettings::default() }).unwrap();
            for _ in 0..100 {
                let wrench = cascade.step(&motion, &command(mode, values), 0.0025).unwrap();
                assert_eq!(wrench.force, [0.0, 0.0, -weight], "{mass} kg, {name}");
                assert_eq!(wrench.torque, [0.0; 3], "{mass} kg, {name}");
            }
        }
    }
}

#[test]
fn near_free_fall_the_body_is_kept_level() {
    // Asked for 0.9999 g down and 0.0005 g forward, the thrust is a twentieth of a percent of
    // the weight, and points 79° forward of up. It is not worth turning to: the least thrust
    // there is would be pointed that way.
    let settings = || CascadeSettings { attitude: [kp(1.0), kp(1.0), OFF], ..settings() };
    let wrench = step(settings(), &Motion::ORIGIN, command(modes::ACCELERATION_YAW_RATE, [0.0005, 0.0, 0.9999, 0.0]));
    assert_eq!(wrench.torque, [0.0; 3]);
    // With 0.002 g forward, the thrust is two thousandths of the weight, 87° forward of up, and is
    // turned to as far as the 1.2 rad of pitch allows.
    let wrench = step(settings(), &Motion::ORIGIN, command(modes::ACCELERATION_YAW_RATE, [0.002, 0.0, 0.9999, 0.0]));
    assert_eq!(wrench.torque, [0.0, -1.2, 0.0]);
}

#[test]
fn asked_to_fall_faster_than_gravity_and_go_forward_it_stays_upright_and_noses_down() {
    // 1.5 g down and 0.2 g forward wants the thrust pointed down and back, which an upright body
    // cannot do. It gets the least thrust there is, pitched forward: tan pitch = −0.2/|1 − 1.5|.
    let settings = CascadeSettings { attitude: [kp(1.0), kp(1.0), OFF], ..settings() };
    let wrench = step(settings, &Motion::ORIGIN, command(modes::ACCELERATION_YAW_RATE, [0.2, 0.0, 1.5, 0.0]));
    assert_near(wrench.torque, [0.0, (-0.2f64 / 0.5).atan(), 0.0]);
    assert_eq!(wrench.force[2], 0.0);
}

#[test]
fn the_tilt_asked_for_is_limited() {
    let settings = || CascadeSettings { attitude: [kp(1.0), kp(1.0), OFF], max_angle: [0.5, 0.25], ..settings() };
    let motion = still(0.0, 0.0, 0.0);
    let wrench = step(settings(), &motion, command(modes::ATTITUDE_YAW_RATE_THRUST, [1.0, -1.0, 0.0, 20.0]));
    assert_eq!(wrench.torque, [0.5, -0.25, 0.0]);
    // A tilt that comes of an acceleration too: 1 g forward and 1 g right want 45° and 35°.
    let wrench = step(settings(), &motion, command(modes::ACCELERATION_YAW_RATE, [1.0, 1.0, 0.0, 0.0]));
    assert_eq!(wrench.torque, [0.5, -0.25, 0.0]);
}

#[test]
fn the_rates_asked_for_are_limited() {
    let settings = || CascadeSettings { rates: [kp(1.0); 3], max_rate: [1.0, 2.0, 3.0], ..settings() };
    let wrench = step(settings(), &Motion::ORIGIN, command(modes::BODY_RATES_THRUST, [10.0, -10.0, 10.0, 20.0]));
    assert_eq!(wrench.torque, [1.0, -2.0, 3.0]);
    // A yaw rate asked for with an attitude too.
    let wrench = step(settings(), &Motion::ORIGIN, command(modes::ATTITUDE_YAW_RATE_THRUST, [0.0, 0.0, -10.0, 20.0]));
    assert_eq!(wrench.torque, [0.0, 0.0, -3.0]);
}

#[test]
fn the_default_limits_are_25_degrees_of_tilt_and_60_degrees_a_second_in_radians() {
    // ROScopter's C++ held radians against degrees, and so limited no tilt and no rate.
    let defaults = CascadeSettings::default();
    assert_eq!(defaults.max_angle, [25f64.to_radians(); 2]);
    assert_eq!(defaults.max_rate, [60f64.to_radians(); 3]);
    // Asked for a roll of 1 rad: 5 N m per rad of the 25° it may have.
    let wrench = step(defaults, &Motion::ORIGIN, command(modes::ATTITUDE_YAW_RATE_THRUST, [1.0, 0.0, 0.0, 34.335]));
    assert!((wrench.torque[0] - 5.0 * 25f64.to_radians()).abs() < 1e-12, "{:?}", wrench.torque);
}

#[test]
fn the_torque_is_limited() {
    let settings = CascadeSettings { max_torque: [100.0, 100.0, 40.0], ..settings() };
    let wrench = step(settings, &Motion::ORIGIN, command(modes::WRENCH, [200.0, -200.0, 50.0, 20.0]));
    assert_eq!(wrench.torque, [100.0, -100.0, 40.0]);
}

#[test]
fn the_thrust_is_kept_between_the_least_and_the_most_throttle_in_newtons() {
    // From a quarter to three quarters of the throttle, with half hovering: from 10 N to 30 N.
    let thrust = |mode, value| {
        let settings = CascadeSettings { min_throttle: 0.25, max_throttle: 0.75, ..settings() };
        -step(settings, &Motion::ORIGIN, command(mode, [0.0, 0.0, 0.0, value])).force[2]
    };
    assert_eq!(thrust(modes::WRENCH, 50.0), 30.0);
    assert_eq!(thrust(modes::WRENCH, 0.0), 10.0);
    assert_eq!(thrust(modes::BODY_RATES_THROTTLE, 0.9), 30.0);
    assert_eq!(thrust(modes::BODY_RATES_THROTTLE, 0.1), 10.0);
    // Asked to fall faster than gravity would have it fall: the least thrust there is.
    let settings = CascadeSettings { min_throttle: 0.25, max_throttle: 0.75, ..settings() };
    let wrench = step(settings, &Motion::ORIGIN, command(modes::ACCELERATION_YAW_RATE, [0.0, 0.0, 2.0, 0.0]));
    assert_eq!(wrench.force[2], -10.0);
}

#[test]
fn a_torque_past_the_limit_is_not_learned_by_the_loop_that_asks_for_it() {
    // Loops that may ask for 10 N m, on a body given 0.4, 0.1 and 0.2 about its front, right and
    // down. Held still and asked for twice that in angle or in rate, at 1 N m per rad or rad/s
    // and as much again each second, for twenty seconds, each asks for more than it is given.
    let learning = PidGains { kp: 1.0, ki: 1.0, kd: 0.0, tau: 0.05, min: Some(-10.0), max: Some(10.0) };
    let limit = [0.4, 0.1, 0.2];
    let attitude = CascadeSettings { attitude: [learning; 3], max_torque: limit, ..settings() };
    let rates = CascadeSettings { rates: [learning; 3], max_torque: limit, ..settings() };
    for (settings, mode) in [(attitude, modes::ATTITUDE_YAW_THRUST), (rates, modes::BODY_RATES_THRUST)] {
        let mut cascade = Cascade::new(settings).unwrap();
        let mut asked = command(mode, [0.8, 0.2, 0.4, 20.0]);
        for _ in 0..2000 {
            assert_eq!(cascade.step(&Motion::ORIGIN, &asked, DT).unwrap().torque, limit);
        }
        // Asked for nothing, each lets go at once. What is left is the half trapezoid down from
        // what it was asked, 0.005 times it. Twenty seconds learned would be 40 times it.
        asked.values = [0.0, 0.0, 0.0, 20.0];
        assert_near(cascade.step(&Motion::ORIGIN, &asked, DT).unwrap().torque, [0.004, 0.001, 0.002]);
    }
}

#[test]
fn a_velocity_loop_does_not_learn_past_the_tilt_there_is() {
    // North or east, an integral alone of 1 g per m s, asked for 1 m/s more than the body has,
    // a quarter of a second apart: 0.25 g a step. Allowed 0.5 rad of roll and 0.25 of pitch, the
    // most the body can make level either way is tan 0.25 = 0.255 g, so each loop stops at
    // 0.25 g, a tilt of atan 0.25. North is a pitch, nose down; east a roll to the right.
    let learning = PidGains { ki: 1.0, ..OFF };
    let settings = || CascadeSettings {
        velocity: [learning, learning, OFF],
        attitude: [kp(1.0), kp(1.0), OFF],
        max_angle: [0.5, 0.25],
        ..settings()
    };
    let tilt = 0.25f64.atan();
    for (asked, held) in [([1.0, 0.0], [0.0, -tilt, 0.0]), ([0.0, 1.0], [tilt, 0.0, 0.0])] {
        let mut cascade = Cascade::new(settings()).unwrap();
        let fly = |cascade: &mut Cascade, sign: f64| {
            let asked = command(modes::VELOCITY_YAW_RATE, [sign * asked[0], sign * asked[1], 0.0, 0.0]);
            cascade.step(&Motion::ORIGIN, &asked, 0.25).unwrap().torque
        };
        for _ in 0..20 {
            fly(&mut cascade, 1.0);
        }
        assert_near(fly(&mut cascade, 1.0), held);
        // Asked the other way: the trapezoid of 1 and −1 adds nothing, and the next step takes
        // the 0.25 g off. Had the loop learned on, it would still ask for all the tilt there is.
        assert_near(fly(&mut cascade, -1.0), held);
        assert_near(fly(&mut cascade, -1.0), [0.0; 3]);
    }
}

#[test]
fn the_down_velocity_loop_does_not_learn_past_the_thrust_there_is() {
    // An integral alone of 1 g per m s, asked to climb or to sink 1 m/s faster: 0.25 g a step.
    // From a quarter to seven eighths throttle, half hovering, the thrust makes from 0.75 g up to
    // 0.5 g down when level. The loop's own limits are 5 g up and 0.25 g down. So it stops at
    // 0.75 g up, all the thrust there is, 35 N, and at its own 0.25 g down, 15 N.
    let learning = PidGains { ki: 1.0, min: Some(-5.0), max: Some(0.25), ..OFF };
    let settings =
        || CascadeSettings { velocity: [OFF, OFF, learning], min_throttle: 0.25, max_throttle: 0.875, ..settings() };
    for (sink, held, then) in [(-1.0, 35.0, 30.0), (1.0, 15.0, 20.0)] {
        let mut cascade = Cascade::new(settings()).unwrap();
        let mut thrust = |sink: f64| {
            let asked = command(modes::VELOCITY_YAW_RATE, [0.0, 0.0, sink, 0.0]);
            -cascade.step(&Motion::ORIGIN, &asked, 0.25).unwrap().force[2]
        };
        for _ in 0..20 {
            thrust(sink);
        }
        assert_eq!(thrust(sink), held);
        // Asked the other way, it lets go at once.
        assert_eq!(thrust(-sink), held);
        assert_eq!(thrust(-sink), then);
    }
}

#[test]
fn yaw_takes_the_short_way_round() {
    // At 3 rad and asked for −3: the short way is 2π − 6, about 0.28 rad on, through π.
    let short = 2.0 * PI - 6.0;
    let settings =
        || CascadeSettings { attitude: [OFF, OFF, kp(1.0)], yaw: kp(1.0), rates: [OFF, OFF, kp(1.0)], ..settings() };
    let wrench = step(settings(), &still(0.0, 0.0, 3.0), command(modes::ATTITUDE_YAW_THRUST, [0.0, 0.0, -3.0, 20.0]));
    assert!((wrench.torque[2] - short).abs() < 1e-12, "{:?}", wrench.torque);
    // At −3 and asked for 3, through the loops from a yaw to a yaw rate to a torque.
    let asked = [
        command(modes::ATTITUDE_YAW_THROTTLE, [0.0, 0.0, 3.0, 0.5]),
        command(modes::POSITION_YAW, [0.0, 0.0, 0.0, 3.0]),
        command(modes::POSITION_VERTICAL_VELOCITY_YAW, [0.0, 0.0, 0.0, 3.0]),
    ];
    for asked in asked {
        let wrench = step(settings(), &still(0.0, 0.0, -3.0), asked);
        assert!((wrench.torque[2] + short).abs() < 1e-12, "{:?}", wrench.torque);
    }
}

#[test]
fn yaw_turns_through_pi_without_a_kick() {
    // Level, turning right at 1 rad/s through π, and asked to face π. The yaw loop asks for
    // 1 rad/s per rad of the short way to π, less 1 per rad/s it already turns at, and the rate
    // loop 1 N m per rad/s of the difference: (π − yaw) − 2 N m, with yaw counted on past π.
    let yaw = PidGains { kp: 1.0, kd: 1.0, ..OFF };
    let settings = CascadeSettings { yaw, rates: [OFF, OFF, kp(1.0)], ..settings() };
    let mut cascade = Cascade::new(settings).unwrap();
    for n in 0..20 {
        let heading = PI - 0.1 + 0.01 * n as f64;
        let motion = Motion { rates: [0.0, 0.0, 1.0], ..still(0.0, 0.0, heading) };
        let wrench = cascade.step(&motion, &command(modes::POSITION_YAW, [0.0, 0.0, 0.0, PI]), 0.01).unwrap();
        let expected = (PI - heading) - 2.0;
        assert!((wrench.torque[2] - expected).abs() < 1e-9, "at {heading}: {:?}, not {expected}", wrench.torque);
    }
}

#[test]
fn at_a_large_bank_the_loops_damp_how_fast_the_angles_change_not_the_body_rates() {
    // Banked 60° and turning steadily at 1 rad/s about the world's down: roll and pitch hold
    // still and yaw changes at 1 rad/s, while the body turns at sin 60° about its right and
    // cos 60° about its down. Damping alone, 1 N m per rad/s, gives back −(0, 0, 1).
    let motion = Motion { rates: [0.0, FRAC_PI_3.sin(), FRAC_PI_3.cos()], ..still(FRAC_PI_3, 0.0, 0.3) };
    let damped = CascadeSettings { attitude: [DAMPING; 3], ..settings() };
    let wrench = step(damped, &motion, command(modes::ATTITUDE_YAW_THRUST, [FRAC_PI_3, 0.0, 0.3, 20.0]));
    assert_near(wrench.torque, [0.0, 0.0, -1.0]);
    // The loop from a yaw to a yaw rate damps how fast yaw changes too: it asks for −1 rad/s,
    // and the rate loop 1 N m per rad/s of the 1.5 between that and the cos 60° the body turns at.
    let through_the_rate =
        CascadeSettings { attitude: [DAMPING, DAMPING, OFF], yaw: DAMPING, rates: [OFF, OFF, kp(1.0)], ..settings() };
    let wrench = step(through_the_rate, &motion, command(modes::ATTITUDE_YAW_THROTTLE, [FRAC_PI_3, 0.0, 0.3, 0.5]));
    assert_near(wrench.torque, [0.0, 0.0, -1.5]);
}

#[test]
fn the_rates_damped_are_how_fast_roll_pitch_and_yaw_change() {
    // Any attitude and rates. How fast its Euler angles change is found here by turning the body
    // at its rates for a moment either way, and differencing glam's Euler angles of the two.
    let (turned, rates) = (attitude(0.7, 0.5, -2.0), DVec3::new(0.3, -0.4, 0.5));
    let angles = |attitude: DQuat| {
        let (yaw, pitch, roll) = attitude.to_euler(EulerRot::ZYX);
        DVec3::new(roll, pitch, yaw)
    };
    let h = 1e-6;
    let ahead = angles(turned * DQuat::from_scaled_axis(rates * h));
    let behind = angles(turned * DQuat::from_scaled_axis(-rates * h));
    let changing = (ahead - behind) / (2.0 * h);
    let settings = CascadeSettings { attitude: [DAMPING; 3], ..settings() };
    let motion = Motion { attitude: turned.to_array(), rates: rates.to_array(), ..Motion::ORIGIN };
    let wrench = step(settings, &motion, command(modes::ATTITUDE_YAW_THRUST, [0.7, 0.5, -2.0, 20.0]));
    let off = (DVec3::from_array(wrench.torque) + changing).abs().max_element();
    assert!(off < 1e-8, "{:?}, not {}", wrench.torque, -changing);
}

#[test]
fn at_90_degrees_of_pitch_a_mode_with_angles_is_refused_and_one_without_still_works() {
    // Roll and yaw are not defined there: an error and no wrench, not a wrench of NaN.
    let mut cascade = Cascade::new(CascadeSettings::default()).unwrap();
    let before = cascade.clone();
    let with_angles = [
        (modes::POSITION_YAW, [0.0; 4]),
        (modes::VELOCITY_YAW_RATE, [0.0; 4]),
        (modes::ACCELERATION_YAW_RATE, [0.0; 4]),
        (modes::ATTITUDE_YAW_THROTTLE, [0.0, 0.0, 0.0, 0.65]),
        (modes::ATTITUDE_YAW_RATE_THRUST, [0.0, 0.0, 0.0, 30.0]),
        (modes::ATTITUDE_YAW_THRUST, [0.0, 0.0, 0.0, 30.0]),
    ];
    for pitch in [FRAC_PI_2, -FRAC_PI_2] {
        for (mode, values) in with_angles {
            assert!(cascade.step(&still(0.0, pitch, 0.0), &command(mode, values), DT).is_err());
            assert_eq!(cascade, before);
        }
    }
    // Body rates and a wrench need no angles.
    for mode in [modes::BODY_RATES_THRUST, modes::WRENCH] {
        let wrench = cascade.step(&still(0.0, FRAC_PI_2, 0.0), &command(mode, [0.0, 0.0, 0.0, 30.0]), DT).unwrap();
        assert!(wrench.force.iter().chain(&wrench.torque).all(|value| value.is_finite()), "{wrench:?}");
    }
    // A degree short of it, the angles work.
    let near = still(0.0, 89f64.to_radians(), 0.0);
    let wrench = step(CascadeSettings::default(), &near, command(modes::POSITION_YAW, [0.0; 4]));
    assert!(wrench.force.iter().chain(&wrench.torque).all(|value| value.is_finite()), "{wrench:?}");
}

#[test]
fn on_its_side_no_thrust_holds_height_and_an_acceleration_is_refused() {
    let mut cascade = Cascade::new(settings()).unwrap();
    let before = cascade.clone();
    let on_its_side = still(FRAC_PI_2, 0.0, 0.0);
    let by_acceleration = [
        modes::POSITION_YAW,
        modes::VELOCITY_ALTITUDE_YAW_RATE,
        modes::ACCELERATION_YAW_RATE,
        modes::VELOCITY_YAW_RATE,
        modes::POSITION_VERTICAL_VELOCITY_YAW,
    ];
    for mode in by_acceleration {
        assert!(cascade.step(&on_its_side, &command(mode, [0.0; 4]), DT).is_err());
        assert_eq!(cascade, before);
    }
    // An attitude mode is not asked to hold height.
    assert!(cascade.step(&on_its_side, &command(modes::ATTITUDE_YAW_RATE_THRUST, [0.0, 0.0, 0.0, 20.0]), DT).is_ok());
    // Rolled 80°, the thrust that holds height would be 1/cos 80°, 5.8 weights: it gets all there is.
    let wrench =
        step(settings(), &still(80f64.to_radians(), 0.0, 0.0), command(modes::ACCELERATION_YAW_RATE, [0.0; 4]));
    assert_eq!(wrench.force[2], -40.0);
}

#[test]
fn a_command_that_is_not_valid_or_has_no_mode_is_refused() {
    let mut cascade = Cascade::new(settings()).unwrap();
    let before = cascade.clone();
    let invalid = ControlCommand { valid: false, ..command(modes::WRENCH, [0.0, 0.0, 0.0, 20.0]) };
    assert!(cascade.step(&Motion::ORIGIN, &invalid, DT).is_err());
    assert!(cascade.step(&Motion::ORIGIN, &command(12, [0.0, 0.0, 0.0, 20.0]), DT).is_err());
    assert_eq!(cascade, before);
}

#[test]
fn what_is_not_a_number_is_refused_and_changes_nothing() {
    let mut cascade = Cascade::new(CascadeSettings::default()).unwrap();
    let asked = command(modes::POSITION_YAW, [1.0, 2.0, -3.0, 0.5]);
    let motion = Motion {
        time: 1.0,
        position: [0.5, 1.5, -2.5],
        velocity: [0.1, 0.2, 0.3],
        rates: [0.01, 0.02, 0.03],
        ..still(0.1, 0.05, 0.2)
    };
    for _ in 0..10 {
        cascade.step(&motion, &asked, DT).unwrap();
    }
    let before = cascade.clone();
    let mut broken = vec![Motion { time: f64::NAN, ..motion }, Motion { attitude: [0.0; 4], ..motion }];
    for axis in 0..3 {
        let mut each = [motion; 4];
        each[0].position[axis] = f64::NAN;
        each[1].velocity[axis] = f64::INFINITY;
        each[2].rates[axis] = f64::NAN;
        each[3].attitude[axis] = f64::NAN;
        broken.extend(each);
    }
    for motion in broken {
        assert!(cascade.step(&motion, &asked, DT).is_err(), "{motion:?}");
        assert_eq!(cascade, before);
    }
    for value in 0..4 {
        let mut asked = asked;
        asked.values[value] = f64::NAN;
        assert!(cascade.step(&motion, &asked, DT).is_err(), "{asked:?}");
        assert_eq!(cascade, before);
    }
    for dt in [0.0, -DT, f64::NAN, f64::INFINITY] {
        assert!(cascade.step(&motion, &asked, dt).is_err(), "{dt}");
        assert_eq!(cascade, before);
    }
    // The next step is the one it would have taken.
    assert_eq!(cascade.step(&motion, &asked, DT), before.clone().step(&motion, &asked, DT));
}

#[test]
fn an_attitude_of_any_length_is_the_rotation_it_points_along() {
    let motion = still(0.1, -0.2, 0.3);
    let longer = Motion { attitude: (DQuat::from_array(motion.attitude) * 2.0).to_array(), ..motion };
    let asked = command(modes::POSITION_YAW, [1.0, 2.0, -3.0, 0.5]);
    let wrench = step(CascadeSettings::default(), &motion, asked);
    let other = step(CascadeSettings::default(), &longer, asked);
    assert_near(other.torque, wrench.torque);
    assert_near(other.force, wrench.force);
}

#[test]
fn a_loop_that_sat_out_starts_again_without_a_kick() {
    // Held over the origin, flown by velocity 100 m north, and asked to hold there. Had the
    // position loops kept the measurement they last saw, the first step back would differentiate
    // 100 m in 0.01 s. Nothing is learned here, so the step is a new cascade's first.
    let mut settings = CascadeSettings::default();
    for loop_ in settings.position.iter_mut().chain(&mut settings.velocity) {
        loop_.ki = 0.0;
    }
    let mut cascade = Cascade::new(settings.clone()).unwrap();
    let here = Motion { position: [0.0, 0.0, -5.0], ..Motion::ORIGIN };
    for _ in 0..10 {
        cascade.step(&here, &command(modes::POSITION_YAW, [0.0, 0.0, -5.0, 0.0]), DT).unwrap();
    }
    let there = Motion { position: [100.0, 0.0, -5.0], ..Motion::ORIGIN };
    cascade.step(&there, &command(modes::VELOCITY_YAW_RATE, [0.0; 4]), DT).unwrap();
    let hold = command(modes::POSITION_YAW, [100.0, 0.0, -5.0, 0.0]);
    let wrench = cascade.step(&there, &hold, DT).unwrap();
    assert_eq!(wrench, step(settings, &there, hold));
}

#[test]
fn what_a_loop_learned_is_kept_when_the_mode_changes() {
    // Asked to climb at 1 m/s, the down velocity loop learns 0.25 g a quarter of a second.
    let settings = || CascadeSettings { velocity: [OFF, OFF, PidGains { ki: 1.0, ..OFF }], ..settings() };
    let mut cascade = Cascade::new(settings()).unwrap();
    let climb = command(modes::VELOCITY_YAW_RATE, [0.0, 0.0, -1.0, 0.0]);
    for _ in 0..3 {
        cascade.step(&Motion::ORIGIN, &climb, 0.25).unwrap();
    }
    // Asked to hold height where it is, with no gain from a height to a velocity: the 0.5 g up
    // learned is still asked for, 1.5 weights of thrust.
    let hold = command(modes::VELOCITY_ALTITUDE_YAW_RATE, [0.0; 4]);
    assert_eq!(cascade.step(&Motion::ORIGIN, &hold, 0.25).unwrap().force, [0.0, 0.0, -30.0]);
}

#[test]
fn a_loop_a_mode_does_not_use_forgets_what_it_learned_before() {
    // Asked to climb at 1 m/s and to turn at 0.5 rad/s, three steps of a quarter second: the down
    // velocity loop learns 0.5 g up, and the yaw rate loop 0.25 N m, as above. Then roll, pitch, the
    // same yaw rate and a thrust, for three steps: no velocity loop is used, and the yaw rate loop
    // learns on, to 0.5 N m. Then a velocity of nothing and the same yaw rate, as a hold asks: the
    // down velocity loop, out of use in between, starts from nothing, and asks for the weight,
    // 20 N, not the 30 N of what it learned climbing; the yaw rate loop, which every one of these
    // modes uses, keeps what it learned, 0.5 N m.
    let learning = PidGains { ki: 1.0, ..OFF };
    let settings = CascadeSettings { velocity: [OFF, OFF, learning], rates: [OFF, OFF, learning], ..settings() };
    let mut cascade = Cascade::new(settings).unwrap();
    let climb = command(modes::VELOCITY_YAW_RATE, [0.0, 0.0, -1.0, 0.5]);
    for _ in 0..3 {
        cascade.step(&Motion::ORIGIN, &climb, 0.25).unwrap();
    }
    let turn = command(modes::ATTITUDE_YAW_RATE_THRUST, [0.0, 0.0, 0.5, 20.0]);
    let turned: Vec<f64> = (0..3).map(|_| cascade.step(&Motion::ORIGIN, &turn, 0.25).unwrap().torque[2]).collect();
    assert_eq!(turned, [0.25, 0.375, 0.5]);
    let still = cascade.step(&Motion::ORIGIN, &command(modes::VELOCITY_YAW_RATE, [0.0, 0.0, 0.0, 0.5]), 0.25).unwrap();
    assert_eq!((still.force, still.torque), ([0.0, 0.0, -20.0], [0.0, 0.0, 0.5]));
}

#[test]
fn a_reset_cascade_steps_as_a_new_one_does() {
    let mut cascade = Cascade::new(CascadeSettings::default()).unwrap();
    let asked = command(modes::POSITION_YAW, [1.0, 2.0, -3.0, 0.5]);
    let motion = Motion { velocity: [0.5, 0.0, 0.0], ..still(0.1, 0.0, 0.0) };
    for _ in 0..50 {
        cascade.step(&motion, &asked, DT).unwrap();
    }
    cascade.reset();
    assert_eq!(cascade.step(&motion, &asked, DT).unwrap(), step(CascadeSettings::default(), &motion, asked));
}

#[test]
fn settings_arrive_as_json_and_what_is_left_out_keeps_its_default() {
    let defaults = CascadeSettings::default();
    let settings: CascadeSettings = serde_json::from_value(json!({ "mass": 2.0, "timeout": 0.0 })).unwrap();
    assert_eq!((settings.mass, settings.timeout), (2.0, 0.0));
    assert_eq!(
        (settings.gravity, settings.attitude, settings.yaw),
        (defaults.gravity, defaults.attitude, defaults.yaw)
    );
    // A loop is given whole.
    let gains = json!({ "kp": 1.0, "ki": 0.0, "kd": 0.5, "tau": 0.05, "min": -2.0, "max": 2.0 });
    let settings: CascadeSettings = serde_json::from_value(json!({ "yaw": gains })).unwrap();
    assert_eq!(settings.yaw, PidGains { kp: 1.0, ki: 0.0, kd: 0.5, tau: 0.05, min: Some(-2.0), max: Some(2.0) });
    assert!(serde_json::from_value::<CascadeSettings>(json!({ "yaw": { "kp": 1.0 } })).is_err());
    // A name that is no setting is refused, not passed over.
    assert!(serde_json::from_value::<CascadeSettings>(json!({ "mas": 2.0 })).is_err());
}

#[test]
fn the_defaults_are_for_the_reference_vehicle() {
    let defaults = CascadeSettings::default();
    assert_eq!((defaults.mass, defaults.gravity), (3.5, 9.81));
    assert_eq!((defaults.min_throttle, defaults.equilibrium_throttle, defaults.max_throttle), (0.4, 0.65, 0.85));
    assert_eq!(defaults.timeout, 0.5);
    assert_eq!(defaults.check(), Ok(()));
}

#[test]
fn by_default_no_torque_about_down_is_asked_that_the_reference_quads_rotors_make_only_by_raising_their_thrust() {
    // A quad's rotors turn it about down by their reaction alone, κ = k_Q/k_T of torque per newton
    // of thrust (triq-models' reference multirotor): at most κ·T without raising the thrust T they
    // make. The least thrust the cascade sends is the weight times 0.4 over the 0.65 that hovers,
    // 21.13 N, where κ·T is 0.395 N m. So 0.39 N m about down, and the two loops that make torque
    // about down, from yaw and from the yaw rate, are held to it as well; about the front and the
    // right, 10 N m as before.
    let defaults = CascadeSettings::default();
    assert_eq!(defaults.max_torque, [10.0, 10.0, 0.39]);
    let kappa = 1.0676952664346183e-6 / 5.707498068750692e-5;
    let least = kappa * 3.5 * 9.81 * 0.4 / 0.65;
    assert!(defaults.max_torque[2] < least && least < 0.4, "{least}");
    for gains in [defaults.attitude[2], defaults.rates[2]] {
        assert_eq!((gains.min, gains.max), (Some(-0.39), Some(0.39)));
    }
    for gains in [defaults.attitude[0], defaults.attitude[1], defaults.rates[0], defaults.rates[1]] {
        assert_eq!((gains.min, gains.max), (Some(-10.0), Some(10.0)));
    }
}

#[test]
fn settings_that_make_no_controller_are_refused_with_a_reason() {
    let fine = CascadeSettings::default;
    let mut bad = vec![
        CascadeSettings { mass: 0.0, ..fine() },
        CascadeSettings { gravity: -9.81, ..fine() },
        CascadeSettings { mass: f64::NAN, ..fine() },
        CascadeSettings { max_angle: [0.0, 0.4], ..fine() },
        CascadeSettings { max_angle: [0.4, FRAC_PI_2], ..fine() },
        CascadeSettings { max_rate: [1.0, -1.0, 1.0], ..fine() },
        CascadeSettings { max_torque: [1.0, 1.0, f64::NAN], ..fine() },
        CascadeSettings { min_throttle: -0.1, ..fine() },
        CascadeSettings { max_throttle: 1.5, ..fine() },
        CascadeSettings { min_throttle: 0.9, ..fine() },
        // A controller that cannot hover between its throttle limits.
        CascadeSettings { equilibrium_throttle: 0.9, ..fine() },
        CascadeSettings { equilibrium_throttle: 0.0, min_throttle: 0.0, ..fine() },
        CascadeSettings { timeout: -1.0, ..fine() },
    ];
    let mut loops = [fine(), fine(), fine()];
    loops[0].attitude[1].kp = -1.0;
    loops[1].velocity[0].tau = -1.0;
    loops[2].rates[2].min = Some(20.0);
    bad.extend(loops);
    for settings in bad {
        let reason = settings.check().expect_err(&format!("{settings:?} should be refused"));
        assert!(!reason.is_empty());
        assert!(Cascade::new(settings).is_err());
    }
}

#[test]
fn a_loop_whose_limits_leave_nothing_of_what_comes_after_it_is_refused_by_its_name() {
    // An attitude loop held within 20 and 30 N m, of the 10 the body has; a north velocity loop
    // within 1 and 2 g, of the tan 25° = 0.47 that the tilt makes; a down velocity loop within
    // 0.4 and 0.5 g down, of the 1 − 0.4/0.65 = 0.38 that the least throttle makes.
    let (mut torque, mut tilt, mut thrust) =
        (CascadeSettings::default(), CascadeSettings::default(), CascadeSettings::default());
    (torque.attitude[1].min, torque.attitude[1].max) = (Some(20.0), Some(30.0));
    (tilt.velocity[0].min, tilt.velocity[0].max) = (Some(1.0), Some(2.0));
    (thrust.velocity[2].min, thrust.velocity[2].max) = (Some(0.4), Some(0.5));
    for (settings, name, typed) in
        [(torque, "attitude[1]", "20"), (tilt, "velocity[0]", "2"), (thrust, "velocity[2]", "0.4")]
    {
        let reason = settings.check().expect_err(&format!("{name} should be refused"));
        assert!(reason.contains(name) && reason.contains(typed), "{reason}");
        assert_eq!(Cascade::new(settings).err(), Some(reason));
    }
}
