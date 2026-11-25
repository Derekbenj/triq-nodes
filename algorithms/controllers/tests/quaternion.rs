//! The quaternion controller a step at a time: the torque for an error in attitude, what it feeds
//! forward, the tilt limit, the thrust, the other limits, and what it refuses.
//!
//! Every loop is inert until a test gives it a gain, and the body and the reference are still
//! unless a test moves them, so most torques are a gain times an error.
//!
//! The error is split: with p = q⁻¹ ⊗ q_t the turn from the body to the target in the body's axes,
//! and d = p·ẑ the target's down axis in them, p_tilt is the shortest arc from ẑ to d and p_yaw what
//! is left, a turn about ẑ. The error is −2·(p_tilt.x, p_tilt.y, sign(p_yaw.w)·p_yaw.z). About one
//! of the body's axes it is −2 sin(φ/2) the short way round, as the whole quaternion's would be.
use glam::{DMat3, DQuat, DVec3};
use serde_json::json;
use std::f64::consts::{FRAC_PI_2, PI, SQRT_2};
use triq_algorithm_controllers::{PidGains, QuaternionController, QuaternionSettings, attitude_reference};
use triq_message_types::{AttitudeCommand, AttitudeReference, Motion, Trajectory, Wrench};

const DT: f64 = 0.01;
const OFF: PidGains = PidGains { kp: 0.0, ki: 0.0, kd: 0.0, tau: 0.05, min: None, max: None };

fn kp(kp: f64) -> PidGains {
    PidGains { kp, ..OFF }
}

fn settings() -> QuaternionSettings {
    QuaternionSettings {
        mass: 2.0,
        gravity: 10.0,
        inertia: [[0.1, 0.0, 0.0], [0.0, 0.2, 0.0], [0.0, 0.0, 0.3]],
        attitude: [OFF; 3],
        max_torque: [100.0; 3],
        min_thrust: 0.0,
        max_thrust: 100.0,
        max_tilt: None,
        vertical_damping: 1.0,
        timeout: 0.5,
    }
}

/// Aim at `attitude` with `thrust`, which is also the reference, still.
fn command(attitude: DQuat, thrust: f64) -> AttitudeCommand {
    let reference =
        AttitudeReference { attitude: attitude.to_array(), rates: [0.0; 3], angular_acceleration: [0.0; 3], thrust };
    AttitudeCommand { time: 0.0, reference, attitude: attitude.to_array(), thrust, valid: true }
}

/// Still, at the origin, at this attitude.
fn at(attitude: DQuat) -> Motion {
    Motion { attitude: attitude.to_array(), ..Motion::ORIGIN }
}

/// The first step of a new controller.
fn step(settings: QuaternionSettings, motion: &Motion, command: &AttitudeCommand) -> Wrench {
    QuaternionController::new(settings).unwrap().step(motion, command, DT).unwrap()
}

fn torque(wrench: &Wrench) -> DVec3 {
    DVec3::from_array(wrench.torque)
}

fn assert_near(actual: DVec3, expected: DVec3, within: f64) {
    assert!((actual - expected).abs().max_element() <= within, "{actual}, not {expected}");
}

/// Lee's error, ½(R_tᵀR − RᵀR_t)∨, worked out on rotation matrices.
fn lee(target: DQuat, body: DQuat) -> DVec3 {
    let (target, body) = (DMat3::from_quat(target), DMat3::from_quat(body));
    let skew = (target.transpose() * body - body.transpose() * target) * 0.5;
    DVec3::new(skew.y_axis.z, skew.z_axis.x, skew.x_axis.y)
}

#[test]
fn a_small_error_about_each_axis_turns_the_body_back_toward_the_target() {
    // Turned 0.01 rad past a level target about its front, right or down, the body is 0.01 rad
    // from the target about that axis. The error is 2 sin(0.005) about it, and 2 N m per unit
    // of it turns the body back: the other way. With the error taken from the body to the
    // target instead, every torque here would have the other sign.
    let gains = QuaternionSettings { attitude: [kp(2.0); 3], ..settings() };
    let error = 2.0 * 0.005f64.sin();
    for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
        let wrench = step(gains.clone(), &at(DQuat::from_axis_angle(axis, 0.01)), &command(DQuat::IDENTITY, 10.0));
        assert_near(torque(&wrench), -2.0 * error * axis, 1e-16);
        // And a target turned 0.01 rad from a level body is turned toward.
        let wrench = step(gains.clone(), &at(DQuat::IDENTITY), &command(DQuat::from_axis_angle(axis, 0.01), 10.0));
        assert_near(torque(&wrench), 2.0 * error * axis, 1e-16);
    }
}

#[test]
fn for_a_small_error_it_is_lees_torque_to_first_order() {
    // φ about an axis that is none of the body's, from a target yawed, pitched and rolled. Lee's
    // error is sin φ about the axis. Split into a tilt and a turn about down, this one is the same
    // to first order: they part by a few φ², so that a tenth of the turn parts them a hundredth as
    // much.
    let gains = QuaternionSettings { attitude: [kp(3.0); 3], ..settings() };
    let target = DQuat::from_rotation_z(1.0) * DQuat::from_rotation_y(0.3) * DQuat::from_rotation_x(-0.2);
    let axis = DVec3::new(1.0, 2.0, -2.0) / 3.0;
    let apart = |angle: f64| {
        let body = target * DQuat::from_axis_angle(axis, angle);
        let lees = -3.0 * lee(target, body);
        assert_near(lees, -3.0 * angle.sin() * axis, 1e-14);
        (torque(&step(gains.clone(), &at(body), &command(target, 10.0))) - lees).length()
    };
    let (near, nearer) = (apart(0.01), apart(0.001));
    assert!(near < 3e-4 && nearer < 3e-6, "{near} and {nearer}");
}

#[test]
fn at_179_degrees_it_turns_hard_where_lees_error_is_nearly_none() {
    // Tilted 179° about the front, or turned 179° about down: Lee's error, sin 179° = 0.0175 about
    // the axis, would turn the body back at a hundredth of the strength this one does,
    // 2 sin 89.5° = 1.99992.
    let gains = QuaternionSettings { attitude: [kp(1.0); 3], ..settings() };
    for axis in [DVec3::X, DVec3::Z] {
        let body = DQuat::from_axis_angle(axis, 179f64.to_radians());
        let ours = torque(&step(gains.clone(), &at(body), &command(DQuat::IDENTITY, 10.0)));
        assert_near(ours, -2.0 * 89.5f64.to_radians().sin() * axis, 1e-12);
        assert_near(lee(DQuat::IDENTITY, body), 179f64.to_radians().sin() * axis, 1e-12);
    }
}

#[test]
fn past_a_half_turn_it_turns_the_short_way() {
    // 181° about the front one way is 179° the other: the body is turned back the other way.
    // And so about down.
    let gains = QuaternionSettings { attitude: [kp(1.0); 3], ..settings() };
    for axis in [DVec3::X, DVec3::Z] {
        let body = DQuat::from_axis_angle(axis, 181f64.to_radians());
        let ours = torque(&step(gains.clone(), &at(body), &command(DQuat::IDENTITY, 10.0)));
        assert_near(ours, 2.0 * 89.5f64.to_radians().sin() * axis, 1e-12);
    }
}

#[test]
fn the_tilt_is_turned_back_the_same_way_however_far_the_heading_is_off() {
    // Rolled 30° and turned 170°, or 190°, about down from a level target. The turn about down
    // goes the short way, which changes at a half turn; the tilt is turned back the same way in
    // both, by 2 sin 15°. Taken whole, the quaternion's w, cos(β/2)·cos(α/2), changes sign
    // between the two, and the roll would be pushed the wrong way in one of them.
    let gains = QuaternionSettings { attitude: [kp(1.0); 3], ..settings() };
    for (turned, about_down) in [(170.0f64, -1.0), (190.0, 1.0)] {
        let body = DQuat::from_rotation_z(turned.to_radians()) * DQuat::from_rotation_x(30f64.to_radians());
        let ours = torque(&step(gains.clone(), &at(body), &command(DQuat::IDENTITY, 10.0)));
        let expected = DVec3::new(-2.0 * 15f64.to_radians().sin(), 0.0, about_down * 2.0 * 85f64.to_radians().sin());
        assert_near(ours, expected, 1e-12);
    }
}

#[test]
fn at_exactly_a_half_turn_of_tilt_it_turns_back_about_its_front_whatever_the_quaternions_sign() {
    // Upside down, every level axis is the shortest way back: it takes its own front. The error
    // is 2 about it, the most there is, and a quaternion of either sign gives the same torque.
    let gains = QuaternionSettings { attitude: [kp(1.0); 3], ..settings() };
    let half = |x: f64| Motion { attitude: [x, 0.0, 0.0, 0.0], ..Motion::ORIGIN };
    assert_eq!(step(gains.clone(), &half(1.0), &command(DQuat::IDENTITY, 10.0)).torque, [2.0, 0.0, 0.0]);
    assert_eq!(step(gains, &half(-1.0), &command(DQuat::IDENTITY, 10.0)).torque, [2.0, 0.0, 0.0]);
}

#[test]
fn pitched_straight_up_it_still_turns_to_a_target_yawed_and_rolled() {
    // A body pitched a quarter turn up, facing north, and a target level and facing east. In the
    // body's axes the target's down axis is (−1, 0, 0): the shortest arc to it from the body's
    // down is a quarter turn about −y, p_tilt = (0, −1/√2, 0, 1/√2), and what is left of
    // p = Ry(−90°)·Rz(90°) = (−½, −½, ½, ½) is a quarter turn about down, p_yaw = (0, 0, 1/√2, 1/√2).
    // The error is (0, √2, −√2): pitch the nose down a quarter turn, and turn right a quarter.
    let gains = QuaternionSettings { attitude: [kp(1.0); 3], ..settings() };
    let up = DQuat::from_rotation_y(FRAC_PI_2);
    let east = DQuat::from_rotation_z(FRAC_PI_2);
    assert_near(torque(&step(gains.clone(), &at(up), &command(east, 10.0))), DVec3::new(0.0, -SQRT_2, SQRT_2), 1e-14);
    // The same target rolled a quarter turn to the right has its down axis to the north and its
    // right axis down; the body's down is to the north too, and its front up. The turn between
    // is a quarter turn about down alone, and its error √2 about it.
    let rolled = east * DQuat::from_rotation_x(FRAC_PI_2);
    assert_near(torque(&step(gains, &at(up), &command(rolled, 10.0))), DVec3::new(0.0, 0.0, SQRT_2), 1e-14);
}

#[test]
fn the_damping_is_of_the_rate_error_so_the_motion_asked_for_is_not_held_back() {
    // On the target and still, while the reference turns at 0.5 rad/s about down: 2 N m per
    // rad/s of the half a radian a second it should be turning at.
    let gains = QuaternionSettings { attitude: [PidGains { kd: 2.0, ..OFF }; 3], ..settings() };
    let mut asked = command(DQuat::IDENTITY, 10.0);
    asked.reference.rates = [0.0, 0.0, 0.5];
    assert_near(torque(&step(gains.clone(), &at(DQuat::IDENTITY), &asked)), DVec3::new(0.0, 0.0, 1.0), 1e-15);
    // Turning as the reference does, there is nothing to damp; and what the body needs to keep
    // turning, ω × Jω, is nothing about one axis of a diagonal inertia.
    let turning = Motion { rates: [0.0, 0.0, 0.5], ..at(DQuat::IDENTITY) };
    assert_near(torque(&step(gains, &turning, &asked)), DVec3::ZERO, 1e-15);
}

#[test]
fn the_references_rates_are_carried_into_the_bodys_axes_with_the_reference_not_the_target() {
    // The body, the reference and the target each face their own way, and the body and the
    // reference turn. Damping alone, 2 N m per rad/s, works on ω − R⁻¹R_d ω_d, worked out here
    // with rotation matrices; what is fed forward, with no angular acceleration asked, is
    // ω × Jω − J(ω × ω_r).
    let gains = QuaternionSettings { attitude: [PidGains { kd: 2.0, ..OFF }; 3], inertia: COUPLED, ..settings() };
    let body = DQuat::from_rotation_z(0.4) * DQuat::from_rotation_x(0.3);
    let reference = DQuat::from_rotation_y(-0.5) * DQuat::from_rotation_z(-1.0);
    let target = DQuat::from_rotation_x(0.2);
    let (rates, reference_rates) = (DVec3::new(0.1, 0.2, -0.3), DVec3::new(0.3, -0.6, 0.9));
    let mut asked = command(target, 10.0);
    asked.reference.attitude = reference.to_array();
    asked.reference.rates = reference_rates.to_array();
    let carried = DMat3::from_quat(body).transpose() * DMat3::from_quat(reference) * reference_rates;
    let inertia = DMat3::from_cols_array_2d(&COUPLED).transpose();
    let expected = -2.0 * (rates - carried) + rates.cross(inertia * rates) - inertia * rates.cross(carried);
    let motion = Motion { rates: rates.to_array(), ..at(body) };
    assert_near(torque(&step(gains, &motion, &asked)), expected, 1e-14);
}

/// A rigid body's inertia with products of inertia, as a body that is not symmetric has.
const COUPLED: [[f64; 3]; 3] = [[0.08, 0.005, -0.002], [0.005, 0.09, 0.003], [-0.002, 0.003, 0.12]];

#[test]
fn on_the_reference_the_torque_turns_the_body_exactly_as_the_reference_turns() {
    // Euler's equations, J ω̇ = τ − ω × Jω, of the torque sent: the body's rates change as the
    // reference's do, whatever the gains.
    let settings = QuaternionSettings { inertia: COUPLED, max_tilt: None, ..QuaternionSettings::default() };
    let attitude = DQuat::from_rotation_z(-2.0) * DQuat::from_rotation_y(0.7) * DQuat::from_rotation_x(2.5);
    let rates = DVec3::new(1.0, -0.7, 0.4);
    let mut asked = command(attitude, 30.0);
    asked.reference.rates = rates.to_array();
    asked.reference.angular_acceleration = [2.0, -1.0, 3.0];
    let motion = Motion { rates: rates.to_array(), ..at(attitude) };
    let wrench = step(settings, &motion, &asked);
    let inertia = DMat3::from_cols_array_2d(&COUPLED).transpose();
    let changing = inertia.inverse() * (torque(&wrench) - rates.cross(inertia * rates));
    assert_near(changing, DVec3::new(2.0, -1.0, 3.0), 1e-12);
}

#[test]
fn what_is_fed_forward_is_how_fast_the_references_rates_change_in_the_bodys_axes() {
    // The body and the reference each turn about an axis of their own at a rate that changes.
    // The reference's rates, in the body's axes, are R⁻¹R_d ω_d; how fast they change is found
    // here by central differences of that, h = 1e-5 s either way, good to about h² times their
    // third derivative and 1e-16/h of rounding: 1e-9 is ample. With every gain off, the torque
    // is what turns the body that way, J times it, and what keeps it turning, ω × Jω.
    let settings = QuaternionSettings { inertia: COUPLED, ..settings() };
    let inertia = DMat3::from_cols_array_2d(&COUPLED).transpose();
    let (along, across) = (DVec3::new(1.0, -2.0, 2.0) / 3.0, DVec3::new(0.0, 0.6, 0.8));
    let reference = |t: f64| DQuat::from_rotation_z(0.4) * DQuat::from_axis_angle(along, 0.3 * t + 0.2 * t * t);
    let reference_rates = |t: f64| (0.3 + 0.4 * t) * along;
    let body = |t: f64| DQuat::from_rotation_x(-1.1) * DQuat::from_axis_angle(across, -0.5 * t + 0.1 * t * t);
    let body_rates = |t: f64| (-0.5 + 0.2 * t) * across;
    let carried = |t: f64| body(t).inverse() * reference(t) * reference_rates(t);
    let (t, h) = (0.8, 1e-5);
    let changing = (carried(t + h) - carried(t - h)) / (2.0 * h);
    let mut asked = command(reference(t), 30.0);
    asked.reference.rates = reference_rates(t).to_array();
    asked.reference.angular_acceleration = (0.4 * along).to_array();
    let motion = Motion { rates: body_rates(t).to_array(), ..at(body(t)) };
    let expected = body_rates(t).cross(inertia * body_rates(t)) + inertia * changing;
    assert_near(torque(&step(settings, &motion, &asked)), expected, 1e-9);
}

#[test]
fn a_target_tilted_past_the_limit_is_turned_toward_level_keeping_its_heading_and_the_way_it_tilts() {
    // Facing 2 rad, then tilted 60° about a level axis: turned back about that axis to 25°, it is
    // the same heading tilted 25° the same way. A body there has nothing to turn to.
    let gains = QuaternionSettings { attitude: [kp(1.0); 3], max_tilt: Some(25f64.to_radians()), ..settings() };
    let level = DVec3::new(1.0, -2.0, 0.0).normalize();
    let tilted = |degrees: f64| DQuat::from_axis_angle(level, degrees.to_radians()) * DQuat::from_rotation_z(2.0);
    let wrench = step(gains.clone(), &at(tilted(25.0)), &command(tilted(60.0), 40.0));
    assert_near(torque(&wrench), DVec3::ZERO, 1e-14);
    // Asked for 40 N tilted 60°, 20 N of it upward: the 20 N upward is kept, at 25°.
    assert!((wrench.force[2] + 20.0 / 25f64.to_radians().cos()).abs() < 1e-12, "{:?}", wrench.force);
    // A target within the limit is aimed at as it is.
    assert_near(torque(&step(gains, &at(tilted(20.0)), &command(tilted(20.0), 40.0))), DVec3::ZERO, 1e-14);
}

#[test]
fn a_target_upside_down_is_turned_back_about_its_front_to_the_limit() {
    // Facing 0.7 rad and rolled a half turn: turned back about its own front to 25° of level
    // either way, a level body facing 0.7 rad is 25° from it about the front and no other axis.
    let gains = QuaternionSettings { attitude: [kp(1.0); 3], max_tilt: Some(25f64.to_radians()), ..settings() };
    let upside_down = DQuat::from_rotation_z(0.7) * DQuat::from_array([1.0, 0.0, 0.0, 0.0]);
    let wrench = step(gains, &at(DQuat::from_rotation_z(0.7)), &command(upside_down, 40.0));
    let error = 2.0 * 12.5f64.to_radians().sin();
    assert!((wrench.torque[0].abs() - error).abs() < 1e-12, "{:?}", wrench.torque);
    assert!(wrench.torque[1].abs() < 1e-12 && wrench.torque[2].abs() < 1e-12, "{:?}", wrench.torque);
    // Asked to push down, it gets no thrust: none of a downward push can be kept at 25°.
    assert_eq!(wrench.force, [0.0; 3]);
}

#[test]
fn the_tilt_limit_keeps_the_turn_about_down_not_the_heading_a_flatness_target_was_built_for() {
    // Targets built by the flatness follower facing north, their thrust leaning 45° off north by
    // 30°, 45° and 60°, each turned back to 25° about the level axis square to its tilt. The
    // limit keeps what is left once the tilt is taken off the shortest way, the turn about down:
    // a body there has nothing to turn to. The heading the flatness follower would need to build
    // that attitude is off north, by 1.30°, 7.04° and 16.11° (worked out by the same
    // construction in a separate script). The flatness follower's own limit keeps the heading.
    let gains = QuaternionSettings { attitude: [kp(1.0); 3], max_tilt: Some(25f64.to_radians()), ..settings() };
    for (tilt, off) in [(30.0f64, 1.30f64), (45.0, 7.04), (60.0, 16.11)] {
        let (tilt, lean) = (tilt.to_radians(), 45f64.to_radians());
        let down = DVec3::new(tilt.sin() * lean.cos(), tilt.sin() * lean.sin(), tilt.cos());
        let force = down * (9.81 / tilt.cos());
        let leaning = Trajectory { acceleration: (9.81 * DVec3::Z - force).to_array(), ..Trajectory::default() };
        let target = DQuat::from_array(attitude_reference(&leaning, 3.5, 9.81).unwrap().attitude);
        let turned = DQuat::from_axis_angle(down.cross(DVec3::Z).normalize(), tilt - 25f64.to_radians()) * target;
        let wrench = step(gains.clone(), &at(turned), &command(target, 40.0));
        assert_near(torque(&wrench), DVec3::ZERO, 1e-12);
        // The level direction whose part square to the turned down axis is the turned front.
        let (front, down) = (turned * DVec3::X, turned * DVec3::Z);
        let heading = front - front.z / down.z * down;
        let heading = heading.y.atan2(heading.x).to_degrees();
        assert!((heading.abs() - off).abs() < 0.01, "tilted {tilt}: the heading is {heading}°");
    }
}

#[test]
fn with_no_tilt_limit_a_target_upside_down_is_aimed_at_as_it_is() {
    let gains = QuaternionSettings { attitude: [kp(1.0); 3], max_tilt: None, ..settings() };
    let upside_down = DQuat::from_rotation_x(PI) * DQuat::from_rotation_z(0.3);
    let wrench = step(gains, &at(upside_down), &command(upside_down, 40.0));
    assert_near(torque(&wrench), DVec3::ZERO, 1e-14);
    assert_near(DVec3::from_array(wrench.force), DVec3::new(0.0, 0.0, -40.0), 1e-13);
}

#[test]
fn the_thrust_is_what_the_force_asked_for_makes_along_the_axis_the_body_has() {
    // A level target and 30 N: a body rolled 0.5 rad makes cos 0.5 of it along its own up, and
    // one rolled 120° would push down, so it gets none.
    let thrust = |body: DQuat| -step(settings(), &at(body), &command(DQuat::IDENTITY, 30.0)).force[2];
    assert!((thrust(DQuat::from_rotation_x(0.5)) - 30.0 * 0.5f64.cos()).abs() < 1e-12);
    assert!((thrust(DQuat::from_rotation_y(-0.5) * DQuat::from_rotation_z(1.0)) - 30.0 * 0.5f64.cos()).abs() < 1e-12);
    assert_eq!(thrust(DQuat::from_rotation_x(120f64.to_radians())), 0.0);
    // The force is all along the body's up.
    let wrench = step(settings(), &at(DQuat::from_rotation_x(0.5)), &command(DQuat::IDENTITY, 30.0));
    assert_eq!(&wrench.force[..2], [0.0, 0.0]);
}

#[test]
fn the_thrust_is_kept_between_its_limits() {
    let limited = QuaternionSettings { min_thrust: 10.0, max_thrust: 30.0, ..settings() };
    let thrust = |body: DQuat, asked: f64| -step(limited.clone(), &at(body), &command(DQuat::IDENTITY, asked)).force[2];
    assert_eq!(thrust(DQuat::IDENTITY, 50.0), 30.0);
    assert_eq!(thrust(DQuat::IDENTITY, 5.0), 10.0);
    // Upside down, what the force asked for makes along the body's up is less than nothing.
    assert_eq!(thrust(DQuat::from_rotation_y(PI), 20.0), 10.0);
}

#[test]
fn the_torque_is_limited_about_each_axis() {
    let gains = QuaternionSettings { attitude: [kp(100.0); 3], max_torque: [1.0, 2.0, 3.0], ..settings() };
    let wrench = step(gains, &at(DQuat::IDENTITY), &command(DQuat::from_scaled_axis(DVec3::new(0.5, -0.5, 0.5)), 10.0));
    assert_eq!(wrench.torque, [1.0, -2.0, 3.0]);
    // What is fed forward is limited too: asked to turn up at 1000 rad/s² about the front.
    let mut asked = command(DQuat::IDENTITY, 10.0);
    asked.reference.angular_acceleration = [1000.0, 0.0, 0.0];
    let wrench = step(QuaternionSettings { max_torque: [1.0, 2.0, 3.0], ..settings() }, &at(DQuat::IDENTITY), &asked);
    assert_eq!(wrench.torque, [1.0, 0.0, 0.0]);
}

#[test]
fn a_torque_past_the_limit_is_not_learned_by_the_loop_that_asks_for_it() {
    // Loops that may ask for 10 N m, on a body given 0.4, 0.1 and 0.2 about its front, right and
    // down. Held 1.2 rad from the target about each axis in turn, the error about it is
    // 2 sin 0.6 = 1.13: at 1 N m per unit of it, and as much again each second, for twenty
    // seconds, the loop asks for more than it is given.
    let learning = PidGains { kp: 1.0, ki: 1.0, kd: 0.0, tau: 0.05, min: Some(-10.0), max: Some(10.0) };
    let limit = DVec3::new(0.4, 0.1, 0.2);
    for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
        let held = QuaternionSettings { attitude: [learning; 3], max_torque: limit.to_array(), ..settings() };
        let mut controller = QuaternionController::new(held).unwrap();
        let away = at(DQuat::from_axis_angle(axis, -1.2));
        for _ in 0..2000 {
            let wrench = controller.step(&away, &command(DQuat::IDENTITY, 10.0), DT).unwrap();
            assert_near(torque(&wrench), limit * axis, 1e-15);
        }
        // On the target, it lets go at once: what is left is the half trapezoid down from the
        // error it had, 0.005 of it. Twenty seconds learned would be 40 times it.
        let wrench = controller.step(&at(DQuat::IDENTITY), &command(DQuat::IDENTITY, 10.0), DT).unwrap();
        assert_near(torque(&wrench), 0.005 * 2.0 * 0.6f64.sin() * axis, 1e-12);
    }
}

#[test]
fn a_loop_has_the_room_left_by_what_is_fed_forward_and_learns_nothing_past_it() {
    // 1 N m about the front, 0.4 of it asked by the reference's angular acceleration, 4 rad/s² on
    // 0.1 kg m². Held 1.2 rad off, a loop that only integrates, 1 per unit each second, rises to
    // the 0.6 left and no further. With what is fed forward gone and the body on the target, it
    // asks for what it learned, the 0.6 and the half trapezoid down, 0.005 · 1.13. Had it learned
    // up to its own limit of 1 N m it would ask for all of it.
    let learning = PidGains { ki: 1.0, ..OFF };
    let held = QuaternionSettings { attitude: [learning, OFF, OFF], max_torque: [1.0, 100.0, 100.0], ..settings() };
    let mut controller = QuaternionController::new(held).unwrap();
    let mut asked = command(DQuat::IDENTITY, 10.0);
    asked.reference.angular_acceleration = [4.0, 0.0, 0.0];
    let away = at(DQuat::from_rotation_x(-1.2));
    for _ in 0..2000 {
        let wrench = controller.step(&away, &asked, DT).unwrap();
        assert!(wrench.torque[0] <= 1.0 + 1e-12, "{:?}", wrench.torque);
    }
    let wrench = controller.step(&at(DQuat::IDENTITY), &command(DQuat::IDENTITY, 10.0), DT).unwrap();
    let left = wrench.torque[0] - 0.005 * 2.0 * 0.6f64.sin();
    assert!(left > 0.6 - 0.012 && left <= 0.6 + 1e-12, "it learned {left} N m");
    // What is fed forward past the limit is held to it first, and the loop still has its room:
    // asked for 20 rad/s², 2 N m, and by the loop for −0.5 N m, it sends 1 − 0.5.
    let pushed = QuaternionSettings { attitude: [kp(1.0), OFF, OFF], max_torque: [1.0, 100.0, 100.0], ..settings() };
    let mut asked = command(DQuat::IDENTITY, 10.0);
    asked.reference.angular_acceleration = [20.0, 0.0, 0.0];
    let half = DQuat::from_rotation_x(2.0 * 0.25f64.asin());
    assert_near(torque(&step(pushed, &at(half), &asked)), DVec3::new(0.5, 0.0, 0.0), 1e-12);
}

#[test]
fn a_quaternion_of_either_sign_or_any_length_is_the_rotation_it_stands_for() {
    let settings = QuaternionSettings { inertia: COUPLED, ..QuaternionSettings::default() };
    let body = DQuat::from_rotation_z(0.3) * DQuat::from_rotation_x(-0.4);
    let target = DQuat::from_rotation_y(0.2);
    let mut asked = command(target, 30.0);
    asked.reference.rates = [0.3, 0.2, -0.1];
    asked.reference.angular_acceleration = [0.1, -0.2, 0.3];
    let motion = Motion { rates: [0.5, -0.5, 0.2], ..at(body) };
    let wrench = step(settings.clone(), &motion, &asked);
    let other = |q: DQuat| (q * -3.0).to_array();
    let flipped = AttitudeCommand {
        attitude: other(target),
        reference: AttitudeReference { attitude: other(target), ..asked.reference },
        ..asked
    };
    let flipped_motion = Motion { attitude: other(body), ..motion };
    let again = step(settings, &flipped_motion, &flipped);
    assert_near(torque(&again), torque(&wrench), 1e-12);
    assert!((again.force[2] - wrench.force[2]).abs() < 1e-12);
}

#[test]
fn what_cannot_be_followed_is_refused_and_changes_nothing() {
    let mut controller = QuaternionController::new(QuaternionSettings::default()).unwrap();
    let asked = command(DQuat::from_rotation_x(0.1), 34.0);
    let motion = Motion { time: 1.0, rates: [0.1, 0.2, 0.3], ..at(DQuat::from_rotation_y(0.2)) };
    for _ in 0..10 {
        controller.step(&motion, &asked, DT).unwrap();
    }
    let before = controller.clone();
    let mut broken_motions = vec![
        Motion { time: f64::NAN, ..motion },
        Motion { attitude: [0.0; 4], ..motion },
        Motion { attitude: [f64::INFINITY, 0.0, 0.0, 1.0], ..motion },
    ];
    for axis in 0..3 {
        let mut each = motion;
        each.rates[axis] = f64::NAN;
        broken_motions.push(each);
    }
    for motion in broken_motions {
        assert!(controller.step(&motion, &asked, DT).is_err(), "{motion:?}");
        assert_eq!(controller, before);
    }
    let mut broken_commands = vec![
        AttitudeCommand { valid: false, ..asked },
        AttitudeCommand { attitude: [0.0; 4], ..asked },
        AttitudeCommand { thrust: -1.0, ..asked },
        AttitudeCommand { thrust: f64::NAN, ..asked },
    ];
    let mut broken = |change: &dyn Fn(&mut AttitudeReference)| {
        let mut command = asked;
        change(&mut command.reference);
        broken_commands.push(command);
    };
    broken(&|reference| reference.attitude = [0.0; 4]);
    broken(&|reference| reference.attitude[3] = f64::NAN);
    broken(&|reference| reference.rates[1] = f64::INFINITY);
    broken(&|reference| reference.angular_acceleration[2] = f64::NAN);
    broken(&|reference| reference.thrust = -1.0);
    for command in broken_commands {
        assert!(controller.step(&motion, &command, DT).is_err(), "{command:?}");
        assert_eq!(controller, before);
    }
    for dt in [0.0, -DT, f64::NAN, f64::INFINITY] {
        assert!(controller.step(&motion, &asked, dt).is_err(), "{dt}");
        assert_eq!(controller, before);
    }
    // The next step is the one it would have taken.
    assert_eq!(controller.step(&motion, &asked, DT), before.clone().step(&motion, &asked, DT));
}

#[test]
fn nothing_it_sends_is_not_a_number() {
    // Gains so large that the torque overflows: refused, not sent as infinity or NaN.
    let huge = PidGains { kp: f64::MAX, ..OFF };
    let mut controller = QuaternionController::new(QuaternionSettings { attitude: [huge; 3], ..settings() }).unwrap();
    assert!(controller.step(&at(DQuat::from_rotation_x(3.0)), &command(DQuat::IDENTITY, 10.0), DT).is_err());
    // What keeps a body turning that fast, ω × Jω, likewise.
    let spinning = Motion { rates: [1e200, 1e200, 0.0], ..at(DQuat::IDENTITY) };
    let mut controller = QuaternionController::new(settings()).unwrap();
    assert!(controller.step(&spinning, &command(DQuat::IDENTITY, 10.0), DT).is_err());
}

#[test]
fn a_reset_controller_steps_as_a_new_one_does() {
    let mut controller = QuaternionController::new(QuaternionSettings::default()).unwrap();
    let asked = command(DQuat::from_rotation_x(0.3), 34.0);
    let motion = Motion { rates: [0.1, 0.0, 0.0], ..at(DQuat::IDENTITY) };
    for _ in 0..50 {
        controller.step(&motion, &asked, DT).unwrap();
    }
    controller.reset();
    assert_eq!(controller.step(&motion, &asked, DT).unwrap(), step(QuaternionSettings::default(), &motion, &asked));
}

#[test]
fn the_defaults_are_for_the_reference_vehicle() {
    // flightstack's ControllerConfig: its attitude loops, 10 N m about the front and the right, a
    // throttle of 0.4 to 0.85 where 0.65 hovers the 3.5 kg vehicle, and 25° of tilt. About down,
    // 0.39 N m, a little under what the reference quad makes without raising its thrust at the
    // least thrust this sends, κ·T = (k_Q/k_T)·min_thrust = 0.0187 m · 21.1 N = 0.395 N m.
    let defaults = QuaternionSettings::default();
    assert_eq!((defaults.mass, defaults.gravity), (3.5, 9.81));
    // A rise or fall dies in a second: 3 m/s, the fastest the path legs fly by default, asks for
    // 3 m/s² more or less than the weight's thrust, which the least thrust, 3.77 m/s² below it,
    // and the most, 3.02 above it, both allow.
    assert_eq!(defaults.vertical_damping, 1.0);
    assert!(
        3.0 * defaults.vertical_damping <= (defaults.max_thrust / 3.5 - 9.81).min(9.81 - defaults.min_thrust / 3.5)
    );
    assert_eq!(defaults.inertia, [[0.08, 0.0, 0.0], [0.0, 0.08, 0.0], [0.0, 0.0, 0.12]]);
    let loop_ = |kp, ki, kd, most: f64| PidGains { kp, ki, kd, tau: 0.05, min: Some(-most), max: Some(most) };
    assert_eq!(
        defaults.attitude,
        [loop_(5.0, 0.0, 0.8, 10.0), loop_(5.0, 0.0, 0.8, 10.0), loop_(2.0, 0.002, 1.0, 0.39)]
    );
    assert_eq!(defaults.max_torque, [10.0, 10.0, 0.39]);
    let weight = 3.5 * 9.81;
    let kappa = 1.0676952664346183e-6 / 5.707498068750692e-5;
    let least = kappa * defaults.min_thrust;
    assert!(defaults.max_torque[2] < least && least < 0.4, "{least}");
    assert!((defaults.min_thrust - weight * 0.4 / 0.65).abs() < 1e-12);
    assert!((defaults.max_thrust - weight * 0.85 / 0.65).abs() < 1e-12);
    assert_eq!(defaults.max_tilt, Some(25f64.to_radians()));
    assert_eq!(defaults.timeout, 0.5);
    assert_eq!(defaults.check(), Ok(()));
    // Level and on target, it asks for the thrust it is given and no torque.
    let wrench = step(defaults, &at(DQuat::IDENTITY), &command(DQuat::IDENTITY, weight));
    assert_eq!(wrench, Wrench { time: 0.0, force: [0.0, 0.0, -weight], torque: [0.0; 3] });
}

#[test]
fn what_it_sends_has_the_time_of_the_motion_it_answers() {
    let motion = Motion { time: 7.5, ..at(DQuat::IDENTITY) };
    assert_eq!(step(settings(), &motion, &command(DQuat::IDENTITY, 20.0)).time, 7.5);
}

#[test]
fn settings_arrive_as_json_and_what_is_left_out_keeps_its_default() {
    let defaults = QuaternionSettings::default();
    let settings: QuaternionSettings = serde_json::from_value(json!({ "max_tilt": null, "timeout": 0.0 })).unwrap();
    assert_eq!((settings.max_tilt, settings.timeout), (None, 0.0));
    assert_eq!((settings.inertia, settings.attitude), (defaults.inertia, defaults.attitude));
    let settings: QuaternionSettings = serde_json::from_value(json!({ "max_tilt": 0.5 })).unwrap();
    assert_eq!(settings.max_tilt, Some(0.5));
    let settings: QuaternionSettings = serde_json::from_value(json!({ "mass": 2.0 })).unwrap();
    assert_eq!((settings.mass, settings.gravity), (2.0, defaults.gravity));
    assert!(serde_json::from_value::<QuaternionSettings>(json!({ "max_tlit": 0.5 })).is_err());
}

#[test]
fn settings_that_make_no_controller_are_refused_by_name() {
    let fine = QuaternionSettings::default;
    let mut bad = vec![
        (QuaternionSettings { mass: 0.0, ..fine() }, "mass"),
        (QuaternionSettings { gravity: -9.81, ..fine() }, "gravity"),
        (QuaternionSettings { mass: f64::INFINITY, ..fine() }, "mass"),
        (QuaternionSettings { vertical_damping: 0.0, ..fine() }, "vertical_damping"),
        (QuaternionSettings { vertical_damping: f64::NAN, ..fine() }, "vertical_damping"),
        (QuaternionSettings { inertia: [[0.08, 0.01, 0.0], [0.0, 0.08, 0.0], [0.0, 0.0, 0.12]], ..fine() }, "inertia"),
        (QuaternionSettings { inertia: [[0.08, 0.0, 0.0], [0.0, -0.08, 0.0], [0.0, 0.0, 0.12]], ..fine() }, "inertia"),
        (
            QuaternionSettings { inertia: [[0.08, 0.0, 0.0], [0.0, 0.08, 0.0], [0.0, 0.0, f64::NAN]], ..fine() },
            "inertia",
        ),
        // Its determinant is more than 0, and it is no inertia.
        (QuaternionSettings { inertia: [[-0.08, 0.0, 0.0], [0.0, -0.08, 0.0], [0.0, 0.0, 0.12]], ..fine() }, "inertia"),
        (QuaternionSettings { max_torque: [1.0, 0.0, 1.0], ..fine() }, "max_torque"),
        (QuaternionSettings { max_torque: [1.0, 1.0, f64::INFINITY], ..fine() }, "max_torque"),
        (QuaternionSettings { min_thrust: -1.0, ..fine() }, "min_thrust"),
        (QuaternionSettings { min_thrust: 50.0, ..fine() }, "min_thrust"),
        (QuaternionSettings { max_thrust: f64::INFINITY, ..fine() }, "max_thrust"),
        (QuaternionSettings { max_tilt: Some(0.0), ..fine() }, "max_tilt"),
        (QuaternionSettings { max_tilt: Some(FRAC_PI_2), ..fine() }, "max_tilt"),
        (QuaternionSettings { timeout: -1.0, ..fine() }, "timeout"),
    ];
    let mut loops = [fine(), fine()];
    loops[0].attitude[1].kd = -1.0;
    (loops[1].attitude[2].min, loops[1].attitude[2].max) = (Some(20.0), Some(30.0));
    bad.extend([(loops[0].clone(), "attitude[1]"), (loops[1].clone(), "attitude[2]")]);
    for (settings, name) in bad {
        let reason = settings.check().expect_err(&format!("{settings:?} should be refused"));
        assert!(reason.contains(name), "{reason}");
        assert_eq!(QuaternionController::new(settings).err(), Some(reason));
    }
}

#[test]
fn a_tilt_limit_is_kept_with_a_body_that_has_not_reached_its_target() {
    // A level body, a target tilted 40° nose down facing north, a limit of 25°: the error is the
    // 25° about the right, 2 sin 12.5°, and the thrust what 30 N asked at 40° makes upward,
    // kept at 25°, along the level body's up: 30 cos 40° / cos 25° · cos 25°.
    let gains = QuaternionSettings { attitude: [kp(1.0); 3], max_tilt: Some(25f64.to_radians()), ..settings() };
    let wrench = step(gains, &at(DQuat::IDENTITY), &command(DQuat::from_rotation_y(-40f64.to_radians()), 30.0));
    assert_near(torque(&wrench), DVec3::new(0.0, -2.0 * 12.5f64.to_radians().sin(), 0.0), 1e-14);
    assert!((wrench.force[2] + 30.0 * 40f64.to_radians().cos()).abs() < 1e-12, "{:?}", wrench.force);
}
