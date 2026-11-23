//! How a place fixed to a body moves with it.
use glam::{DMat3, DQuat, DVec3};
use std::f64::consts::FRAC_PI_2;
use triq_models::mount::{self, Mount};
use triq_models::{Motion, Wrench, rigid};

fn close(a: DVec3, b: DVec3, within: f64) -> bool {
    (a - b).length() < within
}

fn spinning_about_down(rate: f64) -> Motion {
    Motion { rates: DVec3::new(0.0, 0.0, rate), ..Motion::default() }
}

fn in_front() -> Mount {
    Mount { position: [1.0, 0.0, 0.0], ..Mount::default() }
}

#[test]
fn a_mount_a_metre_in_front_of_a_spinning_body_is_pulled_toward_the_middle_by_the_rate_squared() {
    // ω × (ω × r) with ω = (0, 0, 3) and r = (1, 0, 0): ω × r = (0, 3, 0), and ω × that = (-9, 0, 0).
    let at = mount::at(&in_front(), &spinning_about_down(3.0), DVec3::ZERO);
    assert!(close(at.specific_force, DVec3::new(-9.0, 0.0, 0.0), 1e-12), "{}", at.specific_force);
}

#[test]
fn spinning_up_about_down_pushes_a_mount_in_front_to_the_right() {
    // α × r with α = (0, 0, 2) and r = (1, 0, 0) is (0, 2, 0), beside the pull toward the middle.
    let at = mount::at(&in_front(), &spinning_about_down(3.0), DVec3::new(0.0, 0.0, 2.0));
    assert!(close(at.specific_force, DVec3::new(-9.0, 2.0, 0.0), 1e-12), "{}", at.specific_force);
}

#[test]
fn a_mount_goes_where_the_body_goes_and_swings_round_as_it_turns() {
    // Facing east, its front is the world's east and its right the world's south. Turning at
    // 2 rad/s about down, a mount a metre in front moves to the body's right at 2 m/s: south.
    let body = Motion {
        position: DVec3::new(10.0, 20.0, -5.0),
        velocity: DVec3::new(1.0, 2.0, 3.0),
        attitude: DQuat::from_rotation_z(FRAC_PI_2),
        rates: DVec3::new(0.0, 0.0, 2.0),
        specific_force: DVec3::ZERO,
    };
    let at = mount::at(&in_front(), &body, DVec3::ZERO);
    assert!(close(at.position, DVec3::new(10.0, 21.0, -5.0), 1e-12), "{}", at.position);
    assert!(close(at.velocity, DVec3::new(-1.0, 2.0, 3.0), 1e-12), "{}", at.velocity);
}

#[test]
fn a_mount_pitched_up_feels_gravity_along_its_front_and_reads_a_turn_to_the_right_as_a_roll_to_the_left() {
    // Pitched up a quarter turn, the mount's front is the body's up, its right the body's right
    // and its down the body's front. At rest on the ground the body feels (0, 0, -9.81): up.
    let up = Mount { pitch: FRAC_PI_2, ..Mount::default() };
    let body =
        Motion { rates: DVec3::new(0.0, 0.0, 0.5), specific_force: DVec3::new(0.0, 0.0, -9.81), ..Motion::default() };
    let at = mount::at(&up, &body, DVec3::ZERO);
    assert!(close(at.specific_force, DVec3::new(9.81, 0.0, 0.0), 1e-12), "{}", at.specific_force);
    assert!(close(at.rates, DVec3::new(-0.5, 0.0, 0.0), 1e-12), "{}", at.rates);
    assert!(close(at.attitude * DVec3::X, DVec3::new(0.0, 0.0, -1.0), 1e-12), "{}", at.attitude * DVec3::X);
}

#[test]
fn a_mount_turned_to_the_right_reads_a_roll_of_the_body_as_a_pitch_down() {
    // Turned a quarter turn to the right, its front is the body's right and its right the
    // body's back. A roll to the right about the body's front is a turn about the mount's -right.
    let right = Mount { yaw: FRAC_PI_2, ..Mount::default() };
    let body = Motion { rates: DVec3::new(0.7, 0.0, 0.0), ..Motion::default() };
    let at = mount::at(&right, &body, DVec3::ZERO);
    assert!(close(at.rates, DVec3::new(0.0, -0.7, 0.0), 1e-12), "{}", at.rates);
}

#[test]
fn a_mount_is_turned_by_yaw_then_pitch_then_roll_each_about_the_axes_the_last_left() {
    // Yaw a quarter turn to the right: its front is the body's right and its right the body's
    // back. Then roll a quarter turn about that front: its right goes down. Turned the other
    // way round, roll first, its front would end up pointing down.
    let turned = Mount { roll: FRAC_PI_2, yaw: FRAC_PI_2, ..Mount::default() };
    let at = mount::at(&turned, &Motion::default(), DVec3::ZERO);
    assert!(close(at.attitude * DVec3::X, DVec3::Y, 1e-12), "front {}", at.attitude * DVec3::X);
    assert!(close(at.attitude * DVec3::Y, DVec3::Z, 1e-12), "right {}", at.attitude * DVec3::Y);
    // Pitch up, then roll: the front stays up, and the right turns down to the body's front.
    let turned = Mount { roll: FRAC_PI_2, pitch: FRAC_PI_2, ..Mount::default() };
    let at = mount::at(&turned, &Motion::default(), DVec3::ZERO);
    assert!(close(at.attitude * DVec3::X, -DVec3::Z, 1e-12), "front {}", at.attitude * DVec3::X);
    assert!(close(at.attitude * DVec3::Y, DVec3::X, 1e-12), "right {}", at.attitude * DVec3::Y);
}

#[test]
fn a_mount_at_the_centre_facing_front_moves_as_the_body_does() {
    let body = Motion {
        position: DVec3::new(1.0, -2.0, 3.0),
        velocity: DVec3::new(0.5, 0.25, -1.0),
        attitude: DQuat::from_rotation_z(0.4) * DQuat::from_rotation_y(-0.3) * DQuat::from_rotation_x(0.2),
        rates: DVec3::new(0.3, -0.6, 1.2),
        specific_force: DVec3::new(0.1, 0.2, -9.7),
    };
    assert_eq!(mount::at(&Mount::default(), &body, DVec3::new(4.0, -5.0, 6.0)), body);
}

#[test]
fn on_a_tumbling_body_a_mount_moves_as_the_differences_of_its_places_say() {
    // Nothing here is the formula over again: a pushed, tumbling body is flown, and the mount's
    // velocity, specific force and rates are checked against central differences of its place,
    // its velocity and its attitude over two short steps, with the body's angular acceleration
    // taken from the difference of its rates.
    let (mass, gravity, h) = (2.0, DVec3::new(0.0, 0.0, 9.81), 1e-4);
    let inertia = DMat3::from_cols_array_2d(&[[0.06, 0.01, -0.005], [0.01, 0.08, 0.004], [-0.005, 0.004, 0.12]]);
    let wrench = Wrench { force: DVec3::new(1.0, -2.0, -30.0), torque: DVec3::new(0.3, -0.2, 0.1) };
    let before = Motion {
        position: DVec3::new(5.0, -3.0, -10.0),
        velocity: DVec3::new(3.0, -1.0, 0.5),
        attitude: DQuat::from_rotation_z(2.0) * DQuat::from_rotation_y(0.5) * DQuat::from_rotation_x(-0.7),
        rates: DVec3::new(0.5, 2.0, -1.0),
        specific_force: wrench.force / mass,
    };
    let now = rigid::step(mass, inertia, &before, &wrench, gravity, h);
    let after = rigid::step(mass, inertia, &now, &wrench, gravity, h);
    let angular_acceleration = (after.rates - before.rates) / (2.0 * h);

    let placed = Mount { position: [0.3, -0.2, 0.1], roll: 0.2, pitch: -0.4, yaw: 1.0 };
    let [before, now, after] = [before, now, after].map(|body| mount::at(&placed, &body, angular_acceleration));
    let velocity = (after.position - before.position) / (2.0 * h);
    assert!(close(now.velocity, velocity, 1e-6), "{} against {velocity}", now.velocity);
    let acceleration = (after.velocity - before.velocity) / (2.0 * h);
    let felt = now.attitude.inverse() * (acceleration - gravity);
    assert!(close(now.specific_force, felt, 1e-6), "{} against {felt}", now.specific_force);
    let rates = (before.attitude.inverse() * after.attitude).to_scaled_axis() / (2.0 * h);
    assert!(close(now.rates, rates, 1e-6), "{} against {rates}", now.rates);
}

#[test]
fn a_mount_is_a_setting_in_json_and_what_is_left_out_is_zero() {
    let mount: Mount = serde_json::from_str(r#"{ "position": [0.1, 0, -0.05], "pitch": -0.5 }"#).unwrap();
    assert_eq!(mount, Mount { position: [0.1, 0.0, -0.05], roll: 0.0, pitch: -0.5, yaw: 0.0 });
}

#[test]
fn a_misspelled_setting_is_refused_and_not_left_at_its_default() {
    let reason = serde_json::from_str::<Mount>(r#"{ "pich": 0.5 }"#).expect_err("refused").to_string();
    assert!(reason.contains("pich"), "{reason}");
}
