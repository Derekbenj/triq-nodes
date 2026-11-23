//! One rotor of a multirotor: how its speed follows what it is asked, and how it pushes and
//! turns the body.
use glam::DVec3;
use triq_models::multirotor::rotor::{self, Rotor};

fn close(a: DVec3, b: DVec3) -> bool {
    (a - b).length() < 1e-12
}

#[test]
fn a_rotor_closes_all_but_one_over_e_of_a_change_in_one_time_constant_however_the_time_is_cut() {
    // A first-order lag: from 0 toward 500 rad/s it is at 500 (1 − 1/e) after one time
    // constant, and from 500 toward 100 at 100 + 400/e.
    let time_constant = 0.02;
    for steps in [1, 3, 10, 1000] {
        let dt = time_constant / steps as f64;
        let up = (0..steps).fold(0.0, |speed, _| rotor::lag(speed, 500.0, time_constant, dt));
        assert!((up - 500.0 * (1.0 - (-1.0_f64).exp())).abs() < 1e-9, "{steps} steps: {up}");
        let down = (0..steps).fold(500.0, |speed, _| rotor::lag(speed, 100.0, time_constant, dt));
        assert!((down - (100.0 + 400.0 * (-1.0_f64).exp())).abs() < 1e-9, "{steps} steps: {down}");
    }
}

#[test]
fn a_step_of_no_time_or_less_leaves_a_rotor_as_it_was() {
    assert_eq!(rotor::lag(300.0, 500.0, 0.02, 0.0), 300.0);
    assert_eq!(rotor::lag(300.0, 500.0, 0.02, -0.01), 300.0);
}

#[test]
fn a_rotor_pushes_up_with_its_thrust_constant_times_its_speed_squared() {
    // 2e-5 · 500² = 5 N, upward: against the body's down.
    let at_centre = Rotor { position: [0.0; 3], spin: 1.0 };
    let made = rotor::wrench(&at_centre, 500.0, 2e-5, 0.0);
    assert!(close(made.force, DVec3::new(0.0, 0.0, -5.0)), "{}", made.force);
    assert!(close(made.torque, DVec3::ZERO), "{}", made.torque);
}

#[test]
fn a_rotor_ahead_and_to_the_right_rolls_the_body_left_and_pitches_it_up() {
    // r × F with r = (0.2, 0.3, -0.05) and F = (0, 0, -5) is
    // (0.3 · -5 − (-0.05) · 0, (-0.05) · 0 − 0.2 · -5, 0) = (-1.5, 1, 0).
    let rotor = Rotor { position: [0.2, 0.3, -0.05], spin: 1.0 };
    let made = rotor::wrench(&rotor, 500.0, 2e-5, 0.0);
    assert!(close(made.torque, DVec3::new(-1.5, 1.0, 0.0)), "{}", made.torque);
}

#[test]
fn a_rotor_turning_clockwise_seen_from_above_turns_the_body_the_other_way() {
    // The air holds its blades back, and the motor that keeps them turning pushes the body the
    // other way, with k_Q ω² = 1e-6 · 500² = 0.25 N m. Clockwise seen from above is positive
    // about down, so that is -0.25 N m about down.
    let clockwise = Rotor { position: [0.0; 3], spin: 1.0 };
    let made = rotor::wrench(&clockwise, 500.0, 2e-5, 1e-6);
    assert!(close(made.torque, DVec3::new(0.0, 0.0, -0.25)), "{}", made.torque);
    let counter = Rotor { spin: -1.0, ..clockwise };
    let made = rotor::wrench(&counter, 500.0, 2e-5, 1e-6);
    assert!(close(made.torque, DVec3::new(0.0, 0.0, 0.25)), "{}", made.torque);
}
