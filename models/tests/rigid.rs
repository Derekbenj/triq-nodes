//! A free rigid body stepped by RK4, against what Newton's and Euler's equations say it does.
use glam::{DMat3, DQuat, DVec3};
use triq_models::{Motion, Wrench, rigid};

const GRAVITY: DVec3 = DVec3::new(0.0, 0.0, 9.81);

/// The reference multirotor's inertia: the same about front and right.
fn quad_inertia() -> DMat3 {
    DMat3::from_diagonal(DVec3::new(0.08, 0.08, 0.12))
}

fn fly(mass: f64, inertia: DMat3, start: Motion, wrench: Wrench, gravity: DVec3, dt: f64, steps: usize) -> Motion {
    (0..steps).fold(start, |motion, _| rigid::step(mass, inertia, &motion, &wrench, gravity, dt))
}

#[test]
fn a_dropped_body_falls_half_g_t_squared_and_its_accelerometer_reads_nothing() {
    // After 2 s: ½ · 9.81 · 2² = 19.62 m down, going 9.81 · 2 = 19.62 m/s.
    let end = fly(1.5, quad_inertia(), Motion::default(), Wrench::default(), GRAVITY, 0.01, 200);
    assert!((end.position - DVec3::new(0.0, 0.0, 19.62)).length() < 1e-9, "{}", end.position);
    assert!((end.velocity - DVec3::new(0.0, 0.0, 19.62)).length() < 1e-9, "{}", end.velocity);
    assert_eq!(end.specific_force, DVec3::ZERO);
    assert_eq!(end.attitude, DQuat::IDENTITY);
}

#[test]
fn a_pushed_body_feels_the_push_over_its_mass_along_its_own_axes() {
    // Facing east, pushed along its own front with 3 N: it speeds up eastward at 3 / 1.5 = 2 m/s²
    // on top of gravity, and its accelerometer reads the push alone.
    let east = Motion { attitude: DQuat::from_rotation_z(std::f64::consts::FRAC_PI_2), ..Motion::default() };
    let push = Wrench { force: DVec3::new(3.0, 0.0, 0.0), torque: DVec3::ZERO };
    let end = fly(1.5, quad_inertia(), east, push, GRAVITY, 0.01, 100);
    assert!((end.velocity - DVec3::new(0.0, 2.0, 9.81)).length() < 1e-9, "{}", end.velocity);
    assert!((end.position - DVec3::new(0.0, 1.0, 4.905)).length() < 1e-9, "{}", end.position);
    assert_eq!(end.specific_force, DVec3::new(2.0, 0.0, 0.0));
}

#[test]
fn a_body_spun_about_its_odd_axis_cones_the_way_eulers_equations_say() {
    // With I₁ = I₂ = 0.08 and I₃ = 0.12, Euler's equations with no torque are
    //   I₁ω̇₁ = (I₂ − I₃)ω₂ω₃  →  ω̇₁ = −λω₂
    //   I₂ω̇₂ = (I₃ − I₁)ω₃ω₁  →  ω̇₂ = +λω₁,    λ = (I₃ − I₁)ω₃/I₁ = 0.04 · 2 / 0.08 = 1 rad/s
    //   I₃ω̇₃ = 0
    // so from ω = (0.3, 0, 2) the rates about front and right turn at 1 rad/s, from front toward
    // right: (ω₁, ω₂) = 0.3 (cos t, sin t), and ω₃ stays 2.
    let start = Motion { rates: DVec3::new(0.3, 0.0, 2.0), ..Motion::default() };
    let end = fly(1.0, quad_inertia(), start, Wrench::default(), DVec3::ZERO, 0.001, 1500);
    let expected = DVec3::new(0.3 * 1.5_f64.cos(), 0.3 * 1.5_f64.sin(), 2.0);
    assert!((end.rates - expected).length() < 1e-10, "{} against {expected}", end.rates);
}

#[test]
fn a_tumbling_body_keeps_its_energy_and_its_angular_momentum_in_the_world() {
    // An inertia with products, so that no axis of the body is a principal one, and a spin
    // mostly about the middle principal axis, which is unstable: the body tumbles.
    let inertia = DMat3::from_cols_array_2d(&[[0.06, 0.01, -0.005], [0.01, 0.08, 0.004], [-0.005, 0.004, 0.12]]);
    let start = Motion {
        attitude: DQuat::from_rotation_x(0.3) * DQuat::from_rotation_y(-0.2),
        rates: DVec3::new(0.05, 3.0, 0.1),
        ..Motion::default()
    };
    let energy = |motion: &Motion| 0.5 * motion.rates.dot(inertia * motion.rates);
    let momentum = |motion: &Motion| motion.attitude * (inertia * motion.rates);
    let mut motion = start;
    let mut lowest_rate_about_right = f64::INFINITY;
    for _ in 0..10_000 {
        motion = rigid::step(1.0, inertia, &motion, &Wrench::default(), DVec3::ZERO, 0.001);
        lowest_rate_about_right = lowest_rate_about_right.min(motion.rates.y);
    }
    assert!(lowest_rate_about_right < 0.0, "it never tumbled: {lowest_rate_about_right}");
    assert!((energy(&motion) / energy(&start) - 1.0).abs() < 1e-9, "{} against {}", energy(&motion), energy(&start));
    let (before, after) = (momentum(&start), momentum(&motion));
    assert!((after - before).length() / before.length() < 1e-9, "{after} against {before}");
}

#[test]
fn halving_the_step_cuts_the_error_about_sixteen_fold() {
    // A body spinning at w about down, pushed along its own front with F: the push turns with
    // it, so with a = F/m its acceleration is a (cos wt, sin wt, 0), and from rest
    //   v(t) = a/w (sin wt, 1 − cos wt, 0)
    //   p(t) = a/w² (1 − cos wt, wt − sin wt, 0).
    let (mass, push, w, seconds) = (2.0, 2.0, 2.0, 2.0);
    let a = push / mass;
    let start = Motion { rates: DVec3::new(0.0, 0.0, w), ..Motion::default() };
    let wrench = Wrench { force: DVec3::new(push, 0.0, 0.0), torque: DVec3::ZERO };
    let wt = w * seconds;
    let exact = a / (w * w) * DVec3::new(1.0 - wt.cos(), wt - wt.sin(), 0.0);
    let error = |steps: usize| {
        let end = fly(mass, quad_inertia(), start, wrench, DVec3::ZERO, seconds / steps as f64, steps);
        (end.position - exact).length()
    };
    let (coarse, fine) = (error(20), error(40));
    assert!(coarse > 1e-9, "too small to measure: {coarse}");
    let ratio = coarse / fine;
    assert!((12.0..20.0).contains(&ratio), "{coarse} then {fine}: {ratio} times smaller");
}

#[test]
fn its_attitude_stays_a_rotation() {
    let start = Motion { rates: DVec3::new(1.0, -2.0, 3.0), ..Motion::default() };
    let end = fly(1.0, quad_inertia(), start, Wrench::default(), DVec3::ZERO, 0.01, 1000);
    assert!((end.attitude.length() - 1.0).abs() < 1e-14, "{}", end.attitude.length());
}
