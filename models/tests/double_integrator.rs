//! A mass that accelerates as it is told, flown by the free rigid body.
use glam::{DMat3, DQuat, DVec3};
use std::f64::consts::FRAC_PI_2;
use triq_models::double_integrator::{self, Command, Settings};
use triq_models::{Actuation, Freedom, Motion, Shape, Wrench, rigid};

/// 3 kg, 10 cm in radius: a solid ball's inertia is 2/5 m r² = 0.4 · 3 · 0.01 = 0.012 kg m².
fn settings() -> Settings {
    Settings { mass: 3.0, radius: 0.1 }
}

fn wrench(actuation: Actuation) -> Wrench {
    let Actuation::Wrench(wrench) = actuation else { panic!("a double integrator is pushed: {actuation:?}") };
    wrench
}

/// Flown with no gravity: it is weightless.
fn fly(settings: &Settings, start: Motion, command: &Command, dt: f64, steps: usize) -> Motion {
    let blueprint = double_integrator::blueprint(settings).unwrap();
    (0..steps).fold(start, |motion, _| {
        let pushed = wrench(double_integrator::drive(settings, &motion, Some(command)));
        rigid::step(blueprint.mass, blueprint.inertia, &motion, &pushed, DVec3::ZERO, dt)
    })
}

#[test]
fn the_force_it_asks_is_its_mass_times_the_acceleration_along_its_own_axes() {
    // Facing east, 2 m/s² to the east is 3 · 2 = 6 N along its own front.
    let east = Motion { attitude: DQuat::from_rotation_z(FRAC_PI_2), ..Motion::default() };
    let command = Command { linear: DVec3::new(0.0, 2.0, 0.0), angular: DVec3::ZERO };
    let asked = wrench(double_integrator::drive(&settings(), &east, Some(&command)));
    assert!((asked.force - DVec3::new(6.0, 0.0, 0.0)).length() < 1e-12, "{}", asked.force);
    assert_eq!(asked.torque, DVec3::ZERO);
}

#[test]
fn the_torque_it_asks_is_a_balls_inertia_times_the_angular_acceleration() {
    let command = Command { linear: DVec3::ZERO, angular: DVec3::new(1.0, -2.0, 0.5) };
    let asked = wrench(double_integrator::drive(&settings(), &Motion::default(), Some(&command)));
    assert!((asked.torque - DVec3::new(0.012, -0.024, 0.006)).length() < 1e-15, "{}", asked.torque);
    assert_eq!(asked.force, DVec3::ZERO);
}

#[test]
fn told_an_acceleration_from_rest_it_goes_a_t_and_half_a_t_squared() {
    // Tilted and turned, so that its own axes are not the world's. After 2 s at a it goes 2a,
    // and has gone ½ a 2² = 2a.
    let a = DVec3::new(1.0, -2.0, 0.5);
    let start = Motion { attitude: DQuat::from_rotation_z(0.5) * DQuat::from_rotation_y(0.3), ..Motion::default() };
    let end = fly(&settings(), start, &Command { linear: a, angular: DVec3::ZERO }, 0.01, 200);
    assert!((end.velocity - 2.0 * a).length() < 1e-12, "{}", end.velocity);
    assert!((end.position - 2.0 * a).length() < 1e-12, "{}", end.position);
    assert!((end.specific_force - start.attitude.inverse() * a).length() < 1e-12, "{}", end.specific_force);
}

#[test]
fn told_an_angular_acceleration_it_spins_up_about_that_axis_and_no_other() {
    // A ball's inertia is the same about every axis, so nothing gyroscopic turns it off the
    // axis: after 1 s at α it turns at α, and has turned through ½ |α| 1² about α's axis.
    let alpha = DVec3::new(1.0, -2.0, 0.5);
    let end = fly(&settings(), Motion::default(), &Command { linear: DVec3::ZERO, angular: alpha }, 0.01, 100);
    assert!((end.rates - alpha).length() < 1e-12, "{}", end.rates);
    let turned = DQuat::from_scaled_axis(0.5 * alpha);
    assert!(end.attitude.angle_between(turned) < 1e-9, "{} against {turned}", end.attitude);
}

#[test]
fn hearing_nothing_it_stops_accelerating_and_keeps_its_velocity() {
    let moving = Motion { velocity: DVec3::new(3.0, 0.0, -1.0), rates: DVec3::new(0.0, 0.5, 0.0), ..Motion::default() };
    assert_eq!(wrench(double_integrator::drive(&settings(), &moving, None)), Wrench::default());
}

#[test]
fn a_command_with_a_part_that_is_not_a_number_is_no_command() {
    let moving = Motion { velocity: DVec3::new(3.0, 0.0, -1.0), ..Motion::default() };
    let nothing = double_integrator::drive(&settings(), &moving, None);
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for command in [
            Command { linear: DVec3::new(bad, 1.0, 0.0), angular: DVec3::ZERO },
            Command { linear: DVec3::Y, angular: DVec3::new(0.0, bad, 0.0) },
        ] {
            assert_eq!(double_integrator::drive(&settings(), &moving, Some(&command)), nothing, "{command:?}");
        }
    }
}

#[test]
fn it_is_a_weightless_free_ball() {
    let blueprint = double_integrator::blueprint(&settings()).unwrap();
    assert_eq!(blueprint.freedom, Freedom::Free);
    assert!(blueprint.weightless);
    assert_eq!(blueprint.shape, Shape::Ball { radius: 0.1 });
    assert_eq!(blueprint.mass, 3.0);
    assert!((blueprint.inertia - DMat3::from_diagonal(DVec3::splat(0.012))).abs_diff_eq(DMat3::ZERO, 1e-15));
}

#[test]
fn the_default_is_a_body_and_no_mass_or_no_size_is_refused() {
    assert_eq!(double_integrator::blueprint(&Settings::default()).map(|blueprint| blueprint.check()), Ok(Ok(())));
    for bad in [Settings { mass: -1.0, ..settings() }, Settings { mass: 0.0, ..settings() }] {
        let reason = double_integrator::blueprint(&bad).expect_err("refused");
        assert!(reason.contains("mass"), "{reason}");
    }
    let reason = double_integrator::blueprint(&Settings { radius: 0.0, ..settings() }).expect_err("refused");
    assert!(reason.contains("radius"), "{reason}");
}

#[test]
fn settings_arrive_as_json_and_what_is_left_out_keeps_its_default() {
    let settings: Settings = serde_json::from_str(r#"{ "mass": 2.5 }"#).unwrap();
    assert_eq!(settings, Settings { mass: 2.5, ..Settings::default() });
}

#[test]
fn a_misspelled_setting_is_refused_and_not_left_at_its_default() {
    let reason = serde_json::from_str::<Settings>(r#"{ "mas": 3.5 }"#).expect_err("refused").to_string();
    assert!(reason.contains("mas"), "{reason}");
}
