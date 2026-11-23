//! A body that moves at the velocity it is told, whatever forces say.
use glam::DVec3;
use triq_models::single_integrator::{self, Command, Settings};
use triq_models::{Actuation, Freedom, Shape};

#[test]
fn it_asks_to_move_at_exactly_what_it_is_told() {
    let command = Command { linear: DVec3::new(1.5, -0.25, 0.5), angular: DVec3::new(0.0, 0.1, -0.3) };
    let asked = single_integrator::drive(Some(&command));
    assert_eq!(asked, Actuation::Velocity { linear: command.linear, angular: command.angular });
}

#[test]
fn hearing_nothing_it_stands_still() {
    assert_eq!(single_integrator::drive(None), Actuation::Velocity { linear: DVec3::ZERO, angular: DVec3::ZERO });
}

#[test]
fn a_command_with_a_part_that_is_not_a_number_is_no_command() {
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for command in [
            Command { linear: DVec3::new(1.0, bad, 0.0), angular: DVec3::ZERO },
            Command { linear: DVec3::X, angular: DVec3::new(0.0, 0.0, bad) },
        ] {
            assert_eq!(single_integrator::drive(Some(&command)), single_integrator::drive(None), "{command:?}");
        }
    }
}

#[test]
fn moved_at_what_it_asks_it_is_where_it_started_plus_velocity_times_time() {
    // Steps of an eighth of a second and velocities in quarters: every sum is exact in binary.
    let command = Command { linear: DVec3::new(1.5, -0.25, 0.5), angular: DVec3::ZERO };
    let start = DVec3::new(10.0, -4.0, 2.0);
    let mut position = start;
    for _ in 0..16 {
        let Actuation::Velocity { linear, .. } = single_integrator::drive(Some(&command)) else {
            panic!("a single integrator's velocity is imposed")
        };
        position += linear * 0.125;
    }
    assert_eq!(position, start + command.linear * 2.0);
}

#[test]
fn it_is_a_small_weightless_ball_whose_velocity_is_imposed() {
    let blueprint = single_integrator::blueprint(&Settings::default()).unwrap();
    assert_eq!(blueprint.freedom, Freedom::Imposed);
    assert!(blueprint.weightless);
    let Shape::Ball { radius } = blueprint.shape else { panic!("{:?}", blueprint.shape) };
    assert_eq!(radius, Settings::default().radius);
    assert!(radius > 0.0 && radius <= 0.5, "{radius}");
    assert_eq!(blueprint.check(), Ok(()));
}

#[test]
fn a_ball_of_no_size_is_refused() {
    for radius in [0.0, -0.1] {
        let reason = single_integrator::blueprint(&Settings { radius }).expect_err("refused");
        assert!(reason.contains("radius"), "{reason}");
    }
}

#[test]
fn settings_arrive_as_json() {
    let settings: Settings = serde_json::from_str(r#"{ "radius": 0.25 }"#).unwrap();
    assert_eq!(settings.radius, 0.25);
    let settings: Settings = serde_json::from_str("{}").unwrap();
    assert_eq!(settings, Settings::default());
}

#[test]
fn a_misspelled_setting_is_refused_and_not_left_at_its_default() {
    let reason = serde_json::from_str::<Settings>(r#"{ "raduis": 0.2 }"#).expect_err("refused").to_string();
    assert!(reason.contains("raduis"), "{reason}");
}
