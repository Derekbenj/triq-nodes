//! A fixed wing: its settings, what it is for whatever moves it, and its state.
use glam::DMat3;
use triq_models::fixed_wing::{self, Deflections, Drag, Lateral, Longitudinal, Settings, State};
use triq_models::{Freedom, Shape};

fn rows(rows: [[f64; 3]; 3]) -> DMat3 {
    DMat3::from_cols_array_2d(&rows).transpose()
}

#[test]
fn the_default_is_rosflights_anaconda() {
    // rosflight_sim/params/anaconda_dynamics.yaml, line by line.
    let settings = Settings::default();
    assert_eq!((settings.mass, settings.air_density), (4.5, 1.2682));
    assert_eq!((settings.wing_area, settings.wing_span, settings.wing_chord), (0.52, 2.08, 0.235));
    assert_eq!(settings.lift, Longitudinal { zero: 0.506, alpha: 5.61, pitch_rate: 7.95, elevator: 0.13 });
    // Its parasitic drag is the yaml's C_D_p, which the reference reads as such; the yaml's C_D_O
    // has the same 0.043. The Oswald factor is the 0.9 the reference writes into its drag.
    assert_eq!(settings.drag, Drag { parasitic: 0.043, oswald_efficiency: 0.9, pitch_rate: 0.0, elevator: 0.0135 });
    assert_eq!(settings.pitch, Longitudinal { zero: 0.135, alpha: -2.74, pitch_rate: -38.21, elevator: -0.99 });
    let lateral = |zero, sideslip, roll_rate, yaw_rate, aileron, rudder| Lateral {
        zero,
        sideslip,
        roll_rate,
        yaw_rate,
        aileron,
        rudder,
    };
    assert_eq!(settings.side, lateral(0.0, -0.98, 0.0, 0.0, 0.075, 0.19));
    assert_eq!(settings.roll, lateral(0.0, -0.13, -0.51, 0.25, 0.17, 0.0024));
    assert_eq!(settings.yaw, lateral(0.0, 0.1301, -0.0364, -0.1541, -0.011, -0.069));
    assert_eq!(settings.propeller_diameter, 0.381);
    assert_eq!(settings.thrust_coefficients, [0.06288743, -0.02704452, -0.31320732]);
    assert_eq!(settings.torque_coefficients, [0.00614891, -0.0106795, -0.011779]);
    assert_eq!(
        (settings.battery_voltage, settings.motor_resistance, settings.no_load_current, settings.motor_constant),
        (24.0, 0.042, 1.5, 0.01705)
    );
    // K_Q is the motor's KV of 560 rpm a volt in SI units: 60 / (2π 560) = 0.017052 N m/A.
    assert!((settings.motor_constant - 60.0 / (2.0 * std::f64::consts::PI * 560.0)).abs() < 1e-5);
    assert_eq!(settings.servo_time_constant, 0.01);
    let most = 40f64.to_radians();
    assert_eq!((settings.max_aileron, settings.max_elevator, settings.max_rudder), (most, most, most));
}

#[test]
fn its_inertia_has_the_books_product_with_the_tensors_sign() {
    // The yaml's Jx, Jy, Jz and Jxz are the book's: Jxz is ∫ x z dm. A point mass m at r adds
    // m (|r|² 1 − r rᵀ) to the inertia tensor, so its x z element is −m x z: the tensor holds −Jxz.
    let blueprint = fixed_wing::blueprint(&Settings::default()).unwrap();
    assert_eq!(blueprint.inertia, rows([[0.24855, 0.0, -0.06], [0.0, 0.3784, 0.0], [-0.06, 0.0, 0.618]]));
}

#[test]
fn it_is_a_free_capsule_along_its_front_that_gravity_pulls() {
    // 1.2 m from end to end and 0.1 m thick: a cylinder of 1.0 m between two half balls.
    let blueprint = fixed_wing::blueprint(&Settings::default()).unwrap();
    assert_eq!(blueprint.check(), Ok(()));
    assert_eq!(blueprint.mass, 4.5);
    assert_eq!(blueprint.freedom, Freedom::Free);
    assert!(!blueprint.weightless);
    assert_eq!(blueprint.shape, Shape::Capsule { half_length: 0.5, radius: 0.1 });
    assert_eq!(blueprint.friction, 0.5);
}

#[test]
fn impossible_settings_are_refused_with_a_reason() {
    let fine = Settings::default();
    let mut nan_roll = fine.roll;
    nan_roll.aileron = f64::NAN;
    let mut infinite_lift = fine.lift;
    infinite_lift.alpha = f64::INFINITY;
    let bad = [
        (Settings { mass: -4.5, ..fine.clone() }, "mass"),
        // Leading minors 0.25, 0.25 · 0.38 − 0.5² < 0: turning about (1, −1, 0) would give energy.
        (Settings { inertia: [[0.25, 0.5, 0.0], [0.5, 0.38, 0.0], [0.0, 0.0, 0.62]], ..fine.clone() }, "inertia"),
        (Settings { air_density: 0.0, ..fine.clone() }, "air_density"),
        (Settings { wing_area: 0.0, ..fine.clone() }, "wing_area"),
        (Settings { wing_span: -2.08, ..fine.clone() }, "wing_span"),
        (Settings { wing_chord: f64::NAN, ..fine.clone() }, "wing_chord"),
        (Settings { stall_angle: 0.0, ..fine.clone() }, "stall_angle"),
        (Settings { stall_sharpness: -1.0, ..fine.clone() }, "stall_sharpness"),
        (Settings { drag: Drag { oswald_efficiency: 0.0, ..fine.drag }, ..fine.clone() }, "oswald_efficiency"),
        (Settings { roll: nan_roll, ..fine.clone() }, "roll"),
        (Settings { lift: infinite_lift, ..fine.clone() }, "lift"),
        (Settings { propeller_diameter: 0.0, ..fine.clone() }, "propeller_diameter"),
        (Settings { thrust_coefficients: [0.06, f64::NAN, -0.3], ..fine.clone() }, "thrust_coefficients"),
        // The motor's speed is a root of a quadratic in it, which C_Q0 of 0 is not.
        (Settings { torque_coefficients: [0.0, -0.01, -0.01], ..fine.clone() }, "torque_coefficients"),
        (Settings { battery_voltage: 0.0, ..fine.clone() }, "battery_voltage"),
        (Settings { motor_resistance: 0.0, ..fine.clone() }, "motor_resistance"),
        (Settings { no_load_current: -1.5, ..fine.clone() }, "no_load_current"),
        (Settings { motor_constant: -0.01705, ..fine.clone() }, "motor_constant"),
        (Settings { max_aileron: 0.0, ..fine.clone() }, "max_aileron"),
        (Settings { max_elevator: -0.1, ..fine.clone() }, "max_elevator"),
        (Settings { max_rudder: f64::INFINITY, ..fine.clone() }, "max_rudder"),
        (Settings { servo_time_constant: 0.0, ..fine.clone() }, "servo_time_constant"),
        (Settings { radius: 0.0, ..fine.clone() }, "radius"),
        (Settings { length: 0.15, ..fine.clone() }, "length"),
    ];
    for (settings, field) in bad {
        let reason = fixed_wing::blueprint(&settings).expect_err(field);
        assert!(reason.contains(field), "{field}: {reason}");
        // A state is made for settings an aircraft can have, and no others.
        assert_eq!(State::new(&settings).map(|_| ()), Err(reason));
    }
}

#[test]
fn a_capsule_as_long_as_it_is_thick_is_a_ball_and_allowed() {
    let ball = Settings { length: 0.2, radius: 0.1, ..Settings::default() };
    let blueprint = fixed_wing::blueprint(&ball).unwrap();
    assert_eq!(blueprint.shape, Shape::Capsule { half_length: 0.0, radius: 0.1 });
}

#[test]
fn a_state_starts_with_its_surfaces_centred() {
    let state = State::new(&Settings::default()).unwrap();
    assert_eq!(state.surfaces, Deflections { aileron: 0.0, elevator: 0.0, rudder: 0.0 });
}

#[test]
fn settings_arrive_as_json_and_what_is_left_out_keeps_its_default() {
    let json = r#"{ "mass": 5.0, "stall_angle": 0.2,
        "roll": { "zero": 0, "sideslip": -0.1, "roll_rate": -0.5, "yaw_rate": 0.2, "aileron": 0.2, "rudder": 0 } }"#;
    let settings: Settings = serde_json::from_str(json).unwrap();
    assert_eq!((settings.mass, settings.stall_angle), (5.0, 0.2));
    assert_eq!(settings.roll.aileron, 0.2);
    assert_eq!(settings.yaw, Settings::default().yaw);
    assert_eq!(settings.wing_span, Settings::default().wing_span);
    assert_eq!(fixed_wing::blueprint(&settings).map(|_| ()), Ok(()));
}

#[test]
fn a_group_of_coefficients_is_given_whole() {
    // Half of a group would take the rest from nowhere that is this aircraft's.
    let reason =
        serde_json::from_str::<Settings>(r#"{ "roll": { "aileron": 0.2 } }"#).expect_err("refused").to_string();
    assert!(reason.contains("missing field"), "{reason}");
}

#[test]
fn a_misspelled_setting_is_refused_and_not_left_at_its_default() {
    let reason = serde_json::from_str::<Settings>(r#"{ "wing_spam": 2.0 }"#).expect_err("refused").to_string();
    assert!(reason.contains("wing_spam"), "{reason}");
    let json = r#"{ "drag": { "parasitic": 0.04, "oswald": 0.8, "pitch_rate": 0, "elevator": 0 } }"#;
    let reason = serde_json::from_str::<Settings>(json).expect_err("refused").to_string();
    assert!(reason.contains("oswald"), "{reason}");
}
