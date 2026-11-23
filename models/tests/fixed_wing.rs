//! A fixed wing: its settings, what it is for whatever moves it, its state, and a step of it:
//! its surfaces following what it is told, and the wrench of the air and its propeller.
use glam::{DMat3, DQuat, DVec3};
use std::f64::consts::FRAC_PI_2;
use triq_models::fixed_wing::{
    self, Command, Deflections, Drag, Lateral, Longitudinal, Settings, State, aerodynamics, propeller,
};
use triq_models::{Actuation, Freedom, Motion, Shape, Wrench};

fn rows(rows: [[f64; 3]; 3]) -> DMat3 {
    DMat3::from_cols_array_2d(&rows).transpose()
}

fn wrench_of(actuation: Actuation) -> Wrench {
    let Actuation::Wrench(wrench) = actuation else { panic!("a fixed wing is pushed: {actuation:?}") };
    wrench
}

/// The wrench of the last of `steps` steps of `dt` on a body moving as `motion` does.
fn hold(state: &mut State, motion: &Motion, command: Option<&Command>, dt: f64, steps: usize) -> Wrench {
    let settings = Settings::default();
    let mut made = Wrench::default();
    for _ in 0..steps {
        made = wrench_of(fixed_wing::step(&settings, state, motion, command, dt));
    }
    made
}

const CENTRED: Deflections = Deflections { aileron: 0.0, elevator: 0.0, rudder: 0.0 };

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
        // Stalled at a right angle or beyond is not stalling at all: the air is from behind.
        (Settings { stall_angle: FRAC_PI_2, ..fine.clone() }, "stall_angle"),
        (Settings { negative_stall_angle: 0.0, ..fine.clone() }, "negative_stall_angle"),
        (Settings { negative_stall_angle: 0.1, ..fine.clone() }, "negative_stall_angle"),
        (Settings { negative_stall_angle: -FRAC_PI_2, ..fine.clone() }, "negative_stall_angle"),
        (Settings { stall_sharpness: -1.0, ..fine.clone() }, "stall_sharpness"),
        (Settings { drag: Drag { parasitic: -0.01, ..fine.drag }, ..fine.clone() }, "parasitic"),
        // The Oswald factor is how near the wing comes to the least drag of making lift: 1 at most.
        (Settings { drag: Drag { oswald_efficiency: 0.0, ..fine.drag }, ..fine.clone() }, "oswald_efficiency"),
        (Settings { drag: Drag { oswald_efficiency: 1.2, ..fine.drag }, ..fine.clone() }, "oswald_efficiency"),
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
        // A surface turned a right angle or more is no surface.
        (Settings { max_aileron: FRAC_PI_2, ..fine.clone() }, "max_aileron"),
        (Settings { max_elevator: 2.0, ..fine.clone() }, "max_elevator"),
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
fn the_edges_of_what_makes_sense_are_allowed() {
    // An elliptic wing's Oswald factor of 1, no parasitic drag, and stall angles and surfaces a
    // hair short of a right angle.
    let fine = Settings::default();
    let edges = Settings {
        drag: Drag { parasitic: 0.0, oswald_efficiency: 1.0, ..fine.drag },
        stall_angle: FRAC_PI_2 - 1e-9,
        negative_stall_angle: -FRAC_PI_2 + 1e-9,
        max_aileron: FRAC_PI_2 - 1e-9,
        ..fine
    };
    assert_eq!(fixed_wing::blueprint(&edges).map(|_| ()), Ok(()));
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

#[test]
fn every_surface_closes_all_but_one_over_e_of_a_change_in_one_time_constant_however_the_time_is_cut() {
    // A first-order lag with τ = 0.01 s, taken exactly: from centred toward its target it is at
    // 1 − 1/e of it after τ, in one step or in a thousand. The rudder too, which the reference
    // moves at once.
    let settings = Settings::default();
    let most = settings.max_aileron;
    let command = Command { aileron: 1.0, elevator: -1.0, rudder: 0.5, throttle: 0.0 };
    let reached = 1.0 - (-1.0_f64).exp();
    for steps in [1, 3, 10, 1000] {
        let mut state = State::new(&settings).unwrap();
        hold(&mut state, &Motion::default(), Some(&command), settings.servo_time_constant / steps as f64, steps);
        let expected = Deflections { aileron: most * reached, elevator: -most * reached, rudder: 0.5 * most * reached };
        let Deflections { aileron, elevator, rudder } = state.surfaces;
        assert!(
            (aileron - expected.aileron).abs() < 1e-12
                && (elevator - expected.elevator).abs() < 1e-12
                && (rudder - expected.rudder).abs() < 1e-12,
            "{steps} steps: {:?} against {expected:?}",
            state.surfaces
        );
    }
}

#[test]
fn a_step_of_no_time_or_less_moves_no_surface() {
    let settings = Settings::default();
    let start = Deflections { aileron: 0.1, elevator: -0.2, rudder: 0.3 };
    let command = Command { aileron: -1.0, elevator: 1.0, rudder: -1.0, throttle: 1.0 };
    for dt in [0.0, -0.01] {
        let mut state = State { surfaces: start };
        fixed_wing::step(&settings, &mut state, &Motion::default(), Some(&command), dt);
        assert_eq!(state.surfaces, start);
    }
}

#[test]
fn a_command_is_held_to_its_range() {
    // Surfaces from −1 to 1 of their most deflection, the throttle from 0 to 1.
    let settings = Settings::default();
    let mut state = State::new(&settings).unwrap();
    let still = Motion::default();
    let past = Command { aileron: 3.0, elevator: -2.0, rudder: 1.5, throttle: 1.5 };
    let made = hold(&mut state, &still, Some(&past), 0.01, 100);
    let most = 40f64.to_radians();
    assert_eq!(state.surfaces, Deflections { aileron: most, elevator: -most, rudder: most });
    assert_eq!(made.force.x, propeller::at(&settings, 1.0, 0.0).thrust);
    let below = Command { throttle: -0.5, ..past };
    assert_eq!(hold(&mut state, &still, Some(&below), 0.01, 1).force.x, 0.0);
}

#[test]
fn hearing_nothing_its_surfaces_centre_and_its_throttle_closes() {
    let settings = Settings::default();
    let flying = Motion { velocity: DVec3::new(20.0, 0.0, 0.0), ..Motion::default() };
    let mut state = State { surfaces: Deflections { aileron: 0.3, elevator: -0.2, rudder: 0.1 } };
    // After a second, a hundred time constants, they are centred to e^(−100) of where they were.
    let made = hold(&mut state, &flying, None, 0.01, 100);
    let Deflections { aileron, elevator, rudder } = state.surfaces;
    assert!(aileron.abs() < 1e-40 && elevator.abs() < 1e-40 && rudder.abs() < 1e-40, "{:?}", state.surfaces);
    let air = aerodynamics::wrench(&settings, flying.velocity, DVec3::ZERO, &CENTRED);
    assert!((made.force - air.force).length() < 1e-9 && (made.torque - air.torque).length() < 1e-9, "{made:?}");
}

#[test]
fn a_command_with_a_part_that_is_not_a_number_is_no_command() {
    let settings = Settings::default();
    let flying = Motion { velocity: DVec3::new(20.0, 0.0, 0.0), ..Motion::default() };
    let start = State { surfaces: Deflections { aileron: 0.3, elevator: -0.2, rudder: 0.1 } };
    let heard_nothing = wrench_of(fixed_wing::step(&settings, &mut start.clone(), &flying, None, 0.005));
    let good = Command { aileron: 0.5, elevator: 0.5, rudder: 0.5, throttle: 0.8 };
    for odd in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for part in 0..4 {
            let mut parts = [good.aileron, good.elevator, good.rudder, good.throttle];
            parts[part] = odd;
            let [aileron, elevator, rudder, throttle] = parts;
            let command = Command { aileron, elevator, rudder, throttle };
            let mut state = start;
            let made = wrench_of(fixed_wing::step(&settings, &mut state, &flying, Some(&command), 0.005));
            assert_eq!(made, heard_nothing, "{command:?}");
        }
    }
}

#[test]
fn standing_still_at_full_throttle_it_pushes_along_its_front_and_its_propeller_rolls_it_left() {
    // 53.18 N and 1.981 N m, from the propeller's tests. The propeller turns clockwise seen from
    // behind, about the front; the air holds it back, and the motor that keeps it turning pushes
    // the aircraft the other way, rolling it left: the reference's −Q about the front.
    let settings = Settings::default();
    let mut state = State::new(&settings).unwrap();
    let full = Command { throttle: 1.0, ..Command::default() };
    let made = hold(&mut state, &Motion::default(), Some(&full), 0.01, 1);
    assert!((made.force - DVec3::new(53.18, 0.0, 0.0)).length() < 0.005, "{}", made.force);
    assert!((made.torque - DVec3::new(-1.981, 0.0, 0.0)).length() < 5e-4, "{}", made.torque);
}

#[test]
fn in_flight_its_wrench_is_the_airs_and_its_propellers_with_the_air_along_its_shaft() {
    // Turned and pitched, going through the air at (15, 1, 8) along its own axes: α = 28°, and
    // the air comes at its propeller at 15 m/s, not the 17 m/s of its airspeed.
    let settings = Settings::default();
    let attitude = DQuat::from_rotation_z(1.0) * DQuat::from_rotation_y(0.3) * DQuat::from_rotation_x(-0.2);
    let air = DVec3::new(15.0, 1.0, 8.0);
    let rates = DVec3::new(0.2, -0.1, 0.3);
    let motion = Motion { velocity: attitude * air, attitude, rates, ..Motion::default() };
    let command = Command { aileron: 0.2, elevator: -0.3, rudder: 0.1, throttle: 0.9 };
    let mut state = State::new(&settings).unwrap();
    let made = wrench_of(fixed_wing::step(&settings, &mut state, &motion, Some(&command), 0.004));
    let pushed = propeller::at(&settings, 0.9, 15.0);
    let of_air = aerodynamics::wrench(&settings, air, rates, &state.surfaces);
    let expected = Wrench {
        force: of_air.force + DVec3::new(pushed.thrust, 0.0, 0.0),
        torque: of_air.torque - DVec3::new(pushed.torque, 0.0, 0.0),
    };
    assert!(pushed.thrust > 1.0 && state.surfaces != CENTRED);
    assert!(
        (made.force - expected.force).length() < 1e-9 && (made.torque - expected.torque).length() < 1e-9,
        "{made:?} against {expected:?}"
    );
}

#[test]
fn going_backward_under_power_its_propeller_meets_the_air_from_behind() {
    // Tail first at 10 m/s at full throttle: the air comes along the shaft at −10 m/s, and the
    // propeller pushes 47.01 N, not the 49.57 N it would with the air from ahead.
    let settings = Settings::default();
    let backward = Motion { velocity: DVec3::new(-10.0, 0.0, 0.0), ..Motion::default() };
    let full = Command { throttle: 1.0, ..Command::default() };
    let made =
        wrench_of(fixed_wing::step(&settings, &mut State::new(&settings).unwrap(), &backward, Some(&full), 0.01));
    let of_air = aerodynamics::wrench(&settings, backward.velocity, DVec3::ZERO, &CENTRED);
    let thrust = made.force.x - of_air.force.x;
    assert!((thrust - propeller::at(&settings, 1.0, -10.0).thrust).abs() < 1e-9, "{thrust}");
    assert!((thrust - 47.01).abs() < 0.005, "{thrust}");
}

#[test]
fn nothing_it_meets_makes_a_wrench_or_a_surface_that_is_not_a_number() {
    let settings = Settings::default();
    let mut state = State::new(&settings).unwrap();
    let mut random = Random(11);
    let odd = [f64::NAN, f64::INFINITY, -2.0, 3.0, 0.0];
    for index in 0..20_000 {
        let attitude =
            DQuat::from_xyzw(random.within(1.0), random.within(1.0), random.within(1.0), random.within(1.0) + 1e-3)
                .normalize();
        let mut velocity = DVec3::new(random.within(80.0), random.within(80.0), random.within(80.0));
        if index % 5 == 0 {
            velocity = DVec3::ZERO;
        }
        let rates = DVec3::new(random.within(30.0), random.within(30.0), random.within(30.0));
        let motion = Motion { velocity, attitude, rates, ..Motion::default() };
        let mut parts = [random.within(1.5), random.within(1.5), random.within(1.5), random.within(1.5)];
        if index % 3 == 0 {
            parts[index % 4] = odd[index % odd.len()];
        }
        let [aileron, elevator, rudder, throttle] = parts;
        let command = (index % 7 != 0).then_some(Command { aileron, elevator, rudder, throttle });
        let dt = [0.0025, 0.0, -0.01, 1e9][index % 4];
        let made = wrench_of(fixed_wing::step(&settings, &mut state, &motion, command.as_ref(), dt));
        let Deflections { aileron, elevator, rudder } = state.surfaces;
        assert!(made.force.is_finite() && made.torque.is_finite(), "{motion:?} {command:?}: {made:?}");
        assert!(aileron.is_finite() && elevator.is_finite() && rudder.is_finite(), "{:?}", state.surfaces);
    }
}

/// SplitMix64: numbers that look random and are the same every run.
struct Random(u64);

impl Random {
    /// Evenly between −`size` and `size`.
    fn within(&mut self, size: f64) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        let unit = (z >> 11) as f64 / (1u64 << 53) as f64;
        size * (2.0 * unit - 1.0)
    }
}
