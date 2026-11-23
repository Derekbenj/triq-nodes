//! A multirotor: its rotors pushed by a wrench, by throttles or by both, and the drag of the air,
//! on a body held still and on the free rigid body.
use glam::{DMat3, DQuat, DVec3};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI};
use triq_models::multirotor::{self, Command, Rotor, Settings, State};
use triq_models::{Actuation, Freedom, Motion, Shape, Wrench, rigid};

const G: f64 = 9.81;
const DT: f64 = 0.0025;

fn wrench_of(actuation: Actuation) -> Wrench {
    let Actuation::Wrench(wrench) = actuation else { panic!("a multirotor is pushed: {actuation:?}") };
    wrench
}

/// What the rotors make after `seconds` of `command` on a body held as `motion` is, from `state`.
fn settle(settings: &Settings, state: &mut State, motion: &Motion, command: &Command, seconds: f64) -> Wrench {
    let steps = (seconds / DT).round() as usize;
    let mut made = Wrench::default();
    for _ in 0..steps {
        made = wrench_of(multirotor::step(settings, state, motion, command, DT));
    }
    made
}

/// Flown by the free body, from `state`.
fn fly(
    settings: &Settings,
    state: &mut State,
    start: Motion,
    command: &Command,
    gravity: DVec3,
    steps: usize,
) -> Motion {
    let blueprint = multirotor::blueprint(settings).unwrap();
    (0..steps).fold(start, |motion, _| {
        let pushed = wrench_of(multirotor::step(settings, state, &motion, command, DT));
        rigid::step(blueprint.mass, blueprint.inertia, &motion, &pushed, gravity, DT)
    })
}

fn throttles(throttles: &[f64]) -> Command<'_> {
    Command { wrench: None, rotors: Some(throttles) }
}

fn asking(force: DVec3, torque: DVec3) -> Command<'static> {
    Command { wrench: Some(Wrench { force, torque }), rotors: None }
}

fn weight(settings: &Settings) -> f64 {
    settings.mass * G
}

/// The most thrust one rotor makes: at a throttle of 1.
fn most(settings: &Settings) -> f64 {
    settings.thrust_constant * settings.top_speed.powi(2)
}

#[test]
fn its_rotor_constants_are_the_references_motor_at_full_throttle_in_still_air() {
    // From rosflight_sim's multirotor_dynamics.yaml.
    let (rho, diameter, ct_0, cq_0): (f64, f64, f64, f64) = (1.225, 0.381, 0.08729101, 0.00428594);
    let (volts, ohms, no_load_amps, kq): (f64, f64, f64, f64) = (24.0, 0.042, 1.5, 0.028937);
    // In still air the advance ratio is 0, so C_T = CT_0 and C_Q = CQ_0, and with
    // multirotor_forces_and_moments.cpp a rotor at ω makes
    //   thrust C_T ρ D⁴ ω² / (2π)²  and torque C_Q ρ D⁵ ω² / (2π)².
    let two_pi_squared = (2.0 * PI).powi(2);
    let thrust_constant = ct_0 * rho * diameter.powi(4) / two_pi_squared;
    let torque_constant = cq_0 * rho * diameter.powi(5) / two_pi_squared;
    // Its motor at full throttle turns at the speed where the propeller's torque meets the
    // motor's: a ω² + b ω + c = 0, with a = k_Q, b = K_Q² / R and c = K_Q I₀ − K_Q V / R.
    let (a, b, c) = (torque_constant, kq * kq / ohms, kq * no_load_amps - kq * volts / ohms);
    let top_speed = (-b + (b * b - 4.0 * a * c).sqrt()) / (2.0 * a);
    let settings = Settings::default();
    for (name, got, expected) in [
        ("thrust", settings.thrust_constant, thrust_constant),
        ("torque", settings.torque_constant, torque_constant),
        ("top speed", settings.top_speed, top_speed),
    ] {
        assert!((got / expected - 1.0).abs() < 1e-12, "{name}: {got} against {expected}");
    }
    // About 794 rad/s and 36 N a rotor: the four lift about 4.2 times its weight.
    assert!((top_speed - 793.49).abs() < 0.01, "{top_speed}");
    assert!((4.0 * most(&settings) / weight(&settings) - 4.19).abs() < 0.01);
}

#[test]
fn the_default_is_the_references_x_quad() {
    let settings = Settings::default();
    assert_eq!((settings.mass, settings.inertia), (3.5, [[0.08, 0.0, 0.0], [0.0, 0.08, 0.0], [0.0, 0.0, 0.12]]));
    // Arms of 0.25 m at 45°, 135°, 225° and 315° from the front toward the right, turning
    // counter-clockwise, clockwise, counter-clockwise and clockwise seen from above.
    let arms: Vec<(f64, f64, f64)> = settings
        .rotors
        .iter()
        .map(|Rotor { position: [x, y, z], spin }| {
            assert_eq!(*z, 0.0);
            (x.hypot(*y), y.atan2(*x).to_degrees().rem_euclid(360.0), *spin)
        })
        .collect();
    for ((length, angle, spin), (expected_angle, expected_spin)) in
        arms.into_iter().zip([(45.0, -1.0), (135.0, 1.0), (225.0, -1.0), (315.0, 1.0)])
    {
        assert!((length - 0.25).abs() < 1e-15 && (angle - expected_angle).abs() < 1e-12, "{length} m at {angle}°");
        assert_eq!(spin, expected_spin);
    }
}

#[test]
fn it_is_a_free_box_that_gravity_pulls() {
    let blueprint = multirotor::blueprint(&Settings::default()).unwrap();
    assert_eq!(blueprint.check(), Ok(()));
    assert_eq!(blueprint.freedom, Freedom::Free);
    assert!(!blueprint.weightless);
    assert_eq!(blueprint.mass, 3.5);
    assert_eq!(blueprint.inertia, DMat3::from_diagonal(DVec3::new(0.08, 0.08, 0.12)));
    assert_eq!(blueprint.shape, Shape::Box { half: DVec3::new(0.37, 0.37, 0.1) });
}

#[test]
fn impossible_settings_are_refused_with_a_reason() {
    let fine = Settings::default();
    let in_a_line = [0.3, 0.1, -0.1, -0.3].iter().zip([-1.0, 1.0, -1.0, 1.0]);
    let bad = [
        (Settings { rotors: Vec::new(), ..fine.clone() }, "rotor"),
        (Settings { mass: -3.5, ..fine.clone() }, "mass"),
        (Settings { inertia: [[1.0, 2.0, 0.0], [2.0, 1.0, 0.0], [0.0, 0.0, 1.0]], ..fine.clone() }, "inertia"),
        (Settings { rotors: vec![Rotor { spin: 0.5, ..fine.rotors[0] }; 4], ..fine.clone() }, "spin"),
        (
            Settings {
                rotors: in_a_line.map(|(&x, spin)| Rotor { position: [x, 0.0, 0.0], spin }).collect(),
                ..fine.clone()
            },
            "roll",
        ),
        (Settings { thrust_constant: 0.0, ..fine.clone() }, "thrust_constant"),
        (Settings { torque_constant: -1e-6, ..fine.clone() }, "torque_constant"),
        (Settings { top_speed: 0.0, ..fine.clone() }, "top_speed"),
        (Settings { time_constant: 0.0, ..fine.clone() }, "time_constant"),
        (Settings { air_density: -1.0, ..fine.clone() }, "air_density"),
        (Settings { drag_coefficient: -1.0, ..fine.clone() }, "drag_coefficient"),
        (Settings { area: -0.04, ..fine.clone() }, "area"),
        (Settings { induced_drag: -0.05, ..fine.clone() }, "induced_drag"),
        (Settings { size: [0.74, 0.74, 0.0], ..fine.clone() }, "height"),
        (
            Settings { rotors: vec![Rotor { position: [f64::NAN, 0.0, 0.0], ..fine.rotors[0] }; 4], ..fine.clone() },
            "position",
        ),
        (
            Settings {
                rotors: vec![Rotor { position: [0.2, f64::INFINITY, 0.0], ..fine.rotors[0] }; 4],
                ..fine.clone()
            },
            "position",
        ),
    ];
    for (settings, field) in bad {
        let reason = multirotor::blueprint(&settings).expect_err(field);
        assert!(reason.contains(field), "{field}: {reason}");
        // A state is made for settings a body can have, and no others.
        assert_eq!(State::new(&settings).map(|_| ()), Err(reason));
    }
}

#[test]
fn a_state_starts_with_every_one_of_its_rotors_stopped() {
    assert_eq!(State::new(&Settings::default()).unwrap().speeds, [0.0; 4]);
    // Two rotors at each place of the quad, one above the other.
    let doubled = Settings { rotors: Settings::default().rotors.repeat(2), ..Settings::default() };
    assert_eq!(State::new(&doubled).unwrap().speeds, [0.0; 8]);
}

#[test]
fn settings_read_back_from_the_json_they_are_shown_as_are_the_same() {
    // A runtime shows a node's settings as JSON, and a tool sends them back as it read them. A
    // number that came back one step of rounding away would count as a change, and a body made
    // again for it. The workspace asks serde_json for numbers that survive the round trip.
    let settings = Settings::default();
    let shown = serde_json::to_string(&settings).unwrap();
    let read_back: Settings = serde_json::from_str(&shown).unwrap();
    assert_eq!(read_back, settings, "{shown}");
}

#[test]
fn settings_arrive_as_json_and_what_is_left_out_keeps_its_default() {
    let json = r#"{ "mass": 2.0, "rotors": [
        { "position": [0.2, 0.2, 0], "spin": -1 }, { "position": [-0.2, 0.2, 0], "spin": 1 },
        { "position": [-0.2, -0.2, 0], "spin": -1 }, { "position": [0.2, -0.2, 0], "spin": 1 } ] }"#;
    let settings: Settings = serde_json::from_str(json).unwrap();
    assert_eq!(settings.mass, 2.0);
    assert_eq!(settings.rotors[1], Rotor { position: [-0.2, 0.2, 0.0], spin: 1.0 });
    assert_eq!(settings.thrust_constant, Settings::default().thrust_constant);
    assert_eq!(multirotor::blueprint(&settings).map(|_| ()), Ok(()));
}

#[test]
fn equal_throttles_make_no_torque_and_a_throttle_of_one_half_a_quarter_of_the_most_thrust() {
    // Thrust goes with speed squared, and speed with throttle: half the throttle is a quarter.
    let settings = Settings::default();
    let mut state = State::new(&settings).unwrap();
    let made = settle(&settings, &mut state, &Motion::default(), &throttles(&[0.5; 4]), 1.0);
    assert!(made.torque.length() < 1e-12, "{}", made.torque);
    assert!((made.force - DVec3::new(0.0, 0.0, -most(&settings))).length() < 1e-9, "{}", made.force);
}

#[test]
fn raising_the_front_right_rotor_rolls_it_left_pitches_it_up_and_turns_it_right() {
    // Rotor 0 is a from the middle forward and to the right, a = 0.25/√2, and turns
    // counter-clockwise seen from above. At throttle 0.6 against the others' 0.5 it makes
    // 0.36 − 0.25 = 0.11 of the most thrust more than they do, and 0.11 k_Q ω_max² more torque.
    let settings = Settings::default();
    let mut state = State::new(&settings).unwrap();
    let made = settle(&settings, &mut state, &Motion::default(), &throttles(&[0.6, 0.5, 0.5, 0.5]), 1.0);
    let (a, more) = (0.25 * FRAC_1_SQRT_2, 0.11 * most(&settings));
    let turning = 0.11 * settings.torque_constant * settings.top_speed.powi(2);
    let expected = DVec3::new(-a * more, a * more, turning);
    assert!((made.torque - expected).length() < 1e-9, "{} against {expected}", made.torque);
}

#[test]
fn asked_for_its_weight_upward_it_settles_on_exactly_that_and_no_torque() {
    let settings = Settings::default();
    let mut state = State::new(&settings).unwrap();
    let hover = asking(DVec3::new(0.0, 0.0, -weight(&settings)), DVec3::ZERO);
    let made = settle(&settings, &mut state, &Motion::default(), &hover, 1.0);
    assert!((made.force.z / -weight(&settings) - 1.0).abs() < 1e-12, "{}", made.force);
    assert!(made.force.truncate().length() < 1e-12 && made.torque.length() < 1e-12, "{made:?}");
}

#[test]
fn from_stopped_its_rotors_reach_all_but_one_over_e_of_their_speed_in_one_time_constant() {
    // So the thrust is (1 − 1/e)² of what it was asked.
    let settings = Settings::default();
    let mut state = State::new(&settings).unwrap();
    let hover = asking(DVec3::new(0.0, 0.0, -weight(&settings)), DVec3::ZERO);
    let made = settle(&settings, &mut state, &Motion::default(), &hover, settings.time_constant);
    let expected = weight(&settings) * (1.0 - (-1.0_f64).exp()).powi(2);
    assert!((-made.force.z / expected - 1.0).abs() < 1e-9, "{} against {expected}", -made.force.z);
}

#[test]
fn hearing_nothing_its_rotors_spin_down() {
    let settings = Settings::default();
    let mut state = State::new(&settings).unwrap();
    let hover = asking(DVec3::new(0.0, 0.0, -weight(&settings)), DVec3::ZERO);
    settle(&settings, &mut state, &Motion::default(), &hover, 1.0);
    // After one time constant they are at 1/e of their speed, and the thrust at 1/e².
    let made = settle(&settings, &mut state, &Motion::default(), &Command::default(), settings.time_constant);
    assert!((-made.force.z / (weight(&settings) * (-2.0_f64).exp()) - 1.0).abs() < 1e-9, "{}", made.force);
    settle(&settings, &mut state, &Motion::default(), &Command::default(), 2.0);
    assert!(state.speeds.iter().all(|speed| *speed < 1e-12), "{:?}", state.speeds);
}

#[test]
fn a_roll_torque_spins_the_free_body_up_at_torque_over_inertia() {
    // About its front only, with nothing gyroscopic: after t it rolls at τ t / I_xx = 0.5 · 0.5 / 0.08.
    let settings = Settings::default();
    let mut state = State::new(&settings).unwrap();
    let rolling = asking(DVec3::new(0.0, 0.0, -weight(&settings)), DVec3::new(0.5, 0.0, 0.0));
    settle(&settings, &mut state, &Motion::default(), &rolling, 1.0);
    let end = fly(&settings, &mut state, Motion::default(), &rolling, DVec3::new(0.0, 0.0, G), 200);
    assert!((end.rates - DVec3::new(3.125, 0.0, 0.0)).length() < 1e-9, "{}", end.rates);
}

#[test]
fn with_its_rotors_stopped_it_falls_to_the_speed_where_drag_carries_its_weight() {
    // ½ ρ C_d A v² = m g: v = √(2 m g / (ρ C_d A)) = √(2 · 3.5 · 9.81 / (1.225 · 2.05 · 0.04)) ≈ 26.1 m/s.
    let settings = Settings::default();
    let terminal = (2.0 * weight(&settings) / (1.225 * 2.05 * 0.04)).sqrt();
    let end = fly(
        &settings,
        &mut State::new(&settings).unwrap(),
        Motion::default(),
        &Command::default(),
        DVec3::new(0.0, 0.0, G),
        24_000,
    );
    assert!((end.velocity - DVec3::new(0.0, 0.0, terminal)).length() < 1e-6, "{} against {terminal}", end.velocity);
}

#[test]
fn moving_through_the_air_the_body_is_held_back_and_the_rotors_too_across_their_discs() {
    // Hovering and going 2 m/s: the body's drag is ½ · 1.225 · 2.05 · 0.04 · 2 · 2 = 0.2009 N,
    // and across the discs the rotors' is m g · 0.05 · 2 = 3.4335 N. Faced east while going
    // north, the air comes from its left, along its own axes.
    let settings = Settings::default();
    let hover = asking(DVec3::new(0.0, 0.0, -weight(&settings)), DVec3::ZERO);
    let (body, rotors) = (0.5 * 1.225 * 2.05 * 0.04 * 4.0, weight(&settings) * 0.05 * 2.0);
    let north = Motion { velocity: DVec3::new(2.0, 0.0, 0.0), ..Motion::default() };
    let made = settle(&settings, &mut State::new(&settings).unwrap(), &north, &hover, 1.0);
    let expected = DVec3::new(-(body + rotors), 0.0, -weight(&settings));
    assert!((made.force - expected).length() < 1e-9, "{} against {expected}", made.force);
    let faced_east = Motion { attitude: DQuat::from_rotation_z(FRAC_PI_2), ..north };
    let made = settle(&settings, &mut State::new(&settings).unwrap(), &faced_east, &hover, 1.0);
    let expected = DVec3::new(0.0, body + rotors, -weight(&settings));
    assert!((made.force - expected).length() < 1e-9, "{} against {expected}", made.force);
    // Going down at 3 m/s, along the rotors' axis: the body alone is held back, by 0.4520 N.
    let down = Motion { velocity: DVec3::new(0.0, 0.0, 3.0), ..Motion::default() };
    let made = settle(&settings, &mut State::new(&settings).unwrap(), &down, &hover, 1.0);
    let expected = DVec3::new(0.0, 0.0, -weight(&settings) - 0.5 * 1.225 * 2.05 * 0.04 * 9.0);
    assert!((made.force - expected).length() < 1e-9, "{} against {expected}", made.force);
}

#[test]
fn throttles_and_a_wrench_together_make_the_throttles_thrust_and_the_wrench_on_top() {
    let settings = Settings::default();
    let both = Command {
        wrench: Some(Wrench { force: DVec3::new(0.0, 0.0, -5.0), torque: DVec3::new(0.2, -0.1, 0.05) }),
        rotors: Some(&[0.5; 4]),
    };
    let made = settle(&settings, &mut State::new(&settings).unwrap(), &Motion::default(), &both, 1.0);
    let expected = Wrench { force: DVec3::new(0.0, 0.0, -most(&settings) - 5.0), torque: DVec3::new(0.2, -0.1, 0.05) };
    assert!(
        (made.force - expected.force).length() < 1e-9 && (made.torque - expected.torque).length() < 1e-9,
        "{made:?}"
    );
}

#[test]
fn a_throttle_is_held_from_0_to_1_and_a_rotor_without_one_stops() {
    let settings = Settings::default();
    let mut state = State::new(&settings).unwrap();
    settle(&settings, &mut state, &Motion::default(), &throttles(&[1.5, -0.5, 1.0]), 1.0);
    let top = settings.top_speed;
    let expected = [top, 0.0, top, 0.0];
    assert!(
        state.speeds.iter().zip(expected).all(|(speed, expected)| (speed - expected).abs() < 1e-9),
        "{:?}",
        state.speeds
    );
}

#[test]
fn a_step_of_no_time_leaves_every_rotor_as_it_was() {
    let settings = Settings::default();
    let mut state = State::new(&settings).unwrap();
    state.speeds = vec![300.0, 310.0, 320.0, 330.0];
    multirotor::step(&settings, &mut state, &Motion::default(), &throttles(&[1.0; 4]), 0.0);
    assert_eq!(state.speeds, [300.0, 310.0, 320.0, 330.0]);
}

#[test]
fn moving_across_two_of_its_axes_the_body_is_held_back_along_its_motion() {
    // Going (2, 2, 0) m/s: the body's drag is ½ ρ C_d A |v| v, 0.050225 · 2√2 · 2 = 0.2841 N on
    // each axis, and the rotors' m g · 0.05 · 2 = 3.4335 N on each.
    let settings = Settings::default();
    let hover = asking(DVec3::new(0.0, 0.0, -weight(&settings)), DVec3::ZERO);
    let across = Motion { velocity: DVec3::new(2.0, 2.0, 0.0), ..Motion::default() };
    let made = settle(&settings, &mut State::new(&settings).unwrap(), &across, &hover, 1.0);
    let held = 0.5 * 1.225 * 2.05 * 0.04 * 8.0_f64.sqrt() * 2.0 + weight(&settings) * 0.05 * 2.0;
    let expected = DVec3::new(-held, -held, -weight(&settings));
    assert!((made.force - expected).length() < 1e-9, "{} against {expected}", made.force);
}

#[test]
fn the_rotors_drag_comes_with_the_thrust_they_make_not_the_thrust_asked() {
    // One time constant after starting from stopped, the rotors make (1 − 1/e)² of the weight
    // asked of them, and are held back going 2 m/s with that times 0.05 · 2.
    let settings = Settings::default();
    let hover = asking(DVec3::new(0.0, 0.0, -weight(&settings)), DVec3::ZERO);
    let north = Motion { velocity: DVec3::new(2.0, 0.0, 0.0), ..Motion::default() };
    let made = settle(&settings, &mut State::new(&settings).unwrap(), &north, &hover, settings.time_constant);
    let thrust = weight(&settings) * (1.0 - (-1.0_f64).exp()).powi(2);
    let expected = DVec3::new(-(0.5 * 1.225 * 2.05 * 0.04 * 4.0 + thrust * 0.05 * 2.0), 0.0, -thrust);
    assert!((made.force - expected).length() < 1e-9, "{} against {expected}", made.force);
}

#[test]
fn a_throttle_that_is_not_a_number_is_0() {
    let settings = Settings::default();
    let mut state = State::new(&settings).unwrap();
    settle(
        &settings,
        &mut state,
        &Motion::default(),
        &throttles(&[f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 0.5]),
        1.0,
    );
    let expected = [0.0, 0.0, 0.0, 0.5 * settings.top_speed];
    assert!(
        state.speeds.iter().zip(expected).all(|(speed, expected)| (speed - expected).abs() < 1e-9),
        "{:?}",
        state.speeds
    );
}

#[test]
fn a_wrench_with_a_part_that_is_not_a_number_is_no_wrench_and_the_throttles_still_count() {
    let settings = Settings::default();
    let mut state = State::new(&settings).unwrap();
    let bad = Wrench { force: DVec3::new(0.0, 0.0, f64::NAN), torque: DVec3::new(0.2, 0.0, 0.0) };
    let made =
        settle(&settings, &mut state, &Motion::default(), &Command { wrench: Some(bad), rotors: Some(&[0.5; 4]) }, 1.0);
    assert!((made.force.z + most(&settings)).abs() < 1e-9 && made.torque.length() < 1e-9, "{made:?}");
}

#[test]
fn nothing_that_is_not_a_number_reaches_its_rotors_or_the_wrench_it_makes() {
    let settings = Settings::default();
    let mut state = State::new(&settings).unwrap();
    let odd = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1e300, 1e300];
    let moving = Motion { velocity: DVec3::new(3.0, -1.0, 2.0), ..Motion::default() };
    for (index, value) in odd.iter().cycle().take(200).enumerate() {
        let mut parts = [0.0, 0.0, -30.0, 0.1, -0.2, 0.05];
        parts[index % 6] = *value;
        let wrench = Wrench { force: DVec3::from_slice(&parts[..3]), torque: DVec3::from_slice(&parts[3..]) };
        let throttles = [*value, 0.5, odd[(index + 1) % odd.len()], 1.0];
        let command = Command { wrench: Some(wrench), rotors: Some(&throttles) };
        let made = wrench_of(multirotor::step(&settings, &mut state, &moving, &command, DT));
        assert!(state.speeds.iter().all(|speed| speed.is_finite()), "{:?}", state.speeds);
        assert!(made.force.is_finite() && made.torque.is_finite(), "{made:?}");
    }
}

#[test]
fn a_misspelled_setting_is_refused_and_not_left_at_its_default() {
    let reason = serde_json::from_str::<Settings>(r#"{ "mas": 3.5 }"#).expect_err("refused").to_string();
    assert!(reason.contains("mas"), "{reason}");
}

#[test]
fn a_rotor_with_a_misspelled_field_is_refused() {
    let json = r#"{ "position": [0.2, 0.2, 0], "spin": -1, "spinn": 1 }"#;
    let reason = serde_json::from_str::<Rotor>(json).expect_err("refused").to_string();
    assert!(reason.contains("spinn"), "{reason}");
}
