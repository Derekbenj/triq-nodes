//! A body held to the ground and driven by the forces of its tyres alone.
use glam::{DQuat, DVec3};
use std::f64::consts::{FRAC_PI_2, PI};
use triq_models::unicycle::{self, Command, Settings};
use triq_models::{Actuation, Freedom, Motion, Shape, Wrench, rigid};

/// 10 kg; its tyres push forward with up to 5 m/s² and sideways with up to 6 m/s².
fn settings() -> Settings {
    Settings {
        mass: 10.0,
        yaw_inertia: 0.5,
        grip_forward: 5.0,
        grip_sideways: 6.0,
        speed_time: 0.5,
        turn_time: 0.2,
        size: [0.6, 0.4, 0.3],
    }
}

fn wrench(actuation: Actuation) -> Wrench {
    let Actuation::Wrench(wrench) = actuation else { panic!("a unicycle is pushed: {actuation:?}") };
    wrench
}

fn asked(settings: &Settings, motion: &Motion, command: Option<&Command>, dt: f64) -> Wrench {
    wrench(unicycle::drive(settings, motion, command, dt))
}

/// Facing north and going `forward` along its own front and `sideways` to its own right,
/// turning at `yaw_rate`.
fn going(forward: f64, sideways: f64, yaw_rate: f64) -> Motion {
    Motion { velocity: DVec3::new(forward, sideways, 0.0), rates: DVec3::new(0.0, 0.0, yaw_rate), ..Motion::default() }
}

/// Along its own front and its own right, and how far its path is from where it points.
fn along(motion: &Motion) -> (f64, f64, f64) {
    let own = motion.attitude.inverse() * motion.velocity;
    (own.x, own.y, own.y.atan2(own.x))
}

/// Flown by the free body, which nothing pulls down: the ground holds it up.
fn fly(
    settings: &Settings,
    start: Motion,
    command: &Command,
    dt: f64,
    steps: usize,
    mut each: impl FnMut(&Motion),
) -> Motion {
    let blueprint = unicycle::blueprint(settings).unwrap();
    (0..steps).fold(start, |motion, _| {
        let pushed = asked(settings, &motion, Some(command), dt);
        let next = rigid::step(blueprint.mass, blueprint.inertia, &motion, &pushed, DVec3::ZERO, dt);
        each(&next);
        next
    })
}

/// What is left of a gap closed over `dt` with time constant `time`: 1 − e^(−dt / time) of it
/// is gone.
fn closed(dt: f64, time: f64) -> f64 {
    1.0 - (-dt / time).exp()
}

#[test]
fn at_rest_told_to_go_it_pushes_toward_the_speed_as_hard_as_its_grip_allows() {
    // Held over the step, m · speed · (1 − e^(−dt/τ)) / dt closes the share of the gap that its
    // speed time says: 10 · 2 · (1 − e^(−0.02)) / 0.01 = 39.6 N, within its grip of 10 · 5 = 50
    // N. 10 m/s would need 198 N, and gets the 50.
    let start = closed(0.01, 0.5) / 0.01;
    for (speed, push) in [(2.0, 10.0 * 2.0 * start), (10.0, 50.0), (-10.0, -50.0)] {
        let pushed = asked(&settings(), &going(0.0, 0.0, 0.0), Some(&Command { speed, turn_rate: 0.0 }), 0.01);
        assert!((pushed.force - DVec3::new(push, 0.0, 0.0)).length() < 1e-12, "at {speed} m/s: {}", pushed.force);
        assert_eq!(pushed.torque, DVec3::ZERO);
    }
    // A step of no time is the law it is a step of: m · speed / speed_time = 40 N.
    let pushed = asked(&settings(), &going(0.0, 0.0, 0.0), Some(&Command { speed: 2.0, turn_rate: 0.0 }), 0.0);
    assert!((pushed.force.x - 40.0).abs() < 1e-12, "{}", pushed.force);
}

#[test]
fn cornering_it_needs_its_mass_times_speed_times_turn_rate_and_gets_no_more_than_its_grip() {
    // m · r · u: at 2 m/s turning at 0.5 rad/s that is 10 N. At 10 m/s turning at 1 rad/s it
    // would be 100 N, more than the 10 · 6 = 60 N its tyres hold sideways.
    let command = |turn_rate| Command { speed: 0.0, turn_rate };
    let pushed = asked(&settings(), &going(2.0, 0.0, 0.5), Some(&command(0.5)), 0.01);
    assert!((pushed.force.y - 10.0).abs() < 1e-12, "{}", pushed.force);
    // It corners for the turn it has, not the turn it is told.
    let pushed = asked(&settings(), &going(2.0, 0.0, 0.5), Some(&command(1.0)), 0.01);
    assert!((pushed.force.y - 10.0).abs() < 1e-12, "{}", pushed.force);
    let pushed = asked(&settings(), &going(10.0, 0.0, 1.0), Some(&command(1.0)), 0.01);
    assert_eq!(pushed.force.y, 60.0);
    let pushed = asked(&settings(), &going(10.0, 0.0, -1.0), Some(&command(-1.0)), 0.01);
    assert_eq!(pushed.force.y, -60.0);
}

#[test]
fn its_tyres_take_out_sideways_speed_in_one_step() {
    // Sliding right at 4 mm/s, with 10 ms to stop it: -m v / dt = -10 · 0.004 / 0.01 = -4 N.
    let slipping = going(0.0, 0.004, 0.0);
    let pushed = asked(&settings(), &slipping, None, 0.01);
    assert!((pushed.force.y + 4.0).abs() < 1e-12, "{}", pushed.force);
    let next =
        rigid::step(10.0, unicycle::blueprint(&settings()).unwrap().inertia, &slipping, &pushed, DVec3::ZERO, 0.01);
    assert!(along(&next).1.abs() < 1e-15, "{}", next.velocity);
}

#[test]
fn it_turns_toward_its_turn_rate_over_its_turn_time() {
    // I (turn_rate − r) (1 − e^(−dt/τ)) / dt = 0.5 · (1 − 0.2) · (1 − e^(−0.05)) / 0.01 = 1.951 N m
    // about down, and with a step of no time I (turn_rate − r) / τ = 2 N m.
    let command = Command { speed: 0.0, turn_rate: 1.0 };
    let pushed = asked(&settings(), &going(0.0, 0.0, 0.2), Some(&command), 0.01);
    let expected = 0.5 * 0.8 * closed(0.01, 0.2) / 0.01;
    assert!((pushed.torque - DVec3::new(0.0, 0.0, expected)).length() < 1e-12, "{}", pushed.torque);
    let pushed = asked(&settings(), &going(0.0, 0.0, 0.2), Some(&command), 0.0);
    assert!((pushed.torque - DVec3::new(0.0, 0.0, 2.0)).length() < 1e-12, "{}", pushed.torque);
}

#[test]
fn its_turn_closes_on_the_turn_rate_it_is_told_and_never_past_it_whatever_its_turn_time() {
    // From still, told 1 rad/s, with turn times far below the step, below half of it, at it, and
    // far above it: each step it turns a little closer, and ends there.
    let dt = 0.0025;
    for turn_time in [dt / 100.0, 0.001, dt, 100.0 * dt] {
        let settings = Settings { turn_time, ..settings() };
        let steps = ((10.0 * turn_time / dt).ceil() as usize).max(10);
        let mut before = 0.0;
        let end = fly(&settings, Motion::default(), &Command { speed: 0.0, turn_rate: 1.0 }, dt, steps, |motion| {
            let rate = motion.rates.z;
            assert!(rate >= before && rate <= 1.0 + 1e-12, "turn time {turn_time}: {before} then {rate}");
            before = rate;
        });
        assert!((end.rates.z - 1.0).abs() < 1e-4, "turn time {turn_time}: {}", end.rates.z);
    }
}

#[test]
fn its_turn_and_its_speed_close_all_but_one_over_e_of_a_step_in_one_time_constant_whatever_the_step() {
    // A first-order lag: told 1 rad/s and 1 m/s from still, after one turn time it turns at
    // 1 − 1/e rad/s, and after one speed time it goes 1 − 1/e m/s, however the time is cut.
    let command = Command { speed: 1.0, turn_rate: 1.0 };
    let reached = 1.0 - (-1.0_f64).exp();
    for steps in [1, 4, 80] {
        let settings = settings();
        let end = fly(&settings, Motion::default(), &command, settings.turn_time / steps as f64, steps, |_| {});
        assert!((end.rates.z - reached).abs() < 1e-9, "{steps} steps: {}", end.rates.z);
        let still = Command { turn_rate: 0.0, ..command };
        let end = fly(&settings, Motion::default(), &still, settings.speed_time / steps as f64, steps, |_| {});
        assert!((along(&end).0 - reached).abs() < 1e-9, "{steps} steps: {}", end.velocity);
    }
}

#[test]
fn hearing_nothing_it_brakes_and_stops_turning() {
    // Told speed 0 at 3 m/s it would need 10 · 3 · (1 − e^(−0.02)) / 0.01 = 59.4 N backward, and
    // gets its grip of 50; turning at 0.4 rad/s, it is turned back with
    // 0.5 · 0.4 · (1 − e^(−0.05)) / 0.01 = 0.975 N m.
    let moving = going(3.0, 0.0, 0.4);
    let pushed = asked(&settings(), &moving, None, 0.01);
    assert_eq!(pushed, asked(&settings(), &moving, Some(&Command { speed: 0.0, turn_rate: 0.0 }), 0.01));
    assert_eq!(pushed.force.x, -50.0);
    assert!((pushed.torque.z + 0.5 * 0.4 * closed(0.01, 0.2) / 0.01).abs() < 1e-12, "{}", pushed.torque);
}

#[test]
fn a_command_with_a_part_that_is_not_a_number_is_no_command() {
    let moving = going(3.0, 0.0, 0.4);
    let nothing = asked(&settings(), &moving, None, 0.01);
    for (speed, turn_rate) in [(f64::NAN, 1.0), (2.0, f64::NAN), (f64::INFINITY, 0.0), (0.0, f64::NEG_INFINITY)] {
        assert_eq!(
            asked(&settings(), &moving, Some(&Command { speed, turn_rate }), 0.01),
            nothing,
            "{speed}, {turn_rate}"
        );
    }
}

#[test]
fn its_speeds_are_along_its_own_axes() {
    // Facing east, going east at 2 m/s is going forward at 2 m/s: nothing more to push for.
    let east = DQuat::from_rotation_z(FRAC_PI_2);
    let ahead = Motion { attitude: east, velocity: DVec3::new(0.0, 2.0, 0.0), ..Motion::default() };
    let pushed = asked(&settings(), &ahead, Some(&Command { speed: 2.0, turn_rate: 0.0 }), 0.01);
    assert!(pushed.force.length() < 1e-12, "{}", pushed.force);
    // Facing east, going north is slipping to its own left: its tyres push it to its right.
    let slipping = Motion { attitude: east, velocity: DVec3::new(1.0, 0.0, 0.0), ..Motion::default() };
    let pushed = asked(&settings(), &slipping, Some(&Command { speed: 0.0, turn_rate: 0.0 }), 0.01);
    assert_eq!(pushed.force.y, 60.0);
}

#[test]
fn a_step_of_no_time_asks_only_for_the_force_that_corners() {
    // No time is too little to take out any sideways speed: it asks for m · r · u = 10 N alone.
    let pushed = asked(&settings(), &going(2.0, 0.3, 0.5), Some(&Command { speed: 2.0, turn_rate: 0.5 }), 0.0);
    assert!((pushed.force.y - 10.0).abs() < 1e-12, "{}", pushed.force);
}

#[test]
fn driven_at_2_m_s_turning_at_half_a_radian_a_second_it_settles_on_a_circle_of_radius_4() {
    // 1 m/s² of cornering is well within its grip, so it goes where it points, on a circle of
    // radius v / ω = 2 / 0.5 = 4 m. It is checked over one whole lap, after 20 s to settle.
    let (dt, command) = (0.0025, Command { speed: 2.0, turn_rate: 0.5 });
    let settled = fly(&settings(), Motion::default(), &command, dt, 8000, |_| {});
    // The centre is to the right of where it goes, v / ω away.
    let centre = settled.position + DVec3::Z.cross(settled.velocity) / settled.rates.z;
    let lap = (2.0 * PI / 0.5 / dt).round() as usize;
    fly(&settings(), settled, &command, dt, lap, |motion| {
        let radius = (motion.position - centre).length();
        assert!((radius - 4.0).abs() < 1e-6, "{radius} m from the centre");
        let (_, _, sideslip) = along(motion);
        assert!(sideslip.abs() < 1e-6, "sideslip {sideslip}");
        assert_eq!(motion.position.z, 0.0);
    });
}

#[test]
fn driven_at_10_m_s_turning_at_one_and_a_half_radians_a_second_it_slides_wide() {
    // Going 10 m/s and already turning at 1.5 rad/s: to follow its nose it would need
    // 10 · 1.5 = 15 m/s² of cornering, and its tyres hold 6. So it slides: its tyres push
    // sideways as hard as they can the whole half turn, and it goes farther north than v / ω,
    // the farthest that a vehicle that held on would go.
    let (dt, command) = (0.0025, Command { speed: 10.0, turn_rate: 1.5 });
    let start = going(10.0, 0.0, 1.5);
    let half_turn = (PI / 1.5 / dt).round() as usize;
    let mut farthest = f64::NEG_INFINITY;
    let end = fly(&settings(), start, &command, dt, half_turn, |motion| {
        assert_eq!(motion.specific_force.y.abs(), 6.0, "{}", motion.specific_force);
        farthest = farthest.max(motion.position.x);
    });
    let (_, _, sideslip) = along(&end);
    assert!(sideslip.abs() > 0.1, "sideslip {sideslip}: it did not slide");
    assert!(farthest > 10.0 / 1.5, "{farthest} m north");
    // The same vehicle with tyres that hold 100 m/s² goes round the circle of radius v / ω.
    let holding = Settings { grip_sideways: 100.0, ..settings() };
    let mut farthest = f64::NEG_INFINITY;
    fly(&holding, start, &command, dt, half_turn, |motion| farthest = farthest.max(motion.position.x));
    assert!((farthest - 10.0 / 1.5).abs() < 1e-3, "{farthest} m north");
}

#[test]
fn it_is_a_box_held_to_the_ground_whose_collider_has_no_friction() {
    let blueprint = unicycle::blueprint(&settings()).unwrap();
    assert_eq!(blueprint.freedom, Freedom::Planar);
    assert_eq!(blueprint.friction, 0.0);
    assert!(!blueprint.weightless);
    assert_eq!(blueprint.mass, 10.0);
    assert_eq!(blueprint.shape, Shape::Box { half: DVec3::new(0.3, 0.2, 0.15) });
    assert_eq!(blueprint.inertia.z_axis.z, 0.5);
}

#[test]
fn the_default_is_a_body_and_impossible_settings_are_refused_with_a_reason() {
    assert_eq!(unicycle::blueprint(&Settings::default()).map(|blueprint| blueprint.check()), Ok(Ok(())));
    let fine = settings();
    let bad = [
        (Settings { mass: -1.0, ..fine }, "mass"),
        (Settings { yaw_inertia: 0.0, ..fine }, "yaw_inertia"),
        (Settings { grip_forward: -5.0, ..fine }, "grip_forward"),
        (Settings { grip_sideways: 0.0, ..fine }, "grip_sideways"),
        (Settings { speed_time: 0.0, ..fine }, "speed_time"),
        (Settings { turn_time: -0.2, ..fine }, "turn_time"),
        (Settings { size: [0.6, 0.0, 0.3], ..fine }, "width"),
    ];
    for (settings, field) in bad {
        let reason = unicycle::blueprint(&settings).expect_err("refused");
        assert!(reason.contains(field), "{field}: {reason}");
    }
}

#[test]
fn settings_arrive_as_json_and_what_is_left_out_keeps_its_default() {
    let settings: Settings = serde_json::from_str(r#"{ "grip_sideways": 8, "size": [1, 0.5, 0.4] }"#).unwrap();
    assert_eq!(settings, Settings { grip_sideways: 8.0, size: [1.0, 0.5, 0.4], ..Settings::default() });
}

#[test]
fn a_misspelled_setting_is_refused_and_not_left_at_its_default() {
    let reason = serde_json::from_str::<Settings>(r#"{ "grip_sideway": 8 }"#).expect_err("refused").to_string();
    assert!(reason.contains("grip_sideway"), "{reason}");
}
