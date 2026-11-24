//! Each kind is driven by what it hears, and acts on the last thing it heard until it has heard
//! nothing for its timeout: 0.25 s by default, 100 steps of the default world.
#[path = "support/bench.rs"]
mod bench;

use bench::*;
use serde_json::{Value, json};
use triq::prelude::*;
use triq_message_types::{self as wire, Motion};
use triq_physics_rapier::{DOUBLE_INTEGRATOR, MULTIROTOR, Physics, SINGLE_INTEGRATOR, UNICYCLE, WorldSettings, offer};

/// The steps a body acts on what it heard: its timeout of 0.25 s at 400 steps a second.
const PATIENCE: usize = 100;

/// A body of `kind` with `settings`, called `body`, and the bench that sends it `input` and
/// hears it.
fn one(runtime: &Runtime, kind: &str, settings: Value, input: &str) -> triq::Result<Bench> {
    let bench = Bench::new(runtime)?;
    runtime.spawn_kind(kind, "body", Placement::Dedicated, settings)?;
    runtime.connect(&format!("bench/{input}"), &format!("body/{input}"))?;
    listen(runtime, "body")?;
    Ok(bench)
}

/// Step until the body does what it was told: the first state for which `told` holds. Then
/// every state of the steps after, until `steps` states in all.
fn driven(physics: &mut Physics, bench: &Bench, told: impl Fn(&Motion) -> bool, steps: usize) -> Vec<Motion> {
    let mut states = vec![next_state(physics, bench)];
    while !told(&states[0]) {
        assert!(states[0].time < 1.0, "not driven within a second");
        states = vec![next_state(physics, bench)];
    }
    while states.len() < steps {
        states.push(next_state(physics, bench));
    }
    states
}

#[test]
fn a_single_integrator_goes_at_the_velocity_it_heard_until_its_timeout_and_then_stands_still() -> triq::Result {
    let runtime = Runtime::new(&unique("single"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = one(&runtime, SINGLE_INTEGRATOR, json!({ "position": [0.0, 0.0, -1.0] }), "velocity")?;
    next_state(&mut physics, &bench);
    bench.velocity.send(wire::Velocity { time: 0.0, linear: [1.0, 0.0, 0.0], angular: [0.0, 0.0, 0.5] })?;
    let states = driven(&mut physics, &bench, |state| state.velocity[0] == 1.0, PATIENCE + 10);
    // Its rates are how fast it turned over the step: rapier turns a body by 2 atan(ωh/2) in each
    // of its four substeps of h, (ωh)³/12 short of ωh.
    let turning = 8.0 * (0.5 * DT / 8.0).atan() / DT;
    for (step, state) in states.iter().enumerate() {
        let going = step < PATIENCE;
        let (velocity, rates) = if going { ([1.0, 0.0, 0.0], [0.0, 0.0, turning]) } else { ([0.0; 3], [0.0; 3]) };
        let near = |heard: [f64; 3], told: [f64; 3]| heard.iter().zip(told).all(|(a, b)| (a - b).abs() < 1e-12);
        assert!(near(state.velocity, velocity) && near(state.rates, rates), "{state:?} at step {step}");
    }
    // A hundred steps at 1 m/s.
    assert!((states[PATIENCE + 9].position[0] - 0.25).abs() < 1e-12, "{:?}", states[PATIENCE + 9].position);
    Ok(())
}

#[test]
fn a_double_integrator_accelerates_as_it_heard_until_its_timeout_and_then_coasts() -> triq::Result {
    let runtime = Runtime::new(&unique("double"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = one(&runtime, DOUBLE_INTEGRATOR, json!({ "position": [0.0, 0.0, -1.0] }), "acceleration")?;
    next_state(&mut physics, &bench);
    bench.acceleration.send(wire::Acceleration { time: 0.0, linear: [2.0, 0.0, 0.0], angular: [0.0; 3] })?;
    let states = driven(&mut physics, &bench, |state| state.velocity[0] > 0.0, PATIENCE + 10);
    for (step, state) in states.iter().enumerate() {
        // 2 m/s² for each of a hundred steps, and then nothing.
        let speed = 2.0 * DT * (step + 1).min(PATIENCE) as f64;
        assert!((state.velocity[0] - speed).abs() < 1e-12, "{:?} at step {step}", state.velocity);
    }
    Ok(())
}

#[test]
fn a_unicycle_drives_as_it_heard_until_its_timeout_and_then_brakes() -> triq::Result {
    let runtime = Runtime::new(&unique("rover"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = one(&runtime, UNICYCLE, json!(null), "drive")?;
    next_state(&mut physics, &bench);
    bench.drive.send(wire::Drive { time: 0.0, speed: 2.0, turn_rate: 0.0 })?;
    let states = driven(&mut physics, &bench, |state| state.velocity[0] > 0.0, PATIENCE + 10);
    let speeds: Vec<f64> = states.iter().map(|state| state.velocity[0]).collect();
    // Faster each step it is told 2 m/s, slower each step it is told nothing, which is 0.
    for step in 1..speeds.len() {
        let faster = speeds[step] > speeds[step - 1];
        assert_eq!(faster, step < PATIENCE, "{} then {} at step {step}", speeds[step - 1], speeds[step]);
    }
    Ok(())
}

/// How hard a multirotor's rotors push it, by what it feels along its own down.
fn thrust(state: &Motion) -> f64 {
    -state.specific_force[2]
}

#[test]
fn a_multirotor_makes_the_wrench_it_heard_until_its_timeout_and_then_its_rotors_spin_down() -> triq::Result {
    let runtime = Runtime::new(&unique("wrench"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = one(&runtime, MULTIROTOR, json!({ "position": [0.0, 0.0, -50.0] }), "wrench")?;
    next_state(&mut physics, &bench);
    // Less than its weight: it falls, and its rotors only ever spin up while they are told.
    let push = wire::Wrench { time: 0.0, force: [0.0, 0.0, -20.0], torque: [0.0; 3] };
    bench.wrench.send(push)?;
    let states = driven(&mut physics, &bench, |state| thrust(state) > 0.0, PATIENCE + 10);
    for step in 1..states.len() {
        let harder = thrust(&states[step]) > thrust(&states[step - 1]);
        assert_eq!(harder, step < PATIENCE, "step {step}");
    }
    Ok(())
}

#[test]
fn a_multirotor_spins_its_rotors_at_the_throttles_it_heard_until_its_timeout() -> triq::Result {
    let runtime = Runtime::new(&unique("rotors"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = one(&runtime, MULTIROTOR, json!({ "position": [0.0, 0.0, -50.0] }), "rotors")?;
    next_state(&mut physics, &bench);
    // Four rotors at 0.4 of their top speed make 23 N, less than its weight of 34 N.
    let mut throttle = [0.0; wire::ROTORS];
    throttle[..4].fill(0.4);
    bench.rotors.send(wire::Rotors { time: 0.0, count: 4, throttle })?;
    let states = driven(&mut physics, &bench, |state| thrust(state) > 0.0, PATIENCE + 10);
    for step in 1..states.len() {
        let harder = thrust(&states[step]) > thrust(&states[step - 1]);
        assert_eq!(harder, step < PATIENCE, "step {step}");
    }
    // Settled, each makes 35.9 N times 0.4 squared; the drag of its fall adds to what it feels.
    let settled = thrust(&states[PATIENCE - 1]) * 3.5;
    assert!((settled - 4.0 * 35.94 * 0.16).abs() < 0.1, "{settled} N");
    Ok(())
}

#[test]
fn throttles_for_more_rotors_than_there_is_room_for_are_held_to_the_room() -> triq::Result {
    let runtime = Runtime::new(&unique("count"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = one(&runtime, MULTIROTOR, json!({ "position": [0.0, 0.0, -50.0] }), "rotors")?;
    next_state(&mut physics, &bench);
    bench.rotors.send(wire::Rotors { time: 0.0, count: 1000, throttle: [0.4; wire::ROTORS] })?;
    let states = driven(&mut physics, &bench, |state| thrust(state) > 0.0, 50);
    // The first four throttles are its four rotors'.
    let settled = thrust(&states[49]) * 3.5;
    assert!((settled - 4.0 * 35.94 * 0.16).abs() < 0.1, "{settled} N");
    Ok(())
}

#[test]
fn a_shorter_timeout_is_fewer_steps() -> triq::Result {
    let settings = json!({ "position": [0.0, 0.0, -1.0], "timeout": 0.1 });
    let runtime = Runtime::new(&unique("timeout"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = one(&runtime, SINGLE_INTEGRATOR, settings, "velocity")?;
    next_state(&mut physics, &bench);
    bench.velocity.send(wire::Velocity { time: 0.0, linear: [1.0, 0.0, 0.0], angular: [0.0; 3] })?;
    let states = driven(&mut physics, &bench, |state| state.velocity[0] == 1.0, 50);
    // 0.1 s is 40 steps.
    let going = states.iter().take_while(|state| state.velocity[0] == 1.0).count();
    assert_eq!(going, 40);
    Ok(())
}

#[test]
fn a_timeout_shorter_than_a_step_still_acts_on_what_is_heard_for_the_step_it_is_heard() -> triq::Result {
    let settings = json!({ "position": [0.0, 0.0, -1.0], "timeout": 0.001 });
    let runtime = Runtime::new(&unique("brief"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = one(&runtime, SINGLE_INTEGRATOR, settings, "velocity")?;
    next_state(&mut physics, &bench);
    bench.velocity.send(wire::Velocity { time: 0.0, linear: [1.0, 0.0, 0.0], angular: [0.0; 3] })?;
    let states = driven(&mut physics, &bench, |state| state.velocity[0] == 1.0, 5);
    let going = states.iter().take_while(|state| state.velocity[0] == 1.0).count();
    assert_eq!(going, 1);
    Ok(())
}

#[test]
fn a_body_whose_motion_stops_being_a_number_is_taken_out_and_says_why() -> triq::Result {
    // Spun up at 1e308 rad/s², a number, it turns at 6e304 rad/s after a substep: the square of
    // its angular momentum, which rapier works out as it steps, is more than a number can hold,
    // and rapier's motion of it is not a number.
    let settings = json!({ "position": [0.0, 0.0, -1.0] });
    let runtime = Runtime::new(&unique("wild"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = one(&runtime, DOUBLE_INTEGRATOR, settings, "acceleration")?;
    next_state(&mut physics, &bench);
    bench.acceleration.send(wire::Acceleration { time: 0.0, linear: [0.0; 3], angular: [0.0, 0.0, 1e308] })?;
    assert!(step_until(&mut physics, || problem(&runtime, "body").is_some()));
    assert!(problem(&runtime, "body").is_some_and(|problem| problem.contains("number")));
    bench.states();
    let (_, list) = next_list(&mut physics, &bench);
    assert!(list.is_empty());
    assert!(bench.states().is_empty(), "it sends nothing");
    Ok(())
}
