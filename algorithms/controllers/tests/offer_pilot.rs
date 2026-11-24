//! The velocity commander as a node, on a runtime the program made, offered as the crate offers
//! it: attached nodes send it estimates and a game controller's state, and hear its commands.
//!
//! Estimates are a sixteenth of a second apart in their own time, from 1 s, sent as fast as they
//! go: no wall clock gives these times.
use serde_json::{Value, json};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_algorithm_controllers::VELOCITY_COMMANDER;
use triq_message_types::{ControlCommand, Motion, XboxState, modes};

#[derive(Ports)]
struct Vehicle {
    estimate: Output<Motion>,
}

#[derive(Ports)]
struct Pad {
    state: Output<XboxState>,
}

#[derive(Ports)]
struct Listener {
    command: Input<ControlCommand>,
}

/// 7 m up, level and facing north.
fn at(n: u32) -> Motion {
    Motion { time: 1.0 + f64::from(n) / 16.0, position: [0.0, 0.0, -7.0], ..Motion::ORIGIN }
}

/// At most 2 m/s, believed for a quarter of a second.
fn settings() -> Value {
    json!({ "max_speed": 2.0, "timeout": 0.25 })
}

fn forward() -> XboxState {
    XboxState { left_y: i16::MIN, connected: true, ..XboxState::default() }
}

fn command(n: u32, values: [f64; 4]) -> ControlCommand {
    ControlCommand { time: at(n).time, mode: modes::VELOCITY_ALTITUDE_YAW_RATE, values, valid: true }
}

const HOLD: [f64; 4] = [0.0, 0.0, -7.0, 0.0];
const FORWARD: [f64; 4] = [2.0, 0.0, -7.0, 0.0];

fn next(listener: &Listener) -> triq::Result<ControlCommand> {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        if let Some(sample) = listener.command.recv()? {
            return Ok(*sample);
        }
        assert!(Instant::now() < deadline, "no command within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// Wait until the node has taken `count` estimates: whatever it sends for them is sent before it
/// takes a controller's state that comes after.
fn wait_until_taken(rt: &Runtime, count: u64) {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let taken: u64 = rt
            .inventory()
            .nodes
            .into_iter()
            .filter(|node| node.name == "pilot")
            .flat_map(|node| node.inputs)
            .filter(|input| input.port.name == "estimate")
            .flat_map(|input| input.sources)
            .map(|source| source.received)
            .sum();
        if taken >= count {
            return;
        }
        assert!(Instant::now() < deadline, "the node took {taken} estimates of {count} within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// A runtime of this test's own with a commander of `settings`, wired to attached nodes.
fn started(test: &str, settings: Value) -> triq::Result<(Runtime, Vehicle, Pad, Listener)> {
    let rt = Runtime::builder(&format!("{test}{}", std::process::id())).start()?;
    triq_algorithm_controllers::offer(&rt)?;
    assert!(rt.inventory().factories.iter().any(|factory| factory.kind == VELOCITY_COMMANDER));
    rt.spawn_kind(VELOCITY_COMMANDER, "pilot", Placement::Dedicated, settings)?;
    let (vehicle, pad, listener) = (rt.attach("vehicle")?, rt.attach("pad")?, rt.attach("listener")?);
    rt.connect("vehicle/estimate", "pilot/estimate")?;
    rt.connect("pad/state", "pilot/controller")?;
    rt.connect("pilot/command", "listener/command")?;
    Ok((rt, vehicle, pad, listener))
}

#[test]
fn every_estimate_is_answered_with_its_time_holding_until_a_pilot_is_heard() -> triq::Result {
    let (rt, vehicle, pad, listener) = started("pilot", settings())?;
    // No controller yet: the vehicle is held where it is, from the first estimate.
    for n in 0..=1 {
        vehicle.estimate.send(at(n))?;
    }
    for n in 0..=1 {
        assert_eq!(next(&listener)?, command(n, HOLD));
    }
    // A controller pushed forward: from the next estimate, 2 m/s north.
    wait_until_taken(&rt, 2);
    pad.state.send(forward())?;
    vehicle.estimate.send(at(2))?;
    assert_eq!(next(&listener)?, command(2, FORWARD));
    Ok(())
}

#[test]
fn a_controller_is_believed_for_its_timeout_in_the_estimates_time() -> triq::Result {
    // Heard once, before the estimate of 1 s, and never again: believed to 1.25 s, a quarter of a
    // second of the estimates' time, and then let go of. These estimates take no time at all on
    // the wall clock.
    let (_rt, vehicle, pad, listener) = started("pilot-timeout", settings())?;
    pad.state.send(forward())?;
    for n in 0..=8 {
        vehicle.estimate.send(at(n))?;
    }
    for n in 0..=8 {
        assert_eq!(next(&listener)?, command(n, if n <= 4 { FORWARD } else { HOLD }), "at {n}/16 s");
    }
    Ok(())
}

#[test]
fn a_controller_that_says_it_is_not_connected_is_let_go_of() -> triq::Result {
    // As the xbox node sends when its controller is unplugged: all zeros.
    let (rt, vehicle, pad, listener) = started("pilot-unplugged", settings())?;
    pad.state.send(forward())?;
    vehicle.estimate.send(at(0))?;
    assert_eq!(next(&listener)?, command(0, FORWARD));
    wait_until_taken(&rt, 1);
    pad.state.send(XboxState::default())?;
    vehicle.estimate.send(at(1))?;
    assert_eq!(next(&listener)?, command(1, HOLD));
    Ok(())
}

#[test]
fn an_estimate_whose_time_is_not_a_number_is_refused_and_one_of_the_same_moment_passed_over() -> triq::Result {
    let (rt, vehicle, _pad, listener) = started("pilot-nan", settings())?;
    for motion in [at(0), Motion { time: f64::NAN, ..at(1) }, at(1), at(1), at(2)] {
        vehicle.estimate.send(motion)?;
    }
    let heard: Vec<f64> = (0..3).map(|_| next(&listener).map(|command| command.time)).collect::<triq::Result<_>>()?;
    assert_eq!(heard, [at(0).time, at(1).time, at(2).time]);
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let node = rt.inventory().nodes.into_iter().find(|node| node.name == "pilot").expect("the node is there");
        if node.last_error.as_deref().is_some_and(|problem| problem.contains("time")) {
            return Ok(());
        }
        assert!(Instant::now() < deadline, "no error about the time within five seconds: {:?}", node.last_error);
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn bad_settings_are_refused_by_name_and_good_ones_take_the_next_estimate() -> triq::Result {
    let rt = Runtime::builder(&format!("pilot-refused{}", std::process::id())).start()?;
    triq_algorithm_controllers::offer(&rt)?;
    for (settings, name) in [
        (json!({ "deadzone": 1.0 }), "deadzone"),
        (json!({ "timeout": 0.0 }), "timeout"),
        (json!({ "max_sped": 1.0 }), "max_sped"),
    ] {
        let reason = rt.spawn_kind(VELOCITY_COMMANDER, "refused", Placement::Dedicated, settings).expect_err("refused");
        assert!(reason.to_string().contains(name), "{reason}");
    }
    // Spawned with the defaults, 3 m/s; refused new settings leave them; 1 m/s is taken.
    let (rt, vehicle, pad, listener) = started("pilot-settings", Value::Null)?;
    pad.state.send(XboxState { left_y: i16::MIN, connected: true, ..XboxState::default() })?;
    vehicle.estimate.send(at(0))?;
    assert_eq!(next(&listener)?.values, [3.0, 0.0, -7.0, 0.0]);
    assert!(rt.set_params("pilot", json!({ "max_speed": -1.0 })).is_err());
    vehicle.estimate.send(at(1))?;
    assert_eq!(next(&listener)?.values, [3.0, 0.0, -7.0, 0.0]);
    rt.set_params("pilot", json!({ "max_speed": 1.0 }))?;
    wait_until_taken(&rt, 2);
    pad.state.send(XboxState { left_y: i16::MIN, connected: true, ..XboxState::default() })?;
    vehicle.estimate.send(at(2))?;
    assert_eq!(next(&listener)?.values, [1.0, 0.0, -7.0, 0.0]);
    Ok(())
}
