//! The pilot over a mission as a node, on a runtime the program made, offered as the crate
//! offers it: attached nodes send it estimates, a game controller's state and a mission's
//! commands, and hear what it sends.
//!
//! Estimates are a sixteenth of a second apart in their own time, from 1 s, sent as fast as they
//! go: no wall clock gives these times.
use serde_json::{Value, json};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_algorithm_controllers::PILOT_OVERRIDE;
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
struct Follower {
    command: Output<ControlCommand>,
}

#[derive(Ports)]
struct Listener {
    command: Input<ControlCommand>,
}

/// 7 m up, level and facing north.
fn at(n: u32) -> Motion {
    Motion { time: 1.0 + f64::from(n) / 16.0, position: [0.0, 0.0, -7.0], ..Motion::ORIGIN }
}

/// At most 2 m/s, a controller believed for a quarter of a second, and the mission flying
/// again an eighth of a second after the sticks are let go: two estimates.
fn settings() -> Value {
    json!({ "max_speed": 2.0, "timeout": 0.25, "resume_after": 0.125 })
}

fn rest() -> XboxState {
    XboxState { connected: true, ..XboxState::default() }
}

fn forward() -> XboxState {
    XboxState { left_y: i16::MIN, ..rest() }
}

/// What the mission says for the `n`th estimate: a place to be at.
fn mission(n: u32) -> ControlCommand {
    ControlCommand { time: at(n).time, mode: modes::POSITION_YAW, values: [10.0, 0.0, -7.0, 0.0], valid: true }
}

/// The pilot's command for the `n`th estimate.
fn pilots(n: u32, values: [f64; 4]) -> ControlCommand {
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

/// Wait until the node has taken `count` messages on that input: whatever it sends for them is
/// sent before it takes anything that comes after.
fn wait_until_taken(rt: &Runtime, input: &str, count: u64) {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let taken: u64 = rt
            .inventory()
            .nodes
            .into_iter()
            .filter(|node| node.name == "pilot")
            .flat_map(|node| node.inputs)
            .filter(|heard| heard.port.name == input)
            .flat_map(|heard| heard.sources)
            .map(|source| source.received)
            .sum();
        if taken >= count {
            return;
        }
        assert!(Instant::now() < deadline, "the node took {taken} of {count} on {input} within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn the_missions_commands_are_passed_on_until_a_stick_is_moved_and_again_once_it_is_let_go() -> triq::Result {
    let rt = Runtime::builder(&format!("override{}", std::process::id())).start()?;
    triq_algorithm_controllers::offer(&rt)?;
    assert!(rt.inventory().factories.iter().any(|factory| factory.kind == PILOT_OVERRIDE));
    rt.spawn_kind(PILOT_OVERRIDE, "pilot", Placement::Dedicated, settings())?;
    let (vehicle, pad, follower, listener): (Vehicle, Pad, Follower, Listener) =
        (rt.attach("vehicle")?, rt.attach("pad")?, rt.attach("follower")?, rt.attach("listener")?);
    rt.connect("vehicle/estimate", "pilot/estimate")?;
    rt.connect("pad/state", "pilot/controller")?;
    rt.connect("follower/command", "pilot/mission")?;
    rt.connect("pilot/command", "listener/command")?;
    // An estimate and the mission's command for it, the estimate first: as a follower beside
    // this node answers the estimate both hear.
    let step = |n: u32| -> triq::Result {
        vehicle.estimate.send(at(n))?;
        wait_until_taken(&rt, "estimate", u64::from(n) + 1);
        follower.command.send(mission(n))?;
        wait_until_taken(&rt, "mission", u64::from(n) + 1);
        Ok(())
    };

    // With no controller, and then with one at rest, the mission's commands are passed on as
    // they are, and the estimates are not answered.
    step(0)?;
    assert_eq!(next(&listener)?, mission(0));
    pad.state.send(rest())?;
    step(1)?;
    assert_eq!(next(&listener)?, mission(1));
    // The stick forward: each estimate is answered with the pilot's command, 2 m/s north, and
    // the mission's are not passed on.
    pad.state.send(forward())?;
    for n in 2..=3 {
        step(n)?;
        assert_eq!(next(&listener)?, pilots(n, FORWARD), "at {n}/16 s");
    }
    // Let go: for two estimates more it is the pilot's, who holds it; then the mission's again.
    pad.state.send(rest())?;
    for n in 4..=5 {
        step(n)?;
        assert_eq!(next(&listener)?, pilots(n, HOLD), "at {n}/16 s");
    }
    for n in 6..=7 {
        step(n)?;
        assert_eq!(next(&listener)?, mission(n), "at {n}/16 s");
    }
    assert!(listener.command.recv()?.is_none(), "nothing else was sent");
    Ok(())
}

#[test]
fn bad_settings_are_refused_by_name_and_good_ones_take_the_next_estimate() -> triq::Result {
    let rt = Runtime::builder(&format!("override-settings{}", std::process::id())).start()?;
    triq_algorithm_controllers::offer(&rt)?;
    for (settings, name) in [
        (json!({ "resume_after": -1.0 }), "resume_after"),
        (json!({ "deadzone": 1.0 }), "deadzone"),
        (json!({ "resume_afer": 1.0 }), "resume_afer"),
    ] {
        let reason = rt.spawn_kind(PILOT_OVERRIDE, "refused", Placement::Dedicated, settings).expect_err("refused");
        assert!(reason.to_string().contains(name), "{reason}");
    }
    // Spawned with the defaults, 3 m/s; refused new settings leave them; 1 m/s is taken.
    rt.spawn_kind(PILOT_OVERRIDE, "pilot", Placement::Dedicated, Value::Null)?;
    let (vehicle, pad, listener): (Vehicle, Pad, Listener) =
        (rt.attach("vehicle")?, rt.attach("pad")?, rt.attach("listener")?);
    rt.connect("vehicle/estimate", "pilot/estimate")?;
    rt.connect("pad/state", "pilot/controller")?;
    rt.connect("pilot/command", "listener/command")?;
    pad.state.send(forward())?;
    vehicle.estimate.send(at(0))?;
    assert_eq!(next(&listener)?.values, [3.0, 0.0, -7.0, 0.0]);
    assert!(rt.set_params("pilot", json!({ "resume_after": -1.0 })).is_err());
    rt.change_params("pilot", json!({ "max_speed": 1.0 }))?;
    wait_until_taken(&rt, "estimate", 1);
    pad.state.send(forward())?;
    vehicle.estimate.send(at(1))?;
    assert_eq!(next(&listener)?.values, [1.0, 0.0, -7.0, 0.0]);
    Ok(())
}
