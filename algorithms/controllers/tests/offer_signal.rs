//! The signal generator as a node, on a runtime the program made, offered as the crate offers it:
//! an attached node sends it estimates, and another hears its commands.
//!
//! Estimates are a sixteenth of a second apart in their own time, from 1 s, sent as fast as they
//! go: no wall clock gives these times.
use serde_json::{Value, json};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_algorithm_controllers::SIGNAL_GENERATOR;
use triq_message_types::{ControlCommand, Motion, modes};

#[derive(Ports)]
struct Vehicle {
    estimate: Output<Motion>,
}

#[derive(Ports)]
struct Listener {
    command: Input<ControlCommand>,
}

fn at(n: u32) -> Motion {
    Motion { time: 1.0 + f64::from(n) / 16.0, ..Motion::ORIGIN }
}

/// A square of 1 rad/s on the yaw rate, at 1 Hz: none for eight sixteenths, then 1 for eight.
fn square() -> Value {
    json!({ "mode": modes::VELOCITY_YAW_RATE, "value": 3, "waveform": "square", "magnitude": 1.0, "frequency": 1.0 })
}

fn command(n: u32, yaw_rate: f64) -> ControlCommand {
    ControlCommand { time: at(n).time, mode: modes::VELOCITY_YAW_RATE, values: [0.0, 0.0, 0.0, yaw_rate], valid: true }
}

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

fn started(test: &str, settings: Value) -> triq::Result<(Runtime, Vehicle, Listener)> {
    let rt = Runtime::builder(&format!("{test}{}", std::process::id())).start()?;
    triq_algorithm_controllers::offer(&rt)?;
    assert!(rt.inventory().factories.iter().any(|factory| factory.kind == SIGNAL_GENERATOR));
    rt.spawn_kind(SIGNAL_GENERATOR, "signal", Placement::Dedicated, settings)?;
    let (vehicle, listener) = (rt.attach("vehicle")?, rt.attach("listener")?);
    rt.connect("vehicle/estimate", "signal/estimate")?;
    rt.connect("signal/command", "listener/command")?;
    Ok((rt, vehicle, listener))
}

#[test]
fn every_estimate_is_answered_with_its_time_and_the_signal_then() -> triq::Result {
    let (_rt, vehicle, listener) = started("signal", square())?;
    for n in 0..=16 {
        vehicle.estimate.send(at(n))?;
    }
    for n in 0..=16 {
        let yaw_rate = if (8..16).contains(&n) { 1.0 } else { 0.0 };
        assert_eq!(next(&listener)?, command(n, yaw_rate), "at {n}/16 s");
    }
    Ok(())
}

#[test]
fn new_settings_start_the_signal_again_from_the_next_estimate() -> triq::Result {
    let (rt, vehicle, listener) = started("signal-settings", square())?;
    for n in 0..=8 {
        vehicle.estimate.send(at(n))?;
    }
    for _ in 0..=8 {
        next(&listener)?;
    }
    // Half way through its period, given the same settings again: the next estimate starts it.
    rt.set_params("signal", square())?;
    vehicle.estimate.send(at(9))?;
    vehicle.estimate.send(at(17))?;
    assert_eq!(next(&listener)?, command(9, 0.0));
    assert_eq!(next(&listener)?, command(17, 1.0));
    // Refused settings leave it as it was, its time and all: three quarters of the way along.
    assert!(rt.set_params("signal", json!({ "frequency": 0.0 })).is_err());
    vehicle.estimate.send(at(21))?;
    assert_eq!(next(&listener)?, command(21, 1.0));
    Ok(())
}

#[test]
fn time_that_goes_back_starts_the_signal_again() -> triq::Result {
    let (_rt, vehicle, listener) = started("signal-again", square())?;
    let again = |n: u32| Motion { time: f64::from(n) / 16.0, ..Motion::ORIGIN };
    for motion in [at(0), at(8), again(0), again(8)] {
        vehicle.estimate.send(motion)?;
    }
    let heard: Vec<(f64, f64)> = (0..4)
        .map(|_| next(&listener).map(|command| (command.time, command.values[3])))
        .collect::<triq::Result<_>>()?;
    assert_eq!(heard, [(at(0).time, 0.0), (at(8).time, 1.0), (0.0, 0.0), (0.5, 1.0)]);
    Ok(())
}

#[test]
fn an_estimate_whose_time_is_not_a_number_is_refused_and_one_of_the_same_moment_passed_over() -> triq::Result {
    let (rt, vehicle, listener) = started("signal-nan", square())?;
    for motion in [at(0), Motion { time: f64::NAN, ..at(1) }, at(8), at(8), at(9)] {
        vehicle.estimate.send(motion)?;
    }
    let heard: Vec<f64> = (0..3).map(|_| next(&listener).map(|command| command.time)).collect::<triq::Result<_>>()?;
    assert_eq!(heard, [at(0).time, at(8).time, at(9).time]);
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let node = rt.inventory().nodes.into_iter().find(|node| node.name == "signal").expect("the node is there");
        if node.last_error.as_deref().is_some_and(|problem| problem.contains("time")) {
            return Ok(());
        }
        assert!(Instant::now() < deadline, "no error about the time within five seconds: {:?}", node.last_error);
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn bad_settings_are_refused_by_name() -> triq::Result {
    let rt = Runtime::builder(&format!("signal-refused{}", std::process::id())).start()?;
    triq_algorithm_controllers::offer(&rt)?;
    for (settings, name) in [
        (json!({ "mode": 40 }), "mode"),
        (json!({ "value": 4 }), "value"),
        (json!({ "frequency": -1.0 }), "frequency"),
        (json!({ "waveform": "noise" }), "noise"),
        (json!({ "frequncy": 1.0 }), "frequncy"),
    ] {
        let reason = rt.spawn_kind(SIGNAL_GENERATOR, "refused", Placement::Dedicated, settings).expect_err("refused");
        assert!(reason.to_string().contains(name), "{reason}");
    }
    Ok(())
}
