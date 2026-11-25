//! The cascade as a node, on a runtime the program made, offered as the crate offers it: attached
//! nodes send it estimates and commands, and hear its wrenches.
use serde_json::{Value, json};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_algorithm_controllers::CASCADE;
use triq_message_types::{ControlCommand, Motion, Wrench, modes};

#[derive(Ports)]
struct Vehicle {
    estimate: Output<Motion>,
    command: Output<ControlCommand>,
}

#[derive(Ports)]
struct Listener {
    wrench: Input<Wrench>,
}

/// A 20 N vehicle whose roll rate loop only integrates, 1 N m per rad/s each second, so that the
/// roll torque is the integral of the roll rate error, and says what time passed between the
/// estimates; whose down velocity loop asks 0.5 g per m/s; and whose other loops are inert.
fn settings() -> Value {
    let off = json!({ "kp": 0.0, "ki": 0.0, "kd": 0.0, "tau": 0.05, "min": -10.0, "max": 10.0 });
    let learning = json!({ "kp": 0.0, "ki": 1.0, "kd": 0.0, "tau": 0.05, "min": -10.0, "max": 10.0 });
    let sinking = json!({ "kp": 0.5, "ki": 0.0, "kd": 0.0, "tau": 0.05 });
    json!({ "mass": 2.0, "gravity": 10.0, "rates": [learning, off, off], "velocity": [off, off, sinking] })
}

fn roll_at(rate: f64, thrust: f64) -> ControlCommand {
    ControlCommand { time: 0.0, mode: modes::BODY_RATES_THRUST, values: [rate, 0.0, 0.0, thrust], valid: true }
}

/// Estimates a sixteenth of a second apart in their own time, from 1 s, of a level vehicle sinking
/// at 0.4 m/s: sent as fast as they go, so that no wall clock could give these times.
fn at(n: u32) -> Motion {
    Motion { time: 1.0 + f64::from(n) / 16.0, velocity: [0.0, 0.0, 0.4], ..Motion::ORIGIN }
}

fn wired(rt: &Runtime) -> triq::Result<(Vehicle, Listener)> {
    let (vehicle, listener) = (rt.attach("vehicle")?, rt.attach("listener")?);
    rt.connect("vehicle/estimate", "cascade/estimate")?;
    rt.connect("vehicle/command", "cascade/command")?;
    rt.connect("cascade/wrench", "listener/wrench")?;
    Ok((vehicle, listener))
}

fn next_wrench(listener: &Listener) -> triq::Result<Wrench> {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        if let Some(sample) = listener.wrench.recv()? {
            return Ok(*sample);
        }
        assert!(Instant::now() < deadline, "no wrench within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// Wait until the node has taken `count` estimates: whatever it sends for them is sent before it
/// takes a command that comes after.
fn wait_until_taken(rt: &Runtime, count: u64) {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let taken: u64 = rt
            .inventory()
            .nodes
            .into_iter()
            .filter(|node| node.name == "cascade")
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

/// What it holds when its commands stop coming: the vehicle still, at a velocity of nothing. Its
/// down velocity loop asks 0.5 g per m/s of the 0.4 m/s it sinks at, 0.2 g up, so 1.2 weights,
/// 24 N; level, as its roll and pitch loops, the defaults', ask nothing of a level body, and its
/// yaw rate loop is inert. Held level with its weight, it would be asked for 20 N.
fn held(n: u32) -> Wrench {
    Wrench { time: at(n).time, force: [0.0, 0.0, -24.0], torque: [0.0; 3] }
}

/// The node's errors so far, and the last, once it has `count` of them.
fn errors(rt: &Runtime, count: u64) -> (u64, Option<String>) {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let node = rt.inventory().nodes.into_iter().find(|node| node.name == "cascade").expect("the node is there");
        if node.errors >= count {
            return (node.errors, node.last_error);
        }
        assert!(Instant::now() < deadline, "{} errors of {count} within five seconds", node.errors);
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn a_command_is_followed_with_dt_from_the_estimates_and_once_stale_the_vehicle_is_held_still() -> triq::Result {
    let rt = Runtime::builder(&format!("cascade{}", std::process::id())).start()?;
    triq_algorithm_controllers::offer(&rt)?;
    assert!(rt.inventory().factories.iter().any(|factory| factory.kind == CASCADE));
    rt.spawn_kind(CASCADE, "cascade", Placement::Dedicated, settings())?;
    let (vehicle, listener) = wired(&rt)?;

    // A roll rate of 1 rad/s, asked of a body that does not turn, is followed for half a second
    // from the first estimate after it.
    vehicle.command.send(roll_at(1.0, 20.0))?;
    for n in 0..=16 {
        vehicle.estimate.send(at(n))?;
    }
    // The first estimate starts the loops and is not answered. Then each answer is the integral of
    // an error of 1 over the sixteenths since the first, up to 1.5 s.
    for n in 1..=8 {
        let wrench = next_wrench(&listener)?;
        assert_eq!(
            wrench,
            Wrench { time: at(n).time, force: [0.0, 0.0, -20.0], torque: [f64::from(n - 1) / 16.0, 0.0, 0.0] }
        );
    }
    // Past that the command is stale, and said no goodbye: every estimate is answered, the vehicle
    // held still, and the node says so once.
    for n in 9..=16 {
        assert_eq!(next_wrench(&listener)?, held(n));
    }
    let (count, said) = errors(&rt, 1);
    assert!(count == 1 && said.as_deref().is_some_and(|said| said.contains("stopped coming")), "{said:?}");
    // A new command is followed again. The hold uses no roll rate loop, so that loop started again,
    // and remembers nothing of the 7/16 it learned: its first step is not integrated.
    wait_until_taken(&rt, 17);
    vehicle.command.send(roll_at(1.0, 15.0))?;
    vehicle.estimate.send(at(17))?;
    assert_eq!(next_wrench(&listener)?, Wrench { time: at(17).time, force: [0.0, 0.0, -15.0], torque: [0.0; 3] });

    // A command that is not valid is a goodbye: it lets go at once, sends nothing, and clears the
    // loops.
    vehicle.command.send(ControlCommand { valid: false, ..roll_at(1.0, 15.0) })?;
    vehicle.estimate.send(at(18))?;
    wait_until_taken(&rt, 19);
    vehicle.command.send(roll_at(1.0, 15.0))?;
    vehicle.estimate.send(at(19))?;
    vehicle.estimate.send(at(20))?;
    assert_eq!(next_wrench(&listener)?.torque, [0.0; 3]);
    assert_eq!(
        next_wrench(&listener)?,
        Wrench { time: at(20).time, force: [0.0, 0.0, -15.0], torque: [1.0 / 16.0, 0.0, 0.0] }
    );
    assert_eq!(errors(&rt, 1).0, 1, "it said only once that it held");
    Ok(())
}

#[test]
fn a_gap_in_the_estimates_starts_the_loops_again_and_a_step_back_of_less_than_a_second_is_passed_over() -> triq::Result
{
    let rt = Runtime::builder(&format!("cascade-gaps{}", std::process::id())).start()?;
    triq_algorithm_controllers::offer(&rt)?;
    rt.spawn_kind(CASCADE, "cascade", Placement::Dedicated, settings())?;
    let (vehicle, listener) = wired(&rt)?;
    vehicle.command.send(roll_at(1.0, 20.0))?;
    // 1, 1.0625 and 1.125 s; then 1.25, a gap of 0.125 s, which is more than the 0.1 s the loops
    // step across; then 1.3125; then 1.0 and 1.0625, less than a second back, passed over, as the
    // path manager passes them over; then 1.375, answered as if they had never come.
    for n in [0, 1, 2, 4, 5, 0, 1, 6] {
        vehicle.estimate.send(at(n))?;
    }
    let heard: Vec<(f64, f64)> = (0..4)
        .map(|_| next_wrench(&listener).map(|wrench| (wrench.time, wrench.torque[0])))
        .collect::<triq::Result<_>>()?;
    assert_eq!(heard, [(at(1).time, 0.0), (at(2).time, 1.0 / 16.0), (at(5).time, 0.0), (at(6).time, 1.0 / 16.0)]);
    Ok(())
}

#[test]
fn of_the_commands_waiting_the_newest_is_followed() -> triq::Result {
    let rt = Runtime::builder(&format!("cascade-newest{}", std::process::id())).start()?;
    triq_algorithm_controllers::offer(&rt)?;
    rt.spawn_kind(CASCADE, "cascade", Placement::Dedicated, settings())?;
    let (vehicle, listener) = wired(&rt)?;
    // Paused, the node hears nothing until all of this waits for it at once.
    rt.pause("cascade")?;
    for thrust in [13.0, 14.0, 15.0] {
        vehicle.command.send(roll_at(1.0, thrust))?;
    }
    for n in 0..=2 {
        vehicle.estimate.send(at(n))?;
    }
    rt.resume("cascade")?;
    assert_eq!(next_wrench(&listener)?.force, [0.0, 0.0, -15.0]);
    assert_eq!(next_wrench(&listener)?.force, [0.0, 0.0, -15.0]);
    Ok(())
}

#[test]
fn new_settings_rebuild_the_controller_and_bad_ones_are_refused() -> triq::Result {
    let rt = Runtime::builder(&format!("cascade-settings{}", std::process::id())).start()?;
    triq_algorithm_controllers::offer(&rt)?;
    assert!(rt.spawn_kind(CASCADE, "light", Placement::Dedicated, json!({ "mass": -1.0 })).is_err());
    assert!(rt.spawn_kind(CASCADE, "misspelt", Placement::Dedicated, json!({ "mas": 2.0 })).is_err());
    // Asked for more thrust than there is: the most, 0.85 over the 0.65 that hovers of the weight.
    rt.spawn_kind(CASCADE, "cascade", Placement::Dedicated, Value::Null)?;
    let (vehicle, listener) = wired(&rt)?;
    vehicle.command.send(ControlCommand { mode: modes::WRENCH, ..roll_at(0.0, 100.0) })?;
    let most = |mass: f64| -(mass * 9.81 * (0.85 / 0.65));
    vehicle.estimate.send(at(0))?;
    vehicle.estimate.send(at(1))?;
    assert_eq!(next_wrench(&listener)?.force[2], most(3.5));
    // Refused settings leave the old ones; new ones take the next estimate, and the command stays.
    assert!(rt.set_params("cascade", json!({ "max_throttle": 2.0 })).is_err());
    vehicle.estimate.send(at(2))?;
    assert_eq!(next_wrench(&listener)?.force[2], most(3.5));
    rt.set_params("cascade", json!({ "mass": 2.0 }))?;
    vehicle.estimate.send(at(3))?;
    assert_eq!(next_wrench(&listener)?.force[2], most(2.0));
    Ok(())
}

/// A runtime with a cascade node of `settings`, wired to attached nodes.
fn started(name: &str, settings: Value) -> triq::Result<(Runtime, Vehicle, Listener)> {
    let rt = Runtime::builder(&format!("{name}{}", std::process::id())).start()?;
    triq_algorithm_controllers::offer(&rt)?;
    rt.spawn_kind(CASCADE, "cascade", Placement::Dedicated, settings)?;
    let (vehicle, listener) = wired(&rt)?;
    Ok((rt, vehicle, listener))
}

/// The same settings, followed for `timeout` seconds.
fn timed(timeout: f64) -> Value {
    let mut settings = settings();
    settings["timeout"] = json!(timeout);
    settings
}

#[test]
fn a_stale_command_is_not_followed_again_when_the_world_starts_again() -> triq::Result {
    let (rt, vehicle, listener) = started("cascade-restart", settings())?;
    vehicle.command.send(roll_at(1.0, 20.0))?;
    for n in 0..=9 {
        vehicle.estimate.send(at(n))?;
    }
    for n in 1..=8 {
        assert_eq!(next_wrench(&listener)?.time, at(n).time);
    }
    assert_eq!(next_wrench(&listener)?, held(9));
    // The world starts again at 0, and its clock runs on past 1 s, when the command came. Were
    // its age counted from then again, it would be followed from 1 s to 1.5 s of the new world,
    // and held after. It is let go of, and nothing is sent until a new command comes.
    let again = |n: u32| Motion { time: f64::from(n) / 16.0, ..Motion::ORIGIN };
    for n in 0..=24 {
        vehicle.estimate.send(again(n))?;
    }
    wait_until_taken(&rt, 10 + 25);
    vehicle.command.send(roll_at(1.0, 15.0))?;
    vehicle.estimate.send(again(25))?;
    assert_eq!(next_wrench(&listener)?, Wrench { time: again(25).time, force: [0.0, 0.0, -15.0], torque: [0.0; 3] });
    Ok(())
}

#[test]
fn an_estimate_whose_time_is_not_a_number_is_refused_and_changes_nothing() -> triq::Result {
    let (rt, vehicle, listener) = started("cascade-nan", settings())?;
    vehicle.command.send(roll_at(1.0, 20.0))?;
    for motion in [at(0), at(1), Motion { time: f64::NAN, ..at(1) }, at(2)] {
        vehicle.estimate.send(motion)?;
    }
    // The answer to the third estimate is as if the one between had never come.
    assert_eq!(next_wrench(&listener)?, Wrench { time: at(1).time, force: [0.0, 0.0, -20.0], torque: [0.0; 3] });
    assert_eq!(
        next_wrench(&listener)?,
        Wrench { time: at(2).time, force: [0.0, 0.0, -20.0], torque: [1.0 / 16.0, 0.0, 0.0] }
    );
    // And the node says why it refused it.
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let node = rt.inventory().nodes.into_iter().find(|node| node.name == "cascade").expect("the node is there");
        if node.last_error.as_deref().is_some_and(|problem| problem.contains("time")) {
            return Ok(());
        }
        assert!(Instant::now() < deadline, "no error about the time within five seconds: {:?}", node.last_error);
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn an_estimate_of_the_same_moment_as_the_last_is_passed_over() -> triq::Result {
    // Two sources of one body, or a body that sent itself twice: the second changes nothing.
    let (_rt, vehicle, listener) = started("cascade-twice", settings())?;
    vehicle.command.send(roll_at(1.0, 20.0))?;
    for n in [0, 1, 1, 2] {
        vehicle.estimate.send(at(n))?;
    }
    assert_eq!(next_wrench(&listener)?, Wrench { time: at(1).time, force: [0.0, 0.0, -20.0], torque: [0.0; 3] });
    assert_eq!(
        next_wrench(&listener)?,
        Wrench { time: at(2).time, force: [0.0, 0.0, -20.0], torque: [1.0 / 16.0, 0.0, 0.0] }
    );
    Ok(())
}

#[test]
fn a_timeout_of_0_follows_a_command_until_a_newer_one_comes() -> triq::Result {
    let (_rt, vehicle, listener) = started("cascade-forever", timed(0.0))?;
    vehicle.command.send(roll_at(1.0, 20.0))?;
    for n in 0..=16 {
        vehicle.estimate.send(at(n))?;
    }
    // A second of the estimates' time, twice the default timeout, every one answered.
    for n in 1..=16 {
        assert_eq!(
            next_wrench(&listener)?,
            Wrench { time: at(n).time, force: [0.0, 0.0, -20.0], torque: [f64::from(n - 1) / 16.0, 0.0, 0.0] }
        );
    }
    // And when the world starts again: its first estimate starts the loops, and the next is answered.
    let again = |n: u32| Motion { time: f64::from(n) / 16.0, ..Motion::ORIGIN };
    vehicle.estimate.send(again(0))?;
    vehicle.estimate.send(again(1))?;
    assert_eq!(next_wrench(&listener)?, Wrench { time: again(1).time, force: [0.0, 0.0, -20.0], torque: [0.0; 3] });
    Ok(())
}

#[test]
fn new_settings_change_the_timeout() -> triq::Result {
    let (rt, vehicle, listener) = started("cascade-timeout", settings())?;
    // A quarter of a second, in place of the default half.
    rt.set_params("cascade", timed(0.25))?;
    vehicle.command.send(roll_at(1.0, 20.0))?;
    for n in 0..=8 {
        vehicle.estimate.send(at(n))?;
    }
    for n in 1..=4 {
        assert_eq!(next_wrench(&listener)?.time, at(n).time);
    }
    for n in 5..=8 {
        assert_eq!(next_wrench(&listener)?, held(n));
    }
    wait_until_taken(&rt, 9);
    vehicle.command.send(roll_at(1.0, 15.0))?;
    vehicle.estimate.send(at(9))?;
    assert_eq!(next_wrench(&listener)?, Wrench { time: at(9).time, force: [0.0, 0.0, -15.0], torque: [0.0; 3] });
    Ok(())
}
