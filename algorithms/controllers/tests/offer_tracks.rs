//! The two followers and the quaternion controller as nodes, on a runtime the program made,
//! offered as the crate offers them: attached nodes send them estimates and what to follow, and
//! hear what they send.
//!
//! Each is given a loop that only integrates, 1 per unit of error each second, so that what it
//! sends says what time passed between the estimates it answered. Estimates are a sixteenth of a
//! second apart in their own time, from 1 s, sent as fast as they go: no wall clock gives these
//! times.
use serde_json::{Value, json};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_algorithm_controllers::{FLATNESS_FOLLOWER, QUATERNION, TRAJECTORY_FOLLOWER};
use triq_message_types::{AttitudeCommand, AttitudeReference, ControlCommand, Motion, Trajectory, Wrench, modes};

fn at(n: u32) -> Motion {
    Motion { time: 1.0 + f64::from(n) / 16.0, ..Motion::ORIGIN }
}

/// The newest of what a node sent, within five seconds.
fn next<T: Copy + triq::Payload>(input: &Input<T>) -> triq::Result<T> {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        if let Some(sample) = input.recv()? {
            return Ok(*sample);
        }
        assert!(Instant::now() < deadline, "nothing within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// Wait until `node` has taken `count` estimates: whatever it sends for them is sent before it
/// takes what it is told after.
fn wait_until_taken(rt: &Runtime, node: &str, count: u64) {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let taken: u64 = rt
            .inventory()
            .nodes
            .into_iter()
            .filter(|each| each.name == node)
            .flat_map(|each| each.inputs)
            .filter(|input| input.port.name == "estimate")
            .flat_map(|input| input.sources)
            .map(|source| source.received)
            .sum();
        if taken >= count {
            return;
        }
        assert!(Instant::now() < deadline, "{node} took {taken} estimates of {count} within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// A runtime of this test's own, with the crate's kinds offered and `kind` spawned as `name`.
fn started(test: &str, kind: &str, name: &str, settings: Value) -> triq::Result<Runtime> {
    let rt = Runtime::builder(&format!("{test}{}", std::process::id())).start()?;
    triq_algorithm_controllers::offer(&rt)?;
    assert!(rt.inventory().factories.iter().any(|factory| factory.kind == kind));
    rt.spawn_kind(kind, name, Placement::Dedicated, settings)?;
    Ok(rt)
}

/// Why `settings` are refused for `kind`, at spawn.
fn refused(test: &str, kind: &str, settings: Value) -> triq::Result<String> {
    let rt = Runtime::builder(&format!("{test}{}", std::process::id())).start()?;
    triq_algorithm_controllers::offer(&rt)?;
    Ok(rt.spawn_kind(kind, "refused", Placement::Dedicated, settings).expect_err("refused").to_string())
}

/// A loop that does nothing.
fn off() -> Value {
    json!({ "kp": 0.0, "ki": 0.0, "kd": 0.0, "tau": 0.05 })
}

/// A loop that integrates the error, 1 per unit each second.
fn learning() -> Value {
    json!({ "kp": 0.0, "ki": 1.0, "kd": 0.0, "tau": 0.05 })
}

/// A follower of 2 kg under 10 m/s², whose down loop only integrates.
fn follower_settings() -> Value {
    json!({ "mass": 2.0, "gravity": 10.0, "position": [off(), off(), learning()] })
}

/// The same, as a flatness follower: kept upright, with the least lift of the defaults, 0.615 g.
fn flatness_settings() -> Value {
    follower_settings()
}

#[derive(Ports)]
struct Path {
    estimate: Output<Motion>,
    trajectory: Output<Trajectory>,
}

#[derive(Ports)]
struct Commands {
    command: Input<ControlCommand>,
}

#[derive(Ports)]
struct Attitudes {
    attitude: Input<AttitudeCommand>,
}

/// 10 m up, where the body is 9 m up: the down loop learns 1 m/s² up each second.
fn above() -> Trajectory {
    Trajectory { position: [0.0, 0.0, -10.0], ..Trajectory::default() }
}

/// The same, speeding up upward at 2 m/s²: held at rest, it asks for 2 m/s² less.
fn climbing() -> Trajectory {
    Trajectory { acceleration: [0.0, 0.0, -2.0], ..above() }
}

/// The node's errors so far, and the last, once it has `count` of them.
fn errors(rt: &Runtime, node: &str, count: u64) -> (u64, Option<String>) {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let info = rt.inventory().nodes.into_iter().find(|each| each.name == node).expect("the node is there");
        if info.errors >= count {
            return (info.errors, info.last_error);
        }
        assert!(Instant::now() < deadline, "{node} had {} errors of {count} within five seconds", info.errors);
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// Whether `node` said once, and only once, that what it follows stopped coming.
fn said_once_it_holds(rt: &Runtime, node: &str) -> bool {
    let (count, said) = errors(rt, node, 1);
    count == 1 && said.is_some_and(|said| said.contains("stopped coming"))
}

fn below(n: u32) -> Motion {
    Motion { position: [0.0, 0.0, -9.0], ..at(n) }
}

#[test]
fn the_trajectory_follower_answers_with_dt_from_the_estimates_and_holds_a_stale_trajectory_at_rest() -> triq::Result {
    let rt = started("follower", TRAJECTORY_FOLLOWER, "follower", follower_settings())?;
    let path: Path = rt.attach("path")?;
    let listener: Commands = rt.attach("listener")?;
    rt.connect("path/estimate", "follower/estimate")?;
    rt.connect("path/trajectory", "follower/trajectory")?;
    rt.connect("follower/command", "listener/command")?;

    // Followed for half a second from the first estimate after it. The first estimate starts the
    // loops and is not answered; each answer after is the weight, the trajectory's 2 m/s² up, and
    // the 1/16 m/s² up learned for each sixteenth since the second: 2 kg times 12 + (n − 1)/16.
    path.trajectory.send(climbing())?;
    for n in 0..=16 {
        path.estimate.send(below(n))?;
    }
    let thrust = |n: u32, climb: f64| [0.0, 0.0, 0.0, 2.0 * (10.0 + climb + f64::from(n - 1) / 16.0)];
    for n in 1..=8 {
        let command = next(&listener.command)?;
        let values = thrust(n, 2.0);
        assert_eq!(
            command,
            ControlCommand { time: at(n).time, mode: modes::ATTITUDE_YAW_RATE_THRUST, values, valid: true }
        );
    }
    // Past that the trajectory is stale, and did not say it had landed: its place is held at rest,
    // with nothing of its acceleration, and the loops go on. The node says so once.
    for n in 9..=16 {
        let command = next(&listener.command)?;
        assert_eq!((command.time, command.values, command.valid), (at(n).time, thrust(n, 0.0), true));
    }
    assert!(said_once_it_holds(&rt, "follower"));
    // A trajectory that comes again is followed again.
    wait_until_taken(&rt, "follower", 17);
    path.trajectory.send(climbing())?;
    path.estimate.send(below(17))?;
    let command = next(&listener.command)?;
    assert_eq!((command.time, command.values), (at(17).time, thrust(17, 2.0)));
    assert!(said_once_it_holds(&rt, "follower"));
    Ok(())
}

#[test]
fn the_flatness_follower_answers_with_dt_from_the_estimates_and_holds_a_stale_trajectory_at_rest() -> triq::Result {
    let rt = started("flatness", FLATNESS_FOLLOWER, "follower", flatness_settings())?;
    let path: Path = rt.attach("path")?;
    let listener: Attitudes = rt.attach("listener")?;
    rt.connect("path/estimate", "follower/estimate")?;
    rt.connect("path/trajectory", "follower/trajectory")?;
    rt.connect("follower/attitude", "listener/attitude")?;

    // The reference is the trajectory's alone, level, and the weight with the 2 m/s² up; the
    // thrust to aim with is that and what the down loop learned, as for the trajectory follower.
    // Held, the trajectory is at rest: the reference is the weight, and the loops go on.
    path.trajectory.send(climbing())?;
    for n in 0..=16 {
        path.estimate.send(below(n))?;
    }
    let level = Motion::ORIGIN.attitude;
    let expected = |n: u32, climb: f64| {
        let reference = AttitudeReference {
            attitude: level,
            rates: [0.0; 3],
            angular_acceleration: [0.0; 3],
            thrust: 2.0 * (10.0 + climb),
        };
        let thrust = 2.0 * (10.0 + climb + f64::from(n - 1) / 16.0);
        AttitudeCommand { time: at(n).time, reference, attitude: level, thrust, valid: true }
    };
    for n in 1..=8 {
        assert_eq!(next(&listener.attitude)?, expected(n, 2.0));
    }
    for n in 9..=16 {
        assert_eq!(next(&listener.attitude)?, expected(n, 0.0));
    }
    assert!(said_once_it_holds(&rt, "follower"));
    wait_until_taken(&rt, "follower", 17);
    path.trajectory.send(climbing())?;
    path.estimate.send(below(17))?;
    assert_eq!(next(&listener.attitude)?, expected(17, 2.0));
    Ok(())
}

#[derive(Ports)]
struct Aim {
    estimate: Output<Motion>,
    attitude: Output<AttitudeCommand>,
}

#[derive(Ports)]
struct Wrenches {
    wrench: Input<Wrench>,
}

/// A quaternion controller whose loop about the front only integrates, that pushes with any thrust
/// from none to 100 N, and that aims at any tilt.
fn quaternion_settings() -> Value {
    json!({ "attitude": [learning(), off(), off()], "min_thrust": 0.0, "max_thrust": 100.0, "max_tilt": null })
}

/// Upside down, rolled a half turn from level, with 20 N.
fn over() -> AttitudeCommand {
    let attitude = [1.0, 0.0, 0.0, 0.0];
    let reference = AttitudeReference { attitude, rates: [0.0; 3], angular_acceleration: [0.0; 3], thrust: 20.0 };
    AttitudeCommand { time: 0.0, reference, attitude, thrust: 20.0, valid: true }
}

#[test]
fn the_quaternion_controller_answers_with_dt_from_the_estimates_and_holds_level_when_its_command_is_stale()
-> triq::Result {
    let rt = started("quaternion", QUATERNION, "controller", quaternion_settings())?;
    let aim: Aim = rt.attach("aim")?;
    let listener: Wrenches = rt.attach("listener")?;
    rt.connect("aim/estimate", "controller/estimate")?;
    rt.connect("aim/attitude", "controller/attitude")?;
    rt.connect("controller/wrench", "listener/wrench")?;

    // A level body aimed upside down: its error about the front is −2, and the loop learns 2 N m
    // each second; the 20 N asked for makes nothing along its up.
    aim.attitude.send(over())?;
    for n in 0..=16 {
        aim.estimate.send(at(n))?;
    }
    for n in 1..=8 {
        let torque = [2.0 * f64::from(n - 1) / 16.0, 0.0, 0.0];
        assert_eq!(next(&listener.wrench)?, Wrench { time: at(n).time, force: [0.0; 3], torque });
    }
    // Past that the command is stale, and said no goodbye: it holds the body level, as it is, with
    // the default vehicle's weight, 3.5 kg under 9.81 m/s². Nothing is off, and the loop keeps what
    // it learned, with the half step of its trapezoid down to none: 14/16 and 1/16 N m.
    let weight = 3.5 * 9.81;
    for n in 9..=16 {
        let held = Wrench { time: at(n).time, force: [0.0, 0.0, -weight], torque: [15.0 / 16.0, 0.0, 0.0] };
        assert_eq!(next(&listener.wrench)?, held);
    }
    assert!(said_once_it_holds(&rt, "controller"));
    // A new command is followed again, from what the loop learned.
    wait_until_taken(&rt, "controller", 17);
    aim.attitude.send(over())?;
    aim.estimate.send(at(17))?;
    assert_eq!(next(&listener.wrench)?, Wrench { time: at(17).time, force: [0.0; 3], torque: [1.0, 0.0, 0.0] });
    // One that is not valid is a goodbye: it lets go at once, sends nothing, and clears the loops.
    aim.attitude.send(AttitudeCommand { valid: false, ..over() })?;
    aim.estimate.send(at(18))?;
    wait_until_taken(&rt, "controller", 19);
    aim.attitude.send(over())?;
    aim.estimate.send(at(19))?;
    aim.estimate.send(at(20))?;
    assert_eq!(next(&listener.wrench)?, Wrench { time: at(19).time, force: [0.0; 3], torque: [0.0; 3] });
    assert_eq!(next(&listener.wrench)?, Wrench { time: at(20).time, force: [0.0; 3], torque: [0.125, 0.0, 0.0] });
    assert!(said_once_it_holds(&rt, "controller"));
    Ok(())
}

#[test]
fn bad_settings_are_refused_by_name_and_good_ones_take_the_next_estimate() -> triq::Result {
    for (index, (kind, settings, name)) in [
        (TRAJECTORY_FOLLOWER, json!({ "min_lift": 2.0 }), "min_lift"),
        (TRAJECTORY_FOLLOWER, json!({ "min_lfit": 0.5 }), "min_lfit"),
        (FLATNESS_FOLLOWER, json!({ "gravity": -9.81 }), "gravity"),
        (FLATNESS_FOLLOWER, json!({ "yaw": 1.0 }), "yaw"),
        (QUATERNION, json!({ "max_tilt": 2.0 }), "max_tilt"),
        (QUATERNION, json!({ "inertia": [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]] }), "inertia"),
    ]
    .into_iter()
    .enumerate()
    {
        let reason = refused(&format!("refused{index}-"), kind, settings)?;
        assert!(reason.contains(name), "{kind}: {reason}");
    }
    // A follower spawned with the defaults, 3.5 kg, then refused new settings, then given 2 kg.
    let rt = started("resettled", TRAJECTORY_FOLLOWER, "follower", Value::Null)?;
    let path: Path = rt.attach("path")?;
    let listener: Commands = rt.attach("listener")?;
    rt.connect("path/estimate", "follower/estimate")?;
    rt.connect("path/trajectory", "follower/trajectory")?;
    rt.connect("follower/command", "listener/command")?;
    let still = Trajectory::default();
    path.trajectory.send(still)?;
    path.estimate.send(at(0))?;
    path.estimate.send(at(1))?;
    assert_eq!(next(&listener.command)?.values[3], 3.5 * 9.81);
    assert!(rt.set_params("follower", json!({ "mass": -1.0 })).is_err());
    path.estimate.send(at(2))?;
    assert_eq!(next(&listener.command)?.values[3], 3.5 * 9.81);
    rt.set_params("follower", json!({ "mass": 2.0 }))?;
    path.estimate.send(at(3))?;
    assert_eq!(next(&listener.command)?.values[3], 2.0 * 9.81);
    Ok(())
}

#[test]
fn a_trajectory_still_fresh_when_the_world_starts_again_is_let_go_of() -> triq::Result {
    // Followed from 1 s, and the world starts again at 0 an eighth of a second later: the
    // trajectory came at a time the new clock has not reached, and is not followed again,
    // however young it looks on that clock. Only a new one is.
    let rt = started("follower-again", TRAJECTORY_FOLLOWER, "follower", follower_settings())?;
    let path: Path = rt.attach("path")?;
    let listener: Commands = rt.attach("listener")?;
    rt.connect("path/estimate", "follower/estimate")?;
    rt.connect("path/trajectory", "follower/trajectory")?;
    rt.connect("follower/command", "listener/command")?;
    let again = |n: u32| Motion { time: f64::from(n) / 16.0, ..below(0) };
    path.trajectory.send(above())?;
    for motion in [below(0), below(1), below(2), again(0), again(1), again(2)] {
        path.estimate.send(motion)?;
    }
    wait_until_taken(&rt, "follower", 6);
    path.trajectory.send(above())?;
    path.estimate.send(again(3))?;
    let heard: Vec<f64> =
        (0..3).map(|_| next(&listener.command).map(|command| command.time)).collect::<triq::Result<_>>()?;
    assert_eq!(heard, [at(1).time, at(2).time, again(3).time]);
    Ok(())
}

#[test]
fn new_settings_change_the_flatness_followers_timeout() -> triq::Result {
    // A quarter of a second, in place of the default half: four sixteenths are followed, and then
    // the trajectory is held at rest until a new one comes, which is followed again.
    let rt = started("flatness-timeout", FLATNESS_FOLLOWER, "follower", flatness_settings())?;
    let path: Path = rt.attach("path")?;
    let listener: Attitudes = rt.attach("listener")?;
    rt.connect("path/estimate", "follower/estimate")?;
    rt.connect("path/trajectory", "follower/trajectory")?;
    rt.connect("follower/attitude", "listener/attitude")?;
    let mut quarter = flatness_settings();
    quarter["timeout"] = json!(0.25);
    rt.set_params("follower", quarter)?;
    path.trajectory.send(climbing())?;
    for n in 0..=8 {
        path.estimate.send(below(n))?;
    }
    let thrust = |n: u32, climb: f64| 2.0 * (10.0 + climb + f64::from(n - 1) / 16.0);
    for n in 1..=8 {
        let command = next(&listener.attitude)?;
        let climb = if n <= 4 { 2.0 } else { 0.0 };
        assert_eq!((command.time, command.thrust), (at(n).time, thrust(n, climb)), "at {}", at(n).time);
    }
    wait_until_taken(&rt, "follower", 9);
    path.trajectory.send(climbing())?;
    path.estimate.send(below(9))?;
    let command = next(&listener.attitude)?;
    assert_eq!((command.time, command.thrust), (at(9).time, thrust(9, 2.0)));
    Ok(())
}

#[test]
fn a_trajectory_asking_for_too_little_thrust_goes_on_being_answered() -> triq::Result {
    // Sinking at 7 m/s², it asks for 3 m/s² of thrust where the vehicle keeps 0.4/0.65 of 10:
    // kept upright, the follower flies it with the least lift, and answers every estimate.
    let rt = started("flatness-sinking", FLATNESS_FOLLOWER, "follower", flatness_settings())?;
    let path: Path = rt.attach("path")?;
    let listener: Attitudes = rt.attach("listener")?;
    rt.connect("path/estimate", "follower/estimate")?;
    rt.connect("path/trajectory", "follower/trajectory")?;
    rt.connect("follower/attitude", "listener/attitude")?;
    let sinking = Trajectory { acceleration: [0.0, 0.0, 7.0], ..above() };
    path.trajectory.send(sinking)?;
    for n in 0..=4 {
        path.estimate.send(below(n))?;
    }
    for n in 1..=4 {
        let command = next(&listener.attitude)?;
        assert_eq!(command.time, at(n).time);
        assert!((command.reference.thrust - 2.0 * 10.0 * 0.4 / 0.65).abs() < 1e-12, "{command:?}");
    }
    Ok(())
}

#[test]
fn when_it_begins_to_hold_and_refuses_an_estimate_in_one_run_it_says_it_holds() -> triq::Result {
    // Paused once it follows, the follower is resumed with an estimate whose time is not a number
    // and then the estimates past its trajectory's half second waiting for it, all at once: in that
    // one run it refuses one and begins to hold. That it holds is what it says.
    let rt = started("follower-says", TRAJECTORY_FOLLOWER, "follower", follower_settings())?;
    let path: Path = rt.attach("path")?;
    let listener: Commands = rt.attach("listener")?;
    rt.connect("path/estimate", "follower/estimate")?;
    rt.connect("path/trajectory", "follower/trajectory")?;
    rt.connect("follower/command", "listener/command")?;
    path.trajectory.send(above())?;
    for n in 0..=4 {
        path.estimate.send(below(n))?;
    }
    wait_until_taken(&rt, "follower", 5);
    rt.pause("follower")?;
    path.estimate.send(Motion { time: f64::NAN, ..below(5) })?;
    for n in 5..=16 {
        path.estimate.send(below(n))?;
    }
    rt.resume("follower")?;
    wait_until_taken(&rt, "follower", 18);
    let (count, said) = errors(&rt, "follower", 1);
    assert!(count == 1 && said.as_deref().is_some_and(|said| said.contains("stopped coming")), "{said:?}");
    assert!(listener.command.recv()?.is_some());
    Ok(())
}

#[test]
fn when_the_flatness_follower_begins_to_hold_and_refuses_an_estimate_in_one_run_it_says_it_holds() -> triq::Result {
    // As the trajectory follower above.
    let rt = started("flatness-says", FLATNESS_FOLLOWER, "follower", flatness_settings())?;
    let path: Path = rt.attach("path")?;
    let listener: Attitudes = rt.attach("listener")?;
    rt.connect("path/estimate", "follower/estimate")?;
    rt.connect("path/trajectory", "follower/trajectory")?;
    rt.connect("follower/attitude", "listener/attitude")?;
    path.trajectory.send(above())?;
    for n in 0..=4 {
        path.estimate.send(below(n))?;
    }
    wait_until_taken(&rt, "follower", 5);
    rt.pause("follower")?;
    path.estimate.send(Motion { time: f64::NAN, ..below(5) })?;
    for n in 5..=16 {
        path.estimate.send(below(n))?;
    }
    rt.resume("follower")?;
    wait_until_taken(&rt, "follower", 18);
    let (count, said) = errors(&rt, "follower", 1);
    assert!(count == 1 && said.as_deref().is_some_and(|said| said.contains("stopped coming")), "{said:?}");
    assert!(listener.attitude.recv()?.is_some());
    Ok(())
}

/// 10 m up, speeding up upward at `climb` m/s².
fn climbing_at(climb: f64) -> Trajectory {
    Trajectory { acceleration: [0.0, 0.0, -climb], ..above() }
}

#[test]
fn of_the_trajectories_waiting_each_follower_follows_the_newest() -> triq::Result {
    // Paused, the follower hears nothing until three trajectories and three estimates wait for it at
    // once. The first estimate starts its loops; at the next, its down loop's first step is not
    // integrated, and it asks the weight and the newest trajectory's 3 m/s² up, 2·13 = 26 N: the
    // oldest would ask 22 N.
    for (index, kind) in [TRAJECTORY_FOLLOWER, FLATNESS_FOLLOWER].into_iter().enumerate() {
        let rt = started(&format!("newest{index}-"), kind, "follower", follower_settings())?;
        let path: Path = rt.attach("path")?;
        rt.connect("path/estimate", "follower/estimate")?;
        rt.connect("path/trajectory", "follower/trajectory")?;
        let (commands, attitudes): (Commands, Attitudes) = (rt.attach("commands")?, rt.attach("attitudes")?);
        let output = if kind == TRAJECTORY_FOLLOWER { "command" } else { "attitude" };
        let listener = if kind == TRAJECTORY_FOLLOWER { "commands/command" } else { "attitudes/attitude" };
        rt.connect(&format!("follower/{output}"), listener)?;
        rt.pause("follower")?;
        for climb in [1.0, 2.0, 3.0] {
            path.trajectory.send(climbing_at(climb))?;
        }
        for n in 0..=2 {
            path.estimate.send(below(n))?;
        }
        rt.resume("follower")?;
        let thrust = if kind == TRAJECTORY_FOLLOWER {
            next(&commands.command)?.values[3]
        } else {
            next(&attitudes.attitude)?.thrust
        };
        assert_eq!(thrust, 26.0, "{kind}");
    }
    Ok(())
}

/// Level, with `thrust`.
fn level_with(thrust: f64) -> AttitudeCommand {
    let attitude = Motion::ORIGIN.attitude;
    let reference = AttitudeReference { attitude, rates: [0.0; 3], angular_acceleration: [0.0; 3], thrust };
    AttitudeCommand { time: 0.0, reference, attitude, thrust, valid: true }
}

#[test]
fn of_the_attitudes_waiting_the_quaternion_controller_follows_the_newest_and_lets_go_only_if_it_is_a_goodbye()
-> triq::Result {
    // Paused, it hears nothing until each batch waits for it at once. A level body aimed level
    // makes the thrust asked, so each wrench says which command it followed.
    let rt = started("quaternion-newest", QUATERNION, "controller", quaternion_settings())?;
    let aim: Aim = rt.attach("aim")?;
    let listener: Wrenches = rt.attach("listener")?;
    rt.connect("aim/estimate", "controller/estimate")?;
    rt.connect("aim/attitude", "controller/attitude")?;
    rt.connect("controller/wrench", "listener/wrench")?;
    let not_valid = AttitudeCommand { valid: false, ..level_with(40.0) };
    let batches: [(Vec<AttitudeCommand>, Option<f64>); 3] = [
        (vec![level_with(20.0), level_with(30.0)], Some(30.0)),
        (vec![not_valid, level_with(25.0)], Some(25.0)),
        (vec![level_with(35.0), not_valid], None),
    ];
    let mut n = 0;
    for (commands, thrust) in batches {
        rt.pause("controller")?;
        for command in commands {
            aim.attitude.send(command)?;
        }
        for _ in 0..3 {
            aim.estimate.send(at(n))?;
            n += 1;
        }
        rt.resume("controller")?;
        wait_until_taken(&rt, "controller", u64::from(n));
        let mut heard = Vec::new();
        while let Some(wrench) = listener.wrench.recv()? {
            heard.push(wrench.force[2]);
        }
        match thrust {
            Some(thrust) => assert!(!heard.is_empty() && heard.iter().all(|force| *force == -thrust), "{heard:?}"),
            None => assert!(heard.is_empty(), "{heard:?}"),
        }
    }
    Ok(())
}
