//! A trajectory follower and the cascade after it, as nodes wired as a stack wires them: an
//! attached path sends them estimates and trajectories, and a listener hears the cascade's
//! wrenches, and the follower's commands. A node paused in flight and resumed, and the goodbye after a landing reaching the end
//! of the chain.
//!
//! The vehicle is 2 kg under 10 m/s², level and still, on the ground at the origin. The follower's
//! loops are inert but for its down loop, 2 m/s² per m, so what it asks is the trajectory's own
//! acceleration: 2 m/s² north is a pitch of atan2(−2, 10) with the weight, 20 N, and the cascade's
//! default pitch loop turns that into 5 N m per radian of it. Held still, the cascade asks for no
//! torque and the weight. Estimates are a sixteenth of a second apart in their own time, from 1 s,
//! and each is sent once both nodes have taken the one before: what is followed is followed for
//! half a second, eight of them. The follower sees the ground carry the vehicle once, for its
//! default second, sixteen of them, it has asked no more than 0.9 g of a still vehicle.
use serde_json::json;
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_algorithm_controllers::{CASCADE, TRAJECTORY_FOLLOWER};
use triq_message_types::{ControlCommand, Motion, Trajectory, Wrench};

#[derive(Ports)]
struct Path {
    estimate: Output<Motion>,
    trajectory: Output<Trajectory>,
}

#[derive(Ports)]
struct Listener {
    wrench: Input<Wrench>,
    command: Input<ControlCommand>,
}

fn at(n: u32) -> Motion {
    Motion { time: 1.0 + f64::from(n) / 16.0, ..Motion::ORIGIN }
}

/// Speeding up northward at 2 m/s².
fn north() -> Trajectory {
    Trajectory { acceleration: [2.0, 0.0, 0.0], ..Trajectory::default() }
}

/// What the cascade sends while it follows the follower's command for `north()`.
fn following(time: f64) -> Wrench {
    Wrench { time, force: [0.0, 0.0, -20.0], torque: [0.0, 5.0 * (-2.0f64).atan2(10.0), 0.0] }
}

/// Level, with the weight: what the cascade sends for a level body asked to be level, or held.
fn level(time: f64) -> Wrench {
    Wrench { time, force: [0.0, 0.0, -20.0], torque: [0.0; 3] }
}

/// At rest a metre below the vehicle, as where a landing ends is, under the ground: the down loop
/// asks 2 m/s² down, 16 N, 0.8 g. `landed` says the vehicle has landed.
fn under_the_ground(landed: bool) -> Trajectory {
    Trajectory { position: [0.0, 0.0, 1.0], landed, ..Trajectory::default() }
}

/// What the cascade sends while it follows the follower's command for `under_the_ground`.
fn pressing(time: f64) -> Wrench {
    Wrench { time, force: [0.0, 0.0, -16.0], torque: [0.0; 3] }
}

/// A runtime of this test's own with a follower and a cascade, wired.
fn started(test: &str) -> triq::Result<(Runtime, Path, Listener)> {
    let rt = Runtime::builder(&format!("{test}{}", std::process::id())).start()?;
    triq_algorithm_controllers::offer(&rt)?;
    let off = json!({ "kp": 0.0, "ki": 0.0, "kd": 0.0, "tau": 0.05 });
    let down = json!({ "kp": 2.0, "ki": 0.0, "kd": 0.0, "tau": 0.05 });
    // A window wide enough that every trajectory here is followed where it is.
    let follower =
        json!({ "mass": 2.0, "gravity": 10.0, "position": [off, off, down], "yaw": off, "descent_window": 3.0 });
    rt.spawn_kind(TRAJECTORY_FOLLOWER, "follower", Placement::Dedicated, follower)?;
    rt.spawn_kind(CASCADE, "cascade", Placement::Dedicated, json!({ "mass": 2.0, "gravity": 10.0 }))?;
    let (path, listener): (Path, Listener) = (rt.attach("path")?, rt.attach("listener")?);
    for (from, to) in [
        ("path/estimate", "follower/estimate"),
        ("path/estimate", "cascade/estimate"),
        ("path/trajectory", "follower/trajectory"),
        ("follower/command", "cascade/command"),
        ("cascade/wrench", "listener/wrench"),
        ("follower/command", "listener/command"),
    ] {
        rt.connect(from, to)?;
    }
    Ok((rt, path, listener))
}

/// How many samples `node` has taken on its input `port`.
fn taken(rt: &Runtime, node: &str, port: &str) -> u64 {
    let nodes = rt.inventory().nodes.into_iter().filter(|each| each.name == node);
    let inputs = nodes.flat_map(|each| each.inputs).filter(|input| input.port.name == port);
    inputs.flat_map(|input| input.sources).map(|source| source.received).sum()
}

/// Wait until `node` has taken `count` samples on `port`.
fn wait_until_taken(rt: &Runtime, node: &str, port: &str, count: u64) {
    let deadline = Instant::now() + Duration::from_secs(5);
    while taken(rt, node, port) < count {
        assert!(Instant::now() < deadline, "{node} took {} of {count} on {port}", taken(rt, node, port));
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// `node`'s count of errors, and its last.
fn errors(rt: &Runtime, node: &str) -> (u64, Option<String>) {
    let info = rt.inventory().nodes.into_iter().find(|each| each.name == node).expect("the node is there");
    (info.errors, info.last_error)
}

/// Wait until `node` has said `count` errors.
fn wait_until_said(rt: &Runtime, node: &str, count: u64) -> Option<String> {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let (said, last) = errors(rt, node);
        if said >= count {
            return last;
        }
        assert!(Instant::now() < deadline, "{node} said {said} of {count} within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// Every wrench heard, until one of `time`, within five seconds.
fn heard_until(listener: &Listener, time: f64) -> triq::Result<Vec<Wrench>> {
    let deadline = Instant::now() + Duration::from_secs(5);
    let mut heard: Vec<Wrench> = Vec::new();
    while heard.last().is_none_or(|wrench| wrench.time < time) {
        match listener.wrench.recv()? {
            Some(wrench) => heard.push(*wrench),
            None => {
                assert!(Instant::now() < deadline, "no wrench of {time} s within five seconds: {heard:?}");
                std::thread::sleep(Duration::from_millis(1));
            }
        }
    }
    Ok(heard)
}

/// Send the `n`-th estimate, with a trajectory before it if there is one, once both nodes have
/// taken everything sent before it.
fn send(rt: &Runtime, path: &Path, n: u32, trajectory: Option<Trajectory>, follower_runs: bool) -> triq::Result {
    if let Some(trajectory) = trajectory {
        path.trajectory.send(trajectory)?;
    }
    path.estimate.send(at(n))?;
    wait_until_taken(rt, "cascade", "estimate", u64::from(n) + 1);
    if follower_runs {
        wait_until_taken(rt, "follower", "estimate", u64::from(n) + 1);
    }
    Ok(())
}

#[test]
fn while_the_follower_is_paused_the_cascade_holds_the_vehicle_level_and_follows_again_when_it_is_resumed()
-> triq::Result {
    let (rt, path, listener) = started("chain-paused")?;
    for n in 0..=8 {
        send(&rt, &path, n, Some(north()), true)?;
    }
    // The cascade's first estimate starts its loops; it follows from the follower's first command.
    let heard = heard_until(&listener, at(8).time)?;
    assert!(heard.ends_with(&[following(at(8).time)]), "{heard:?}");
    // Paused, the follower sends nothing. Its last command is followed for half a second from the
    // cascade's first estimate after it, the 8th or the 9th, and from the 17th or the 18th the
    // vehicle is held level with its weight; the cascade says so once, and nothing falls silent.
    // Fewer estimates wait for it than its input keeps, 32.
    rt.pause("follower")?;
    for n in 9..=36 {
        send(&rt, &path, n, Some(north()), false)?;
    }
    let heard = heard_until(&listener, at(36).time)?;
    let times: Vec<f64> = heard.iter().map(|wrench| wrench.time).collect();
    assert_eq!(times, (9..=36).map(|n| at(n).time).collect::<Vec<_>>());
    for wrench in &heard {
        let n = (wrench.time - 1.0) * 16.0;
        if n <= 16.0 {
            assert_eq!(*wrench, following(wrench.time));
        } else if n >= 18.0 {
            assert_eq!(*wrench, level(wrench.time));
        }
    }
    let said = wait_until_said(&rt, "cascade", 1);
    assert!(said.as_deref().is_some_and(|said| said.contains("command stopped coming")), "{said:?}");
    // Resumed, the follower answers what waited for it, and the cascade follows it again.
    rt.resume("follower")?;
    wait_until_taken(&rt, "follower", "estimate", 37);
    for n in 37..=44 {
        send(&rt, &path, n, Some(north()), true)?;
    }
    let heard = heard_until(&listener, at(44).time)?;
    assert!(heard.ends_with(&[following(at(43).time), following(at(44).time)]), "{heard:?}");
    assert_eq!(errors(&rt, "cascade").0, 1, "it said only once that it held");
    // The follower answered what waited for it oldest first, with the newest trajectory, whose age
    // it counts from the first estimate after it, the oldest: past half a second of them it held it
    // at rest, and said so, though the trajectory was fresh.
    let said = errors(&rt, "follower");
    assert!(
        said.0 == 1 && said.1.as_deref().is_some_and(|said| said.contains("trajectory stopped coming")),
        "{said:?}"
    );
    Ok(())
}

#[test]
fn while_its_path_is_paused_the_follower_holds_the_place_at_rest_and_the_cascade_follows_it() -> triq::Result {
    // The path goes on sending estimates and stops sending trajectories, as a path manager whose
    // node is paused does not: the follower holds the last one at rest, with nothing of its
    // acceleration, and the cascade follows that, level. The follower says so; the cascade has
    // nothing to say.
    let (rt, path, listener) = started("chain-path-paused")?;
    for n in 0..=8 {
        send(&rt, &path, n, Some(north()), true)?;
    }
    for n in 9..=40 {
        send(&rt, &path, n, None, true)?;
    }
    let heard = heard_until(&listener, at(40).time)?;
    assert!(heard.iter().all(|wrench| wrench.force == [0.0, 0.0, -20.0]), "{heard:?}");
    assert!(heard.ends_with(&[level(at(39).time), level(at(40).time)]), "{heard:?}");
    let said = wait_until_said(&rt, "follower", 1);
    assert!(said.as_deref().is_some_and(|said| said.contains("trajectory stopped coming")), "{said:?}");
    // The path comes back, and is followed again.
    for n in 41..=44 {
        send(&rt, &path, n, Some(north()), true)?;
    }
    let heard = heard_until(&listener, at(44).time)?;
    assert!(heard.ends_with(&[following(at(44).time)]), "{heard:?}");
    assert_eq!((errors(&rt, "follower").0, errors(&rt, "cascade").0), (1, 0));
    Ok(())
}

#[test]
fn told_the_vehicle_has_landed_once_it_sees_the_ground_the_goodbye_reaches_the_end_of_the_chain_at_once() -> triq::Result
{
    // The follower presses the vehicle onto the ground from the 1st estimate, as at the end of a
    // landing, and by the 17th, a second on, it has seen the ground carry it. From the 18th on, the
    // trajectory sent with each says the vehicle has landed, as a path manager that has landed says
    // it for every estimate. The follower, which has taken the first, answers that estimate, and
    // every one after, with a command that is not valid; the cascade, if it has not taken the first
    // of those yet, answers the estimate with the last it followed, and then lets go. So no wrench
    // answers an estimate after the 18th. In a stack the follower may take the landed trajectory one
    // estimate later, as the path manager works it out from the same estimate: the last wrench
    // answers the estimate of LANDED or the next, 2.5 ms later at 400 Hz, if the follower has seen
    // the ground for a second by then, as it has in an ordinary landing.
    let (rt, path, listener) = started("chain-landed")?;
    for n in 0..=17 {
        send(&rt, &path, n, Some(under_the_ground(false)), true)?;
    }
    path.trajectory.send(under_the_ground(true))?;
    wait_until_taken(&rt, "follower", "trajectory", 19);
    send(&rt, &path, 18, None, true)?;
    wait_until_taken(&rt, "cascade", "command", 18);
    for n in 19..=60 {
        send(&rt, &path, n, Some(under_the_ground(true)), true)?;
    }
    // The follower's commands: one for each estimate it answered, 1 to 60.
    wait_until_taken(&rt, "cascade", "command", 60);
    let heard = heard_until(&listener, at(17).time)?;
    assert!(heard.ends_with(&[pressing(at(17).time)]), "{heard:?}");
    let mut after = Vec::new();
    while let Some(wrench) = listener.wrench.recv()? {
        after.push(*wrench);
    }
    assert!(after.iter().all(|wrench| wrench.time <= at(18).time), "{after:?}");
    // Neither holds: a goodbye is not a failure.
    assert_eq!((errors(&rt, "follower").0, errors(&rt, "cascade").0), (0, 0));
    Ok(())
}

#[test]
fn a_follower_paused_through_the_landing_hears_it_when_it_is_resumed_and_lets_go_once_it_sees_the_ground()
-> triq::Result {
    // Paused at the 9th estimate, the follower hears nothing while the vehicle lands: from the 17th
    // estimate the path says it has landed, with every estimate, and the cascade, its commands
    // stale, holds the vehicle still. Resumed at the 30th, the follower takes the newest trajectory
    // waiting, which says it has landed, and answers what waited for it, the 9th to the 29th, none a
    // gap from the one before: it follows the landed trajectory, pressing the vehicle onto the
    // ground, and sees the ground carry it from the 9th, for a second at the 25th; from the 26th it
    // answers with commands that are not valid. The cascade, which takes the newest of them, lets go:
    // no wrench answers an estimate after the 29th, which it answered before the follower resumed.
    let (rt, path, listener) = started("chain-landed-paused")?;
    for n in 0..=8 {
        send(&rt, &path, n, Some(north()), true)?;
    }
    rt.pause("follower")?;
    for n in 9..=29 {
        send(&rt, &path, n, Some(under_the_ground(n >= 17)), false)?;
    }
    rt.resume("follower")?;
    wait_until_taken(&rt, "follower", "estimate", 30);
    // Its commands: one for each of the 8 estimates it answered before its pause, and one for each
    // of the 21 that waited for it.
    wait_until_taken(&rt, "cascade", "command", 29);
    for n in 30..=40 {
        send(&rt, &path, n, Some(under_the_ground(true)), true)?;
    }
    wait_until_taken(&rt, "cascade", "command", 40);
    let mut heard = Vec::new();
    while let Some(wrench) = listener.wrench.recv()? {
        heard.push(*wrench);
    }
    assert!(heard.iter().any(|wrench| wrench.time == at(29).time), "it held while the follower was paused: {heard:?}");
    assert!(heard.iter().all(|wrench| wrench.time <= at(29).time), "{heard:?}");
    // Of the follower's last 32 commands, those to the 25th press the vehicle onto the ground, and
    // from the 26th none is valid.
    let mut commands = Vec::new();
    while let Some(command) = listener.command.recv()? {
        commands.push((command.time, command.valid, command.values[3]));
    }
    let expected: Vec<(f64, bool, f64)> =
        (9..=40).map(|n| if n <= 25 { (at(n).time, true, 16.0) } else { (at(n).time, false, 0.0) }).collect();
    assert_eq!(commands, expected);
    Ok(())
}

#[test]
fn a_follower_with_nothing_to_follow_and_a_cascade_with_nothing_to_hold_send_nothing() -> triq::Result {
    let (rt, path, listener) = started("chain-nothing")?;
    for n in 0..=20 {
        send(&rt, &path, n, None, true)?;
    }
    assert!(listener.wrench.recv()?.is_none());
    Ok(())
}
